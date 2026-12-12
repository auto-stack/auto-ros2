//! SDK host using the admitted Linux ABI and the production AV scheduler.
mod meter;
use ace_abi::rust_provider::{
    describe_rust_provider, f0_authority, inspect_rust_elf_cdylib, open_session_from_build,
    F0Session,
};
use ace_av_core::av::{execute_console_foreign, CancelFlag, ExecLimits};
use ace_av_core::contract::{ExecOutcome, Value};
use ace_av_core::foreign_exec::MAX_RUN_BYTES;
use std::{fs, path::PathBuf, sync::Arc};

fn caps_for_foreign_view() -> Vec<String> {
    vec![
        ace_foreign_contract::manual::SOURCE_CAP.to_string(),
        ace_foreign_contract::resource::RESOURCE_CAP.to_string(),
        ace_core::source::platform_io::CAP_VIEW.to_string(),
        ace_core::source::platform_io::CAP_STDOUT.to_string(),
    ]
}

fn run_av_program(session: &mut F0Session, source: &str, project: bool) -> (ExecOutcome, String) {
    session.session.table().reset_run_bytes();
    let caps = caps_for_foreign_view();
    let compiled = ace_core::source::adapter::compile_scheduler_source_with_foreign(
        source,
        "application.at",
        &caps,
        &session.admitted,
    )
    .unwrap_or_else(|ds| panic!("AV compile failed: {ds:?}"));
    let mir = ace_lowering::hir_adapter::lower_checked_closures(
        &compiled.checked,
        "d_main",
        ace_av_core::contract::fnv1a64(source.as_bytes()),
    )
    .expect("lower");
    ace_av_core::mir_verify::verify_mir(&mir).expect("verify_mir");
    let flat = ace_av_core::abc::encode_abc(&mir)
        .expect("encode")
        .to_flat();
    let decoded = ace_av_core::abc::decode_abc(&flat).expect("decode");
    let loaded = ace_av_core::abc_verify::verify_abc_foreign(
        decoded,
        &mir.owner,
        session.session.table_shared(),
    )
    .expect("verify_abc_foreign");
    let grants: Vec<String> = loaded
        .module()
        .host_imports
        .iter()
        .map(|h| h.capability.clone())
        .chain(caps)
        .collect();
    let mut console = ace_av::console_host::ConsoleCapture::default();
    let cancel = Arc::new(CancelFlag::new(false));
    meter::begin();
    // AV defaults are the small probe limits. The SDK also processes full
    // 65,536-item messages. Keep execution bounded in the SDK host, as in
    // the A2R entry, without changing ACE defaults or transfer limits.
    let limits = if project {
        ExecLimits {
            max_steps: 16_777_216,
            max_slot_bytes: 64 << 20,
            wall: std::time::Duration::from_secs(8),
            ..ExecLimits::default()
        }
    } else {
        ExecLimits::default()
    };
    let (outcome, _) = execute_console_foreign(
        &loaded,
        &limits,
        &cancel,
        &grants,
        &mut console,
        session.session.table(),
    )
    .expect("execute_console_foreign");
    meter::report();
    assert!(
        session.session.table_shared().run_bytes() <= MAX_RUN_BYTES,
        "run_bytes exceeded budget"
    );
    (
        outcome,
        String::from_utf8_lossy(&console.stdout).to_string(),
    )
}

fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args().collect();
    let axis = ace_m2_build::compat::TargetAxis::host();
    if axis.os != "linux" || axis.arch != "x86_64" || axis.env != "gnu" || axis.bits != 64 {
        return Err("unsupported-target".into());
    }
    if args.len() < 6 || (args.len() > 6 && args[6] != "--ros-args" && args[1] != "a2r") {
        return Err(
            "usage: ros-host shim|av|a2r provider.rs rustc-id lib.so output.rs|source.at".into(),
        );
    }
    let provider = fs::read_to_string(&args[2]).map_err(|e| format!("provider source: {e}"))?;
    let build = describe_rust_provider(
        &provider,
        args[3].clone(),
        PathBuf::from(&args[4]),
        PathBuf::new(),
    )?;
    if args[1] != "shim" {
        let bytes = fs::read(&build.cdylib).map_err(|e| format!("missing-provider: {e}"))?;
        let elf = inspect_rust_elf_cdylib(&bytes).map_err(|e| format!("provider-elf: {e:?}"))?;
        for f in &build.manifest.functions {
            if !elf.exports.contains(&f.export) {
                return Err(format!("provider-export: {}", f.export));
            }
        }
    }
    match args[1].as_str() {
        "a2r" if args.len() == 7 => {
            let source = fs::read_to_string(&args[5]).map_err(|e| e.to_string())?;
            let admitted = build
                .manual
                .clone()
                .admit(&f0_authority(&build, 1))
                .map_err(|e| format!("admit: {e:?}"))?;
            let compiled = ace_core::source::adapter::compile_scheduler_source_with_foreign(
                &source,
                "application.at",
                &caps_for_foreign_view(),
                &admitted,
            )
            .map_err(|e| format!("source: {e:?}"))?;
            let view = ace_a2x_core::SemanticView::from_checked(&compiled.checked)
                .map_err(|e| format!("semantic: {e:?}"))?;
            let program = ace_a2x_rust::lower_language_program(&view, "main")
                .map_err(|e| format!("a2r: {e:?}"))?;
            let cfg =
                ace_a2x_rust::canonical_execution_config("debug", 16777216, None, false, false);
            let files = ace_a2x_rust::assemble_language_file_set(
                &view,
                &program,
                &compiled.input_hash,
                &ace_a2x_core::sha256::sha256_hex(source.as_bytes()),
                &cfg,
                "main",
            );
            let out = PathBuf::from(&args[6]);
            fs::create_dir_all(&out).map_err(|e| e.to_string())?;
            for (name, content) in &files.files {
                if name == "main.rs" {
                    continue;
                }
                fs::write(out.join(name), content).map_err(|e| e.to_string())?;
            }
            // Use the product-generated runtime and program. The ROS executable
            // maps the result to a process status and meters the dispatch window.
            let mut entry=String::from("mod generated; mod a2x_runtime; mod meter;\nfn start()->a2x_runtime::A2xResult<i32>{\n");
            for init in &program.init_fns {
                entry.push_str(&format!("generated::{init}()?;\n"));
            }
            entry.push_str(&format!(
                "generated::{}()}}\nfn main(){{meter::begin(); let result=start();\n",
                program.entry
            ));
            if view.has_sched_ops() {
                entry.push_str("a2x_runtime::a2x_sched_drain();\n");
            }
            entry.push_str(r#"meter::report();
match result {Ok(0)=>{},Ok(v)=>std::process::exit(meter::exit_status(v)),Err(t)=>{eprintln!("a2r trap: {}",t.name());std::process::exit(70);}}
}"#);
            fs::write(out.join("main.rs"), entry).map_err(|e| e.to_string())?;
            fs::write(out.join("meter.rs"), include_str!("meter.rs")).map_err(|e| e.to_string())
        }
        "shim" => fs::write(&args[5], format!("{provider}\n{}", build.shim_source))
            .map_err(|e| e.to_string()),
        "av" => {
            let source = fs::read_to_string(&args[5]).map_err(|e| e.to_string())?;
            let mut session = open_session_from_build(&build, 1)?;
            let (out, stdout) = run_av_program(
                &mut session,
                &source,
                provider
                    .lines()
                    .next()
                    .is_some_and(|line| line.ends_with("profile=ros2-humble.v2")),
            );
            print!("{stdout}");
            if let ExecOutcome::Success {
                value: Value::I32(v),
                ..
            } = out
            {
                if v != 0 {
                    std::process::exit(meter::exit_status(v));
                }
                Ok(())
            } else {
                Err(format!("AV: {out:?}"))
            }
        }
        _ => Err("unknown host mode".into()),
    }
}
