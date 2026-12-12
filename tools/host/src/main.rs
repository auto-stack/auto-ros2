//! SDK host using the admitted Linux ABI and the production AV scheduler.
use ace_abi::rust_provider::{describe_rust_provider, open_session_from_build, F0Session};
use ace_av_core::av::{execute_console_foreign, CancelFlag, ExecLimits};
use ace_av_core::contract::ExecOutcome;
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

fn run_av_program(session: &mut F0Session, source: &str) -> (ExecOutcome, String) {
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
    let (outcome, _) = execute_console_foreign(
        &loaded,
        &ExecLimits::default(),
        &cancel,
        &grants,
        &mut console,
        session.session.table(),
    )
    .expect("execute_console_foreign");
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
    if args.len() < 6 || (args.len() > 6 && args[6] != "--ros-args") {
        return Err(
            "usage: ros-host shim|av provider.rs rustc-id lib.so output.rs|source.at".into(),
        );
    }
    let provider = fs::read_to_string(&args[2]).map_err(|e| format!("provider source: {e}"))?;
    let build = describe_rust_provider(
        &provider,
        args[3].clone(),
        PathBuf::from(&args[4]),
        PathBuf::new(),
    )?;
    match args[1].as_str() {
        "shim" => fs::write(&args[5], format!("{provider}\n{}", build.shim_source))
            .map_err(|e| e.to_string()),
        "av" => {
            let source = fs::read_to_string(&args[5]).map_err(|e| e.to_string())?;
            let mut session = open_session_from_build(&build, 1)?;
            let (out, stdout) = run_av_program(&mut session, &source);
            print!("{stdout}");
            if matches!(out, ExecOutcome::Success { .. }) {
                Ok(())
            } else {
                Err(format!("AV: {out:?}"))
            }
        }
        _ => Err("unknown host mode".into()),
    }
}
