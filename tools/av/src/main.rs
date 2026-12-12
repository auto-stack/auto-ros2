//! Execute an Auto value oracle through ACE's verified aggregate pipeline.
use ace_av_core::av::{execute, CancelFlag, ExecLimits};
use ace_av_core::contract::{ExecOutcome, Value};
use std::io::Read;

fn main() -> Result<(), String> {
    let mut src = String::new();
    std::io::stdin()
        .read_to_string(&mut src)
        .map_err(|e| e.to_string())?;
    let program =
        ace_core::source::compile_aggregates_source(&src, "consumer.at", &[]).map_err(|ds| {
            ds.iter()
                .map(|d| d.render("consumer.at", &src))
                .collect::<Vec<_>>()
                .join("\n")
        })?;
    let mir = ace_lowering::lower_checked_closures(&program.checked, "d_main", 0)
        .map_err(|e| format!("lower: {e:?}"))?;
    ace_av_core::mir_verify::verify_mir(&mir).map_err(|e| format!("verify: {e:?}"))?;
    let wire = ace_av_core::abc::encode_abc(&mir).map_err(|e| format!("encode: {e:?}"))?;
    let module = ace_av_core::abc_verify::verify_abc_bytes(&wire.to_flat(), &mir.owner)
        .map_err(|e| format!("admission: {e:?}"))?;
    match execute(&module, &ExecLimits::default(), &CancelFlag::new(false)).0 {
        ExecOutcome::Success {
            value: Value::I64(v),
            ..
        } => println!("{v}"),
        other => return Err(format!("expected i64 result: {other:?}")),
    }
    Ok(())
}
