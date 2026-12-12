#[path = "generated/a2x_runtime.rs"]
mod a2x_runtime;
#[path = "shim.rs"]
mod probe;
use std::sync::atomic::{AtomicU64, Ordering};

static PORT: AtomicU64 = AtomicU64::new(0);

unsafe extern "C" fn start(ctx: i64, port: u64, _: *const i32, _: u8) -> i32 {
    PORT.store(port, Ordering::Release);
    probe::probe_wait(ctx, port, 1)
}

fn main() {
    use a2x_runtime::*;
    a2x_sched_event_start(start, &[], false);
    let port = PORT.load(Ordering::Acquire);
    assert!(a2x_sched_cancel_event(port));
    assert!(!a2x_sched_cancel_event(port));
    probe::release_gate();
    let start = std::time::Instant::now();
    while probe::probe_drops(0) == 0 {
        assert!(start.elapsed().as_secs() < 2);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    a2x_sched_drain();
    assert_eq!(probe::probe_drops(0), 1);
}
