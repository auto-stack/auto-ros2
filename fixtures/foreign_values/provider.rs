//! auto-ffi provider probe/1 target=x86_64-unknown-linux-gnu profile=values.v1
use std::sync::atomic::{AtomicUsize, Ordering};
static DROPS: AtomicUsize = AtomicUsize::new(0);
static WAITING: AtomicUsize = AtomicUsize::new(0);

// auto-ffi fn echoed symbol=probe.echoed.v1 form=pure ret=Str
pub fn echoed(value: &str) -> String {
    value.to_owned()
}
// auto-ffi fn equal_text symbol=probe.equal_text.v1 form=pure ret=i32
pub fn equal_text(a: &str, b: &str) -> i32 {
    i32::from(a == b)
}
// auto-ffi fn signed_edge symbol=probe.signed_edge.v1 form=pure ret=i64
pub fn signed_edge(x: i64) -> i64 {
    x
}
// auto-ffi fn unsigned_edge symbol=probe.unsigned_edge.v1 form=pure ret=u64
pub fn unsigned_edge(x: u64) -> u64 {
    x
}

pub fn release_gate() {
    WAITING.store(1, Ordering::Release);
}

unsafe extern "C" fn drop_probe(_: u64) {
    DROPS.fetch_add(1, Ordering::AcqRel);
}

// auto-ffi fn probe_wait symbol=probe.wait.v1 form=complete_event ret=view
pub fn probe_wait(ctx: i64, port: u64, gate: i32) -> i32 {
    std::thread::spawn(move || {
        while gate != 0 && WAITING.load(Ordering::Acquire) == 0 {
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        ace_port_complete_view(ctx, port, b"*".as_ptr(), 1, 1, 1, drop_probe);
    });
    0
}
// auto-ffi fn probe_drops symbol=probe.drops.v1 form=pure ret=i32
pub fn probe_drops(marker: i32) -> i32 {
    marker + DROPS.load(Ordering::Acquire) as i32
}
