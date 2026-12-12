//! Counts host Rust allocations only. No DDS or C attribution.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
struct Meter;
#[global_allocator]
static ALLOC: Meter = Meter;
static LARGE: AtomicUsize = AtomicUsize::new(0);
static BYTES: AtomicUsize = AtomicUsize::new(0);
static COUNT: AtomicUsize = AtomicUsize::new(0);

fn note(n: usize) {
    COUNT.fetch_add(1, Relaxed);
    if n >= 65536 {
        LARGE.fetch_add(1, Relaxed);
        BYTES.fetch_add(n, Relaxed);
    }
}
// SAFETY: all allocations use System with the original layout and pointer.
unsafe impl GlobalAlloc for Meter {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        note(l.size());
        System.alloc(l)
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        note(l.size());
        System.alloc_zeroed(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        note(n);
        System.realloc(p, l, n)
    }
}
pub fn begin() {
    for counter in [&COUNT, &LARGE, &BYTES] {
        counter.store(0, Relaxed)
    }
}
pub extern "C" fn report() {
    if std::env::var_os("AUTO_ROS_METER").is_some() {
        eprintln!(
            "host_allocs={} host_large={} host_bytes={}",
            COUNT.load(Relaxed),
            LARGE.load(Relaxed),
            BYTES.load(Relaxed)
        );
    }
}

// POSIX only preserves the low byte. A nonzero Auto return must stay a failure.
pub fn exit_status(value: i32) -> i32 {
    u8::try_from(value).map(i32::from).unwrap_or(1)
}
