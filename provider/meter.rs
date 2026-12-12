//! Rust allocator boundary only. ROSIDL C and RMW allocations stay unknown.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
struct Observer;
#[global_allocator]
static ALLOCATOR: Observer = Observer;
pub static ALLOCS: AtomicUsize = AtomicUsize::new(0);
pub static LARGE: AtomicUsize = AtomicUsize::new(0);
pub static BYTES: AtomicUsize = AtomicUsize::new(0);
pub static BATCHES: AtomicUsize = AtomicUsize::new(0);
pub fn reset() {
    for n in [&ALLOCS, &LARGE, &BYTES, &BATCHES] {
        n.store(0, Relaxed)
    }
}
fn record(size: usize) {
    ALLOCS.fetch_add(1, Relaxed);
    if size >= 65536 {
        LARGE.fetch_add(1, Relaxed);
        BYTES.fetch_add(size, Relaxed);
    }
}
// SAFETY: observational counters delegate allocation, alignment and release
// unchanged to the same System allocator. No reentrant allocation here.
unsafe impl GlobalAlloc for Observer {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        System.alloc(layout)
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        System.alloc_zeroed(layout)
    }
    unsafe fn realloc(&self, p: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        System.realloc(p, layout, size)
    }
    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        System.dealloc(p, layout)
    }
}
