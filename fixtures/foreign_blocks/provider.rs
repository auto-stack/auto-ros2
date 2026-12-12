//! auto-ffi provider blocks/1 target=x86_64-unknown-linux-gnu profile=blocks.v1
use std::sync::atomic::{AtomicI32, Ordering};
static CALLS: AtomicI32 = AtomicI32::new(0);
static LIVE: AtomicI32 = AtomicI32::new(0);

struct Scratch(Vec<i32>);
impl Drop for Scratch {
    fn drop(&mut self) {
        LIVE.fetch_sub(1, Ordering::Release);
    }
}

// auto-ffi fn round_trip symbol=blocks.round_trip.v1 form=fallible ret=result:i32
pub fn round_trip(src: &[i32], dst: &mut [i32], abort: i32) -> Result<i32, i32> {
    CALLS.fetch_add(1, Ordering::AcqRel);
    assert_eq!(src.len(), dst.len());
    LIVE.fetch_add(1, Ordering::AcqRel);
    let values = Scratch(src.to_vec());
    dst.copy_from_slice(&values.0);
    if abort != 0 {
        return Err(-74);
    }
    Ok(src.len() as i32)
}

// auto-ffi fn balance symbol=blocks.balance.v1 form=pure ret=i32
pub fn balance(expected: i32) -> i32 {
    if LIVE.load(Ordering::Acquire) != 0 {
        return -1;
    }
    CALLS.load(Ordering::Acquire) - expected
}

// auto-ffi fn suspend_once symbol=blocks.suspend_once.v1 form=complete_event
pub fn suspend_once(ctx: i64, port: u64, value: i32) -> i32 {
    std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(2));
        ace_port_complete_i32(ctx, port, value);
    });
    0
}
