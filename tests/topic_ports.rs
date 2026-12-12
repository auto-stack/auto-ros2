//! Negative and late paths on the actual generated String shim.
use super::*;
use ace_av_core::foreign_exec::{EventWait, ForeignStubTable};
use ace_foreign_contract::PortValue;
use ros_env::std_msgs::msg::rmw::String as Native;
use std::time::Instant;

fn until(mut ready: impl FnMut() -> bool) {
    let start = Instant::now();
    while !ready() {
        assert!(start.elapsed() < Duration::from_secs(2));
        std::thread::sleep(Duration::from_millis(3));
    }
}

fn send(n: i32, p: i32, text: &str) {
    let key = ros_p0_start(n, p);
    assert!(key > 0);
    assert_eq!(ros_p0_field0(n, key, text), 0);
    assert_eq!(ros_p0_send(n, key, p), 0);
}

fn close(host: &ForeignStubTable, n: i32) -> i32 {
    let ports = host.completion_ports();
    let p = ports.register_event("close");
    assert_eq!(ros_close(host.event_host_ctx(), p, n, 900), 0);
    assert_eq!(
        ports.wait_events(&[p], Duration::from_secs(2)),
        EventWait::Published
    );
    match ports.take_event(p).unwrap() {
        PortValue::I32(v) => v,
        other => panic!("{other:?}"),
    }
}

#[test]
fn qos() {
    let host = ForeignStubTable::new(1);
    let n = ros_open("policies", "/typed");
    for (flags, depth) in [(4, 1), (0, 0), (1, 257)] {
        assert_eq!(ros_bind_depth(n, "invalid", 1, flags, depth), -22);
    }
    let path = "queues";
    let best = ros_bind_depth(n, path, 0, 0, 256);
    let strict = ros_bind_depth(n, path, 1, 1, 1);
    assert!(best > 0 && strict > 0);
    assert_eq!(code(match_output::<Native>(n, best, 150)), -110);
    send(n, best, "not-for-strict");
    assert_eq!(code(receive::<Native>(n, strict, 80)), -110);
    let loose = ros_bind_depth(n, path, 1, 0, 1);
    assert_eq!(match_output::<Native>(n, best, 1500), Ok(1));
    send(n, best, "first");
    until(|| ros_live(n) == 1);
    send(n, best, "overflow");
    until(|| ros_s1_drops(n, loose) == 1);
    assert_eq!(ros_s1_drops(n, strict), 0);
    assert_eq!(ros_live(n), 1);
    let held = receive::<Native>(n, loose, 400).unwrap();
    assert_eq!(ros_s1_get0(n, held), "first");
    with(n, |s| s.take::<Reading>(held)).unwrap();
    assert_eq!(ros_bytes(n), 0);

    let durable = ros_bind_depth(n, "late", 0, 3, 1);
    send(n, durable, "saved");
    let late = ros_bind_depth(n, "late", 1, 3, 1);
    let msg = receive::<Native>(n, late, 1500).unwrap();
    assert_eq!(ros_s1_get0(n, msg), "saved");
    with(n, |s| s.take::<Reading>(msg)).unwrap();
    let volatile = ros_bind_depth(n, "volatile", 0, 1, 1);
    send(n, volatile, "expired");
    let new = ros_bind_depth(n, "volatile", 1, 1, 1);
    assert_eq!(match_output::<Native>(n, volatile, 1500), Ok(1));
    assert_eq!(code(receive::<Native>(n, new, 100)), -110);
    // Inject at the native slice boundary, before a lossy conversion could run.
    let mut bad = Native::default();
    bad.data = "abc".into();
    for byte in [0, -1] {
        bad.data[1] = byte;
        assert_eq!(
            text_check(raw_text(&bad.data), 65536, "std_msgs/msg/String.data"),
            Err(Failure::InvalidLayout)
        );
    }
    let over = "x".repeat(65537);
    bad.data = over.as_str().into();
    assert_eq!(
        text_check(raw_text(&bad.data), 65536, "std_msgs/msg/String.data"),
        Err(Failure::ResourceLimit)
    );
    with(n, |s| s.get::<Output<Native>>(volatile)?.send(bad)).unwrap();
    assert_eq!(code(receive::<Native>(n, new, 1000)), -34);
    assert_eq!(ros_live(n), 0);
    assert_eq!(close(&host, n), 0);
}
