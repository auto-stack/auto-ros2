//! Real AV completion ports and the production generated provider.
#[path = "lib.rs"]
pub mod sdk;
use sdk::*;
use std::time::{Duration, Instant};
fn until(mut f: impl FnMut() -> bool) {
    let start = Instant::now();
    while !f() {
        assert!(start.elapsed() < Duration::from_secs(2));
        std::thread::sleep(Duration::from_millis(5));
    }
}
#[test]
fn cancelled_receive_and_overflow() {
    let host = ace_av_core::foreign_exec::ForeignStubTable::new(1);
    let ctx = host.event_host_ctx();
    let ports = host.completion_ports();
    let node = ros_open("ports", "/checks");
    let sub = ros_subscribe(node, "images", 1, 1);
    let publisher = ros_publisher(node, "images", 1, 1);
    let ready = ports.register_event("ready");
    assert_eq!(ros_ready(ctx, ready, node, publisher, 1800), 0);
    until(|| ports.take_event(ready).is_some());
    for round in 1..=2 {
        let port = ports.register_event("frame");
        assert_eq!(ros_receive(ctx, port, node, sub, 1800), 0);
        if round == 1 {
            assert!(ports.cancel(port));
        }
        let output = ros_image(node, 1024, 1024);
        assert_eq!(ros_publish(node, output, publisher), 0);
        if round == 2 {
            until(|| ros_stat(node, sub, 2) == 2);
            until(|| {
                matches!(
                    ports.wait_events(&[port], Duration::from_millis(10)),
                    ace_av_core::foreign_exec::EventWait::Published
                )
            });
            assert!(ports.cancel(port));
        }
        until(|| ros_stat(node, sub, 3) == round);
        assert_eq!(ros_stat(node, 0, 0), 0);
        assert_eq!(ros_stat(node, 0, 1), 0);
    }
    let q = ros_subscribe(node, "small", 3, 1);
    let p = ros_publisher(node, "small", 3, 1);
    let ready = ports.register_event("small");
    assert_eq!(ros_ready(ctx, ready, node, p, 1800), 0);
    until(|| ports.take_event(ready).is_some());
    for i in 1..=4 {
        assert_eq!(ros_sample(node, p, 0, i), 0);
        until(|| ros_stat(node, q, 2) + ros_stat(node, q, 7) == i as i32);
    }
    assert_eq!(ros_stat(node, q, 7), 1);
    assert_eq!(ros_stat(node, q, 6), 0);
    let port = ports.register_event("close");
    assert_eq!(ros_close(ctx, port, node, 1000), 0);
    until(|| ports.take_event(port).is_some());
    assert_eq!(ros_stat(node, q, 0), -1);
}
