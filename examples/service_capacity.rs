//! Driven by the independent rclpy client in check-typed-services.
use auto_ros2::{service::CAPACITY, session::*};
use ros_env::example_interfaces::srv::rmw::{AddTwoInts as Add, AddTwoInts_Response as Sum};
use std::{
    io,
    sync::atomic::Ordering::Acquire,
    time::{Duration, Instant},
};
const WAIT: Duration = Duration::from_secs(1);
fn until(f: impl Fn() -> bool) {
    let t = Instant::now();
    while !f() {
        assert!(t.elapsed() < WAIT);
        std::thread::sleep(Duration::from_millis(2));
    }
}
fn ack() {
    let mut line = String::new();
    assert_eq!(io::stdin().read_line(&mut line).unwrap(), 1);
}
fn main() {
    assert_eq!(CAPACITY, 4);
    for mode in ["full", "abandon", "restart"] {
        let mut node = Session::open("bounded", "/limit", vec![]).unwrap();
        let server = node
            .bounded_service::<Add>("add", |v| Ok(std::mem::size_of_val(v)))
            .unwrap();
        let n = if mode == "full" { 4 } else { 1 };
        println!("ready {mode}");
        until(|| server.queued() == n);
        let (v, hold, right) = server.take(WAIT).unwrap();
        assert_eq!((v.a, v.b), (41, 1));
        assert_eq!(server.queued(), n - 1);
        assert_eq!(server.unanswered(), n);
        assert_eq!(node.resident().0, n);
        let stats = &server.activity;
        assert_eq!(stats.active.load(Acquire), n);
        println!("processing {n}");
        if mode == "full" {
            until(|| server.unanswered() == 0);
            assert!(matches!(server.take(WAIT), Err(Failure::ResourceLimit)));
            assert!(!server.owns(&right));
        } else if mode == "restart" {
            let output = node.account().reserve(std::mem::size_of::<Sum>()).unwrap();
            server
                .reply(&right, Sum { sum: v.a + v.b }, output)
                .unwrap();
        }
        drop(right);
        drop(hold);
        if mode == "abandon" {
            assert!(matches!(server.take(WAIT), Err(Failure::Disconnected)));
        }
        until(|| stats.active.load(Acquire) == 0);
        let expected = if mode == "full" { 5 } else { 1 };
        assert_eq!(stats.started.load(Acquire), expected);
        assert_eq!(stats.peak.load(Acquire), expected);
        assert_eq!(stats.released.load(Acquire), expected);
        assert_eq!(server.unanswered() + server.queued(), 0);
        assert_eq!(node.resident(), (0, 0));
        node.now_ns().unwrap();
        println!("drained {expected}");
        ack();
        let start = Instant::now();
        node.close(WAIT).unwrap();
        assert!(start.elapsed() < WAIT);
        println!("closed {mode} {}", start.elapsed().as_micros());
        ack();
    }
}
