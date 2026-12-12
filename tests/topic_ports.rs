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
    until(|| ports.wait_events(&[p], Duration::from_millis(10)) == EventWait::Published);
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

#[test]
fn lifetime() {
    let host = ForeignStubTable::new(1);
    let ports = host.completion_ports();
    let ctx = host.event_host_ctx();
    let n = ros_open("lifetime", "/typed");
    let old = ros_open("second_owner", "/typed");
    let publisher = ros_bind(n, "guard", 0, 1);
    let sub = ros_bind(n, "guard", 1, 1);
    assert_eq!(match_output::<Native>(n, publisher, 1500), Ok(1));
    assert_eq!(ros_p0_start(old, publisher), -12);
    assert_eq!(ros_p0_start(n, sub), -12);
    assert_eq!(ros_s1_check(n, publisher), -12);
    let draft = ros_p0_start(n, publisher);
    assert_eq!(ros_p0_send(n, draft, publisher), -12);
    assert_eq!(ros_p0_field0(old, draft, "wrong"), -12);
    assert_eq!(ros_p0_field0(n, draft, "valid"), 0);
    assert_eq!(ros_p0_field0(n, draft, "duplicate"), -12);
    assert_eq!(ros_p0_send(n, draft, sub), -12);
    assert_eq!(ros_release(n, draft), 0);
    assert_eq!(ros_p0_send(n, draft, publisher), -12);
    assert_eq!(code(receive::<Native>(n, sub, 100)), -110);
    assert_eq!(close(&host, old), 0);

    let account = with(n, |s| Ok(s.session.account())).unwrap();
    let full = account.reserve(64 << 20).unwrap();
    assert_eq!(ros_p0_start(n, publisher), -34);
    assert_eq!(ros_bytes(n), 64 << 20);
    drop(full);
    let mut keys: Vec<_> = (0..254).map(|_| ros_p0_start(n, publisher)).collect();
    assert!(keys.iter().all(|key| *key > 0));
    assert_eq!(ros_p0_start(n, publisher), -34);
    assert_eq!(ros_release(n, keys.pop().unwrap()), 0);
    keys.push(ros_p0_start(n, publisher));
    for key in keys {
        assert_eq!(ros_release(n, key), 0);
    }
    assert_eq!((ros_live(n), ros_bytes(n)), (0, 0));

    let wait = || {
        let port = ports.register_event("typed");
        assert_eq!(ros_s1_wait(ctx, port, n, sub, 1500), 0);
        port
    };
    let published = |port| {
        until(|| ports.wait_events(&[port], Duration::from_millis(10)) == EventWait::Published)
    };
    // Hold a published sample through close, and separately cancel pending
    // and delivered-but-untaken events. Each owns exactly one live ticket.
    host.views().enable_observation();
    let releases = || {
        host.views()
            .events()
            .iter()
            .filter(|ev| matches!(ev, ace_foreign_contract::ViewEvent::OwnerReleased { .. }))
            .count()
    };
    let cancelled = wait();
    assert!(ports.cancel(cancelled));
    send(n, publisher, "cancelled");
    until(|| releases() == 1 && ros_live(n) == 0);
    assert!(ports.take_event(cancelled).is_none());
    assert_eq!((ros_live(n), ros_bytes(n)), (0, 0));
    let queued = wait();
    send(n, publisher, "untaken");
    published(queued);
    assert_eq!(ros_live(n), 1);
    assert!(ports.cancel(queued));
    assert!(!ports.cancel(queued));
    assert_eq!(ros_live(n), 0);
    let held = wait();
    send(n, publisher, "independent");
    published(held);
    let PortValue::View(vid) = ports.take_event(held).unwrap() else {
        panic!("view expected")
    };
    let bytes = host.views().to_bytes(vid).unwrap();
    let key = i32::from_le_bytes(bytes[..4].try_into().unwrap());
    let text = ros_s1_get0(n, key);
    assert_eq!(ros_s1_check(n, key), 0);
    assert_eq!(ros_release(n, key), -12);
    let blocked = wait();
    assert_eq!(close(&host, n), -16);
    assert_eq!(ros_p0_start(n, publisher), -1);
    published(blocked);
    let PortValue::View(err) = ports.take_event(blocked).unwrap() else {
        panic!("error ticket")
    };
    assert_eq!(host.views().at(err, 4).unwrap(), 1);
    host.views().close(err).unwrap();
    host.views().close(vid).unwrap();
    assert_eq!(host.views().live_view_count(), 0);
    assert_eq!(releases(), 4);
    assert_eq!(close(&host, n), 0);
    let fresh = ros_open("lifetime", "/typed");
    assert_ne!(fresh, n);
    assert_eq!(ros_p0_start(fresh, publisher), -12);
    let output = ros_bind(fresh, "guard", 0, 1);
    let input = ros_bind(fresh, "guard", 1, 1);
    assert!(match_output::<Native>(fresh, output, 1500).unwrap() >= 1);
    send(fresh, output, &text);
    let current = receive::<Native>(fresh, input, 1000).unwrap();
    assert_eq!(ros_s1_get0(fresh, current), "independent");
    with(fresh, |s| s.take::<Reading>(current)).unwrap();
    assert_eq!(ros_bytes(fresh), 0);
    assert_eq!(close(&host, fresh), 0);
}
