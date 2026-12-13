//! Goal races on installed typed shims.
use super::*;
use ace_av_core::foreign_exec::{EventWait, ForeignStubTable};
use ace_foreign_contract::PortValue;
use std::time::Instant;

fn until(mut ready: impl FnMut() -> bool) {
    let start = Instant::now();
    while !ready() {
        assert!(start.elapsed() < Duration::from_secs(2));
        std::thread::sleep(Duration::from_millis(3));
    }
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

fn scalar(host: &ForeignStubTable, p: u64) -> i32 {
    let ports = host.completion_ports();
    until(|| ports.wait_events(&[p], Duration::from_millis(10)) == EventWait::Published);
    let PortValue::I32(v) = ports.take_event(p).unwrap() else {
        panic!("scalar")
    };
    v
}
fn decode(host: &ForeignStubTable, p: u64) -> (u64, i32) {
    let ports = host.completion_ports();
    until(|| ports.wait_events(&[p], Duration::from_millis(10)) == EventWait::Published);
    let PortValue::View(v) = ports.take_event(p).unwrap() else {
        panic!("ticket")
    };
    let b = host.views().to_bytes(v).unwrap();
    let k = i32::from_le_bytes(b[..4].try_into().unwrap());
    (v, if b[4] == 0 { k } else { -k })
}
fn draft(n: i32, s: i32, x: i32, feedback: bool) -> i32 {
    type Field = fn(i32, i32) -> i32;
    type Block = fn(i32, i32, i32, i32, &[i32]) -> i32;
    let (start, one, two, end): (Field, Block, Block, Field) = if feedback {
        (
            ros_a1_feedback_start,
            ros_a1_feedback_field0_block0,
            ros_a1_feedback_field0_block1,
            ros_a1_feedback_field0,
        )
    } else {
        (
            ros_a1_result_start,
            ros_a1_result_field0_block0,
            ros_a1_result_field0_block1,
            ros_a1_result_field0,
        )
    };
    let d = start(n, s);
    assert!(d > 0);
    assert_eq!(one(n, d, 0, 2, &[0, 1]), 0);
    assert_eq!(two(n, d, 0, 1, &[x]), 0);
    assert_eq!(end(n, d), 0);
    d
}
#[test]
fn isolation() {
    let host = ForeignStubTable::new(1);
    let ports = host.completion_ports();
    let ctx = host.event_host_ctx();
    let port = || ports.register_event("action");
    let open = || {
        let n = ros_open("action_ports", "/race");
        let s = ros_bind(n, "work", 1, 1);
        let c = ros_bind(n, "work", 0, 1);
        assert!(s > 0 && c > 0);
        (n, c, s)
    };
    let begin = |n, c, s| {
        let d = ros_a0_goal_start(n, c);
        assert_eq!(ros_a0_goal_field0(n, d, 7), 0);
        let start = port();
        let take = port();
        assert_eq!(ros_a1_take_wait(ctx, take, n, s, 1400), 0);
        assert_eq!(ros_a0_begin(ctx, start, n, d, c, 1400), 0);
        let (v, k) = decode(&host, take);
        assert!(k > 0, "{k}");
        assert_eq!(ros_a1_take_get0(n, k), 7);
        let r = ros_a1_claim(n, k, s);
        assert!(r > 0);
        host.views().close(v).unwrap();
        let a = port();
        assert_eq!(ros_a1_accept(ctx, a, n, r, s), 0);
        assert_eq!(scalar(&host, a), 0);
        let (v, k) = decode(&host, start);
        assert!(k > 0, "{k}");
        let g = ros_a0_claim(n, k, c);
        assert!(g > 0);
        host.views().close(v).unwrap();
        (g, r)
    };
    let cancel = |n, c, g| {
        let p = port();
        assert_eq!(ros_a0_cancel(ctx, p, n, g, c, 800), 0);
        scalar(&host, p)
    };
    let end = |n, s, r, status| {
        let d = draft(n, s, status, false);
        let p = port();
        let f = if status == 5 {
            ros_a1_result_cancelled
        } else {
            ros_a1_result_succeed
        };
        assert_eq!(f(ctx, p, n, d, s, r), 0);
        scalar(&host, p)
    };
    let result = |n, c, g, status| {
        let p = port();
        assert_eq!(ros_a0_result_wait(ctx, p, n, g, c, 900), 0);
        let (v, k) = decode(&host, p);
        assert!(k > 0, "{k}");
        assert_eq!(ros_a0_status(n, k), status);
        let mut values = [-1];
        assert!(ros_a0_result_get0_block1(n, k, 0, &mut values) >= 0);
        assert_eq!(values, [status]);
        host.views().close(v).unwrap();
    };
    let idle = |n| until(|| ros_live(n) == 0 && ros_bytes(n) == 0 && ACTIVE.load(Acquire) == 0);
    let (n, c, s) = open();
    let (g, r) = begin(n, c, s);
    for i in 0..12 {
        let d = draft(n, s, i, true);
        let p = port();
        assert_eq!(ros_a1_feedback_publish_feedback(ctx, p, n, d, s, r), 0);
        assert_eq!(scalar(&host, p), 0);
        until(|| ros_live(n) == (i + 1).min(4) && ros_a0_dropped(n, g, c) == (i - 3).max(0));
    }
    assert_eq!(end(n, s, r, 4), 0);
    assert_eq!(cancel(n, c, g), 0);
    let account = with(n, |s| Ok(s.session.account())).unwrap();
    let expected_error = |rc| {
        let p = port();
        assert_eq!(ros_a0_result_wait(ctx, p, n, g, c, 900), 0);
        let (v, k) = decode(&host, p);
        assert_eq!(k, rc);
        host.views().close(v).unwrap();
    };
    let full: Vec<_> = (4..256).map(|_| account.reserve(1).unwrap()).collect();
    assert_eq!(ros_live(n), 256);
    expected_error(-34);
    drop(full);
    let keys = with(n, |state| {
        let mut keys = Vec::new();
        while state.items.len() < 256 {
            keys.push(state.put(())?)
        }
        Ok(keys)
    })
    .unwrap();
    expected_error(-34);
    for key in keys {
        assert_eq!(ros_release(n, key), 0)
    }
    result(n, c, g, 4);
    expected_error(-12);
    assert_eq!(ros_a0_dropped(n, g, c), 8);
    assert_eq!(ros_a0_release(n, g, c), 0);
    idle(n);

    let (g, r) = begin(n, c, s);
    let pending = port();
    assert_eq!(ros_a0_feedback_wait(ctx, pending, n, g, c, 160), 0);
    assert!(ports.cancel(pending));
    assert_eq!(cancel(n, c, g), 1);
    until(|| ros_a1_cancelling(n, r, s) == 1);
    assert_eq!(end(n, s, r, 4), -12);
    assert_eq!(end(n, s, r, 5), 0);
    result(n, c, g, 5);
    assert_eq!(ros_a0_release(n, g, c), 0);
    idle(n);
    assert!(ports.take_event(pending).is_none());
    let (stale, _right) = begin(n, c, s);
    let p = port();
    assert_eq!(ros_a0_result_wait(ctx, p, n, stale, c, 60), 0);
    let (v, k) = decode(&host, p);
    assert_eq!(k, -110);
    host.views().close(v).unwrap();
    type Fib = ros_env::action_tutorials_interfaces::action::Fibonacci;
    let fence = with(n, |state| {
        Ok(state.get::<actions::Remote<Fib>>(stale)?.drained.clone())
    })
    .unwrap();
    assert!(!fence.is_closed());
    let inflight = port();
    let blocked = port();
    assert_eq!(ros_a0_result_wait(ctx, inflight, n, stale, c, 30000), 0);
    assert_eq!(ros_a0_feedback_wait(ctx, blocked, n, stale, c, 30000), 0);
    until(|| ACTIVE.load(Acquire) == 2);
    assert_eq!(close(&host, n), 0);
    assert!(fence.is_closed());
    for p in [inflight, blocked] {
        let (v, k) = decode(&host, p);
        assert!(k < 0, "{k}");
        host.views().close(v).unwrap();
    }
    until(|| ACTIVE.load(Acquire) == 0);
    let (m, b, t) = open();
    let (fresh, right) = begin(m, b, t);
    assert_ne!(fresh, stale);
    assert_eq!(ros_a0_release(m, stale, b), -12);
    assert_eq!(end(m, t, right, 4), 0);
    result(m, b, fresh, 4);
    assert_eq!(ros_a0_release(m, fresh, b), 0);
    idle(m);
    assert_eq!(close(&host, m), 0);
    assert_eq!(host.views().live_view_count(), 0);
}
