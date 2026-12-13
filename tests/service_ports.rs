//! Cancellation and reply lifetime on the installed service and sensor shim.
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
    let key = ros_p3_start(n, p);
    assert!(key > 0);
    assert_eq!(ros_p3_field0(n, key, text), 0);
    assert_eq!(ros_p3_send(n, key, p), 0);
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

fn submit(node: i32, client: i32, a: i64) -> i32 {
    let draft = ros_c0_start(node, client);
    assert_eq!(ros_c0_field0(node, draft, a), 0);
    assert_eq!(ros_c0_field1(node, draft, 1), 0);
    let pending = ros_c0_submit(node, draft, client, 2000);
    assert!(pending > 0);
    pending
}
fn ticket(host: &ForeignStubTable, port: u64) -> (u64, i32) {
    let ports = host.completion_ports();
    until(|| ports.wait_events(&[port], Duration::from_millis(10)) == EventWait::Published);
    let PortValue::View(v) = ports.take_event(port).unwrap() else {
        panic!("ticket")
    };
    let data = host.views().to_bytes(v).unwrap();
    assert_eq!(data[4], 0);
    (v, i32::from_le_bytes(data[..4].try_into().unwrap()))
}
fn take(host: &ForeignStubTable, n: i32, s: i32, expected: i64) -> i32 {
    let p = host.completion_ports().register_event("take");
    assert_eq!(ros_h1_wait(host.event_host_ctx(), p, n, s, 1500), 0);
    let (v, key) = ticket(host, p);
    assert_eq!(ros_h1_get0(n, key), expected);
    let right = ros_h1_claim(n, key, s);
    assert!(right > 0);
    assert_eq!(ros_h1_claim(n, key, s), -12);
    host.views().close(v).unwrap();
    right
}
fn answer(n: i32, s: i32, right: i32, value: i64) {
    let d = ros_h1_start(n, s);
    assert_eq!(ros_h1_send(n, d, s, right), -12);
    assert_eq!(ros_h1_field0(n, d, value), 0);
    assert_eq!(ros_h1_send(n, d, s, right), 0);
    assert_eq!(ros_h1_send(n, d, s, right), -12);
}
#[test]
fn isolation() {
    let host = ForeignStubTable::new(1);
    let ports = host.completion_ports();
    let ctx = host.event_host_ctx();
    let open = |ns: &str| {
        let n = ros_open("scoped", ns);
        let s = ros_bind(n, "same", 1, 1);
        let c = ros_bind(n, "same", 0, 1);
        assert!(c > 0 && s > 0);
        (n, s, c)
    };
    let wait = |n, c, pending| {
        let port = ports.register_event("call");
        assert_eq!(ros_c0_wait(ctx, port, n, c, pending), 0);
        port
    };
    let (n, s, c) = open("/left");
    let (m, t, b) = open("/right");
    let output = ros_bind(n, "noise", 3, 1);
    let input = ros_bind_depth(n, "noise", 4, 1, 1);
    assert!(match_output::<Native>(n, output, 1500).unwrap() > 0);
    send(n, output, "first");
    until(|| ros_live(n) == 1);
    let other = wait(m, b, submit(m, b, -13));
    let request = wait(n, c, submit(n, c, 41));
    let r = take(&host, n, s, 41);
    let u = take(&host, m, t, -13);
    let wrong = ros_h1_start(m, t);
    assert_eq!(ros_h1_field0(m, wrong, 99), 0);
    assert_eq!(ros_h1_send(m, wrong, t, r), -12);
    assert_eq!(ros_release(m, wrong), 0);
    send(n, output, "full");
    until(|| ros_s4_drops(n, input) == 1);
    answer(n, s, r, 42);
    let (view, key) = ticket(&host, request);
    assert_eq!(ros_c0_get0(n, key), 42);
    host.views().close(view).unwrap();
    assert!(ports.cancel(other));
    answer(m, t, u, -12);
    until(|| ros_live(m) == 0);
    assert!(ports.take_event(other).is_none());
    let late = wait(m, b, submit(m, b, 98));
    let permit = take(&host, m, t, 98);
    answer(m, t, permit, 99);
    until(|| ports.wait_events(&[late], Duration::from_millis(10)) == EventWait::Published);
    assert!(ports.cancel(late));
    assert_eq!(ros_live(m), 0);
    assert_eq!(ros_release(n, input), 0);
    assert_eq!(ros_live(n), 0);
    assert_eq!(ros_bytes(n), 0);
    assert_eq!(ros_bytes(m), 0);
    // Close with one issued right and one delivered, unclaimed request.
    // Neither client may receive a synthetic successful answer.
    type Add = ros_env::example_interfaces::srv::rmw::AddTwoInts;
    let activity = with(n, |state| {
        Ok(state.get::<services::Host<Add>>(s)?.activity.clone())
    })
    .unwrap();
    let first = wait(n, c, submit(n, c, 7));
    let stale = take(&host, n, s, 7);
    let second = wait(n, c, submit(n, c, 8));
    let unread = ports.register_event("unclaimed");
    assert_eq!(ros_h1_wait(ctx, unread, n, s, 1500), 0);
    until(|| ports.wait_events(&[unread], Duration::from_millis(10)) == EventWait::Published);
    assert_eq!(activity.active.load(Acquire), 2);
    assert_eq!(close(&host, n), -16);
    until(|| activity.active.load(Acquire) == 0);
    assert_eq!(
        activity.started.load(Acquire),
        activity.released.load(Acquire)
    );
    for p in [first, second] {
        until(|| ports.wait_events(&[p], Duration::from_millis(10)) == EventWait::Published);
        let PortValue::View(v) = ports.take_event(p).unwrap() else {
            panic!("error ticket")
        };
        assert_eq!(host.views().at(v, 4).unwrap(), 1);
        host.views().close(v).unwrap();
    }
    assert!(ports.cancel(unread));
    assert_eq!(close(&host, n), 0);

    let abandoned = submit(m, b, 10);
    let a = take(&host, m, t, 10);
    let wrong_server = ros_bind(m, "other", 1, 1);
    assert_eq!(ros_h1_abandon(m, wrong_server, a), -12);
    assert_eq!(ros_h1_abandon(m, t, b), -12);
    assert_eq!(ros_h1_abandon(m, t, a), 0);
    assert_eq!(ros_h1_abandon(m, t, a), -12);
    assert_eq!(code(services::take::<Add>(m, t, 50)), -107);
    assert_eq!(ros_release(m, abandoned), 0);
    until(|| ros_live(m) == 0);
    assert_eq!(close(&host, m), 0);
    let (new, service, client) = open("/left");
    let again = wait(new, client, submit(new, client, 6));
    let right = take(&host, new, service, 6);
    let d = ros_h1_start(new, service);
    assert_eq!(ros_h1_field0(new, d, 0), 0);
    assert_eq!(ros_h1_send(new, d, service, stale), -12);
    assert_eq!(ros_release(new, d), 0);
    answer(new, service, right, 7);
    let (v, k) = ticket(&host, again);
    assert_eq!(ros_c0_get0(new, k), 7);
    host.views().close(v).unwrap();
    assert_eq!(host.views().live_view_count(), 0);
    assert_eq!(ros_live(new), 0);
    assert_eq!(ros_bytes(new), 0);
    // Admission starts at submission. Waiting on an admitted key must
    // not request a second slot even while the other 63 are occupied.
    let missing = ros_bind(new, "absent", 0, 1);
    let begin = |ms| {
        let d = ros_c0_start(new, missing);
        assert_eq!(ros_c0_field0(new, d, 1), 0);
        assert_eq!(ros_c0_field1(new, d, 2), 0);
        let result = ros_c0_submit(new, d, missing, ms);
        if result < 1 {
            // Match the generated submit wrapper. Admission failure precedes
            // ownership transfer, so the unsent draft still belongs to us.
            assert_eq!(ros_release(new, d), 0);
            assert_eq!(ros_release(new, d), -12);
        }
        result
    };
    let mut pending: Vec<_> = (0..64).map(|_| begin(30000)).collect();
    assert!(pending.iter().all(|k| *k > 0));
    assert_eq!(ACTIVE.load(Acquire), 64);
    assert_eq!(begin(30000), -34);
    assert_eq!(ros_live(new), 64);
    for key in pending.drain(..) {
        assert_eq!(ros_release(new, key), 0);
    }
    until(|| ACTIVE.load(Acquire) == 0 && ros_bytes(new) == 0);
    let expired = begin(30);
    assert!(expired > 0);
    until(|| ACTIVE.load(Acquire) == 0 && ros_live(new) == 0);
    assert_eq!(ros_release(new, expired), 0);
    let call = submit(new, client, 20);
    for _ in 0..63 {
        pending.push(begin(30000));
    }
    let active = wait(new, client, call);
    assert_eq!(ACTIVE.load(Acquire), 64);
    for key in pending {
        assert_eq!(ros_release(new, key), 0);
    }
    until(|| ACTIVE.load(Acquire) == 1);
    let auth = take(&host, new, service, 20);
    answer(new, service, auth, 21);
    let (v, k) = ticket(&host, active);
    assert_eq!(ros_c0_get0(new, k), 21);
    host.views().close(v).unwrap();
    until(|| ACTIVE.load(Acquire) == 0 && ros_bytes(new) == 0);
    assert_eq!(close(&host, new), 0);
}
