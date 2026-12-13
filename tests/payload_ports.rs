//! Installed payload shims and ownership transitions.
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
#[test]
fn lifetime() {
    type Nested = ros_env::payload_interfaces::msg::rmw::Nested;
    let host = ForeignStubTable::new(1);
    let ports = host.completion_ports();
    let ctx = host.event_host_ctx();
    let n = ros_open("ownership", "/payload");
    let output = ros_bind(n, "numbers", 2, 1);
    let input = ros_bind(n, "numbers", 3, 1);
    assert!(output > 0 && input > 0);
    let p = ports.register_event("discovery");
    assert_eq!(ros_p2_ready(ctx, p, n, output, 1200), 0);
    assert!(scalar(&host, p) > 0);
    let mut bytes = [0; 4];
    let key = ros_v2_msg_new0(n, 1);
    let wrong = ros_v8_msg_new8(n, 4);
    let draft = ros_p2_start(n, output);
    assert_eq!(ros_p2_field0(n, draft, wrong), -12);
    assert_eq!(ros_v_write(n, wrong, 0, &[42]), 0);
    assert_eq!(ros_v_release(n, wrong), 0);
    assert_eq!(ros_v_write(n, key, 1, &[1, -1]), -74);
    assert_eq!(ros_v_read(n, key, 0, &mut bytes), 0);
    assert_eq!(bytes, [0; 4]);
    assert_eq!(ros_v_write(n, key, 0, &[0, 0, 128, 63]), 0);
    assert_eq!(ros_p2_field0(n, draft, key), 0);
    let addr = payload::address(n, key).unwrap();
    let rc = commit_with::<Nested>(n, draft, output, 1, |_, msg| {
        assert_eq!(msg.packet.values.as_ptr() as usize, addr);
        assert_eq!(&msg.packet.values[..], &[1.0f32]);
        Err(Failure::Disconnected)
    });
    assert_eq!(rc, -107);
    assert_eq!(ros_v_write(n, key, 0, &[0]), -32);
    assert_eq!(ros_live(n), 0);
    let send = || {
        let k = ros_v2_msg_new0(n, 1);
        assert_eq!(ros_v_write(n, k, 0, &[0, 0, 128, 63]), 0);
        let d = ros_p2_start(n, output);
        assert_eq!(ros_p2_field0(n, d, k), 0);
        assert_eq!(ros_p2_send(n, d, output), 0);
    };
    let wait = || {
        let p = ports.register_event("numeric");
        assert_eq!(ros_s3_wait(ctx, p, n, input, 1400), 0);
        p
    };
    let early = wait();
    assert!(ports.cancel(early));
    send();
    until(|| ACTIVE.load(Acquire) == 0 && ros_live(n) == 0);
    let late = wait();
    send();
    until(|| ports.wait_events(&[late], Duration::from_millis(10)) == EventWait::Published);
    assert_eq!(ros_live(n), 1);
    assert!(ports.cancel(late));
    until(|| ros_live(n) == 0);
    let (v, k) = {
        let p = wait();
        send();
        decode(&host, p)
    };
    let abandoned = ros_s3_get0(n, k);
    assert!(abandoned > 0);
    host.views().close(v).unwrap();
    assert_eq!(ros_v_read(n, abandoned, 0, &mut bytes), -12);
    assert_eq!(ros_live(n), 0);
    let (v, k) = {
        let p = wait();
        send();
        decode(&host, p)
    };
    let outer = ros_s3_get0(n, k);
    assert_eq!(ros_s3_check(n, k), 0);
    host.views().close(v).unwrap();
    assert_eq!(ros_v_write(n, outer, 0, &[2]), -95);
    assert_eq!(ros_v_read(n, outer, 1, &mut bytes), -74);
    assert_eq!(ros_v_len(n, outer, 1), -12);
    let shared = ros_v_retain(n, outer, 0);
    assert_eq!(ros_v_same(n, outer, shared), 1);
    assert_eq!(ros_live(n), 1);
    assert_eq!(ros_v_retention(n, 0), 0);
    assert_eq!(ros_v_retain(n, outer, 0), -95);
    let fallback = ros_v_retain(n, outer, 1);
    assert_eq!(ros_v_same(n, outer, fallback), 0);
    assert_eq!(ros_live(n), 2);
    let copy = ros_v_retain(n, fallback, 2);
    assert_eq!(ros_v_copies(n), 2);
    assert_eq!(ros_v_copied_bytes(n), 8);
    assert_eq!(ros_v_release(n, outer), 0);
    assert_eq!(ros_v_release(n, outer), -12);
    assert_eq!(ros_v_release(n, fallback), 0);
    assert_eq!(ros_v_read(n, shared, 0, &mut bytes), 0);
    assert_eq!(bytes, [0, 0, 128, 63]);
    assert_eq!(ros_v_read(n, copy, 0, &mut bytes), 0);
    let camera = ros_bind(n, "frame", 8, 1);
    let frames = ros_bind(n, "frame", 9, 1);
    let matched = ports.register_event("matched");
    assert_eq!(ros_p8_ready(ctx, matched, n, camera, 1200), 0);
    assert!(scalar(&host, matched) > 0);
    let p = ports.register_event("frame");
    assert_eq!(ros_s9_wait(ctx, p, n, frames, 1200), 0);
    let image = ros_v8_msg_new8(n, 6);
    assert_eq!(ros_v_write(n, image, 0, &[1, 2, 99, 3, 4, 98]), 0);
    let d = ros_p8_start(n, camera);
    assert_eq!(
        [
            ros_p8_field0(n, d, 0),
            ros_p8_field1(n, d, 0),
            ros_p8_field2(n, d, ""),
            ros_p8_field3(n, d, 2),
            ros_p8_field4(n, d, 2),
            ros_p8_field5(n, d, "mono8"),
            ros_p8_field6(n, d, 0),
            ros_p8_field7(n, d, 3),
            ros_p8_field8(n, d, image),
            ros_p8_send(n, d, camera)
        ],
        [0; 10]
    );
    let (v, key) = decode(&host, p);
    let handle = ros_s9_get8(n, key);
    assert_eq!(ros_s9_check(n, key), 0);
    host.views().close(v).unwrap();
    let mut row = [0; 2];
    assert_eq!(ros_v_row(n, handle, 1, &mut row), 0);
    assert_eq!(row, [3, 4]);
    assert_eq!(ros_v_row(n, handle, 2, &mut row), -74);
    assert_eq!(ros_v_drop(n, handle, 2, 6), -12);
    assert_eq!(ros_v_drop(n, handle, 1, 5), -12);
    assert_eq!(ros_v_drop(n, handle, 1, 6), 0);
    let a = with(n, |s| Ok(s.session.account())).unwrap();
    // Synchronize two contenders for the final charge. The winner holds
    // its reservation until both attempts have returned.
    let race = || {
        let gate = std::sync::Barrier::new(3);
        let results = std::thread::scope(|scope| {
            let go = || {
                gate.wait();
                a.reserve(1)
            };
            let x = scope.spawn(go);
            let y = scope.spawn(go);
            gate.wait();
            [x.join().unwrap(), y.join().unwrap()]
        });
        assert_eq!(results.iter().filter(|r| r.is_ok()).count(), 1);
        assert_eq!(
            results
                .iter()
                .filter(|r| matches!(r, Err(Failure::ResourceLimit)))
                .count(),
            1
        );
        results
    };
    let count: Vec<_> = (2..255).map(|_| a.reserve(1).unwrap()).collect();
    let winner = race();
    assert_eq!(ros_live(n), 256);
    assert_eq!(ros_v2_msg_new0(n, 1), -34);
    assert_eq!(ros_v_retain(n, copy, 2), -34);
    drop(winner);
    drop(count);
    let fill = a.reserve((64 << 20) - ros_bytes(n) as usize - 1).unwrap();
    let winner = race();
    assert_eq!(ros_bytes(n), 64 << 20);
    assert_eq!(ros_v2_msg_new0(n, 1), -34);
    assert_eq!(ros_v_retain(n, copy, 2), -34);
    drop(winner);
    drop(fill);
    assert_eq!(ros_live(n), 2);

    let client = ros_bind(n, "observe", 0, 1);
    let server = ros_bind(n, "observe", 1, 1);
    assert!(client > 0 && server > 0);
    let field = ros_v0_goal_new0(n, 1);
    let d = ros_a0_goal_start(n, client);
    assert_eq!(ros_a0_goal_field0(n, d, field), 0);
    let submit = || {
        let p = ports.register_event("begin");
        assert_eq!(ros_a0_begin(ctx, p, n, d, client, 1200), 0);
        p
    };
    let take = |ms| {
        let p = ports.register_event("take");
        assert_eq!(ros_a1_take_wait(ctx, p, n, server, ms), 0);
        p
    };
    // No goal can be sent if even its UUID cannot be held.
    let fill = a.reserve((64 << 20) - ros_bytes(n) as usize - 15).unwrap();
    let (v, err) = decode(&host, submit());
    assert_eq!(err, -34);
    host.views().close(v).unwrap();
    drop(fill);
    let (v, missing) = decode(&host, take(90));
    assert_eq!(missing, -110);
    host.views().close(v).unwrap();
    assert_eq!(ros_v_write(n, field, 0, &[0, 0, 128, 63]), 0);
    let p = take(1400);
    let begin = submit();
    let (v, k) = decode(&host, p);
    assert!(k > 0, "{k}");
    let right = ros_a1_claim(n, k, server);
    host.views().close(v).unwrap();
    let p = ports.register_event("accept");
    assert_eq!(ros_a1_accept(ctx, p, n, right, server), 0);
    assert_eq!(scalar(&host, p), 0);
    let (v, k) = decode(&host, begin);
    let goal = ros_a0_claim(n, k, client);
    assert!(goal > 0);
    host.views().close(v).unwrap();
    let d = ros_a1_result_start(n, server);
    let result = ros_v1_result_new0(n, 1);
    assert_eq!(ros_v_write(n, result, 0, &[0, 0, 0, 64]), 0);
    assert_eq!(ros_a1_result_field0(n, d, result), 0);
    let p = ports.register_event("finish");
    assert_eq!(ros_a1_result_succeed(ctx, p, n, d, server, right), 0);
    assert_eq!(scalar(&host, p), 0);
    let p = ports.register_event("result");
    assert_eq!(ros_a0_result_wait(ctx, p, n, goal, client, 1200), 0);
    let (v, k) = decode(&host, p);
    assert_eq!(ros_a0_status(n, k), 4);
    let weak = with(n, |s| Ok(Arc::downgrade(&s.get::<Reading>(k)?.message))).unwrap();
    let read = ros_a0_result_get0(n, k);
    assert_eq!(ros_a0_result_check(n, k), 0);
    host.views().close(v).unwrap();
    assert_eq!(ros_v_read(n, read, 0, &mut bytes), 0);
    assert_eq!(bytes, [0, 0, 0, 64]);
    assert!(weak.upgrade().is_some());
    assert_eq!(ros_live(n), 3);
    assert_eq!(ros_v_release(n, read), 0);
    assert_eq!(ros_live(n), 2);
    assert!(weak.upgrade().is_none());
    assert!(!ros_a0_uuid(n, goal, client).is_empty());
    assert_eq!(ros_a0_release(n, goal, client), 0);
    let state = nodes().lock().unwrap().get(&n).unwrap().clone();
    assert_eq!(close(&host, n), -16);
    assert_eq!(ros_v_read(n, shared, 0, &mut bytes), -1);
    assert_eq!(ros_v_release(n, shared), 0);
    assert_eq!(ros_v_release(n, copy), 0);
    assert_eq!(close(&host, n), 0);
    assert_eq!(state.lock().unwrap().session.resident(), (0, 0));
    assert_eq!(host.views().live_view_count(), 0);
}
