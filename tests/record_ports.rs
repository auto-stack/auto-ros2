//! Negative and late paths on the actual generated Batch shim.
use super::*;
use ace_av_core::foreign_exec::{EventWait, ForeignStubTable};
use ace_foreign_contract::PortValue;
use ros_env::record_interfaces::msg::rmw::Batch as Native;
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

#[test]
fn bad_offsets() {
    let host = ForeignStubTable::new(1);
    let n = ros_open("reject", "/records");
    let p = ros_bind(n, "bad", 2, 1);
    let sub = ros_bind(n, "bad", 3, 1);
    assert_eq!(match_output::<Native>(n, p, 1200), Ok(1));
    for (offsets, values) in [
        (&[1, 2][..], &[4, 5][..]),
        (&[0, 2], &[4]),
        (&[0, 2], &[4, 5, 6]),
    ] {
        let key = ros_p2_start(n, p);
        assert_eq!(ros_p2_field0_block0(n, key, 0, 2, offsets), 0);
        assert_eq!(
            ros_p2_field0_block1(n, key, 0, values.len() as i32, values),
            0
        );
        assert_eq!(ros_p2_field0(n, key), -74);
        assert_eq!(ros_p2_send(n, key, p), -12);
        assert_eq!(ros_release(n, key), 0);
    }
    let key = ros_p2_start(n, p);
    assert_eq!(ros_p2_field0_block0(n, key, 0, 2, &[0]), 0);
    assert_eq!(ros_p2_field0_block0(n, key, 0, 2, &[2]), -74);
    assert_eq!(ros_release(n, key), 0);
    let path = "record_interfaces/msg/Batch.rows[].cells";
    for offsets in [[0, 2, 1], [0, 1, i32::MIN]] {
        assert_eq!(
            columns::offsets(path, &offsets, 2, false, 65536, Some(&mut 0)),
            Err(Failure::InvalidLayout)
        );
    }
    assert_eq!(
        columns::checked(path, usize::MAX, 2),
        Err(Failure::ResourceLimit)
    );
    assert_eq!(code(receive::<Native>(n, sub, 100)), -110);
    assert_eq!((ros_live(n), ros_bytes(n)), (0, 0));
    assert_eq!(close(&host, n), 0);
}

#[test]
fn residency() {
    let host = ForeignStubTable::new(1);
    let n = ros_open("resident", "/records");
    let p = ros_bind(n, "reserve", 2, 1);
    let sub = ros_bind(n, "reserve", 3, 1);
    assert_eq!(match_output::<Native>(n, p, 1200), Ok(1));
    let account = with(n, |s| Ok(s.session.account())).unwrap();
    let a = ros_p2_start(n, p);
    let b = ros_p2_start(n, p);
    assert_eq!(ros_live(n), 2);
    let resident = account
        .reserve((64 << 20) - ros_bytes(n) as usize - 16)
        .unwrap();
    std::thread::scope(|scope| {
        let pending = scope.spawn(|| ros_p2_field0_block0(n, a, 0, 2, &[0, 2]));
        assert_eq!(ros_p2_field0_block0(n, b, 0, 2, &[0, 2]), 0);
        assert_eq!(pending.join().unwrap(), 0);
    });
    assert_eq!(ros_bytes(n), 64 << 20);
    assert_eq!(ros_p2_field0_block1(n, a, 0, 2, &[3, 5]), -34);
    assert_eq!(ros_p2_send(n, a, p), -12);
    assert_eq!(ros_release(n, b), 0);
    assert_eq!(ros_release(n, a), 0);
    drop(resident);
    assert_eq!((ros_live(n), ros_bytes(n)), (0, 0));
    assert_eq!(code(receive::<Native>(n, sub, 100)), -110);

    let ports = host.completion_ports();
    for stop_early in [true, false] {
        let wait = ports.register_event("sample");
        assert_eq!(ros_s3_wait(host.event_host_ctx(), wait, n, sub, 1000), 0);
        with(n, |s| s.get::<Output<Native>>(p)?.send(Native::default())).unwrap();
        until(|| ports.wait_events(&[wait], Duration::from_millis(10)) == EventWait::Published);
        let PortValue::View(id) = ports.take_event(wait).unwrap() else {
            panic!("ticket expected")
        };
        let bytes = host.views().to_bytes(id).unwrap();
        assert_eq!(bytes[4], 0);
        let key = i32::from_le_bytes(bytes[..4].try_into().unwrap());
        assert_eq!(ros_s3_get0_block0_size(n, key), 2);
        let mut offsets = [-1; 2];
        assert_eq!(ros_s3_get0_block0(n, key, 0, &mut offsets), 0);
        assert_eq!(offsets, [0, 2]);
        if !stop_early {
            let mut values = [-1; 2];
            assert_eq!(ros_s3_get0_block1(n, key, 0, &mut values), 0);
            assert_eq!(values, [0, 0]);
        }
        assert_eq!(ros_live(n), 1);
        host.views().close(id).unwrap();
        assert_eq!(ros_s3_check(n, key), -12);
        assert_eq!((ros_live(n), ros_bytes(n)), (0, 0));
    }
    assert_eq!(host.views().live_view_count(), 0);
    assert_eq!(close(&host, n), 0);
}
