use async_std::task::{block_on, sleep};
use auto_ros2::{frame::*, session::*};
use rclrs::{BeginAcceptedGoal, GoalStatusCode as Status, RequestedGoal};
use ros_env::{
    lab_interfaces::{action::*, srv::*},
    sensor_msgs::msg::rmw::{Image, PointCloud2, PointField},
};
use std::{
    sync::{
        atomic::{AtomicUsize, Ordering::*},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

#[allow(dead_code, unused_imports)]
mod schema {
    include!(env!("ROS_BINDINGS"));
}
use schema::{
    Ros_lab_interfaces_action_Measure as Action, Ros_lab_interfaces_srv_Scale as Service,
};
const WAIT: Duration = Duration::from_secs(2);
fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
fn open(name: &str) -> Session {
    Session::open(name, "/lab", vec![]).unwrap()
}
fn until(mut f: impl FnMut() -> bool) {
    let start = Instant::now();
    while !f() {
        assert!(start.elapsed() < WAIT, "condition timed out");
        thread::sleep(ms(5))
    }
}
fn image(size: usize, seed: u8) -> Image {
    Image {
        width: size as u32,
        height: 1,
        step: size as u32,
        encoding: "mono8".into(),
        data: vec![seed; size].as_slice().into(),
        ..Default::default()
    }
}

#[test]
fn deadlines_restart_and_late_response() {
    let mut server = open("server");
    let count = Arc::new(AtomicUsize::new(0));
    let n = count.clone();
    server
        .serve::<Service>("scale", move |r| {
            n.fetch_add(1, Relaxed);
            if r.input == 1 {
                thread::sleep(ms(180))
            }
            Scale_Response {
                output: r.input * 2,
            }
        })
        .unwrap();
    let mut client = open("client");
    let rpc = client.client::<Service>("scale").unwrap();
    let call = |input, t| block_on(rpc.call(Scale_Request { input }, t)).map(|r| r.output);
    assert_eq!(call(-2147483649, WAIT), Ok(-4294967298));
    assert_eq!(call(1, ms(60)), Err(Failure::DeadlineUnknown));
    assert_eq!(call(11, WAIT), Ok(22));
    assert_eq!(count.load(Relaxed), 3);
    server.close(WAIT).unwrap();
    assert_eq!(call(11, ms(90)), Err(Failure::DeadlineUnknown));
    let mut second = open("server");
    second
        .serve::<Service>("scale", |r| Scale_Response { output: -r.input })
        .unwrap();
    assert_eq!(call(11, WAIT), Ok(-11));
    client.close(WAIT).unwrap();
    assert_eq!(call(11, WAIT), Err(Failure::Closed));
}

#[test]
fn goal_identity_feedback_rejection_and_cancel_race() {
    let mut server = open("action_server");
    server
        .action_server::<Action, _>("measure", |request: RequestedGoal<Action>| async move {
            let count = request.goal().count;
            if count == 0 {
                return request.reject();
            }
            let result = Measure_Result {
                total: count as i64,
            };
            let active = match request.accept().begin() {
                BeginAcceptedGoal::Execute(a) => a,
                BeginAcceptedGoal::Cancel(c) => return c.cancelled_with(result),
            };
            sleep(ms(40)).await;
            active.publish_feedback(Measure_Feedback { current: count });
            if count < 0 {
                return active.aborted_with(result);
            }
            if active
                .unless_cancel_requested(sleep(ms(350)))
                .await
                .is_err()
            {
                if count == 1 {
                    active.reject_cancellation();
                } else {
                    let cancelling = active.begin_cancelling();
                    sleep(ms(40)).await;
                    if count == 2 {
                        return cancelling.cancelled_with(result);
                    }
                    return cancelling.succeeded_with(result);
                }
            }
            active.succeeded_with(result)
        })
        .unwrap();
    let client = open("action_client");
    let action = client.action::<Action>("measure").unwrap();
    block_on(async {
        let start = |count| action.start(Measure_Goal { count }, WAIT);
        assert!(matches!(start(0).await, Err(Failure::Rejected)));
        let failed = start(-1).await.unwrap();
        assert_eq!(failed.result(WAIT).await.unwrap().0, Status::Aborted);
        for (count, status) in [
            (1, Status::Succeeded),
            (2, Status::Cancelled),
            (3, Status::Succeeded),
        ] {
            let mut g = start(count).await.unwrap();
            assert_ne!(g.id, failed.id);
            assert_eq!(g.result(ms(5)).await, Err(Failure::DeadlineUnknown));
            assert_eq!(g.feedback(WAIT).await.unwrap().current, count);
            assert_eq!(g.cancel(WAIT).await.unwrap(), count != 1);
            let result = g.result(WAIT).await.unwrap();
            assert_eq!(
                result,
                (
                    status,
                    Measure_Result {
                        total: count as i64
                    }
                )
            );
            assert_eq!(g.result(WAIT).await.unwrap(), result);
        }
    });
}
#[test]
fn large_image_transfer_fallback_and_drain() {
    let mut a = open("images");
    let b = open("other");
    let q = Profile::default();
    let inbox = a
        .inbox::<Image>("images", q, 8 << 20, Overflow::Newest)
        .unwrap();
    let out = a.publisher::<Image>("images", q).unwrap();
    let wrong = b.publisher::<Image>("images", q).unwrap();
    until(|| out.matches().unwrap() == 1);
    let stats = &inbox.metrics;
    for size in [65536, 1 << 20, 4 << 20] {
        let start = Instant::now();
        let mut writer = Writer::new(&a, image(size, 15), stats).unwrap();
        assert_eq!(writer.publish(&wrong), Err(Failure::WrongSession));
        writer.write(|w| w[size - 1] = 42).unwrap();
        writer.publish(&out).unwrap();
        assert_eq!(writer.write(|_| ()), Err(Failure::Transferred));
        assert_eq!(writer.publish(&out), Err(Failure::Transferred));
        let frame = block_on(inbox.receive(WAIT)).unwrap();
        let address = |f: &Frame<Image>| {
            f.read(&a, |v| {
                let bytes = v.row(f.id(), 0).unwrap();
                assert_eq!(bytes.len(), size);
                assert_eq!((bytes[0], bytes[size - 1]), (15, 42));
                bytes.as_ptr() as usize
            })
            .unwrap()
        };
        let original = address(&frame);
        let retained = frame.retain(&a, true, Policy::Retain).unwrap();
        assert_eq!(frame.read(&b, |_| ()), Err(Failure::WrongSession));
        assert!(matches!(
            frame.retain(&a, false, Policy::BorrowOnly),
            Err(Failure::BorrowOnly)
        ));
        let copy = frame.retain(&a, false, Policy::CopyIfUnavailable).unwrap();
        let again = copy.retain(&a, false, Policy::CopyIfUnavailable).unwrap();
        let copied = address(&copy);
        assert_ne!(copied, original);
        drop(frame);
        block_on(sleep(ms(5)));
        assert_eq!(address(&retained), original);
        assert_eq!(address(&again), copied);
        eprintln!(
            "image bytes={size} send-receive-retain-copy-await={:?}",
            start.elapsed()
        );
    }
    assert_eq!(stats.copies.load(Relaxed), 3);
    assert_eq!(stats.copied_bytes.load(Relaxed), 65536 + (5 << 20));
    assert_eq!(stats.published.load(Relaxed), 3);
    assert_eq!(a.resident(), (0, 0));
    out.send(image(256, 1)).unwrap();
    let held = block_on(inbox.receive(WAIT)).unwrap();
    assert_eq!(a.close(WAIT), Err(Failure::ShutdownPending));
    assert_eq!(held.read(&a, |_| ()), Err(Failure::Closed));
    let reopened = open("images");
    assert_eq!(held.read(&reopened, |_| ()), Err(Failure::WrongSession));
    thread::spawn(move || drop(held)).join().unwrap();
    a.close(WAIT).unwrap();
    assert_eq!(stats.accepted.load(Acquire), stats.released.load(Acquire));
}

#[test]
fn queue_drops_and_cloud() {
    let mut s = open("queues");
    let q = Profile {
        depth: 2,
        ..Profile::default()
    };
    let first = s.inbox::<Image>("frames", q, 64, Overflow::Newest).unwrap();
    let last = s.inbox::<Image>("frames", q, 64, Overflow::Oldest).unwrap();
    let out = s.publisher::<Image>("frames", q).unwrap();
    until(|| out.matches().unwrap() == 2);
    for i in 1..=3 {
        out.send(image(32, i)).unwrap();
        until(|| last.metrics.accepted.load(Acquire) == i as usize);
    }
    until(|| first.metrics.refused.load(Acquire) == 1);
    assert_eq!(last.metrics.evicted.load(Relaxed), 1);
    for (inbox, seed) in [(&first, 1), (&last, 2)] {
        let frame = inbox.take().unwrap().unwrap();
        assert_eq!(
            frame.read(&s, |v| v.row(frame.id(), 0).unwrap()[0]),
            Ok(seed)
        );
    }
    let mut invalid = image(4, 0);
    invalid.encoding = "invalid".into();
    out.send(invalid).unwrap();
    out.send(image(65, 4)).unwrap();
    until(|| last.metrics.refused.load(Acquire) == 2);
    assert_eq!(last.metrics.invalid_layout.load(Acquire), 1);
    assert_eq!(last.metrics.over_budget.load(Acquire), 1);
    let inbox = s
        .inbox::<PointCloud2>("cloud", q, 1 << 20, Overflow::Newest)
        .unwrap();
    let cloud = s.publisher::<PointCloud2>("cloud", q).unwrap();
    until(|| cloud.matches().unwrap() == 1);
    cloud
        .send(PointCloud2 {
            width: 16384,
            height: 1,
            point_step: 4,
            row_step: 65536,
            fields: vec![PointField {
                name: "x".into(),
                datatype: 7,
                count: 1,
                ..Default::default()
            }]
            .as_slice()
            .into(),
            data: vec![42u8; 65536].as_slice().into(),
            ..Default::default()
        })
        .unwrap();
    let f = block_on(inbox.receive(WAIT)).unwrap();
    assert_eq!(f.read(&s, |v| v.row(f.id(), 0).unwrap()[65535]), Ok(42));
    drop(f);
    s.close(WAIT).unwrap();
    assert_eq!(s.resident(), (0, 0));
}

#[test]
fn remap_late_join_incompatible_and_close_timeout() {
    type Text = ros_env::std_msgs::msg::String;
    let mut s = Session::open(
        "writer",
        "/lab",
        vec!["--ros-args".into(), "-r".into(), "old:=new".into()],
    )
    .unwrap();
    s.log("testing ROS remap").unwrap();
    let sticky = Profile {
        transient_local: true,
        ..Profile::default()
    };
    let out = s.publisher::<Text>("old", sticky).unwrap();
    assert!(s
        .publisher::<Text>("bad", Profile { depth: 0, ..sticky })
        .is_err());
    out.send(Text {
        data: "ready".into(),
    })
    .unwrap();
    let mut receiver = open("reader");
    let (tx, rx) = std::sync::mpsc::channel();
    receiver
        .subscribe::<Text>("new", sticky, move |text| tx.send(text.data).unwrap())
        .unwrap();
    assert_eq!(rx.recv_timeout(WAIT).unwrap(), "ready");
    assert!(s.graph().unwrap().contains_key("/lab/new"));
    let incompatible = s.publisher::<Text>("new", Profile::sensor()).unwrap();
    let ticks = Arc::new(AtomicUsize::new(0));
    let seen = ticks.clone();
    s.timer(ms(20), move || {
        seen.fetch_add(1, Release);
        thread::sleep(ms(150))
    })
    .unwrap();
    until(|| ticks.load(Acquire) > 0);
    assert_eq!(incompatible.matches(), Ok(0));
    assert_eq!(s.close(ms(1)), Err(Failure::ShutdownPending));
    s.close(WAIT).unwrap();
    assert_eq!(out.send(Text::default()), Err(Failure::Closed));
}

#[test]
fn clock_jumps_and_parameter_constraints() {
    use ros_env::rosgraph_msgs::msg::Clock;
    let mut a = Session::open(
        "clocked",
        "/lab",
        vec![
            "--ros-args".into(),
            "-p".into(),
            "use_sim_time:=true".into(),
            "-p".into(),
            "gain:=7".into(),
        ],
    )
    .unwrap();
    let gain = a.integer("gain", 1, 0, 10).unwrap();
    assert_eq!(gain.get(), 7);
    assert!(gain.set(12).is_err());
    assert_eq!(gain.get(), 7);
    let b = open("simulator");
    let time = b.publisher::<Clock>("/clock", Profile::default()).unwrap();
    until(|| time.matches().unwrap() > 0);
    for sec in [8, 3, 18] {
        let mut clock = Clock::default();
        clock.clock.sec = sec;
        until(|| {
            time.send(clock.clone()).unwrap();
            a.now_ns().unwrap() == i64::from(sec) * 1_000_000_000
        });
    }
    let q = a
        .inbox::<Image>("paused", Profile::sensor(), 64, Overflow::Newest)
        .unwrap();
    let start = Instant::now();
    assert!(matches!(
        block_on(q.receive(ms(60))),
        Err(Failure::DeadlineUnknown)
    ));
    assert!(start.elapsed() < ms(500));
    assert_eq!(a.now_ns(), Ok(18_000_000_000));
}

#[test]
fn admitted_read_finishes_while_close_rejects_new_borrows() {
    let mut s = open("read_guard");
    let q = s
        .inbox::<Image>("data", Profile::default(), 65536, Overflow::Oldest)
        .unwrap();
    let p = s.publisher::<Image>("data", Profile::default()).unwrap();
    until(|| p.matches().unwrap() == 1);
    p.send(image(65536, 93)).unwrap();
    let frame = block_on(q.receive(WAIT)).unwrap();
    let worker = frame.clone();
    let (tx, rx) = std::sync::mpsc::sync_channel(0);
    let (end, done) = std::sync::mpsc::sync_channel(0);
    let job = thread::spawn(move || {
        worker.read_owned(|v| {
            tx.send(()).unwrap();
            done.recv_timeout(WAIT).unwrap();
            v.row(worker.id(), 0).unwrap()[65535]
        })
    });
    rx.recv_timeout(WAIT).unwrap();
    assert_eq!(s.close(WAIT), Err(Failure::ShutdownPending));
    assert_eq!(frame.read_owned(|_| ()), Err(Failure::Closed));
    drop(frame);
    assert_eq!(q.metrics.released.load(Acquire), 0);
    end.send(()).unwrap();
    assert_eq!(job.join().unwrap(), Ok(93));
    assert_eq!(q.metrics.released.load(Acquire), 1);
    s.close(WAIT).unwrap();
}
