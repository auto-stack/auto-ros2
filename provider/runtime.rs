//! auto-ffi provider auto_ros2/1 target=x86_64-unknown-linux-gnu profile=ros2-humble.v1
// auto-ffi dep rclrs =0.8.0
// auto-ffi dep ros-env =0.3.0
// auto-ffi dep async-std =1.13.2

use rclrs::{BeginAcceptedGoal, RequestedGoal};
use ros_env::{
    example_interfaces::srv::*,
    lab_interfaces::{action::*, msg::Sample, srv::*},
    sensor_msgs::msg::rmw::{Image, PointCloud2},
};
use schema::{
    Ros_lab_interfaces_action_Measure as MeasureType, Ros_lab_interfaces_srv_Scale as ScaleType,
};

// auto-ffi fn ros_publisher symbol=ros2.publisher.v1 form=pure ret=i32
pub fn ros_publisher(node: i32, name: &str, kind: i32, flags: i32) -> i32 {
    code(with(node, |s| {
        let q = profile(flags, 3)?;
        match kind {
            1 => s.put(s.session.publisher::<Image>(name, q)?),
            2 => s.put(s.session.publisher::<PointCloud2>(name, q)?),
            3 => s.put(s.session.publisher::<Sample>(name, q)?),
            _ => Err(Failure::InvalidLayout),
        }
    }))
}
// auto-ffi fn ros_sample symbol=ros2.sample.v1 form=pure ret=i32
pub fn ros_sample(node: i32, key: i32, delta: i32, offset: i64) -> i32 {
    code(with(node, |s| {
        s.get::<Output<Sample>>(key)?.send(Sample {
            delta,
            offset,
            ..Default::default()
        })?;
        Ok(0)
    }))
}
// auto-ffi fn ros_subscribe symbol=ros2.subscribe.v1 form=pure ret=i32
pub fn ros_subscribe(node: i32, name: &str, kind: i32, flags: i32) -> i32 {
    code(with(node, |s| {
        let q = profile(flags, 3)?;
        match kind {
            1 => {
                let inbox = s
                    .session
                    .inbox::<Image>(name, q, 64 << 20, Overflow::Oldest)?;
                s.put(Arc::new(inbox))
            }
            2 => {
                let inbox = s
                    .session
                    .inbox::<PointCloud2>(name, q, 64 << 20, Overflow::Oldest)?;
                s.put(Arc::new(inbox))
            }
            3 => {
                let (tx, rx) = async_std::channel::bounded::<i64>(3);
                let metrics = Arc::new(Metrics::default());
                let m = metrics.clone();
                s.session.subscribe::<Sample>(name, q, move |msg| {
                    if tx.try_send(msg.offset).is_err() {
                        m.refused.fetch_add(1, Relaxed);
                    } else {
                        m.accepted.fetch_add(1, Relaxed);
                    }
                })?;
                s.put(Rx { queue: rx, metrics })
            }
            _ => Err(Failure::InvalidLayout),
        }
    }))
}
// auto-ffi fn ros_ready symbol=ros2.ready.v1 form=complete_event
pub fn ros_ready(ctx: i64, port: u64, node: i32, key: i32, ms: i32) -> i32 {
    event(Completion::Scalar, ctx, port, move || {
        let start = std::time::Instant::now();
        let t = budget(ms)?;
        loop {
            let n = with(node, |s| {
                if let Ok(p) = s.get::<Output<Image>>(key) {
                    p.matches()
                } else if let Ok(p) = s.get::<Output<PointCloud2>>(key) {
                    p.matches()
                } else {
                    s.get::<Output<Sample>>(key)?.matches()
                }
            })?;
            if n > 0 {
                return Ok(n as i32);
            }
            if start.elapsed() >= t {
                return Err(Failure::DeadlineUnknown);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    })
}
// auto-ffi fn ros_receive symbol=ros2.receive.v1 form=complete_event ret=view
pub fn ros_receive(ctx: i64, port: u64, node: i32, key: i32, ms: i32) -> i32 {
    event(Completion::Frame(node), ctx, port, move || {
        let t = budget(ms)?;
        if let Ok(q) = with(node, |s| s.get::<Arc<Inbox<Image>>>(key).cloned()) {
            let f = block_on(q.receive(t))?;
            with(node, |s| s.put(f))
        } else {
            let q = with(node, |s| s.get::<Arc<Inbox<PointCloud2>>>(key).cloned())?;
            let f = block_on(q.receive(t))?;
            with(node, |s| s.put(f))
        }
    })
}
// auto-ffi fn ros_retain symbol=ros2.retain.v1 form=pure ret=i32
pub fn ros_retain(node: i32, key: i32, policy: i32) -> i32 {
    code(with(node, |s| {
        let rule = match policy {
            0 => Policy::Retain,
            1 => Policy::CopyIfUnavailable,
            2 => Policy::BorrowOnly,
            _ => return Err(Failure::Rejected),
        };
        if let Ok(f) = s.get::<Frame<Image>>(key) {
            s.put(f.retain(&s.session, policy == 0, rule)?)
        } else {
            s.put(
                s.get::<Frame<PointCloud2>>(key)?
                    .retain(&s.session, policy == 0, rule)?,
            )
        }
    }))
}
// auto-ffi fn ros_forward symbol=ros2.forward.v1 form=pure ret=i32
pub fn ros_forward(node: i32, key: i32, publisher: i32) -> i32 {
    code(with(node, |s| {
        if let Ok(f) = s.get::<Frame<Image>>(key) {
            f.forward(&s.session, s.get(publisher)?)?
        } else {
            s.get::<Frame<PointCloud2>>(key)?
                .forward(&s.session, s.get(publisher)?)?
        }
        Ok(0)
    }))
}
mod meter;
fn batch<M: Payload>(f: &Frame<M>, s: &Session, row: i32, field: &str) -> Result<i32> {
    meter::BATCHES.fetch_add(1, Relaxed);
    let y = usize::try_from(row).map_err(|_| Failure::InvalidLayout)?;
    f.read(s, |v| {
        let bytes = v.row(f.id(), y).map_err(|_| Failure::InvalidLayout)?;
        if field.is_empty() {
            return Ok(bytes
                .iter()
                .fold(0i32, |n, b| n.wrapping_add(i32::from(*b))));
        }
        // Bounded scratch for numeric conversion. Never expose a pointer to Auto.
        if v.shape().width > 4096 {
            return Err(Failure::ResourceLimit);
        }
        let mut col = vec![0.; v.shape().width];
        v.column(f.id(), field, 0, y..y + 1, &mut col)
            .map_err(|_| Failure::InvalidLayout)?;
        Ok(col.iter().sum::<f64>() as i32)
    })?
}
// auto-ffi fn ros_row_sum symbol=ros2.row_sum.v1 form=pure ret=i32
pub fn ros_row_sum(node: i32, key: i32, row: i32, field: &str) -> i32 {
    code(with(node, |s| {
        if let Ok(f) = s.get::<Frame<Image>>(key) {
            batch(f, &s.session, row, field)
        } else {
            batch(s.get::<Frame<PointCloud2>>(key)?, &s.session, row, field)
        }
    }))
}
// auto-ffi fn ros_image symbol=ros2.image.v1 form=pure ret=i32
pub fn ros_image(node: i32, width: i32, height: i32) -> i32 {
    code(with(node, |s| {
        if width <= 0 || height <= 0 || i64::from(width) * i64::from(height) > (64 << 20) {
            return Err(Failure::ResourceLimit);
        }
        let msg = Image {
            height: height as u32,
            width: width as u32,
            step: width as u32,
            encoding: "mono8".into(),
            data: rclrs::rosidl_runtime_rs::Sequence::new((width * height) as usize),
            ..Default::default()
        };
        s.put(Writer::new(&s.session, msg, &s.meter)?)
    }))
}
// auto-ffi fn ros_fill symbol=ros2.fill.v1 form=pure ret=i32
pub fn ros_fill(node: i32, key: i32, byte: i32) -> i32 {
    code(with(node, |s| {
        let byte = u8::try_from(byte).map_err(|_| Failure::InvalidLayout)?;
        let w = s
            .items
            .get_mut(&key)
            .and_then(|v| v.downcast_mut::<Writer<Image>>())
            .ok_or(Failure::Transferred)?;
        w.write(|b| b.fill(byte))?;
        Ok(0)
    }))
}
// auto-ffi fn ros_publish symbol=ros2.publish.v1 form=pure ret=i32
pub fn ros_publish(node: i32, key: i32, publisher: i32) -> i32 {
    code(with(node, |s| {
        s.get::<Output<Image>>(publisher)?;
        let mut w = s.take::<Writer<Image>>(key)?;
        w.publish(s.get(publisher)?)?;
        Ok(0)
    }))
}
// auto-ffi fn ros_stat symbol=ros2.stat.v1 form=pure ret=i32
pub fn ros_stat(node: i32, key: i32, metric: i32) -> i32 {
    code(with(node, |s| {
        if metric == 0 {
            return Ok(s.session.resident().0 as i32);
        }
        if metric == 1 {
            return Ok(s.session.resident().1 as i32);
        }
        let m = if key == 0 {
            &s.meter
        } else if let Ok(q) = s.get::<Rx>(key) {
            &q.metrics
        } else if let Ok(q) = s.get::<Arc<Inbox<Image>>>(key) {
            &q.metrics
        } else {
            &s.get::<Arc<Inbox<PointCloud2>>>(key)?.metrics
        };
        let v = match metric {
            2 => &m.accepted,
            3 => &m.released,
            4 => &m.copies,
            5 => &m.copied_bytes,
            6 => &m.evicted,
            7 => &m.refused,
            8 => &m.published,
            9 => &m.publish_failed,
            10 => &m.invalid_layout,
            11 => &m.over_budget,
            12 => &m.encodes,
            13 => &m.encoded_bytes,
            _ => return Err(Failure::Rejected),
        };
        i32::try_from(v.load(Acquire)).map_err(|_| Failure::ResourceLimit)
    }))
}

// auto-ffi fn ros_client symbol=ros2.client.v1 form=pure ret=i32
pub fn ros_client(node: i32, name: &str, kind: i32) -> i32 {
    code(with(node, |s| match kind {
        1 => s.put(Arc::new(s.session.client::<ScaleType>(name)?)),
        2 => s.put(Arc::new(s.session.client::<AddTwoInts>(name)?)),
        3 => s.put(Arc::new(s.session.action::<MeasureType>(name)?)),
        _ => Err(Failure::Rejected),
    }))
}
// auto-ffi fn ros_pair symbol=ros2.pair.v1 form=pure ret=i32
pub fn ros_pair(node: i32, a: i64, b: i64) -> i32 {
    code(with(node, |s| s.put((a, b))))
}
// auto-ffi fn ros_call symbol=ros2.call.v1 form=complete_event
pub fn ros_call(ctx: i64, port: u64, node: i32, key: i32, args: i32, ms: i32) -> i32 {
    event(Completion::Handle(node), ctx, port, move || {
        let (a, b) = with(node, |s| s.take::<(i64, i64)>(args))?;
        let t = budget(ms)?;
        let result = if let Ok(client) = with(node, |s| s.get::<Arc<Rpc<ScaleType>>>(key).cloned())
        {
            block_on(client.call(Scale_Request { input: a }, t))?.output
        } else {
            let client = with(node, |s| s.get::<Arc<Rpc<AddTwoInts>>>(key).cloned())?;
            block_on(client.call(AddTwoInts_Request { a, b }, t))?.sum
        };
        with(node, |s| s.put(result))
    })
}
type LiveGoal = Arc<Mutex<Goal<MeasureType>>>;
// auto-ffi fn ros_goal symbol=ros2.goal.v1 form=complete_event
pub fn ros_goal(ctx: i64, port: u64, node: i32, key: i32, count: i32, ms: i32) -> i32 {
    event(Completion::Handle(node), ctx, port, move || {
        let client = with(node, |s| s.get::<Arc<Actions<MeasureType>>>(key).cloned())?;
        let g = block_on(client.start(Measure_Goal { count }, budget(ms)?))?;
        with(node, |s| s.put(Arc::new(Mutex::new(g))))
    })
}
// auto-ffi fn ros_goal_event symbol=ros2.goal_event.v1 form=complete_event
pub fn ros_goal_event(ctx: i64, port: u64, node: i32, key: i32, op: i32, ms: i32) -> i32 {
    event(
        if matches!(op, 1 | 4) {
            Completion::Handle(node)
        } else {
            Completion::Scalar
        },
        ctx,
        port,
        move || {
            let g = with(node, |s| s.get::<LiveGoal>(key).cloned())?;
            let mut g = g.try_lock().map_err(|_| Failure::ResourceLimit)?;
            let t = budget(ms)?;
            match op {
                1 => {
                    let v = block_on(g.feedback(t))?.current;
                    with(node, |s| s.put(i64::from(v)))
                }
                2 => Ok(block_on(g.cancel(t))? as i32),
                3 => Ok(block_on(g.result(t))?.0 as i32),
                4 => {
                    let v = block_on(g.result(t))?.1.total;
                    with(node, |s| s.put(v))
                }
                _ => Err(Failure::Rejected),
            }
        },
    )
}

use async_std::channel::{bounded, Receiver, Sender};
struct Request {
    a: i64,
    b: i64,
    commands: Sender<(i32, i64)>,
    action: bool,
    accepted: bool,
}
type Requests = Receiver<Request>;
include!("server.rs");
// auto-ffi fn ros_server symbol=ros2.server.v1 form=pure ret=i32
pub fn ros_server(node: i32, name: &str, kind: i32) -> i32 {
    code(with(node, |s| {
        let (tx, rx) = bounded(8);
        match kind {
            1 => s.session.serve_async::<ScaleType, _>(name, move |r| {
                let tx = tx.clone();
                async move {
                    Scale_Response {
                        output: respond(tx, r.input, 0).await,
                    }
                }
            })?,
            2 => s.session.serve_async::<AddTwoInts, _>(name, move |r| {
                let tx = tx.clone();
                async move {
                    AddTwoInts_Response {
                        sum: respond(tx, r.a, r.b).await,
                    }
                }
            })?,
            3 => s
                .session
                .action_server::<MeasureType, _>(name, move |r| handle_goal(tx.clone(), r))?,
            _ => return Err(Failure::Rejected),
        }
        s.put(rx)
    }))
}
// auto-ffi fn ros_request symbol=ros2.request.v1 form=complete_event
pub fn ros_request(ctx: i64, port: u64, node: i32, key: i32, ms: i32) -> i32 {
    event(Completion::Handle(node), ctx, port, move || {
        let rx = with(node, |s| s.get::<Requests>(key).cloned())?;
        let r = block_on(async_std::future::timeout(budget(ms)?, rx.recv()))
            .map_err(|_| Failure::DeadlineUnknown)?
            .map_err(|_| Failure::Disconnected)?;
        with(node, |s| s.put(r))
    })
}
// auto-ffi fn ros_argument symbol=ros2.argument.v1 form=pure ret=i64
pub fn ros_argument(node: i32, key: i32, index: i32) -> i64 {
    with(node, |s| {
        let req = s.get::<Request>(key)?;
        match index {
            0 => Ok(req.a),
            1 => Ok(req.b),
            _ => Err(Failure::Rejected),
        }
    })
    .unwrap_or_else(|e| i64::from(fault(e)))
}
// auto-ffi fn ros_answer symbol=ros2.answer.v1 form=pure ret=i32
pub fn ros_answer(node: i32, key: i32, op: i32, value: i64) -> i32 {
    code(with(node, |s| {
        let req = s
            .items
            .get_mut(&key)
            .and_then(|item| item.downcast_mut::<Request>())
            .ok_or(Failure::WrongSession)?;
        if (req.action && (req.accepted != (op >= 2)))
            || (!req.action && op != 3)
            || !(0..=4).contains(&op)
            || (op == 2 && i32::try_from(value).is_err())
        {
            return Err(Failure::Rejected);
        }
        req.commands
            .try_send((op, value))
            .map_err(|_| Failure::Disconnected)?;
        if op == 1 {
            req.accepted = true;
        }
        if matches!(op, 0 | 3 | 4) {
            s.items.remove(&key);
        }
        Ok(0)
    }))
}

// auto-ffi fn ros_meter symbol=ros2.meter.v1 form=pure ret=i32
pub fn ros_meter(op: i32) -> i32 {
    match op {
        0 => {
            meter::reset();
            0
        }
        1 => meter::ALLOCS.load(Relaxed) as i32,
        2 => meter::LARGE.load(Relaxed) as i32,
        3 => meter::BYTES.load(Relaxed) as i32,
        4 => meter::BATCHES.load(Relaxed) as i32,
        _ => -22,
    }
}
// auto-ffi fn ros_mode symbol=ros2.mode.v1 form=pure ret=i32
pub fn ros_mode(node: i32, key: i32) -> i32 {
    code(with(node, |s| {
        let mode = if let Ok(f) = s.get::<Frame<Image>>(key) {
            f.mode()
        } else {
            s.get::<Frame<PointCloud2>>(key)?.mode()
        };
        Ok((mode == Mode::Materialized) as i32)
    }))
}

// auto-ffi fn ros_clone_frame symbol=ros2.clone_frame.v1 form=pure ret=i32
pub fn ros_clone_frame(node: i32, key: i32) -> i32 {
    code(with(node, |s| {
        if let Ok(f) = s.get::<Frame<Image>>(key) {
            s.put(f.independent(&s.session)?)
        } else {
            s.put(s.get::<Frame<PointCloud2>>(key)?.independent(&s.session)?)
        }
    }))
}
// auto-ffi fn ros_cdr_size symbol=ros2.cdr_size.v1 form=pure ret=i32
pub fn ros_cdr_size(node: i32, key: i32) -> i32 {
    code(with(node, |s| {
        let bytes = s.get::<Frame<Image>>(key)?.image_cdr(&s.session)?;
        Ok(std::hint::black_box(bytes).len() as i32)
    }))
}

// auto-ffi fn ros_same_payload symbol=ros2.same_payload.v1 form=pure ret=i32
pub fn ros_same_payload(node: i32, left: i32, right: i32) -> i32 {
    code(with(node, |s| {
        let same = if let Ok(f) = s.get::<Frame<Image>>(left) {
            f.shares_payload(&s.session, s.get(right)?)?
        } else {
            s.get::<Frame<PointCloud2>>(left)?
                .shares_payload(&s.session, s.get(right)?)?
        };
        Ok(i32::from(same))
    }))
}
