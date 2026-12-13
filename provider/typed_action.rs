// The project may select either or both action roles.
#[allow(dead_code)]
mod actions {
    use super::*;
    use async_std::{
        channel::{bounded, Receiver, Sender},
        future::timeout,
    };
    use auto_ros2::action::{run, Admission, Command, Exchange};
    use rclrs::{ActionIDL, MessageIDL};
    use std::sync::atomic::AtomicBool;

    type Raw<M> = <M as MessageIDL>::RmwMsg;
    type Check<M> = fn(&Raw<M>) -> Result<usize>;
    fn packet<M: MessageIDL>(account: &Account, msg: M, check: Check<M>) -> Result<Reading> {
        let raw = auto_ros2::shared::packet(msg);
        let hold = account.reserve(check(&raw)?)?;
        Ok(Reading {
            message: raw,
            _hold: Arc::new(hold),
            right: None,
        })
    }
    // Rights stay with the ticket until its generated reader has succeeded.
    pub(super) fn claim<T: Send + 'static>(node: i32, key: i32, target: i32) -> i32 {
        code(with(node, |s| {
            let v = s
                .items
                .get_mut(&key)
                .and_then(|x| x.downcast_mut::<Reading>())
                .ok_or(Failure::WrongSession)?;
            let right = v
                .right
                .as_ref()
                .and_then(|r| r.downcast_ref::<(i32, T)>())
                .ok_or(Failure::WrongSession)?;
            if right.0 != target {
                return Err(Failure::WrongSession);
            }
            let (_, right) = *v.right.take().unwrap().downcast::<(i32, T)>().unwrap();
            let issued = s.put(right)?;
            payload::finish(s, key, true);
            Ok(issued)
        }))
    }
    pub(super) type Caller<A> = Arc<Actions<A>>;
    pub(super) struct Remote<A: ActionIDL> {
        ep: i32,
        uuid: rclrs::GoalUuid,
        feedback: Receiver<Result<Reading>>,
        dropped: Arc<AtomicUsize>,
        cancel: rclrs::CancellationClient<A>,
        result: Option<rclrs::ResultClient<A>>,
        pending: Arc<AtomicBool>,
        pump: Option<async_std::task::JoinHandle<()>>,
        waits: Option<Sender<()>>,
        pub(super) drained: Receiver<()>,
        quit: Arc<AtomicBool>,
    }
    impl<A: ActionIDL> Drop for Remote<A> {
        fn drop(&mut self) {
            self.quit.store(true, Release);
            self.feedback.close();
            // Join before the last native node reference can disappear.
            // The pump and watch futures never acquire the node lock.
            if let Some(pump) = self.pump.take() {
                block_on(pump.cancel());
            }
            drop(self.waits.take());
            let _ = block_on(self.drained.recv());
        }
    }
    // Abandon native waits when the goal or its session is retired, even
    // if neither the server nor DDS can deliver a final event.
    fn watch<F: std::future::Future>(
        quit: Arc<AtomicBool>,
        _wait: Sender<()>,
        limit: Duration,
        future: F,
    ) -> Result<F::Output> {
        block_on(timeout(limit, async move {
            let mut f = Box::pin(future);
            loop {
                if let Ok(v) = timeout(Duration::from_millis(5), f.as_mut()).await {
                    return Ok(v);
                }
                if quit.load(Acquire) {
                    return Err(Failure::Closed);
                }
            }
        }))
        .map_err(|_| Failure::DeadlineUnknown)?
    }
    pub(super) fn begin<A: ActionIDL>(
        node: i32,
        key: i32,
        ep: i32,
        count: usize,
        ms: i32,
        check: Check<A::Feedback>,
    ) -> Result<i32> {
        let limit = budget(ms)?;
        let (client, hold, draft, account) = with(node, |s| {
            Ok((
                s.get::<Caller<A>>(ep)?.clone(),
                s.session.account().reserve(16)?,
                take_write::<Raw<A::Goal>>(s, key, ep, count)?,
                s.session.account(),
            ))
        })?;
        let g = block_on(client.start(A::Goal::from_rmw_message(draft.message), limit))?;
        let uuid = g.id;
        let client = g.into_client();
        let mut incoming = client.feedback;
        let (tx, feedback) = bounded(4);
        let dropped = Arc::new(AtomicUsize::new(0));
        let lost = dropped.clone();
        let (waits, drained) = bounded(1);
        let mut remote = Remote::<A> {
            pump: None,
            waits: Some(waits),
            drained,
            quit: Arc::default(),
            ep,
            uuid,
            feedback,
            dropped,
            cancel: client.cancellation,
            result: Some(client.result),
            pending: Arc::default(),
        };
        // Drain the native receiver independently. Never enqueue status or
        // cancellation in the lossy feedback queue.
        remote.pump = Some(async_std::task::spawn(async move {
            while !tx.is_closed() {
                match timeout(Duration::from_millis(5), incoming.recv()).await {
                    Ok(Some(value)) => {
                        if tx.is_full()
                            || tx
                                .try_send(packet::<A::Feedback>(&account, value, check))
                                .is_err()
                        {
                            lost.fetch_add(1, Relaxed);
                        }
                    }
                    Ok(None) => break,
                    Err(_) => continue,
                }
            }
        }));
        with(node, |s| {
            s.get::<Caller<A>>(ep)?;
            s.put(Reading {
                message: Arc::new(uuid),
                _hold: Arc::new(hold),
                right: Some(Box::new((ep, remote))),
            })
        })
    }
    fn remote<A: ActionIDL>(s: &NodeState, k: i32, ep: i32) -> Result<&Remote<A>> {
        s.get::<Caller<A>>(ep)?;
        let g = s.get::<Remote<A>>(k)?;
        if g.ep != ep {
            return Err(Failure::WrongSession);
        }
        Ok(g)
    }
    pub(super) fn uuid<A: ActionIDL>(n: i32, k: i32, ep: i32) -> String {
        with(n, |s| Ok(format!("{:02x?}", remote::<A>(s, k, ep)?.uuid.0))).unwrap_or_default()
    }
    pub(super) fn dropped<A: ActionIDL>(n: i32, k: i32, ep: i32) -> i32 {
        code(with(n, |s| {
            Ok(remote::<A>(s, k, ep)?
                .dropped
                .load(Acquire)
                .min(i32::MAX as usize) as i32)
        }))
    }
    pub(super) fn release<A: ActionIDL>(n: i32, k: i32, ep: i32) -> i32 {
        code(with(n, |s| {
            remote::<A>(s, k, ep)?;
            s.take::<Remote<A>>(k)?;
            Ok(0)
        }))
    }
    pub(super) fn feedback<A: ActionIDL>(n: i32, k: i32, ep: i32, ms: i32) -> Result<i32> {
        let rx = with(n, |s| Ok(remote::<A>(s, k, ep)?.feedback.clone()))?;
        let msg = block_on(timeout(budget(ms)?, rx.recv()))
            .map_err(|_| Failure::DeadlineUnknown)?
            .map_err(|_| Failure::Disconnected)??;
        with(n, |s| {
            remote::<A>(s, k, ep)?;
            s.put(msg)
        })
    }
    pub(super) fn cancel<A: ActionIDL>(n: i32, k: i32, ep: i32, ms: i32) -> Result<i32> {
        let t = budget(ms)?;
        let (cancel, quit, wait) = with(n, |s| {
            let g = remote::<A>(s, k, ep)?;
            Ok((
                g.cancel
                    .try_cancel()
                    .map_err(|e| Failure::Provider(e.to_string()))?,
                g.quit.clone(),
                g.waits.as_ref().unwrap().clone(),
            ))
        })?;
        let ack = watch(quit, wait, t, cancel)?;
        with(n, |s| {
            remote::<A>(s, k, ep)?;
            // Humble rclpy can return ERROR_NONE with an empty goals_canceling
            // list after a policy rejection. Require an actual single-goal entry.
            Ok(i32::from(ack.is_accepted() && ack.stamp.is_some()))
        })
    }
    pub(super) fn result<A: ActionIDL>(
        n: i32,
        k: i32,
        ep: i32,
        ms: i32,
        check: Check<A::Result>,
    ) -> Result<i32> {
        let t = budget(ms)?;
        let (out, busy, account, quit, wait) = with(n, |s| {
            let g = remote::<A>(s, k, ep)?;
            let result = g.result.as_ref().ok_or(Failure::WrongSession)?;
            if g.pending.swap(true, AcqRel) {
                return Err(Failure::WrongSession);
            }
            Ok((
                result.clone(),
                g.pending.clone(),
                s.session.account(),
                g.quit.clone(),
                g.waits.as_ref().unwrap().clone(),
            ))
        })?;
        // rclrs keeps a Shared result. Only commit the claim after
        // validation, budget reservation and ticket insertion all succeed.
        let answer = (|| {
            let (status, msg) = watch(quit, wait, t, out)?;
            if !matches!(status as i32, 4..=6) {
                return Err(Failure::Disconnected);
            }
            with(n, |s| {
                remote::<A>(s, k, ep)?;
                let mut value = packet::<A::Result>(&account, msg, check)?;
                value.right = Some(Box::new(status as i32));
                let ticket = s.put(value)?;
                // Drop the shared native outcome with the last reader.
                // Insertion failures above keep the original future retryable.
                let goal = s
                    .items
                    .get_mut(&k)
                    .unwrap()
                    .downcast_mut::<Remote<A>>()
                    .unwrap();
                goal.result.take();
                Ok(ticket)
            })
        })();
        if answer.is_err() {
            busy.store(false, Release);
        }
        answer
    }
    pub(super) fn status(n: i32, k: i32) -> i32 {
        code(with(n, |s| {
            s.get::<Reading>(k)?
                .right
                .as_ref()
                .and_then(|x| x.downcast_ref::<i32>())
                .copied()
                .ok_or(Failure::WrongSession)
        }))
    }

    pub(super) struct Host<A: ActionIDL> {
        queue: Receiver<Result<Reading>>,
        identity: Arc<AtomicBool>,
        marker: std::marker::PhantomData<fn() -> A>,
    }
    impl<A: ActionIDL> Drop for Host<A> {
        fn drop(&mut self) {
            self.queue.close();
        }
    }
    pub(super) struct Right<A: ActionIDL> {
        commands: Sender<Exchange<A>>,
        identity: Arc<AtomicBool>,
        cancelling: Arc<AtomicBool>,
        accepted: bool,
        finished: Receiver<()>,
    }
    impl<A: ActionIDL> Drop for Right<A> {
        fn drop(&mut self) {
            self.commands.close();
            if self.accepted {
                // Let rclrs finalize an abandoned goal while the executor
                // still owns a working graph. No node lock on that side.
                let _ = block_on(timeout(Duration::from_millis(500), self.finished.recv()));
            }
        }
    }
    pub(super) fn serve<A: ActionIDL>(
        s: &mut NodeState,
        name: &str,
        check: Check<A::Goal>,
    ) -> Result<i32> {
        let (tx, queue) = bounded(1);
        let identity = Arc::new(AtomicBool::new(false));
        let busy = identity.clone();
        let account = s.session.account();
        s.session.action_server::<A, _>(name, move |req| {
            let admitted = if tx.is_closed() || busy.swap(true, AcqRel) {
                None
            } else {
                Some(Admission(busy.clone()))
            };
            let tx = tx.clone();
            let account = account.clone();
            async move {
                let Some(guard) = admitted else {
                    return req.reject();
                };
                let (commands, rx) = bounded(1);
                let flag = Arc::new(AtomicBool::new(false));
                let mut v = match packet::<A::Goal>(&account, (**req.goal()).clone(), check) {
                    Ok(v) => v,
                    Err(e) => {
                        let _ = tx.try_send(Err(e));
                        return req.reject();
                    }
                };
                let (done, finished) = bounded(1);
                v.right = Some(Box::new(Right::<A> {
                    finished,
                    commands,
                    identity: guard.0.clone(),
                    cancelling: flag.clone(),
                    accepted: false,
                }));
                if tx.try_send(Ok(v)).is_err() {
                    return req.reject();
                }
                let end = run(req, rx, flag, guard).await;
                drop(done);
                end
            }
        })?;
        s.put(Host::<A> {
            queue,
            identity,
            marker: std::marker::PhantomData,
        })
    }
    pub(super) fn take<A: ActionIDL>(node: i32, key: i32, ms: i32) -> Result<i32> {
        let rx = with(node, |s| Ok(s.get::<Host<A>>(key)?.queue.clone()))?;
        let mut value = block_on(timeout(budget(ms)?, rx.recv()))
            .map_err(|_| Failure::DeadlineUnknown)?
            .map_err(|_| Failure::Disconnected)??;
        let right = *value.right.take().unwrap().downcast::<Right<A>>().unwrap();
        value.right = Some(Box::new((key, right)));
        with(node, |s| {
            s.get::<Host<A>>(key)?;
            s.put(value)
        })
    }
    fn right<A: ActionIDL>(s: &NodeState, k: i32, ep: i32, accepted: bool) -> Result<&Right<A>> {
        let r = s.get::<Right<A>>(k)?;
        if !Arc::ptr_eq(&r.identity, &s.get::<Host<A>>(ep)?.identity) || r.accepted != accepted {
            return Err(Failure::WrongSession);
        }
        Ok(r)
    }
    fn issue<A: ActionIDL>(s: &mut NodeState, k: i32, ep: i32, cmd: Command<A>) -> Result<i32> {
        let decide = matches!(cmd, Command::Decide(_));
        let consume = matches!(cmd, Command::Decide(false) | Command::Finish(..));
        let r = right::<A>(s, k, ep, !decide)?;
        let (ack, rx) = bounded(1);
        r.commands
            .try_send((cmd, ack))
            .map_err(|_| Failure::Disconnected)?;
        // Serialized at the node until the executor commits. The callback
        // never locks NodeState. A missing receipt invalidates this right.
        let rc = block_on(timeout(Duration::from_millis(500), rx.recv()))
            .ok()
            .and_then(|r| r.ok())
            .unwrap_or(-110);
        if rc == -110 || (consume && rc == 0) {
            s.take::<Right<A>>(k)?;
        } else if decide && rc == 0 {
            s.items
                .get_mut(&k)
                .unwrap()
                .downcast_mut::<Right<A>>()
                .unwrap()
                .accepted = true;
        }
        Ok(rc)
    }
    pub(super) fn decide<A: ActionIDL>(n: i32, k: i32, ep: i32, accept: bool) -> Result<i32> {
        with(n, |s| issue::<A>(s, k, ep, Command::Decide(accept)))
    }
    pub(super) fn cancelling<A: ActionIDL>(n: i32, k: i32, ep: i32) -> i32 {
        code(with(n, |s| {
            Ok(i32::from(
                right::<A>(s, k, ep, true)?.cancelling.load(Acquire),
            ))
        }))
    }
    pub(super) fn send<A: ActionIDL>(
        n: i32,
        key: i32,
        ep: i32,
        k: i32,
        count: usize,
        status: i32,
    ) -> Result<i32> {
        with(n, |s| {
            right::<A>(s, k, ep, true)?;
            if status == 0 {
                let v = take_write::<Raw<A::Feedback>>(s, key, ep, count)?;
                issue::<A>(
                    s,
                    k,
                    ep,
                    Command::Feedback(A::Feedback::from_rmw_message(v.message)),
                )
            } else {
                let v = take_write::<Raw<A::Result>>(s, key, ep, count)?;
                issue::<A>(
                    s,
                    k,
                    ep,
                    Command::Finish(status, A::Result::from_rmw_message(v.message)),
                )
            }
        })
    }
}
