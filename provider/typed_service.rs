// Service roles are optional in a generated project.
#[allow(dead_code)]
mod services {
    use super::*;
    use rclrs::ServiceIDL;

    pub(super) struct Client<S: ServiceIDL>(String, std::marker::PhantomData<fn() -> S>);
    struct Pending<S: ServiceIDL> {
        endpoint: i32,
        slot: std::sync::Weak<WaitSlot>,
        queue: async_std::channel::Receiver<Result<Reading>>,
        marker: std::marker::PhantomData<fn() -> S>,
    }

    pub(super) fn client<S: ServiceIDL>(s: &mut NodeState, name: &str) -> Result<i32> {
        // Validate the resolved ROS name before accepting the binding.
        drop(
            s.session
                .node()?
                .create_client::<S>(name)
                .map_err(|e| Failure::Provider(e.to_string()))?,
        );
        s.put(Client::<S>(name.to_owned(), std::marker::PhantomData))
    }
    pub(super) fn submit<S: ServiceIDL>(
        node: i32,
        key: i32,
        endpoint: i32,
        count: usize,
        ms: i32,
        measure: fn(&S::Response) -> Result<usize>,
    ) -> i32 {
        code(with(node, |s| {
            let limit = budget(ms)?;
            let slot = WaitSlot::reserve()?;
            s.get::<Client<S>>(endpoint)?;
            let draft = take_write::<S::Request>(s, key, endpoint, count)?;
            let name = &s.get::<Client<S>>(endpoint)?.0;
            let call = s.session.isolated_call::<S>(name, draft.message, limit)?;
            let account = s.session.account();
            let (tx, queue) = async_std::channel::bounded(1);
            let pending = s.put(Pending::<S> {
                endpoint,
                slot: Arc::downgrade(&slot),
                queue,
                marker: std::marker::PhantomData,
            })?;
            async_std::task::spawn(async move {
                let hold = draft.hold;
                // A discarded pending key closes the receiver. Bound local
                // retention independently of the remote service's behavior.
                let mut call = Box::pin(call);
                let value = loop {
                    if tx.is_closed() {
                        return;
                    }
                    if let Ok(result) =
                        async_std::future::timeout(Duration::from_millis(5), call.as_mut()).await
                    {
                        break result;
                    }
                };
                let result = value.and_then(|response| {
                    let lease = account.reserve(measure(&response)?)?;
                    Ok(Reading {
                        message: Arc::new(response),
                        _hold: Arc::new(lease),
                        right: None,
                    })
                });
                drop(hold);
                drop(slot);
                let _ = tx.try_send(result);
            });
            Ok(pending)
        }))
    }
    pub(super) fn wait<S: ServiceIDL>(
        ctx: i64,
        port: u64,
        node: i32,
        key: i32,
        pending: i32,
    ) -> i32 {
        let item = with(node, |s| {
            s.get::<Client<S>>(key)?;
            if s.get::<Pending<S>>(pending)?.endpoint != key {
                return Err(Failure::WrongSession);
            }
            let slot = match s.get::<Pending<S>>(pending)?.slot.upgrade() {
                Some(slot) => slot,
                None => WaitSlot::reserve()?,
            };
            Ok((s.take::<Pending<S>>(pending)?, slot))
        });
        let (item, slot) = match item {
            Ok(v) => v,
            Err(e) => {
                finish(ctx, port, Completion::Record(node), fault(e));
                return 0;
            }
        };
        event_in_slot(Completion::Record(node), ctx, port, slot, move || {
            let result = block_on(item.queue.recv()).map_err(|_| Failure::Disconnected)??;
            with(node, |s| {
                s.get::<Client<S>>(key)?;
                s.put(result)
            })
        })
    }

    use auto_ros2::service::{Reply, Server};
    pub(super) type Host<S> = Arc<Server<S>>;

    pub(super) fn serve<S: ServiceIDL>(
        s: &mut NodeState,
        name: &str,
        measure: fn(&S::Request) -> Result<usize>,
    ) -> Result<i32> {
        let server = s.session.bounded_service::<S>(name, measure)?;
        s.put(Arc::new(server))
    }
    pub(super) fn take<S: ServiceIDL>(node: i32, key: i32, ms: i32) -> Result<i32> {
        let server = with(node, |s| s.get::<Host<S>>(key).cloned())?;
        let (msg, hold, right) = server.take(budget(ms)?)?;
        with(node, |s| {
            s.get::<Host<S>>(key)?;
            s.put(Reading {
                message: Arc::new(msg),
                _hold: Arc::new(hold),
                right: Some(Box::new(right)),
            })
        })
    }
    pub(super) fn claim<S: ServiceIDL>(node: i32, key: i32, target: i32) -> i32 {
        code(with(node, |s| {
            let right = s
                .get::<Reading>(key)?
                .right
                .as_ref()
                .and_then(|v| v.downcast_ref::<Reply<S>>())
                .ok_or(Failure::WrongSession)?;
            if !s.get::<Host<S>>(target)?.owns(right) {
                return Err(Failure::WrongSession);
            }
            let right = s
                .items
                .get_mut(&key)
                .unwrap()
                .downcast_mut::<Reading>()
                .unwrap()
                .right
                .take()
                .unwrap()
                .downcast::<Reply<S>>()
                .unwrap();
            let issued = s.put(*right)?;
            payload::finish(s, key, true);
            Ok(issued)
        }))
    }
    pub(super) fn abandon<S: ServiceIDL>(node: i32, target: i32, right: i32) -> i32 {
        code(with(node, |s| {
            let server = s.get::<Host<S>>(target)?;
            let permit = s.get::<Reply<S>>(right)?;
            if !server.issued(permit) {
                return Err(Failure::WrongSession);
            }
            let valid = server.owns(permit);
            s.take::<Reply<S>>(right)?;
            if valid {
                Ok(0)
            } else {
                Err(Failure::WrongSession)
            }
        }))
    }
    pub(super) fn respond<S: ServiceIDL>(
        node: i32,
        key: i32,
        target: i32,
        right: i32,
        count: usize,
    ) -> i32 {
        code(with(node, |s| {
            let server = s.get::<Host<S>>(target)?.clone();
            if !server.owns(s.get::<Reply<S>>(right)?) {
                return Err(Failure::WrongSession);
            }
            let draft = take_write::<S::Response>(s, key, target, count)?;
            let permit = s.take::<Reply<S>>(right)?;
            server.reply(&permit, draft.message, draft.hold)?;
            Ok(0)
        }))
    }
}
