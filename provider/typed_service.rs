// Service roles are optional in a generated project.
#[allow(dead_code)]
mod services {
    use super::*;
    use rclrs::ServiceIDL;

    pub(super) struct Client<S: ServiceIDL>(String, std::marker::PhantomData<fn() -> S>);
    struct Pending<S: ServiceIDL> {
        endpoint: i32,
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
            let draft = take_write::<S::Request>(s, key, endpoint, count)?;
            let limit = budget(ms)?;
            let name = &s.get::<Client<S>>(endpoint)?.0;
            let call = s.session.isolated_call::<S>(name, draft.message, limit)?;
            let account = s.session.account();
            let (tx, queue) = async_std::channel::bounded(1);
            let pending = s.put(Pending::<S> {
                endpoint,
                queue,
                marker: std::marker::PhantomData,
            })?;
            async_std::task::spawn(async move {
                let hold = draft.hold;
                let result = call.await.and_then(|response| {
                    let lease = account.reserve(measure(&response)?)?;
                    Ok(Reading {
                        message: Box::new(response),
                        _hold: lease,
                        right: None,
                    })
                });
                drop(hold);
                let _ = tx.try_send(result);
            });
            Ok(pending)
        }))
    }
    pub(super) fn wait<S: ServiceIDL>(node: i32, key: i32, pending: i32) -> Result<i32> {
        let item = with(node, |s| {
            s.get::<Client<S>>(key)?;
            if s.get::<Pending<S>>(pending)?.endpoint != key {
                return Err(Failure::WrongSession);
            }
            s.take::<Pending<S>>(pending)
        })?;
        let result = block_on(item.queue.recv()).map_err(|_| Failure::Disconnected)??;
        with(node, |s| {
            s.get::<Client<S>>(key)?;
            s.put(result)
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
                message: Box::new(msg),
                _hold: hold,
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
            s.put(*right)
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
