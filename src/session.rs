//! A generation owns its executor, node, and registered endpoints.
use async_std::future::timeout;
use rclrs::*;
use std::any::Any;
use std::fmt::Display;
use std::future::Future;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::*};
use std::sync::{Arc, Mutex, Weak};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub type Result<T> = std::result::Result<T, Failure>;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Failure {
    Closed,
    WrongSession,
    DeadlineUnknown,
    Rejected,
    Disconnected,
    InvalidQos,
    ResourceLimit,
    BorrowOnly,
    Transferred,
    InvalidLayout,
    ShutdownPending,
    Provider(String),
}
pub(crate) fn ros(e: impl Display) -> Failure {
    Failure::Provider(e.to_string())
}

#[derive(Clone, Copy, Debug)]
pub struct Profile {
    pub depth: u32,
    pub reliable: bool,
    pub transient_local: bool,
}
impl Default for Profile {
    fn default() -> Self {
        Self {
            depth: 10,
            reliable: true,
            transient_local: false,
        }
    }
}
impl Profile {
    pub fn sensor() -> Self {
        Self {
            depth: 3,
            reliable: false,
            transient_local: false,
        }
    }
    pub fn qos(self) -> Result<QoSProfile> {
        if !(1..=256).contains(&self.depth) {
            return Err(Failure::InvalidQos);
        }
        let q = if self.reliable {
            QoSProfile::topics_default().reliable()
        } else {
            QoSProfile::sensor_data_default().best_effort()
        };
        Ok(if self.transient_local {
            q.transient_local()
        } else {
            q.volatile()
        }
        .keep_last(self.depth))
    }
}

static NEXT: AtomicU64 = AtomicU64::new(1);
pub(crate) struct Epoch {
    pub generation: u64,
    pub closed: AtomicBool,
    pub resident: Mutex<(usize, usize)>,
}
impl Epoch {
    pub fn check(&self) -> Result<()> {
        if self.closed.load(Acquire) {
            Err(Failure::Closed)
        } else {
            Ok(())
        }
    }
    pub fn matches(&self, session: &Session) -> Result<()> {
        if self.generation != session.generation() {
            return Err(Failure::WrongSession);
        }
        self.check()
    }
}

/// Private storage behind typed session handles. Never passed across FFI.
pub type Resource = Box<dyn Any + Send>;

pub struct Session {
    pub(crate) epoch: Arc<Epoch>,
    node: Option<Node>,
    thread: Option<JoinHandle<Result<()>>>,
    endpoints: Mutex<Vec<Resource>>,
    pub(crate) drains: Vec<Box<dyn FnOnce() + Send>>,
}

impl Session {
    pub fn open(name: &str, namespace: &str, arguments: Vec<String>) -> Result<Self> {
        let epoch = Arc::new(Epoch {
            generation: NEXT.fetch_add(1, Relaxed),
            closed: AtomicBool::new(false),
            resident: Mutex::new((0, 0)),
        });
        let state = epoch.clone();
        let (ready, receive) = std::sync::mpsc::sync_channel(1);
        let name = name.to_owned();
        let ns = namespace.to_owned();
        let thread = thread::spawn(move || {
            let context =
                Context::new(["auto_ros2".to_owned()], InitOptions::default()).map_err(ros)?;
            let mut executor = context.create_basic_executor();
            let node = executor
                .create_node(name.as_str().namespace(&ns).arguments(arguments))
                .map_err(ros)?;
            ready.send(node).map_err(|_| Failure::Closed)?;
            while state.check().is_ok() {
                let errors = executor
                    .spin(SpinOptions::spin_once().timeout(Duration::from_millis(10)))
                    .timeout_ok()
                    .take_failed_ok();
                if let Some(err) = errors.first() {
                    state.closed.store(true, Release);
                    return Err(ros(err));
                }
            }
            Ok(())
        });
        let node = match receive.recv() {
            Ok(n) => n,
            Err(_) => {
                return Err(thread
                    .join()
                    .ok()
                    .and_then(|r| r.err())
                    .unwrap_or(Failure::Disconnected))
            }
        };
        Ok(Self {
            epoch,
            node: Some(node),
            thread: Some(thread),
            endpoints: Mutex::new(vec![]),
            drains: vec![],
        })
    }
    pub fn generation(&self) -> u64 {
        self.epoch.generation
    }
    pub fn node(&self) -> Result<&Node> {
        self.epoch.check()?;
        self.node.as_ref().ok_or(Failure::Closed)
    }
    pub fn resident(&self) -> (usize, usize) {
        *self.epoch.resident.lock().unwrap()
    }
    pub fn log(&self, text: &str) -> Result<()> {
        log_info!(self.node()?.logger(), "{}", text);
        Ok(())
    }
    pub fn graph(&self) -> Result<TopicNamesAndTypes> {
        self.node()?.get_topic_names_and_types().map_err(ros)
    }
    pub fn now_ns(&self) -> Result<i64> {
        Ok(self.node()?.get_clock().now().nsec)
    }
    pub fn timer(
        &mut self,
        period: Duration,
        mut tick: impl FnMut() + Send + Sync + 'static,
    ) -> Result<()> {
        let epoch = self.epoch.clone();
        let timer = self
            .node()?
            .create_timer_repeating(period, move || {
                if epoch.check().is_ok() {
                    tick()
                }
            })
            .map_err(ros)?;
        self.keep(timer)
    }
    pub fn integer(
        &self,
        name: &str,
        initial: i64,
        min: i64,
        max: i64,
    ) -> Result<MandatoryParameter<i64>> {
        if min > max || name == "use_sim_time" {
            return Err(Failure::Rejected);
        }
        let p = self
            .node()?
            .declare_parameter::<i64>(name)
            .default(initial)
            .validate(move |v| {
                if (min..=max).contains(v) {
                    Ok(())
                } else {
                    Err("out-of-range".into())
                }
            })
            .mandatory()
            .map_err(ros)?;
        if !(min..=max).contains(&p.get()) {
            return Err(Failure::Rejected);
        }
        let events = self
            .node()?
            .create_publisher::<ros_env::rcl_interfaces::msg::ParameterEvent>(
                "/parameter_events".qos(QoSProfile::parameter_events_default()),
            )
            .map_err(ros)?;
        let fq = self.node()?.fully_qualified_name();
        let clock = self.node()?.get_clock();
        let key = name.to_owned();
        p.on_change(move |value| {
            use ros_env::rcl_interfaces::msg::{Parameter, ParameterEvent, ParameterValue};
            let event = ParameterEvent {
                node: fq.clone(),
                stamp: clock.now().to_ros_msg().unwrap_or_default(),
                changed_parameters: vec![Parameter {
                    name: key.clone(),
                    value: ParameterValue {
                        type_: 2,
                        integer_value: *value,
                        ..Default::default()
                    },
                }],
                ..Default::default()
            };
            if let Err(err) = events.publish(event) {
                log_error!("auto_ros2", "parameter event: {}", err);
            }
        });
        Ok(p)
    }
    pub(crate) fn keep<T: Any + Send>(&self, endpoint: T) -> Result<()> {
        let mut endpoints = self.endpoints.lock().unwrap();
        self.epoch.check()?;
        if endpoints.len() >= 256 {
            return Err(Failure::ResourceLimit);
        }
        endpoints.push(Box::new(endpoint));
        Ok(())
    }
    pub fn publisher<T: MessageIDL>(&self, topic: &str, profile: Profile) -> Result<Output<T>> {
        let publisher = self
            .node()?
            .create_publisher(topic.qos(profile.qos()?))
            .map_err(ros)?;
        self.keep(publisher.clone())?;
        Ok(Output {
            publisher: Arc::downgrade(&publisher),
            epoch: self.epoch.clone(),
        })
    }
    pub fn subscribe<T: MessageIDL>(
        &mut self,
        topic: &str,
        profile: Profile,
        consume: impl Fn(T) + Send + Sync + 'static,
    ) -> Result<()> {
        let epoch = self.epoch.clone();
        let subscription = self
            .node()?
            .create_subscription::<T, _>(topic.qos(profile.qos()?), move |msg: T| {
                if epoch.check().is_ok() {
                    consume(msg)
                }
            })
            .map_err(ros)?;
        self.keep(subscription)
    }
    pub fn serve<S: ServiceIDL>(
        &mut self,
        name: &str,
        handle: impl Fn(S::Request) -> S::Response + Send + Sync + 'static,
    ) -> Result<()> {
        let service = self
            .node()?
            .create_service::<S, _>(name, handle)
            .map_err(ros)?;
        self.keep(service)
    }
    pub fn serve_async<S: ServiceIDL, F: Future<Output = S::Response> + Send + 'static>(
        &mut self,
        name: &str,
        handle: impl FnMut(S::Request) -> F + Send + 'static,
    ) -> Result<()> {
        let service = self
            .node()?
            .create_async_service::<S, _>(name, handle)
            .map_err(ros)?;
        self.keep(service)
    }
    pub fn action_server<A: ActionIDL, F: Future<Output = TerminatedGoal> + Send + 'static>(
        &mut self,
        name: &str,
        handle: impl FnMut(RequestedGoal<A>) -> F + Send + Sync + 'static,
    ) -> Result<()> {
        let server = self
            .node()?
            .create_action_server::<A, _>(name, handle)
            .map_err(ros)?;
        self.keep(server)
    }
    pub fn client<S: ServiceIDL>(&self, name: &str) -> Result<Rpc<S>> {
        let client = self.node()?.create_client(name).map_err(ros)?;
        self.keep(client.clone())?;
        Ok(Rpc {
            client: Arc::downgrade(&client),
            epoch: self.epoch.clone(),
        })
    }
    /// A per-call client also retires the native request board on timeout.
    /// rclrs keeps unanswered entries even after the Promise is dropped.
    pub fn isolated_call<S: ServiceIDL>(
        &self,
        name: &str,
        request: S::Request,
        budget: Duration,
    ) -> Result<impl Future<Output = Result<S::Response>> + Send + 'static> {
        let client = self.node()?.create_client::<S>(name).map_err(ros)?;
        let rpc = Rpc::<S> {
            client: Arc::downgrade(&client),
            epoch: self.epoch.clone(),
        };
        Ok(async move {
            let _client = client;
            rpc.call(request, budget).await
        })
    }
    pub fn action<A: ActionIDL>(&self, name: &str) -> Result<Actions<A>> {
        let client = self.node()?.create_action_client(name).map_err(ros)?;
        self.keep(client.clone())?;
        Ok(Actions {
            client: Arc::downgrade(&client),
            epoch: self.epoch.clone(),
        })
    }
    pub fn close(&mut self, budget: Duration) -> Result<()> {
        let start = Instant::now();
        self.epoch.closed.store(true, Release);
        for drain in self.drains.drain(..) {
            drain()
        }
        if let Some(worker) = self.thread.as_ref() {
            while !worker.is_finished() {
                if start.elapsed() >= budget {
                    return Err(Failure::ShutdownPending);
                }
                thread::sleep(Duration::from_millis(1));
            }
            self.endpoints.get_mut().unwrap().clear();
            self.node.take();
            self.thread
                .take()
                .unwrap()
                .join()
                .map_err(|_| Failure::Disconnected)??;
        }
        if self.resident().0 != 0 {
            return Err(Failure::ShutdownPending);
        }
        Ok(())
    }
}
impl Drop for Session {
    fn drop(&mut self) {
        let _ = self.close(Duration::from_secs(1));
    }
}

pub struct Output<T: MessageIDL> {
    publisher: Weak<PublisherState<T>>,
    epoch: Arc<Epoch>,
}
impl<T: MessageIDL> Output<T> {
    pub fn matches(&self) -> Result<usize> {
        self.epoch.check()?;
        self.publisher
            .upgrade()
            .ok_or(Failure::Closed)?
            .get_subscription_count()
            .map_err(ros)
    }
    pub fn forward(&self, msg: &T) -> Result<()> {
        self.epoch.check()?;
        self.publisher
            .upgrade()
            .ok_or(Failure::Closed)?
            .publish(msg)
            .map_err(ros)
    }
    pub fn send(&self, msg: T) -> Result<()> {
        self.epoch.check()?;
        self.publisher
            .upgrade()
            .ok_or(Failure::Closed)?
            .publish(msg)
            .map_err(ros)
    }
    pub fn generation(&self) -> u64 {
        self.epoch.generation
    }
}

pub struct Rpc<S: ServiceIDL> {
    client: Weak<ClientState<S>>,
    epoch: Arc<Epoch>,
}
impl<S: ServiceIDL> Rpc<S> {
    pub async fn call(&self, request: S::Request, budget: Duration) -> Result<S::Response> {
        self.epoch.check()?;
        let result = timeout(budget, async {
            let client = self.client.upgrade().ok_or(Failure::Closed)?;
            while !client.service_is_ready().map_err(ros)? {
                self.epoch.check()?;
                async_std::task::sleep(Duration::from_millis(5)).await;
            }
            self.epoch.check()?;
            let mut reply: Promise<S::Response> = client.call(request).map_err(ros)?;
            loop {
                self.epoch.check()?;
                if let Ok(value) = timeout(Duration::from_millis(5), &mut reply).await {
                    return value.map_err(|_| Failure::Disconnected);
                }
            }
        })
        .await
        .map_err(|_| Failure::DeadlineUnknown)??;
        self.epoch.check()?;
        Ok(result)
    }
}

pub struct Actions<A: ActionIDL> {
    client: Weak<ActionClientState<A>>,
    epoch: Arc<Epoch>,
}
pub struct Goal<A: ActionIDL> {
    pub id: GoalUuid,
    client: GoalClient<A>,
    epoch: Arc<Epoch>,
}
impl<A: ActionIDL> Actions<A> {
    pub async fn start(&self, goal: A::Goal, budget: Duration) -> Result<Goal<A>> {
        self.epoch.check()?;
        timeout(budget, async {
            let client = self.client.upgrade().ok_or(Failure::Closed)?;
            while !client.server_is_available().map_err(ros)? {
                self.epoch.check()?;
                async_std::task::sleep(Duration::from_millis(5)).await;
            }
            self.epoch.check()?;
            let request = client.try_request_goal(goal).map_err(ros)?;
            let id = *request.goal_id();
            let mut request = Box::pin(request);
            let client = loop {
                self.epoch.check()?;
                if let Ok(value) = timeout(Duration::from_millis(5), request.as_mut()).await {
                    break value.ok_or(Failure::Rejected)?;
                }
            };
            self.epoch.check()?;
            Ok(Goal {
                id,
                client,
                epoch: self.epoch.clone(),
            })
        })
        .await
        .map_err(|_| Failure::DeadlineUnknown)?
    }
}
impl<A: ActionIDL> Goal<A> {
    /// Split feedback, cancellation and result work for a single admitted UUID.
    pub fn into_client(self) -> GoalClient<A> {
        self.client
    }

    pub async fn feedback(&mut self, budget: Duration) -> Result<A::Feedback> {
        self.epoch.check()?;
        let value = timeout(budget, self.client.feedback.recv())
            .await
            .map_err(|_| Failure::DeadlineUnknown)?
            .ok_or(Failure::Disconnected)?;
        self.epoch.check()?;
        Ok(value)
    }
    /// Acknowledgment alone never implies a cancelled terminal result.
    pub async fn cancel(&self, budget: Duration) -> Result<bool> {
        self.epoch.check()?;
        let ack = self.client.cancellation.try_cancel().map_err(ros)?;
        let outcome = timeout(budget, ack)
            .await
            .map_err(|_| Failure::DeadlineUnknown)?;
        self.epoch.check()?;
        Ok(outcome.is_accepted())
    }
    pub async fn result(&self, budget: Duration) -> Result<(GoalStatusCode, A::Result)> {
        self.epoch.check()?;
        let value = timeout(budget, self.client.result.clone())
            .await
            .map_err(|_| Failure::DeadlineUnknown)?;
        self.epoch.check()?;
        Ok(value)
    }
}
