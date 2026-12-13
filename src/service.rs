//! Bounded service admission for the pinned rclrs BasicExecutor.
//! No Auto code or waits in the native request callback.
use crate::frame::Hold;
use crate::session::{ros, Failure, Result, Session};
use async_std::channel::{bounded, Sender};
use rclrs::{Service, ServiceIDL};
use std::collections::{HashMap, VecDeque};
use std::sync::{
    atomic::{AtomicUsize, Ordering::*},
    Arc, Mutex, Weak,
};
use std::time::{Duration, Instant};

pub const CAPACITY: usize = 4;

#[derive(Default)]
pub struct Activity {
    pub active: AtomicUsize,
    pub peak: AtomicUsize,
    pub started: AtomicUsize,
    pub released: AtomicUsize,
}
struct Task(Arc<Activity>);
impl Task {
    fn enter(activity: &Arc<Activity>) -> Self {
        activity.started.fetch_add(1, Relaxed);
        let live = activity.active.fetch_add(1, AcqRel) + 1;
        activity.peak.fetch_max(live, Relaxed);
        Self(activity.clone())
    }
}
impl Drop for Task {
    fn drop(&mut self) {
        self.0.released.fetch_add(1, Relaxed);
        self.0.active.fetch_sub(1, Release);
    }
}

type Channel<S> = Sender<(
    <S as ServiceIDL>::Response,
    Hold,
    std::sync::mpsc::SyncSender<()>,
)>;
struct State<S: ServiceIDL> {
    endpoint: Option<Service<S>>,
    queue: VecDeque<(u64, S::Request, Hold)>,
    waiting: HashMap<u64, Channel<S>>,
    error: Option<Failure>,
    serial: u64,
}
impl<S: ServiceIDL> State<S> {
    fn stop(&mut self, reason: Failure) {
        // Dropping ServiceState removes its WaitableLifecycle before the
        // next wait-set iteration. No more callbacks can fill a backlog.
        self.endpoint.take();
        self.error.get_or_insert(reason);
        self.queue.clear();
        self.waiting.clear();
    }
}

pub struct Server<S: ServiceIDL> {
    state: Arc<Mutex<State<S>>>,
    pub activity: Arc<Activity>,
}
impl<S: ServiceIDL> Drop for Server<S> {
    fn drop(&mut self) {
        self.state.lock().unwrap().stop(Failure::Closed);
    }
}

pub struct Reply<S: ServiceIDL> {
    owner: Weak<Mutex<State<S>>>,
    id: u64,
}
impl<S: ServiceIDL> Drop for Reply<S> {
    fn drop(&mut self) {
        if let Some(owner) = self.owner.upgrade() {
            let mut state = owner.lock().unwrap();
            if state.waiting.contains_key(&self.id) {
                state.stop(Failure::Disconnected);
            }
        }
    }
}

impl<S: ServiceIDL> Server<S> {
    pub fn queued(&self) -> usize {
        self.state.lock().unwrap().queue.len()
    }
    pub fn unanswered(&self) -> usize {
        self.state.lock().unwrap().waiting.len()
    }
    pub fn take(&self, budget: Duration) -> Result<(S::Request, Hold, Reply<S>)> {
        let start = Instant::now();
        loop {
            {
                let mut s = self.state.lock().unwrap();
                if let Some(error) = &s.error {
                    return Err(error.clone());
                }
                if let Some((id, request, hold)) = s.queue.pop_front() {
                    return Ok((
                        request,
                        hold,
                        Reply {
                            owner: Arc::downgrade(&self.state),
                            id,
                        },
                    ));
                }
            }
            if start.elapsed() >= budget {
                return Err(Failure::DeadlineUnknown);
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    pub fn issued(&self, reply: &Reply<S>) -> bool {
        reply.owner.ptr_eq(&Arc::downgrade(&self.state))
    }
    pub fn owns(&self, reply: &Reply<S>) -> bool {
        self.issued(reply) && self.state.lock().unwrap().waiting.contains_key(&reply.id)
    }
    pub fn reply(&self, right: &Reply<S>, value: S::Response, hold: Hold) -> Result<()> {
        if !self.owns(right) {
            return Err(Failure::WrongSession);
        }
        let mut s = self.state.lock().unwrap();
        let tx = s.waiting.remove(&right.id).ok_or(Failure::Disconnected)?;
        let (accepted, ack) = std::sync::mpsc::sync_channel(1);
        if tx.try_send((value, hold, accepted)).is_err() {
            s.stop(Failure::Disconnected);
            return Err(Failure::Disconnected);
        }
        drop(s);
        // The executor must have taken the value before the application
        // may close its session. This confirms local handoff, not delivery.
        ack.recv_timeout(Duration::from_secs(1)).map_err(|_| {
            self.state.lock().unwrap().stop(Failure::Disconnected);
            Failure::Disconnected
        })
    }
}

impl Session {
    pub fn bounded_service<S: ServiceIDL>(
        &mut self,
        name: &str,
        measure: fn(&S::Request) -> Result<usize>,
    ) -> Result<Server<S>> {
        let state = Arc::new(Mutex::new(State::<S> {
            endpoint: None,
            queue: VecDeque::new(),
            waiting: HashMap::new(),
            error: None,
            serial: 0,
        }));
        let activity = Arc::new(Activity::default());
        let account = self.account();
        let stats = activity.clone();
        let weak = Arc::downgrade(&state);
        let mut installing = state.lock().unwrap();
        installing.endpoint = Some(
            self.node()?
                .create_async_service::<S, _>(name, move |msg: S::Request| {
                    // Account synchronously, including the task that trips the limit.
                    let task = Task::enter(&stats);
                    let (tx, rx) = bounded(1);
                    if let Some(owner) = weak.upgrade() {
                        let mut s = owner.lock().unwrap();
                        if s.error.is_none() {
                            let admission = (|| {
                                if stats.active.load(Acquire) > CAPACITY {
                                    return Err(Failure::ResourceLimit);
                                }
                                let hold = account.reserve(measure(&msg)?)?;
                                let id = s.serial.checked_add(1).ok_or(Failure::ResourceLimit)?;
                                s.serial = id;
                                s.waiting.insert(id, tx);
                                s.queue.push_back((id, msg, hold));
                                Ok(())
                            })();
                            if let Err(e) = admission {
                                s.stop(e);
                            }
                        }
                    }
                    async move {
                        let _task = task;
                        if let Ok((response, _hold, accepted)) = rx.recv().await {
                            let _ = accepted.try_send(());
                            return response;
                        }
                        // rclrs 0.8 BasicExecutor retains a pending Task only via
                        // registered wakers. The disconnected receive is gone and
                        // this future stores no waker. Drop (including _task) is
                        // checked before shutdown by the saturation integration test.
                        std::future::pending().await
                    }
                })
                .map_err(ros)?,
        );
        drop(installing);
        let weak = Arc::downgrade(&state);
        // Bound drain hooks by the same registration budget as topics.
        self.keep(weak.clone())?;
        self.drains.push(Box::new(move || {
            if let Some(owner) = weak.upgrade() {
                owner.lock().unwrap().stop(Failure::Closed);
            }
        }));
        Ok(Server { state, activity })
    }
}
