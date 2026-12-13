use async_std::task::block_on;
use auto_ros2::{frame::*, session::*};
use rclrs::MandatoryParameter;
use std::{
    any::Any,
    collections::HashMap,
    sync::{
        atomic::{AtomicI32, AtomicUsize, Ordering::*},
        Arc, Mutex, OnceLock,
    },
    time::Duration,
};
#[allow(unused_imports, dead_code)]
mod schema {
    include!(env!("ROS_BINDINGS"));
}
struct NodeState {
    session: Session,
    #[cfg(not(feature = "legacy"))]
    payload: Arc<Metrics>,
    #[cfg(not(feature = "legacy"))]
    retain_enabled: bool,
    items: HashMap<i32, Resource>,
    #[cfg(feature = "legacy")]
    meter: Arc<Metrics>,
}
static NEXT: AtomicI32 = AtomicI32::new(1);
fn id() -> Result<i32> {
    NEXT.fetch_update(Relaxed, Relaxed, |n| n.checked_add(1))
        .map_err(|_| Failure::ResourceLimit)
}
impl NodeState {
    fn put<T: Any + Send>(&mut self, t: T) -> Result<i32> {
        if self.items.len() >= 256 {
            return Err(Failure::ResourceLimit);
        }
        let k = id()?;
        self.items.insert(k, Box::new(t));
        Ok(k)
    }
    fn get<T: Any>(&self, k: i32) -> Result<&T> {
        self.items
            .get(&k)
            .and_then(|v| v.downcast_ref())
            .ok_or(Failure::WrongSession)
    }
    fn take<T: Any>(&mut self, k: i32) -> Result<T> {
        self.get::<T>(k)?;
        Ok(*self.items.remove(&k).unwrap().downcast().unwrap())
    }
}
type State = Arc<Mutex<NodeState>>;
fn nodes() -> &'static Mutex<HashMap<i32, State>> {
    static NODES: OnceLock<Mutex<HashMap<i32, State>>> = OnceLock::new();
    NODES.get_or_init(Default::default)
}
fn with<R>(node: i32, f: impl FnOnce(&mut NodeState) -> Result<R>) -> Result<R> {
    let state = nodes()
        .lock()
        .unwrap()
        .get(&node)
        .cloned()
        .ok_or(Failure::Closed)?;
    let mut state = state.lock().unwrap();
    state.session.node()?;
    f(&mut state)
}
fn fault(e: Failure) -> i32 {
    match e {
        Failure::Closed => -1,
        Failure::WrongSession => -12,
        Failure::DeadlineUnknown => -110,
        Failure::Rejected => -13,
        Failure::Disconnected => -107,
        Failure::ResourceLimit => -34,
        Failure::InvalidQos => -22,
        Failure::BorrowOnly => -95,
        Failure::Transferred => -32,
        Failure::InvalidLayout => -74,
        Failure::ShutdownPending => -16,
        Failure::Provider(reason) => {
            eprintln!("ROS provider: {reason}");
            -5
        }
    }
}
fn code(v: Result<i32>) -> i32 {
    v.unwrap_or_else(fault)
}
fn budget(ms: i32) -> Result<Duration> {
    if !(1..=30000).contains(&ms) {
        return Err(Failure::Rejected);
    }
    Ok(Duration::from_millis(ms as u64))
}
enum Completion {
    Scalar,
    Handle(i32),
    #[cfg(not(feature = "legacy"))]
    #[allow(dead_code)] // A publisher-only selection has no receive operations.
    Record(i32),
    #[cfg(feature = "legacy")]
    Frame(i32),
}
#[cfg(feature = "legacy")]
type DescriptorMap = HashMap<u64, (i32, Box<[u8; 4]>)>;
#[cfg(feature = "legacy")]
fn descriptors() -> &'static Mutex<DescriptorMap> {
    static MAP: OnceLock<Mutex<DescriptorMap>> = OnceLock::new();
    MAP.get_or_init(Default::default)
}
#[cfg(feature = "legacy")]
unsafe extern "C" fn drop_frame(id: u64) {
    let removed = descriptors().lock().unwrap().remove(&id);
    if let Some((node, _)) = removed {
        ros_release(node, id as i32);
    }
}
fn finish(ctx: i64, port: u64, completion: Completion, value: i32) {
    match completion {
        #[cfg(not(feature = "legacy"))]
        Completion::Record(node) => deliver(node, ctx, port, value),
        #[cfg(feature = "legacy")]
        Completion::Frame(node) => {
            if value <= 0 {
                ace_port_complete_status(ctx, port, value);
                return;
            }
            // The host owns this four-byte descriptor through take, cancel or
            // drain. The RMW payload stays in the session behind the key.
            let bytes = Box::new(value.to_le_bytes());
            let ptr = bytes.as_ptr();
            let owner = value as u64;
            descriptors().lock().unwrap().insert(owner, (node, bytes));
            ace_port_complete_view(ctx, port, ptr, 4, owner, 1, drop_frame);
        }
        other => {
            if ace_port_complete_i32(ctx, port, value) != 0 && value > 0 {
                if let Completion::Handle(node) = other {
                    ros_release(node, value);
                }
            }
        }
    }
}
static ACTIVE: AtomicUsize = AtomicUsize::new(0);
struct WaitSlot;
impl WaitSlot {
    fn reserve() -> Result<Arc<Self>> {
        ACTIVE
            .fetch_update(AcqRel, Acquire, |v| (v < 64).then_some(v + 1))
            .map_err(|_| Failure::ResourceLimit)?;
        Ok(Arc::new(Self))
    }
}
impl Drop for WaitSlot {
    fn drop(&mut self) {
        ACTIVE.fetch_sub(1, Release);
    }
}
fn event(
    completion: Completion,
    ctx: i64,
    port: u64,
    run: impl FnOnce() -> Result<i32> + Send + 'static,
) -> i32 {
    match WaitSlot::reserve() {
        Ok(slot) => event_in_slot(completion, ctx, port, slot, run),
        Err(e) => fault(e),
    }
}
fn event_in_slot(
    completion: Completion,
    ctx: i64,
    port: u64,
    slot: Arc<WaitSlot>,
    run: impl FnOnce() -> Result<i32> + Send + 'static,
) -> i32 {
    let worker = std::thread::Builder::new().spawn(move || {
        let value =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| code(run()))).unwrap_or(-5);
        drop(slot);
        finish(ctx, port, completion, value);
    });
    if worker.is_err() {
        return -5;
    }
    0
}

// A program may exit with an error before it reaches ros_close. Stop the
// executor before ROS library static destructors run. This last process
// cleanup never turns an incomplete close into a successful user operation.
#[cfg(not(feature = "legacy"))]
fn register_shutdown() -> Result<()> {
    static INSTALLED: OnceLock<bool> = OnceLock::new();
    extern "C" {
        fn atexit(callback: extern "C" fn()) -> i32;
    }
    extern "C" fn shutdown() {
        let _ = std::panic::catch_unwind(|| {
            let remaining = std::mem::take(&mut *nodes().lock().unwrap());
            for (_, state) in remaining {
                let mut s = state.lock().unwrap();
                s.items.clear();
                let _ = s.session.close(Duration::from_secs(1));
            }
        });
    }
    // SAFETY: Linux process callback with C ABI. The project provider is
    // linked with -z,nodelete and stays mapped throughout process teardown.
    if *INSTALLED.get_or_init(|| unsafe { atexit(shutdown) == 0 }) {
        Ok(())
    } else {
        Err(Failure::ResourceLimit)
    }
}

// auto-ffi fn ros_open symbol=ros2.open.v1 form=pure ret=i32
pub fn ros_open(name: &str, namespace: &str) -> i32 {
    code((|| {
        let args = std::env::args().skip_while(|a| a != "--ros-args").collect();
        let session = Session::open(name, namespace, args)?;
        #[cfg(not(feature = "legacy"))]
        register_shutdown()?;
        let mut map = nodes().lock().unwrap();
        if map.len() >= 16 {
            return Err(Failure::ResourceLimit);
        }
        let n = id()?;
        map.insert(
            n,
            Arc::new(Mutex::new(NodeState {
                session,
                items: HashMap::new(),
                #[cfg(not(feature = "legacy"))]
                payload: Arc::default(),
                #[cfg(not(feature = "legacy"))]
                retain_enabled: true,
                #[cfg(feature = "legacy")]
                meter: Arc::default(),
            })),
        );
        Ok(n)
    })())
}
// auto-ffi fn ros_close symbol=ros2.close.v1 form=complete_event
pub fn ros_close(ctx: i64, port: u64, node: i32, ms: i32) -> i32 {
    event(Completion::Scalar, ctx, port, move || {
        let t = budget(ms)?;
        let Some(state) = nodes().lock().unwrap().get(&node).cloned() else {
            return Ok(0);
        };
        {
            let mut s = state.lock().unwrap();
            #[cfg(feature = "legacy")]
            s.items.clear();
            #[cfg(not(feature = "legacy"))]
            s.items
                .retain(|_, value| value.is::<Reading>() || value.is::<payload::Lease>());
            s.session.close(t)?;
        }
        nodes().lock().unwrap().remove(&node);
        Ok(0)
    })
}
// auto-ffi fn ros_release symbol=ros2.release.v1 form=pure ret=i32
pub fn ros_release(node: i32, key: i32) -> i32 {
    code(with(node, |s| {
        #[cfg(not(feature = "legacy"))]
        if s.get::<Reading>(key).is_ok() || s.get::<payload::Lease>(key).is_ok() {
            return Err(Failure::WrongSession);
        }
        s.items.remove(&key).ok_or(Failure::WrongSession)?;
        Ok(0)
    }))
}
// auto-ffi fn ros_log symbol=ros2.log.v1 form=pure ret=i32
pub fn ros_log(node: i32, text: &str) -> i32 {
    code(with(node, |s| s.session.log(text).map(|_| 0)))
}
// auto-ffi fn ros_graph symbol=ros2.graph.v1 form=pure ret=i32
pub fn ros_graph(node: i32, name: &str) -> i32 {
    code(with(node, |s| {
        Ok(s.session.graph()?.contains_key(name) as i32)
    }))
}
// auto-ffi fn ros_integer symbol=ros2.integer.v1 form=pure ret=i32
pub fn ros_integer(node: i32, name: &str, initial: i32) -> i32 {
    code(with(node, |s| {
        let p = s
            .session
            .integer(name, initial.into(), i32::MIN.into(), i32::MAX.into())?;
        s.put(p)
    }))
}
// auto-ffi fn ros_get symbol=ros2.get.v1 form=pure ret=i32
pub fn ros_get(node: i32, key: i32) -> i32 {
    code(with(node, |s| {
        let value = s.get::<MandatoryParameter<i64>>(key)?.get();
        s.put(value)
    }))
}
// auto-ffi fn ros_value symbol=ros2.value.v1 form=pure ret=i64
pub fn ros_value(node: i32, key: i32) -> i64 {
    with(node, |s| s.get::<i64>(key).copied()).unwrap_or_else(|e| i64::from(fault(e)))
}
// auto-ffi fn ros_now symbol=ros2.now.v1 form=pure ret=i32
pub fn ros_now(node: i32) -> i32 {
    code(with(node, |s| {
        let ns = s.session.now_ns()?;
        s.put(ns)
    }))
}
#[derive(Clone)]
struct Rx {
    queue: async_std::channel::Receiver<i64>,
    #[cfg(feature = "legacy")]
    metrics: Arc<Metrics>,
}
// auto-ffi fn ros_timer symbol=ros2.timer.v1 form=pure ret=i32
pub fn ros_timer(node: i32, period: i32) -> i32 {
    code(with(node, |s| {
        let (tx, rx) = async_std::channel::bounded::<i64>(1);
        let metrics = Arc::new(Metrics::default());
        let m = metrics.clone();
        s.session.timer(budget(period)?, move || {
            if tx.try_send(1).is_err() {
                m.refused.fetch_add(1, Relaxed);
            }
        })?;
        s.put(Rx {
            queue: rx,
            #[cfg(feature = "legacy")]
            metrics,
        })
    }))
}
// auto-ffi fn ros_next symbol=ros2.next.v1 form=complete_event
pub fn ros_next(ctx: i64, port: u64, node: i32, key: i32, ms: i32) -> i32 {
    event(Completion::Handle(node), ctx, port, move || {
        let rx = with(node, |s| s.get::<Rx>(key).cloned())?;
        let v = block_on(async_std::future::timeout(budget(ms)?, rx.queue.recv()))
            .map_err(|_| Failure::DeadlineUnknown)?
            .map_err(|_| Failure::Disconnected)?;
        with(node, |s| s.put(v))
    })
}

// Profile bits: reliable = 1, transient_local = 2.
fn profile(flags: i32, depth: i32) -> Result<Profile> {
    if !(0..=3).contains(&flags) {
        return Err(Failure::InvalidQos);
    }
    let p = Profile {
        depth: depth as u32,
        reliable: flags & 1 != 0,
        transient_local: flags & 2 != 0,
    };
    p.qos()?;
    Ok(p)
}
