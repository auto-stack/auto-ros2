//! Bounded queues of owned RMW samples. No callback re-enters Auto.
use crate::layout::{Owner, View};
use crate::session::{Epoch, Failure, Output, Profile, Result, Session};
use rclrs::MessageIDL;
#[cfg(feature = "sensors")]
use ros_env::sensor_msgs::msg::rmw::{Image, PointCloud2};
use std::collections::VecDeque;
use std::sync::{
    atomic::{AtomicU64, AtomicUsize, Ordering::*},
    Arc, Mutex,
};
use std::time::{Duration, Instant};

pub trait Payload: MessageIDL {
    fn bytes(&self) -> &[u8];
    fn checked(&self, id: Owner) -> Result<View<'_>>;
}
#[cfg(feature = "sensors")]
impl Payload for Image {
    fn bytes(&self) -> &[u8] {
        &self.data
    }
    fn checked(&self, id: Owner) -> Result<View<'_>> {
        crate::native::image(id, self).map_err(|_| Failure::InvalidLayout)
    }
}
#[cfg(feature = "sensors")]
impl Payload for PointCloud2 {
    fn bytes(&self) -> &[u8] {
        &self.data
    }
    fn checked(&self, id: Owner) -> Result<View<'_>> {
        crate::native::cloud(id, self).map_err(|_| Failure::InvalidLayout)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Retained,
    Materialized,
}
#[derive(Clone, Copy, Debug)]
pub enum Policy {
    Retain,
    CopyIfUnavailable,
    BorrowOnly,
}
#[derive(Clone, Copy, Debug)]
pub enum Overflow {
    Oldest,
    Newest,
}

#[derive(Default)]
pub struct Metrics {
    pub accepted: AtomicUsize,
    pub released: AtomicUsize,
    pub encodes: AtomicUsize,
    pub encoded_bytes: AtomicUsize,
    pub copies: AtomicUsize,
    pub copied_bytes: AtomicUsize,
    pub evicted: AtomicUsize,
    pub refused: AtomicUsize,
    pub invalid_layout: AtomicUsize,
    pub over_budget: AtomicUsize,
    pub published: AtomicUsize,
    pub publish_failed: AtomicUsize,
}
static NEXT: AtomicU64 = AtomicU64::new(1);

pub struct Hold {
    adopted: Vec<Arc<Hold>>,
    epoch: Arc<Epoch>,
    size: usize,
    metrics: Arc<Metrics>,
}
impl Hold {
    fn acquire(epoch: &Arc<Epoch>, size: usize, metrics: &Arc<Metrics>) -> Result<Self> {
        let mut live = epoch.resident.lock().unwrap();
        epoch.check()?;
        if live.0 >= 256 || size > (64 << 20) - live.1 {
            return Err(Failure::ResourceLimit);
        }
        live.0 += 1;
        live.1 += size;
        metrics.accepted.fetch_add(1, Relaxed);
        Ok(Self {
            adopted: Vec::new(),
            epoch: epoch.clone(),
            size,
            metrics: metrics.clone(),
        })
    }
}
impl Drop for Hold {
    fn drop(&mut self) {
        let mut live = self.epoch.resident.lock().unwrap();
        live.0 -= 1;
        live.1 -= self.size;
        self.metrics.released.fetch_add(1, Release);
    }
}

/// Clone into executor callbacks. All handles share the frame ledger.
#[derive(Clone)]
pub struct Account {
    epoch: Arc<Epoch>,
    metrics: Arc<Metrics>,
}

impl Session {
    pub fn account(&self) -> Account {
        Account {
            epoch: self.epoch.clone(),
            metrics: Arc::default(),
        }
    }
}

impl Account {
    pub fn reserve(&self, bytes: usize) -> Result<Hold> {
        Hold::acquire(&self.epoch, bytes, &self.metrics)
    }
}

impl Hold {
    /// A final message can own multiple already charged field buffers.
    pub fn adopt(&mut self, other: Arc<Hold>) {
        self.adopted.push(other)
    }
    pub fn charged(&self) -> usize {
        self.size
    }
    /// Charge before allocating variable-width storage for this record.
    pub fn grow(&mut self, bytes: usize) -> Result<()> {
        let mut live = self.epoch.resident.lock().unwrap();
        self.epoch.check()?;
        if bytes > (64 << 20) - live.1 {
            return Err(Failure::ResourceLimit);
        }
        live.1 += bytes;
        self.size += bytes;
        Ok(())
    }
}

struct Storage<M> {
    data: M,
    id: Owner,
    mode: Mode,
    _hold: Hold,
}
pub struct Frame<M>(Arc<Storage<M>>);
impl<M> Clone for Frame<M> {
    fn clone(&self) -> Self {
        Self(self.0.clone())
    }
}

impl<M: Payload> Frame<M> {
    pub fn id(&self) -> Owner {
        self.0.id
    }
    pub fn mode(&self) -> Mode {
        self.0.mode
    }
    pub fn size(&self) -> usize {
        self.0._hold.size
    }
    /// Compare two live buffers without exporting an address or a borrow.
    pub fn shares_payload(&self, session: &Session, other: &Self) -> Result<bool> {
        self.0._hold.epoch.matches(session)?;
        other.0._hold.epoch.matches(session)?;
        if self.size() == 0 || other.size() == 0 {
            return Err(Failure::Rejected);
        }
        Ok(std::ptr::eq(self.0.data.bytes(), other.0.data.bytes()))
    }
    pub fn read<R>(
        &self,
        session: &Session,
        read: impl for<'a> FnOnce(View<'a>) -> R,
    ) -> Result<R> {
        self.0._hold.epoch.matches(session)?;
        let view = self.0.data.checked(self.id())?;
        Ok(read(view))
    }
    /// Reborrow on another worker after transferring a retained owner.
    pub fn read_owned<R>(&self, read: impl for<'a> FnOnce(View<'a>) -> R) -> Result<R> {
        self.0._hold.epoch.check()?;
        Ok(read(self.0.data.checked(self.id())?))
    }
    pub fn forward(&self, session: &Session, out: &Output<M>) -> Result<()> {
        self.0._hold.epoch.matches(session)?;
        if out.generation() != session.generation() {
            return Err(Failure::WrongSession);
        }
        out.forward(&self.0.data)
    }
    pub fn retain(&self, session: &Session, can_retain: bool, policy: Policy) -> Result<Self> {
        self.0._hold.epoch.matches(session)?;
        if can_retain || self.mode() == Mode::Materialized {
            return Ok(self.clone());
        }
        if !matches!(policy, Policy::CopyIfUnavailable) {
            return Err(Failure::BorrowOnly);
        }
        self.independent(session)
    }
    pub fn independent(&self, session: &Session) -> Result<Self> {
        self.0._hold.epoch.matches(session)?;
        let metrics = &self.0._hold.metrics;
        let hold = Hold::acquire(&session.epoch, self.size(), metrics)?;
        let data = self.0.data.clone();
        metrics.copies.fetch_add(1, Relaxed);
        metrics.copied_bytes.fetch_add(self.size(), Relaxed);
        Ok(Self(Arc::new(Storage {
            data,
            mode: Mode::Materialized,
            _hold: hold,
            id: Owner {
                id: NEXT.fetch_add(1, Relaxed),
                generation: session.generation(),
            },
        })))
    }
}

struct Queue<M> {
    frames: VecDeque<Frame<M>>,
    bytes: usize,
    limit: usize,
    depth: usize,
    overflow: Overflow,
}
impl<M: Payload> Queue<M> {
    fn insert(&mut self, epoch: &Arc<Epoch>, metrics: &Arc<Metrics>, msg: M) -> Result<()> {
        let size = msg.bytes().len();
        let id = Owner {
            id: NEXT.fetch_add(1, Relaxed),
            generation: epoch.generation,
        };
        msg.checked(id)?;
        if size > self.limit {
            return Err(Failure::ResourceLimit);
        }
        while self.frames.len() >= self.depth || size > self.limit - self.bytes {
            if matches!(self.overflow, Overflow::Newest) {
                return Err(Failure::ResourceLimit);
            }
            self.pop();
            metrics.evicted.fetch_add(1, Relaxed);
        }
        let hold = Hold::acquire(epoch, size, metrics)?;
        self.frames.push_back(Frame(Arc::new(Storage {
            data: msg,
            id,
            mode: Mode::Retained,
            _hold: hold,
        })));
        self.bytes += size;
        Ok(())
    }
    fn pop(&mut self) -> Option<Frame<M>> {
        let f = self.frames.pop_front()?;
        self.bytes -= f.size();
        Some(f)
    }
}
pub struct Inbox<M> {
    epoch: Arc<Epoch>,
    queue: Arc<Mutex<Queue<M>>>,
    pub metrics: Arc<Metrics>,
}
impl<M: Payload> Inbox<M> {
    pub fn take(&self) -> Result<Option<Frame<M>>> {
        let mut q = self.queue.lock().unwrap();
        self.epoch.check()?;
        Ok(q.pop())
    }
    pub async fn receive(&self, budget: Duration) -> Result<Frame<M>> {
        let start = Instant::now();
        loop {
            if let Some(frame) = self.take()? {
                return Ok(frame);
            }
            if start.elapsed() >= budget {
                return Err(Failure::DeadlineUnknown);
            }
            async_std::task::sleep(Duration::from_millis(2)).await;
        }
    }
}

impl Session {
    pub fn inbox<M: Payload>(
        &mut self,
        topic: &str,
        profile: Profile,
        bytes: usize,
        overflow: Overflow,
    ) -> Result<Inbox<M>> {
        if bytes == 0 || bytes > 64 << 20 {
            return Err(Failure::ResourceLimit);
        }
        let queue = Arc::new(Mutex::new(Queue {
            frames: VecDeque::new(),
            bytes: 0,
            limit: bytes,
            depth: profile.depth as usize,
            overflow,
        }));
        let metrics = Arc::new(Metrics::default());
        let epoch = self.epoch.clone();
        let q = queue.clone();
        let m = metrics.clone();
        self.subscribe::<M>(topic, profile, move |msg| {
            if let Err(err) = q.lock().unwrap().insert(&epoch, &m, msg) {
                match err {
                    Failure::InvalidLayout => {
                        m.invalid_layout.fetch_add(1, Relaxed);
                    }
                    Failure::ResourceLimit => {
                        m.over_budget.fetch_add(1, Relaxed);
                    }
                    _ => {}
                }
                m.refused.fetch_add(1, Relaxed);
            }
        })?;
        let q = queue.clone();
        self.drains.push(Box::new(move || {
            let pending = {
                let mut state = q.lock().unwrap();
                state.bytes = 0;
                std::mem::take(&mut state.frames)
            };
            drop(pending);
        }));
        Ok(Inbox {
            epoch: self.epoch.clone(),
            queue,
            metrics,
        })
    }
}

/// Owns the final RMW output. A failed preflight keeps the value. After
/// handing it to publish, even a transport failure consumes it.
pub struct Writer<M> {
    value: Option<M>,
    id: Owner,
    hold: Option<Hold>,
}
impl<M: Payload> Writer<M> {
    pub fn new(session: &Session, msg: M, metrics: &Arc<Metrics>) -> Result<Self> {
        let id = Owner {
            id: NEXT.fetch_add(1, Relaxed),
            generation: session.generation(),
        };
        let hold = Hold::acquire(&session.epoch, msg.bytes().len(), metrics)?;
        msg.checked(id)?;
        Ok(Self {
            value: Some(msg),
            id,
            hold: Some(hold),
        })
    }
    pub fn write<R>(&mut self, mutate: impl for<'a> FnOnce(&'a mut [u8]) -> R) -> Result<R>
    where
        M: Writable,
    {
        self.hold
            .as_ref()
            .ok_or(Failure::Transferred)?
            .epoch
            .check()?;
        Ok(mutate(
            self.value.as_mut().ok_or(Failure::Transferred)?.bytes_mut(),
        ))
    }
    pub fn publish(&mut self, out: &Output<M>) -> Result<()> {
        let hold = self.hold.as_ref().ok_or(Failure::Transferred)?;
        if self.id.generation != out.generation() {
            return Err(Failure::WrongSession);
        }
        hold.epoch.check()?;
        self.transfer(|msg| out.send(msg))
    }
    fn transfer(&mut self, send: impl FnOnce(M) -> Result<()>) -> Result<()> {
        let hold = self.hold.as_ref().ok_or(Failure::Transferred)?;
        let sent = send(self.value.take().ok_or(Failure::Transferred)?);
        if sent.is_ok() {
            hold.metrics.published.fetch_add(1, Relaxed);
        } else {
            hold.metrics.publish_failed.fetch_add(1, Relaxed);
        }
        self.hold.take();
        sent
    }
}
pub trait Writable: Payload {
    fn bytes_mut(&mut self) -> &mut [u8];
}
#[cfg(feature = "sensors")]
impl Writable for Image {
    fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }
}
#[cfg(feature = "sensors")]
impl Writable for PointCloud2 {
    fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }
}

#[cfg(all(test, feature = "sensors"))]
mod tests {
    use super::*;
    #[test]
    fn transport_error_consumes_exactly_once() {
        let mut s = Session::open("failure", "/lab", vec![]).unwrap();
        let m = Arc::new(Metrics::default());
        let mut output = Writer::new(
            &s,
            Image {
                encoding: "mono8".into(),
                ..Default::default()
            },
            &m,
        )
        .unwrap();
        assert_eq!(
            output.transfer(|_| Err(Failure::Disconnected)),
            Err(Failure::Disconnected)
        );
        assert_eq!(output.write(|_| ()), Err(Failure::Transferred));
        assert_eq!(output.transfer(|_| Ok(())), Err(Failure::Transferred));
        assert_eq!(m.publish_failed.load(Acquire), 1);
        assert_eq!(m.released.load(Acquire), 1);
        s.close(Duration::from_secs(1)).unwrap();
    }
}

/// Explicit CDR1 little-endian export. Native forwarding never calls this.
#[cfg(feature = "sensors")]
impl Frame<Image> {
    pub fn image_cdr(&self, session: &Session) -> Result<Vec<u8>> {
        self.0._hold.epoch.matches(session)?;
        fn align(out: &mut Vec<u8>) {
            out.resize((out.len() + 3) & !3, 0)
        }
        fn string(out: &mut Vec<u8>, text: &[u8]) {
            out.extend_from_slice(&(text.len() as u32).to_le_bytes());
            out.extend_from_slice(text);
        }
        let msg = &self.0.data;
        let frame = msg.header.frame_id.to_cstr().to_bytes_with_nul();
        let encoding = msg.encoding.to_cstr().to_bytes_with_nul();
        if frame.len() > 65536 || encoding.len() > 65536 {
            return Err(Failure::ResourceLimit);
        }
        let capacity = msg.data.len() + frame.len() + encoding.len() + 48;
        if capacity > 64 << 20 {
            return Err(Failure::ResourceLimit);
        }
        let mut out = Vec::with_capacity(capacity);
        out.extend_from_slice(&[0, 1, 0, 0]);
        out.extend_from_slice(&msg.header.stamp.sec.to_le_bytes());
        out.extend_from_slice(&msg.header.stamp.nanosec.to_le_bytes());
        string(&mut out, frame);
        align(&mut out);
        out.extend_from_slice(&msg.height.to_le_bytes());
        out.extend_from_slice(&msg.width.to_le_bytes());
        string(&mut out, encoding);
        out.push(msg.is_bigendian);
        align(&mut out);
        out.extend_from_slice(&msg.step.to_le_bytes());
        out.extend_from_slice(&(msg.data.len() as u32).to_le_bytes());
        out.extend_from_slice(&msg.data);
        self.0._hold.metrics.encodes.fetch_add(1, Relaxed);
        self.0
            ._hold
            .metrics
            .encoded_bytes
            .fetch_add(out.len(), Relaxed);
        Ok(out)
    }
}

pub type SharedRecord = dyn std::any::Any + Send + Sync;

// Only primitive ROS numeric lanes are admitted. They have no padding and
// every byte pattern represents a value, including floating point NaNs.
mod lane {
    pub trait Sealed {}
    macro_rules! numbers { ($($t:ty),*) => { $(impl Sealed for $t {})* }; }
    numbers!(u8, i8, u16, i16, u32, i32, u64, i64, f32, f64);
}
pub fn bytes_of<T: lane::Sealed>(items: &[T]) -> &[u8] {
    // SAFETY: sealed padding-free primitives, same borrow and byte extent.
    unsafe { std::slice::from_raw_parts(items.as_ptr().cast(), std::mem::size_of_val(items)) }
}
pub fn bytes_of_mut<T: lane::Sealed>(items: &mut [T]) -> &mut [u8] {
    // SAFETY: unique slice, sealed primitives accept every bit pattern.
    unsafe {
        std::slice::from_raw_parts_mut(items.as_mut_ptr().cast(), std::mem::size_of_val(items))
    }
}
