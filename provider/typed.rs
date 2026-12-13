// Helpers are emitted for all projects, including subscription-only builds.
#[allow(dead_code)]
mod typed {
    use super::*;
    // Transactions live behind the session's non-reused keys. The wire type is
    // part of the downcast, so even identical records from two packages differ.
    pub(super) struct Write<T> {
        endpoint: i32,
        pub(super) next: usize,
        pub(super) moves: Vec<payload::Move<T>>,
        columns: columns::Columns,
        used: usize,
        pub(super) message: T,
        pub(super) hold: Hold,
    }

    pub(super) fn begin_write<T: rclrs::MessageIDL + Default + Send>(
        node: i32,
        endpoint: i32,
    ) -> i32 {
        start::<T, Output<T>>(node, endpoint)
    }

    pub(super) fn start<T: Default + Send + 'static, E: 'static>(node: i32, endpoint: i32) -> i32 {
        code(with(node, |s| {
            s.get::<E>(endpoint)?;
            let hold = s.session.account().reserve(std::mem::size_of::<T>())?;
            s.put(Write {
                endpoint,
                next: 0,
                moves: Vec::new(),
                columns: Default::default(),
                used: 0,
                message: T::default(),
                hold,
            })
        }))
    }

    pub(super) fn field<T: Send + 'static>(
        node: i32,
        key: i32,
        index: usize,
        assign: impl FnOnce(&mut T, &mut Hold) -> Result<()>,
    ) -> i32 {
        code(with(node, |s| {
            let write = s
                .items
                .get_mut(&key)
                .and_then(|v| v.downcast_mut::<Write<T>>())
                .filter(|w| w.next == index)
                .ok_or(Failure::WrongSession)?;
            assign(&mut write.message, &mut write.hold)?;
            write.next += 1;
            Ok(0)
        }))
    }

    pub(super) fn block<T: Send + 'static, V: Copy + Send + 'static>(
        node: i32,
        key: i32,
        index: usize,
        column: usize,
        path: &str,
        start: i32,
        total: i32,
        data: &[V],
    ) -> i32 {
        code(with(node, |s| {
            let w = s
                .items
                .get_mut(&key)
                .and_then(|v| v.downcast_mut::<Write<T>>())
                .filter(|w| w.next == index)
                .ok_or(Failure::WrongSession)?;
            w.columns
                .append(&mut w.hold, path, column, start, total, data)?;
            Ok(0)
        }))
    }

    pub(super) fn finish_columns<T: Send + 'static>(
        node: i32,
        key: i32,
        index: usize,
        fill: impl FnOnce(&mut T, &columns::Columns, &mut Hold, &mut usize) -> Result<()>,
    ) -> i32 {
        code(with(node, |s| {
            let w = s
                .items
                .get_mut(&key)
                .and_then(|v| v.downcast_mut::<Write<T>>())
                .filter(|w| w.next == index)
                .ok_or(Failure::WrongSession)?;
            fill(&mut w.message, &w.columns, &mut w.hold, &mut w.used)?;
            w.columns = Default::default();
            w.next += 1;
            Ok(0)
        }))
    }

    pub(super) fn commit<T: rclrs::MessageIDL + Send>(
        node: i32,
        key: i32,
        endpoint: i32,
        count: usize,
    ) -> i32 {
        commit_with::<T>(node, key, endpoint, count, |out, msg| out.send(msg))
    }
    pub(super) fn commit_with<T: rclrs::MessageIDL>(
        node: i32,
        key: i32,
        endpoint: i32,
        count: usize,
        send: impl FnOnce(&Output<T>, T) -> Result<()>,
    ) -> i32 {
        code(with(node, |s| {
            if let Err(e) = s.get::<Output<T>>(endpoint) {
                if s.get::<Write<T>>(key).is_ok_and(|w| w.endpoint == endpoint) {
                    s.items.remove(&key);
                }
                return Err(e);
            }
            let write = take_write::<T>(s, key, endpoint, count)?;
            send(s.get::<Output<T>>(endpoint)?, write.message)?;
            Ok(0)
        }))
    }

    pub(super) fn take_write<T: Send + Sync + 'static>(
        s: &mut NodeState,
        key: i32,
        endpoint: i32,
        count: usize,
    ) -> Result<Write<T>> {
        let pending = s.get::<Write<T>>(key)?;
        if pending.endpoint != endpoint || pending.next != count {
            return Err(Failure::WrongSession);
        }
        let mut w = s.take::<Write<T>>(key)?;
        payload::transfer(s, &mut w)?;
        Ok(w)
    }

    pub(super) fn match_output<T: rclrs::MessageIDL>(node: i32, key: i32, ms: i32) -> Result<i32> {
        let start = std::time::Instant::now();
        let limit = budget(ms)?;
        loop {
            let count = with(node, |s| s.get::<Output<T>>(key)?.matches())?;
            if count > 0 {
                return Ok(count as i32);
            }
            if start.elapsed() >= limit {
                return Err(Failure::DeadlineUnknown);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    pub(super) fn text_check(bytes: &[u8], max: usize, path: &str) -> Result<()> {
        let (error, reason) = if bytes.len() > max {
            (Failure::ResourceLimit, "too long")
        } else if bytes.contains(&0) {
            (Failure::InvalidLayout, "embedded NUL")
        } else if std::str::from_utf8(bytes).is_err() {
            (Failure::InvalidLayout, "invalid UTF-8")
        } else {
            return Ok(());
        };
        eprintln!("{path}: {reason} ({} bytes, maximum {max})", bytes.len());
        Err(error)
    }
    // Raw RMW strings expose the length (including interior NULs). Do not
    // convert them via Display, which decodes invalid UTF-8 lossily.
    pub(super) fn raw_text(value: &[std::os::raw::c_char]) -> &[u8] {
        // SAFETY: c_char is one byte. Preserve the slice lifetime and length.
        unsafe { std::slice::from_raw_parts(value.as_ptr().cast(), value.len()) }
    }

    pub(super) struct Reading {
        pub(super) message: Arc<SharedRecord>,
        pub(super) _hold: Arc<Hold>,
        pub(super) right: Option<Resource>,
    }

    struct Inbox<T> {
        queue: async_std::channel::Receiver<Result<Reading>>,
        refused: Arc<AtomicUsize>,
        marker: std::marker::PhantomData<T>,
    }

    impl<T> Drop for Inbox<T> {
        fn drop(&mut self) {
            self.queue.close();
            while self.queue.try_recv().is_ok() {}
        }
    }

    pub(super) fn subscribe<T: rclrs::MessageIDL + Send>(
        s: &mut NodeState,
        name: &str,
        q: Profile,
        measure: fn(&T) -> Result<usize>,
    ) -> Result<i32> {
        let (tx, queue) = async_std::channel::bounded(q.depth as usize);
        let refused = Arc::new(AtomicUsize::new(0));
        let counter = refused.clone();
        let account = s.session.account();
        s.session.subscribe::<T>(name, q, move |message| {
            if tx.is_closed() {
                return;
            }
            let item = measure(&message).and_then(|size| {
                let hold = account.reserve(size)?;
                Ok(Reading {
                    message: Arc::new(message),
                    _hold: Arc::new(hold),
                    right: None,
                })
            });
            if tx.try_send(item).is_err() {
                counter.fetch_add(1, Relaxed);
            }
        })?;
        s.put(Inbox::<T> {
            queue,
            refused,
            marker: std::marker::PhantomData,
        })
    }

    pub(super) fn refused<T: 'static>(node: i32, key: i32) -> i32 {
        code(with(node, |s| {
            Ok(s.get::<Inbox<T>>(key)?
                .refused
                .load(Relaxed)
                .min(i32::MAX as usize) as i32)
        }))
    }

    pub(super) fn receive<T: 'static>(node: i32, key: i32, ms: i32) -> Result<i32> {
        let queue = with(node, |s| Ok(s.get::<Inbox<T>>(key)?.queue.clone()))?;
        let value = block_on(async_std::future::timeout(budget(ms)?, queue.recv()))
            .map_err(|_| Failure::DeadlineUnknown)?
            .map_err(|_| Failure::Disconnected)??;
        with(node, |s| {
            s.get::<Inbox<T>>(key)?;
            s.put(value)
        })
    }

    pub(super) fn read<T: 'static, V>(node: i32, key: i32, get: impl FnOnce(&T) -> V) -> Result<V> {
        with(node, |s| {
            let value = s
                .get::<Reading>(key)?
                .message
                .downcast_ref::<T>()
                .ok_or(Failure::WrongSession)?;
            Ok(get(value))
        })
    }

    // A live descriptor owns its Reading even if closing starts concurrently.
    // A cancelled or drained port runs this exact same release callback.
    struct Ticket {
        node: i32,
        key: i32,
        bytes: Box<[u8; 5]>,
    }
    fn tickets() -> &'static Mutex<HashMap<u64, Ticket>> {
        static TABLE: OnceLock<Mutex<HashMap<u64, Ticket>>> = OnceLock::new();
        TABLE.get_or_init(Default::default)
    }

    unsafe extern "C" fn drop_ticket(owner: u64) {
        let ticket = tickets().lock().unwrap().remove(&owner);
        if let Some(t) = ticket.filter(|t| t.key > 0) {
            let state = nodes().lock().unwrap().get(&t.node).cloned();
            if let Some(state) = state {
                let mut s = state.lock().unwrap();
                payload::finish(&mut s, t.key, false);
                s.items.remove(&t.key);
            }
        }
    }

    pub(super) fn deliver(node: i32, ctx: i64, port: u64, key: i32) {
        static SERIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        let owner = SERIAL.fetch_add(1, Relaxed);
        let mut bytes = Box::new([0; 5]);
        bytes[..4].copy_from_slice(&key.unsigned_abs().to_le_bytes());
        bytes[4] = u8::from(key < 0);
        let ptr = bytes.as_ptr();
        tickets()
            .lock()
            .unwrap()
            .insert(owner, Ticket { node, key, bytes });
        ace_port_complete_view(ctx, port, ptr, 5, owner, 1, drop_ticket);
    }
}
#[allow(unused_imports)]
use typed::*;

// auto-ffi fn ros_live symbol=ros2.live.v2 form=pure ret=i32
pub fn ros_live(node: i32) -> i32 {
    code(with(node, |s| Ok(s.session.resident().0 as i32)))
}
// auto-ffi fn ros_bytes symbol=ros2.bytes.v2 form=pure ret=i32
pub fn ros_bytes(node: i32) -> i32 {
    code(with(node, |s| Ok(s.session.resident().1 as i32)))
}
