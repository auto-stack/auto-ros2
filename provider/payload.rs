// Typed record slices. The opaque owner holds the original native message
// and a charge shared by every view of that message.
#[allow(dead_code)]
mod payload {
    use super::*;
    type Record = SharedRecord;
    type Select = fn(&Record) -> &[u8];
    type Edit = fn(&mut Record) -> &mut [u8];
    type Copier = fn(&Record) -> Arc<Record>;
    #[derive(Clone)]
    pub(super) struct Lease {
        raw: Arc<Record>,
        charge: Arc<Hold>,
        size: usize,
        payload_bytes: usize,
        path: &'static str,
        select: Select,
        edit: Edit,
        copy: Copier,
        writable: bool,
        outer: i32,
        staged: bool,
        kind: i32,
    }
    pub(super) struct Move<T> {
        key: i32,
        check: fn(&T, &T) -> Result<()>,
        swap: fn(&mut T, &mut T),
    }
    pub(super) fn stage<T: Send + Sync + 'static>(
        n: i32,
        k: i32,
        id: i32,
        index: usize,
        path: &'static str,
        check: fn(&T, &T) -> Result<()>,
        swap: fn(&mut T, &mut T),
    ) -> i32 {
        code(with(n, |s| {
            let p = s.get::<Lease>(id).map_err(|_| Failure::Transferred)?;
            if p.path != path || !p.raw.is::<T>() {
                return Err(Failure::WrongSession);
            }
            if !p.writable {
                return Err(Failure::BorrowOnly);
            }
            let draft = s
                .items
                .get_mut(&k)
                .and_then(|v| v.downcast_mut::<Write<T>>())
                .ok_or(Failure::WrongSession)?;
            if draft.next != index || draft.moves.iter().any(|v| v.key == id) {
                return Err(Failure::InvalidLayout);
            }
            draft.moves.push(Move {
                key: id,
                check,
                swap,
            });
            draft.next += 1;
            Ok(0)
        }))
    }
    pub(super) fn transfer<T: Send + Sync + 'static>(
        s: &mut NodeState,
        w: &mut Write<T>,
    ) -> Result<()> {
        for op in &w.moves {
            let lease = s.get::<Lease>(op.key).map_err(|_| Failure::Transferred)?;
            if !lease.writable || Arc::strong_count(&lease.raw) != 1 {
                return Err(Failure::BorrowOnly);
            }
            (op.check)(
                &w.message,
                lease.raw.downcast_ref().ok_or(Failure::WrongSession)?,
            )?;
        }
        // No fallible steps remain. The node mutex excludes simultaneous writes.
        for op in w.moves.drain(..) {
            let mut lease = s.take::<Lease>(op.key).unwrap();
            let src = Arc::get_mut(&mut lease.raw)
                .unwrap()
                .downcast_mut::<T>()
                .unwrap();
            (op.swap)(&mut w.message, src);
            w.hold.adopt(lease.charge);
        }
        Ok(())
    }
    pub(super) fn create<T: rclrs::MessageIDL>(
        n: i32,
        len: i32,
        path: &'static str,
        kind: i32,
        bytes: usize,
        init: fn(&mut T, usize),
        select: Select,
        edit: Edit,
    ) -> i32 {
        code(with(n, |s| {
            let count = usize::try_from(len).map_err(|_| Failure::InvalidLayout)?;
            let size = std::mem::size_of::<T>()
                .checked_add(bytes)
                .ok_or(Failure::ResourceLimit)?;
            let charge = Arc::new(s.session.account().reserve(size)?);
            let mut record = T::default();
            init(&mut record, count);
            s.put(Lease {
                payload_bytes: select(&record).len(),
                raw: Arc::new(record),
                charge,
                size,
                path,
                select,
                edit,
                copy: duplicate::<T>,
                writable: true,
                outer: 0,
                staged: false,
                kind,
            })
        }))
    }
    fn duplicate<T: rclrs::MessageIDL>(v: &Record) -> Arc<Record> {
        Arc::new(v.downcast_ref::<T>().unwrap().clone())
    }
    pub(super) fn expose<T: rclrs::MessageIDL>(
        n: i32,
        key: i32,
        path: &'static str,
        kind: i32,
        measure: fn(&T) -> usize,
        select: Select,
        edit: Edit,
    ) -> i32 {
        code(with(n, |s| {
            let v = s.get::<Reading>(key)?;
            let raw = v
                .message
                .clone()
                .downcast::<T>()
                .map_err(|_| Failure::WrongSession)?;
            let lease = Lease {
                payload_bytes: measure(&raw),
                raw,
                charge: v._hold.clone(),
                size: v._hold.charged(),
                path,
                select,
                edit,
                copy: duplicate::<T>,
                writable: false,
                outer: key,
                staged: true,
                kind,
            };
            s.put(lease)
        }))
    }
    pub(super) fn checked<T: 'static>(n: i32, k: i32) -> i32 {
        code(with(n, |s| {
            let r = s.get::<Reading>(k)?;
            if !r.message.is::<T>() {
                return Err(Failure::WrongSession);
            }
            if r.right.is_none() || r.right.as_ref().is_some_and(|v| v.is::<i32>()) {
                finish(s, k, true);
            }
            Ok(0)
        }))
    }
    pub(super) fn finish(s: &mut NodeState, key: i32, commit: bool) {
        s.items.retain(|_, v| {
            if let Some(p) = v.downcast_mut::<Lease>() {
                if p.outer == key && p.staged {
                    p.staged = false;
                    return commit;
                }
            }
            true
        });
    }
    pub(super) fn forward<T: rclrs::MessageIDL>(n: i32, ep: i32, k: i32) -> i32 {
        code(with(n, |s| {
            let p = s.get::<Lease>(k)?;
            if p.staged || p.writable {
                return Err(Failure::WrongSession);
            }
            s.get::<Output<T>>(ep)?
                .forward(p.raw.downcast_ref::<T>().ok_or(Failure::WrongSession)?)?;
            Ok(0)
        }))
    }
    pub(super) fn len(n: i32, k: i32, kind: i32) -> i32 {
        code(with(n, |s| {
            let p = s.get::<Lease>(k)?;
            if p.kind != kind {
                return Err(Failure::WrongSession);
            }
            Ok((p.select)(p.raw.as_ref()).len() as i32)
        }))
    }
    pub(super) fn retain(n: i32, k: i32, policy: i32) -> i32 {
        code(with(n, |s| {
            let p = s.get::<Lease>(k)?;
            if p.staged || p.writable {
                return Err(Failure::WrongSession);
            }
            let mut next = p.clone();
            next.outer = 0;
            match policy {
                0 | 1 if s.retain_enabled => {}
                0 => return Err(Failure::BorrowOnly),
                1 | 2 => {
                    next.charge = Arc::new(s.session.account().reserve(p.size)?);
                    next.raw = (p.copy)(p.raw.as_ref());
                    let bytes = (p.select)(p.raw.as_ref()).len();
                    if (p.select)(next.raw.as_ref()) != (p.select)(p.raw.as_ref())
                        || (bytes > 0
                            && (p.select)(next.raw.as_ref()).as_ptr()
                                == (p.select)(p.raw.as_ref()).as_ptr())
                    {
                        return Err(Failure::InvalidLayout);
                    }
                    s.payload.copies.fetch_add(1, Relaxed);
                    s.payload.copied_bytes.fetch_add(p.payload_bytes, Relaxed);
                }
                _ => return Err(Failure::InvalidLayout),
            }
            s.put(next)
        }))
    }
    #[cfg(test)]
    pub(super) fn address(n: i32, k: i32) -> Result<usize> {
        with(n, |s| {
            let p = s.get::<Lease>(k)?;
            Ok((p.select)(p.raw.as_ref()).as_ptr() as usize)
        })
    }
    pub(super) fn same(n: i32, k: i32, other: i32) -> i32 {
        code(with(n, |s| {
            let a = s.get::<Lease>(k)?;
            let b = s.get::<Lease>(other)?;
            if a.staged || b.staged || a.path != b.path {
                return Err(Failure::WrongSession);
            }
            let (x, y) = ((a.select)(a.raw.as_ref()), (b.select)(b.raw.as_ref()));
            Ok(i32::from(Arc::ptr_eq(&a.raw, &b.raw) && std::ptr::eq(x, y)))
        }))
    }
    pub(super) fn inspect<T: 'static, R>(
        n: i32,
        k: i32,
        read: impl FnOnce(&T, &Metrics, Account) -> Result<R>,
    ) -> Result<R> {
        with(n, |s| {
            let p = s.get::<Lease>(k)?;
            if p.writable || p.staged {
                return Err(Failure::WrongSession);
            }
            read(
                p.raw.downcast_ref().ok_or(Failure::WrongSession)?,
                &s.payload,
                s.session.account(),
            )
        })
    }
    pub(super) fn read_block(n: i32, k: i32, start: i32, dst: &mut [i32]) -> i32 {
        code(with(n, |s| {
            let p = s.get::<Lease>(k)?;
            if p.staged {
                return Err(Failure::WrongSession);
            }
            let data = (p.select)(p.raw.as_ref());
            let src = range(data.len(), start, dst.len())?;
            for (out, b) in dst.iter_mut().zip(&data[src]) {
                *out = i32::from(*b);
            }
            Ok(0)
        }))
    }
    fn range(total: usize, start: i32, len: usize) -> Result<std::ops::Range<usize>> {
        let start = usize::try_from(start).map_err(|_| Failure::InvalidLayout)?;
        if len > 16384 || start > total || len > total - start {
            return Err(Failure::InvalidLayout);
        }
        Ok(start..start + len)
    }
    pub(super) fn write_block(n: i32, k: i32, start: i32, src: &[i32]) -> i32 {
        code(with(n, |s| {
            let p = s
                .items
                .get_mut(&k)
                .and_then(|v| v.downcast_mut::<Lease>())
                .ok_or(Failure::Transferred)?;
            if !p.writable {
                return Err(Failure::BorrowOnly);
            }
            let data = (p.edit)(Arc::get_mut(&mut p.raw).ok_or(Failure::BorrowOnly)?);
            let dst = range(data.len(), start, src.len())?;
            if !src.iter().all(|v| u8::try_from(*v).is_ok()) {
                return Err(Failure::InvalidLayout);
            }
            for (b, v) in data[dst].iter_mut().zip(src) {
                *b = *v as u8;
            }
            Ok(0)
        }))
    }
    pub(super) fn release(n: i32, k: i32, expected: Option<(i32, u64)>) -> i32 {
        // Payload owners can outlive a failed close. No new operations are
        // admitted while closing, but returning a lease must remain possible.
        let Some(node) = nodes().lock().unwrap().get(&n).cloned() else {
            return -1;
        };
        let mut s = node.lock().unwrap();
        let Ok(p) = s.get::<Lease>(k) else { return -12 };
        if p.staged
            || expected.is_some_and(|(kind, len)| {
                p.kind != kind || (p.select)(p.raw.as_ref()).len() as u64 != len
            })
        {
            return -12;
        }
        let outer = p.outer;
        s.items.retain(|id, v| {
            *id != k && !(outer != 0 && v.downcast_ref::<Lease>().is_some_and(|v| v.outer == outer))
        });
        0
    }
}
