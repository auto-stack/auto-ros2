// Helpers are emitted for all projects, including subscription-only builds.
#[allow(dead_code)]
mod typed {
    use super::*;
    // Transactions live behind the session's non-reused keys. The wire type is
    // part of the downcast, so even identical records from two packages differ.
    struct Write<T> {
        endpoint: i32,
        next: usize,
        message: T,
        hold: Hold,
    }

    pub(super) fn begin_write<T: rclrs::MessageIDL + Default + Send>(
        node: i32,
        endpoint: i32,
    ) -> i32 {
        code(with(node, |s| {
            s.get::<Output<T>>(endpoint)?;
            let hold = s.session.account().reserve(std::mem::size_of::<T>())?;
            s.put(Write {
                endpoint,
                next: 0,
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

    pub(super) fn commit<T: rclrs::MessageIDL + Send>(
        node: i32,
        key: i32,
        endpoint: i32,
        count: usize,
    ) -> i32 {
        code(with(node, |s| {
            let pending = s.get::<Write<T>>(key)?;
            if pending.endpoint != endpoint || pending.next != count {
                return Err(Failure::WrongSession);
            }
            let write = s.take::<Write<T>>(key)?;
            s.get::<Output<T>>(endpoint)?.send(write.message)?;
            Ok(0)
        }))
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
        let error = if bytes.len() > max {
            Failure::ResourceLimit
        } else if bytes.contains(&0) || std::str::from_utf8(bytes).is_err() {
            Failure::InvalidLayout
        } else {
            return Ok(());
        };
        eprintln!(
            "{path}: invalid UTF-8, NUL or length ({} bytes, maximum {max})",
            bytes.len()
        );
        Err(error)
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
