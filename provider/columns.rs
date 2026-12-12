// Columns are scoped to one sequence field of an ordered write transaction.
// Counts and offsets are in elements, never raw bytes.
#[allow(dead_code)]
mod columns {
    use super::*;

    pub(super) const ITEMS: usize = 65536;

    pub(super) fn invalid(path: &str, reason: &str) -> Failure {
        eprintln!("{path}: {reason}");
        Failure::InvalidLayout
    }

    pub(super) fn checked(path: &str, n: usize, width: usize) -> Result<usize> {
        n.checked_mul(width)
            .filter(|v| *v <= 64 << 20)
            .ok_or_else(|| {
                eprintln!("{path}: {n} * {width} exceeds 64 MiB");
                Failure::ResourceLimit
            })
    }

    pub(super) fn count(
        path: &str,
        n: usize,
        exact: bool,
        max: usize,
        used: &mut usize,
    ) -> Result<()> {
        if exact && n != max {
            eprintln!("{path}: fixed length {n}, expected {max}");
            return Err(Failure::InvalidLayout);
        }
        if n > max || n > ITEMS.saturating_sub(*used) {
            eprintln!(
                "{path}: {n} items (field maximum {max}, cumulative {used} + {n}, limit {ITEMS})"
            );
            return Err(Failure::ResourceLimit);
        }
        *used += n;
        Ok(())
    }

    pub(super) fn resize<T: Default, C: std::ops::Deref<Target = [T]> + TryFrom<Vec<T>>>(
        values: &mut C,
        n: usize,
        hold: &mut Hold,
        path: &str,
    ) -> Result<()> {
        let bytes = checked(path, n, std::mem::size_of::<T>())?;
        // The temporary Vec and ROSIDL sequence can coexist during conversion.
        hold.grow(checked(path, bytes, 2)?)?;
        let mut vec = Vec::with_capacity(n);
        vec.resize_with(n, T::default);
        *values = vec.try_into().map_err(|_| invalid(path, "sequence size"))?;
        Ok(())
    }

    pub(super) fn offsets(
        path: &str,
        data: &[i32],
        parents: usize,
        exact: bool,
        max: usize,
        used: Option<&mut usize>,
    ) -> Result<usize> {
        if parents.checked_add(1) != Some(data.len()) || data.first() != Some(&0) {
            return Err(invalid(path, "offset count or origin"));
        }
        let mut used = used;
        for pair in data.windows(2) {
            let n = pair[1]
                .checked_sub(pair[0])
                .and_then(|v| usize::try_from(v).ok())
                .ok_or_else(|| invalid(path, "decreasing or overflowing offset"))?;
            if let Some(counter) = &mut used {
                count(path, n, exact, max, counter)?;
            } else if n > max {
                eprintln!("{path}: {n} Unicode scalars exceed {max} UTF-8 bytes");
                return Err(Failure::ResourceLimit);
            }
        }
        Ok(*data.last().unwrap() as usize)
    }

    pub(super) fn lengths(offsets: &[i32]) -> impl Iterator<Item = usize> + '_ {
        offsets.windows(2).map(|p| (p[1] - p[0]) as usize)
    }

    pub(super) fn boundaries(lengths: impl Iterator<Item = usize>) -> impl Iterator<Item = i32> {
        std::iter::once(0).chain(lengths.scan(0, |sum, len| {
            *sum += len as i32;
            Some(*sum)
        }))
    }

    pub(super) fn extract<T: Copy>(
        iter: impl Iterator<Item = T>,
        start: i32,
        dst: &mut [T],
    ) -> Result<i32> {
        let start = usize::try_from(start).map_err(|_| Failure::InvalidLayout)?;
        let mut iter = iter.skip(start);
        for v in dst {
            *v = iter.next().ok_or(Failure::InvalidLayout)?;
        }
        Ok(0)
    }

    #[derive(Default)]
    pub(super) struct Columns {
        values: Vec<Resource>,
        next: usize,
    }

    impl Columns {
        pub(super) fn append<V: Copy + Send + 'static>(
            &mut self,
            hold: &mut Hold,
            path: &str,
            id: usize,
            start: i32,
            total: i32,
            block: &[V],
        ) -> Result<()> {
            let n = usize::try_from(total).map_err(|_| invalid(path, "negative count"))?;
            // A scalar column of text contains code points, so its total
            // can exceed the number of collection items. The field-specific
            // offset checks enforce the item cap before native allocation.
            if self.next != id || block.len() > 8192 {
                return Err(invalid(path, "column order or size limit"));
            }
            if self.values.len() == id {
                hold.grow(checked(path, n, std::mem::size_of::<V>())?)?;
                self.values.push(Box::new((n, Vec::<V>::with_capacity(n))));
            }
            let (expected, data) = self.values[id]
                .downcast_mut::<(usize, Vec<V>)>()
                .ok_or(Failure::InvalidLayout)?;
            if *expected != n || data.len() as i32 != start || block.len() > n - data.len() {
                return Err(invalid(path, "non-contiguous block"));
            }
            data.extend_from_slice(block);
            if data.len() == n {
                self.next += 1;
            }
            Ok(())
        }

        pub(super) fn get<V: 'static>(
            &self,
            path: &str,
            id: usize,
            len: Option<usize>,
        ) -> Result<&[V]> {
            let data = self
                .values
                .get(id)
                .filter(|_| id < self.next)
                .and_then(|v| v.downcast_ref::<(usize, Vec<V>)>())
                .ok_or_else(|| invalid(path, "incomplete column"))?;
            if len.is_some_and(|n| n != data.1.len()) {
                return Err(invalid(
                    path,
                    "terminal offset does not match column length",
                ));
            }
            Ok(&data.1)
        }
    }
}
