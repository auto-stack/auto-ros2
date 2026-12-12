//! Bytes remain owned by the native message. Validation precedes slicing.
use std::ops::Range;

#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    Layout,
    Field,
    Bounds,
    Overflow,
    Encoding,
    Budget,
    StaleOwner,
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Owner {
    pub id: u64,
    pub generation: u64,
}

#[derive(Debug, Copy, Clone)]
pub struct Shape {
    pub width: usize,
    pub height: usize,
    pub row_step: usize,
    pub big_endian: bool,
}

#[derive(Debug, Clone)]
pub struct Field<'a> {
    pub name: &'a str,
    pub offset: usize,
    pub datatype: u8,
    pub count: usize,
}

impl Field<'_> {
    fn size(&self) -> Result<usize, Error> {
        match self.datatype {
            1 | 2 => Ok(1),
            3 | 4 => Ok(2),
            5..=7 => Ok(4),
            8 => Ok(8),
            _ => Err(Error::Field),
        }
    }
}

#[derive(Debug)]
pub struct View<'a> {
    owner: Owner,
    shape: Shape,
    stride: usize,
    fields: Vec<Field<'a>>,
    data: &'a [u8],
}

fn product(a: usize, b: usize) -> Result<usize, Error> {
    a.checked_mul(b).ok_or(Error::Overflow)
}

impl<'a> View<'a> {
    pub fn image(
        owner: Owner,
        shape: Shape,
        encoding: &str,
        data: &'a [u8],
    ) -> Result<Self, Error> {
        let (datatype, channels) = match encoding {
            "mono8" | "8UC1" => (2, 1),
            "mono16" | "16UC1" => (4, 1),
            "rgb8" | "bgr8" => (2, 3),
            "rgba8" | "bgra8" => (2, 4),
            "32FC1" => (7, 1),
            _ => return Err(Error::Encoding),
        };
        let pixel = Field {
            name: "pixel",
            offset: 0,
            datatype,
            count: channels,
        };
        Self::cloud(owner, shape, channels * pixel.size()?, [pixel], data)
    }

    pub fn cloud(
        owner: Owner,
        shape: Shape,
        stride: usize,
        fields: impl IntoIterator<Item = Field<'a>>,
        data: &'a [u8],
    ) -> Result<Self, Error> {
        if owner.id == 0 || owner.generation == 0 {
            return Err(Error::StaleOwner);
        }
        let length = product(shape.height, shape.row_step)?;
        if length > 64 << 20 || shape.height > 1 << 24 {
            return Err(Error::Budget);
        }
        if length != data.len()
            || product(shape.width, stride)? > shape.row_step
            || (shape.width != 0 && stride == 0)
        {
            return Err(Error::Layout);
        }
        let mut checked = Vec::<Field>::new();
        for field in fields {
            if checked.len() >= 256 {
                return Err(Error::Budget);
            }
            let end = field
                .offset
                .checked_add(product(field.count, field.size()?)?)
                .ok_or(Error::Overflow)?;
            if field.count == 0
                || end > stride
                || field.name.is_empty()
                || checked.iter().any(|f| f.name == field.name)
            {
                return Err(Error::Field);
            }
            checked.push(field);
        }
        Ok(Self {
            owner,
            shape,
            stride,
            fields: checked,
            data,
        })
    }

    pub fn shape(&self) -> Shape {
        self.shape
    }
    pub fn fields(&self) -> &[Field<'a>] {
        &self.fields
    }
    pub fn stride(&self) -> usize {
        self.stride
    }

    pub fn block(&self, current: Owner, rows: Range<usize>) -> Result<&[u8], Error> {
        if current != self.owner {
            return Err(Error::StaleOwner);
        }
        if rows.start > rows.end || rows.end > self.shape.height {
            return Err(Error::Bounds);
        }
        Ok(&self.data[rows.start * self.shape.row_step..rows.end * self.shape.row_step])
    }

    pub fn row(&self, current: Owner, y: usize) -> Result<&[u8], Error> {
        let block = self.block(current, y..y.checked_add(1).ok_or(Error::Bounds)?)?;
        Ok(&block[..self.shape.width * self.stride])
    }

    /// Read even unaligned columns. No allocation or per-element FFI.
    pub fn column(
        &self,
        current: Owner,
        name: &str,
        component: usize,
        rows: Range<usize>,
        output: &mut [f64],
    ) -> Result<(), Error> {
        let block = self.block(current, rows.clone())?;
        let f = self
            .fields
            .iter()
            .find(|f| f.name == name)
            .ok_or(Error::Field)?;
        if component >= f.count || output.len() != product(rows.len(), self.shape.width)? {
            return Err(Error::Bounds);
        }
        let size = f.size()?;
        for (i, v) in output.iter_mut().enumerate() {
            let start = i / self.shape.width * self.shape.row_step
                + i % self.shape.width * self.stride
                + f.offset
                + component * size;
            let bytes = &block[start..start + size];
            macro_rules! load {
                ($t:ty) => {{
                    let b = bytes.try_into().map_err(|_| Error::Field)?;
                    if self.shape.big_endian {
                        <$t>::from_be_bytes(b)
                    } else {
                        <$t>::from_le_bytes(b)
                    }
                }};
            }
            *v = match f.datatype {
                1 => load!(i8) as f64,
                2 => load!(u8) as f64,
                3 => load!(i16) as f64,
                4 => load!(u16) as f64,
                5 => load!(i32) as f64,
                6 => load!(u32) as f64,
                7 => load!(f32) as f64,
                8 => load!(f64),
                _ => return Err(Error::Field),
            };
        }
        Ok(())
    }
}

#[derive(Debug)]
pub struct NumericView<'a, T> {
    owner: Owner,
    data: &'a [T],
}

impl<'a, T> NumericView<'a, T> {
    pub fn checked(owner: Owner, data: &'a [T], limit: usize) -> Result<Self, Error> {
        if owner.id == 0 || owner.generation == 0 {
            return Err(Error::StaleOwner);
        }
        if data.len() > limit || std::mem::size_of_val(data) > 64 << 20 {
            return Err(Error::Budget);
        }
        Ok(Self { owner, data })
    }

    pub fn block(&self, current: Owner, range: Range<usize>) -> Result<&[T], Error> {
        if self.owner != current {
            return Err(Error::StaleOwner);
        }
        self.data.get(range).ok_or(Error::Bounds)
    }
}
