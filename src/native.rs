//! Access the RMW sequence in place, avoiding conversion to idiomatic Vec.
use crate::layout::{Error, Field, Owner, Shape, View};
use ros_env::sensor_msgs::msg::rmw::{Image, PointCloud2};

pub fn image(owner: Owner, msg: &Image) -> Result<View<'_>, Error> {
    image_data(owner, msg, &msg.data)
}

pub fn image_data<'a>(owner: Owner, msg: &'a Image, data: &'a [u8]) -> Result<View<'a>, Error> {
    if msg.is_bigendian > 1 {
        return Err(Error::Encoding);
    }
    let shape = Shape {
        width: msg.width as usize,
        height: msg.height as usize,
        row_step: msg.step as usize,
        big_endian: msg.is_bigendian != 0,
    };
    View::image(
        owner,
        shape,
        msg.encoding
            .to_cstr()
            .to_str()
            .map_err(|_| Error::Encoding)?,
        data,
    )
}

pub fn cloud(owner: Owner, msg: &PointCloud2) -> Result<View<'_>, Error> {
    cloud_data(owner, msg, &msg.data)
}

pub fn cloud_data<'a>(
    owner: Owner,
    msg: &'a PointCloud2,
    data: &'a [u8],
) -> Result<View<'a>, Error> {
    let shape = Shape {
        width: msg.width as usize,
        height: msg.height as usize,
        row_step: msg.row_step as usize,
        big_endian: msg.is_bigendian,
    };
    let fields = msg.fields.iter().map(|f| Field {
        name: f.name.to_cstr().to_str().unwrap_or_default(),
        offset: f.offset as usize,
        datatype: f.datatype,
        count: f.count as usize,
    });
    View::cloud(owner, shape, msg.point_step as usize, fields, data)
}
