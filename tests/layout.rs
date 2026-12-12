use auto_ros2::layout::{Error, Field, Owner, Shape, View};
use ros_env::sensor_msgs::msg::rmw::{Image, PointCloud2, PointField};

#[allow(unused_imports, dead_code)]
mod schema {
    include!(env!("ROS_BINDINGS"));
}
const OWNER: Owner = Owner {
    id: 4,
    generation: 1,
};

#[test]
fn image_stride() {
    let mut msg = Image {
        height: 2,
        width: 2,
        encoding: "mono8".into(),
        step: 3,
        data: vec![1, 2, 0xaa, 3, 4, 0xbb].into(),
        ..Default::default()
    };
    let view = schema::view_image(OWNER, &msg).unwrap();
    assert_eq!(view.row(OWNER, 1), Ok(&[3, 4][..]));
    assert_eq!(view.block(OWNER, 0..2).unwrap().as_ptr(), msg.data.as_ptr());
    assert_eq!(view.block(OWNER, 0..2).unwrap(), [1, 2, 0xaa, 3, 4, 0xbb]);
    assert_eq!(view.row(OWNER, 2), Err(Error::Bounds));
    assert_eq!(
        view.row(
            Owner {
                generation: 2,
                ..OWNER
            },
            0
        ),
        Err(Error::StaleOwner)
    );
    msg.step = 2;
    assert_eq!(schema::view_image(OWNER, &msg).unwrap_err(), Error::Layout);
    msg.step = 3;
    msg.encoding = "rgb8".into();
    assert_eq!(schema::view_image(OWNER, &msg).unwrap_err(), Error::Layout);
    msg.width = 0;
    msg.height = 0;
    msg.data = Default::default();
    assert_eq!(
        schema::view_image(OWNER, &msg).unwrap().block(OWNER, 0..0),
        Ok(&[][..])
    );
}

#[test]
fn cloud_column() {
    let field = PointField {
        name: "x".into(),
        offset: 1,
        datatype: 7,
        count: 1,
    };
    let bytes = [1.25f32, -2.0]
        .into_iter()
        .flat_map(|x| [0].into_iter().chain(x.to_be_bytes()).chain([0xbb]))
        .collect::<Vec<_>>();
    let mut cloud = PointCloud2 {
        width: 1,
        height: 2,
        is_bigendian: true,
        fields: vec![field].into(),
        point_step: 5,
        row_step: 6,
        data: bytes.into(),
        ..Default::default()
    };
    let view = schema::view_cloud(OWNER, &cloud).unwrap();
    let mut out = [0.0; 2];
    view.column(OWNER, "x", 0, 0..2, &mut out).unwrap();
    assert_eq!(out, [1.25, -2.0]);
    assert_eq!(
        view.column(OWNER, "x", 0, 0..2, &mut out[..1]),
        Err(Error::Bounds)
    );
    assert_eq!(
        view.column(OWNER, "x", 1, 0..2, &mut out),
        Err(Error::Bounds)
    );
    cloud.fields[0].offset = 2;
    assert_eq!(schema::view_cloud(OWNER, &cloud).unwrap_err(), Error::Field);
}

#[test]
fn layout_overflow() {
    let shape = Shape {
        width: 1,
        height: 2,
        row_step: usize::MAX,
        big_endian: false,
    };
    assert_eq!(
        View::image(OWNER, shape, "mono8", &[]).unwrap_err(),
        Error::Overflow
    );
    let field = Field {
        name: "x",
        offset: usize::MAX,
        datatype: 8,
        count: 1,
    };
    assert_eq!(
        View::cloud(
            OWNER,
            Shape {
                row_step: 8,
                ..shape
            },
            8,
            [field],
            &[0; 16]
        )
        .unwrap_err(),
        Error::Overflow
    );
    assert_eq!(
        View::image(
            OWNER,
            Shape {
                row_step: 1 << 26,
                ..shape
            },
            "mono8",
            &[]
        )
        .unwrap_err(),
        Error::Budget
    );
}

#[test]
fn numeric_block() {
    let mut msg = ros_env::lab_interfaces::msg::rmw::Sample::default();
    msg.spectrum = vec![1.25f32, -2.0].try_into().unwrap();
    let view = schema::ros_lab_interfaces_msg_sample_spectrum(OWNER, &msg).unwrap();
    let values = view.block(OWNER, 0..2).unwrap();
    assert_eq!(values, &[1.25, -2.0]);
    assert_eq!(values.as_ptr(), msg.spectrum.as_ptr());
    assert_eq!(view.block(OWNER, 1..3), Err(Error::Bounds));
}

#[test]
fn packed_and_empty() {
    let image = Image {
        height: 2,
        width: 2,
        step: 2,
        encoding: "mono8".into(),
        data: vec![1, 2, 3, 4].into(),
        ..Default::default()
    };
    let v = schema::view_image(OWNER, &image).unwrap();
    assert_eq!(v.row(OWNER, 1).unwrap(), [3, 4]);
    let raw = v.block(OWNER, 0..2).unwrap();
    assert_eq!(raw.as_ptr(), image.data.as_ptr());
    let extra = raw.to_vec();
    assert_eq!(raw, extra);
    assert_ne!(extra.as_ptr(), image.data.as_ptr());

    let mut cloud = PointCloud2 {
        width: 2,
        height: 1,
        point_step: 4,
        row_step: 8,
        fields: vec![PointField {
            name: "x".into(),
            offset: 0,
            datatype: 7,
            count: 1,
        }]
        .into(),
        data: [1.25f32, -2.0]
            .into_iter()
            .flat_map(f32::to_le_bytes)
            .collect::<Vec<_>>()
            .into(),
        ..Default::default()
    };
    let v = schema::view_cloud(OWNER, &cloud).unwrap();
    assert_eq!(v.block(OWNER, 0..1).unwrap().as_ptr(), cloud.data.as_ptr());
    let mut values = [0.0; 2];
    v.column(OWNER, "x", 0, 0..1, &mut values).unwrap();
    assert_eq!(values, [1.25, -2.0]);
    cloud.width = 0;
    cloud.row_step = 0;
    cloud.data = Default::default();
    let empty = schema::view_cloud(OWNER, &cloud).unwrap();
    assert!(empty.row(OWNER, 0).unwrap().is_empty());
    empty.column(OWNER, "x", 0, 0..1, &mut []).unwrap();
}
