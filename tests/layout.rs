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
