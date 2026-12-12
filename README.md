# Auto ROS 2 SDK

The SDK builds against ROS 2 Humble on x86-64 Linux (glibc). Keep a matching
auto-lang checkout beside this repository for the ACE development tools.
No ROS dependencies are added to the language workspace.

## Generate interfaces

Source the Humble and project overlays. Pass fully qualified names, including
the interface kind. For example, with OUT set to a writable build directory,

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
python3 -m auto_ros2.schema -o "$OUT" example_interfaces/srv/AddTwoInts sensor_msgs/msg/Image
```

The command prints an immutable bundle directory. Its `schema.json` contains
each interface's identity, its transitive inputs, constants, defaults, array
shapes and field budgets. `interfaces.at` declares Auto records and
`bindings.rs` references the native ros-env types. Include the latter in a
Rust module with dependencies on auto-ros2 and ros-env 0.3.0.
Revalidate an expected digest using `auto_ros2.schema.admit(directory, key,
expected)` before use. The expected identity comes from the consuming
project lock. Do not derive it from incoming data.

`auto_ros2.cdr.Package(directory, identities)` validates a map of keys to expected digests once. Call `package.bind(key, part)` with a
part such as `Request`, `Response`, `Goal`, `Feedback` or `Result`. Messages use
an empty part. This is the explicit little-endian CDR1 interchange path. Decoding large fields
returns a read-only byte memoryview. Re-encoding accepts this contiguous
view and materializes a new wire buffer. Forward the original Serialized
object unchanged when no transformation is needed.
The ACE aggregate profile uses RosI16 and RosU16 records (lo u8, hi i8 or
u8) with ros_i16 and ros_u16 conversion functions. The native ROS side uses
16-bit integers. Constants have typed zero-argument accessors. Other
numbers use their declared widths. Strings are strict UTF-8 without embedded
NUL, bounded in bytes. The default string budget and aggregate sequence
element budget are 65536 each. The wire budget is 64 MiB. Unknown IDL
constructs and wstring are rejected. Type support and package contents
must match the installed overlay.

Generated `view_image` and `view_cloud` borrow RMW messages directly.
`row` excludes row padding and `block` preserves it. `column` writes a selected
component into caller-provided f64 storage, including unaligned or big-endian
values. The exact source bytes stay available through the borrowed block.
Supported image encodings are mono8, mono16, 8UC1, 16UC1, rgb8, bgr8, rgba8,
bgra8 and 32FC1. PointField datatypes 1 through 8 are supported. Up to 256
distinct named fields are allowed. The layout layer does not extend the
lifetime of the native message.

## Prepare the conformance workspace

Set A to an absolute scratch directory. Run at the root of this repository.

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export CARGO_TARGET_DIR="$A/target" TMPDIR="$A/tmp"
mkdir -p "$TMPDIR"
colcon --log-base "$A/colconlog" build --paths fixtures/lab_interfaces \
  --build-base "$A/build" --install-base "$A/install" --cmake-args -DCMAKE_BUILD_TYPE=Debug
source "$A/install/setup.bash"
cargo build --locked --manifest-path tools/av/Cargo.toml
export ROS_SCHEMA_AV="$A/target/debug/ros-schema-av"
export ROS_WIRE_ORACLE="$A/build/lab_interfaces/wire_oracle"
SCHEMA=$(python3 -m auto_ros2.schema -o "$A/schema" \
  std_msgs/msg/String example_interfaces/srv/AddTwoInts example_interfaces/action/Fibonacci \
  action_tutorials_interfaces/action/Fibonacci geometry_msgs/msg/Twist turtlesim/msg/Pose \
  turtlesim/srv/Spawn turtlesim/srv/Kill turtlesim/srv/SetPen \
  turtlesim/action/RotateAbsolute std_srvs/srv/Empty sensor_msgs/msg/Image \
  sensor_msgs/msg/PointCloud2 sensor_msgs/msg/Imu \
  lab_interfaces/msg/Sample lab_interfaces/srv/Scale lab_interfaces/action/Measure)
export SCHEMA ROS_BINDINGS="$SCHEMA/bindings.rs"
cargo test --locked --test layout --no-run
```

Run the printed layout test executable and `python3 tools/check_interfaces.py`
in this same environment. Rebuild after changing the overlay or sources.

## Runtime

Use the same overlay and variables as above, with a sibling auto-lang checkout
and a populated offline Cargo cache. Keep this integration on isolated loopback.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="$A/log"
bash tools/build-runtime "$A/provider"
cargo test --locked --offline --lib --test runtime --test layout --no-run
```

Run the listed binaries in separate processes per test with `--exact NAME`.
Run `python3 tests/interop.py "$A/provider" CASE` for each of
`client`, `server`, `parameters`, `consumer`, `data`. These use real
rclcpp or rclpy peers or a local typed loopback. Only the ACE scheduler
executes the Auto source. The generated schema and provider must be built
together. Start with the ordinary source in fixtures. The equivalent AV call is

```bash
cd "$A/provider"
./ros-host av provider.rs "$(cat rustc-id)" "$PWD/libauto_ros_provider.so" data.at
```

The interop command assembles data.at from interfaces.at and fixtures/data.at.
Pass ROS options after the source. See [runtime API](runtime.md).
