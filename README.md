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

## Build, install and run an Auto package

Continue from the runtime build. Use a fresh directory for each ROS overlay.
The SDK builder needs the same rustc as the host. Prepare its dependencies
before going offline. The installed application needs the matching ROS and
project overlays, glibc, Python 3 with ament_index_python and ldd.
Only trusted, locally built packages are supported. The manifest detects
version drift and missing files. It does not authenticate the publisher.

```bash
export AUTO_ROS_SDK="$A/provider"
python3 "$AUTO_ROS_SDK/application.py" verify "$AUTO_ROS_SDK"
cp -r fixtures/auto_lab "$A/auto_lab"
cp fixtures/{consumer,data}.at "$A/auto_lab/src/"
colcon --log-base "$A/app-log" build --paths "$A/auto_lab" \
  --build-base "$A/app-build" --install-base "$A/app-install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug
source "$A/app-install/setup.bash"
unset AUTO_ROS_SDK ROS_BINDINGS SCHEMA
ros2 pkg executables auto_lab
python3 tools/check-installed --domain 84
```

Use an isolated ROS domain. The checks need rclpy, rosbag2 with SQLite,
RViz2 and Xvfb. The runner starts independent peers and checks the installed
commands on both backends. Select one case with e.g. `--case matrix-av`.
RViz checks the Image subscription in a private display. The peer compares
fields and payload bytes independently. This check does not inspect pixels.

To try the parameter sample manually, first run
`ros2 topic echo /lab/readout lab_interfaces/msg/Sample` with the same
environment in another terminal. The publisher waits up to three seconds
for a match. Try either command below. The first sends offset 8, the second
reads offset 11 from the installed YAML file.

```bash
ros2 run auto_lab inspect_av --ros-args -r notice:=readout -p gain:=8
ros2 launch auto_lab inspect.launch.py backend:=a2r
```

For another package, adapt the package.xml and CMakeLists.txt in
fixtures/auto_lab. Put one complete program per src/*.at file. Use lowercase names starting with a letter,
followed by letters, digits or underscores. The SDK reserves interfaces.at.
Return an int from main. Codes 0 through 255 map directly to process status,
all other values map to failure (1). The build prepends interfaces.at and installs two commands per program under
lib/<package>. The AV host executes the combined source. A2R lowers it at
build time and runs a native binary. Both load the same typed provider.
The runtime, dependency hashes and per-application hashes live under
share/<package>/auto. Use an isolated install prefix and rebuild after any
source change. Regenerate the schema and SDK if the interface overlay,
compiler, ACE revision or linked libraries change. Use a fresh install prefix
when deleting or renaming programs. See [the supported operations](runtime.md)
before adding a program. Generating a schema alone does not register new
topic, service or action endpoints in this provider.

## Regression controls and measurement

With AUTO_ROS_SDK set, run `bash tools/check-package-build "$A/controls"`
once in a fresh scratch directory, then run
`python3 tests/package_status.py "$A/controls"` without AUTO_ROS_METER.
This checks reserved names, repeat builds and out-of-range exit status.

For installed measurements run `python3 tools/measure-installed --samples 10`.
Each round uses separate rclpy, AV and A2R relay processes. The latter two
also run with forced materialization. Each sample covers the same reliable
depth-three image and cloud traffic. Round trips include loopback, Python
and polling overhead. Throughput is the reciprocal of mean round-trip time.
The child CPU and peak RSS include process startup and the ROS launcher when
used. For ten samples the nearest-rank p95 and p99 are both the maximum.
These functional samples are unsuitable for hardware latency guarantees.

## Build endpoint factories for an application package

The opt-in `ros2-humble.v2` path builds a provider per application package.
It requires the SDK checkout and the sibling language checkout at build time.
Start with a fresh Humble shell and the offline dependencies described above.
The `auto_minimal` example needs std_msgs with native Rust support and no lab overlay.

```bash
source /opt/ros/humble/setup.bash
export AUTO_ROS_SDK="$PWD/tools" CARGO_TARGET_DIR="$A/target"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89 PYTHONDONTWRITEBYTECODE=1
cp -r fixtures/auto_minimal "$A/app"
python3 -m auto_ros2.endpoints init "$A/app"
python3 -m auto_ros2.endpoints check "$A/app"
colcon --log-base "$A/log-app" build --paths "$A/app" \
  --build-base "$A/build-app" --install-base "$A/install-app"
source "$A/install-app/setup.bash"
ros2 run auto_minimal first_av
ros2 run auto_minimal second_a2r
```

Keep `ros2.bindings.json` and `ros2.bindings.lock` beside `package.xml`.
Declare each root package with `depend` or `exec_depend`. The manifest has
version 1 and a nonempty interfaces array. Set type to the full ROS name,
as to an optional identifier and roles to publisher/subscription for messages
or client/server for services and actions. The lock covers selected roots,
roles, aliases, data dependencies and native Rust packages. Review differences
with `check` before `update`. Reordering entries has no effect.

### Scalar and text Topics

For a root with both roles, the generator supplies two nominal endpoint types.
The default depth is three. Use the explicit depth forms for keep-last 1–256.
Flags select reliable (bit 0) and transient local (bit 1). Check each creation
key before use. The following function assumes the node owner closes the
session with `ros_close(node, 1000).wait` on every return path, retrying -16
after held objects are released.

```text
fn relay(node int) int {
    let input = Chatter_subscription_with_depth(node, "in", 1, 8)
    if input.key < 1 { return input.key }
    let output = Chatter_publisher(node, "out", 1)
    if output.key < 1 { return output.key }
    let ready = Chatter_wait_match(output, 1500)
    if ready < 1 { return ready }
    let result = Chatter_receive(input, 1500)
    if result.status != 0 { return result.status }
    return Chatter_publish(output, result.value)
}
```

Use `Ros_std_msgs_msg_String("hello")` to construct a message. A positive
match count measures discovery. A send status of zero means the native call
accepted the message. Receive returns a status and an independent value,
valid only on success. Waits use 1–30000 ms and report -110 on deadline.
`Chatter_dropped(input)` counts samples refused at the local queue (newest
refused when full). `ros_release(node, endpoint.key)` releases a handle.
The session owns the native graph until close.

Each write is staged under a unique key. Each received sample has a
five-byte completion ticket with a sign flag and a little-endian magnitude.
The generated wrapper returns the ticket through view_close. Rejected,
cancelled or drained completions use the same destructor. Records and
frames share 256 reservations and 64 MiB per session. Default text limit
is 65,536 UTF-8 bytes, further capped by IDL bounds. No embedded NUL.
Native allocations before delivery and independent Auto values have their
own lifetimes. ACE Foreign call/run budgets still apply.

Ordinary scalar, text, nested and collection fields use the same Topic API. Inspect
`operations` in endpoints.json. Action roles use the same records by segment.
Payload views are checked separately. Existing `auto_lab` programs retain the v1 API.

Run installed packages with the same ROS dependencies. A compiler and SDK
sources are not needed at runtime. The CMake installer stages the runtime and managed launchers in the
destination prefix. A failed update restores the previous managed files.
A recovery failure reports the retained backup path. Unrelated tools in the
package's lib directory remain untouched. Serialize installation per prefix.
This guarantee excludes power loss and other packages' install rules.

For the prepared `python3 tools/check-project-bindings` suite, build another
copy with both publisher and subscription selected, initialized separately.
Set PROJECT_INSTALL and OTHER_INSTALL to the respective installed
`auto_minimal` package prefixes. Use the base Humble environment without
the lab overlay, an absolute TMPDIR, an isolated domain and loopback.
Select individual cases with `--case V-01` through `--case V-04`.

### Reproduce the typed Topic checks

Use a fresh Humble shell with the settings above. A, TMPDIR and the Cargo
target must be absolute writable directories. Prepare once after a change.

```bash
cp -r fixtures/auto_minimal "$A/text"
sed -i 's/"publisher"/"publisher","subscription"/' "$A/text/ros2.bindings.json"
python3 -m auto_ros2.endpoints init "$A/text"
python3 - "$A/text/src" <<'PY'
from pathlib import Path
import sys
for f in Path("fixtures/typed_topics").glob("*.at.in"):
    (Path(sys.argv[1]) / f.stem).write_text(
        f.read_text().replace("@MAX@", "x"*65536).replace("@OVER@", "x"*65537))
PY
colcon --log-base "$A/text-log" build --paths "$A/text" \
  --build-base "$A/text-build" --install-base "$A/text-install"
export TOPIC_INSTALL="$A/text-install/auto_minimal"
export TOPIC_CONTROLS="$A/control" FOREIGN_PROBE="$A/probe"
bash tools/prepare-foreign-values "$FOREIGN_PROBE"
python3 tools/prepare-topic-errors
bash tools/prepare-topic-ports
python3 tools/check-typed-topics
```

Run individual cases with `--case V-01` through `--case V-04`.
The negative source controls check for `source.type-mismatch`. The live
checks relocate the installation, run both backends against rclpy and use
a test build of the generated shim for raw byte and cancellation controls.
To check mixed fields separately, use another copy of auto_minimal with
rcl_interfaces as an extra dependency. Replace the selection with
`fixtures/typed_topics/scalars.json` before init and use `scalars.at` as
the only program. Run both installed scalar executables.

### Nested records and sequences

Use the generated `Ros_pkg_msg_Name_default()` for declared defaults.
A fixed array must have exactly the declared length. Parent elements and
their nested sequence items share the 65,536 item budget. Each string must
fit both its declaration and 65,536 UTF-8 bytes. Generated operations use
typed columns, with checked offsets and numeric blocks of up to 8192 items.
Text reads transfer up to 16,384 Unicode scalars per block.
Keep the session's 64 MiB staging budget and ACE's independent Foreign
limits in mind (64 KiB per call and 1 MiB per run). The project AV host
has 16,777,216 steps, 64 MiB of live slot data and an eight second wall
limit. Explicit CDR exchange has its own entry point above.

To reproduce with a fresh A, use the same base Humble and Cargo environment
as for typed Topics. Build the two packages sequentially and keep the
interface overlay loaded when exercising the installed executables.

```bash
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1
export AUTO_ROS_SDK="$PWD/tools" TMPDIR="$A/tmp" CARGO_TARGET_DIR="$A/target"
export BLOCK_PROBE="$A/blocks" RECORD_CONTROLS="$A/record-controls"
export RECORD_INSTALL="$A/records-install/auto_records"
mkdir -p "$TMPDIR"
colcon --log-base "$A/idl-log" build --paths fixtures/record_interfaces \
  --build-base "$A/idl-build" --install-base "$A/idl-install" --cmake-args -DCMAKE_BUILD_TYPE=Debug
source "$A/idl-install/setup.bash"
cp -r fixtures/auto_records "$A/records"
python3 -m auto_ros2.endpoints init "$A/records"
colcon --log-base "$A/records-log" build --paths "$A/records" \
  --build-base "$A/records-build" --install-base "$A/records-install" --cmake-args -DCMAKE_BUILD_TYPE=Debug
bash tools/prepare-foreign-blocks
bash tools/prepare-record-ports
python3 tools/check-record-conversion
```

The four cases also run separately with `--case V-01` through `--case V-04`.
The early exit control intentionally returns 77 before explicit node close.

### Typed services

Select `client` or `server` for a service root. With alias `Sum`, create
`Sum_client(node, "add")` and call `Sum_call(ep, request, ms)`. Use
`answer.value` only when `answer.status == 0`. For concurrent calls,
use `Sum_begin` and pass each pending value to `Sum_wait` once. Requests
have independent native clients. A local deadline (1–30000 ms) gives -110
and leaves the remote outcome unknown. There is no automatic retry.

Use `Sum_server(node, "add")` and `Sum_take(ep, ms)` on the server.
For status zero, read the request from `value` and pass `right` to
`Sum_reply(ep, right, response)`. A failed field check preserves the
right. A successful handoff to the executor consumes it once. No delivery
receipt is implied. `Sum_abandon(right)` withdraws this service and drains
outstanding requests. Handle a failed take explicitly and rebind if needed.

A service allows four unfinished request tasks. The fifth trips withdrawal.
rclrs 0.8.0 BasicExecutor releases an unanswered callback without retaining
its pending future when it registers no waker. Recheck this behavior before
upgrading. The saturation test observes every task drop and graph removal
before closing the node. Unanswered clients apply their own deadlines.

Prepare in a clean Humble overlay on isolated loopback. Set A, CARGO_TARGET_DIR,
TMPDIR and ROS_LOG_DIR as above. Use a dedicated build cache for the overlay.

```bash
export AUTO_ROS_SDK="$PWD/tools" SERVICE_CONTROLS="$A/svc-controls"
colcon --log-base "$A/idl-log" build --paths fixtures/record_interfaces \
  --build-base "$A/idl-build" --install-base "$A/idl-install"
source "$A/idl-install/setup.bash"
cp -r fixtures/auto_services "$A/services"
python3 -m auto_ros2.endpoints init "$A/services"
colcon --log-base "$A/svc-log" build --paths "$A/services" \
  --build-base "$A/svc-build" --install-base "$A/svc-install"
export SERVICE_INSTALL="$A/svc-install/auto_services"
bash tools/prepare-service-capacity
python3 tools/prepare-service-errors
bash tools/prepare-service-ports
python3 tools/check-typed-services
```

Select `--case V-01` through `--case V-04` for saturation, the client,
the server or cancellation and restart respectively.

Each `Sum_begin` reserves one of the provider's 64 active wait slots before
starting the native call. `Sum_wait` shares the slot while the call is live.
Admission at capacity returns -34. Release unused keys with `ros_release`
to stop local retention. A modified or foreign reply key fails ownership
checks before withdrawal. Closing drains outstanding service tasks. Release
any unclaimed ticket and retry close after -16.

### Typed actions

Select either action role or both. Each alias has nominal Goal, Feedback
and Result records, even if two packages declare the same fields. For
alias Fib, bind with `Fib_client(node, name)` and `Fib_server(node, name)`.

* `Fib_start(client, goal, ms)` waits for admission. Check the returned
  goal key before calling `Fib_uuid`, `Fib_feedback(g, ms)`,
  `Fib_dropped(g)`, `Fib_cancel(g, ms)` or `Fib_result(g, ms)`.
  A negative key is a local error or rejection (-13). A cancel receipt
  is 1 when accepted, 0 when unconfirmed by the goal list, negative on
  error. Wait for the actual terminal result. Only read the result when
  status is 0. Terminal codes are 4 succeeded, 5 cancelled and 6 aborted.
  A local -110 leaves the remote state unknown. Release with `Fib_release(g)`.
* The SDK accepts four queued feedback packets per goal, dropping and
  counting new arrivals at capacity. DDS queues and the upstream unbounded
  rclrs 0.8 feedback receiver are outside this limit. The SDK drains it in
  a separate task. Result and cancellation use their own native receivers.
* `Fib_take(server, ms)` yields a pending right. Use `Fib_accept(right)`
  or `Fib_reject(right)`. Busy servers reject additional goals. Use
  `Fib_publish_feedback(server, right, feedback)` during execution.
  `Fib_cancelling(right)` observes automatic cancellation acceptance.
  End once with `Fib_succeed`, `Fib_abort` or, after cancellation acceptance,
  `Fib_cancelled`, each taking server, right and result. Losing all rights
  rejects pending goals or aborts accepted goals. End explicitly to supply
  the intended result.

Build from a clean Humble environment with the prepared project host and
the same SDK tools directory as above. In an isolated loopback domain run

```bash
export ACTION_CONTROLS="$A/action-controls"
cp -r fixtures/auto_actions "$A/actions"
python3 -m auto_ros2.endpoints init "$A/actions"
colcon --log-base "$A/act-log" build --paths "$A/actions" \
  --build-base "$A/act-build" --install-base "$A/act-install"
export ACTION_INSTALL="$A/act-install/auto_actions"
python3 tools/prepare-action-errors
bash tools/prepare-action-ports
python3 tools/check-typed-actions
```

The generated client handle is `Fib_GoalHandle`. A result blocked by the
session budget (-34) can be retried after freeing space. The test driver
uses four consecutive domain IDs, starting at `ROS_DOMAIN_ID`.

## Typed payload ownership

A generated `RosImageView`, `RosCloudView` or `RosNumericView` carries the
owner key, node generation, offset (zero) and byte length. Representation
follows the declaration. Image and PointCloud2 always expose data this way.
Eligible numeric sequences starting at a declared bound of 65,536 elements
use views even for a short sample. Large inline fixed arrays cannot retain
their address at handoff. They and repeated records containing views are
rejected at generation with the field path.

* Inspect blocks using `ros_v_read(node, key, byte_offset, dst.mut)` with
  a pre-sized `List<int>` of at most 16,384 bytes. Native numeric data uses
  host representation. Top-level images have `ros_v_row` (omit padding)
  and clouds have `ros_v_column` (component zero, all rows into f64).
  The 64 KiB per call and 1 MiB per run Foreign limits still apply.
* Keep the entire incoming record until done. `ros_image_release(v)`,
  `ros_cloud_release(v)` or `ros_numeric_release(v)` on one field releases
  all its sibling leases. Before waiting, retain with e.g.
  `let id = ros_numeric_retain(v, 0)`. Check for a positive key, reacquire
  with `ros_numeric_view(node, id)`, then release independently. Mode 0
  requires sharing (-95 if disabled), 1 permits one materialization on
  fallback, and 2 copies the native record explicitly. The copied byte
  counter sums view data across that record. `Photo_forward(pub, id)`
  sends the original Image, unchanged, from a read owner.
* To publish new data allocate e.g. `Photo_new_data(node, count)`,
  write bytes with `ros_v_write(node, key, start, src)` and pass
  `ros_image_view(node, key)` in the typed message. The allocator takes
  elements, block access uses bytes. Failed preflight leaves the writer
  usable. Handoff consumes it even on transport failure (-32 on reuse).
  Dispose of unused keys with `ros_v_release(node, key)`. Outstanding owners
  keep close busy (-16). Release them and retry. The shared limits are
  256 charges and 64 MiB including drafts and native records.

With a prepared host, clean Humble environment, SDK tools selected and
an isolated block of four localhost domains, run

```bash
export PAYLOAD_CONTROLS="$A/pay-controls" ROS_DOMAIN_ID=97
colcon --log-base "$A/idl-log" build --paths fixtures/payload_interfaces \
  --build-base "$A/idl-build" --install-base "$A/idl-install"
source "$A/idl-install/setup.bash"
cp -r fixtures/auto_payloads "$A/payloads"
python3 -m auto_ros2.endpoints init "$A/payloads"
colcon --log-base "$A/pay-log" build --paths "$A/payloads" \
  --build-base "$A/pay-build" --install-base "$A/pay-install"
export PAYLOAD_INSTALL="$A/pay-install/auto_payloads"
bash tools/prepare-payload-ports
python3 tools/check-payload-ownership
```

V-04 compares all fields and payload bytes after forwarding. It includes
sharing, fallback, another clone and explicit Image encoding in the
timed exchange. The separate v1 installed matrix times each mode on its
own. Rust allocation counters exclude native C, RMW and DDS allocations.

## Validating a newly designed interface package

Use a clean checkout of this SDK and the matching ACE source. Record the SDK
commit in `SDK_COMMIT` and the Git tree of ACE's `crates` in `ACE_TREE`.
Verify both in Git before and after testing. Start in a clean Humble shell
with assertions enabled, the prepared offline Cargo registry, isolated
`TMPDIR` and `ROS_LOG_DIR`, localhost Fast DDS and eight free domains from
`ROS_DOMAIN_ID` (at most 94). Use an empty `EXTERNAL_ROOT` outside the source
trees. `LEGACY_ROOT` is the v1 work area above with `install/lab_interfaces`
and `app-install/auto_lab`.

1. Run `python3 tools/check-external-bindings --freeze`. It checks failure
   propagation and writes a one-time source and toolchain digest plus a random
   seed. Only now choose the message, service and action. Include the seed in
   both new package names. Write `packages.json` as an array of the interface
   and application package names, in that order. Keep all inputs external.
2. Under `old`, install the new interface package with colcon into `ros`,
   source that prefix and use `app` for a fresh project as described above.
   Select all six roles. Use only `probe.at` for local default and node checks
   and `exchange.at` for live exchange. Both print `verified` after checks,
   close and return zero. Run init and build with empty build and install
   directories. Move `install` to `deploy` and retire `build`. Keep the
   original interface prefix available. In the clean shell run
   `python3 tools/check-external-bindings --case V-02`.
3. Supply `old/native.py` as an independent rclpy peer. It initializes both
   namespaces, prints `READY` with flush, then verifies exchanges with both
   installed processes. The harness runs `ros2 run` and remaps namespaces to
   `/av` and `/a2r`. Emit one JSON object with keys `av` and `a2r`, each
   containing the actual per-role observations. `old/expected.json` has
   nonempty expected observations for `msg.publisher`, `msg.subscription`,
   `srv.client`, `srv.server`, `action.client`, `action.server`. Names refer
   to the Auto side. Run V-03.
4. Copy the old application to `removed` and remove a role without unlocking.
   Use `new` for a second installation with a changed transitive declaration.
   Carry over the old lock, verify check fails, review update, rebuild and
   relocate. Adjust business checks and independent observations for the new
   field. Copy `old/deploy` to `mixed` and replace only its provider with
   the new one. Put an invalid Fast DDS C type support library under
   `shadow` using the interface package's filename. Run V-04 and then all
   four cases without a filter. V-04 also replays the old application and
   v1 runtime admission. The runner never builds, updates locks or modifies
   installed packages. Any SDK, ACE or test tool change requires a new freeze
   and another unseen interface package.
