# Humble runtime API

The public Auto adapter is in provider/runtime.rs. See fixtures/*.at for
complete programs. Rust applications use Session and generated ros_env types
directly. The initial Auto bindings expose the following typed subset.
Install the lab_interfaces overlay before generating the schema.

* ros_open(name, namespace) creates one node and executor. CLI ROS arguments
  apply to that node. ros_integer declares an i32-range ROS integer parameter.
  ros_get, ros_now and ros_next return handles to i64 values. Read a successful
  handle with ros_value. ROS time is nanoseconds. Configure use_sim_time at
  startup only. ros_timer supplies coalesced ticks via ros_next(...).wait.
* ros_publisher and ros_subscribe select Image (1), PointCloud2 (2) or
  lab_interfaces/Sample (3). Flag bit 0 requests reliable delivery, bit 1
  transient local durability, with keep-last 3. ros_sample sets delta and
  offset, using ROS defaults for the other fields. ros_next returns the
  received offset. ros_ready reports matched subscriptions.
* ros_client and ros_server select Scale (1), AddTwoInts (2) or Measure (3).
  ros_pair preserves both signed 64-bit fields. ros_call consumes this request
  and returns a value handle. Scale uses the first field. ros_goal accepts a
  count and yields a goal handle. ros_goal_event operations 1 and 4 return
  handles for feedback and total. Operation 2 requests cancellation and waits
  for acknowledgment (0 or 1). Operation 3 waits for the ROS terminal status
  (4 succeeded, 5 cancelled, 6 aborted). One operation per goal at a time.
  A deadline affects the local wait only. There is no automatic retry.
* ros_request receives a request handle. Read its fields with ros_argument at
  index 0 or 1. For an action use ros_answer with 0 to reject or 1 to accept,
  optionally 2 for feedback, then 3 for success or 4 for abort. Accepted
  Measure goals honor cancellation. For a service use 3 once. The reply is
  queued, so keep the executor running until the peer has received it.
* ros_receive delivers an ACE-managed four-byte descriptor. Decode the little-endian handle as in fixtures/data.at, retain before view_close, then close the descriptor. A late completion or cancelled event releases the descriptor and its hold. ros_retain modes 0, 1 and 2
  respectively retain the owner, simulate unavailable retention with permission
  to materialize once, or reject that fallback. ros_mode returns 0 for retained
  and 1 for materialized. ros_row_sum borrows directly from the owner for one synchronous operation. No slice or access ticket escapes. An empty field sums
  active row bytes excluding padding, a named field sums numeric component 0
  over at most 4096 points, converted to i32. ros_forward publishes the same
  typed frame. ros_image allocates an exclusive mono8 output. ros_fill writes
  a byte, ros_publish consumes the output. The generic Rust Writer also
  supports PointCloud2. Unknown layouts fail validation.
* ros_same_payload(node, left, right) compares two live buffers of the same
  message type. It returns 1 for the same storage, 0 for distinct storage
  and rejects empty payloads. No pointer crosses the ABI.
* ros_clone_frame(node, key) returns another owned frame after an explicit
  deep copy. ros_cdr_size(node, key) encodes one Image as little-endian
  CDR1 and returns its byte length. Both operations are opt-in.
* ros_stat indices 0..11 report live frames, live bytes, accepted, released,
  copies, copied bytes, evicted, refused, published, publish failures, invalid layouts and over-budget refusals.
  Indices 12 and 13 report explicit CDR encodes and their bytes. Sample reports accepted and refused counts.
  Use the inbox handle or 0 for writers. ros_meter(0) resets process-wide Rust
  counters. Indices 1..4 report allocations, allocations of at least 64 KiB,
  their bytes, and batch reads. Use an isolated process for measurements.
  ROSIDL C sequence allocation and DDS encoding are outside the Rust allocator.
  The Humble Fast DDS profile has no usable RMW loan.
* Check positive handles before reading values. Values, especially negative
  application numbers, are not status codes. ros_release drops a handle.
  Session endpoints remain registered until ros_close(...).wait. Close is
  idempotent. It stops new admissions, drains queues and joins the executor.
  Reopen explicitly. Use at most 16 nodes, 256 handles and endpoints per node,
  64 concurrent completion workers, 256 frames and 64 MiB per session.
  Deadline arguments are 1..30000 monotonic milliseconds.

| Status | Meaning |
|---|---|
| -1 / -12 | closed / invalid handle, type, session or expired access |
| -5 / -107 | provider error / disconnected |
| -13 / -22 | rejected operation / invalid QoS |
| -16 / -34 | shutdown pending / resource limit or busy goal |
| -32 / -74 / -95 | transferred output / invalid layout / retention unavailable |
| -110 | deadline elapsed, remote effect unknown |

Prepare the borrow conformance checks with `cargo build --locked --offline`
and `bash tools/check-borrows` using a fresh target for this overlay.

Prepare the AV port tests with `bash tools/prepare-ports "$A/provider"` after
the SDK and runtime builds. Run `"$A/provider/check-ports" --exact cancelled_receive_and_overflow`.
