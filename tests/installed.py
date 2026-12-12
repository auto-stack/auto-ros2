"""Live checks for an installed package, independent of its source directory."""
import hashlib
import os
import resource
from rclpy.serialization import serialize_message
import struct
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from lab_interfaces.action import Measure
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Image, PointCloud2, PointField
from lab_interfaces.msg import Sample
from interop import process, run


def until(predicate, timeout=4):
    start = time.monotonic()
    while not predicate():
        assert time.monotonic() - start < timeout, "peer timeout"
        time.sleep(.005)


def message(size):
    data = bytes(range(256)) * (size // 256)
    return Image(width=size // 2 - 4, height=2, step=size // 2,
                 encoding="mono8", data=data)


def cloud():
    payload = b"".join(struct.pack(">H", i) for i in range(8))
    return PointCloud2(width=3, height=2, point_step=2, row_step=8, is_bigendian=True,
                       fields=[PointField(name="intensity", offset=0, datatype=4, count=1)],
                       data=payload, is_dense=True)


def native_relay():
    """Separate rclpy process with the same typed inputs, QoS and ack pacing."""
    rclpy.init(args=[])
    node = rclpy.create_node("matrix_native")
    image = node.create_publisher(Image, "/lab/image_out", 3)
    cloud_out = node.create_publisher(PointCloud2, "/lab/cloud_out", 3)
    ack = []
    sums = []

    def relay(item):
        if isinstance(item, Image):
            if item.step < item.width:
                return
            sums.append(sum(item.data[item.step:item.step + item.width]))
            image.publish(item)
        elif item.row_step >= item.point_step * item.width:
            sums.append(sum(struct.unpack_from(">H", item.data, item.row_step +
                                              col * item.point_step)[0]
                            for col in range(item.width)))
            cloud_out.publish(item)

    node.create_subscription(Image, "/lab/images", relay, 3)
    node.create_subscription(PointCloud2, "/lab/clouds", relay, 3)
    node.create_subscription(Sample, "/lab/ack", ack.append, 3)
    deadline = time.monotonic() + 6
    while len(ack) < 4 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    node.destroy_node()
    rclpy.shutdown()
    assert [item.offset for item in ack] == [1, 2, 3, 4]
    print(*sums, sep="\n")


def matrix(node, cmd, policy, native):
    image_pub = node.create_publisher(Image, "/lab/images", 3)
    cloud_pub = node.create_publisher(PointCloud2, "/lab/clouds", 3)
    ack = node.create_publisher(Sample, "/lab/ack", 3)
    received = []
    node.create_subscription(Image, "/lab/image_out", received.append, 3)
    node.create_subscription(PointCloud2, "/lab/cloud_out", received.append, 3)
    expected = []
    sums = []
    with process(cmd) as child:
        until(lambda: all(p.get_subscription_count() > 0 for p in (image_pub, cloud_pub, ack)))
        time.sleep(.1)
        for i, item in enumerate([message(65536), message(1048576), message(4194304), cloud()]):
            is_cloud = i == 3
            output = cloud_pub if is_cloud else image_pub
            if i in (0, 3):
                bad = cloud() if is_cloud else message(65536)
                if is_cloud:
                    bad.row_step = 1
                else:
                    bad.step = 1
                output.publish(bad)
                time.sleep(.02)
            before = hashlib.sha256(bytes(item.data)).hexdigest()
            start = time.monotonic()
            output.publish(item)
            until(lambda: len(received) > i)
            latency = time.monotonic() - start
            after = hashlib.sha256(bytes(received[i].data)).hexdigest()
            assert before == after and received[i] == item, (before, after)
            print(len(item.data), after, round(latency * 1000, 3), flush=True)
            ack.publish(Sample(offset=i + 1))
            value = 15 if is_cloud else sum(item.data[item.step:item.step + item.width])
            sums.append(value)
            expected.extend([1 - policy, len(item.data) * (1 + policy), -12, value,
                             -74, 0, i + 1, 0])
        stdout, _ = child.communicate(timeout=3)
        assert child.returncode == 0, stdout
        values = [int(s) for s in stdout.splitlines() if not s.startswith("[")]
        print("matrix", values, flush=True)
        usage = resource.getrusage(resource.RUSAGE_CHILDREN)
        print("cpu_ms peak_rss_kib", round((usage.ru_utime + usage.ru_stime) * 1000, 2),
              usage.ru_maxrss)
        if native:
            assert values == sums
        else:
            holds = 1 + policy
            assert values[:-2] == expected + [
                0, 0, 3 * policy, policy, 3 * holds, holds, 1, 1, 0, 0, 0, 8]
            assert values[-2] > 0 and values[-1] == -12
        assert len(received) == 4


def lifecycle(node, cmd):
    def execute(goal):
        until(lambda: goal.is_cancel_requested, timeout=3)
        goal.canceled()
        return Measure.Result(total=0)

    server = ActionServer(node, Measure, "/lab/job", execute,
                          callback_group=ReentrantCallbackGroup(),
                          cancel_callback=lambda _: CancelResponse.ACCEPT)
    try:
        with process(cmd) as child:
            stdout, _ = child.communicate(timeout=6)
            print(stdout)
            assert child.returncode == 0 and stdout.split() == "1 5 3840 0 1 0 0 -12 0".split()
    finally:
        server.destroy()


def inspect(node, backend, launch, gain, delta=5):
    samples = []
    node.create_subscription(Sample, "/lab/readout", samples.append, 3)
    if launch:
        cmd = ["ros2", "launch", "auto_lab", "inspect.launch.py", "backend:=" + backend]
    else:
        cmd = ["ros2", "run", "auto_lab", "inspect_" + backend, "--ros-args",
               "-r", "notice:=readout", "-p", f"gain:={gain}"]
    with process(cmd) as child:
        stdout, _ = child.communicate(timeout=7)
        print(stdout)
        assert child.returncode == 0 and "ERROR" not in stdout
        assert [(m.delta, m.offset) for m in samples] == [(delta, gain)], samples


def main():
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    if sys.argv[1:] == ["native-relay"]:
        return native_relay()
    case, backend = sys.argv[1:3]
    cmd = ["ros2", "run", "auto_lab", case + "_" + backend]
    if case == "cost":
        msg = Image(width=1024, height=1024, encoding="mono8", step=1024,
                    data=bytes([17]) * 1048576)
        size = len(serialize_message(msg))
        values = list(map(int, subprocess.check_output(cmd, text=True, timeout=6).split()))
        print("materialization and CDR", values)
        assert values[:3] == [1, 0, 1]
        assert values[3:6] == [1, 1048576, 0]
        assert values[6:9] == [2, 2097152, 0]
        assert values[9:13] == [size, 1, size, 1]
        assert values[13] >= size and values[14:] == [3, 0]
        return
    if case in ("data", "consumer"):
        run(case, cmd)
        return
    rclpy.init(args=[])
    node = rclpy.create_node("installed_peer")
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    try:
        if case == "lifecycle":
            lifecycle(node, cmd)
        elif case in ("matrix", "fallback"):
            policy = int(case == "fallback")
            if backend == "native":
                cmd = [sys.executable, __file__, "native-relay"]
            else:
                cmd = ["ros2", "run", "auto_lab", "matrix_" + backend,
                       "--ros-args", "-p", f"policy:={policy}"]
            matrix(node, cmd, policy, backend == "native")
        else:
            assert case in ("launch", "inspect", "modified")
            inspect(node, backend, case == "launch", 11 if case == "launch" else 8,
                    6 if case == "modified" else 5)
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
