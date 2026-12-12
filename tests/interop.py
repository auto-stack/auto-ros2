"""Independent Humble peers. This launcher never builds or evaluates Auto."""
import contextlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import MultiThreadedExecutor
from example_interfaces.srv import AddTwoInts
from lab_interfaces.action import Measure
from lab_interfaces.srv import Scale
from lab_interfaces.msg import Sample
from sensor_msgs.msg import Image
from rcl_interfaces.msg import ParameterEvent
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_parameter_events

ROOT = Path(__file__).resolve().parents[1]


@contextlib.contextmanager
def process(cmd):
    child = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, start_new_session=True)
    try:
        yield child
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGTERM)
            try:
                child.wait(timeout=0.8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()


def av(root, case):
    src = root / (case + ".at")
    if os.environ.get("ROS_PREPARED") != "1":
        src.write_bytes((root / "interfaces.at").read_bytes() + (ROOT / "fixtures" / src.name).read_bytes())
    return [root / "ros-host", "av", root / "provider.rs",
            (root / "rustc-id").read_text().strip(), root / "libauto_ros_provider.so", src]


def check(child, expected):
    out, _ = child.communicate(timeout=6)
    assert child.returncode == 0, (child.returncode, out)
    values = [line for line in out.splitlines() if not line.startswith("[")]
    assert values == expected.split(), (values, expected)
    print(values, flush=True)


def wait(future):
    deadline = time.monotonic() + 3
    while not future.done():
        assert time.monotonic() < deadline, "peer deadline"
        time.sleep(.005)
    return future.result()


def serve(node, cmd):
    service = node.create_client(AddTwoInts, "/lab/sum")
    client = ActionClient(node, Measure, "/lab/measure")
    feedback = []
    with process(cmd) as child:
        assert service.wait_for_service(timeout_sec=3)
        reply = wait(service.call_async(AddTwoInts.Request(a=-2147483649, b=-1)))
        assert reply.sum == -2147483650, reply
        assert client.wait_for_server(timeout_sec=2)
        goal = wait(client.send_goal_async(Measure.Goal(count=5),
                    feedback_callback=lambda f: feedback.append(f.feedback.current)))
        assert goal.accepted
        result = wait(goal.get_result_async())
        assert result.status == 4 and result.result.total == 6, result
        assert feedback == [5], feedback
        check(child, "0 0 0 0 0")


def consume(node, cmd, gain=2):
    samples = []
    replies = node.create_publisher(Sample, "/lab/reply", 3)

    def echo(msg):
        samples.append((msg.delta, msg.offset))
        deadline = time.monotonic() + 1
        while not replies.get_subscription_count() and time.monotonic() < deadline:
            time.sleep(.01)
        replies.publish(msg)

    node.create_subscription(Sample, "/lab/sample", echo, 10)

    def scale(request, response):
        response.output = request.input * 3
        return response

    def execute(goal):
        time.sleep(.1)
        goal.publish_feedback(Measure.Feedback(current=goal.request.count))
        time.sleep(.05)
        goal.succeed()
        return Measure.Result(total=42)

    node.create_service(Scale, "/lab/scale", scale)
    server = ActionServer(node, Measure, "/lab/measure", execute)
    try:
        with process(cmd) as child:
            check(child, f"0 {gain} {gain * 3} 7 4 42 0 -1")
        assert samples == [(4, gain)], samples
    finally:
        server.destroy()


def parameters(node, cmd):
    client = node.create_client(SetParameters, "/lab/settings/set_parameters")
    changes = []

    def changed(event):
        if event.node == "/lab/settings":
            changes.extend((p.name, p.value.integer_value) for p in event.changed_parameters)

    node.create_subscription(ParameterEvent, "/parameter_events", changed, qos_profile_parameter_events)
    with process(cmd) as child:
        assert client.wait_for_service(timeout_sec=2)
        time.sleep(.15)
        for key, value, success in (("gain", 9, True), ("use_sim_time", True, False)):
            request = SetParameters.Request(parameters=[Parameter(key, value=value).to_parameter_msg()])
            assert wait(client.call_async(request)).results[0].successful == success
        check(child, "7 9 0")
        assert ("gain", 9) in changes, changes


def data(node, cmd):
    frames = []
    confirmed = node.create_publisher(Sample, "/lab/confirmed", 3)

    def verify(frame):
        frames.append(frame)
        valid = bytes(frame.data) == bytes([7]) * (1 << 20)
        confirmed.publish(Sample(offset=1 if valid else 0))

    node.create_subscription(Image, "/lab/frames_echo", verify, 3)
    with process(cmd) as child:
        check(child, "0 0 -32 0 0 1 -95 42 -12 7168 7168 0 1 2 1 1048576 -12 0 0 0 0")
    deadline = time.monotonic() + 1
    while not frames and time.monotonic() < deadline:
        time.sleep(.005)
    assert len(frames) == 1 and bytes(frames[0].data) == bytes([7]) * (1 << 20)


def run(case, cmd):
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    if case == "client":
        with process(["/opt/ros/humble/lib/demo_nodes_cpp/add_two_ints_server",
                      "--ros-args", "-r", "add_two_ints:=/lab/add"]):
            with process(cmd) as child:
                check(child, "2 true 1 0")
    else:
        rclpy.init(args=[])
        node = rclpy.create_node("independent_peer")
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        worker = threading.Thread(target=executor.spin)
        worker.start()
        try:
            {"data": data, "server": serve, "consumer": consume, "parameters": parameters}[case](node, cmd)
        finally:
            executor.shutdown()
            worker.join()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    case = sys.argv[2]
    cmd = av(root, case)
    if case == "parameters":
        cmd.extend(["--ros-args", "--params-file", root / "gain.yaml" if os.environ.get("ROS_PREPARED") == "1" else ROOT / "fixtures" / "gain.yaml"])
    run(case, cmd)
