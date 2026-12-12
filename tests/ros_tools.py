"""Check physical ROS tooling in a private localhost domain and X server."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from ament_index_python.packages import get_package_share_directory
import rclpy
from sensor_msgs.msg import Image
from interop import process
from installed import until


def run(node, backend, mode, root):
    source = node.create_publisher(Image, "/lab/source", 3)
    received = []
    node.create_subscription(Image, "/lab/display", received.append, 3)
    payload = bytes(range(256)) * 256
    image = Image(width=256, height=256, step=256, encoding="mono8", data=payload)
    image.header.frame_id = "map"

    def connected(fragment):
        return any(fragment in info.node_name for info in
                   node.get_subscriptions_info_by_topic("/lab/display"))

    def receive():
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=.05)
            if received:
                assert received.pop() == image
                return
        raise AssertionError("missing image")

    cmd = ["ros2", "run", "auto_lab", "relay_" + backend]
    bag = root / "bag"
    if mode == "bag":
        tool = ["ros2", "bag", "record", "-p", "40", "-o", bag, "/lab/display"]
        match = "recorder"
    else:
        display = Path(get_package_share_directory("auto_lab")) / "config/display.rviz"
        tool = ["xvfb-run", "-a", "-s", "-screen 0 800x600x24", "rviz2", "-d", display]
        match = "rviz"
    with process(tool) as peer:
        # Bring up the external subscriber before starting the relay's own
        # bounded discovery interval. The test still has its 10 s outer cap.
        def ready():
            assert peer.poll() is None, f"{mode} exited before discovery"
            return connected(match)

        # rosbag discovers the topic from its publisher before subscribing.
        if mode == "rviz":
            until(ready)
        with process(cmd) as child:
            until(lambda: source.get_subscription_count() > 0 and ready())
            time.sleep(.15)
            source.publish(image)
            receive()
            text, _ = child.communicate(timeout=2)
            assert child.returncode == 0 and "32640" in text, text
            assert peer.poll() is None and connected(match)
            print(mode, backend, match, "mono8", len(payload), text.strip())
        if mode == "bag":
            peer.send_signal(signal.SIGINT)
            peer.communicate(timeout=2)
            assert peer.returncode == 0
    if mode == "bag":
        info = subprocess.check_output(["ros2", "bag", "info", bag], text=True)
        assert "sensor_msgs/msg/Image" in info and "/lab/display" in info, info
        with process(["ros2", "bag", "play", bag, "--delay", "0.4",
                      "--wait-for-all-acked", "1000"]) as player:
            receive()
            _, _ = player.communicate(timeout=2)
            assert player.returncode == 0
            print("replayed", len(payload))


if __name__ == "__main__":
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    with tempfile.TemporaryDirectory(dir=os.environ["TMPDIR"]) as tmp:
        os.environ.update(HOME=tmp, XDG_RUNTIME_DIR=tmp, QT_QPA_PLATFORM="xcb",
                          LIBGL_ALWAYS_SOFTWARE="1")
        rclpy.init(args=[])
        node = rclpy.create_node("tool_peer")
        try:
            run(node, sys.argv[1], sys.argv[2], Path(tmp))
        finally:
            node.destroy_node()
            rclpy.shutdown()
