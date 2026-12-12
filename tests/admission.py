"""Reject broken installed inputs before opening an Auto session."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from ament_index_python.packages import get_package_prefix


def main(case):
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    package = Path(get_package_prefix("auto_lab"))
    with tempfile.TemporaryDirectory(dir=os.environ["TMPDIR"]) as tmp:
        base = Path(tmp)
        target = base / "share/auto_lab/auto"
        shutil.copytree(package / "share/auto_lab/auto", target)
        shutil.copytree(package / "lib/auto_lab", base / "lib/auto_lab")
        env = dict(os.environ)
        if case == "overlay":
            local = base / "overlay"
            (local / "share/ament_index/resource_index/packages").mkdir(parents=True)
            (local / "share/ament_index/resource_index/packages/lab_interfaces").touch()
            pkg = Path(get_package_prefix("lab_interfaces"))
            shutil.copytree(pkg / "share/lab_interfaces", local / "share/lab_interfaces")
            env["AMENT_PREFIX_PATH"] = str(local) + ":" + env["AMENT_PREFIX_PATH"]
        for name in ("inspect_av", "inspect_a2r"):
            cmd = [base / "lib/auto_lab" / name]

            def refused(reason):
                r = subprocess.run(cmd, cwd=base, capture_output=True, text=True,
                                   env=env, timeout=2)
                assert r.returncode != 0 and reason in r.stderr and not r.stdout, (
                    r.returncode, r.stdout, r.stderr)
                print(name, reason)

            if case == "overlay":
                lib = local / "lib/liblab_interfaces__rosidl_typesupport_c.so"
                lib.parent.mkdir(exist_ok=True)
                lib.unlink(missing_ok=True)
                refused("type-support: lab_interfaces")
                shutil.copy2(pkg / "lib" / lib.name, lib)
                msg = local / "share/lab_interfaces/msg/Sample.msg"
                msg.write_text("int32 changed\n")
                refused("stale-interface: lab_interfaces/msg/Sample")
                continue
            assert case == "runtime"
            for file in ("libauto_ros_provider.so", "ros-host", "schema.json", "inspect.at"):
                original = target / file
                original.rename(base / file)
                refused(file)
                (base / file).rename(original)
            lock = target / "runtime.json"
            saved = lock.read_bytes()
            record = json.loads(saved)
            record["abi"] = "ros2-humble.invalid"
            lock.write_text(json.dumps(record))
            refused("wrong-abi")
            lock.write_bytes(saved)
            env["RMW_IMPLEMENTATION"] = "rmw_other"
            refused("unsupported-target")
            env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"


if __name__ == "__main__":
    main(sys.argv[1])
