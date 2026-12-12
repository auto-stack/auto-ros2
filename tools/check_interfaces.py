"""Run prepared conformance cases. No build or lazy fixture generation."""
from pathlib import Path
import os
import sys
import time
import unittest

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))


class Timed(unittest.TextTestResult):
    def startTest(self, test):
        super().startTest(test)
        self.start = time.monotonic()

    def stopTest(self, test):
        elapsed = time.monotonic() - self.start
        self.stream.writeln(f"{test.id()} {elapsed:.6f}s")
        if elapsed > 10:
            self.addFailure(test, (AssertionError, AssertionError("10s budget"), None))
        super().stopTest(test)


if __name__ == "__main__":
    for var in ["SCHEMA", "ROS_WIRE_ORACLE", "ROS_SCHEMA_AV", "TMPDIR"]:
        if not os.environ.get(var) or not Path(os.environ[var]).exists():
            sys.exit("missing-preparation: " + var)
    start = time.monotonic()
    cases = unittest.defaultTestLoader.discover(str(root/"tests"), "test_interfaces.py")
    if not cases.countTestCases():
        sys.exit("no-cases")
    print(f"discover {cases.countTestCases()} {time.monotonic()-start:.6f}s", flush=True)
    result = unittest.TextTestRunner(resultclass=Timed).run(cases)
    sys.exit(not result.wasSuccessful())
