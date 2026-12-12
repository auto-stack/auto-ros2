"""Check POSIX status propagation after tools/check-package-build."""
from pathlib import Path
import subprocess
import sys

root = Path(sys.argv[1]) / "out/lib/checks"
for name in ("package_av", "package_a2r", "previous_av", "previous_a2r"):
    result = subprocess.run([root / name], timeout=5, capture_output=True, text=True)
    assert result.returncode == 1 and not result.stdout and not result.stderr, result
    print(name, "256 ->", result.returncode)
