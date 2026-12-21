#!/usr/bin/env python3
"""Run the offline tests on Linux in a temporary copy without local calibration."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main():
    if not sys.platform.startswith("linux") or sys.version_info < (3, 11):
        raise SystemExit("Use Python 3.11+ on Linux or WSL for the full simulation suite.")
    here = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory(prefix="spider-tests-") as tmp:
        root = Path(tmp)
        # The original step commands use sibling imports. Stage only Python
        # sources so local maps, measured servo centers and logs stay untouched.
        for folder in (here.parent / "step13", here):
            for path in folder.glob("*.py"):
                if path.name not in ("run.py", "__main__.py"):
                    shutil.copyfile(path, root / path.name)
        shutil.copyfile(here.parent / "tools/network/spider_dhcp.py", root / "spider_dhcp.py")
        (root / "reference").mkdir()
        for path in (here / "reference").glob("*.py"):
            shutil.copyfile(path, root / "reference" / path.name)

        def run(*args):
            subprocess.run([sys.executable, "-E", "-B", "-s", *args],
                           check=True, cwd=root)

        print("Kinematics, workspace, statics, trajectories, gaits and attitude", flush=True)
        run("-c", "import test_spatial, test_step11\n"
            "test_spatial.run_all()\ntest_step11.run()")
        print("USB and Bluetooth controller mapping", flush=True)
        run("_test_pad13.py")
        run("_bt_tests.py")
        print("Simulated I/O, calibration, relay, clearance and walking tests", flush=True)
        run("-m", "unittest", "discover", "-s", ".", "-p", "test*.py", "-v")


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError as error:
        raise SystemExit(error.returncode)
