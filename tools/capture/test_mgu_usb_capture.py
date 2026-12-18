#!/usr/bin/env python3
"""
Unit & circuit-breaker fault-injection tests for `mgu_usb_capture.py`.
Simulates MGU `/proc`, `/media/<USB>`, and normal/runaway/hung `winston-grabber` processes
to verify that every single safety tripwire kills the collector immediately with exit code 99.
"""

import json
import os
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent / "mgu_usb_capture.py"


def make_fake_env(tmp: Path, mem_avail_kb: int = 1200_000, rss_pages: int = 2000, cpu_ticks_step: int = 1):
    proc_root = tmp / "proc"
    proc_root.mkdir(parents=True, exist_ok=True)
    (proc_root / "meminfo").write_text(
        f"MemTotal:        4000000 kB\nMemFree:          800000 kB\nMemAvailable:    {mem_avail_kb} kB\n",
        encoding="ascii",
    )

    usb_root = tmp / "media"
    stick = usb_root / "MUSIC"
    stick.mkdir(parents=True, exist_ok=True)

    mounts = tmp / "mounts"
    mounts.write_text(f"/dev/sda1 {stick} vfat rw,relatime 0 0\n", encoding="utf-8")

    runtime = tmp / "run"
    runtime.mkdir(parents=True, exist_ok=True)
    return proc_root, usb_root, stick, mounts, runtime


def write_executable(path: Path, code: str) -> Path:
    lines = code.strip("\n").splitlines()
    if len(lines) > 1:
        body = textwrap.dedent("\n".join(lines[1:]))
        text = lines[0].lstrip() + "\n" + body + "\n"
    else:
        text = lines[0].lstrip() + "\n"
    path.write_text(text, encoding="utf-8")
    path.chmod(0o755)
    return path


class CollectorSafetyTests(unittest.TestCase):
    def _write_self_proc_updater(self, proc_root: Path, pid: int, utime: int = 2, rss_pages: int = 2000) -> None:
        pdir = proc_root / str(pid)
        pdir.mkdir(parents=True, exist_ok=True)
        # 52 fields after `(python3) `: index 0='S', 11=utime, 12=stime, 13=cutime, 14=cstime, 21=rss
        fields = ["0"] * 40
        fields[0] = "S"
        fields[11] = str(utime)
        fields[12] = "1"
        fields[13] = "0"
        fields[14] = "0"
        fields[21] = str(rss_pages)
        (pdir / "stat").write_text(f"{pid} (python3) " + " ".join(fields) + "\n", encoding="ascii")

    def test_1_normal_usb_capture_saves_frames_cleanly(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc_root, usb_root, stick, mounts, runtime = make_fake_env(tmp)
            grabber = write_executable(
                tmp / "fake_grabber.py",
                """#!/usr/bin/env python3
                import sys, pathlib
                dst = pathlib.Path(sys.argv[-1])
                dst.write_bytes(b"\\xff\\xd8\\xff\\xe0" + b"X" * 8192)
                """,
            )
            proc = subprocess.Popen(
                [
                    sys.executable,
                    str(SCRIPT),
                    "--interval-sec",
                    "0.2",
                    "--max-frames",
                    "3",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc_root),
                    "--runtime-dir",
                    str(runtime),
                    "--grabber",
                    str(grabber),
                    "--watchdog-interval-sec",
                    "0.1",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self._write_self_proc_updater(proc_root, proc.pid, utime=1, rss_pages=1500)
            out, err = proc.communicate(timeout=5)
            self.assertEqual(proc.returncode, 0, f"stdout={out}\nstderr={err}")
            sessions = list((stick / "bmw_captures").glob("session_*"))
            self.assertEqual(len(sessions), 1)
            jpgs = sorted(sessions[0].glob("frame_*.jpg"))
            self.assertEqual(len(jpgs), 3)
            status = json.loads((runtime / "status.json").read_text())
            self.assertEqual(status["state"], "stopped")
            self.assertEqual(status["frames_saved"], 3)

    def test_2_memory_spike_trips_breaker_immediately(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc_root, usb_root, stick, mounts, runtime = make_fake_env(tmp)
            grabber = write_executable(
                tmp / "fake_grabber.py",
                """#!/usr/bin/env python3
                import sys, pathlib, time
                time.sleep(0.05)
                pathlib.Path(sys.argv[-1]).write_bytes(b"\\xff\\xd8" + b"A" * 4096)
                """,
            )
            proc = subprocess.Popen(
                [
                    sys.executable,
                    str(SCRIPT),
                    "--interval-sec",
                    "0.5",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc_root),
                    "--runtime-dir",
                    str(runtime),
                    "--grabber",
                    str(grabber),
                    "--max-self-rss-mb",
                    "50.0",
                    "--watchdog-interval-sec",
                    "0.1",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            # Simulate 90 MiB RSS in /proc/<pid>/stat
            page_sz = os.sysconf("SC_PAGE_SIZE")
            rss_pages_90mb = int((90 * 1024 * 1024) / page_sz)
            self._write_self_proc_updater(proc_root, proc.pid, utime=2, rss_pages=rss_pages_90mb)
            out, err = proc.communicate(timeout=4)
            self.assertEqual(proc.returncode, 99, f"Expected exit 99 on RSS breach; out={out}\nerr={err}")
            status = json.loads((runtime / "status.json").read_text())
            self.assertEqual(status["state"], "tripped")
            self.assertIn("RSS", status["trip_reason"])

    def test_3_system_low_memory_trips_breaker_immediately(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            # MemAvailable = 180 MB < 350 MB floor
            proc_root, usb_root, stick, mounts, runtime = make_fake_env(tmp, mem_avail_kb=180_000)
            grabber = write_executable(
                tmp / "fake_grabber.py",
                """#!/usr/bin/env python3
                import sys, pathlib
                pathlib.Path(sys.argv[-1]).write_bytes(b"\\xff\\xd8" + b"A" * 4096)
                """,
            )
            proc = subprocess.Popen(
                [
                    sys.executable,
                    str(SCRIPT),
                    "--interval-sec",
                    "0.5",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc_root),
                    "--runtime-dir",
                    str(runtime),
                    "--grabber",
                    str(grabber),
                    "--min-sys-avail-mb",
                    "350.0",
                    "--watchdog-interval-sec",
                    "0.1",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self._write_self_proc_updater(proc_root, proc.pid, utime=1, rss_pages=1000)
            out, err = proc.communicate(timeout=4)
            self.assertEqual(proc.returncode, 99)
            status = json.loads((runtime / "status.json").read_text())
            self.assertIn("MemAvailable", status["trip_reason"])

    def test_4_cpu_runaway_trips_breaker_immediately(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc_root, usb_root, stick, mounts, runtime = make_fake_env(tmp)
            grabber = write_executable(
                tmp / "fake_grabber.py",
                """#!/usr/bin/env python3
                import sys, pathlib
                pathlib.Path(sys.argv[-1]).write_bytes(b"\\xff\\xd8" + b"A" * 4096)
                """,
            )
            proc = subprocess.Popen(
                [
                    sys.executable,
                    str(SCRIPT),
                    "--interval-sec",
                    "0.5",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc_root),
                    "--runtime-dir",
                    str(runtime),
                    "--grabber",
                    str(grabber),
                    "--max-self-cpu-pct",
                    "15.0",
                    "--cpu-breach-limit",
                    "3",
                    "--watchdog-interval-sec",
                    "0.1",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            clk = os.sysconf("SC_CLK_TCK")
            ticks = 10
            # Feed 60% CPU usage every 0.1s so it trips in ~0.35s
            for _ in range(15):
                if proc.poll() is not None:
                    break
                ticks += int(0.06 * clk)
                self._write_self_proc_updater(proc_root, proc.pid, utime=ticks, rss_pages=1000)
                time.sleep(0.09)
            out, err = proc.communicate(timeout=4)
            self.assertEqual(proc.returncode, 99, f"Expected CPU trip 99; out={out}")
            status = json.loads((runtime / "status.json").read_text())
            self.assertIn("CPU", status["trip_reason"])

    def test_5_hung_grabber_child_gets_killed_and_trips_breaker(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc_root, usb_root, stick, mounts, runtime = make_fake_env(tmp)
            child_pid_file = tmp / "hung_child.pid"
            grabber = write_executable(
                tmp / "hung_grabber.py",
                f"""#!/usr/bin/env python3
                import os, pathlib, time
                pathlib.Path({str(child_pid_file)!r}).write_text(str(os.getpid()))
                time.sleep(60)
                """,
            )
            proc = subprocess.Popen(
                [
                    sys.executable,
                    str(SCRIPT),
                    "--interval-sec",
                    "0.2",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc_root),
                    "--runtime-dir",
                    str(runtime),
                    "--grabber",
                    str(grabber),
                    "--grab-timeout-sec",
                    "0.3",
                    "--max-consecutive-failures",
                    "2",
                    "--watchdog-interval-sec",
                    "0.1",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self._write_self_proc_updater(proc_root, proc.pid, utime=1, rss_pages=1000)
            out, err = proc.communicate(timeout=5)
            self.assertEqual(proc.returncode, 99)
            # Verify hung child process was also killed and left no orphan!
            hung_pid = int(child_pid_file.read_text().strip())
            time.sleep(0.1)
            with self.assertRaises(ProcessLookupError):
                os.kill(hung_pid, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
