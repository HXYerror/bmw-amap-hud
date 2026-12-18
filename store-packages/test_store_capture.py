#!/usr/bin/env python3
"""
Tests for `capture_daemon.py` v0.1.1 (exFAT/FUSE support, non-false-positive RssAnon & 5s CPU guard,
graceful low-memory pause, transient screen-off tolerance, and Node 8 syntax gate).
"""

import csv
import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DAEMON = ROOT / "xu-screen-capture" / "files" / "capture_daemon.py"
APP_JS = ROOT / "xu_screen_capture" / "src" / "xu_screen_capture.js"
HUD_APP_JS = ROOT / "xu_amap_hud" / "src" / "xu_amap_hud.js"


def write_exec(path: Path, code: str) -> Path:
    lines = code.strip("\n").splitlines()
    body = textwrap.dedent("\n".join(lines[1:])) if len(lines) > 1 else ""
    path.write_text(lines[0].lstrip() + "\n" + body + "\n", encoding="utf-8")
    path.chmod(0o755)
    return path


class StoreCapturePackageTests(unittest.TestCase):
    def _setup_fake_mgu(self, tmp: Path, mem_avail_kb: int = 1400_000, fstype: str = "fuseblk", dev: str = "exfat-fuse"):
        proc = tmp / "proc"
        proc.mkdir(parents=True, exist_ok=True)
        (proc / "meminfo").write_text(
            f"MemTotal:        4096000 kB\nMemFree:          900000 kB\nMemAvailable:    {mem_avail_kb} kB\n",
            encoding="ascii",
        )
        (proc / "stat").write_text("cpu  1000 10 200 8000 50 0 10 0 0 0\n", encoding="ascii")
        (proc / "loadavg").write_text("0.42 0.35 0.28 1/312 4567\n", encoding="ascii")

        usb_root = tmp / "media"
        stick = usb_root / "MUSIC"
        stick.mkdir(parents=True, exist_ok=True)

        mounts = tmp / "mounts"
        mounts.write_text(f"{dev} {stick} {fstype} rw,nosuid,nodev,relatime 0 0\n", encoding="utf-8")

        state_file = tmp / "state" / "config.json"
        state_file.parent.mkdir(parents=True, exist_ok=True)
        state_file.write_text('{"enabled": true, "interval_sec": 0.15}\n', encoding="utf-8")
        sock_dir = Path(tempfile.mkdtemp(prefix="xsc_", dir="/tmp"))
        shm_dir = tmp / "shm_capture"
        shm_dir.mkdir(parents=True, exist_ok=True)
        return proc, usb_root, stick, mounts, state_file, sock_dir

    def _write_proc_pid(self, proc: Path, pid: int, utime: int = 2, rss_pages: int = 9000, anon_kb: int = 16000):
        pdir = proc / str(pid)
        pdir.mkdir(parents=True, exist_ok=True)
        fields = ["0"] * 40
        fields[0] = "S"
        fields[11] = str(utime)
        fields[12] = "1"
        fields[21] = str(rss_pages)
        (pdir / "stat").write_text(f"{pid} (python3) " + " ".join(fields) + "\n", encoding="ascii")
        (pdir / "status").write_text(
            f"Name:\tpython3\nVmRSS:\t{rss_pages * 4} kB\nRssAnon:\t{anon_kb} kB\nRssFile:\t28000 kB\n",
            encoding="ascii",
        )

    def test_1_exfat_fuse_mount_and_usb_metrics_no_false_positive_on_large_binary(self):
        """Even when VmRSS is 80MB due to static binary + shared libs, RssAnon=16MB must NOT false-trip!"""
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc, usb_root, stick, mounts, state_file, sock_dir = self._setup_fake_mgu(
                tmp, fstype="fuseblk", dev="fuse"
            )
            grabber = write_exec(
                tmp / "grabber.py",
                """#!/usr/bin/env python3
                import sys, pathlib
                dst = pathlib.Path(sys.argv[-1])
                assert dst.suffix == ".jpg"
                dst.write_bytes(b"\\xff\\xd8\\xff\\xe0" + b"J" * 12000)
                """,
            )
            p = subprocess.Popen(
                [
                    sys.executable,
                    str(DAEMON),
                    "--interval-sec",
                    "0.15",
                    "--max-frames",
                    "3",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc),
                    "--state-file",
                    str(state_file),
                    "--sock-dir",
                    str(sock_dir),
                    "--grabber",
                    str(grabber),
                    "--watchdog-interval-sec",
                    "0.08",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            # Simulate 85 MB total VmRSS (e.g. static binary + VAAPI libs) but only 16 MB private RssAnon
            self._write_proc_pid(proc, p.pid, utime=2, rss_pages=21760, anon_kb=16384)
            out, err = p.communicate(timeout=6)
            self.assertEqual(p.returncode, 0, f"out={out}\nerr={err}")

            sessions = list((stick / "bmw_captures").glob("session_*"))
            self.assertEqual(len(sessions), 1)
            sdir = sessions[0]
            self.assertEqual(len(list(sdir.glob("frame_*.jpg"))), 3)
            with (sdir / "metrics.csv").open(encoding="utf-8") as fp:
                rows = list(csv.DictReader(fp))
            self.assertEqual(len(rows), 3)
            self.assertIn("tree_anon_mb", rows[0])
            self.assertIn("self_cpu_pct", rows[0])
            self.assertIn("sys_mem_avail_mb", rows[0])

    def test_2_real_heap_leak_trips_after_3_checks_and_logs_to_usb(self):
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc, usb_root, stick, mounts, state_file, sock_dir = self._setup_fake_mgu(tmp)
            grabber = write_exec(
                tmp / "grabber.py",
                """#!/usr/bin/env python3
                import sys, pathlib, time
                time.sleep(0.05)
                pathlib.Path(sys.argv[-1]).write_bytes(b"\\xff\\xd8" + b"J" * 4096)
                """,
            )
            p = subprocess.Popen(
                [
                    sys.executable,
                    str(DAEMON),
                    "--interval-sec",
                    "0.3",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc),
                    "--state-file",
                    str(state_file),
                    "--sock-dir",
                    str(sock_dir),
                    "--grabber",
                    str(grabber),
                    "--max-self-anon-mb",
                    "150.0",
                    "--rss-breach-limit",
                    "3",
                    "--watchdog-interval-sec",
                    "0.08",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self._write_proc_pid(proc, p.pid, utime=1, rss_pages=5000, anon_kb=15000)
            time.sleep(0.15)
            # Simulate genuine 210 MiB private heap leak
            self._write_proc_pid(proc, p.pid, utime=2, rss_pages=60000, anon_kb=215_000)
            out, err = p.communicate(timeout=5)
            self.assertEqual(p.returncode, 99, f"out={out}\nerr={err}")

            sessions = list((stick / "bmw_captures").glob("session_*"))
            self.assertEqual(len(sessions), 1)
            reason_txt = (sessions[0] / "GUARD_STOP_REASON.txt").read_text(encoding="utf-8")
            self.assertIn("RssAnon", reason_txt)

    def test_3_transient_screen_off_recovers_without_self_bricking(self):
        """If screen blanks during boot/shutdown (4 failed grabs), daemon must NOT exit(99); it recovers when screen returns!"""
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc, usb_root, stick, mounts, state_file, sock_dir = self._setup_fake_mgu(tmp)
            counter_file = tmp / "calls.txt"
            grabber = write_exec(
                tmp / "flaky_grabber.py",
                f"""#!/usr/bin/env python3
                import sys, pathlib
                cf = pathlib.Path({str(counter_file)!r})
                n = int(cf.read_text()) + 1 if cf.exists() else 1
                cf.write_text(str(n))
                if n <= 3:
                    sys.stderr.write("wayland screen temporarily off\\n")
                    sys.exit(1)
                pathlib.Path(sys.argv[-1]).write_bytes(b"\\xff\\xd8" + b"K" * 5000)
                """,
            )
            p = subprocess.Popen(
                [
                    sys.executable,
                    str(DAEMON),
                    "--interval-sec",
                    "0.1",
                    "--max-frames",
                    "2",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc),
                    "--state-file",
                    str(state_file),
                    "--sock-dir",
                    str(sock_dir),
                    "--grabber",
                    str(grabber),
                    "--watchdog-interval-sec",
                    "0.1",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self._write_proc_pid(proc, p.pid, utime=1, rss_pages=4000, anon_kb=14000)
            out, err = p.communicate(timeout=8)
            self.assertEqual(p.returncode, 0, f"Should recover cleanly, got {p.returncode}: out={out}\nerr={err}")
            sessions = list((stick / "bmw_captures").glob("session_*"))
            self.assertEqual(len(list(sessions[0].glob("frame_*.jpg"))), 2)

    def test_4_node8_strict_syntax_gate_on_hmi_js(self):
        for p in (APP_JS, HUD_APP_JS):
            src = p.read_text(encoding="utf-8")
            self.assertIsNone(re.search(r"\?\.", src), f"Optional chaining in {p}")
            self.assertIsNone(re.search(r"\?\?", src), f"Nullish coalescing in {p}")
            self.assertNotIn("Object.fromEntries", src)
            self.assertNotIn("Promise.allSettled", src)

    def test_5_zero_contention_shared_hud_jpg_never_calls_grabber(self):
        """When xu-amap-hud publishes `/dev/shm/xu-amap-hud/latest.jpg`, capture_daemon copies from RAM and NEVER spawns grabber!"""
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            proc, usb_root, stick, mounts, state_file, sock_dir = self._setup_fake_mgu(tmp)
            hud_jpg = tmp / "latest.jpg"
            hud_jpg.write_bytes(b"\xff\xd8\xff\xe0" + b"S" * 16000)
            # Fail-hard grabber: if capture_daemon ever invokes grabber while HUD shared JPG is fresh, fail immediately!
            grabber = write_exec(
                tmp / "forbid_grabber.py",
                """#!/usr/bin/env python3
                import sys
                sys.stderr.write("ERROR: grabber should NOT be called when HUD shared JPG is fresh!\\n")
                sys.exit(42)
                """,
            )
            p = subprocess.Popen(
                [
                    sys.executable,
                    str(DAEMON),
                    "--interval-sec",
                    "0.12",
                    "--max-frames",
                    "3",
                    "--usb-root",
                    str(usb_root),
                    "--mounts-file",
                    str(mounts),
                    "--proc-root",
                    str(proc),
                    "--state-file",
                    str(state_file),
                    "--sock-dir",
                    str(sock_dir),
                    "--grabber",
                    str(grabber),
                    "--hud-shared-jpg",
                    str(hud_jpg),
                    "--watchdog-interval-sec",
                    "0.1",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self._write_proc_pid(proc, p.pid, utime=1, rss_pages=4000, anon_kb=14000)
            out, err = p.communicate(timeout=6)
            self.assertEqual(p.returncode, 0, f"out={out}\nerr={err}")
            sessions = list((stick / "bmw_captures").glob("session_*"))
            self.assertEqual(len(sessions), 1)
            self.assertEqual(len(list(sessions[0].glob("frame_*.jpg"))), 3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
