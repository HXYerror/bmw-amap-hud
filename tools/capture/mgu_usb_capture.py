#!/var/opt/mgu-python/current/bin/python3
"""
MGU Safe 1fps Screen Collector -> USB Stick (/media/<label>) with Circuit Breaker
=================================================================================
Captures the BMW iDrive 7 (MGU) center screen (`1920x720`) once per second using
Intel Media SDK hardware JPEG encoding (`/usr/bin/winston-grabber`) and saves
frames directly to a plugged-in USB stick, while an independent watchdog thread
monitors both our own process tree and overall head-unit CPU/RAM health and
immediately kills everything if any safety threshold is exceeded.

Safety & Circuit-Breaker Architecture:
1. Independent Watchdog Thread (polls `/proc` every 0.5s):
   - Self RSS + Child (`winston-grabber`) RSS > `--max-self-rss-mb` (default 60 MB) -> KILL
   - Self + Child cumulative CPU usage > `--max-self-cpu-pct` (default 15% of 1 core,
     i.e. 3.75% of the 4-core Atom) for `--cpu-breach-Limit` consecutive checks -> KILL
   - System `MemAvailable` in `/proc/meminfo` < `--min-sys-avail-mb` (default 350 MB) -> KILL
   - Any single `winston-grabber` invocation hanging > `--grab-timeout-sec` (default 3.0s) -> SIGKILL child;
     3 consecutive timeouts -> KILL entire collector
   - USB free space < `--min-usb-free-mb` (default 200 MB) or write error -> clean stop
2. Crash-Handler Safety:
   - Runs under `/var/opt/mgu-python/current/bin/python3`, which is already registered
     in `/etc/crashhandler-restartlist.conf` (`Whitelist`), and exits cleanly or via
     `SIGTERM` / `_exit(99)` (never `SIGSEGV`/`SIGABRT`), so BMW `recmgr` never reboots the HU.
3. Zero Wear on Internal Flash (`/var/opt` stays untouched):
   - Stages each frame in RAM (`/run/amap-capture/frame.jpg`, ~85 KB) and atomically moves
     to `/media/<USB_LABEL>/bmw_captures/<session>/`, ensuring no half-written JPEGs on USB.
"""

from __future__ import annotations

import argparse
import datetime as dt
import errno
import fcntl
import json
import os
import resource
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple


DEFAULT_GRABBER = "/usr/bin/winston-grabber"
DEFAULT_WAYLAND_DIR = "/run/wayland"
DEFAULT_SCREEN = "center"
DEFAULT_RUNTIME_DIR = "/run/amap-capture"
DEFAULT_USB_ROOT = "/media"
PID_FILE = "/run/amap-capture/collector.pid"
STATUS_FILE = "/run/amap-capture/status.json"


def unescape_proc_mount(path_str: str) -> str:
    """Unescape octal sequences like \\040 (space) in /proc/mounts."""
    out: List[str] = []
    i = 0
    n = len(path_str)
    while i < n:
        if path_str[i] == "\\" and i + 3 < n and all(c in "01234567" for c in path_str[i + 1 : i + 4]):
            out.append(chr(int(path_str[i + 1 : i + 4], 8)))
            i += 4
        else:
            out.append(path_str[i])
            i += 1
    return "".join(out)


def find_usb_mount(
    usb_root: str = DEFAULT_USB_ROOT,
    mounts_file: str = "/proc/mounts",
    preferred_label: Optional[str] = None,
) -> Optional[Tuple[Path, str, str]]:
    """
    Find a writable mounted USB filesystem under `usb_root` (MGU udisks mounts at `/media/<label>`).
    Returns `(mount_path, fstype, options)` or `None`.
    """
    root_norm = usb_root.rstrip("/")
    candidates: List[Tuple[Path, str, str]] = []
    try:
        lines = Path(mounts_file).read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return None

    for line in lines:
        parts = line.split(" ")
        if len(parts) < 4:
            continue
        dev, raw_mp, fstype, opts = parts[0], parts[1], parts[2], parts[3]
        mp_str = unescape_proc_mount(raw_mp)
        if os.path.dirname(mp_str) != root_norm:
            continue
        # Only real block devices (e.g. /dev/sda1) or test mounts when explicitly pointed at custom mounts_file
        if mounts_file == "/proc/mounts" and not dev.startswith("/dev/"):
            continue
        opt_set = set(opts.split(","))
        if "ro" in opt_set:
            continue
        mp = Path(mp_str)
        if preferred_label and mp.name != preferred_label:
            continue
        if mp.is_dir() and os.access(mp, os.W_OK):
            candidates.append((mp, fstype, opts))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0].name)
    return candidates[0]


def ensure_usb_writable(mp: Path, fstype: str, opts: str, allow_remount: bool = True) -> bool:
    """
    Verify we can create and write a probe file on the USB mount.
    If BMW udisks mounted the USB stick read-only by default, optionally attempt `mount -o remount,rw`.
    """
    probe = mp / ".amap_write_probe"
    try:
        probe.write_bytes(b"ok")
        probe.unlink()
        return True
    except OSError:
        if not allow_remount:
            return False
        subprocess.run(["/bin/mount", "-o", "remount,rw", str(mp)], check=False, timeout=5)
        try:
            probe.write_bytes(b"ok")
            probe.unlink()
            return True
        except OSError:
            return False


class ProcMetrics:
    """Lightweight zero-allocation `/proc` reader for Linux (MGU)."""

    def __init__(self, proc_root: str = "/proc") -> None:
        self.proc = Path(proc_root)
        try:
            self.clk_tck = int(os.sysconf("SC_CLK_TCK"))
        except (ValueError, AttributeError):
            self.clk_tck = 100
        try:
            self.page_size = int(os.sysconf("SC_PAGE_SIZE"))
        except (ValueError, AttributeError):
            self.page_size = 4096

    def read_mem_available_mb(self) -> Optional[float]:
        """Read system-wide `MemAvailable` in MiB from `/proc/meminfo`."""
        try:
            text = (self.proc / "meminfo").read_text(encoding="ascii", errors="ignore")
        except OSError:
            return None
        avail_kb: Optional[int] = None
        free_kb = 0
        cached_kb = 0
        for line in text.splitlines():
            if line.startswith("MemAvailable:"):
                avail_kb = int(line.split()[1])
                break
            elif line.startswith("MemFree:"):
                free_kb = int(line.split()[1])
            elif line.startswith("Cached:"):
                cached_kb = int(line.split()[1])
        if avail_kb is None:
            avail_kb = free_kb + cached_kb
        return avail_kb / 1024.0

    def read_pid_stat(self, pid: int) -> Optional[Tuple[float, float]]:
        """
        Return `(cpu_seconds_total_including_reaped_children_if_self, rss_mb)` for `pid`.
        Wait: to avoid double-counting between live child and reaped children (`cutime`/`cstime`),
        we also return `(own_ticks + child_reaped_ticks, own_ticks, rss_mb)`.
        """
        stat_path = self.proc / str(pid) / "stat"
        try:
            raw = stat_path.read_text(encoding="ascii", errors="ignore")
        except OSError:
            return None
        rparen = raw.rfind(")")
        if rparen < 0:
            return None
        fields = raw[rparen + 2 :].split()
        # In /proc/[pid]/stat after `(comm) `:
        # index 0 = state (field 3)
        # index 11 = utime (field 14)
        # index 12 = stime (field 15)
        # index 13 = cutime (field 16)
        # index 14 = cstime (field 17)
        # index 21 = rss in pages (field 24)
        if len(fields) < 22:
            return None
        utime = int(fields[11])
        stime = int(fields[12])
        cutime = int(fields[13])
        cstime = int(fields[14])
        rss_pages = int(fields[21])
        total_sec = (utime + stime + cutime + cstime) / float(self.clk_tck)
        rss_mb = (rss_pages * self.page_size) / (1024.0 * 1024.0)
        return total_sec, rss_mb

    def read_pid_own_stat(self, pid: int) -> Optional[Tuple[float, float]]:
        """Return `(own_cpu_seconds_without_reaped, rss_mb)` for a live child `pid`."""
        stat_path = self.proc / str(pid) / "stat"
        try:
            raw = stat_path.read_text(encoding="ascii", errors="ignore")
        except OSError:
            return None
        rparen = raw.rfind(")")
        if rparen < 0:
            return None
        fields = raw[rparen + 2 :].split()
        if len(fields) < 22:
            return None
        utime = int(fields[11])
        stime = int(fields[12])
        rss_pages = int(fields[21])
        own_sec = (utime + stime) / float(self.clk_tck)
        rss_mb = (rss_pages * self.page_size) / (1024.0 * 1024.0)
        return own_sec, rss_mb


class CollectorAbort(Exception):
    """Raised when the circuit breaker trips."""


class ScreenCollector:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.proc_metrics = ProcMetrics(args.proc_root)
        self.stop_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.trip_reason: Optional[str] = None
        self.child_lock = threading.Lock()
        self.active_child: Optional[subprocess.Popen] = None
        self.child_started_mono: float = 0.0

        # Latest telemetry snapshot
        self.telemetry: Dict[str, object] = {
            "state": "starting",
            "pid": os.getpid(),
            "frames_saved": 0,
            "frames_failed": 0,
            "self_rss_mb": 0.0,
            "tree_rss_mb": 0.0,
            "self_cpu_pct": 0.0,
            "sys_mem_avail_mb": 0.0,
            "usb_free_mb": 0.0,
            "output_dir": "",
            "trip_reason": None,
        }
        self.log_fp = None

    def log(self, msg: str) -> None:
        ts = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        line = f"[{ts}] {msg}"
        print(line, flush=True)
        if self.log_fp is not None:
            try:
                self.log_fp.write(line + "\n")
                self.log_fp.flush()
            except OSError:
                pass

    def kill_active_child(self) -> None:
        with self.child_lock:
            proc = self.active_child
            if proc is not None and proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except OSError:
                    try:
                        proc.kill()
                    except OSError:
                        pass

    def trip_breaker(self, reason: str) -> None:
        """Immediately terminate child process, record reason, and force-exit collector."""
        with self.stop_lock:
            if self.trip_reason is None:
                self.trip_reason = reason
            self.telemetry["state"] = "tripped"
            self.telemetry["trip_reason"] = reason
            self.stop_event.set()
            self.kill_active_child()
            self.log(f"!!! CIRCUIT BREAKER TRIPPED: {reason} — killing collector immediately !!!")
            self._write_status()
            if self.log_fp is not None:
                try:
                    self.log_fp.flush()
                    os.fsync(self.log_fp.fileno())
                    self.log_fp.close()
                except OSError:
                    pass
            self._cleanup_runtime()
            # Hard immediate termination of our own process so even a wedged main thread dies instantly
            os._exit(99)

    def _write_status(self) -> None:
        try:
            tmp = Path(self.args.runtime_dir) / "status.json.tmp"
            dst = Path(self.args.runtime_dir) / "status.json"
            tmp.write_text(json.dumps(self.telemetry, indent=2) + "\n", encoding="utf-8")
            tmp.replace(dst)
        except OSError:
            pass

    def _cleanup_runtime(self) -> None:
        for name in ("frame.jpg", "collector.pid"):
            try:
                (Path(self.args.runtime_dir) / name).unlink()
            except OSError:
                pass

    def _watchdog_loop(self) -> None:
        """Independent daemon thread monitoring CPU, RSS, System MemAvailable, and hung child."""
        my_pid = os.getpid()
        prev_time = time.monotonic()
        init_stat = self.proc_metrics.read_pid_stat(my_pid)
        prev_cpu_sec = init_stat[0] if init_stat else 0.0
        cpu_breach_streak = 0

        while not self.stop_event.wait(self.args.watchdog_interval_sec):
            now = time.monotonic()
            dt_sec = max(now - prev_time, 1e-3)

            # 1. Check hung grabber child
            live_child_pid: Optional[int] = None
            with self.child_lock:
                if self.active_child is not None and self.active_child.poll() is None:
                    live_child_pid = self.active_child.pid
                    child_age = now - self.child_started_mono
                else:
                    child_age = 0.0

            if live_child_pid is not None and child_age > self.args.grab_timeout_sec + 1.5:
                self.trip_breaker(
                    f"Child grabber PID {live_child_pid} hung for {child_age:.1f}s (> {self.args.grab_timeout_sec + 1.5:.1f}s)"
                )
                return

            # 2. Check our own + child RSS and CPU
            self_stat = self.proc_metrics.read_pid_stat(my_pid)
            if self_stat is not None:
                cum_cpu_sec, self_rss_mb = self_stat
                child_own_cpu = 0.0
                child_rss_mb = 0.0
                if live_child_pid is not None:
                    cstat = self.proc_metrics.read_pid_own_stat(live_child_pid)
                    if cstat is not None:
                        child_own_cpu, child_rss_mb = cstat

                total_cpu_sec = cum_cpu_sec + child_own_cpu
                # Note: when a child exits, its ticks move from `child_own_cpu` into `cum_cpu_sec` (`cutime+cstime`),
                # so `total_cpu_sec` is monotonically non-decreasing without double counting!
                delta_cpu = max(0.0, total_cpu_sec - prev_cpu_sec)
                cpu_pct_single_core = (delta_cpu / dt_sec) * 100.0
                prev_cpu_sec = total_cpu_sec
                prev_time = now

                tree_rss_mb = self_rss_mb + child_rss_mb
                self.telemetry["self_rss_mb"] = round(self_rss_mb, 2)
                self.telemetry["tree_rss_mb"] = round(tree_rss_mb, 2)
                self.telemetry["self_cpu_pct"] = round(cpu_pct_single_core, 2)

                if tree_rss_mb > self.args.max_self_rss_mb:
                    self.trip_breaker(
                        f"Collector+grabber RSS {tree_rss_mb:.1f} MiB exceeded limit {self.args.max_self_rss_mb:.1f} MiB"
                    )
                    return

                if cpu_pct_single_core > self.args.max_self_cpu_pct:
                    cpu_breach_streak += 1
                    if cpu_breach_streak >= self.args.cpu_breach_limit:
                        self.trip_breaker(
                            f"Collector+grabber CPU {cpu_pct_single_core:.1f}% (1-core) exceeded "
                            f"{self.args.max_self_cpu_pct:.1f}% for {cpu_breach_streak} consecutive checks"
                        )
                        return
                else:
                    cpu_breach_streak = 0

            # 3. Check head-unit overall free/available memory
            avail_mb = self.proc_metrics.read_mem_available_mb()
            if avail_mb is not None:
                self.telemetry["sys_mem_avail_mb"] = round(avail_mb, 1)
                if avail_mb < self.args.min_sys_avail_mb:
                    self.trip_breaker(
                        f"Head-unit MemAvailable dropped to {avail_mb:.1f} MiB (< safety floor {self.args.min_sys_avail_mb:.1f} MiB)"
                    )
                    return

    def _apply_kernel_hard_caps(self) -> None:
        """Set OS-level RLIMIT_AS virtual memory hard ceiling and low scheduling priority (`nice 15`)."""
        try:
            os.nice(15)
        except OSError:
            pass
        # Kernel RLIMIT_AS backstop (e.g. 256 MiB virtual address space cap) so a runaway allocation fails fast
        try:
            as_bytes = int(self.args.rlimit_as_mb * 1024 * 1024)
            resource.setrlimit(resource.RLIMIT_AS, (as_bytes, as_bytes))
        except (ValueError, OSError):
            pass

    def _acquire_singleton_lock(self, runtime_dir: Path) -> int:
        runtime_dir.mkdir(parents=True, exist_ok=True)
        lock_file = runtime_dir / "collector.lock"
        fd = os.open(str(lock_file), os.O_CREAT | os.O_RDWR, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            if exc.errno in (errno.EACCES, errno.EAGAIN):
                raise RuntimeError("Another amap-capture instance is already running!") from exc
            raise
        (runtime_dir / "collector.pid").write_text(f"{os.getpid()}\n", encoding="utf-8")
        return fd

    def _resolve_destination_dir(self) -> Path:
        if self.args.output_dir:
            base = Path(self.args.output_dir)
            base.mkdir(parents=True, exist_ok=True)
            return base

        self.log(f"Looking for writable USB stick under {self.args.usb_root} ...")
        deadline = time.monotonic() + self.args.wait_usb_sec
        while True:
            found = find_usb_mount(
                usb_root=self.args.usb_root,
                mounts_file=self.args.mounts_file,
                preferred_label=self.args.usb_label,
            )
            if found is not None:
                mp, fstype, opts = found
                if ensure_usb_writable(mp, fstype, opts):
                    session_name = dt.datetime.now().strftime("session_%Y%m%d_%H%M%S")
                    out_dir = mp / "bmw_captures" / session_name
                    out_dir.mkdir(parents=True, exist_ok=True)
                    self.log(f"USB stick ready: {mp} (fs={fstype}) -> saving to {out_dir}")
                    return out_dir
                else:
                    self.log(f"Found USB {mp}, but it is not writable.")
            if time.monotonic() >= deadline or self.stop_event.is_set():
                raise RuntimeError(
                    f"No writable USB stick found under {self.args.usb_root}. "
                    "Plug a FAT32/exFAT USB stick into the BMW center-console USB port."
                )
            time.sleep(1.0)

    def _capture_one_frame(self, stage_file: Path, dst_file: Path) -> Tuple[bool, int, str]:
        """Run `winston-grabber` once into RAM tmpfs, then move onto USB stick."""
        if stage_file.exists():
            try:
                stage_file.unlink()
            except OSError:
                pass

        cmd = [self.args.grabber]
        if self.args.screen:
            cmd.extend(["-s", self.args.screen])
        if self.args.geometry:
            cmd.extend(["-g", self.args.geometry])
        cmd.append(str(stage_file))

        env = os.environ.copy()
        env["XDG_RUNTIME_DIR"] = self.args.wayland_dir

        with self.child_lock:
            proc = subprocess.Popen(
                cmd,
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                start_new_session=True,
            )
            self.active_child = proc
            self.child_started_mono = time.monotonic()

        try:
            _, stderr_bytes = proc.communicate(timeout=self.args.grab_timeout_sec)
        except subprocess.TimeoutExpired:
            self.kill_active_child()
            try:
                proc.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                pass
            return False, 0, f"timeout after {self.args.grab_timeout_sec}s"
        finally:
            with self.child_lock:
                self.active_child = None

        if proc.returncode != 0:
            err = (stderr_bytes or b"").decode("utf-8", errors="replace").strip().splitlines()
            short_err = err[-1] if err else f"exit {proc.returncode}"
            return False, 0, short_err

        try:
            st = stage_file.stat()
        except OSError:
            return False, 0, "stage_file missing"

        if st.st_size < 1024:
            return False, st.st_size, f"corrupt/tiny frame ({st.st_size}B)"

        # Write atomically onto USB filesystem (tmp name -> rename) so unplugging never leaves half-JPEG
        usb_tmp = dst_file.with_suffix(".jpg.part")
        try:
            shutil.copyfile(stage_file, usb_tmp)
            os.replace(usb_tmp, dst_file)
            stage_file.unlink(missing_ok=True)
        except OSError as exc:
            try:
                usb_tmp.unlink()
            except OSError:
                pass
            return False, 0, f"USB write error: {exc}"

        return True, st.st_size, "ok"

    def run(self) -> int:
        self._apply_kernel_hard_caps()
        runtime_dir = Path(self.args.runtime_dir)
        lock_fd = self._acquire_singleton_lock(runtime_dir)

        def _handle_sig(signum: int, _frame) -> None:
            self.log(f"Received signal {signum}, shutting down cleanly ...")
            self.stop_event.set()
            self.kill_active_child()

        signal.signal(signal.SIGINT, _handle_sig)
        signal.signal(signal.SIGTERM, _handle_sig)
        signal.signal(signal.SIGHUP, _handle_sig)

        try:
            out_dir = self._resolve_destination_dir()
            self.telemetry["output_dir"] = str(out_dir)
            self.log_fp = open(out_dir / "collector.log", "a", encoding="utf-8")

            self.log(
                f"Started 1fps collector (PID={os.getpid()}) | interval={self.args.interval_sec}s | "
                f"limits: RSS<={self.args.max_self_rss_mb}MB, CPU<={self.args.max_self_cpu_pct}%(1-core), "
                f"SysMemAvail>={self.args.min_sys_avail_mb}MB, USBFree>={self.args.min_usb_free_mb}MB"
            )

            wd = threading.Thread(target=self._watchdog_loop, name="safety-watchdog", daemon=True)
            wd.start()

            stage_file = runtime_dir / "frame.jpg"
            self.telemetry["state"] = "running"
            self._write_status()

            consecutive_failures = 0
            idx = 0
            next_tick = time.monotonic()

            while not self.stop_event.is_set():
                if 0 < self.args.max_frames <= idx:
                    self.log(f"Reached --max-frames={self.args.max_frames}, stopping.")
                    break

                # Check USB still mounted & has enough free space
                try:
                    usage = shutil.disk_usage(out_dir)
                    free_mb = usage.free / (1024.0 * 1024.0)
                    self.telemetry["usb_free_mb"] = round(free_mb, 1)
                except OSError as exc:
                    self.log(f"USB storage unavailable ({exc}); stopping cleanly.")
                    break

                if free_mb < self.args.min_usb_free_mb:
                    self.log(
                        f"USB free space {free_mb:.1f} MiB < {self.args.min_usb_free_mb:.1f} MiB floor; stopping cleanly."
                    )
                    break

                ts_name = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
                dst_file = out_dir / f"frame_{idx:06d}_{ts_name}.jpg"

                t0 = time.monotonic()
                ok, nbytes, detail = self._capture_one_frame(stage_file, dst_file)
                elapsed_ms = (time.monotonic() - t0) * 1000.0

                if ok:
                    idx += 1
                    consecutive_failures = 0
                    self.telemetry["frames_saved"] = idx
                    if idx == 1 or idx % 10 == 0:
                        self.log(
                            f"Saved #{idx} ({nbytes // 1024}KB in {elapsed_ms:.0f}ms) | "
                            f"CPU={self.telemetry['self_cpu_pct']}% RSS={self.telemetry['tree_rss_mb']}MB "
                            f"SysAvail={self.telemetry['sys_mem_avail_mb']}MB USBFree={self.telemetry['usb_free_mb']}MB"
                        )
                else:
                    consecutive_failures += 1
                    self.telemetry["frames_failed"] = int(self.telemetry["frames_failed"]) + 1
                    self.log(f"Capture failed ({consecutive_failures}/{self.args.max_consecutive_failures}): {detail}")
                    if consecutive_failures >= self.args.max_consecutive_failures:
                        self.trip_breaker(
                            f"{consecutive_failures} consecutive capture failures/timeouts (last: {detail})"
                        )

                with self.stop_lock:
                    if self.trip_reason is None:
                        self._write_status()

                next_tick += self.args.interval_sec
                sleep_sec = next_tick - time.monotonic()
                if sleep_sec < 0:
                    # Never burst catch-up frames if USB write briefly stalled
                    next_tick = time.monotonic()
                    sleep_sec = 0.05
                self.stop_event.wait(sleep_sec)

            with self.stop_lock:
                if self.trip_reason is None:
                    self.telemetry["state"] = "stopped"
                    self._write_status()
            self.log(f"Collector stopped cleanly. Total frames saved: {self.telemetry['frames_saved']}")
            return 0
        finally:
            self.kill_active_child()
            if self.log_fp is not None:
                try:
                    self.log_fp.flush()
                    os.fsync(self.log_fp.fileno())
                    self.log_fp.close()
                except OSError:
                    pass
            self._cleanup_runtime()
            try:
                os.close(lock_fd)
            except OSError:
                pass


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Safe 1fps BMW MGU screen collector to USB with CPU/RAM circuit breaker")
    p.add_argument("--interval-sec", type=float, default=1.0, help="Capture interval in seconds (default: 1.0)")
    p.add_argument("--max-frames", type=int, default=0, help="Stop after N frames (0 = unlimited until stopped/unplugged)")
    p.add_argument("--usb-root", default=DEFAULT_USB_ROOT, help="MGU USB mount parent directory (default: /media)")
    p.add_argument("--usb-label", default=None, help="Optional specific USB volume label under /media/<label>")
    p.add_argument("--wait-usb-sec", type=float, default=30.0, help="Seconds to wait for USB mount at startup (default: 30)")
    p.add_argument("--output-dir", default=None, help="Override destination directory (for testing without USB)")
    p.add_argument("--grabber", default=DEFAULT_GRABBER, help="Path to winston-grabber binary")
    p.add_argument("--wayland-dir", default=DEFAULT_WAYLAND_DIR, help="XDG_RUNTIME_DIR for Wayland")
    p.add_argument("--screen", default=DEFAULT_SCREEN, help="Screen name to capture (default: center)")
    p.add_argument("--geometry", default=None, help="Optional WxH geometry override (default: native 1920x720)")
    p.add_argument("--runtime-dir", default=DEFAULT_RUNTIME_DIR, help="RAM tmpfs staging directory")
    p.add_argument("--proc-root", default="/proc", help="Path to procfs (default: /proc)")
    p.add_argument("--mounts-file", default="/proc/mounts", help="Path to mounts table (default: /proc/mounts)")

    # Safety / circuit-breaker thresholds
    p.add_argument("--max-self-rss-mb", type=float, default=60.0, help="Kill if collector+grabber RSS exceeds MiB (default: 60)")
    p.add_argument("--max-self-cpu-pct", type=float, default=15.0, help="Kill if collector+grabber CPU exceeds %% of 1 core (default: 15%% = 3.75%% total)")
    p.add_argument("--cpu-breach-limit", type=int, default=4, help="Consecutive watchdog checks above CPU limit before kill (default: 4 = 2.0s)")
    p.add_argument("--min-sys-avail-mb", type=float, default=350.0, help="Kill if head-unit MemAvailable drops below MiB (default: 350)")
    p.add_argument("--min-usb-free-mb", type=float, default=200.0, help="Stop cleanly if USB free space drops below MiB (default: 200)")
    p.add_argument("--grab-timeout-sec", type=float, default=3.0, help="Kill single grabber run if slower than seconds (default: 3.0)")
    p.add_argument("--max-consecutive-failures", type=int, default=3, help="Kill collector after N consecutive grab failures (default: 3)")
    p.add_argument("--watchdog-interval-sec", type=float, default=0.5, help="Watchdog poll period in seconds (default: 0.5)")
    p.add_argument("--rlimit-as-mb", type=float, default=256.0, help="Kernel RLIMIT_AS virtual memory hard cap in MiB (default: 256)")
    return p


def main() -> int:
    args = build_arg_parser().parse_args()
    collector = ScreenCollector(args)
    try:
        return collector.run()
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
