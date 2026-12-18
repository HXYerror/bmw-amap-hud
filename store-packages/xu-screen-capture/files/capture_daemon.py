#!/var/opt/mgu-python/current/bin/python3
"""
xu-screen-capture: Persistent BMW MGU 1fps USB Screen & Telemetry Daemon
========================================================================
Installed once via `mgu-store` into `/var/opt/xu-screen-capture/current/`.
Runs automatically at boot under systemd (`xu-screen-capture.service`) with
`MemoryLimit=256M`, `TasksMax=32`, `Nice=15`, `Slice=standard.slice`.

Key Reliability & Non-False-Positive Resource Guard Design:
1. Compatible with FAT32, exFAT (including FUSE/fuseblk), and NTFS USB sticks
   mounted under `/media/<LABEL>` (such as `/media/MUSIC`).
2. Writes 100% of screenshots (`frame_*.jpg`) and CPU/Memory telemetry
   (`metrics.csv`, `metrics.jsonl`, `collector.log`, `latest_status.json`)
   directly onto `/media/<LABEL>/bmw_captures/session_YYYYMMDD_HHMMSS/`.
3. Tuned Resource Guard (Zero False Positives on normal/burst workloads):
   - Private Heap Memory (`RssAnon` from `/proc/<pid>/status`, excluding read-only
     shared libraries and Linux USB page cache): > 150 MiB for 3 consecutive checks -> stop.
   - Sliding-Window CPU (5s window): > 60% of 1 core (15% of 4-core Atom) for 3
     consecutive 5s windows (15s sustained runaway loop) -> stop.
   - System `MemAvailable`: < 200 MiB -> gracefully pauses capture until >= 260 MiB;
     < 100 MiB -> stops service to free all memory.
   - Transient `winston-grabber` failures (e.g. screen blanking during boot/shutdown):
     backs off cleanly for 3s and retries — never permanently bricks the service!
   - Hung `winston-grabber` > 8.0s (tolerates exFAT USB flash GC stalls): cleans up
     child process group (`SIGKILL`) so no zombie/orphan ever accumulates.
"""

from __future__ import annotations

import argparse
import collections
import datetime as dt
import grp
import json
import os
import select
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple


VERSION = "0.1.4"
DEFAULT_GRABBER = "/usr/bin/winston-grabber"
DEFAULT_WAYLAND_DIR = "/run/wayland"
DEFAULT_SCREEN = "center"
DEFAULT_USB_ROOT = "/media"
DEFAULT_STATE_FILE = "/var/opt/xu-screen-capture/state/config.json"
DEFAULT_SOCK_DIR = "/dev/shm/xu-screen-capture"
DEFAULT_SOCK_GROUP = "tm_oap_app"
DEFAULT_HUD_SHARED_JPG = "/dev/shm/xu-amap-hud/latest.jpg"


def read_boot_uptime_sec(proc_root: str = "/proc") -> float:
    try:
        raw = (Path(proc_root) / "uptime").read_text(encoding="ascii", errors="ignore").split()
        if raw:
            return float(raw[0])
    except (OSError, ValueError):
        pass
    return 999.0

VIRTUAL_FSTYPES = {
    "proc",
    "sysfs",
    "tmpfs",
    "devtmpfs",
    "devpts",
    "cgroup",
    "cgroup2",
    "pstore",
    "securityfs",
    "debugfs",
    "tracefs",
    "configfs",
    "mqueue",
    "hugetlbfs",
    "autofs",
    "overlay",
    "squashfs",
}


def unescape_proc_mount(path_str: str) -> str:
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
) -> Optional[Tuple[Path, str, str]]:
    """
    Find a mounted USB volume directly under `/media/<label>`.
    Supports kernel `vfat`/`exfat` as well as FUSE `fuseblk`/`fuse.exfat` mounts.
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
        _dev, raw_mp, fstype, opts = parts[0], parts[1], parts[2], parts[3]
        if fstype in VIRTUAL_FSTYPES:
            continue
        mp_str = unescape_proc_mount(raw_mp)
        if os.path.dirname(mp_str) != root_norm:
            continue
        mp = Path(mp_str)
        if mp.is_dir():
            candidates.append((mp, fstype, opts))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0].name)
    return candidates[0]


def ensure_usb_writable(mp: Path, opts: str, allow_remount: bool = True) -> bool:
    probe = mp / ".xu_capture_probe"
    if "ro" not in set(opts.split(",")):
        try:
            probe.write_bytes(b"ok")
            probe.unlink()
            return True
        except OSError:
            pass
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
        self._prev_sys_total = 0
        self._prev_sys_idle = 0

    def read_meminfo(self) -> Dict[str, float]:
        res = {"mem_total_mb": 0.0, "mem_avail_mb": 0.0, "mem_free_mb": 0.0}
        try:
            text = (self.proc / "meminfo").read_text(encoding="ascii", errors="ignore")
        except OSError:
            return res
        avail_kb: Optional[int] = None
        free_kb = 0
        cached_kb = 0
        total_kb = 0
        for line in text.splitlines():
            if line.startswith("MemTotal:"):
                total_kb = int(line.split()[1])
            elif line.startswith("MemAvailable:"):
                avail_kb = int(line.split()[1])
            elif line.startswith("MemFree:"):
                free_kb = int(line.split()[1])
            elif line.startswith("Cached:"):
                cached_kb = int(line.split()[1])
        if avail_kb is None:
            avail_kb = free_kb + cached_kb
        res["mem_total_mb"] = round(total_kb / 1024.0, 1)
        res["mem_avail_mb"] = round(avail_kb / 1024.0, 1)
        res["mem_free_mb"] = round(free_kb / 1024.0, 1)
        return res

    def read_system_cpu_and_load(self) -> Tuple[float, str]:
        sys_cpu_pct = 0.0
        load_str = "0.00 0.00 0.00"
        try:
            stat_line = (self.proc / "stat").read_text(encoding="ascii", errors="ignore").splitlines()[0]
            if stat_line.startswith("cpu "):
                nums = [int(x) for x in stat_line.split()[1:9]]
                idle = nums[3] + (nums[4] if len(nums) > 4 else 0)
                total = sum(nums)
                dt_total = total - self._prev_sys_total
                dt_idle = idle - self._prev_sys_idle
                if self._prev_sys_total > 0 and dt_total > 0:
                    sys_cpu_pct = round(max(0.0, (1.0 - dt_idle / float(dt_total)) * 100.0), 1)
                self._prev_sys_total = total
                self._prev_sys_idle = idle
        except (OSError, IndexError, ValueError):
            pass

        try:
            parts = (self.proc / "loadavg").read_text(encoding="ascii", errors="ignore").split()
            if len(parts) >= 3:
                load_str = f"{parts[0]} {parts[1]} {parts[2]}"
        except OSError:
            pass
        return sys_cpu_pct, load_str

    def read_pid_private_rss_mb(self, pid: int, fallback_rss_mb: float) -> float:
        """
        Read `RssAnon` from `/proc/<pid>/status` (true private heap memory in MiB,
        unaffected by shared libraries or static binary text mappings).
        Falls back to `VmRSS` only if `/proc/<pid>/status` has no `RssAnon` (e.g. older kernel or test fixture).
        """
        status_path = self.proc / str(pid) / "status"
        try:
            text = status_path.read_text(encoding="ascii", errors="ignore")
            for line in text.splitlines():
                if line.startswith("RssAnon:"):
                    return int(line.split()[1]) / 1024.0
            for line in text.splitlines():
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) / 1024.0
        except (OSError, ValueError, IndexError):
            pass
        return fallback_rss_mb

    def read_pid_stat(self, pid: int, include_reaped: bool = True) -> Optional[Tuple[float, float, float]]:
        """Return `(cpu_sec, total_rss_mb, private_anon_mb)`."""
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
        cutime = int(fields[13]) if include_reaped else 0
        cstime = int(fields[14]) if include_reaped else 0
        rss_pages = int(fields[21])
        cpu_sec = (utime + stime + cutime + cstime) / float(self.clk_tck)
        rss_mb = (rss_pages * self.page_size) / (1024.0 * 1024.0)
        anon_mb = self.read_pid_private_rss_mb(pid, rss_mb)
        return cpu_sec, rss_mb, anon_mb


class CaptureDaemon:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.proc_metrics = ProcMetrics(args.proc_root)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.wake_event = threading.Event()

        self.active_child: Optional[subprocess.Popen] = None
        self.child_started_mono: float = 0.0

        self.config = self._load_config()

        self.status: Dict[str, Any] = {
            "ev": "status",
            "version": VERSION,
            "enabled": bool(self.config.get("enabled", True)),
            "interval_sec": float(self.config.get("interval_sec", args.interval_sec)),
            "state": "waiting_usb",
            "usb_label": "",
            "usb_free_mb": 0.0,
            "session_dir": "",
            "frames_saved": 0,
            "frames_failed": 0,
            "last_grab_ms": 0.0,
            "last_size_kb": 0.0,
            "self_rss_mb": 0.0,
            "tree_rss_mb": 0.0,
            "tree_anon_mb": 0.0,
            "self_cpu_pct": 0.0,
            "sys_cpu_pct": 0.0,
            "sys_loadavg": "0.00 0.00 0.00",
            "sys_mem_avail_mb": 0.0,
            "sys_mem_free_mb": 0.0,
            "sys_mem_total_mb": 0.0,
            "low_mem_paused": False,
            "trip_reason": None,
        }

        self._session_path: Optional[Path] = None
        self._csv_fp = None
        self._jsonl_fp = None
        self._log_fp = None
        self._clients: List[socket.socket] = []
        self._clients_lock = threading.Lock()

    def _load_config(self) -> Dict[str, Any]:
        default = {"enabled": True, "interval_sec": self.args.interval_sec}
        p = Path(self.args.state_file)
        try:
            if p.is_file():
                loaded = json.loads(p.read_text(encoding="utf-8"))
                if isinstance(loaded, dict):
                    default.update(loaded)
        except Exception:
            pass
        return default

    def _save_config(self) -> None:
        p = Path(self.args.state_file)
        try:
            p.parent.mkdir(parents=True, exist_ok=True)
            tmp = p.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.config, indent=2) + "\n", encoding="utf-8")
            tmp.replace(p)
        except OSError:
            pass

    def _usb_log(self, msg: str) -> None:
        ts = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        line = f"[{ts}] {msg}"
        print(line, flush=True)
        if self._log_fp is not None:
            try:
                self._log_fp.write(line + "\n")
                self._log_fp.flush()
                os.fsync(self._log_fp.fileno())
            except OSError:
                pass

    def _close_session_files(self) -> None:
        for attr in ("_csv_fp", "_jsonl_fp", "_log_fp"):
            fp = getattr(self, attr, None)
            setattr(self, attr, None)
            if fp is not None:
                try:
                    fp.flush()
                    os.fsync(fp.fileno())
                    fp.close()
                except OSError:
                    pass
        self._session_path = None

    def _open_session_on_usb(self, usb_mount: Path, fstype: str) -> Path:
        self._close_session_files()
        ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        sdir = usb_mount / "bmw_captures" / f"session_{ts}"
        sdir.mkdir(parents=True, exist_ok=True)
        self._session_path = sdir
        self._log_fp = open(sdir / "collector.log", "a", encoding="utf-8")
        self._jsonl_fp = open(sdir / "metrics.jsonl", "a", encoding="utf-8")
        csv_path = sdir / "metrics.csv"
        write_header = not csv_path.exists()
        self._csv_fp = open(csv_path, "a", encoding="utf-8")
        if write_header:
            self._csv_fp.write(
                "timestamp,frame_idx,filename,jpeg_bytes,grab_ms,"
                "tree_anon_mb,tree_rss_mb,self_cpu_pct,sys_cpu_pct,loadavg,"
                "sys_mem_avail_mb,sys_mem_free_mb,usb_free_mb,status\n"
            )
            self._csv_fp.flush()
        try:
            (usb_mount / "bmw_captures" / "LATEST_SESSION.txt").write_text(f"{sdir.name}\n", encoding="utf-8")
        except OSError:
            pass
        self._usb_log(
            f"Opened USB session {sdir} (fs={fstype}) | safety limits: "
            f"AnonHeap<={self.args.max_self_anon_mb}MB, 5sAvgCPU<={self.args.max_self_cpu_pct}%(1-core), "
            f"PauseMem<{self.args.pause_sys_avail_mb}MB, HardStopMem<{self.args.min_sys_avail_mb}MB"
        )
        return sdir

    def _record_usb_telemetry(self, frame_idx: int, filename: str, jpeg_bytes: int, grab_ms: float, note: str) -> None:
        now_iso = dt.datetime.now().isoformat(timespec="milliseconds")
        with self.lock:
            snap = dict(self.status)
        row_obj = {
            "ts": now_iso,
            "frame_idx": frame_idx,
            "file": filename,
            "jpeg_bytes": jpeg_bytes,
            "grab_ms": round(grab_ms, 1),
            "tree_anon_mb": snap["tree_anon_mb"],
            "tree_rss_mb": snap["tree_rss_mb"],
            "self_rss_mb": snap["self_rss_mb"],
            "self_cpu_pct": snap["self_cpu_pct"],
            "sys_cpu_pct": snap["sys_cpu_pct"],
            "sys_loadavg": snap["sys_loadavg"],
            "sys_mem_avail_mb": snap["sys_mem_avail_mb"],
            "sys_mem_free_mb": snap["sys_mem_free_mb"],
            "usb_free_mb": snap["usb_free_mb"],
            "note": note,
        }
        if self._jsonl_fp is not None:
            try:
                self._jsonl_fp.write(json.dumps(row_obj, ensure_ascii=False) + "\n")
                self._jsonl_fp.flush()
                if frame_idx <= 2 or frame_idx % 10 == 0 or note != "ok":
                    os.fsync(self._jsonl_fp.fileno())
            except OSError:
                pass
        if self._csv_fp is not None:
            try:
                self._csv_fp.write(
                    f"{now_iso},{frame_idx},{filename},{jpeg_bytes},{grab_ms:.1f},"
                    f"{snap['tree_anon_mb']},{snap['tree_rss_mb']},{snap['self_cpu_pct']},"
                    f"{snap['sys_cpu_pct']},\"{snap['sys_loadavg']}\","
                    f"{snap['sys_mem_avail_mb']},{snap['sys_mem_free_mb']},{snap['usb_free_mb']},{note}\n"
                )
                self._csv_fp.flush()
                if frame_idx <= 2 or frame_idx % 10 == 0 or note != "ok":
                    os.fsync(self._csv_fp.fileno())
            except OSError:
                pass
        if self._session_path is not None and (frame_idx <= 1 or frame_idx % 5 == 0 or note != "ok"):
            try:
                tmp = self._session_path / "latest_status.json.tmp"
                tmp.write_text(json.dumps(snap, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                os.replace(tmp, self._session_path / "latest_status.json")
            except OSError:
                pass

    def kill_active_child(self) -> None:
        with self.lock:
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
        with self.lock:
            if self.status["trip_reason"] is not None:
                os._exit(99)
            self.status["state"] = "tripped"
            self.status["trip_reason"] = reason
            snap = dict(self.status)

        self.stop_event.set()
        self.kill_active_child()
        self._usb_log(f"!!! RESOURCE GUARD STOPPED COLLECTOR: {reason} !!!")

        if self._session_path is not None:
            try:
                (self._session_path / "GUARD_STOP_REASON.txt").write_text(
                    f"Time: {dt.datetime.now().isoformat()}\nReason: {reason}\nSnapshot:\n{json.dumps(snap, indent=2)}\n",
                    encoding="utf-8",
                )
            except OSError:
                pass
        self._record_usb_telemetry(-1, "", 0, 0.0, f"GUARD_STOP:{reason}")
        self._broadcast_status()
        self._close_session_files()
        os._exit(99)

    def _broadcast_status(self) -> None:
        with self.lock:
            line = (json.dumps(self.status, ensure_ascii=False) + "\n").encode("utf-8")
        dead: List[socket.socket] = []
        with self._clients_lock:
            for c in self._clients:
                try:
                    c.sendall(line)
                except OSError:
                    dead.append(c)
            for d in dead:
                self._clients.remove(d)
                try:
                    d.close()
                except OSError:
                    pass

    def _handle_client_cmd(self, cmd_obj: Dict[str, Any]) -> None:
        cmd = cmd_obj.get("cmd")
        if cmd == "set_enabled":
            en = bool(cmd_obj.get("enabled", True))
            with self.lock:
                self.config["enabled"] = en
                self.status["enabled"] = en
                if not en:
                    self.status["state"] = "disabled"
            self._save_config()
            self.wake_event.set()
            self._broadcast_status()
        elif cmd == "toggle":
            with self.lock:
                en = not bool(self.status["enabled"])
                self.config["enabled"] = en
                self.status["enabled"] = en
                if not en:
                    self.status["state"] = "disabled"
            self._save_config()
            self.wake_event.set()
            self._broadcast_status()
        elif cmd == "set_interval":
            val = float(cmd_obj.get("interval_sec", 1.0))
            if val in (0.5, 1.0, 2.0, 5.0):
                with self.lock:
                    self.config["interval_sec"] = val
                    self.status["interval_sec"] = val
                self._save_config()
                self.wake_event.set()
                self._broadcast_status()
        elif cmd == "status":
            self._broadcast_status()

    def _socket_server_loop(self) -> None:
        sock_dir = Path(self.args.sock_dir)
        try:
            sock_dir.mkdir(parents=True, exist_ok=True)
            try:
                gid = grp.getgrnam(self.args.sock_group).gr_gid
                os.chown(str(sock_dir), 0, gid)
                os.chmod(str(sock_dir), 0o2770)
            except KeyError:
                gid = -1
                os.chmod(str(sock_dir), 0o755)
        except OSError:
            return

        sock_path = sock_dir / "ctl.sock"
        try:
            sock_path.unlink()
        except OSError:
            pass

        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            srv.bind(str(sock_path))
            if gid >= 0:
                os.chown(str(sock_path), 0, gid)
                os.chmod(str(sock_path), 0o660)
            else:
                os.chmod(str(sock_path), 0o666)
            srv.listen(8)
            srv.setblocking(False)
        except OSError as exc:
            print(f"Socket bind failed: {exc}", flush=True)
            return

        buffers: Dict[socket.socket, bytes] = {}
        try:
            while not self.stop_event.is_set():
                with self._clients_lock:
                    rlist = [srv] + list(self._clients)
                try:
                    readable, _, _ = select.select(rlist, [], [], 0.5)
                except (OSError, ValueError):
                    continue
                for s in readable:
                    if s is srv:
                        try:
                            conn, _ = srv.accept()
                            conn.setblocking(False)
                            with self._clients_lock:
                                self._clients.append(conn)
                            buffers[conn] = b""
                            with self.lock:
                                init_line = (json.dumps(self.status, ensure_ascii=False) + "\n").encode("utf-8")
                            conn.sendall(init_line)
                        except OSError:
                            pass
                    else:
                        try:
                            chunk = s.recv(4096)
                        except BlockingIOError:
                            continue
                        except OSError:
                            chunk = b""
                        if not chunk:
                            with self._clients_lock:
                                if s in self._clients:
                                    self._clients.remove(s)
                            buffers.pop(s, None)
                            try:
                                s.close()
                            except OSError:
                                pass
                            continue
                        buf = buffers.get(s, b"") + chunk
                        while b"\n" in buf:
                            raw_line, buf = buf.split(b"\n", 1)
                            raw_line = raw_line.strip()
                            if raw_line:
                                try:
                                    self._handle_client_cmd(json.loads(raw_line.decode("utf-8", errors="ignore")))
                                except Exception:
                                    pass
                        buffers[s] = buf[:8192]
        finally:
            try:
                srv.close()
                sock_path.unlink()
            except OSError:
                pass

    # ---- Non-False-Positive Watchdog Thread ----
    def _watchdog_loop(self) -> None:
        my_pid = os.getpid()
        init_stat = self.proc_metrics.read_pid_stat(my_pid, include_reaped=True)
        start_mono = time.monotonic()
        init_cpu = init_stat[0] if init_stat else 0.0

        # Sliding history of `(monotonic_ts, cumulative_cpu_sec)` for smooth 5s CPU averaging
        cpu_history: Deque[Tuple[float, float]] = collections.deque(maxlen=32)
        cpu_history.append((start_mono, init_cpu))

        rss_breach_streak = 0
        cpu_breach_streak = 0
        last_cpu_window_eval = start_mono

        self.proc_metrics.read_system_cpu_and_load()

        while not self.stop_event.wait(self.args.watchdog_interval_sec):
            now = time.monotonic()

            # 1. If a child grabber is stuck way past `grab_timeout_sec + 4s`, force-kill just the child
            #    (and only trip the whole service if the child refuses to die even after SIGKILL).
            with self.lock:
                if self.active_child is not None and self.active_child.poll() is None:
                    live_child_pid: Optional[int] = self.active_child.pid
                    child_age = now - self.child_started_mono
                else:
                    live_child_pid = None
                    child_age = 0.0

            if live_child_pid is not None and child_age > self.args.grab_timeout_sec + 4.0:
                self.kill_active_child()
                if child_age > self.args.grab_timeout_sec + 10.0:
                    self.trip_breaker(
                        f"Child grabber PID {live_child_pid} unkillable for {child_age:.1f}s"
                    )
                    return

            self_stat = self.proc_metrics.read_pid_stat(my_pid, include_reaped=True)
            sys_cpu_pct, load_str = self.proc_metrics.read_system_cpu_and_load()
            mem = self.proc_metrics.read_meminfo()

            if self_stat is not None:
                cum_cpu_sec, self_rss_mb, self_anon_mb = self_stat
                child_cpu = 0.0
                child_rss = 0.0
                child_anon = 0.0
                if live_child_pid is not None:
                    cstat = self.proc_metrics.read_pid_stat(live_child_pid, include_reaped=False)
                    if cstat is not None:
                        child_cpu, child_rss, child_anon = cstat

                total_cpu_sec = cum_cpu_sec + child_cpu
                cpu_history.append((now, total_cpu_sec))

                # Compute average CPU over `cpu_window_sec` (default 5.0s)
                while len(cpu_history) > 2 and (now - cpu_history[0][0]) > self.args.cpu_window_sec:
                    cpu_history.popleft()
                oldest_t, oldest_cpu = cpu_history[0]
                span = max(now - oldest_t, 0.2)
                avg_cpu_pct = (max(0.0, total_cpu_sec - oldest_cpu) / span) * 100.0

                tree_rss_mb = self_rss_mb + child_rss
                tree_anon_mb = self_anon_mb + child_anon

                with self.lock:
                    self.status["self_rss_mb"] = round(self_rss_mb, 1)
                    self.status["tree_rss_mb"] = round(tree_rss_mb, 1)
                    self.status["tree_anon_mb"] = round(tree_anon_mb, 1)
                    self.status["self_cpu_pct"] = round(avg_cpu_pct, 1)
                    self.status["sys_cpu_pct"] = sys_cpu_pct
                    self.status["sys_loadavg"] = load_str
                    self.status["sys_mem_avail_mb"] = mem["mem_avail_mb"]
                    self.status["sys_mem_free_mb"] = mem["mem_free_mb"]
                    self.status["sys_mem_total_mb"] = mem["mem_total_mb"]

                # Private heap memory check (requires `rss_breach_limit` consecutive checks, default 3)
                if tree_anon_mb > self.args.max_self_anon_mb:
                    rss_breach_streak += 1
                    if rss_breach_streak >= self.args.rss_breach_limit:
                        self.trip_breaker(
                            f"Private heap (RssAnon) {tree_anon_mb:.1f} MiB > {self.args.max_self_anon_mb:.1f} MiB"
                        )
                        return
                else:
                    rss_breach_streak = 0

                # Sustained CPU check evaluated once per window (e.g. 3 consecutive windows -> sustained runaway)
                if (now - last_cpu_window_eval) >= self.args.cpu_eval_step_sec:
                    last_cpu_window_eval = now
                    if span >= self.args.cpu_window_sec * 0.8 and avg_cpu_pct > self.args.max_self_cpu_pct:
                        cpu_breach_streak += 1
                        if cpu_breach_streak >= self.args.cpu_breach_limit:
                            self.trip_breaker(
                                f"Sustained CPU {avg_cpu_pct:.1f}% (1-core) > {self.args.max_self_cpu_pct:.1f}% "
                                f"for {cpu_breach_streak} windows"
                            )
                            return
                    else:
                        cpu_breach_streak = 0

            # Two-stage system memory guard:
            # Stage 1 (`< pause_sys_avail_mb`, default 200MB): gracefully pause capturing until >= 260MB
            # Stage 2 (`< min_sys_avail_mb`, default 100MB): hard stop daemon to free everything
            avail = mem["mem_avail_mb"]
            if avail > 0:
                if avail < self.args.min_sys_avail_mb:
                    self.trip_breaker(
                        f"Head-unit MemAvailable critically low ({avail:.1f} MiB < {self.args.min_sys_avail_mb:.1f} MiB)"
                    )
                    return
                with self.lock:
                    if avail < self.args.pause_sys_avail_mb:
                        self.status["low_mem_paused"] = True
                    elif self.status["low_mem_paused"] and avail >= self.args.pause_sys_avail_mb + 60.0:
                        self.status["low_mem_paused"] = False

    def _capture_frame_directly_to_usb(self, session_dir: Path, dst_file: Path) -> Tuple[bool, int, str]:
        usb_stage = session_dir / "_capturing_tmp.jpg"
        try:
            usb_stage.unlink()
        except OSError:
            pass

        def _write_usb_atomic_fsync(payload: bytes) -> None:
            with usb_stage.open("wb") as fp:
                fp.write(payload)
                fp.flush()
                os.fsync(fp.fileno())
            os.replace(usb_stage, dst_file)

        # Fast-path #1 (ZERO `winston-grabber` contention!):
        # If `xu-amap-hud-daemon` has published a fresh JPEG in `/dev/shm/xu-amap-hud/latest.jpg` within the last 3.5s,
        # copy it directly from RAM to USB without touching Wayland/`winston` at all!
        hud_jpg = Path(self.args.hud_shared_jpg)
        try:
            if hud_jpg.is_file():
                st_hud = hud_jpg.stat()
                age = time.time() - st_hud.st_mtime
                if -2.0 <= age <= 3.5 and st_hud.st_size >= 1024:
                    data = hud_jpg.read_bytes()
                    if len(data) >= 1024 and data[:2] == b"\xff\xd8":
                        _write_usb_atomic_fsync(data)
                        return True, len(data), "ok"
        except OSError:
            pass

        # Fallback #2 (ONLY when `xu-amap-hud` is stopped/disabled):
        # Stage in `self.args.sock_dir` (`/dev/shm/xu-screen-capture` RAM tmpfs on MGU) FIRST so `winston-grabber`
        # NEVER blocks on slow exFAT USB flash GC!
        shm_dir = Path(self.args.sock_dir)
        try:
            shm_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            shm_dir = session_dir
        shm_stage = shm_dir / "_capturing_tmp.jpg"
        try:
            shm_stage.unlink()
        except OSError:
            pass

        cmd = [self.args.grabber]
        if self.args.screen:
            cmd.extend(["-s", self.args.screen])
        cmd.append(str(shm_stage))

        env = os.environ.copy()
        env["XDG_RUNTIME_DIR"] = self.args.wayland_dir

        with self.lock:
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
            try:
                shm_stage.unlink()
            except OSError:
                pass
            return False, 0, f"timeout after {self.args.grab_timeout_sec}s"
        finally:
            with self.lock:
                self.active_child = None

        if proc.returncode != 0:
            err = (stderr_bytes or b"").decode("utf-8", errors="replace").strip().splitlines()
            short_err = err[-1] if err else f"exit {proc.returncode}"
            try:
                shm_stage.unlink()
            except OSError:
                pass
            return False, 0, short_err

        try:
            st = shm_stage.stat()
        except OSError:
            return False, 0, "shm_stage missing"

        if st.st_size < 1024:
            try:
                shm_stage.unlink()
            except OSError:
                pass
            return False, st.st_size, f"tiny/corrupt frame ({st.st_size}B)"

        try:
            data = shm_stage.read_bytes()
            shm_stage.unlink()
            _write_usb_atomic_fsync(data)
        except OSError as exc:
            return False, 0, f"USB write error: {exc}"

        return True, st.st_size, "ok"

    def run(self) -> int:
        try:
            os.nice(15)
        except OSError:
            pass

        def _handle_sig(signum: int, _frame) -> None:
            self._usb_log(f"Received signal {signum}, closing USB files cleanly ...")
            self.stop_event.set()
            self.wake_event.set()
            self.kill_active_child()

        signal.signal(signal.SIGINT, _handle_sig)
        signal.signal(signal.SIGTERM, _handle_sig)
        signal.signal(signal.SIGHUP, _handle_sig)

        wd = threading.Thread(target=self._watchdog_loop, name="safety-watchdog", daemon=True)
        wd.start()

        sock_thread = threading.Thread(target=self._socket_server_loop, name="ctl-socket", daemon=True)
        sock_thread.start()

        current_mount: Optional[Path] = None
        consecutive_failures = 0
        frame_idx = 0
        next_tick = time.monotonic()

        try:
            while not self.stop_event.is_set():
                if 0 < self.args.max_frames <= frame_idx:
                    self._usb_log(f"Reached --max-frames={self.args.max_frames}, exiting.")
                    break

                with self.lock:
                    enabled = bool(self.status["enabled"])
                    interval_sec = float(self.status["interval_sec"])
                    low_mem_paused = bool(self.status["low_mem_paused"])

                if not enabled:
                    if self._session_path is not None:
                        self._usb_log("Capture paused by user from iDrive app.")
                        self._close_session_files()
                        current_mount = None
                    with self.lock:
                        self.status["state"] = "disabled"
                        self.status["session_dir"] = ""
                    self._broadcast_status()
                    self.wake_event.wait(2.0)
                    self.wake_event.clear()
                    next_tick = time.monotonic()
                    continue

                if low_mem_paused:
                    with self.lock:
                        self.status["state"] = "paused_low_mem"
                    self._broadcast_status()
                    self.wake_event.wait(3.0)
                    self.wake_event.clear()
                    next_tick = time.monotonic()
                    continue

                if read_boot_uptime_sec(self.args.proc_root) < 38.0:
                    with self.lock:
                        self.status["state"] = "waiting_display"
                    self._broadcast_status()
                    self.wake_event.wait(3.0)
                    self.wake_event.clear()
                    next_tick = time.monotonic()
                    continue

                found = find_usb_mount(usb_root=self.args.usb_root, mounts_file=self.args.mounts_file)
                if found is None:
                    if self._session_path is not None:
                        self._close_session_files()
                    current_mount = None
                    with self.lock:
                        self.status["state"] = "waiting_usb"
                        self.status["usb_label"] = ""
                        self.status["usb_free_mb"] = 0.0
                        self.status["session_dir"] = ""
                    self._broadcast_status()
                    self.wake_event.wait(2.0)
                    self.wake_event.clear()
                    next_tick = time.monotonic()
                    continue

                mp, fstype, opts = found
                if (mp / "STOP_CAPTURE").exists() or (mp / "STOP_CAPTURE.txt").exists():
                    if self._session_path is not None:
                        self._usb_log("Found STOP_CAPTURE marker on USB stick, pausing.")
                        self._close_session_files()
                        current_mount = None
                    with self.lock:
                        self.status["state"] = "paused_marker"
                        self.status["usb_label"] = mp.name
                    self._broadcast_status()
                    self.wake_event.wait(3.0)
                    self.wake_event.clear()
                    next_tick = time.monotonic()
                    continue

                if self._session_path is None or current_mount != mp or not self._session_path.exists():
                    if not ensure_usb_writable(mp, opts):
                        with self.lock:
                            self.status["state"] = "waiting_usb"
                            self.status["usb_label"] = f"{mp.name} (read-only)"
                        self._broadcast_status()
                        self.wake_event.wait(3.0)
                        self.wake_event.clear()
                        continue
                    sdir = self._open_session_on_usb(mp, fstype)
                    current_mount = mp
                    frame_idx = 0
                    consecutive_failures = 0
                    with self.lock:
                        self.status["state"] = "capturing"
                        self.status["usb_label"] = mp.name
                        self.status["session_dir"] = str(sdir)
                        self.status["frames_saved"] = 0
                        self.status["frames_failed"] = 0
                    next_tick = time.monotonic()

                try:
                    usage = shutil.disk_usage(self._session_path)
                    free_mb = round(usage.free / (1024.0 * 1024.0), 1)
                except OSError:
                    self._close_session_files()
                    current_mount = None
                    continue

                with self.lock:
                    self.status["usb_free_mb"] = free_mb

                if free_mb < self.args.min_usb_free_mb:
                    self._usb_log(f"USB free space {free_mb} MiB < {self.args.min_usb_free_mb} MiB floor; pausing.")
                    with self.lock:
                        self.status["state"] = "usb_full"
                    self._broadcast_status()
                    self.wake_event.wait(5.0)
                    self.wake_event.clear()
                    continue

                with self.lock:
                    self.status["state"] = "capturing"

                ts_name = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
                fname = f"frame_{frame_idx:06d}_{ts_name}.jpg"
                dst_file = self._session_path / fname

                t0 = time.monotonic()
                ok, nbytes, detail = self._capture_frame_directly_to_usb(self._session_path, dst_file)
                grab_ms = (time.monotonic() - t0) * 1000.0

                if ok:
                    frame_idx += 1
                    consecutive_failures = 0
                    with self.lock:
                        self.status["frames_saved"] = frame_idx
                        self.status["last_grab_ms"] = round(grab_ms, 1)
                        self.status["last_size_kb"] = round(nbytes / 1024.0, 1)
                    self._record_usb_telemetry(frame_idx, fname, nbytes, grab_ms, "ok")
                else:
                    consecutive_failures += 1
                    with self.lock:
                        self.status["frames_failed"] = int(self.status["frames_failed"]) + 1
                    if consecutive_failures <= 3 or consecutive_failures % 10 == 0:
                        self._usb_log(f"Capture transient error (#{consecutive_failures}): {detail}")
                        self._record_usb_telemetry(frame_idx, fname, 0, grab_ms, f"err:{detail}")

                    if find_usb_mount(usb_root=self.args.usb_root, mounts_file=self.args.mounts_file) is None:
                        self._close_session_files()
                        current_mount = None
                        consecutive_failures = 0
                        continue

                    # If screen is temporarily off / Wayland busy, back off gently instead of self-bricking!
                    if consecutive_failures >= 3:
                        with self.lock:
                            self.status["state"] = "waiting_display"
                        self._broadcast_status()
                        self.wake_event.wait(3.0)
                        self.wake_event.clear()
                        next_tick = time.monotonic()
                        continue

                self._broadcast_status()

                next_tick += interval_sec
                sleep_sec = next_tick - time.monotonic()
                if sleep_sec < 0:
                    next_tick = time.monotonic()
                    sleep_sec = 0.05
                self.wake_event.wait(sleep_sec)
                self.wake_event.clear()

            return 0
        finally:
            self.kill_active_child()
            self._close_session_files()


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Persistent BMW MGU 1fps USB screen & telemetry daemon")
    p.add_argument("--interval-sec", type=float, default=1.0)
    p.add_argument("--max-frames", type=int, default=0)
    p.add_argument("--usb-root", default=DEFAULT_USB_ROOT)
    p.add_argument("--mounts-file", default="/proc/mounts")
    p.add_argument("--proc-root", default="/proc")
    p.add_argument("--state-file", default=DEFAULT_STATE_FILE)
    p.add_argument("--sock-dir", default=DEFAULT_SOCK_DIR)
    p.add_argument("--sock-group", default=DEFAULT_SOCK_GROUP)
    p.add_argument("--grabber", default=DEFAULT_GRABBER)
    p.add_argument("--hud-shared-jpg", default=DEFAULT_HUD_SHARED_JPG)
    p.add_argument("--wayland-dir", default=DEFAULT_WAYLAND_DIR)
    p.add_argument("--screen", default=DEFAULT_SCREEN)

    # Tuned non-false-positive safety thresholds
    p.add_argument("--max-self-anon-mb", type=float, default=150.0, help="Max private RssAnon MiB (default: 150)")
    p.add_argument("--rss-breach-limit", type=int, default=3, help="Consecutive checks above RssAnon limit (default: 3)")
    p.add_argument("--max-self-cpu-pct", type=float, default=60.0, help="Max 5s-avg single-core CPU %% (default: 60%% = 15%% total)")
    p.add_argument("--cpu-window-sec", type=float, default=5.0, help="Sliding window seconds for CPU average (default: 5.0)")
    p.add_argument("--cpu-eval-step-sec", type=float, default=5.0, help="Seconds between CPU breach evaluations (default: 5.0)")
    p.add_argument("--cpu-breach-limit", type=int, default=3, help="Consecutive CPU windows above limit (default: 3 = 15s)")
    p.add_argument("--pause-sys-avail-mb", type=float, default=200.0, help="Pause capture when MemAvailable < MiB (default: 200)")
    p.add_argument("--min-sys-avail-mb", type=float, default=100.0, help="Hard-stop daemon when MemAvailable < MiB (default: 100)")
    p.add_argument("--min-usb-free-mb", type=float, default=200.0, help="Pause when USB free space < MiB (default: 200)")
    p.add_argument("--grab-timeout-sec", type=float, default=2.0, help="Single grab timeout seconds (default: 2.0)")
    p.add_argument("--watchdog-interval-sec", type=float, default=0.5, help="Watchdog poll period seconds (default: 0.5)")
    return p


def main() -> int:
    args = build_arg_parser().parse_args()
    daemon = CaptureDaemon(args)
    return daemon.run()


if __name__ == "__main__":
    sys.exit(main())
