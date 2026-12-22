#!/usr/bin/env python3
"""Local HTTP preview server for Amap CarPlay -> 800x480 BMW HUD replay bench."""
import http.server
import os
import socketserver
import urllib.parse
from pathlib import Path

BENCH_DIR = Path(__file__).resolve().parent
DATASET_DIR = Path(os.environ.get("AMAP_DATASET_DIR", BENCH_DIR.parent.parent / "dataset"))
PORT = int(os.environ.get("AMAP_BENCH_PORT", "8765"))


def discover_sessions(dataset_dir: Path) -> dict[str, str]:
    """Map s1..sN to local dataset/session_* directories sorted chronologically (or via AMAP_SESSIONS_JSON)."""
    override = os.environ.get("AMAP_SESSIONS_JSON")
    if override and os.path.isfile(override):
        import json
        return json.load(open(override, encoding="utf-8"))

    if not dataset_dir.is_dir():
        return {}

    # Preserve standard chronological/bench ordering when local session_* directories exist
    suffix_map = {
        "s1": "082838",
        "s2": "011314",
        "s3": "094036",
        "s4": "012525",
        "s5": "094106",
        "s6": "102747",
        "s7": "094737",
        "s8": "011456",
        "s9": "104112",
        "s10": "20261221_000500",
        "s11": "20261221_090804",
        "s12": "20261221_120242",
        "s13": "20261222_012518",
    }
    all_dirs = sorted(d for d in dataset_dir.iterdir() if d.is_dir() and d.name.startswith("session_"))
    resolved: dict[str, str] = {}
    for key, suf in suffix_map.items():
        for d in all_dirs:
            if d.name.endswith(suf):
                resolved[key] = str(d)
                break
    for idx, d in enumerate(all_dirs, 1):
        resolved.setdefault(f"s{idx}", str(d))
    return resolved


SESSIONS = discover_sessions(DATASET_DIR)


class Handler(http.server.SimpleHTTPRequestHandler):
    def translate_path(self, path: str) -> str:
        clean = urllib.parse.unquote(path.split("?", 1)[0])
        for key, sdir in SESSIONS.items():
            prefix = f"/frames_{key}/"
            if clean.startswith(prefix):
                fname = os.path.basename(clean[len(prefix):])
                return os.path.join(sdir, fname)
        if clean.startswith("/frames/") and "s1" in SESSIONS:
            fname = os.path.basename(clean[len("/frames/"):])
            return os.path.join(SESSIONS["s1"], fname)
        rel = clean.lstrip("/") or "index.html"
        return str(BENCH_DIR / rel)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, fmt, *args):
        pass


class ReusableTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True


if __name__ == "__main__":
    with ReusableTCPServer(("127.0.0.1", PORT), Handler) as httpd:
        print(f"Amap HUD Preview Bench listening at http://127.0.0.1:{PORT}")
        httpd.serve_forever()
