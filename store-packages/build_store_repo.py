#!/usr/bin/env python3
"""
Builds the installable `mgu-store` catalog repository (`dist/mgu-repo/xu-amap-tools/`)
containing BOTH:
  A) `xu-amap-hud@0.2.0.tgz` + `xu_amap_hud@0.2.0.tgz` (High-speed CarPlay Amap HUD Enhancer:
     Traffic Light Countdowns, Speed-Limit Camera Alerts ONLY, and Turn + Multi-Lane Card)
  B) `xu-screen-capture@0.1.1.tgz` + `xu_screen_capture@0.1.1.tgz` (Optional 1fps USB Collector)
"""

from __future__ import annotations

import gzip
import hashlib
import io
import json
import struct
import tarfile
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PACK_MTIME = 1792281600

CAPTURE_VERSION = "0.1.4"
CAPTURE_TOOL_ID = "xu-screen-capture"
CAPTURE_APP_ID  = "xu_screen_capture"

HUD_VERSION = "0.6.8"
HUD_TOOL_ID = "xu-amap-hud"
HUD_APP_ID  = "xu_amap_hud"

ALL_RHMI_LOCALES = [
    "ar_AE", "cs_CZ", "da_DK", "de_DE", "el_GR", "en_GB", "en_US",
    "es_ES", "es_MX", "fi_FI", "fr_CA", "fr_FR", "he_IL", "hu_HU",
    "id_ID", "it_IT", "ja_JP", "ko_KR", "nl_BE", "nl_NL", "no_NO",
    "pl_PL", "pt_BR", "pt_PT", "ro_RO", "ru_RU", "sk_SK", "sl_SI",
    "sv_SE", "th_TH", "tr_TR", "uk_UA", "vi_VN",
    "zh_CN", "zh_TW", "zh_yue_Hans_CN", "zh_yue_Hant_CN",
]


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def encode_png(size: int, rows: list[bytes]) -> bytes:
    raw = b"".join(rows)

    def chunk(tag: bytes, body: bytes) -> bytes:
        crc = zlib.crc32(tag + body) & 0xFFFFFFFF
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", size, size, 8, 6, 0, 0, 0)
    idat = zlib.compress(raw, 9)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")


def make_camera_icon_png(size: int = 140) -> bytes:
    rows = []
    cx = cy = (size - 1) / 2.0
    for y in range(size):
        row = bytearray([0])
        for x in range(size):
            dx = max(abs(x - cx) - (size * 0.32), 0.0)
            dy = max(abs(y - cy) - (size * 0.32), 0.0)
            corner_dist = (dx * dx + dy * dy) ** 0.5
            corner_r = size * 0.14
            if corner_dist > corner_r + 1.0:
                row.extend((0, 0, 0, 0))
                continue
            alpha = 255 if corner_dist <= corner_r else int(255 * (corner_r + 1.0 - corner_dist))
            r, g, b = 22, 30, 42
            dist_c = ((x - cx) ** 2 + (y - cy) ** 2) ** 0.5
            if size * 0.20 <= dist_c <= size * 0.255:
                r, g, b = 59, 130, 246
            elif dist_c < size * 0.14:
                r, g, b = 96, 165, 250
            rec_d = ((x - size * 0.73) ** 2 + (y - size * 0.27) ** 2) ** 0.5
            if rec_d <= size * 0.075:
                r, g, b = 53, 194, 129
            row.extend((r, g, b, alpha))
        rows.append(bytes(row))
    return encode_png(size, rows)


def make_hud_icon_png(size: int = 140) -> bytes:
    """Clean 140x140 RGBA app icon: dark HUD badge + red/green traffic light dots + white lane arrow."""
    rows = []
    cx = cy = (size - 1) / 2.0
    for y in range(size):
        row = bytearray([0])
        for x in range(size):
            dx = max(abs(x - cx) - (size * 0.32), 0.0)
            dy = max(abs(y - cy) - (size * 0.32), 0.0)
            corner_dist = (dx * dx + dy * dy) ** 0.5
            corner_r = size * 0.14
            if corner_dist > corner_r + 1.0:
                row.extend((0, 0, 0, 0))
                continue
            alpha = 255 if corner_dist <= corner_r else int(255 * (corner_r + 1.0 - corner_dist))
            r, g, b = 16, 24, 38

            # HUD windshield horizon frame line
            if abs(y - size * 0.76) <= 1.6 and size * 0.22 <= x <= size * 0.78:
                r, g, b = 56, 189, 248

            # Top-left Red + Green traffic light circles
            d_red = ((x - size * 0.33) ** 2 + (y - size * 0.34) ** 2) ** 0.5
            d_grn = ((x - size * 0.33) ** 2 + (y - size * 0.54) ** 2) ** 0.5
            if d_red <= size * 0.085:
                r, g, b = 248, 56, 64
            elif d_grn <= size * 0.085:
                r, g, b = 36, 224, 128

            # Right-side crisp white upward navigation arrow
            ax = size * 0.65
            if abs(x - ax) <= 3.2 and size * 0.30 <= y <= size * 0.64:
                r, g, b = 245, 248, 255
            elif size * 0.26 <= y <= size * 0.42 and abs(abs(x - ax) - (y - size * 0.26) * 0.85) <= 3.0:
                r, g, b = 245, 248, 255

            row.extend((r, g, b, alpha))
        rows.append(bytes(row))
    return encode_png(size, rows)


def write_deterministic_tgz(out_path: Path, entries: list[tuple[str, bytes, int]]) -> tuple[int, str]:
    buf = io.BytesIO()
    with gzip.GzipFile(filename="", mode="wb", fileobj=buf, mtime=PACK_MTIME) as gz:
        with tarfile.open(mode="w", fileobj=gz, format=tarfile.USTAR_FORMAT) as tf:
            for arcname, content, mode in entries:
                ti = tarfile.TarInfo(name=arcname)
                ti.size = len(content)
                ti.mode = mode
                ti.mtime = PACK_MTIME
                ti.uid = 0
                ti.gid = 0
                ti.uname = "root"
                ti.gname = "root"
                tf.addfile(ti, io.BytesIO(content))
    data = buf.getvalue()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(data)
    return len(data), sha256_bytes(data)


def make_common_manifest_and_permissions() -> tuple[dict, dict]:
    manifest = {
        "proxies": {
            "de.bmw.infotainment.telematic.oapcontroller.OAPController": "*",
            "de.bmw.infotainment.hmi.remote.RemoteHmi": "*",
            "de.bmw.infotainment.hmi.remote.RemoteHmiApplication": "*",
            "de.bmw.infotainment.hmi.entrypoint.EntryPoint": "*",
            "de.bmw.infotainment.hmi.entrypoint.EntryPointManager": "*",
            "de.bmw.infotainment.hmi.resourcemanagement.ResourceManager": "*",
            "de.bmw.infotainment.hmi.resourcemanagement.ResourceBundle": "*",
            "de.bmw.infotainment.hmi.resourcemanagement.StringBundle": "*",
            "de.bmw.infotainment.telematic.oap.PrivateEntryPoint": {
                "instances": ["${userId}"],
                "methods": ["registerEntryPoint", "unregisterEntryPoint", "setSelected", "setAvailability"],
            },
            "de.bmw.infotainment.telematic.oap.AppBookmarks": {
                "instances": ["${userId}"],
                "methods": ["registerBookmark"],
            },
            "de.bmw.infotainment.telematic.oap.WakeUpOnDemand": {
                "instances": ["${userId}"],
                "methods": ["registerParticipant", "unregisterParticipant"],
            },
            "de.bmw.infotainment.telematic.oap.WodControl": {
                "instances": "${userId}",
                "methods": ["offerService", "stopOfferingService"],
            },
            "de.bmw.infotainment.telematic.provisioning.Provisioning": {
                "instances": "1",
                "broadcasts": ["provisioningDataJSON"],
                "methods": ["getValueJSON", "setFilterForProvisioningData"],
            },
            "de.bmw.infotainment.vehicle.Vehicle": "*",
            "de.bmw.infotainment.vehicle.Vehicle2": "*",
            "de.bmw.infotainment.vehicle.CDS": "*",
            "de.bmw.infotainment.vehicle.CDS2": "*",
            "de.bmw.powertrain.Powertrain": "*",
            "de.bmw.powertrain.AcceleratorPedal": "*",
            "de.bmw.chassis.VehicleStabilizationManagement": "*",
            "de.bmw.chassis.AccelerationLongitudinalLateralProvision": "*",
            "de.bmw.chassis.SpeedAcceleration": "*",
            "de.bmw.body.Light": "*",
            "de.bmw.infrastructure.VehicleInformation": "*",
            "de.bmw.infotainment.misc.MDrive": "*",
            "de.bmw.infotainment.misc.ComfortFunctionIuK": "*",
            "de.bmw.body.interiorillumination.AmbientLight": "*",
            "de.bmw.infotainment.KombiIF": "*",
            "de.bmw.infrastructure.EnvironmentalInformation": "*",
            "de.bmw.infotainment.certification.Certification": "*",
        },
        "services": {
            "de.bmw.infotainment.telematic.oap.AppStatus": {
                "instances": ["${userId}"]
            }
        },
    }

    permissions = {
        "masterAccessTable": [
            {
                "_typeName": "joynr.infrastructure.DacTypes.MasterAccessControlEntry",
                "uid": "${APPNAME}",
                "domain": "de.bmw.infotainment.telematic.oap.oapcontroller",
                "interfaceName": "de/bmw/infotainment/telematic/oapcontroller/OAPController",
                "defaultRequiredTrustLevel": "HIGH",
                "possibleRequiredTrustLevels": [],
                "defaultRequiredControlEntryChangeTrustLevel": "HIGH",
                "possibleRequiredControlEntryChangeTrustLevels": [],
                "operation": "*",
                "defaultConsumerPermission": "YES",
                "possibleConsumerPermissions": [],
            },
            {
                "_typeName": "joynr.infrastructure.DacTypes.MasterAccessControlEntry",
                "uid": "${APPNAME}",
                "domain": "de.bmw.infotainment.telematic.oap.appStatus_${APPNAME}",
                "interfaceName": "de/bmw/infotainment/telematic/oap/appstatus/AppStatus",
                "defaultRequiredTrustLevel": "HIGH",
                "possibleRequiredTrustLevels": [],
                "defaultRequiredControlEntryChangeTrustLevel": "HIGH",
                "possibleRequiredControlEntryChangeTrustLevels": [],
                "operation": "*",
                "defaultConsumerPermission": "YES",
                "possibleConsumerPermissions": [],
            },
            {
                "_typeName": "joynr.infrastructure.DacTypes.MasterAccessControlEntry",
                "uid": "${APPNAME}",
                "domain": "de.bmw.infotainment.telematic.oap.appstart",
                "interfaceName": "de/bmw/infotainment/telematic/oap/appstart/AppStart",
                "defaultRequiredTrustLevel": "HIGH",
                "possibleRequiredTrustLevels": [],
                "defaultRequiredControlEntryChangeTrustLevel": "HIGH",
                "possibleRequiredControlEntryChangeTrustLevels": [],
                "operation": "*",
                "defaultConsumerPermission": "YES",
                "possibleConsumerPermissions": [],
            },
            {
                "_typeName": "joynr.infrastructure.DacTypes.MasterAccessControlEntry",
                "uid": "${APPNAME}",
                "domain": "de.bmw.infotainment.telematic.oap.privateEntryPoint_${APPNAME}",
                "interfaceName": "de/bmw/infotainment/telematic/oap/privateentrypoint/PrivateEntryPoint",
                "defaultRequiredTrustLevel": "HIGH",
                "possibleRequiredTrustLevels": [],
                "defaultRequiredControlEntryChangeTrustLevel": "HIGH",
                "possibleRequiredControlEntryChangeTrustLevels": [],
                "operation": "*",
                "defaultConsumerPermission": "YES",
                "possibleConsumerPermissions": [],
            },
        ],
        "mediatorAccessTable": [],
        "ownerAccessTable": [],
        "masterRegistrationTable": [
            {
                "_typeName": "joynr.infrastructure.DacTypes.MasterRegistrationControlEntry",
                "uid": "${APPNAME}",
                "domain": "de.bmw.infotainment.telematic.oap.heartbeat_${APPNAME}",
                "interfaceName": "de/bmw/infotainment/telematic/oap/heartbeat/HeartbeatMonitor",
                "defaultRequiredTrustLevel": "HIGH",
                "possibleRequiredTrustLevels": [],
                "defaultRequiredControlEntryChangeTrustLevel": "HIGH",
                "possibleRequiredControlEntryChangeTrustLevels": [],
                "defaultProviderPermission": "YES",
                "possibleProviderPermissions": [],
            }
        ],
        "mediatorRegistrationTable": [],
        "ownerRegistrationTable": [],
        "domainRoleTable": [],
    }
    return manifest, permissions


def build_hud_tool_package(out_dir: Path) -> dict:
    bin_bytes = (ROOT / "xu-amap-hud" / "files" / "xu-amap-hud-daemon").read_bytes()
    unit_bytes = (ROOT / "xu-amap-hud" / "units" / "xu-amap-hud.service").read_bytes()

    component = {
        "id": HUD_TOOL_ID,
        "kind": "tool",
        "version": HUD_VERSION,
        "title": "Amap CarPlay HUD Service",
        "description": "Low-latency C++17 CarPlay Amap HUD service (traffic light countdowns, speed-limit camera alerts, turn + lane card)",
        "files": [
            {
                "path": "xu-amap-hud-daemon",
                "mode": "0755",
                "sha256": sha256_bytes(bin_bytes),
            }
        ],
        "units": [{"name": "xu-amap-hud.service"}],
        "enable": [{"unit": "xu-amap-hud.service", "target": "multi-user.target"}],
        "recmgr": ["xu-amap-hud"],
        "restart": ["xu-amap-hud.service"],
        "mguHmi": ["ID7"],
    }
    comp_bytes = (json.dumps(component, indent=2) + "\n").encode("utf-8")

    tgz_name = f"{HUD_TOOL_ID}@{HUD_VERSION}.tgz"
    size, digest = write_deterministic_tgz(
        out_dir / tgz_name,
        [
            ("component.json", comp_bytes, 0o644),
            ("files/xu-amap-hud-daemon", bin_bytes, 0o755),
            ("units/xu-amap-hud.service", unit_bytes, 0o644),
        ],
    )
    return {
        "id": HUD_TOOL_ID,
        "kind": "tool",
        "title": "Amap CarPlay HUD Service",
        "description": "Persistent C++17 HUD service for CarPlay Amap: traffic lights, speed-limit camera alerts, and multi-lane turn card (zero disk writes)",
        "version": HUD_VERSION,
        "artifact": {
            "name": tgz_name,
            "size": size,
            "sha256": digest,
            "url": tgz_name,
        },
        "requires": {
            "mgu-deploy": "0.8.0",
            "cluster-render": "0.9.0",
        },
        "mguHmi": ["ID7"],
        "optional": True,
        "uninstallable": True,
        "texts": {
            "zh-CN": {
                "title": "高德 CarPlay HUD 引擎 (后台服务)",
                "description": "纯内存低延迟 C++17 引擎：向原车前挡 HUD 投射红绿灯读秒、限速拍照与高德转向多车道卡片，非高德界面自动静默让路。",
            }
        },
        "highest": HUD_VERSION,
    }


def build_oap_app_package(
    out_dir: Path,
    app_id: str,
    version: str,
    tool_id: str,
    tool_version: str,
    logging_id: str,
    uuids: tuple[str, str, str, str],
    sid_key: str,
    zh_title: str,
    en_title: str,
    zh_desc: str,
    en_desc: str,
    app_dir: Path,
    icon_png: bytes,
    extra_requires: dict[str, str] | None = None,
    autostart: bool = False,
) -> dict:
    tree_prefix = f"{app_id}@{version}"
    manifest, permissions = make_common_manifest_and_permissions()

    mgu_app = {
        "schema": 1,
        "id": app_id,
        "version": version,
        "tree": tree_prefix,
        "modules": [f"src/{app_id}.js"],
        "sdk": [
            "oap-sdk/src/core/OnlineApp.js",
            "oap-sdk/src/logging/logging",
            "oap-sdk/src/someip/someipBuilders",
        ],
        "fastStart": True,
    }

    pkg_json = {
        "name": app_id,
        "version": version,
        "description": en_desc,
        "private": False,
        "main": "javascript/runner.js",
        "oapAppSettings": {
            "maxDiskUsage": 8388608,
            "cpuLimit": 25,
            "memoryThresholdKB": 98304,
            "priority": "PRIO_LOW",
            "visibility": "FOREGROUND",
            "latencyClass": "FOREGROUND",
            "loggingId": logging_id,
            "userLoginRequired": False,
            "backgroundPriority": 150,
            "someipManifest": "manifest.json",
        },
        "files": [
            "config", "rhmiData", "package.json", "npm-shrinkwrap.json",
            "permissions.json", "javascript", "manifest.json",
        ],
        "dependencies": {"oap-sdk": "24.10.2"},
        "engines": {"node": ">=8.7.0"},
        "author": "Xu",
        "license": "MIT",
        "mguLocalOnly": True,
        "mguHmi": ["ID7"],
    }
    if autostart:
        pkg_json["mguAppStartType"] = "autostart"

    shrinkwrap = {
        "name": app_id,
        "version": version,
        "lockfileVersion": 1,
        "requires": True,
        "dependencies": {},
    }

    icon_internal = f"{app_id}_icon.png"
    rhmi_app_json = {
        "schemaVersion": "1.3.0",
        "application": {
            "uuid": uuids[0],
            "type": "OnlineApp",
            "name": app_id,
            "vendor": "Xu",
            "version": version,
            "defaultLanguage": "en_GB",
            "uiDescriptions": [
                {
                    "applicationFilePath": "./uiDescriptions/ID7/application.xml",
                    "uiDescriptionFilePath": "./uiDescriptions/ID7/uiDescription.json",
                    "hmi": ["ID7"],
                }
            ],
            "stringBundleUuid": uuids[1],
            "resourceBundleUuid": uuids[2],
            "variantGroups": [
                {
                    "stringsPath": "./variantGroups/Common/texts",
                    "resourcesPath": "./variantGroups/Common/images",
                    "hmi": ["ID7"],
                    "brands": ["BMW"],
                }
            ],
            "entryPoints": [
                {
                    "name": app_id,
                    "uuid": uuids[3],
                    "textId": sid_key,
                    "icon": icon_internal,
                    "insertionStateId": 20974,
                    "insertionFocusId": 2,
                    "insertionMode": "INSERT_BELOW",
                    "insertionOrder": 0,
                    "insertionPriority": 0,
                    "previewType": "NONE",
                    "bookmarkable": True,
                    "private": None,
                    "appearance": "DEFAULT",
                    "isGroupHeader": False,
                    "insertionGroup": 0,
                }
            ],
        },
    }

    app_xml = (app_dir / "tree" / "rhmiData" / "uiDescriptions" / "ID7" / "application.xml").read_bytes()
    ui_desc = (app_dir / "tree" / "rhmiData" / "uiDescriptions" / "ID7" / "uiDescription.json").read_bytes()
    app_js = (app_dir / "src" / f"{app_id}.js").read_bytes()

    zh_text = (json.dumps({sid_key: zh_title}, indent=2, ensure_ascii=False) + "\n").encode("utf-8")
    en_text = (json.dumps({sid_key: en_title}, indent=2) + "\n").encode("utf-8")

    def jbytes(obj: object) -> bytes:
        return (json.dumps(obj, indent=2, ensure_ascii=False) + "\n").encode("utf-8")

    entries: list[tuple[str, bytes, int]] = [
        ("mgu-app.json", jbytes(mgu_app), 0o644),
        (
            f"{tree_prefix}/config/base.json",
            jbytes({"rhmiLoadingEnabled": True, "entryPointLoadingEnabled": True}),
            0o644,
        ),
        (f"{tree_prefix}/manifest.json", jbytes(manifest), 0o644),
        (f"{tree_prefix}/npm-shrinkwrap.json", jbytes(shrinkwrap), 0o644),
        (f"{tree_prefix}/package.json", jbytes(pkg_json), 0o644),
        (f"{tree_prefix}/permissions.json", jbytes(permissions), 0o644),
        (f"{tree_prefix}/rhmiData/application.json", jbytes(rhmi_app_json), 0o644),
        (f"{tree_prefix}/rhmiData/uiDescriptions/ID7/application.xml", app_xml, 0o644),
        (f"{tree_prefix}/rhmiData/uiDescriptions/ID7/uiDescription.json", ui_desc, 0o644),
        (f"{tree_prefix}/rhmiData/variantGroups/Common/images/{icon_internal}", icon_png, 0o644),
    ]
    for loc in ALL_RHMI_LOCALES:
        txt = zh_text if loc.startswith("zh_") else en_text
        entries.append((f"{tree_prefix}/rhmiData/variantGroups/Common/texts/{loc}.json", txt, 0o644))
    entries.append((f"src/{app_id}.js", app_js, 0o644))

    tgz_name = f"{app_id}@{version}.tgz"
    size, digest = write_deterministic_tgz(out_dir / tgz_name, entries)

    icon_name = f"{app_id}.png"
    (out_dir / icon_name).write_bytes(icon_png)

    reqs = {"mgu-deploy": "0.8.0", tool_id: tool_version}
    if extra_requires:
        reqs.update(extra_requires)

    return {
        "id": app_id,
        "kind": "app",
        "title": zh_title,
        "author": "Xu",
        "description": zh_desc,
        "version": version,
        "build": "unit",
        "icon": icon_name,
        "iconSha256": sha256_bytes(icon_png),
        "artifact": {
            "name": tgz_name,
            "size": size,
            "sha256": digest,
            "url": tgz_name,
        },
        "requires": reqs,
        "mguHmi": ["ID7"],
        "uninstallable": True,
        "texts": {
            "zh-CN": {
                "title": zh_title,
                "description": zh_desc,
            }
        },
        "highest": version,
    }


def build_capture_tool_package(out_dir: Path) -> dict:
    daemon_bytes = (ROOT / "xu-screen-capture" / "files" / "capture_daemon.py").read_bytes()
    unit_bytes = (ROOT / "xu-screen-capture" / "units" / "xu-screen-capture.service").read_bytes()

    component = {
        "id": CAPTURE_TOOL_ID,
        "kind": "tool",
        "version": CAPTURE_VERSION,
        "title": "Screen & Perf USB Collector (Service)",
        "description": "Background 1fps screen & CPU/RAM telemetry collector to USB stick with resource protection",
        "files": [
            {
                "path": "capture_daemon.py",
                "mode": "0755",
                "sha256": sha256_bytes(daemon_bytes),
            }
        ],
        "units": [{"name": "xu-screen-capture.service"}],
        "enable": [{"unit": "xu-screen-capture.service", "target": "multi-user.target"}],
        "recmgr": ["xu-screen-capture"],
        "restart": ["xu-screen-capture.service"],
        "mguHmi": ["ID7"],
    }
    comp_bytes = (json.dumps(component, indent=2) + "\n").encode("utf-8")

    tgz_name = f"{CAPTURE_TOOL_ID}@{CAPTURE_VERSION}.tgz"
    size, digest = write_deterministic_tgz(
        out_dir / tgz_name,
        [
            ("component.json", comp_bytes, 0o644),
            ("files/capture_daemon.py", daemon_bytes, 0o755),
            ("units/xu-screen-capture.service", unit_bytes, 0o644),
        ],
    )
    return {
        "id": CAPTURE_TOOL_ID,
        "kind": "tool",
        "title": "Screen Capture Service",
        "description": "Persistent 1fps screen & CPU/memory telemetry collector to USB stick",
        "version": CAPTURE_VERSION,
        "artifact": {
            "name": tgz_name,
            "size": size,
            "sha256": digest,
            "url": tgz_name,
        },
        "requires": {
            "mgu-deploy": "0.8.0",
            "mgu-python": "1.0.0",
        },
        "mguHmi": ["ID7"],
        "optional": True,
        "uninstallable": True,
        "texts": {
            "zh-CN": {
                "title": "自动截屏与性能采集 (后台服务)",
                "description": "开机待命，插入U盘自动每秒截屏并将CPU/内存指标直接写入U盘。",
            }
        },
        "highest": CAPTURE_VERSION,
    }


def main() -> None:
    repo_out = ROOT / "dist" / "mgu-repo" / "xu-amap-tools"
    repo_out.mkdir(parents=True, exist_ok=True)

    hud_icon = make_hud_icon_png(140)
    cam_icon = make_camera_icon_png(140)

    hud_tool = build_hud_tool_package(repo_out)
    hud_app = build_oap_app_package(
        out_dir=repo_out,
        app_id=HUD_APP_ID,
        version=HUD_VERSION,
        tool_id=HUD_TOOL_ID,
        tool_version=HUD_VERSION,
        logging_id="XAHU",
        uuids=(
            "8d9418a2-63d1-4a92-9f28-8e40b1520001",
            "8d9418a2-63d1-4a92-9f28-8e40b1520002",
            "8d9418a2-63d1-4a92-9f28-8e40b1520003",
            "8d9418a2-63d1-4a92-9f28-8e40b1520004",
        ),
        sid_key="SID_XAH_TITLE",
        zh_title="高德抬头显示增强",
        en_title="Amap HUD Enhancer",
        zh_desc="在宝马原厂前挡 HUD 上实时投射高德红绿灯读秒、限速拍照预警、测速超速(+5%)红光呼吸闪烁与转向多车道引导卡片（原生车速联动，纯内存零延迟）。",
        en_desc="Real-time CarPlay Amap traffic light countdowns, speed-limit camera alerts with +5% overspeed red flash, and multi-lane turn card on BMW HUD.",
        app_dir=ROOT / "xu_amap_hud",
        icon_png=hud_icon,
        extra_requires={"cluster-render": "0.9.0"},
        autostart=True,
    )

    cap_tool = build_capture_tool_package(repo_out)
    cap_app = build_oap_app_package(
        out_dir=repo_out,
        app_id=CAPTURE_APP_ID,
        version=CAPTURE_VERSION,
        tool_id=CAPTURE_TOOL_ID,
        tool_version=CAPTURE_VERSION,
        logging_id="XSCP",
        uuids=(
            "7c9418a2-63d1-4a92-9f28-8e40b1510001",
            "7c9418a2-63d1-4a92-9f28-8e40b1510002",
            "7c9418a2-63d1-4a92-9f28-8e40b1510003",
            "7c9418a2-63d1-4a92-9f28-8e40b1510004",
        ),
        sid_key="SID_XSC_TITLE",
        zh_title="U盘自动截屏",
        en_title="USB Screen Capture",
        zh_desc="插上U盘自动每秒截屏并将CPU/内存性能指标写入U盘，在中控屏直接开关和查看实时状态。",
        en_desc="Control panel for USB 1fps Screen & Telemetry Collector.",
        app_dir=ROOT / "xu_screen_capture",
        icon_png=cam_icon,
        extra_requires={"mgu-python": "1.0.0"},
    )

    catalog = {
        "schema": 2,
        "components": [hud_tool, hud_app, cap_tool, cap_app],
    }
    (repo_out / "catalog.json").write_text(json.dumps(catalog, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Built mgu-store USB repository in: {repo_out}")
    for f in sorted(repo_out.iterdir()):
        print(f"  - {f.name} ({f.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
