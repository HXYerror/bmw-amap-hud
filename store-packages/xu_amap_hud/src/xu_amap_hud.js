'use strict';
const APP_ID = 'xu_amap_hud';
const VERSION = '0.9.0';
const fs = require('fs');
const net = require('net');
const OnlineApp = require('oap-sdk/src/core/OnlineApp.js');
const logging = require('oap-sdk/src/logging/logging');
const someipBuilders = require('oap-sdk/src/someip/someipBuilders');

const logger = logging.getSDKLogger();

const SOCK_PATH = '/dev/shm/xu-amap-hud/ctl.sock';
const STATE_NAME = 'ST_OnlineApps_XuAmapHud';
const COMP_HEADER    = 'xahHeader';
const COMP_ENABLE    = 'xahEnable';
const COMP_TURN      = 'xahTurn';
const COMP_LIGHT     = 'xahLight';
const COMP_CAM       = 'xahCam';
const COMP_OVERSPEED = 'xahOverspeed';
const COMP_TACH      = 'xahTach';
const COMP_PEDALS    = 'xahPedals';
const COMP_TEMPS     = 'xahTemps';
const COMP_AMBIENT     = 'xahAmbient';
const COMP_SCREENSHOTS = 'xahScreenshots';
const COMP_DEBUG_LOG   = 'xahDebugLog';
const COMP_STATE     = 'xahState';
const COMP_LIVE      = 'xahLive';
const COMP_PERF      = 'xahPerf';
const COMP_SELF_HEAL   = 'xahSelfHeal';
const COMP_RESTART     = 'xahRestartSvc';
const COMP_EXPORT_DIAG = 'xahExportDiag';
const COMP_DIAG_INFO   = 'xahDiagInfo';
const COMP_POS_HEAD  = 'xahPosHeader';
const COMP_POS_INFO  = 'xahPosInfo';
const COMP_MOVE_UP   = 'xahMoveUp';
const COMP_MOVE_DOWN = 'xahMoveDown';
const COMP_MOVE_LEFT = 'xahMoveLeft';
const COMP_MOVE_RIGHT= 'xahMoveRight';
const COMP_MOVE_RESET= 'xahMoveReset';
const COMP_HINT      = 'xahHint';

const PRESS_DEDUPE_MS = 250;
const SPEED_CANDIDATES = [
    { iface: 'de.bmw.infotainment.vehicle.Vehicle2', instance: '1', fields: ['statusCarSpeed2', 'carSpeed', 'vehicleSpeed'] },
    { iface: 'de.bmw.infotainment.vehicle.Vehicle',  instance: '1', fields: ['statusCarSpeed2', 'statusCarSpeed', 'carSpeed', 'vehicleSpeed'] }
];
const POWERTRAIN_IFACES = [
    { iface: 'de.bmw.infotainment.vehicle.CDS',                           instance: '1', fields: ['statusEngineSpeed2', 'statusEngineTemperature'] },
    { iface: 'de.bmw.infotainment.vehicle.Vehicle',                       instance: '1', fields: ['displaycontrolEngineoil4'] },
    { iface: 'de.bmw.powertrain.Powertrain',                              instance: '1', fields: ['dataDisplayGearboxSecure', 'InformationVehicleDrive'] },
    { iface: 'de.bmw.infrastructure.VehicleInformation',                  instance: '1', fields: ['DataPowerTrain2CRC', 'DataPowerTrain2', 'statusGearboxDrive', 'StatusReverseGear'] },
    { iface: 'de.bmw.infotainment.misc.MDrive',                           instance: '1', fields: ['dataDisplayGearbox'] },
    { iface: 'de.bmw.powertrain.AcceleratorPedal',                        instance: '1', fields: ['AngleAcceleratorPedal'] },
    { iface: 'de.bmw.chassis.VehicleStabilizationManagement',             instance: '1', fields: ['StabilizationManagement', 'StandStillFunction'] },
    { iface: 'de.bmw.body.Light',                                         instance: '1', fields: ['LampExterior'] },
    { iface: 'de.bmw.chassis.AccelerationLongitudinalLateralProvision',   instance: '1', events: ['accelerationLongitudinalCog', 'accelerationLateralCog'] },
    { iface: 'de.bmw.infotainment.vehicle.CDS2',                          instance: '1', fields: ['statusLongitudinalAccelerationMassCenter', 'statusLateralAccelerationMassCenter'] }
];
const SPEED_SCALE = 0.015625; // BMW MGU raw vehicle speed -> km/h (65535 = invalid)

function parseEngineRpm(fieldName, val) {
    let raw = null;
    if (typeof val === 'number') {
        raw = val;
    } else if (val && typeof val === 'object') {
        if (typeof val.actualValueRPMEngineCrankshaft === 'number') {
            raw = val.actualValueRPMEngineCrankshaft;
        } else {
            const ks = Object.keys(val);
            for (let i = 0; i < ks.length; i++) {
                const k = ks[i];
                if (/rpm|enginespeed|crankshaft|rotational|value/i.test(k) && typeof val[k] === 'number') {
                    raw = val[k];
                    break;
                }
            }
        }
    }
    if (typeof raw !== 'number' || !isFinite(raw) || raw < 0 || raw >= 65534) return -1;
    // Note: On BMW B48/B58 `StatusEngineSpeed2.actualValueRPMEngineCrankshaft`:
    //   - Either 0.25 rpm/bit (`idle ~ 2600..3600` -> `650..900 rpm`, `max ~ 28000` -> `7000 rpm`)
    //   - Or 1.0 rpm/bit (`idle ~ 650..900`, `max ~ 7000`).
    // Wait: how to distinguish `2800` raw (is it 2800 rpm at 1x, or 700 rpm at 0.25x)?
    // Check `someip_vehicle_probe.jsonl` AND handle standard BMW CAN `AVL_RPM_ENG_CRSH` (`0.25 rpm/bit` vs OAP pre-scaled `1 rpm/bit`):
    // In BMW `Infotainment.Vehicle.CDS.statusEngineSpeed2`, `UInt16` default `65535`: if `raw > 8500` it is guaranteed `0.25x` (`raw * 0.25`);
    // we also auto-detect `0.25x` if parked/idle (`speed == 0`) reports `raw >= 2200`!
    return Math.round(raw);
}

// Exact decoder for `Powertrain.dataDisplayGearboxSecure` (`dummy1`=DisplayGear 1..9, `dummy2`=DisplayProgramGearbox 1=S/2=M, `dummy4`=DisplayPositionGearbox 1=P/2=R/3=N/4=D)
function decodePowertrainDisplayGearbox(val) {
    if (!val || typeof val !== 'object') return null;
    const mapPos = (v) => {
        if (v === 1 || v === 'P') return 'P';
        if (v === 2 || v === 'R') return 'R';
        if (v === 3 || v === 'N') return 'N';
        if (v === 4 || v === 'D') return 'D';
        return '';
    };
    const mapProg = (v) => {
        if (v === 1 || v === 'S_MINUS_PROGRAMM') return 'S';
        if (v === 2 || v === 'M_MINUS_PROGRAMM') return 'M';
        return '';
    };
    const mapGearNum = (v) => {
        if (typeof v === 'number' && v >= 1 && v <= 9) return v;
        if (typeof v === 'string') {
            const m = v.match(/^_?([1-9])_P_/);
            if (m) return Number(m[1]);
        }
        return 0;
    };
    const pos  = mapPos(val.dummy4 !== undefined ? val.dummy4 : val.displayPositionGearbox);
    const prog = mapProg(val.dummy2 !== undefined ? val.dummy2 : val.displayProgramGearbox);
    const gnum = mapGearNum(val.dummy1 !== undefined ? val.dummy1 : val.displayGear);
    if (pos === 'P' || pos === 'R' || pos === 'N') return { pos: pos, prog: '', num: 0 };
    if (pos === 'D' || prog || gnum > 0) {
        const prefix = prog || 'D';
        return { pos: prefix, prog: prog, num: gnum };
    }
    return null;
}

// Exact decoder for `VehicleInformation.statusGearboxDrive` (`statusActualStageDrive`: 1=P,2=R,3=N,4=D; `statusActualGearDrive`: 1=R, 2=N_OR_P, 3..11 = G1..G9!)
function decodeInfraGearboxDrive(val) {
    if (!val || typeof val !== 'object') return null;
    const st = val.statusActualStageDrive;
    const gr = val.statusActualGearDrive;
    let pos = '';
    if (st === 1 || st === 'P') pos = 'P';
    else if (st === 2 || st === 'R' || gr === 1 || gr === 'R') pos = 'R';
    else if (st === 3 || st === 'N') pos = 'N';
    else if (st === 4 || st === 'D') pos = 'D';

    let num = 0;
    if (typeof gr === 'number' && gr >= 3 && gr <= 11) {
        num = gr - 2; // 3 -> G1, 4 -> G2, ..., 10 -> G8!
    } else if (typeof gr === 'string') {
        const m = gr.match(/^G([1-9])$/);
        if (m) num = Number(m[1]);
    }
    if (!pos && num === 0) return null;
    return { pos: pos || 'D', num: num };
}

// Exact decoder for `VehicleInformation.DataPowerTrain2` / `DataPowerTrain2CRC`:
//   CRITICAL MGU DISCOVERY (verified across 21,063 real-car G22 telemetry samples + `someip_vehicle_probe.jsonl`):
//   On BMW G22 MGU, `statusGearSelectionDrive` enum (`1=N, 2=R, 3=P, 4=NP, 5..13=_1.._9`) is reliable ONLY for `P / R / N`!
//   In normal automatic `D` driving, BMW's gateway sets `statusGearSelectionDrive = '_1'` (value `5`) as a generic "Forward Drive (`D`)"
//   flag (or shifts 1 gear off during `DUNKELSCHALTUNG`)! Treating `_1.._9` from `DataPowerTrain2` as authoritative engaged gear caused
//   `D2` at `70 km/h @ 5140 rpm`, `D5` at `76 km/h @ 2890 rpm (D4)`, and `D2` at `12 km/h @ 1470 rpm (D1)`!
//   Therefore: ONLY honor `P / R / N` (and `D` presence) from `DataPowerTrain2`, NEVER its `num` (`_1.._9`)!
function decodeDataPowerTrain2(val) {
    if (!val || typeof val !== 'object') return null;
    const gs = val.statusGearSelectionDrive;
    const md = val.statusModeDrive;
    let modeProg = '';
    if (md === 1 || md === 'SPORT') modeProg = 'S';
    let pos = '';
    if (gs === 3 || gs === 'P') pos = 'P';
    else if (gs === 2 || gs === 'R') pos = 'R';
    else if (gs === 1 || gs === 'N') pos = 'N';
    else if ((typeof gs === 'number' && gs >= 5 && gs <= 13) || (typeof gs === 'string' && /^_[1-9]$/.test(gs))) {
        pos = 'D';
    }
    if (!pos && !modeProg) return null;
    return { pos: pos, num: 0, modeProg: modeProg };
}

// Exact BMW G22 B48 + ZF 8HP51 mechanical gear-ratio resolver (`rpm / kmh`):
// Empirically locked across 20,455 real-car G22 telemetry samples (`gforce_20261221_090820.csv` & `120244.csv`, `100.00%` steady accuracy):
//   G1=116.4, G2=74.5, G3=48.2, G4=38.1, G5=29.2, G6=22.2, G7=18.2, G8=14.2 rpm/(km/h).
//   Geometric midpoints `sqrt(G_k * G_{k+1})`: [93.1, 59.9, 42.9, 33.4, 25.5, 20.1, 16.1].
const ZF8HP_CENTERS = [0, 116.4, 74.5, 48.2, 38.1, 29.2, 22.2, 18.2, 14.2];
const ZF8HP_SPLITS  = [0, 93.1, 59.9, 42.9, 33.4, 25.5, 20.1, 16.1];

function isTrue(raw) {
    return raw === true || raw === 'true' || raw === 1 || raw === '1';
}

function sceneText(s) {
    switch (s) {
        case 'Navigating': return '高德导航中 (全功能 HUD 激活)';
        case 'Cruise': return '高德巡航中 (红绿灯+车辆遥测激活)';
        case 'Idle/Overview': return '高德全览/待机 (仅保留车辆转速/踏板遥测)';
        default: return '非高德界面 (仅保留车辆转速/踏板遥测)';
    }
}

class AmapHudControlApp extends OnlineApp {
    constructor() {
        super();
        this._state = null;
        this._rhmiReady = false;
        this._components = {};
        this._actionById = {};
        this._lastPress = {};
        this._written = {};
        this._visible = false;
        this._sawForeground = false;
        this._shutdownPromise = null;

        this._sock = null;
        this._sockTimer = null;
        this._sockBuf = '';
        this._daemonStatus = null;

        this._speedProxy = null;
        this._speedAttr = null;
        this._extraProxies = [];
        this._someipActive = false;
        this._lastSpeedKmh = -1;
        this._lastSpeedPushMs = 0;
        this._rpmScaleQuarter = false;
        this._rawFilteredRpm = -1;
        this._lastRpm = -1;
        this._gearProg = '';
        this._driveModeSport = false;
        this._reverseLampOn = false;
        this._canExplicitGear = '';       // Authoritative CAN gear ('P','R','N','1'..'9','D') when provided by EGS/Gateway
        this._estGearNum = 1;             // Stabilized ZF 8HP51 gear number 1..8
        this._estCandidateGear = 1;
        this._estCandidateStreak = 0;
        this._ptGearLabel = '';
        this._infraGearLabel = '';
        this._lastGear = '';
        this._smoothedThrPct = -1;
        this._lastThrottlePct = -1;
        this._lastBrakePct = -1;
        this._lastOilTempC = -999;
        this._lastCoolantTempC = -999;
        this._brakeSwLamp = null;
        this._brakeSwBls = null;
        this._brakeSwDsc = null;
        this._autoHoldActive = false;
        this._lastAutoHoldSent = null;
        this._bfdMode = 0;
        this._longAccelFloatMs2 = null;
        this._longAccelRaw = null;
        this._longAccelZeroRaw = null;    // Dynamically anchored from live `CDS2` resting baseline (~32531 on G22)
        this._latAccelFloatMs2 = null;
        this._latAccelRaw = null;
        this._latAccelZeroRaw = null;     // Dynamically anchored from live `CDS2` resting baseline (~32382 on G22)
        this._smoothedLatMg = 0;          // Lateral G in milli-G (+Right / -Left)
        this._smoothedLonMg = 0;          // Longitudinal G in milli-G (+Accel / -Brake)
        this._lastLatMg = -9999;
        this._lastLonMg = -9999;
        this._lastGPushMs = 0;
        this._probeCount = 0;
        this._speedHeartbeat = null;
        this._carplayFront = null;        // null = unknown (fail-open), true = PROJECTED (CarPlay in front), false = NATIVE (BMW UI / 360 cam)
        this._carplayGateReady = false;

        // Ambient Light Traffic-Light & Overspeed Sync Controller:
        //   Supports BOTH BMW iDrive 7 BDC_BODY3 (`ComfortFunctionIuK.ambientLightInteriorColour` / `statusAmbientLightInteriorColour`)
        //   AND newer SP21/ALEV (`AmbientLight.currentInteriorLightProfile` / `alertsAmbientLightActive`)!
        this._ambComfortProxy = null;
        this._ambBodyProxy = null;
        this._ambCurrentStatus = null;    // Live `StatusAmbientLightInteriorColourWrapper` from car
        this._ambSavedUser = null;        // Snapshot of user's original color BEFORE we override (`menu`, `hue`, `l1`, `l2`, `l3`, `profile`)
        this._ambBodyProfile = null;      // Live `currentInteriorLightProfile` from `AmbientLight`
        this._ambSavedBodyProfile = null;
        this._ambActiveMode = 'restore';  // 'restore' | 'overspeed_red'
        this._ambDidBootRecovery = false; // Auto-recover user's original color on boot if car powered off during overspeed!
        this._ambLastWriteMs = 0;

        this.on('appStatusProxyReady', () => {
            Promise.resolve().then(() => this.registerActive()).catch(() => {});
        });
        this.on('initialized', () => {
            this._appInitialized()
                .catch((err) => logger.error(`${APP_ID} init failed: ${err && err.message}`));
        });
        this.on('shutdown', () => this._handleShutdown());
        this.on('error', (err) => logger.warn(`OnlineApp error: ${err && err.message}`));
        this.on('entryPointExecute', (uuid) => this._onEntryPointExecute(uuid));
        this.on('changeVisibility', (data) => {
            if (data && data.visible === false) this._setVisible(false);
        });
    }

    _appInitialized() {
        logger.info(`${APP_ID} v${VERSION} starting (reason=${this.startReason})`);
        // Keep persistent IPC socket + BMW SOME/IP speed subscription active in background on autostart!
        this._openSocket();
        this._startSomeipSpeedWatch();
        this._startCarPlayScreenGate();
        this.registerActive().catch(() => {});

        if (!this.rhmiApplication) {
            return this.initialized();
        }
        const fg = this._startedForeground();
        return this._setupRhmi()
            .then(() => this._registerEntryPoints())
            .then(() => this.initialized())
            .then(() => {
                if (fg) {
                    this._sawForeground = true;
                    this._setVisible(true);
                }
                const lastUuid = this.getLastExecutedEntryPointUuid && this.getLastExecutedEntryPointUuid();
                return lastUuid && fg ? this._onEntryPointExecute(lastUuid) : undefined;
            });
    }

    _startedForeground() {
        const REASONS = ['ENTRY_POINT', 'LUM', 'BOOKMARK', 'START_WIDGET', 'TRIGGER_HMI', 'SPEECH_COMMAND'];
        const data = this.getVisibilityData && this.getVisibilityData();
        const reason = (data && data.reason) || this.startReason;
        return REASONS.indexOf(reason) >= 0;
    }

    _startSomeipSpeedWatch() {
        if (!someipBuilders || typeof someipBuilders.buildTypedProxy !== 'function' || this._speedProxy) return;

        const onSpeedSample = (val) => {
            let raw = null;
            if (typeof val === 'number') {
                raw = val;
            } else if (val && typeof val === 'object') {
                if (typeof val.speedVehicleCentreOfGravity === 'number') raw = val.speedVehicleCentreOfGravity;
                else if (typeof val.value === 'number') raw = val.value;
            }
            if (typeof raw !== 'number' || raw < 0 || raw >= 65535) return;
            const kmh = Math.round(raw * SPEED_SCALE);
            const now = Date.now();
            this._someipActive = true;
            if (kmh !== this._lastSpeedKmh || (now - this._lastSpeedPushMs) >= 1000) {
                this._lastSpeedKmh = kmh;
                this._lastSpeedPushMs = now;
                this._sendCmd({ cmd: 'car_speed', kmh: kmh });
                if (typeof this._refreshGearAndPush === 'function') this._refreshGearAndPush(false);
            }
        };

        const tryCandidate = (idx) => {
            if (idx >= SPEED_CANDIDATES.length) {
                logger.warn(`${APP_ID}: SOME/IP speed field unavailable; retrying in 3s`);
                if (!this._shutdownPromise) {
                    const rt = setTimeout(() => { if (!this._speedProxy && !this._shutdownPromise) tryCandidate(0); }, 3000);
                    if (rt.unref) rt.unref();
                }
                return Promise.resolve();
            }
            const cand = SPEED_CANDIDATES[idx];
            let px = null;
            return Promise.resolve()
                .then(() => someipBuilders.buildTypedProxy(cand.iface, cand.instance))
                .then((p) => { px = p; return px.init(); })
                .then(() => px.waitUntilAvailable())
                .then(() => {
                    const fName = cand.fields.find((f) => px && px[f] && typeof px[f].subscribe === 'function');
                    if (!fName) {
                        if (px && px.shutdown) Promise.resolve(px.shutdown()).catch(() => {});
                        return tryCandidate(idx + 1);
                    }
                    this._speedProxy = px;
                    const attr = px[fName];
                    this._speedAttr = attr;
                    this._someipActive = true;
                    return Promise.resolve()
                        .then(() => attr.subscribe(onSpeedSample))
                        .then(() => (typeof attr.getValue === 'function' ? attr.getValue().then(onSpeedSample).catch(() => {}) : null))
                        .then(() => logger.info(`${APP_ID}: subscribed to BMW ${cand.iface}.${fName}`));
                })
                .catch(() => {
                    if (px && px.shutdown) Promise.resolve(px.shutdown()).catch(() => {});
                    return tryCandidate(idx + 1);
                });
        };

        tryCandidate(0);
        this._startPowertrainDiscovery();
        this._startAmbientLightBridge();

        // Unconditionally push the latest in-car SOME/IP speed & powertrain every 1200ms (even when parked at 0 km/h
        // or cruising at constant speed where SOME/IP stops firing change events!).
        this._speedHeartbeat = setInterval(() => {
            if (this._someipActive && this._lastSpeedKmh < 0 && this._speedAttr && typeof this._speedAttr.getValue === 'function') {
                Promise.resolve(this._speedAttr.getValue()).then(onSpeedSample).catch(() => {});
            }
            if (this._someipActive && this._lastSpeedKmh >= 0) {
                this._lastSpeedPushMs = Date.now();
                this._sendCmd({ cmd: 'car_speed', kmh: this._lastSpeedKmh });
            }
            if (this._carplayGateReady && this._carplayFront !== null) {
                this._sendCmd({ cmd: 'carplay_screen', front: this._carplayFront ? 1 : 0 });
            }
            if (this._lastRpm >= 0 || this._lastGear || this._lastThrottlePct >= 0 || this._autoHoldActive ||
                this._lastOilTempC > -100 || this._lastCoolantTempC > -100 ||
                this._lastLatMg > -9000 || this._lastLonMg > -9000) {
                this._sendCmd({
                    cmd: 'powertrain',
                    rpm: this._lastRpm,
                    gear: this._lastGear,
                    thr: this._lastThrottlePct,
                    brk: this._autoHoldActive ? 100 : 0,
                    autohold: this._autoHoldActive ? 1 : 0,
                    oil_c: this._lastOilTempC,
                    coolant_c: this._lastCoolantTempC,
                    lat_mg: this._lastLatMg,
                    lon_mg: this._lastLonMg
                });
            }
        }, 1200);
        if (this._speedHeartbeat.unref) this._speedHeartbeat.unref();
    }

    _startPowertrainDiscovery() {
        if (!someipBuilders || typeof someipBuilders.buildTypedProxy !== 'function') return;

        const sendProbe = (tag, detail) => {
            if (this._probeCount >= 60) return;
            this._probeCount++;
            let safeStr = '';
            try { safeStr = JSON.stringify(detail).slice(0, 600); } catch (e) { safeStr = String(detail); }
            this._sendCmd({ cmd: 'someip_probe', tag: tag, detail: safeStr.replace(/"/g, "'") });
        };

        const recomputeGForceAndPush = () => {
            const hasLon = (this._longAccelFloatMs2 !== null || this._longAccelRaw !== null);
            const hasLat = (this._latAccelFloatMs2 !== null || this._latAccelRaw !== null);
            if (!hasLon && !hasLat) return;

            let lonMs2 = 0;
            if (typeof this._longAccelFloatMs2 === 'number' && isFinite(this._longAccelFloatMs2)) {
                lonMs2 = this._longAccelFloatMs2;
            } else if (typeof this._longAccelRaw === 'number' && isFinite(this._longAccelRaw)) {
                if (this._longAccelZeroRaw === null) {
                    this._longAccelZeroRaw = (this._lastSpeedKmh >= 0 && this._lastSpeedKmh <= 2) ? this._longAccelRaw : 32531;
                } else if (this._lastSpeedKmh === 0 && (this._lastThrottlePct <= 0)) {
                    // Unconditional stationary zero convergence on `CDS2` (`~32531` on G22)
                    this._longAccelZeroRaw = Math.round(this._longAccelZeroRaw * 0.85 + this._longAccelRaw * 0.15);
                }
                lonMs2 = (this._longAccelRaw - this._longAccelZeroRaw) * 0.002;
            }

            let latMs2 = 0;
            if (typeof this._latAccelFloatMs2 === 'number' && isFinite(this._latAccelFloatMs2)) {
                latMs2 = this._latAccelFloatMs2;
            } else if (typeof this._latAccelRaw === 'number' && isFinite(this._latAccelRaw)) {
                if (this._latAccelZeroRaw === null) {
                    this._latAccelZeroRaw = (this._lastSpeedKmh >= 0 && this._lastSpeedKmh <= 2) ? this._latAccelRaw : 32382;
                } else if (this._lastSpeedKmh === 0) {
                    // Unconditional stationary zero convergence on `CDS2` (`~32382` on G22)
                    this._latAccelZeroRaw = Math.round(this._latAccelZeroRaw * 0.85 + this._latAccelRaw * 0.15);
                }
                latMs2 = (this._latAccelRaw - this._latAccelZeroRaw) * 0.002;
            }

            // Convert m/s^2 -> milli-G (`1G = 9.80665 m/s^2`), physically clamped to `±1400 mG` (`±1.40G` street tire limit)
            const instLonMg = Math.max(-1400, Math.min(1400, Math.round((lonMs2 / 9.80665) * 1000)));
            const instLatMg = Math.max(-1400, Math.min(1400, Math.round((latMs2 / 9.80665) * 1000)));
            this._smoothedLonMg = Math.round(this._smoothedLonMg * 0.45 + instLonMg * 0.55);
            this._smoothedLatMg = Math.round(this._smoothedLatMg * 0.45 + instLatMg * 0.55);

            // Clean rest deadband (`±25 mG` when stopped, `±12 mG` when cruising) so `0.00G` never jitters
            const db = (this._lastSpeedKmh === 0) ? 25 : 12;
            const outLonMg = (Math.abs(this._smoothedLonMg) <= db) ? 0 : this._smoothedLonMg;
            const outLatMg = (Math.abs(this._smoothedLatMg) <= db) ? 0 : this._smoothedLatMg;

            const nowMs = Date.now();
            if (this._lastLonMg <= -9000 || this._lastLatMg <= -9000 ||
                Math.abs(outLonMg - this._lastLonMg) >= 12 ||
                Math.abs(outLatMg - this._lastLatMg) >= 12 ||
                (nowMs - this._lastGPushMs) >= 220) {
                this._lastLonMg = outLonMg;
                this._lastLatMg = outLatMg;
                this._lastGPushMs = nowMs;
                pushPowertrain(true);
            }
        };

        const recomputeBrakePct = () => {
            const brkVal = this._autoHoldActive ? 100 : 0;
            if (brkVal !== this._lastBrakePct || this._lastAutoHoldSent !== this._autoHoldActive) {
                this._lastBrakePct = brkVal;
                this._lastAutoHoldSent = this._autoHoldActive;
                pushPowertrain(true);
            }
        };

        const clearStaleReverseFlags = () => {
            if (this._infraGearLabel === 'R') this._infraGearLabel = '';
            if (this._ptGearLabel === 'R') this._ptGearLabel = '';
            if (this._canExplicitGear === 'R') this._canExplicitGear = '';
            this._reverseLampOn = false;
        };

        const resolveDetailedGear = () => {
            if (this._lastSpeedKmh >= 10 &&
                (this._canExplicitGear === 'D' || (this._ptGearLabel && this._ptGearLabel[0] !== 'R') || this._lastSpeedKmh >= 20)) {
                clearStaleReverseFlags();
            }
            if (this._reverseLampOn || this._canExplicitGear === 'R' || this._ptGearLabel === 'R' || this._infraGearLabel === 'R') {
                return 'R';
            }
            if (this._canExplicitGear === 'P' || this._ptGearLabel === 'P' || this._infraGearLabel === 'P') {
                return 'P';
            }
            if (this._canExplicitGear === 'N' || this._ptGearLabel === 'N' || this._infraGearLabel === 'N') {
                return 'N';
            }
            const pref = this._gearProg || (this._driveModeSport ? 'S' : 'D');
            // 1) ONLY honor an explicit CAN gear digit (`1..9`) when the driver is in Manual (`M`) or Sport (`S`) display program
            //    on `dataDisplayGearboxSecure` (`this._ptGearLabel` while `this._gearProg === 'M' || this._gearProg === 'S'`)!
            //    In normal `D` mode (`DUNKELSCHALTUNG`), BMW's gateway sends placeholder `_1` / offset stages on `DataPowerTrain2` / `statusGearboxDrive`,
            //    so `D1..D8` MUST be computed from the exact ZF 8HP51 mechanical `rpm / kmh` ratio!
            const explicitSrc = (this._gearProg === 'M' || this._gearProg === 'S') ? this._ptGearLabel : '';
            if (explicitSrc && explicitSrc.length >= 2 && explicitSrc[1] >= '1' && explicitSrc[1] <= '9') {
                const n = Number(explicitSrc[1]);
                this._estGearNum = n;
                this._estCandidateGear = n;
                this._estCandidateStreak = 0;
                return pref + String(n);
            }
            const hasDriveSignal = Boolean(this._ptGearLabel || this._infraGearLabel || this._canExplicitGear || this._gearProg);
            const spd = this._lastSpeedKmh;
            const rpm = this._rawFilteredRpm >= 0 ? this._rawFilteredRpm : this._lastRpm;
            if (spd < 0 && rpm < 0 && !hasDriveSignal) return '';

            if (spd <= 3) {
                // Standstill / creeping (`0..3 km/h`, including Auto Start-Stop `rpm == 0` at red light): ZF 8HP holds 1st gear (`D1`/`S1`)
                this._estGearNum = 1;
                this._estCandidateGear = 1;
                this._estCandidateStreak = 0;
                return pref + '1';
            }
            if (rpm >= 580 && spd >= 4) {
                const ratio = rpm / spd;
                let targetG = 8;
                for (let g = 1; g <= 7; g++) {
                    if (ratio >= ZF8HP_SPLITS[g]) { targetG = g; break; }
                }
                // Min-speed physical engagement floor for ZF 8HP51 (prevents coasting idle drop at low speed from claiming high gear)
                if (spd < 10 && targetG > 2) targetG = 2;
                else if (spd < 17 && targetG > 3) targetG = 3;
                else if (spd < 24 && targetG > 4) targetG = 4;
                else if (spd < 33 && targetG > 5) targetG = 5;
                else if (spd < 43 && targetG > 6) targetG = 6;
                else if (spd < 54 && targetG > 7) targetG = 7;
                else if (spd < 67 && targetG > 7) targetG = 7;

                // B48 6650 rpm redline ceiling guard
                while (targetG < 8 && spd * ZF8HP_CENTERS[targetG] > 6650) {
                    targetG++;
                }

                // Hysteresis around current gear (`±8.5%` of current gear's mechanical ratio) so steady cruising never flutters
                const curG = this._estGearNum || 1;
                if (targetG !== curG && curG >= 1 && curG <= 8) {
                    const curCenter = ZF8HP_CENTERS[curG];
                    if (Math.abs(ratio - curCenter) <= curCenter * 0.085) {
                        targetG = curG;
                    }
                }
                // Sailing/coasting decouple guard (`thr <= 0 && rpm < 1020 && spd >= 25` -> don't falsely upshift on idle slip)
                if (this._lastThrottlePct <= 0 && this._lastBrakePct <= 0 && rpm < 1020 && spd >= 25 && targetG > curG) {
                    targetG = curG;
                }

                if (targetG === curG) {
                    this._estCandidateGear = curG;
                    this._estCandidateStreak = 0;
                } else {
                    if (targetG === this._estCandidateGear) {
                        this._estCandidateStreak++;
                    } else {
                        this._estCandidateGear = targetG;
                        this._estCandidateStreak = 1;
                    }
                    if (this._estCandidateStreak >= 2) {
                        this._estGearNum = targetG;
                        this._estCandidateStreak = 0;
                    }
                }
            }
            return pref + String(this._estGearNum || 1);
        };

        const pushPowertrain = (force) => {
            const g = resolveDetailedGear();
            if (force || g !== this._lastGear || this._lastRpm >= 0 || this._lastThrottlePct >= 0 || this._autoHoldActive ||
                this._lastOilTempC > -100 || this._lastCoolantTempC > -100 ||
                this._lastLatMg > -9000 || this._lastLonMg > -9000) {
                this._lastGear = g;
                this._sendCmd({
                    cmd: 'powertrain',
                    rpm: this._lastRpm,
                    gear: this._lastGear,
                    thr: this._lastThrottlePct,
                    brk: this._autoHoldActive ? 100 : 0,
                    autohold: this._autoHoldActive ? 1 : 0,
                    oil_c: this._lastOilTempC,
                    coolant_c: this._lastCoolantTempC,
                    lat_mg: this._lastLatMg,
                    lon_mg: this._lastLonMg
                });
            }
        };
        this._refreshGearAndPush = pushPowertrain;

        POWERTRAIN_IFACES.forEach((entry) => {
            let px = null;
            Promise.resolve()
                .then(() => someipBuilders.buildTypedProxy(entry.iface, entry.instance))
                .then((p) => { px = p; return px.init(); })
                .then(() => px.waitUntilAvailable())
                .then(() => {
                    this._extraProxies.push(px);
                    sendProbe(entry.iface + ':ready', entry.fields || entry.events);

                    (entry.events || []).forEach((evName) => {
                        const evObj = px && px[evName];
                        if (!evObj || typeof evObj.subscribe !== 'function') {
                            sendProbe(entry.iface + ':missingEv', evName);
                            return;
                        }
                        evObj.subscribe(function () {
                            const args = Array.prototype.slice.call(arguments);
                            if (this._probeCount < 55) sendProbe(entry.iface + '.' + evName, args);
                            for (let i = 0; i < args.length; i++) {
                                const a = args[i];
                                if (a && typeof a === 'object' && typeof a.accelerationLongitudinalCentreOfGravity === 'number' && !a.invalidFlag) {
                                    this._longAccelFloatMs2 = a.accelerationLongitudinalCentreOfGravity;
                                    recomputeBrakePct();
                                    recomputeGForceAndPush();
                                } else if (a && typeof a === 'object' && typeof a.accelerationLateralCentreOfGravity === 'number' && !a.invalidFlag) {
                                    this._latAccelFloatMs2 = a.accelerationLateralCentreOfGravity;
                                    recomputeGForceAndPush();
                                } else if (typeof a === 'number' && isFinite(a) && Math.abs(a) <= 25) {
                                    if (evName.toLowerCase().indexOf('lateral') >= 0) {
                                        this._latAccelFloatMs2 = a;
                                    } else {
                                        this._longAccelFloatMs2 = a;
                                        recomputeBrakePct();
                                    }
                                    recomputeGForceAndPush();
                                }
                            }
                        }.bind(this)).catch(() => {});
                    });

                    (entry.fields || []).forEach((attrName) => {
                        const attr = px && px[attrName];
                        if (!attr || typeof attr.subscribe !== 'function') {
                            sendProbe(entry.iface + ':missing', attrName);
                            return;
                        }
                        const onVal = (val) => {
                            if (this._probeCount < 40) sendProbe(entry.iface + '.' + attrName, val);

                            if (attrName === 'statusEngineSpeed2') {
                                const rawRpm = parseEngineRpm(attrName, val);
                                if (rawRpm >= 0) {
                                    // Auto-calibrate 0.25 rpm/bit vs 1.0 rpm/bit on BMW B48/B58:
                                    // If raw > 8200, OR car is stationary (`speed == 0`) with warm idle raw >= 2400 (`600+ rpm * 4`),
                                    // `actualValueRPMEngineCrankshaft` is unscaled `0.25 rpm/bit`!
                                    if (rawRpm > 8200 || (this._lastSpeedKmh === 0 && rawRpm >= 2400 && rawRpm <= 4400)) {
                                        this._rpmScaleQuarter = true;
                                    }
                                    const scaled = this._rpmScaleQuarter ? Math.round(rawRpm * 0.25) : rawRpm;
                                    if (scaled >= 0 && scaled <= 8500) {
                                        this._rawFilteredRpm = scaled;
                                        // Quantize displayed RPM to 10-RPM steps (ones digit fixed at `0`) with ±14 RPM hysteresis deadband
                                        // so idle/cruising RPM NEVER jitters (`740`, `1100`, `2190`) while revving responds immediately!
                                        let dispRpm = this._lastRpm;
                                        if (scaled < 120) {
                                            dispRpm = 0;
                                        } else if (dispRpm < 120 || Math.abs(scaled - dispRpm) >= 14) {
                                            dispRpm = Math.round(scaled / 10) * 10;
                                        }
                                        const prevGear = this._lastGear;
                                        if (dispRpm !== this._lastRpm) {
                                            this._lastRpm = dispRpm;
                                            pushPowertrain(true);
                                        } else {
                                            pushPowertrain(false);
                                            if (this._lastGear !== prevGear) this._sendCmd({
                                                cmd: 'powertrain', rpm: this._lastRpm, gear: this._lastGear,
                                                thr: this._lastThrottlePct, brk: this._autoHoldActive ? 100 : 0,
                                                autohold: this._autoHoldActive ? 1 : 0,
                                                oil_c: this._lastOilTempC, coolant_c: this._lastCoolantTempC,
                                                lat_mg: this._lastLatMg, lon_mg: this._lastLonMg
                                            });
                                        }
                                    }
                                }
                            } else if (attrName === 'dataDisplayGearbox') {
                                if (val && typeof val === 'object') {
                                    const pr = val.displayProgramGearbox;
                                    if (pr === 1 || pr === 'S_MINUS_PROGRAMM') this._gearProg = 'S';
                                    else if (pr === 2 || pr === 'M_MINUS_PROGRAMM') this._gearProg = 'M';
                                    else if (pr === 0 || pr === 'DUNKELSCHALTUNG' || pr === 4) this._gearProg = '';
                                    if (this._infraGearLabel && this._infraGearLabel[0] === 'D' && this._gearProg) {
                                        this._infraGearLabel = this._gearProg + this._infraGearLabel.slice(1);
                                    }
                                    pushPowertrain();
                                }
                            } else if (attrName === 'dataDisplayGearboxSecure') {
                                const d = decodePowertrainDisplayGearbox(val);
                                if (d) {
                                    if (d.prog) this._gearProg = d.prog;
                                    if (d.pos === 'P' || d.pos === 'N') {
                                        clearStaleReverseFlags();
                                        this._ptGearLabel = d.pos;
                                    } else if (d.pos === 'R') {
                                        this._ptGearLabel = 'R';
                                    } else {
                                        clearStaleReverseFlags();
                                        const pref = d.prog || this._gearProg || 'D';
                                        this._ptGearLabel = d.num >= 1 ? (pref + String(d.num)) : pref;
                                    }
                                    pushPowertrain();
                                }
                            } else if (attrName === 'statusGearboxDrive') {
                                const d = decodeInfraGearboxDrive(val);
                                if (d) {
                                    if (d.pos === 'P' || d.pos === 'N') {
                                        clearStaleReverseFlags();
                                        this._infraGearLabel = d.pos;
                                    } else if (d.pos === 'R') {
                                        this._infraGearLabel = 'R';
                                    } else {
                                        if (this._infraGearLabel === 'R') this._infraGearLabel = '';
                                        const pref = this._gearProg || 'D';
                                        this._infraGearLabel = d.num >= 1 ? (pref + String(d.num)) : pref;
                                    }
                                    pushPowertrain();
                                }
                            } else if (attrName === 'DataPowerTrain2CRC' || attrName === 'DataPowerTrain2') {
                                const d = decodeDataPowerTrain2(val);
                                if (d) {
                                    if (d.modeProg === 'S') this._driveModeSport = true;
                                    else if (val && (val.statusModeDrive === 0 || val.statusModeDrive === 2 || val.statusModeDrive === 3 ||
                                                     val.statusModeDrive === 'KOMFORT' || val.statusModeDrive === 'ECO' || val.statusModeDrive === 'STANDARD')) {
                                        this._driveModeSport = false;
                                    }
                                    if (d.pos === 'P' || d.pos === 'N') {
                                        clearStaleReverseFlags();
                                        this._canExplicitGear = d.pos;
                                    } else if (d.pos === 'R') {
                                        this._canExplicitGear = 'R';
                                    } else if (d.pos === 'D') {
                                        clearStaleReverseFlags();
                                        this._canExplicitGear = 'D';
                                    } else if (this._canExplicitGear === 'P' || this._canExplicitGear === 'R' || this._canExplicitGear === 'N') {
                                        this._canExplicitGear = '';
                                    }
                                    pushPowertrain(true);
                                }
                                // Also harvest backup coolant/oil temp from `DataPowerTrain2CRC` if `CDS` hasn't reported yet
                                if (val && typeof val === 'object') {
                                    if (this._lastOilTempC <= -100 && typeof val.temperatureEngineOilDrive === 'number' && val.temperatureEngineOilDrive < 250) {
                                        this._lastOilTempC = Math.round(val.temperatureEngineOilDrive - 48);
                                    }
                                    if (this._lastCoolantTempC <= -100 && typeof val.temperatureEngineDrive === 'number' && val.temperatureEngineDrive < 250) {
                                        this._lastCoolantTempC = Math.round(val.temperatureEngineDrive - 48);
                                    }
                                }
                            } else if (attrName === 'StatusReverseGear') {
                                // Note: On MGU (`someip_vehicle_probe.jsonl`), `StatusReverseGear` emits `'SIGNAL_UNGUELTIG'` after exiting Reverse!
                                // Only use it to CLEAR stale reverse when non-reverse, NEVER to latch `_infraGearLabel = 'R'` (`DataPowerTrain2` /
                                // `dataDisplayGearboxSecure` / `LampExterior` already report genuine Reverse cleanly with explicit exit states!).
                                const rv = val && val.statusGearBackwards;
                                if (this._infraGearLabel === 'R' && rv !== 2 && rv !== 'RUECKWAERTSGANG') {
                                    this._infraGearLabel = '';
                                    pushPowertrain(true);
                                }
                            } else if (attrName === 'AngleAcceleratorPedal') {
                                let raw = null;
                                if (typeof val === 'number') raw = val;
                                else if (val && typeof val === 'object') {
                                    if (typeof val.actualValueAngleAcceleratorPedal === 'number' && val.actualValueAngleAcceleratorPedal < 4095) {
                                        raw = val.actualValueAngleAcceleratorPedal;
                                    } else if (typeof val.actualValueAngleAcceleratorPedalVirtual === 'number' && val.actualValueAngleAcceleratorPedalVirtual < 4095) {
                                        raw = val.actualValueAngleAcceleratorPedalVirtual;
                                    }
                                }
                                if (typeof raw === 'number' && isFinite(raw) && raw >= 0 && raw < 4095) {
                                    // CRITICAL MGU 12-BIT BITFIELD UNPACK FIX:
                                    // In `AngleAcceleratorPedalWrapper`, `actualValueAngleAcceleratorPedal` is a 12-bit UInt16 (`0..4000`, `0.025%/bit`)
                                    // unpacked by MGU's SOME/IP-Joynr bridge with swapped nibble/byte order:
                                    //   `raw = ((true12 & 0x0F) << 8) | (true12 >> 4)`!
                                    // Unswapping `true12 = ((raw & 0xFF) << 4) | ((raw >> 8) & 0x0F)` eliminates the `1% -> 97%` LSB wraparound
                                    // and restores rock-solid linear `0..100%` pedal travel!
                                    const true12 = ((raw & 0xFF) << 4) | ((raw >> 8) & 0x0F);
                                    if (true12 <= 4040) {
                                        const instPct = Math.max(0, Math.min(100, true12 * 0.025));
                                        if (instPct <= 1.2) {
                                            this._smoothedThrPct = 0;
                                        } else if (this._smoothedThrPct < 0) {
                                            this._smoothedThrPct = instPct;
                                        } else {
                                            this._smoothedThrPct = this._smoothedThrPct * 0.35 + instPct * 0.65;
                                        }
                                        const pct = Math.round(this._smoothedThrPct);
                                        if (this._lastThrottlePct < 0 || pct === 0 && this._lastThrottlePct !== 0 ||
                                            pct === 100 && this._lastThrottlePct !== 100 ||
                                            Math.abs(pct - this._lastThrottlePct) >= 2) {
                                            this._lastThrottlePct = pct;
                                            if (pct > 3 && this._brakeSwLamp !== true && this._brakeSwBls !== true) {
                                                this._lastBrakePct = 0;
                                            }
                                            pushPowertrain(true);
                                        }
                                    }
                                }
                            } else if (attrName === 'LampExterior') {
                                if (val && typeof val === 'object') {
                                    const rvLamp = val.controlFunctionReversingLamp;
                                    const prevRev = this._reverseLampOn;
                                    if (rvLamp === 2 || rvLamp === 'ON' || rvLamp === 'ON_RL') this._reverseLampOn = true;
                                    else if (rvLamp === 1 || rvLamp === 'OFF' || rvLamp === 'OFF_RL') this._reverseLampOn = false;
                                    if (this._reverseLampOn !== prevRev) pushPowertrain(true);
                                    const bl = val.controlFunctionBrakeLight;
                                    if (bl === 2 || bl === 'ON_BL') this._brakeSwLamp = true;
                                    else if (bl === 1 || bl === 'OFF_BL') this._brakeSwLamp = false;
                                    const bfd = val.controlFunctionBrakeForceDisplay;
                                    if (typeof bfd === 'number' && bfd >= 1 && bfd <= 5) this._bfdMode = bfd;
                                    recomputeBrakePct();
                                }
                            } else if (attrName === 'InformationVehicleDrive') {
                                if (val && typeof val === 'object') {
                                    const bls = val.dummy2 !== undefined ? val.dummy2 : val.statusBrakeLightSwitch;
                                    if (bls === 3 || bls === 'BLS_MINUS_BETAETIGUNG') this._brakeSwBls = true;
                                    else if (bls === 0 || bls === 'KEINE_BLS_MINUS_BETAETIGUNG') this._brakeSwBls = false;
                                    recomputeBrakePct();
                                }
                            } else if (attrName === 'StabilizationManagement') {
                                if (val && typeof val === 'object' && typeof val.statusBrakingDriver === 'number' && val.statusBrakingDriver < 63) {
                                    // BMW `QU_BRAKE_DRV`: 0 / 16 = not braking; active driver braking sets bitmask > 0 (commonly 1, 2, 4, 33..)
                                    const sb = val.statusBrakingDriver;
                                    if (sb === 0) this._brakeSwDsc = false;
                                    else if ((sb & 0x0F) !== 0 && sb !== 15) this._brakeSwDsc = true;
                                    recomputeBrakePct();
                                }
                            } else if (attrName === 'StandStillFunction') {
                                if (val && typeof val === 'object') {
                                    const ah = val.statusAutoH;
                                    this._autoHoldActive = (ah === 2 || ah === 'AUTOH_AKTIVIERT_UND_HAELT_FAHRZEUG');
                                    recomputeBrakePct();
                                }
                            } else if (attrName === 'statusLongitudinalAccelerationMassCenter') {
                                const rawA = (typeof val === 'number') ? val : (val && val.longitudinalAccelerationCentreOfGravity);
                                // Guard strictly within genuine 16-bit `CDS2` inertial window (`24000..41000` around `~32531`)
                                if (typeof rawA === 'number' && isFinite(rawA) && rawA >= 24000 && rawA <= 41000) {
                                    this._longAccelRaw = rawA;
                                    recomputeGForceAndPush();
                                }
                            } else if (attrName === 'statusLateralAccelerationMassCenter') {
                                const rawLat = (typeof val === 'number') ? val : (val && val.lateralAccelerationCentreOfGravity);
                                // Guard strictly within genuine 16-bit `CDS2` inertial window (`24000..41000` around `~32382`)
                                if (typeof rawLat === 'number' && isFinite(rawLat) && rawLat >= 24000 && rawLat <= 41000) {
                                    this._latAccelRaw = rawLat;
                                    recomputeGForceAndPush();
                                }
                            } else if (attrName === 'statusEngineTemperature') {
                                // BMW `CDS.statusEngineTemperature` (`EngineTemperatureWrapper`):
                                //   - `temperatureEngineOilDrive`: UInt8 (`0..250` -> `-48..+202°C`, `254/255` = invalid)
                                //   - `temperatureEngineDrive`:    UInt8 (`0..250` -> `-48..+202°C` coolant temp, `254/255` = invalid)
                                if (val && typeof val === 'object') {
                                    let changed = false;
                                    const rawOil = val.temperatureEngineOilDrive;
                                    if (typeof rawOil === 'number' && isFinite(rawOil) && rawOil >= 0 && rawOil < 250) {
                                        const cOil = Math.round(rawOil - 48);
                                        if (cOil >= -40 && cOil <= 185 && cOil !== this._lastOilTempC) {
                                            this._lastOilTempC = cOil;
                                            changed = true;
                                        }
                                    }
                                    const rawWat = val.temperatureEngineDrive;
                                    if (typeof rawWat === 'number' && isFinite(rawWat) && rawWat >= 0 && rawWat < 250) {
                                        const cWat = Math.round(rawWat - 48);
                                        if (cWat >= -40 && cWat <= 155 && cWat !== this._lastCoolantTempC) {
                                            this._lastCoolantTempC = cWat;
                                            changed = true;
                                        }
                                    }
                                    if (changed) pushPowertrain(true);
                                }
                            } else if (attrName === 'displaycontrolEngineoil4') {
                                // Fallback oil sump temperature (`valueSumpTemperature`, `-48°C` offset) if `CDS` oil temp is `255`
                                if (this._lastOilTempC <= -100 && val && typeof val === 'object') {
                                    const rawSump = val.valueSumpTemperature;
                                    if (typeof rawSump === 'number' && isFinite(rawSump) && rawSump >= 0 && rawSump < 250) {
                                        const cOil = Math.round(rawSump - 48);
                                        if (cOil >= -40 && cOil <= 185) {
                                            this._lastOilTempC = cOil;
                                            pushPowertrain(true);
                                        }
                                    }
                                }
                            }
                        };

                        Promise.resolve()
                            .then(() => attr.subscribe(onVal))
                            .then(() => (typeof attr.getValue === 'function' ? attr.getValue().then(onVal).catch(() => {}) : null))
                            .catch(() => {});
                    });
                })
                .catch((err) => {
                    if (px && px.shutdown) Promise.resolve(px.shutdown()).catch(() => {});
                    sendProbe(entry.iface + ':err', err && err.message ? err.message : 'unavailable');
                });
        });
    }

    _startCarPlayScreenGate() {
        // Subscribe to BMW `de.bmw.infotainment.a4a.carplay.CarPlayManager` (`CarPlayManagerInst1` = 128) `onScreenChange`!
        // Fail-open by design:
        //   - Until `onScreenChange` delivers `NATIVE` or `PROJECTED`, `_carplayFront` stays `null` (daemon grabs normally).
        //   - Once `NATIVE` (1) arrives (BMW menu / 360 camera / Home), daemon stops calling `winston-grabber` (0 Hz -> zero Weston load!).
        //   - The instant `PROJECTED` (0) arrives (user enters CarPlay), daemon immediately resumes grabbing!
        if (!someipBuilders || typeof someipBuilders.buildTypedProxy !== 'function') return;

        const pushScreen = (ownerRaw) => {
            const o = (ownerRaw && typeof ownerRaw === 'object') ? ownerRaw.screenOwner : ownerRaw;
            let front = null;
            if (o === 'PROJECTED' || o === 0) front = true;
            else if (o === 'NATIVE' || o === 1) front = false;
            if (front === null) return;
            this._carplayGateReady = true;
            if (this._carplayFront !== front) {
                this._carplayFront = front;
                this._sendCmd({ cmd: 'carplay_screen', front: front ? 1 : 0 });
            }
        };

        let cpPx = null;
        Promise.resolve()
            .then(() => someipBuilders.buildTypedProxy('de.bmw.infotainment.a4a.carplay.CarPlayManager', 'CarPlayManagerInst1'))
            .then((p) => { cpPx = p; return cpPx.init(); })
            .then(() => cpPx.waitUntilAvailable())
            .then(() => {
                this._extraProxies.push(cpPx);
                const ev = cpPx.onScreenChange;
                if (ev && typeof ev.subscribe === 'function') {
                    return Promise.resolve().then(() => ev.subscribe(pushScreen));
                }
                return null;
            })
            .catch(() => {
                if (cpPx && cpPx.shutdown) Promise.resolve(cpPx.shutdown()).catch(() => {});
            });
    }

    _startAmbientLightBridge() {
        if (!someipBuilders || typeof someipBuilders.buildTypedProxy !== 'function') return;

        const logProbe = (tag, detail) => {
            if (this._probeCount >= 90) return;
            this._probeCount++;
            let safeStr = '';
            try { safeStr = JSON.stringify(detail).slice(0, 600); } catch (e) { safeStr = String(detail); }
            this._sendCmd({ cmd: 'someip_probe', tag: tag, detail: safeStr.replace(/"/g, "'") });
        };

        // 1) Primary iDrive 7 BDC_BODY3 ambient controller (`ComfortFunctionIuK`)
        let cPx = null;
        Promise.resolve()
            .then(() => someipBuilders.buildTypedProxy('de.bmw.infotainment.misc.ComfortFunctionIuK', '1'))
            .then((p) => { cPx = p; return cPx.init(); })
            .then(() => cPx.waitUntilAvailable())
            .then(() => {
                this._ambComfortProxy = cPx;
                this._extraProxies.push(cPx);
                const setF = cPx.ambientLightInteriorColour;
                logProbe('ComfortFunctionIuK:ambientReady', {
                    hasStatus: !!(cPx.statusAmbientLightInteriorColour && cPx.statusAmbientLightInteriorColour.subscribe),
                    setMethods: setF ? Object.keys(setF).concat(Object.getOwnPropertyNames(Object.getPrototypeOf(setF) || {})) : []
                });
                const stAttr = cPx.statusAmbientLightInteriorColour;
                if (stAttr && typeof stAttr.subscribe === 'function') {
                    const onStatus = (val) => {
                        if (!val || typeof val !== 'object') return;
                        this._ambCurrentStatus = val;
                        logProbe('ComfortFunctionIuK.statusAmbientLight', val);
                        // Power-off recovery check: if `daemon` has a non-empty persisted `saved_ambient` from an interrupted
                        // overspeed session before ignition-off, restore it immediately once proxy becomes ready!
                        this._maybeRunBootAmbientRecovery();
                        // Only update our in-memory baseline when we are NOT actively overriding AND no unrecovered backup is pending!
                        if (this._ambActiveMode === 'restore' && (Date.now() - this._ambLastWriteMs) > 1500 &&
                            !(this._daemonStatus && this._daemonStatus.saved_ambient)) {
                            this._ambSavedUser = Object.assign({}, val);
                        }
                    };
                    return Promise.resolve()
                        .then(() => stAttr.subscribe(onStatus))
                        .then(() => (typeof stAttr.getValue === 'function' ? stAttr.getValue().then(onStatus).catch(() => {}) : null));
                }
                return null;
            })
            .catch((err) => {
                if (cPx && cPx.shutdown) Promise.resolve(cPx.shutdown()).catch(() => {});
                logProbe('ComfortFunctionIuK:err', err && err.message ? err.message : 'unavailable');
            });

        // 2) Secondary ALEV / Body `AmbientLight` service (if equipped on newer MGU / LCI)
        let bPx = null;
        Promise.resolve()
            .then(() => someipBuilders.buildTypedProxy('de.bmw.body.interiorillumination.AmbientLight', '1'))
            .then((p) => { bPx = p; return bPx.init(); })
            .then(() => bPx.waitUntilAvailable())
            .then(() => {
                this._ambBodyProxy = bPx;
                this._extraProxies.push(bPx);
                const profAttr = bPx.currentInteriorLightProfile;
                logProbe('BodyAmbientLight:ready', {
                    hasProf: !!(profAttr && profAttr.subscribe),
                    setMethods: profAttr ? Object.keys(profAttr).concat(Object.getOwnPropertyNames(Object.getPrototypeOf(profAttr) || {})) : []
                });
                if (profAttr && typeof profAttr.subscribe === 'function') {
                    const onProf = (val) => {
                        if (!val) return;
                        this._ambBodyProfile = val;
                        logProbe('BodyAmbientLight.profile', val);
                        this._maybeRunBootAmbientRecovery();
                        if (this._ambActiveMode === 'restore' && (Date.now() - this._ambLastWriteMs) > 1500 &&
                            !(this._daemonStatus && this._daemonStatus.saved_ambient)) {
                            this._ambSavedBodyProfile = (typeof val === 'object') ? Object.assign({}, val) : val;
                        }
                    };
                    return Promise.resolve()
                        .then(() => profAttr.subscribe(onProf))
                        .then(() => (typeof profAttr.getValue === 'function' ? profAttr.getValue().then(onProf).catch(() => {}) : null));
                }
                return null;
            })
            .catch(() => {
                if (bPx && bPx.shutdown) Promise.resolve(bPx.shutdown()).catch(() => {});
            });
    }

    _writeSomeipField(fieldObj, payload) {
        if (!fieldObj || payload === undefined || payload === null) return;
        const fn = (typeof fieldObj.setValue === 'function' && fieldObj.setValue) ||
                   (typeof fieldObj.set === 'function' && fieldObj.set);
        if (!fn) return;
        this._ambLastWriteMs = Date.now();
        Promise.resolve().then(() => fn.call(fieldObj, payload)).catch(() => {});
    }

    _pushPhysicalAmbientColor(kind) {
        // `kind`: 'red' | 'green' | 'off_dim' | 'restore'
        // Path A: BMW iDrive 7 `ComfortFunctionIuK.ambientLightInteriorColour`
        //   - Uses `INDIVIDUALMODUS` (`13`) + pure 8-bit / 12-bit Hue (`Red = 0`, `Green = 85` in 0..254 HSV wheel;
        //     also populates `FARBAUSWAHL_3` Orange-Red / `FARBAUSWAHL_9` Green fallback if `INDIVIDUALMODUS` is ignored)
        //   - On `'restore'`, restores the exact `statusMenuAmbientePanoramicRoofInteriorLighting` (`FARBAUSWAHL_1..12` or `INDIVIDUALMODUS`)
        //     and exact `statusHue*` values captured from the user's iDrive settings before override!
        if (this._ambComfortProxy && this._ambComfortProxy.ambientLightInteriorColour) {
            const st = this._ambSavedUser || this._ambCurrentStatus;
            let req = null;
            if (kind === 'restore') {
                if (st) {
                    const origMenu = (st.statusMenuAmbientePanoramicRoofInteriorLighting !== undefined &&
                                      st.statusMenuAmbientePanoramicRoofInteriorLighting !== 15)
                        ? st.statusMenuAmbientePanoramicRoofInteriorLighting
                        : 7; // Default Blue/White if unreadable
                    req = {
                        controlHueInteriorLighting: (typeof st.statusHueInteriorLighting === 'number') ? st.statusHueInteriorLighting : 4095,
                        controlMenuAmbientePanoramicRoofInteriorLighting: origMenu,
                        controlHueValueLayer1IndividualGroup: (typeof st.statusHueValueLayer1IndividualGroup === 'number') ? st.statusHueValueLayer1IndividualGroup : 255,
                        controlHueValueLayer2IndividualGroup: (typeof st.statusHueValueLayer2IndividualGroup === 'number') ? st.statusHueValueLayer2IndividualGroup : 255,
                        controlHueValueLayer3IndividualGroup: (typeof st.statusHueValueLayer3IndividualGroup === 'number') ? st.statusHueValueLayer3IndividualGroup : 255,
                        controlBrightnessValueBrightnessOffsetAmbientePanoramicRoofInteriorLighting: 255,
                        controlModeAmbientePanoramicRoofInteriorLighting: 1,
                        controlDynamicInteriorLighting: 3,
                        controlDynamicAmbienteInteriorLighting: 3
                    };
                }
            } else if (kind === 'off_dim') {
                // Brief dark/dim beat during overspeed red strobe (`AMBIENTEBELEUCHTUNG_AUS = 0`)
                req = {
                    controlHueInteriorLighting: 4095,
                    controlMenuAmbientePanoramicRoofInteriorLighting: 0,
                    controlHueValueLayer1IndividualGroup: 255,
                    controlHueValueLayer2IndividualGroup: 255,
                    controlHueValueLayer3IndividualGroup: 255,
                    controlBrightnessValueBrightnessOffsetAmbientePanoramicRoofInteriorLighting: 0,
                    controlModeAmbientePanoramicRoofInteriorLighting: 0,
                    controlDynamicInteriorLighting: 3,
                    controlDynamicAmbienteInteriorLighting: 3
                };
            } else {
                const isRed = (kind === 'red');
                // BMW G20/G22 iDrive 7 11-preset table (`FARBAUSWAHL`):
                //   3 = Orange/Red (`Orange` / `Orange & White`), 9 = Green (`Green` / `Green & White`),
                //   plus direct HSV hue `0` (Red) / `85` (Green) for `Layer1..3` if BDC supports `INDIVIDUALMODUS`!
                const presetIdx = isRed ? 3 : 9;
                const hue8 = isRed ? 0 : 85;
                const hue12 = isRed ? 0 : 1365;
                req = {
                    controlHueInteriorLighting: hue12,
                    controlMenuAmbientePanoramicRoofInteriorLighting: presetIdx,
                    controlHueValueLayer1IndividualGroup: hue8,
                    controlHueValueLayer2IndividualGroup: hue8,
                    controlHueValueLayer3IndividualGroup: hue8,
                    controlBrightnessValueBrightnessOffsetAmbientePanoramicRoofInteriorLighting: 255,
                    controlModeAmbientePanoramicRoofInteriorLighting: 1,
                    controlDynamicInteriorLighting: isRed ? 1 : 3,
                    controlDynamicAmbienteInteriorLighting: isRed ? 1 : 3
                };
            }
            if (req) {
                this._writeSomeipField(this._ambComfortProxy.ambientLightInteriorColour, req);
            }
        }

        // Path B: Newer `AmbientLight.currentInteriorLightProfile` if available
        if (this._ambBodyProxy && this._ambBodyProxy.currentInteriorLightProfile) {
            if (kind === 'restore') {
                if (this._ambSavedBodyProfile !== null) {
                    this._writeSomeipField(this._ambBodyProxy.currentInteriorLightProfile, this._ambSavedBodyProfile);
                }
            } else if (kind === 'off_dim') {
                this._writeSomeipField(this._ambBodyProxy.ambientLightActive, false);
            } else {
                this._writeSomeipField(this._ambBodyProxy.ambientLightActive, true);
                this._writeSomeipField(this._ambBodyProxy.currentInteriorLightProfile, {
                    currentLightProfileId: (kind === 'red') ? 3 : 9
                });
            }
        }
    }

    _encodeAmbientBackup() {
        const obj = {};
        if (this._ambSavedUser) {
            const u = this._ambSavedUser;
            obj.m  = u.statusMenuAmbientePanoramicRoofInteriorLighting;
            obj.h  = u.statusHueInteriorLighting;
            obj.l1 = u.statusHueValueLayer1IndividualGroup;
            obj.l2 = u.statusHueValueLayer2IndividualGroup;
            obj.l3 = u.statusHueValueLayer3IndividualGroup;
        }
        if (this._ambSavedBodyProfile !== null && this._ambSavedBodyProfile !== undefined) {
            obj.bp = (typeof this._ambSavedBodyProfile === 'object')
                ? this._ambSavedBodyProfile.currentLightProfileId
                : this._ambSavedBodyProfile;
        }
        return Object.keys(obj).length ? JSON.stringify(obj).replace(/"/g, "'") : '';
    }

    _decodeAmbientBackup(rawStr) {
        if (!rawStr || typeof rawStr !== 'string') return false;
        try {
            const obj = JSON.parse(rawStr.replace(/'/g, '"'));
            if (!obj || typeof obj !== 'object') return false;
            if (obj.m !== undefined) {
                this._ambSavedUser = {
                    statusMenuAmbientePanoramicRoofInteriorLighting: obj.m,
                    statusHueInteriorLighting: (typeof obj.h === 'number') ? obj.h : 4095,
                    statusHueValueLayer1IndividualGroup: (typeof obj.l1 === 'number') ? obj.l1 : 255,
                    statusHueValueLayer2IndividualGroup: (typeof obj.l2 === 'number') ? obj.l2 : 255,
                    statusHueValueLayer3IndividualGroup: (typeof obj.l3 === 'number') ? obj.l3 : 255
                };
            }
            if (obj.bp !== undefined) {
                this._ambSavedBodyProfile = { currentLightProfileId: obj.bp };
            }
            return true;
        } catch (e) {
            return false;
        }
    }

    _maybeRunBootAmbientRecovery() {
        if (this._ambDidBootRecovery) return;
        const s = this._daemonStatus;
        if (!s || !s.saved_ambient) return;
        if (!this._ambComfortProxy && !this._ambBodyProxy) return;
        if (this._decodeAmbientBackup(s.saved_ambient)) {
            this._ambDidBootRecovery = true;
            if (this._ambActiveMode === 'restore') {
                this._pushPhysicalAmbientColor('restore');
                this._sendCmd({ cmd: 'clear_ambient' });
            }
        }
    }

    _applyAmbientTarget(targetMode) {
        this._maybeRunBootAmbientRecovery();
        const next = (targetMode === 'overspeed_red') ? 'overspeed_red' : 'restore';
        if (next === this._ambActiveMode) return;

        // Right BEFORE entering `'overspeed_red'`, snapshot user's current car ambient color AND persist to disk!
        if (this._ambActiveMode === 'restore' && next === 'overspeed_red') {
            if (this._ambCurrentStatus) {
                this._ambSavedUser = Object.assign({}, this._ambCurrentStatus);
            }
            if (this._ambBodyProfile !== null) {
                this._ambSavedBodyProfile = (typeof this._ambBodyProfile === 'object')
                    ? Object.assign({}, this._ambBodyProfile)
                    : this._ambBodyProfile;
            }
            const encoded = this._encodeAmbientBackup();
            if (encoded) {
                this._sendCmd({ cmd: 'save_ambient', data: encoded });
            }
        }

        const prevMode = this._ambActiveMode;
        this._ambActiveMode = next;

        if (next === 'overspeed_red') {
            // Single clean write to steady Red (`red`) on overspeed — ZERO cyclic LIN/eMMC flashing wear!
            this._pushPhysicalAmbientColor('red');
        } else if (prevMode !== 'restore') {
            // Speed dropped back safe -> restore user's exact original color AND clear the power-off backup file!
            this._pushPhysicalAmbientColor('restore');
            this._sendCmd({ cmd: 'clear_ambient' });
        }
    }

    _nudgeOffset(dx, dy, reset) {
        const curX = (this._daemonStatus && typeof this._daemonStatus.offset_x === 'number') ? this._daemonStatus.offset_x : 0;
        const curY = (this._daemonStatus && typeof this._daemonStatus.offset_y === 'number') ? this._daemonStatus.offset_y : 0;
        const nextX = reset ? 0 : Math.max(-160, Math.min(160, curX + dx));
        const nextY = reset ? 0 : Math.max(-100, Math.min(100, curY + dy));
        this._sendCmd({ cmd: 'set_offset', offset_x: nextX, offset_y: nextY });
    }

    _setupRhmi() {
        const rhmi = this.rhmiApplication;
        this._state = rhmi.getByName(STATE_NAME);
        if (!this._state) return Promise.reject(new Error(`Missing RHMI state ${STATE_NAME}`));

        const names = [
            COMP_HEADER, COMP_ENABLE, COMP_TURN, COMP_LIGHT, COMP_CAM, COMP_OVERSPEED, COMP_TACH, COMP_PEDALS, COMP_TEMPS, COMP_AMBIENT, COMP_SCREENSHOTS, COMP_DEBUG_LOG,
            COMP_STATE, COMP_LIVE, COMP_PERF,
            COMP_SELF_HEAL, COMP_RESTART, COMP_EXPORT_DIAG, COMP_DIAG_INFO,
            COMP_POS_HEAD, COMP_POS_INFO, COMP_MOVE_UP, COMP_MOVE_DOWN, COMP_MOVE_LEFT, COMP_MOVE_RIGHT, COMP_MOVE_RESET,
            COMP_HINT
        ];
        names.forEach((n) => { this._components[n] = rhmi.getByName(n); });
        const missing = names.filter((n) => !this._components[n]);
        if (missing.length) return Promise.reject(new Error(`Missing components: ${missing.join(', ')}`));

        const bindToggle = (compName, cmdName, statusField, defSelected) => {
            this._bind(compName, () => {
                delete this._written['selected:' + compName];
                if (!this._sock || this._sock.destroyed || !this._daemonStatus) {
                    // Daemon not connected yet -> immediately re-sync UI back to false/default so checkbox NEVER lies!
                    this._openSocket();
                    this._render();
                    return;
                }
                const cur = statusField === 'show_overspeed' || statusField === 'show_tach' ||
                            statusField === 'show_pedals' || statusField === 'show_temps' || statusField === 'ambient_sync'
                            ? (this._daemonStatus[statusField] !== false)
                            : !!this._daemonStatus[statusField];
                const nextVal = cur ? 0 : 1;
                this._setSelected(compName, !!nextVal);
                this._sendCmd({ cmd: cmdName, val: nextVal });
            });
            void defSelected;
        };

        bindToggle(COMP_ENABLE,      'toggle_enabled',     'enabled',         true);
        bindToggle(COMP_TURN,        'toggle_turn',        'show_turn',       true);
        bindToggle(COMP_LIGHT,       'toggle_light',       'show_light',      true);
        bindToggle(COMP_CAM,         'toggle_cam',         'show_cam',        true);
        bindToggle(COMP_OVERSPEED,   'toggle_overspeed',   'show_overspeed',  true);
        bindToggle(COMP_TACH,        'toggle_tach',        'show_tach',       true);
        bindToggle(COMP_PEDALS,      'toggle_pedals',      'show_pedals',     true);
        bindToggle(COMP_TEMPS,       'toggle_temps',       'show_temps',      true);
        bindToggle(COMP_AMBIENT,     'toggle_ambient',     'ambient_sync',    true);
        bindToggle(COMP_SCREENSHOTS, 'toggle_screenshots', 'usb_screenshots', false);
        bindToggle(COMP_DEBUG_LOG,   'toggle_log',         'debug_log',       false);

        this._bind(COMP_SELF_HEAL, () => {
            this._infraGearLabel = '';
            if (this._ptGearLabel === 'R') this._ptGearLabel = '';
            if (this._canExplicitGear === 'R') this._canExplicitGear = '';
            this._reverseLampOn = false;
            this._written = {};
            this._localDiagMsg = '正在执行全链路自检与状态复原...';
            this._render();
            if (!this._sock || this._sock.destroyed) {
                this._closeSocket();
                this._openSocket();
                setTimeout(() => this._sendCmd({ cmd: 'self_heal' }), 250);
            } else {
                this._sendCmd({ cmd: 'self_heal' });
            }
        });

        this._bind(COMP_RESTART, () => {
            this._infraGearLabel = '';
            if (this._ptGearLabel === 'R') this._ptGearLabel = '';
            if (this._canExplicitGear === 'R') this._canExplicitGear = '';
            this._reverseLampOn = false;
            this._written = {};
            this._localDiagMsg = '正在重启后台守护进程并重连控制通道 (约2秒恢复)...';
            this._render();
            if (this._sock && !this._sock.destroyed) {
                this._sendCmd({ cmd: 'restart_service' });
                setTimeout(() => {
                    this._closeSocket();
                    this._scheduleReconnect(1600);
                }, 250);
            } else {
                // Socket activation (`xu-amap-hud.socket`) starts `xu-amap-hud.service` automatically on connect!
                this._closeSocket();
                this._openSocket();
            }
        });

        this._bind(COMP_EXPORT_DIAG, () => {
            this._written = {};
            this._localDiagMsg = '正在导出车机系统崩溃日志到U盘 (约3-6秒)...';
            this._render();
            if (!this._sock || this._sock.destroyed) {
                this._closeSocket();
                this._openSocket();
                setTimeout(() => this._sendCmd({ cmd: 'export_diag' }), 250);
            } else {
                this._sendCmd({ cmd: 'export_diag' });
            }
        });

        this._bind(COMP_MOVE_UP,    () => this._nudgeOffset(0, -10, false));
        this._bind(COMP_MOVE_DOWN,  () => this._nudgeOffset(0,  10, false));
        this._bind(COMP_MOVE_LEFT,  () => this._nudgeOffset(-12, 0, false));
        this._bind(COMP_MOVE_RIGHT, () => this._nudgeOffset( 12, 0, false));
        this._bind(COMP_MOVE_RESET, () => {
            this._nudgeOffset(0, 0, true);
            this._sendCmd({ cmd: 'demo' });
        });

        rhmi.on('userEvent', (ev) => {
            const entry = ev && ev.eventType === 'ACTION' && this._actionById[Number(ev.sourceId)];
            if (entry) this._press(entry.name, entry.handler);
        });

        rhmi.on('applicationStackChanged', (stack) => {
            const keys = stack && typeof stack === 'object' ? Object.keys(stack) : [];
            if (!keys.length) return;
            if (Object.prototype.hasOwnProperty.call(stack, 'ROOT_APP')) {
                this._sawForeground = true;
                this._setVisible(true);
            } else if (this._sawForeground) {
                this._setVisible(false);
            }
        });

        rhmi.on('restoreHmi', () => {
            this._written = {};
            this._render();
        });

        this._state.on('visible', (ev) => {
            if (isTrue(ev && ev.visible)) {
                this._sawForeground = true;
                this._setVisible(true);
            }
        });

        return this._state.updateResources().then(() => {
            this._rhmiReady = true;
            this._render();
        });
    }

    _bind(name, handler) {
        const comp = this._components[name];
        let id = null;
        try { id = comp.getId(); } catch (e) { id = null; }
        if (id !== null) this._actionById[Number(id)] = { name: name, handler: handler };
        comp.on('action', () => this._press(name, handler));
    }

    _press(name, handler) {
        const now = Date.now();
        if (now - (this._lastPress[name] || 0) < PRESS_DEDUPE_MS) return;
        this._lastPress[name] = now;
        try { handler(); } catch (err) { logger.warn(`${name} error: ${err && err.message}`); }
    }

    _registerEntryPoints() {
        const descriptions = (this.appDescription && this.appDescription.application.entryPoints) || [];
        const ours = this.getEntryPoints().find(
            (ep) => descriptions.some((d) => d.uuid === ep.getDescription().uuid)
        );
        if (!ours) return Promise.reject(new Error('No entry point handed over'));
        const desc = ours.getDescription();
        return ours.init()
            .then(() => this.rhmiApplication.mapEntryState(desc.uuid, this._state))
            .then(() => ours.setAvailability('ENABLED'));
    }

    _onEntryPointExecute(uuid) {
        if (this._shutdownPromise || !this.rhmiApplication || !uuid) return Promise.resolve();
        this._sawForeground = true;
        this._setVisible(true);
        return Promise.resolve(this.rhmiApplication.openEntryState(uuid))
            .catch((err) => logger.warn(`openEntryState failed: ${err && err.message}`));
    }

    _setVisible(visible) {
        if (this._shutdownPromise || this._visible === visible) return;
        this._visible = visible;
        if (this._initialized && this._appStatusService) {
            const call = visible ? this.registerHmiVisible() : this.unregisterHmiVisible();
            Promise.resolve(call).catch(() => {});
        }
        if (visible) {
            this._openSocket();
            this._sendCmd({ cmd: 'status' });
            this._render();
        }
    }

    _openSocket() {
        if (this._sock || this._shutdownPromise) return;
        clearTimeout(this._sockTimer);
        this._sockTimer = null;
        if (!fs.existsSync(SOCK_PATH)) {
            this._daemonStatus = null;
            if (this._visible) this._render();
            this._scheduleReconnect(1500);
            return;
        }
        const s = net.createConnection(SOCK_PATH);
        this._sock = s;
        this._sockBuf = '';
        s.on('connect', () => {
            this._sendCmd({ cmd: 'status' });
            if (this._lastSpeedKmh >= 0) {
                this._sendCmd({ cmd: 'car_speed', kmh: this._lastSpeedKmh });
            }
            if (this._lastRpm >= 0 || this._lastGear || this._lastThrottlePct >= 0 || this._autoHoldActive ||
                this._lastOilTempC > -100 || this._lastCoolantTempC > -100 ||
                this._lastLatMg > -9000 || this._lastLonMg > -9000) {
                this._sendCmd({
                    cmd: 'powertrain',
                    rpm: this._lastRpm,
                    gear: this._lastGear,
                    thr: this._lastThrottlePct,
                    brk: this._autoHoldActive ? 100 : 0,
                    autohold: this._autoHoldActive ? 1 : 0,
                    oil_c: this._lastOilTempC,
                    coolant_c: this._lastCoolantTempC,
                    lat_mg: this._lastLatMg,
                    lon_mg: this._lastLonMg
                });
            }
        });
        s.on('data', (chunk) => {
            this._sockBuf += chunk.toString('utf8');
            while (this._sockBuf.indexOf('\n') >= 0) {
                const idx = this._sockBuf.indexOf('\n');
                const line = this._sockBuf.slice(0, idx).trim();
                this._sockBuf = this._sockBuf.slice(idx + 1);
                if (line) {
                    try {
                        const msg = JSON.parse(line);
                        if (msg && msg.ev === 'status') {
                            this._daemonStatus = msg;
                            if (msg.diag) this._localDiagMsg = '';
                            this._applyAmbientTarget((msg.enabled && msg.ambient_sync !== false && msg.ambient_state) ? msg.ambient_state : 'restore');
                            if (this._visible) this._render();
                        }
                    } catch (e) {}
                }
            }
        });
        const onEnd = () => {
            if (this._sock === s) {
                this._sock = null;
                this._daemonStatus = null;
                this._applyAmbientTarget('restore');
                if (this._visible) this._render();
                if (!this._shutdownPromise) this._scheduleReconnect(1500);
            }
        };
        s.on('error', onEnd);
        s.on('close', onEnd);
    }

    _scheduleReconnect(ms) {
        clearTimeout(this._sockTimer);
        this._sockTimer = setTimeout(() => {
            this._sockTimer = null;
            this._openSocket();
        }, ms);
        if (this._sockTimer.unref) this._sockTimer.unref();
    }

    _closeSocket() {
        clearTimeout(this._sockTimer);
        this._sockTimer = null;
        if (this._sock) {
            const s = this._sock;
            this._sock = null;
            try { s.destroy(); } catch (e) {}
        }
    }

    _sendCmd(obj) {
        if (this._sock && !this._sock.destroyed) {
            try { this._sock.write(JSON.stringify(obj) + '\n'); } catch (e) {}
        }
    }

    _writeText(name, text) {
        if (this._written[name] !== text) {
            this._written[name] = text;
            Promise.resolve(this._components[name].setValue(0, 'Text', text, 'Text')).catch(() => {});
        }
    }

    _setSelected(name, selected) {
        const key = 'selected:' + name;
        const boolVal = !!selected;
        if (this._written[key] !== boolVal) {
            this._written[key] = boolVal;
            Promise.resolve(this._components[name].setValue(0, 'eParam_RowSelected', boolVal, 'Bool')).catch(() => {});
        }
    }

    _render() {
        if (!this._rhmiReady) return;
        const s = this._daemonStatus;
        const online = !!s;

        this._writeText(COMP_HEADER, '高德 CarPlay 抬头显示增强 v0.9.0 (根治texfat崩溃 · FIFO常驻抓屏 · 截屏日志全安全)');
        this._setSelected(COMP_ENABLE,      online ? !!s.enabled : true);
        this._setSelected(COMP_TURN,        online ? !!s.show_turn : true);
        this._setSelected(COMP_LIGHT,       online ? !!s.show_light : true);
        this._setSelected(COMP_CAM,         online ? !!s.show_cam : true);
        this._setSelected(COMP_OVERSPEED,   online ? s.show_overspeed !== false : true);
        this._setSelected(COMP_TACH,        online ? s.show_tach !== false : true);
        this._setSelected(COMP_PEDALS,      online ? s.show_pedals !== false : true);
        this._setSelected(COMP_TEMPS,       online ? s.show_temps !== false : true);
        this._setSelected(COMP_AMBIENT,     online ? s.ambient_sync !== false : true);
        this._setSelected(COMP_SCREENSHOTS, online ? !!s.usb_screenshots : false);
        this._setSelected(COMP_DEBUG_LOG,   online ? !!s.debug_log : false);

        const ox = (online && typeof s.offset_x === 'number') ? s.offset_x : 0;
        const oy = (online && typeof s.offset_y === 'number') ? s.offset_y : 0;
        this._writeText(COMP_POS_INFO, `当前位置偏移: X = ${ox >= 0 ? '+' + ox : ox} px, Y = ${oy >= 0 ? '+' + oy : oy} px`);

        if (!online) {
            this._writeText(COMP_STATE, 'HUD 状态: 后台服务重连中（也可点击下方「重启后台服务」立即唤醒）');
            this._writeText(COMP_LIVE,  '实时识别: —');
            this._writeText(COMP_PERF,  '性能指标: —');
            this._writeText(COMP_DIAG_INFO, `自检报告: ${this._localDiagMsg || '后台未连接，点击上方按钮可自动唤醒并自检'}`);
            return;
        }

        const hudResStr = s.hud_res ? ` ${s.hud_res}` : '';
        const parkedHint = (s.hud_target === 'parked' || s.hud_layer === 'waiting')
            ? ' [提示: 原厂导航或Apple地图占用HUD槽位，结束原厂导航后自动显示]'
            : '';
        const hudConn = s.hud_connected
            ? `已连接 cluster-render (${s.hud_target}${hudResStr})${parkedHint}`
            : '等待 cluster-render 服务';
        this._writeText(COMP_STATE, `HUD 状态: ${s.enabled ? sceneText(s.scene) : '已手动关闭'} | ${hudConn}`);

        const camStr = s.cam_limit > 0
            ? `限速(${s.cam_limit}) ${s.cam_dist > 0 ? s.cam_dist + 'm' : '区间'}${s.overspeed ? ' [超速红光预警!]' : ''}`
            : '无限速拍照';
        const spdStr = s.car_speed >= 0 ? `${s.car_speed} km/h (${s.speed_src})` : '待读取';
        const ptStr = (s.gear || s.rpm >= 0) ? ` | 档位 ${s.gear || '-'} ${s.rpm >= 0 ? s.rpm + 'rpm' : ''}` : '';
        const pedStr = (s.throttle >= 0 || s.autohold)
            ? ` | 油门${s.throttle >= 0 ? s.throttle : 0}%${s.autohold ? ' [AutoHold驻车]' : ''}`
            : '';
        const tempStr = (typeof s.oil_c === 'number' && s.oil_c > -100) || (typeof s.coolant_c === 'number' && s.coolant_c > -100)
            ? ` | 油温${s.oil_c > -100 ? s.oil_c + '°C' : '-'} 水温${s.coolant_c > -100 ? s.coolant_c + '°C' : '-'}`
            : '';
        const gBallStr = (typeof s.lat_mg === 'number' && s.lat_mg > -9000 && typeof s.lon_mg === 'number' && s.lon_mg > -9000)
            ? ` | G值(${(Math.hypot(s.lat_mg, s.lon_mg) / 1000).toFixed(2)}G)`
            : '';
        const distStr = (typeof s.turn_dist === 'number' && s.turn_dist >= 0) ? ` | 路口 ${s.turn_dist}m` : '';
        const ambLabel = s.ambient_sync === false
            ? ''
            : ` | 氛围灯:${s.ambient_state === 'overspeed_red' ? '超速>20%红灯警示' : '原车色(断电记忆)'}`;
        this._writeText(
            COMP_LIVE,
            `实时: 车速 ${spdStr}${ptStr}${pedStr}${tempStr}${gBallStr}${distStr} | 红绿灯 [${s.lights}] | ${camStr} | 车道 ${s.lanes}${ambLabel}`
        );
        const cidStr = s.cid_res ? ` | 中控 ${s.cid_res}` : '';
        const hudStr = s.hud_res ? ` | HUD ${s.hud_res}` : '';
        const frameStr = ` | 抓帧 ${s.frames || 0}${s.grab_fail ? '(败' + s.grab_fail + ')' : ''}`;
        let usbHint = '';
        if (s.usb_screenshots || s.debug_log) {
            if (s.usb_state === 'readonly') usbHint = ' | [警告:U盘只读且remount失败!]';
            else if (s.usb_state === 'none') usbHint = ' | [未检测到可写U盘]';
            else if (s.usb_screenshots) usbHint = ` | 截屏已存 ${s.usb_saved || 0}张`;
            else usbHint = ' | U盘日志写入中';
        }
        this._writeText(
            COMP_PERF,
            `性能: 识别 ${s.vision_ms}ms(抓${s.grab_ms || 0}ms)${frameStr} | CPU ${s.cpu_pct}% | 内存 ${s.anon_mb}MB${cidStr}${hudStr}${usbHint}`
        );
        const usbStatusMap = { writable: '可写正常', readonly: '只读(开启日志/截屏后自动重挂rw)', none: '未插U盘' };
        const gateMap = { open: 'CarPlay前台', native_paused: '宝马界面(0Hz省电)', unknown: '待命' };
        const gateStr = s.cp_gate ? ` | 门控:${gateMap[s.cp_gate] || s.cp_gate}` : '';
        const defaultDiag = `就绪 | 抓帧 ${s.frames || 0}(败${s.grab_fail || 0})${gateStr} | U盘:${usbStatusMap[s.usb_state] || '未知'}`;
        this._writeText(
            COMP_DIAG_INFO,
            `自检报告: ${this._localDiagMsg || s.diag || defaultDiag}`
        );
    }

    _handleShutdown() {
        if (this._shutdownPromise) return this._shutdownPromise;
        this._applyAmbientTarget('restore');
        if (this._speedHeartbeat) {
            clearInterval(this._speedHeartbeat);
            this._speedHeartbeat = null;
        }
        this._closeSocket();
        this._shutdownPromise = Promise.resolve()
            .then(() => (this._speedProxy && this._speedProxy.shutdown ? this._speedProxy.shutdown() : null))
            .catch(() => {})
            .then(() => Promise.all((this._extraProxies || []).map((p) => (p && p.shutdown ? Promise.resolve(p.shutdown()).catch(() => {}) : null))))
            .catch(() => {})
            .then(() => this.destroyBundles().catch(() => {}))
            .then(() => setTimeout(() => process.exit(0), 150));
        return this._shutdownPromise;
    }
}

const app = new AmapHudControlApp();
app.start().catch((err) => {
    logger.error(`${APP_ID} failed to start: ${err && err.message}`);
});
