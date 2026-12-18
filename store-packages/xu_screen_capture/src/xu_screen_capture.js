'use strict';
const APP_ID = 'xu_screen_capture';
const VERSION = '0.1.4';
const fs = require('fs');
const net = require('net');
const OnlineApp = require('oap-sdk/src/core/OnlineApp.js');
const logging = require('oap-sdk/src/logging/logging');

const logger = logging.getSDKLogger();

const SOCK_PATH = '/dev/shm/xu-screen-capture/ctl.sock';
const STATE_NAME = 'ST_OnlineApps_XuScreenCapture';
const COMP_HEADER = 'xscHeader';
const COMP_ENABLE = 'xscEnable';
const COMP_INTERVAL = 'xscInterval';
const COMP_STATE = 'xscState';
const COMP_USB = 'xscUsb';
const COMP_FRAMES = 'xscFrames';
const COMP_PERF = 'xscPerf';
const COMP_SYSMEM = 'xscSysMem';
const COMP_SESSION = 'xscSession';

const INTERVAL_VALUES = [1.0, 2.0, 5.0, 0.5];
const PRESS_DEDUPE_MS = 350;

function isTrue(raw) {
    return raw === true || raw === 'true' || raw === 1 || raw === '1';
}

function stateLabel(s) {
    if (!s) return '连接后台服务中...';
    if (!s.enabled || s.state === 'disabled') return '已关闭（不采集）';
    switch (s.state) {
        case 'capturing': return '正在采集中 -> U盘';
        case 'waiting_usb': return '待机中（插入U盘自动开始）';
        case 'waiting_display': return '启动缓冲/屏幕未就绪，自动等待中...';
        case 'yield_hud': return '自动让路给高德HUD服务（避免双路抓屏冲突）';
        case 'paused_low_mem': return '车机内存繁忙，自动让路暂停中...';
        case 'paused_marker': return '已暂停（U盘存在 STOP_CAPTURE）';
        case 'usb_full': return '已暂停（U盘剩余空间不足 200MB）';
        case 'tripped': return '熔断保护已触发: ' + (s.trip_reason || '资源超限');
        default: return String(s.state || '未知');
    }
}

class ScreenCaptureApp extends OnlineApp {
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

        this.on('initialized', () => {
            this._appInitialized()
                .catch((err) => logger.error(`${APP_ID} init failed: ${err && err.message}`));
        });
        this.on('shutdown', (reason) => this._handleShutdown(reason));
        this.on('error', (err) => logger.warn(`OnlineApp error: ${err && err.message}`));
        this.on('entryPointExecute', (uuid) => this._onEntryPointExecute(uuid));
        this.on('changeVisibility', (data) => {
            if (data && data.visible === false) {
                this._setVisible(false);
            }
        });
    }

    _appInitialized() {
        logger.info(`${APP_ID} v${VERSION} starting`);
        if (!this.rhmiApplication) {
            return this.initialized();
        }
        const fg = this._startedForeground();
        return this._setupRhmi()
            .then(() => this._registerEntryPoints())
            .then(() => {
                if (fg) this.registerActive();
                return this.initialized();
            })
            .then(() => {
                if (fg) {
                    this._sawForeground = true;
                    this._setVisible(true);
                }
                const lastUuid = this.getLastExecutedEntryPointUuid && this.getLastExecutedEntryPointUuid();
                return lastUuid ? this._onEntryPointExecute(lastUuid) : undefined;
            });
    }

    _startedForeground() {
        const REASONS = ['ENTRY_POINT', 'LUM', 'BOOKMARK', 'START_WIDGET', 'TRIGGER_HMI', 'SPEECH_COMMAND'];
        const data = this.getVisibilityData && this.getVisibilityData();
        const reason = (data && data.reason) || this.startReason;
        return REASONS.indexOf(reason) >= 0;
    }

    _setupRhmi() {
        const rhmi = this.rhmiApplication;
        this._state = rhmi.getByName(STATE_NAME);
        if (!this._state) {
            return Promise.reject(new Error(`Missing RHMI state ${STATE_NAME}`));
        }
        const names = [
            COMP_HEADER, COMP_ENABLE, COMP_INTERVAL,
            COMP_STATE, COMP_USB, COMP_FRAMES, COMP_PERF, COMP_SYSMEM, COMP_SESSION
        ];
        names.forEach((n) => { this._components[n] = rhmi.getByName(n); });
        const missing = names.filter((n) => !this._components[n]);
        if (missing.length) {
            return Promise.reject(new Error(`Missing components: ${missing.join(', ')}`));
        }

        this._bind(COMP_ENABLE, () => {
            delete this._written['selected:' + COMP_ENABLE];
            this._sendCmd({ cmd: 'toggle' });
        });

        this._components[COMP_INTERVAL].on('action', (ev) => this._press(COMP_INTERVAL, () => {
            delete this._written['cell:' + COMP_INTERVAL + ':SelectedItem'];
            const idx = (ev && typeof ev.row === 'number') ? ev.row : 0;
            const sec = INTERVAL_VALUES[idx] || 1.0;
            this._sendCmd({ cmd: 'set_interval', interval_sec: sec });
        }));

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
            const vis = isTrue(ev && ev.visible);
            if (vis) {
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
            const reports = visible
                ? [this.registerActive(), this.registerHmiVisible()]
                : [this.unregisterHmiVisible(), this.registerInactive()];
            reports.forEach((r) => Promise.resolve(r).catch(() => {}));
        }
        if (visible) {
            this._openSocket();
            this._render();
        } else {
            this._closeSocket();
        }
    }

    _openSocket() {
        if (this._sock || !this._visible) return;
        clearTimeout(this._sockTimer);
        this._sockTimer = null;
        if (!fs.existsSync(SOCK_PATH)) {
            this._daemonStatus = null;
            this._render();
            this._scheduleReconnect(1500);
            return;
        }
        const s = net.createConnection(SOCK_PATH);
        this._sock = s;
        this._sockBuf = '';
        s.on('connect', () => {
            this._sendCmd({ cmd: 'status' });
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
                            this._render();
                        }
                    } catch (e) { /* ignore malformed line */ }
                }
            }
        });
        const onEnd = () => {
            if (this._sock === s) {
                this._sock = null;
                this._daemonStatus = null;
                this._render();
                if (this._visible) this._scheduleReconnect(1500);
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
            try {
                this._sock.write(JSON.stringify(obj) + '\n');
            } catch (e) {}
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

    _setDropdownIdx(name, idx) {
        const key = 'cell:' + name + ':SelectedItem';
        if (this._written[key] !== idx) {
            this._written[key] = idx;
            Promise.resolve(this._components[name].setValue('SelectedItem', idx, 'UInt')).catch(() => {});
        }
    }

    _render() {
        if (!this._rhmiReady) return;
        const s = this._daemonStatus;
        const online = !!s;

        this._writeText(COMP_HEADER, '自动抓屏与性能遥测 (全部数据直存 U 盘)');
        this._writeText(COMP_ENABLE, '插入 U 盘自动每秒截屏并记录性能');
        this._setSelected(COMP_ENABLE, online ? !!s.enabled : true);

        const iv = online ? Number(s.interval_sec || 1.0) : 1.0;
        const ivIdx = Math.max(0, INTERVAL_VALUES.indexOf(iv));
        this._setDropdownIdx(COMP_INTERVAL, ivIdx);

        if (!online) {
            this._writeText(COMP_STATE, '运行状态: 后台服务未启动（若刚安装请重启一次车机）');
            this._writeText(COMP_USB, 'U 盘状态: —');
            this._writeText(COMP_FRAMES, '本次已存: —');
            this._writeText(COMP_PERF, 'CPU 占用: —');
            this._writeText(COMP_SYSMEM, '内存指标: —');
            this._writeText(COMP_SESSION, '存储目录: /media/<U盘名>/bmw_captures/');
            return;
        }

        this._writeText(COMP_STATE, '运行状态: ' + stateLabel(s));
        this._writeText(
            COMP_USB,
            s.usb_label
                ? `U 盘状态: ${s.usb_label} (可用空间 ${s.usb_free_mb} MB)`
                : 'U 盘状态: 未检测到 U 盘（插上即自动开始）'
        );
        this._writeText(
            COMP_FRAMES,
            `本次已存: ${s.frames_saved} 张 (单张 ${s.last_size_kb} KB, 耗时 ${s.last_grab_ms} ms, 失败 ${s.frames_failed})`
        );
        this._writeText(
            COMP_PERF,
            `CPU (5秒均值): 本程序 ${s.self_cpu_pct}% (保护线60%) | 整车 ${s.sys_cpu_pct}% | 负载 ${s.sys_loadavg}`
        );
        this._writeText(
            COMP_SYSMEM,
            `内存指标: 私有堆 ${s.tree_anon_mb || s.tree_rss_mb} MB (保护线150MB) | 整车可用 ${s.sys_mem_avail_mb} MB`
        );
        this._writeText(
            COMP_SESSION,
            s.session_dir ? `存储目录: ${s.session_dir}` : '存储目录: /media/<U盘名>/bmw_captures/'
        );
    }

    _handleShutdown() {
        if (this._shutdownPromise) return this._shutdownPromise;
        this._closeSocket();
        this._shutdownPromise = Promise.resolve()
            .then(() => this.destroyBundles().catch(() => {}))
            .then(() => process.exit(0));
        return this._shutdownPromise;
    }
}

const app = new ScreenCaptureApp();
app.start().catch((err) => {
    logger.error(`${APP_ID} failed to start: ${err && err.message}`);
});
