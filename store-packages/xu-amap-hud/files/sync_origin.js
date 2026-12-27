'use strict';
const fs = require('fs');
const cp = require('child_process');

const APP_ID = 'xu_amap_hud';
const TOOL_ID = 'xu-amap-hud';
const ORIGINS_FILE = '/var/opt/mgu-updater/state/origins.json';
const MOUNTS_FILE = '/proc/mounts';

function readJson(p) {
    try {
        const v = JSON.parse(fs.readFileSync(p, 'utf8'));
        return v && typeof v === 'object' && !Array.isArray(v) ? v : null;
    } catch (e) {
        return null;
    }
}

function appInstalled() {
    try {
        if (fs.existsSync('/var/opt/public/oap/entries/' + APP_ID + '.json')) return true;
        const reg = readJson('/var/opt/public/oap/app-registry.json');
        if (reg && ((reg.applications && reg.applications[APP_ID]) || reg[APP_ID])) return true;
    } catch (e) {}
    return false;
}

function detectUsbSourceId() {
    try {
        const txt = fs.readFileSync(MOUNTS_FILE, 'utf8');
        for (const line of txt.split('\n')) {
            const parts = line.split(' ');
            if (parts.length >= 2 && parts[1].indexOf('/media/') === 0) {
                const mnt = parts[1].replace(/\\040/g, ' ');
                const rest = mnt.slice('/media/'.length);
                if (rest && rest.indexOf('/') < 0) {
                    if (fs.existsSync(mnt + '/mgu-repo/xu-amap-tools/catalog.json')) {
                        return 'usb:' + rest + '/mgu-repo/xu-amap-tools';
                    }
                }
            }
        }
    } catch (e) {}
    return null;
}

try {
    if (!appInstalled()) process.exit(0);
    const origins = readJson(ORIGINS_FILE) || {};
    const toolOrig = origins[TOOL_ID];
    const appOrig = origins[APP_ID];
    const usbSrc = detectUsbSourceId();
    const targetSrc = usbSrc || (toolOrig && typeof toolOrig.source === 'string' && toolOrig.source.indexOf('github:') !== 0 ? toolOrig.source : null);

    if (targetSrc) {
        const badApp = !appOrig || typeof appOrig !== 'object' || !appOrig.source || appOrig.source.indexOf('github:') === 0;
        const badTool = !toolOrig || typeof toolOrig !== 'object' || !toolOrig.source || toolOrig.source.indexOf('github:') === 0;
        if (badApp || badTool) {
            if (badTool) {
                origins[TOOL_ID] = Object.assign({}, toolOrig || {}, {
                    source: targetSrc,
                    requires: { 'mgu-deploy': '0.8.0', 'cluster-render': '0.9.0' },
                });
            }
            if (badApp) {
                origins[APP_ID] = {
                    source: targetSrc,
                    requires: { 'mgu-deploy': '0.8.0', 'xu-amap-hud': '0.8.0', 'cluster-render': '0.9.0' },
                };
            }
            const tmp = ORIGINS_FILE + '.xah.' + process.pid;
            fs.writeFileSync(tmp, JSON.stringify(origins, null, 2) + '\n', { mode: 0o600 });
            fs.renameSync(tmp, ORIGINS_FILE);
        }
    }
} catch (e) {
    // Non-fatal: never block tool activation
}
