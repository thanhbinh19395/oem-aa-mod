(function () {
    'use strict';
    if (window.VMHudOsd || typeof systemApp !== 'function') { return; }

    var APP_NAME = '_vmHudOsd';
    var WS_URL = 'ws://127.0.0.1:8986/ws/';
    var ICON_URL = '../../data_persist/vmhud-osd/icons/';
    var EDGE = 12;
    var RECONNECT_MS = 1500;
    var UI_TICK_MS = 1000;

    var MODE_NAMES = ['T\u1eaft', 'Ki\u1ec3u 1', 'Ki\u1ec3u 2', 'Ki\u1ec3u 3', 'Ki\u1ec3u 4', 'Ki\u1ec3u 5'];
    var OP_LEVELS = [100, 85, 70, 50];
    var TOL_LEVELS = [0, 2, 3, 5, 10];
    var TPMS_MODES = ['T\u1eaft', 'Lu\u00f4n hi\u1ec7n', 'C\u1ea3nh b\u00e1o'];
    var TPMS_UNITS = ['PSI', 'Bar', 'kPa'];
    var TPMS_TEMPS = ['\u00b0C', '\u00b0F'];
    var WHEEL_CODES = ['FL', 'FR', 'RL', 'RR'];
    var WHEEL_NAMES = ['Tr\u01b0\u1edbc Tr\u00e1i', 'Tr\u01b0\u1edbc Ph\u1ea3i', 'Sau Tr\u00e1i', 'Sau Ph\u1ea3i'];

    var prefs = {
        m: 1,
        x: 610,
        y: 24,
        op: 100,
        sp: 1,
        ln: 1,
        cam: 0,
        la: 0,
        tol: 0,
        dbg: 0,
        rev: 0
    };

    var tpmsPrefs = {
        tm: 1,
        tx: 16,
        ty: 24,
        tu: 0,
        tt: 0,
        tmin: 18,
        tmax: 32,
        ttmax: 70
    };

    var tpmsState = {
        e: 0,
        c: 0,
        sc: 0,
        nm: '',
        mac: '',
        sw: 0,
        w: [[-1, -128, 0, 0], [-1, -128, 0, 0], [-1, -128, 0, 0], [-1, -128, 0, 0]],
        sd: []
    };

    var TPMS_PREVIEW_STATE = {
        e: 1,
        c: 1,
        sc: 0,
        nm: 'C33-Demo',
        mac: '00:11:22:33:44:55',
        sw: 0,
        w: [[230, 34, 0, 2], [235, 35, 0, 2], [165, 38, 0, 2], [230, 34, 0, 2]],
        sd: []
    };

    var liveState = {
        c: 0,
        lim: 0,
        spd: -1,
        ov: 0,
        st1: 0,
        st2: 0,
        nlim: 0,
        nd: 0,
        u1: 0,
        u1d: 0,
        u2: 0,
        u2d: 0,
        nav: 0,
        ni: 0,
        ndi: 0,
        ln: []
    };

    var PREVIEW_STATE = {
        c: 1,
        lim: 60,
        spd: 52,
        ov: 0,
        st1: 0x10,
        st2: 0x14,
        nlim: 80,
        nd: 200,
        u1: 0x22,
        u1d: 400,
        u2: 0,
        u2d: 0,
        nav: 1,
        ni: 2,
        ndi: 350,
        ln: [49, 1, 33, 51]
    };

    var ready = false;
    var pending = false;
    var tpmsPending = false;
    var revSeq = 0;
    var vmRev = 0;
    var tpmsRev = 0;
    var ws = null;
    var reconnectTimer = null;
    var uiTimer = null;

    var cssEl = null;
    var bubbleEl = null;
    var bubbleKey = '';
    var drawnX = -9999;
    var drawnY = -9999;
    var drawnOp = -1;

    var tpmsEl = null;
    var tpmsKey = '';
    var tpmsDrawnX = -9999;
    var tpmsDrawnY = -9999;
    var tpmsDrawnOp = -1;

    var overEl = null;
    var overShown = false;

    var panelEl = null;
    var doneBarEl = null;
    var statusEl = null;
    var tabVmEl = null;
    var tabTpmsEl = null;
    var tabVmBtn = null;
    var tabTpmsBtn = null;
    var previewBtnRef = null;
    var backBtnRef = null;
    var activeTab = 0; // 0 = VietMap, 1 = TPMS
    var focusIdx = 0;
    var controls = [];
    var vmControls = [];
    var tpmsControls = [];
    var modeBtns = [];
    var opBtns = [];
    var tolBtns = [];
    var toggleBtns = [];

    var wheelCards = [];
    var tmBtns = [];
    var tuBtns = [];
    var ttBtns = [];
    var thrValEls = [];
    var scanBtnRef = null;
    var swapBtnRef = null;
    var forgetBtnRef = null;
    var scanListEl = null;
    var scanBtns = [];
    var scanKey = '';
    var swapMode = false;
    var swapFirst = -1;
    var tpmsSeen = false;
    var lastSwapSeq = 0;
    var swapNotice = '';
    var swapNoticeUntil = 0;

    var panelOpen = false;
    var previewMode = false;
    var openedApp = null;
    var openedCtx = null;
    var controllerHooks = [];
    var lastInput = '';
    var lastInputAt = 0;

    var drag = null;
    var lastTouchAt = 0;

    function el(tag, cls, text, parent) {
        var node = document.createElement(tag);
        if (cls) { node.className = cls; }
        if (text !== null && text !== undefined) { node.textContent = text; }
        if (parent) { parent.appendChild(node); }
        return node;
    }

    function iconImg(name, cls, parent) {
        var img = el('img', cls, null, parent);
        img.src = ICON_URL + name + '.png';
        img.alt = '';
        return img;
    }

    function hex2(n) {
        var s = (n & 255).toString(16);
        return s.length < 2 ? ('0' + s) : s;
    }

    function fmtDist(meters) {
        var m = Number(meters) || 0;
        if (m <= 0 || m > 500) { return ''; }
        if (m <= 50) { return '50m'; }
        if (m <= 100) { return '100m'; }
        if (m <= 300) { return '300m'; }
        return '500m';
    }

    function fmtNavDist(meters) {
        var m = Number(meters) || 0;
        if (m <= 0) { return ''; }
        if (m >= 1000) {
            var km = Math.round(m / 100) / 10;
            return km + 'km';
        }
        return m + 'm';
    }

    function navIconName(iconId) {
        switch (iconId) {
        case 2: return 'nav_left';
        case 3: return 'nav_right';
        case 4: return 'nav_slight_left';
        case 5: return 'nav_slight_right';
        case 8: return 'nav_dest';
        case 9: return 'nav_sharp_right';
        case 11: return 'nav_sharp_left';
        case 13: return 'nav_uturn';
        case 14: return 'nav_fork_right';
        case 15: return 'nav_fork_left';
        case 16: return 'nav_slight_left';
        case 17: return 'nav_slight_right';
        case 37: case 39: case 40: case 42: case 43: case 45: case 46: case 48:
            return 'nav_roundabout';
        default:
            return 'nav_straight';
        }
    }

    function laneIconName(code) {
        var c = Number(code) || 0;
        switch (c) {
        case 1: return 'lane_straight';
        case 2: case 3: case 4: return 'lane_right';
        case 5: case 6: return 'lane_left';
        case 7: return 'lane_uleft';
        case 8: case 11: case 14: case 17: return 'lane_straight_right_hl_straight';
        case 9: case 12: case 15: case 18: return 'lane_straight_left_hl_straight';
        case 10: case 13: return 'lane_straight_left_right_hl_straight';
        case 16: case 19: return 'lane_left_right_hl_left';
        case 23: case 30: case 43: return 'lane_straight_right_hl_straight';
        case 24: case 31: case 37: case 38: case 44: return 'lane_straight_right_hl_right';
        case 25: case 32: case 45: return 'lane_straight_left_hl_straight';
        case 26: case 33: case 46: return 'lane_straight_left_hl_left';
        case 27: case 34: return 'lane_straight_left_right_hl_straight';
        case 28: case 35: case 41: return 'lane_straight_left_right_hl_left';
        case 29: case 36: case 42: return 'lane_straight_left_right_hl_right';
        case 39: return 'lane_left_uleft_hl_left';
        case 40: return 'lane_left_uleft_hl_uleft';
        case 47: return 'lane_left_right_hl_left';
        case 48: return 'lane_left_right_hl_right';
        case 49: return 'lane_straight_dim';
        case 50: case 51: case 52: return 'lane_right_dim';
        case 53: case 54: return 'lane_left_dim';
        case 55: return 'lane_uleft_dim';
        case 56: case 59: case 62: case 65: return 'lane_straight_right_dim';
        case 57: case 60: case 66: return 'lane_straight_left_dim';
        case 58: case 61: return 'lane_straight_left_right_dim';
        case 63: return 'lane_left_uleft_dim';
        case 64: case 67: return 'lane_left_right_dim';
        default: return 'lane_straight';
        }
    }

    function currentApp() {
        var fw = window.framework;
        var app = fw && fw.getCurrentApp && fw.getCurrentApp();
        return typeof app === 'string' ? app : (app && app.uiaId);
    }

    function currentCtx() {
        var fw = window.framework;
        return fw && fw.getCurrCtxtId && fw.getCurrCtxtId();
    }

    function isCameraCtx(val) {
        return /backup|parking|camera|rearview|surround/i.test(String(val || ''));
    }

    function clamp(v, hi) {
        return Math.max(EDGE, Math.min(hi, Math.round(v)));
    }

    function maxPos(size, axis, fallback) {
        var doc = document.documentElement;
        var prop = axis === 'innerWidth' ? 'clientWidth' : 'clientHeight';
        var avail = Math.min(fallback, window[axis] || fallback, (doc && doc[prop]) || fallback);
        return Math.max(EDGE, avail - size - EDGE);
    }

    function collectUpcoming(st) {
        var list = [];
        if (st.nlim >= 5 && st.nlim <= 200 && st.nlim !== st.lim) {
            list.push({
                kind: 'lim',
                val: st.nlim,
                d: st.nd > 0 ? st.nd : 999999,
                txt: fmtDist(st.nd),
                ord: 0
            });
        }
        var pairs = [
            [st.u1, st.u1d],
            [st.u2, st.u2d]
        ];
        var i;
        for (i = 0; i < pairs.length; ++i) {
            var code = pairs[i][0];
            var dist = pairs[i][1];
            if (!code) { continue; }
            if (!prefs.cam && code >= 0x20 && code <= 0x23) { continue; }
            list.push({
                kind: 'sign',
                val: code,
                d: dist > 0 ? dist : 999999,
                txt: fmtDist(dist),
                ord: i + 1
            });
        }
        list.sort(function (a, b) {
            if (a.d !== b.d) { return a.d - b.d; }
            return a.ord - b.ord;
        });
        return list.slice(0, 2);
    }

    function collectSticky(st) {
        var out = [];
        if (st.st1) { out.push(st.st1); }
        if (st.st2 && st.st2 !== st.st1) { out.push(st.st2); }
        return out;
    }

    function ensureCss() {
        if (cssEl) { return; }
        cssEl = el('style', '', null, document.head || document.getElementsByTagName('head')[0]);
        cssEl.textContent = [
            '#vmhud-osd{position:absolute;top:0;left:0;z-index:99989;pointer-events:auto;cursor:move;-webkit-user-select:none;user-select:none;touch-action:none;font-family:Arial,sans-serif}',
            '.vmo-wrap{display:table;border-collapse:collapse}',
            '.vmo-tr{display:table-row}',
            '.vmo-cell{display:table-cell;vertical-align:top}',
            '.vmo-mid{vertical-align:middle}',
            '.vmo-ctr{text-align:center}',
            '.vmo-pt6{padding-top:6px}',
            '.vmo-pl8{padding-left:8px}',
            '.vmo-pill{display:inline-block;padding:0;background:transparent;border:none;white-space:nowrap}',
            '.vmo-card{display:inline-block;background:transparent;border:none;padding:0;color:#fff}',
            '.vmo-vcard{padding:0;text-align:center}',
            '.vmo-ucard{padding:0;width:188px;box-sizing:border-box}',
            '.vmo-ring{position:relative;display:inline-block;vertical-align:middle;text-align:center}',
            '.vmo-ring img{display:block;width:100%;height:100%}',
            '.vmo-ring span{position:absolute;left:0;right:0;top:0;bottom:0;font-weight:bold;color:#111;text-align:center}',
            '.vmo-ring-spd span{color:#fff}',
            '.vmo-combo{position:relative;display:inline-block;vertical-align:middle}',
            '.vmo-combo-lim{position:absolute;left:0;top:0;z-index:1}',
            '.vmo-combo-spd{position:absolute;right:0;bottom:0;z-index:2}',
            '.vmo-dframe{position:absolute;top:-6px;left:-6px;right:-6px;bottom:-6px;border:2px dashed rgba(120,205,192,0.95);background:rgba(16,24,36,0.36);border-radius:12px;pointer-events:none;z-index:-1}',
            '#vmhud-over{position:absolute;top:0;left:0;right:0;bottom:0;z-index:99987;pointer-events:none;box-sizing:border-box;border:3px solid rgba(255,64,64,0.92);display:none;-o-animation:vmoFlash 1s ease-in-out infinite;animation:vmoFlash 1s ease-in-out infinite}',
            '.vmo-eg{position:absolute;pointer-events:none}',
            '.vmo-eg-t{top:0;left:0;right:0;height:80px;background:-o-linear-gradient(top,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%);background:linear-gradient(to bottom,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%)}',
            '.vmo-eg-b{bottom:0;left:0;right:0;height:80px;background:-o-linear-gradient(bottom,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%);background:linear-gradient(to top,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%)}',
            '.vmo-eg-l{top:0;bottom:0;left:0;width:80px;background:-o-linear-gradient(left,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%);background:linear-gradient(to right,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%)}',
            '.vmo-eg-r{top:0;bottom:0;right:0;width:80px;background:-o-linear-gradient(right,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%);background:linear-gradient(to left,rgba(235,20,20,0.92) 0%,rgba(220,20,20,0.48) 45%,rgba(220,20,20,0) 100%)}',
            '@-o-keyframes vmoFlash{0%{opacity:1}50%{opacity:0.12}100%{opacity:1}}',
            '@keyframes vmoFlash{0%{opacity:1}50%{opacity:0.12}100%{opacity:1}}',
            '.vmo-hsep{height:0;background:none;margin:5px 0}',
            '.vmo-vsep{display:inline-block;width:6px;height:1px;background:none;vertical-align:middle;margin:0}',
            '.vmo-alert{display:inline-block;vertical-align:top;text-align:center;width:44px;margin:0 2px}',
            '.vmo-alert img{display:block;width:36px;height:36px;margin:0 auto}',
            '.vmo-alert .vmo-ring{width:36px;height:36px;margin:0 auto}',
            '.vmo-alert .vmo-ring span{font-size:15px;line-height:36px}',
            '.vmo-dist{display:block;color:#fff;font-size:12px;font-weight:bold;line-height:14px;margin-top:2px;white-space:nowrap;text-shadow:0 1px 2px #000,0 0 4px #000,0 0 2px #000}',
            '.vmo-stk-col{padding-left:6px;vertical-align:middle}',
            '.vmo-stk-col img{display:block;width:32px;height:32px;margin-bottom:4px}',
            '.vmo-stk-col img.vmo-last{margin-bottom:0}',
            '.vmo-stk-row{padding-top:5px;white-space:nowrap;text-align:center}',
            '.vmo-stk-row img{display:inline-block;width:32px;height:32px;margin-right:4px;vertical-align:top}',
            '.vmo-stk-row img.vmo-last{margin-right:0}',
            '.vmo-lanes-wrap{text-align:center;margin-bottom:5px}',
            '.vmo-lanes{display:inline-block;text-align:center;background:rgba(12,18,28,0.50);border-radius:10px;padding:3px 7px;white-space:nowrap}',
            '.vmo-lanes img{display:inline-block;width:22px;height:28px;margin:0 1px;vertical-align:middle}',
            '.vmo-urow{display:table;width:100%}',
            '.vmo-ucell{display:table-cell;vertical-align:middle}',
            '.vmo-unav img{width:34px;height:34px;vertical-align:middle}',
            '.vmo-unav span{font-size:18px;font-weight:bold;color:#fff;vertical-align:middle;margin-left:4px;text-shadow:0 1px 2px #000,0 0 4px #000,0 0 2px #000}',
            '.vmo-ml6{margin-left:6px}',
            '.vmo-mr6{margin-right:6px}',
            '.vmo-mt6{margin-top:6px}',
            '.vmo-blk{display:block;margin:0 auto}',
            '#vmhud-done{position:absolute;left:320px;bottom:14px;width:160px;height:40px;box-sizing:border-box;z-index:99990;background:#1e6e5c;color:#fff;border:2px solid #86e0c9;border-radius:10px;font:bold 18px/36px Arial,sans-serif;text-align:center;cursor:pointer;display:none}',
            '#vmhud-panel{position:absolute;top:64px;left:0;width:800px;height:416px;z-index:99988;box-sizing:border-box;padding:14px 24px;background:#13202b;color:#edf4f8;font:16px Arial,sans-serif;pointer-events:auto;display:none}',
            '#vmhud-panel h2{margin:0 0 12px;font:bold 24px Arial,sans-serif;color:#fff;display:inline-block}',
            '.vmp-hdr{position:relative;margin-bottom:8px}',
            '.vmp-hdr-btns{position:absolute;right:0;top:0}',
            '.vmp-btn{box-sizing:border-box;background:#243849;color:#edf4f8;border:2px solid #456076;border-radius:8px;font:bold 15px Arial,sans-serif;padding:6px 12px;margin-left:6px;cursor:pointer}',
            '.vmp-lbl{font:bold 15px Arial,sans-serif;color:#9fc0d6;margin:8px 0 5px}',
            '.vmp-row{white-space:nowrap;margin-bottom:6px}',
            '.vmp-opt{box-sizing:border-box;background:#243849;color:#edf4f8;border:2px solid #456076;border-radius:8px;font:bold 15px Arial,sans-serif;height:40px;min-width:68px;padding:0 10px;margin-right:8px;cursor:pointer;vertical-align:middle}',
            '.vmp-mode{width:116px}',
            '.vmp-op{width:68px;min-width:0;padding:0}',
            '.vmp-tol{width:54px;min-width:0;padding:0}',
            '.vmp-half{display:inline-block;vertical-align:top;width:368px;margin-right:12px}',
            '.vmp-half-last{margin-right:0}',
            '.vmp-tgrid{margin-top:8px}',
            '.vmp-tbtn{display:inline-block;width:364px;height:40px;line-height:36px;text-align:left;padding:0 14px;margin:0 10px 6px 0;background:#1b2c3a;color:#edf4f8;border:2px solid #456076;border-radius:9px;font:bold 16px Arial,sans-serif;box-sizing:border-box;cursor:pointer}',
            '.vmp-tbtn-r{margin-right:0}',
            '.vmp-on{border-color:#78cdc0!important;background:#1f4a42!important}',
            '.vmp-focus{outline:2px solid #e6f7ff}',
            '.vmp-status{font-size:14px;color:#b2c9d8;margin-top:4px;min-height:18px}',
            '.vmp-tab{box-sizing:border-box;background:#1b2c3a;color:#9fc0d6;border:2px solid #355066;border-radius:8px;font:bold 17px Arial,sans-serif;padding:6px 14px;margin-right:8px;margin-left:0;cursor:pointer;vertical-align:middle}',
            '.vmp-tab-on{color:#fff!important;border-color:#78cdc0!important;background:#1f4a42!important}',
            '#vmhud-tpms{position:absolute;top:0;left:0;z-index:99989;pointer-events:auto;cursor:move;-webkit-user-select:none;user-select:none;touch-action:none;font-family:Arial,sans-serif;display:none}',
            '.vmt-card{background:rgba(16,22,32,0.90);border:1px solid rgba(255,255,255,0.24);border-radius:12px;padding:4px;box-sizing:border-box;white-space:nowrap}',
            '.vmt-row{white-space:nowrap;margin-bottom:3px}',
            '.vmt-row-last{margin-bottom:0}',
            '.vmt-w{display:inline-block;width:62px;padding:3px 4px;margin-right:3px;border-radius:8px;background:rgba(255,255,255,0.10);color:#fff;text-align:center;box-sizing:border-box;vertical-align:top}',
            '.vmt-w-r{margin-right:0}',
            '.vmt-w-warn{background:rgba(234,146,12,0.92)!important;color:#111!important}',
            '.vmt-w-dang{background:rgba(220,38,38,0.94)!important;color:#fff!important}',
            '.vmt-w-stale{opacity:0.55}',
            '.vmt-p{display:block;font-size:15px;font-weight:bold;line-height:17px}',
            '.vmt-t{display:block;font-size:11px;line-height:13px;opacity:0.9}',
            '.vmt-wgrid{margin-bottom:6px;white-space:nowrap}',
            '.vmt-big{display:inline-block;width:181px;height:74px;padding:6px 8px;margin-right:9px;background:#1b2c3a;color:#edf4f8;border:2px solid #456076;border-radius:10px;text-align:center;box-sizing:border-box;cursor:pointer;vertical-align:top}',
            '.vmt-big-last{margin-right:0}',
            '.vmt-big-sel{border-color:#facc15!important;background:#3a3518!important}',
            '.vmt-big-warn{border-color:#f59e0b!important;background:#44300e!important}',
            '.vmt-big-dang{border-color:#ef4444!important;background:#4b1b1b!important}',
            '.vmt-bttl{display:block;font-size:12px;color:#9fc0d6;margin-bottom:2px}',
            '.vmt-bp{display:block;font-size:21px;font-weight:bold;line-height:24px}',
            '.vmt-bt{display:block;font-size:12px;color:#d6e4f2}',
            '.vmt-srow{white-space:nowrap;margin-bottom:6px}',
            '.vmt-sm{box-sizing:border-box;background:#243849;color:#edf4f8;border:2px solid #456076;border-radius:8px;font:bold 13px Arial,sans-serif;height:34px;padding:0 9px;margin-right:5px;cursor:pointer;vertical-align:middle}',
            '.vmt-tbox{display:inline-block;margin-right:10px;vertical-align:middle;white-space:nowrap}',
            '.vmt-tlbl{display:inline-block;font-size:12px;color:#9fc0d6;margin-right:4px;vertical-align:middle}',
            '.vmt-tval{display:inline-block;font-size:13px;font-weight:bold;color:#fff;min-width:58px;text-align:center;vertical-align:middle}',
            '.vmt-step{box-sizing:border-box;background:#243849;color:#edf4f8;border:2px solid #456076;border-radius:6px;font:bold 14px Arial,sans-serif;width:28px;height:30px;padding:0;cursor:pointer;vertical-align:middle}',
            '.vmt-scan{margin-top:4px;min-height:36px;white-space:nowrap}',
            '.vmt-dev{box-sizing:border-box;background:#1b2c3a;color:#edf4f8;border:2px solid #456076;border-radius:7px;font:bold 12px Arial,sans-serif;height:32px;padding:0 8px;margin-right:6px;cursor:pointer}'
        ].join('\n');
    }

    function makeLimitRing(parent, limit, isOver, size, extraCls) {
        var wrap = el('span', 'vmo-ring' + (extraCls ? (' ' + extraCls) : ''), null, parent);
        wrap.style.width = size + 'px';
        wrap.style.height = size + 'px';
        iconImg('ring_lim', '', wrap);
        var txt = el('span', '', limit > 0 ? String(limit) : '--', wrap);
        var fs = limit >= 100 ? Math.round(size * 0.34) : Math.round(size * 0.42);
        txt.style.fontSize = fs + 'px';
        txt.style.lineHeight = size + 'px';
        return wrap;
    }

    function makeSpeedLimitCombo(parent, limit, spd, showSpd, size, extraCls) {
        if (!showSpd) {
            return makeLimitRing(parent, limit, false, size, extraCls);
        }
        var bSize = Math.round(size * 0.60);
        var wrap = el('span', 'vmo-combo' + (extraCls ? (' ' + extraCls) : ''), null, parent);
        wrap.style.width = (size + Math.round(bSize * 0.42)) + 'px';
        wrap.style.height = (size + Math.round(bSize * 0.34)) + 'px';
        makeLimitRing(wrap, limit, false, size, 'vmo-combo-lim');
        var sp = el('span', 'vmo-ring vmo-ring-spd vmo-combo-spd', null, wrap);
        sp.style.width = bSize + 'px';
        sp.style.height = bSize + 'px';
        iconImg('ring_spd', '', sp);
        var num = el('span', '', spd >= 0 ? String(spd) : '--', sp);
        num.style.fontSize = Math.round(bSize * (spd >= 100 ? 0.38 : 0.46)) + 'px';
        num.style.lineHeight = bSize + 'px';
        return wrap;
    }

    function renderAlertSlot(parent, item) {
        var box = el('span', 'vmo-alert', null, parent);
        if (item.kind === 'lim') {
            makeLimitRing(box, item.val, false, 36, '');
        } else {
            iconImg('s' + hex2(item.val), '', box);
        }
        if (item.txt) {
            el('span', 'vmo-dist', item.txt, box);
        }
    }

    function renderStickyCol(parent, sticky) {
        if (!sticky.length) { return; }
        var col = el('div', 'vmo-cell vmo-stk-col', null, parent);
        var i;
        for (i = 0; i < sticky.length; ++i) {
            iconImg('s' + hex2(sticky[i]), i === sticky.length - 1 ? 'vmo-last' : '', col);
        }
    }

    function renderStickyRow(parent, sticky) {
        if (!sticky.length) { return; }
        var row = el('div', 'vmo-stk-row', null, parent);
        var i;
        for (i = 0; i < sticky.length; ++i) {
            iconImg('s' + hex2(sticky[i]), i === sticky.length - 1 ? 'vmo-last' : '', row);
        }
    }

    function placeBubble(left, top) {
        if (drawnX === left && drawnY === top) { return; }
        drawnX = left;
        drawnY = top;
        bubbleEl.style.left = left + 'px';
        bubbleEl.style.top = top + 'px';
    }

    function fullPreviewState(base) {
        return {
            c: 1,
            lim: (base && base.lim >= 5 && base.lim <= 200) ? base.lim : PREVIEW_STATE.lim,
            spd: (base && base.spd >= 0) ? base.spd : PREVIEW_STATE.spd,
            ov: 0,
            st1: PREVIEW_STATE.st1,
            st2: PREVIEW_STATE.st2,
            nlim: PREVIEW_STATE.nlim,
            nd: PREVIEW_STATE.nd,
            u1: prefs.cam ? 0x22 : 0x12,
            u1d: PREVIEW_STATE.u1d,
            u2: 0,
            u2d: 0,
            nav: PREVIEW_STATE.nav,
            ni: PREVIEW_STATE.ni,
            ndi: PREVIEW_STATE.ndi,
            ln: PREVIEW_STATE.ln
        };
    }

    function setDragFrame(node, on) {
        if (!node) { return; }
        var kids = node.childNodes;
        var i;
        for (i = kids.length - 1; i >= 0; --i) {
            if (kids[i].className === 'vmo-dframe') {
                node.removeChild(kids[i]);
            }
        }
        if (on) {
            var frame = el('div', 'vmo-dframe', null, null);
            node.insertBefore(frame, node.firstChild || null);
        }
    }

    function renderLanesAbove(parent, st) {
        if (!prefs.ln || !st.ln || !st.ln.length) { return; }
        var wrap = el('div', 'vmo-lanes-wrap', null, parent);
        var laneRow = el('div', 'vmo-lanes', null, wrap);
        var i;
        for (i = 0; i < st.ln.length; ++i) {
            iconImg(laneIconName(st.ln[i]), '', laneRow);
        }
    }

    function buildBubbleContent(st, mode, showSpd) {
        var upcoming = collectUpcoming(st);
        var sticky = collectSticky(st);
        while (bubbleEl.firstChild) {
            bubbleEl.removeChild(bubbleEl.firstChild);
        }
        renderLanesAbove(bubbleEl, st);

        var i;
        if (mode === 1) {
            var pill = el('div', 'vmo-pill', null, bubbleEl);
            makeSpeedLimitCombo(pill, st.lim, st.spd, showSpd, 58, '');
            return;
        }

        if (mode === 2) {
            var wrap2 = el('div', 'vmo-wrap', null, bubbleEl);
            var row2a = el('div', 'vmo-tr', null, wrap2);
            var spd2 = el('div', 'vmo-cell vmo-mid vmo-ctr', null, row2a);
            makeSpeedLimitCombo(spd2, st.lim, st.spd, showSpd, 56, '');
            renderStickyCol(row2a, sticky);
            if (upcoming.length) {
                var row2b = el('div', 'vmo-tr', null, wrap2);
                var bot2 = el('div', 'vmo-cell vmo-ctr vmo-pt6', null, row2b);
                bot2.style.whiteSpace = 'nowrap';
                for (i = 0; i < upcoming.length; ++i) {
                    renderAlertSlot(bot2, upcoming[i]);
                }
            }
            return;
        }

        if (mode === 3) {
            var wrap3 = el('div', 'vmo-wrap', null, bubbleEl);
            var left3 = el('div', 'vmo-cell vmo-ctr', null, wrap3);
            makeSpeedLimitCombo(left3, st.lim, st.spd, showSpd, 54, '');
            renderStickyRow(left3, sticky);
            if (upcoming.length) {
                var right3 = el('div', 'vmo-cell vmo-pl8', null, wrap3);
                right3.style.whiteSpace = 'nowrap';
                right3.style.paddingTop = '4px';
                for (i = 0; i < upcoming.length; ++i) {
                    renderAlertSlot(right3, upcoming[i]);
                }
            }
            return;
        }

        if (mode === 4) {
            var wrap4 = el('div', 'vmo-wrap', null, bubbleEl);
            var row4a = el('div', 'vmo-tr', null, wrap4);
            var lim4 = el('div', 'vmo-cell vmo-mid vmo-ctr', null, row4a);
            makeSpeedLimitCombo(lim4, st.lim, st.spd, showSpd, 54, 'vmo-blk');
            renderStickyCol(row4a, sticky);
            if (upcoming.length) {
                var row4b = el('div', 'vmo-tr', null, wrap4);
                var bot4 = el('div', 'vmo-cell vmo-ctr vmo-pt6', null, row4b);
                for (i = 0; i < upcoming.length; ++i) {
                    var slot4 = el('div', i > 0 ? 'vmo-mt6' : '', null, bot4);
                    renderAlertSlot(slot4, upcoming[i]);
                }
            }
            return;
        }

        // Mode 5: Ultra (maneuver + distance + speed limit combo + alerts; lanes rendered above)
        var card5 = el('div', 'vmo-card vmo-ucard', null, bubbleEl);
        var urow = el('div', 'vmo-urow', null, card5);
        var uleft = el('div', 'vmo-ucell vmo-unav', null, urow);
        if (st.nav && st.ni) {
            iconImg(navIconName(st.ni), '', uleft);
            el('span', '', fmtNavDist(st.ndi), uleft);
        } else {
            el('span', '', '--', uleft).style.color = '#8ea6bd';
        }
        var uright = el('div', 'vmo-ucell', null, urow);
        uright.style.textAlign = 'right';
        uright.style.whiteSpace = 'nowrap';
        makeSpeedLimitCombo(uright, st.lim, st.spd, showSpd, 48, '');
        if (upcoming.length || sticky.length) {
            var bot5 = el('div', 'vmo-mt6', null, bubbleEl);
            bot5.style.whiteSpace = 'nowrap';
            for (i = 0; i < upcoming.length; ++i) {
                renderAlertSlot(bot5, upcoming[i]);
            }
            for (i = 0; i < sticky.length; ++i) {
                var sk = el('span', 'vmo-alert', null, bot5);
                iconImg('s' + hex2(sticky[i]), '', sk);
            }
        }
    }

    function fmtPressure(bar100) {
        if (typeof bar100 !== 'number' || bar100 < 0) { return '--'; }
        if (tpmsPrefs.tu === 1) {
            return (Math.round(bar100 / 10) / 10).toFixed(1);
        }
        if (tpmsPrefs.tu === 2) {
            return String(Math.round(bar100));
        }
        return (Math.round(bar100 * 1.45) / 10).toFixed(1);
    }

    function tpmsWheelKey(w) {
        return [w[0], w[1], w[2], w[3] > 90 ? 1 : 0].join(',');
    }

    function fmtTemp(tempC) {
        if (typeof tempC !== 'number' || tempC <= -128) { return '--'; }
        if (tpmsPrefs.tt === 1) {
            return Math.round(tempC * 1.8 + 32) + '\u00b0F';
        }
        return tempC + '\u00b0C';
    }

    function wheelHealth(w) {
        var p = w[0], t = w[1], a = w[2];
        if (a === 4) { return 2; } // danger: sensor fault
        if (p > 0 && p < tpmsPrefs.tmin * 10) { return 1; } // warning: low
        if (p > 0 && p > tpmsPrefs.tmax * 10) { return 1; } // warning: high
        if (t > -128 && t > tpmsPrefs.ttmax) { return 2; }  // danger: high temp
        return 0;
    }

    function wheelHealthText(w) {
        var p = w[0], t = w[1], a = w[2];
        if (a === 4) { return 'L\u1ed7i c\u1ea3m bi\u1ebfn'; }
        if (p < 0) { return 'Ch\u1edd t\u00edn hi\u1ec7u'; }
        if (p > 0 && p < tpmsPrefs.tmin * 10) { return '\u00c1p su\u1ea5t th\u1ea5p'; }
        if (p > 0 && p > tpmsPrefs.tmax * 10) { return '\u00c1p su\u1ea5t cao'; }
        if (t > -128 && t > tpmsPrefs.ttmax) { return 'Nhi\u1ec7t \u0111\u1ed9 cao'; }
        return fmtTemp(t);
    }

    function tpmsHasAnyWheel(st) {
        var i;
        for (i = 0; i < 4; ++i) {
            if (st.w[i] && (st.w[i][0] >= 0 || st.w[i][2] === 4)) { return true; }
        }
        return false;
    }

    function tpmsHasAbnormal(st) {
        var i;
        for (i = 0; i < 4; ++i) {
            if (st.w[i] && wheelHealth(st.w[i]) > 0) { return true; }
        }
        return false;
    }

    function ensureTpmsBubble() {
        if (tpmsEl) { return; }
        ensureCss();
        tpmsEl = el('div', '', null, document.body);
        tpmsEl.id = 'vmhud-tpms';
        tpmsEl.style.display = 'none';
        tpmsEl.addEventListener('touchstart', function (e) { dragStartFor(e, 'tpms'); }, false);
        tpmsEl.addEventListener('mousedown', function (e) { dragStartFor(e, 'tpms'); }, false);
    }

    function placeTpmsBubble(left, top) {
        if (tpmsDrawnX === left && tpmsDrawnY === top) { return; }
        tpmsDrawnX = left;
        tpmsDrawnY = top;
        tpmsEl.style.left = left + 'px';
        tpmsEl.style.top = top + 'px';
    }

    function buildTpmsContent(st) {
        while (tpmsEl.firstChild) { tpmsEl.removeChild(tpmsEl.firstChild); }
        var card = el('div', 'vmt-card', null, tpmsEl);
        var r;
        for (r = 0; r < 2; ++r) {
            var row = el('div', 'vmt-row' + (r === 1 ? ' vmt-row-last' : ''), null, card);
            var c;
            for (c = 0; c < 2; ++c) {
                var idx = r * 2 + c;
                var w = st.w[idx] || [-1, -128, 0, 0];
                var h = wheelHealth(w);
                var cls = 'vmt-w' + (c === 1 ? ' vmt-w-r' : '');
                if (h === 1) { cls += ' vmt-w-warn'; }
                else if (h === 2) { cls += ' vmt-w-dang'; }
                if (w[0] >= 0 && w[3] > 90) { cls += ' vmt-w-stale'; }
                var box = el('div', cls, null, row);
                el('span', 'vmt-p', w[2] === 4 ? 'ERR' : fmtPressure(w[0]), box);
                el('span', 'vmt-t', w[0] >= 0 ? fmtTemp(w[1]) : WHEEL_CODES[idx], box);
            }
        }
    }

    function updateTpmsBubble() {
        var isCam = isCameraCtx(currentApp()) || isCameraCtx(currentCtx());
        var active = false;
        var st = tpmsState;
        if (previewMode) {
            active = (activeTab === 1 || (!!tpmsState.e && tpmsPrefs.tm > 0));
            st = TPMS_PREVIEW_STATE;
        } else if (!panelOpen && !isCam && ready && tpmsState.e &&
                   (tpmsState.c || tpmsHasAnyWheel(tpmsState))) {
            if (tpmsPrefs.tm === 1) { active = true; }
            else if (tpmsPrefs.tm === 2 && tpmsHasAbnormal(tpmsState)) { active = true; }
        }
        if (!active || isCam) {
            if (tpmsEl) {
                setDragFrame(tpmsEl, false);
                tpmsEl.style.display = 'none';
            }
            if (drag && drag.kind === 'tpms') { drag = null; trackDrag(false); }
            return;
        }
        if (drag && drag.kind === 'tpms') { return; }

        ensureTpmsBubble();
        var key = [
            tpmsPrefs.tu, tpmsPrefs.tt, tpmsPrefs.tmin, tpmsPrefs.tmax, tpmsPrefs.ttmax,
            tpmsWheelKey(st.w[0]), tpmsWheelKey(st.w[1]), tpmsWheelKey(st.w[2]), tpmsWheelKey(st.w[3])
        ].join('|');
        if (key !== tpmsKey) {
            tpmsKey = key;
            buildTpmsContent(st);
        }
        if (tpmsDrawnOp !== prefs.op) {
            tpmsDrawnOp = prefs.op;
            tpmsEl.style.opacity = String(prefs.op / 100);
        }
        if (tpmsEl.style.display === 'none') {
            tpmsEl.style.display = 'block';
        }
        placeTpmsBubble(
            clamp(tpmsPrefs.tx, maxPos(tpmsEl.offsetWidth, 'innerWidth', 800)),
            clamp(tpmsPrefs.ty, maxPos(tpmsEl.offsetHeight, 'innerHeight', 480))
        );
    }

    function ensureOverFlash() {
        if (overEl) { return; }
        ensureCss();
        overEl = el('div', '', null, document.body);
        overEl.id = 'vmhud-over';
        el('div', 'vmo-eg vmo-eg-t', null, overEl);
        el('div', 'vmo-eg vmo-eg-b', null, overEl);
        el('div', 'vmo-eg vmo-eg-l', null, overEl);
        el('div', 'vmo-eg vmo-eg-r', null, overEl);
        overEl.style.display = 'none';
    }

    function updateOverFlash(isCam) {
        var show = !panelOpen && !previewMode && !isCam && prefs.m > 0 &&
                   ready && !!liveState.c && !!liveState.ov &&
                   liveState.lim >= 5 && liveState.lim <= 200;
        if (show === overShown) { return; }
        overShown = show;
        if (show) {
            ensureOverFlash();
            overEl.style.display = 'block';
        } else if (overEl) {
            overEl.style.display = 'none';
        }
    }

    function ensureBubble() {
        if (bubbleEl) { return; }
        ensureCss();
        bubbleEl = el('div', '', null, document.body);
        bubbleEl.id = 'vmhud-osd';
        bubbleEl.style.display = 'none';
        bubbleEl.addEventListener('touchstart', function (e) { dragStartFor(e, 'vm'); }, false);
        bubbleEl.addEventListener('mousedown', function (e) { dragStartFor(e, 'vm'); }, false);
    }

    function updateBubble() {
        var isCam = isCameraCtx(currentApp()) || isCameraCtx(currentCtx());
        if (isCam && panelOpen) {
            closePanel();
            return;
        }
        var effMode = (previewMode && prefs.m === 0) ? 1 : prefs.m;
        var active = false;
        var st = liveState;

        if (previewMode) {
            active = (activeTab === 0 || prefs.m > 0);
            st = fullPreviewState(null);
        } else if (!panelOpen && effMode > 0 && !isCam && ready && liveState.c) {
            var hasLim = liveState.lim >= 5 && liveState.lim <= 200;
            var hasLanes = !!prefs.ln && liveState.ln && liveState.ln.length > 0;
            if (effMode === 1) {
                active = hasLim || hasLanes;
            } else {
                active = hasLim || hasLanes ||
                    liveState.st1 > 0 || liveState.st2 > 0 ||
                    collectUpcoming(liveState).length > 0 ||
                    (effMode === 5 && !!liveState.nav);
            }
        }

        if (!active || isCam) {
            if (bubbleEl) {
                setDragFrame(bubbleEl, false);
                bubbleEl.style.display = 'none';
            }
            if (drag && drag.kind === 'vm') {
                bubbleKey = '';
                drag = null;
                trackDrag(false);
            }
            updateOverFlash(isCam);
            updateTpmsBubble();
            return;
        }
        if (drag && drag.kind === 'vm') {
            updateOverFlash(isCam);
            updateTpmsBubble();
            return;
        }

        ensureBubble();
        var key = [
            effMode, prefs.sp, prefs.ln, prefs.cam,
            st.lim, st.spd,
            st.st1, st.st2, st.nlim, st.nd,
            st.u1, st.u1d, st.u2, st.u2d,
            st.nav, st.ni, st.ndi,
            st.ln ? st.ln.join(',') : ''
        ].join('|');

        if (key !== bubbleKey) {
            bubbleKey = key;
            buildBubbleContent(st, effMode, !!prefs.sp);
        }
        if (drawnOp !== prefs.op) {
            drawnOp = prefs.op;
            bubbleEl.style.opacity = String(prefs.op / 100);
        }
        if (bubbleEl.style.display === 'none') {
            bubbleEl.style.display = 'block';
        }
        placeBubble(
            clamp(prefs.x, maxPos(bubbleEl.offsetWidth, 'innerWidth', 800)),
            clamp(prefs.y, maxPos(bubbleEl.offsetHeight, 'innerHeight', 480))
        );
        updateOverFlash(isCam);
        updateTpmsBubble();
    }

    function getPointer(e, id) {
        var pts = e.changedTouches || e.touches;
        if (!pts) { return id === null ? e : null; }
        var i;
        for (i = 0; i < pts.length; ++i) {
            if (id === null || pts[i].identifier === id) { return pts[i]; }
        }
        return null;
    }

    function trackDrag(on) {
        var fn = on ? 'addEventListener' : 'removeEventListener';
        document[fn]('touchmove', dragMove, true);
        document[fn]('mousemove', dragMove, true);
        document[fn]('touchend', dragEnd, true);
        document[fn]('touchcancel', dragEnd, true);
        document[fn]('mouseup', dragEnd, true);
    }

    function dragStartFor(e, kind) {
        if (drag || (e.touches && e.touches.length !== 1) ||
            (!e.touches && typeof e.button === 'number' && e.button !== 0)) {
            return;
        }
        var now = new Date().getTime();
        if (e.touches) { lastTouchAt = now; }
        else if (now - lastTouchAt < 500) { return; }
        var pt = getPointer(e, null);
        var node = (kind === 'tpms') ? tpmsEl : bubbleEl;
        var curX = (kind === 'tpms') ? tpmsDrawnX : drawnX;
        var curY = (kind === 'tpms') ? tpmsDrawnY : drawnY;
        if (!pt || !node) { return; }
        if (kind === 'vm') {
            var effMode = (previewMode && prefs.m === 0) ? 1 : prefs.m;
            buildBubbleContent(fullPreviewState(previewMode ? null : liveState), effMode, !!prefs.sp);
            bubbleKey = '';
            setDragFrame(bubbleEl, true);
        } else {
            setDragFrame(tpmsEl, true);
        }
        var maxX = maxPos(node.offsetWidth, 'innerWidth', 800);
        var maxY = maxPos(node.offsetHeight, 'innerHeight', 480);
        curX = clamp(curX, maxX);
        curY = clamp(curY, maxY);
        if (kind === 'tpms') { placeTpmsBubble(curX, curY); }
        else { placeBubble(curX, curY); }
        drag = {
            kind: kind,
            dx: pt.clientX - curX,
            dy: pt.clientY - curY,
            left: curX,
            top: curY,
            sx: pt.clientX,
            sy: pt.clientY,
            maxX: maxX,
            maxY: maxY,
            id: e.touches ? pt.identifier : null,
            moved: false,
            nextPaint: 0
        };
        trackDrag(true);
        e.preventDefault();
        e.stopPropagation();
    }

    function dragUpdate(pt) {
        if (Math.abs(pt.clientX - drag.sx) + Math.abs(pt.clientY - drag.sy) >= 3) {
            drag.moved = true;
        }
        if (drag.moved) {
            drag.left = clamp(pt.clientX - drag.dx, drag.maxX);
            drag.top = clamp(pt.clientY - drag.dy, drag.maxY);
        }
    }

    function dragMove(e) {
        if (!drag) { return; }
        var pt = getPointer(e, drag.id);
        if (!pt) { return; }
        dragUpdate(pt);
        var now = new Date().getTime();
        if (drag.moved && now >= drag.nextPaint) {
            drag.nextPaint = now + 16;
            if (drag.kind === 'tpms') { placeTpmsBubble(drag.left, drag.top); }
            else { placeBubble(drag.left, drag.top); }
        }
        e.preventDefault();
        e.stopPropagation();
    }

    function dragEnd(e) {
        if (!drag) { return; }
        var pt = getPointer(e, drag.id);
        if (!pt && e.type !== 'touchcancel') { return; }
        if (drag.id !== null) { lastTouchAt = new Date().getTime(); }
        var moved = false;
        var kind = drag.kind;
        if (e.type !== 'touchcancel' && pt) {
            dragUpdate(pt);
            moved = drag.moved;
            if (moved) {
                if (kind === 'tpms') {
                    tpmsPrefs.tx = drag.left;
                    tpmsPrefs.ty = drag.top;
                } else {
                    prefs.x = drag.left;
                    prefs.y = drag.top;
                }
            }
        }
        drag = null;
        trackDrag(false);
        if (kind === 'tpms') {
            setDragFrame(tpmsEl, false);
        } else {
            setDragFrame(bubbleEl, false);
            bubbleKey = '';
        }
        if (moved) {
            if (kind === 'tpms') { saveTpmsPrefs(); }
            else { savePrefs(); }
        }
        updateBubble();
        e.preventDefault();
        e.stopPropagation();
    }

    function nextRev() {
        revSeq = revSeq >= 2147483647 ? 1 : (revSeq + 1);
        return revSeq;
    }

    function sendTpmsSave() {
        if (!ws || ws.readyState !== 1) { return; }
        var msg = [
            'tsave',
            tpmsPrefs.tm, tpmsPrefs.tx, tpmsPrefs.ty,
            tpmsPrefs.tu, tpmsPrefs.tt,
            tpmsPrefs.tmin, tpmsPrefs.tmax, tpmsPrefs.ttmax,
            tpmsRev
        ].join('/');
        try { ws.send(msg); } catch (err) {}
    }

    function saveTpmsPrefs() {
        tpmsRev = nextRev();
        prefs.rev = tpmsRev;
        tpmsPending = true;
        updatePanel();
        sendTpmsSave();
    }

    function sendTpmsCmd(cmd) {
        if (!ws || ws.readyState !== 1) { return; }
        try { ws.send('tcmd/' + cmd); } catch (err) {}
    }

    function getToken() {
        var t = window.VMHudOsdToken;
        return (t && /^[a-f0-9]{32}$/.test(t)) ? t : '';
    }

    function sendSave() {
        if (!ws || ws.readyState !== 1) { return; }
        var msg = [
            'save',
            prefs.m, prefs.x, prefs.y, prefs.op,
            prefs.sp, prefs.cam, prefs.la, prefs.tol, prefs.dbg, vmRev, prefs.ln
        ].join('/');
        try {
            ws.send(msg);
        } catch (err) {
            // Reconnect handler will retry pending save once socket recovers.
        }
    }

    function savePrefs() {
        vmRev = nextRev();
        prefs.rev = vmRev;
        pending = true;
        updatePanel();
        sendSave();
    }

    function scheduleReconnect() {
        if (reconnectTimer) { return; }
        reconnectTimer = setTimeout(function () {
            reconnectTimer = null;
            connectWs();
        }, RECONNECT_MS);
    }

    function closeWsQuiet() {
        if (!ws) { return; }
        var old = ws;
        ws = null;
        old.onopen = null;
        old.onmessage = null;
        old.onerror = null;
        old.onclose = null;
        try { old.close(); } catch (err) {}
    }

    function connectWs() {
        if (reconnectTimer) {
            clearTimeout(reconnectTimer);
            reconnectTimer = null;
        }
        if (ws || typeof WebSocket !== 'function') { return; }
        var tok = getToken();
        if (!tok) { return; }
        var sock;
        try {
            sock = new WebSocket(WS_URL + tok);
        } catch (err) {
            scheduleReconnect();
            return;
        }
        ws = sock;
        sock.onopen = function () {
            if (ws !== sock) { return; }
            ready = true;
            if (pending && tpmsPending) {
                if (vmRev <= tpmsRev) { sendSave(); sendTpmsSave(); }
                else { sendTpmsSave(); sendSave(); }
            } else if (pending) {
                sendSave();
            } else if (tpmsPending) {
                sendTpmsSave();
            }
            updatePanel();
        };
        sock.onmessage = function (e) {
            if (ws !== sock || !e || !e.data) { return; }
            var data;
            try {
                data = JSON.parse(e.data);
            } catch (err) {
                return;
            }
            onRx(data);
        };
        sock.onerror = function () {
            if (ws !== sock) { return; }
            closeWsQuiet();
            ready = false;
            liveState.c = 0;
            liveState.ov = 0;
            updatePanel();
            updateBubble();
            scheduleReconnect();
        };
        sock.onclose = function () {
            if (ws !== sock) { return; }
            ws = null;
            ready = false;
            liveState.c = 0;
            liveState.ov = 0;
            updatePanel();
            updateBubble();
            scheduleReconnect();
        };
    }

    function scheduleUiTick() {
        if (uiTimer) { return; }
        uiTimer = setInterval(function () {
            if (panelOpen && (currentApp() !== openedApp || currentCtx() !== openedCtx)) {
                closePanel();
            }
            updateBubble();
        }, UI_TICK_MS);
    }

    function onRx(data) {
        if (!data) { return; }
        ready = true;
        liveState = {
            c: data.c || 0,
            lim: data.lim || 0,
            spd: typeof data.spd === 'number' ? data.spd : -1,
            ov: data.ov || 0,
            st1: data.st1 || 0,
            st2: data.st2 || 0,
            nlim: data.nlim || 0,
            nd: data.nd || 0,
            u1: data.u1 || 0,
            u1d: data.u1d || 0,
            u2: data.u2 || 0,
            u2d: data.u2d || 0,
            nav: data.nav || 0,
            ni: data.ni || 0,
            ndi: data.ndi || 0,
            ln: data.ln || []
        };
        if (data.t) {
            tpmsState = {
                e: data.t.e || 0,
                c: data.t.c || 0,
                sc: data.t.sc || 0,
                nm: data.t.nm || '',
                mac: data.t.mac || '',
                sw: data.t.sw || 0,
                w: data.t.w || [[-1, -128, 0, 0], [-1, -128, 0, 0], [-1, -128, 0, 0], [-1, -128, 0, 0]],
                sd: data.t.sd || []
            };
            if (!tpmsSeen) {
                tpmsSeen = true;
                lastSwapSeq = tpmsState.sw;
            } else if (tpmsState.sw && tpmsState.sw !== lastSwapSeq) {
                lastSwapSeq = tpmsState.sw;
                swapNotice = '\u0110\u00e3 \u0111\u1ea3o l\u1ed1p th\u00e0nh c\u00f4ng!';
                swapNoticeUntil = new Date().getTime() + 4000;
            }
        }
        var rxRev = data.p ? (data.p.rev || 0) : 0;
        var vmAcked = !pending || (data.p && (rxRev === vmRev || (tpmsPending && tpmsRev > vmRev && rxRev === tpmsRev)));
        var tpmsAcked = !tpmsPending || (data.p && (rxRev === tpmsRev || (pending && vmRev > tpmsRev && rxRev === vmRev)));
        if (data.p) {
            if (!pending && !tpmsPending && rxRev > revSeq) {
                revSeq = rxRev;
            }
            if (vmAcked) {
                if (!drag || drag.kind !== 'vm') {
                    prefs.x = data.p.x;
                    prefs.y = data.p.y;
                }
                prefs.m = data.p.m;
                prefs.op = OP_LEVELS.indexOf(data.p.op) >= 0 ? data.p.op : 100;
                prefs.sp = data.p.sp ? 1 : 0;
                if (typeof data.p.ln === 'number') {
                    prefs.ln = data.p.ln ? 1 : 0;
                }
                prefs.cam = data.p.cam ? 1 : 0;
                prefs.la = data.p.la ? 1 : 0;
                prefs.tol = data.p.tol || 0;
                prefs.dbg = data.p.dbg ? 1 : 0;
                prefs.rev = rxRev;
                pending = false;
            }
        }
        if (data.tp) {
            if (tpmsAcked) {
                if (!drag || drag.kind !== 'tpms') {
                    tpmsPrefs.tx = data.tp.tx;
                    tpmsPrefs.ty = data.tp.ty;
                }
                tpmsPrefs.tm = data.tp.tm;
                tpmsPrefs.tu = data.tp.tu || 0;
                tpmsPrefs.tt = data.tp.tt ? 1 : 0;
                tpmsPrefs.tmin = data.tp.tmin || 18;
                tpmsPrefs.tmax = data.tp.tmax || 32;
                tpmsPrefs.ttmax = data.tp.ttmax || 70;
                tpmsPending = false;
            }
        }
        updatePanel();
        updateBubble();
    }

    function rebuildControls() {
        controls = [];
        var i;
        if (activeTab === 0) {
            for (i = 0; i < vmControls.length; ++i) { controls.push(vmControls[i]); }
        } else {
            for (i = 0; i < tpmsControls.length; ++i) { controls.push(tpmsControls[i]); }
            for (i = 0; i < scanBtns.length; ++i) { controls.push(scanBtns[i]); }
        }
        if (tabVmBtn) { controls.push(tabVmBtn); }
        if (tabTpmsBtn) { controls.push(tabTpmsBtn); }
        if (previewBtnRef) { controls.push(previewBtnRef); }
        if (backBtnRef) { controls.push(backBtnRef); }
        if (focusIdx >= controls.length) { focusIdx = 0; }
    }

    function switchTab(t) {
        activeTab = t ? 1 : 0;
        swapMode = false;
        swapFirst = -1;
        focusIdx = 0;
        rebuildControls();
        updatePanel();
    }

    function buildPanel() {
        if (panelEl) { return; }
        ensureCss();
        panelEl = el('div', '', null, document.body);
        panelEl.id = 'vmhud-panel';

        var hdr = el('div', 'vmp-hdr', null, panelEl);
        tabVmBtn = el('button', 'vmp-tab', 'VietMap', hdr);
        tabVmBtn.type = 'button';
        tabVmBtn.onclick = function () { switchTab(0); };
        tabTpmsBtn = el('button', 'vmp-tab', '\u00c1p su\u1ea5t l\u1ed1p', hdr);
        tabTpmsBtn.type = 'button';
        tabTpmsBtn.onclick = function () { switchTab(1); };

        var hbtns = el('div', 'vmp-hdr-btns', null, hdr);
        previewBtnRef = el('button', 'vmp-btn', 'Xem th\u1eed / K\u00e9o', hbtns);
        previewBtnRef.type = 'button';
        previewBtnRef.onclick = startPreview;
        backBtnRef = el('button', 'vmp-btn', 'Quay l\u1ea1i', hbtns);
        backBtnRef.type = 'button';
        backBtnRef.onclick = closePanel;

        // Tab 0: VietMap settings
        tabVmEl = el('div', '', null, panelEl);
        el('div', 'vmp-lbl', 'B\u1ed1 c\u1ee5c hi\u1ec3n th\u1ecb', tabVmEl);
        var mrow = el('div', 'vmp-row', null, tabVmEl);
        var i;
        for (i = 0; i < MODE_NAMES.length; ++i) {
            (function (m) {
                var b = el('button', 'vmp-opt vmp-mode', MODE_NAMES[m], mrow);
                b.type = 'button';
                b.onclick = function () {
                    prefs.m = m;
                    savePrefs();
                    updateBubble();
                };
                modeBtns.push(b);
                vmControls.push(b);
            }(i));
        }

        var row2 = el('div', 'vmp-row', null, tabVmEl);
        var halfOp = el('div', 'vmp-half', null, row2);
        el('div', 'vmp-lbl', '\u0110\u1ed9 m\u1edd', halfOp);
        for (i = 0; i < OP_LEVELS.length; ++i) {
            (function (op) {
                var b = el('button', 'vmp-opt vmp-op', op + '%', halfOp);
                b.type = 'button';
                b.onclick = function () {
                    prefs.op = op;
                    savePrefs();
                    updateBubble();
                };
                opBtns.push(b);
                vmControls.push(b);
            }(OP_LEVELS[i]));
        }

        var halfTol = el('div', 'vmp-half vmp-half-last', null, row2);
        el('div', 'vmp-lbl', 'Dung sai qu\u00e1 t\u1ed1c \u0111\u1ed9 (km/h)', halfTol);
        for (i = 0; i < TOL_LEVELS.length; ++i) {
            (function (tol) {
                var b = el('button', 'vmp-opt vmp-tol', tol === 0 ? '0' : ('+' + tol), halfTol);
                b.type = 'button';
                b.onclick = function () {
                    prefs.tol = tol;
                    savePrefs();
                };
                tolBtns.push(b);
                vmControls.push(b);
            }(TOL_LEVELS[i]));
        }

        var tgrid = el('div', 'vmp-tgrid', null, tabVmEl);
        var toggles = [
            {key: 'sp', label: 'Hi\u1ec7n t\u1ed1c \u0111\u1ed9 CAN'},
            {key: 'ln', label: 'Ch\u1ec9 d\u1eabn l\u00e0n \u0111\u01b0\u1eddng'},
            {key: 'cam', label: 'C\u1ea3nh b\u00e1o Camera'},
            {key: 'la', label: 'Live Activity iOS'},
            {key: 'dbg', label: 'Ghi Debug Log'}
        ];
        for (i = 0; i < toggles.length; ++i) {
            (function (cfg, idx) {
                var b = el('button', 'vmp-tbtn' + (idx % 2 === 1 ? ' vmp-tbtn-r' : ''), '', tgrid);
                b.type = 'button';
                b.onclick = function () {
                    prefs[cfg.key] = prefs[cfg.key] ? 0 : 1;
                    savePrefs();
                    updateBubble();
                };
                toggleBtns.push({el: b, cfg: cfg});
                vmControls.push(b);
            }(toggles[i], i));
        }

        // Tab 1: TPMS iCar C33
        tabTpmsEl = el('div', '', null, panelEl);
        tabTpmsEl.style.display = 'none';

        var wgrid = el('div', 'vmt-wgrid', null, tabTpmsEl);
        for (i = 0; i < 4; ++i) {
            (function (idx) {
                var card = el('div', 'vmt-big' + (idx === 3 ? ' vmt-big-last' : ''), null, wgrid);
                var ttl = el('span', 'vmt-bttl', WHEEL_CODES[idx] + ' \u2022 ' + WHEEL_NAMES[idx], card);
                var pv = el('span', 'vmt-bp', '--', card);
                var tv = el('span', 'vmt-bt', '--', card);
                card.onclick = function () {
                    if (!swapMode) { return; }
                    if (swapFirst < 0) {
                        swapFirst = idx;
                    } else if (swapFirst === idx) {
                        swapFirst = -1;
                    } else {
                        sendTpmsCmd('swap/' + (swapFirst + 1) + '/' + (idx + 1));
                        swapNotice = '\u0110ang g\u1eedi l\u1ec7nh \u0111\u1ea3o l\u1ed1p ' + WHEEL_CODES[swapFirst] + ' \u2194 ' + WHEEL_CODES[idx] + '...';
                        swapNoticeUntil = new Date().getTime() + 4000;
                        swapMode = false;
                        swapFirst = -1;
                    }
                    updatePanel();
                };
                wheelCards.push({el: card, ttl: ttl, pv: pv, tv: tv});
                tpmsControls.push(card);
            }(i));
        }

        var srow1 = el('div', 'vmt-srow', null, tabTpmsEl);
        for (i = 0; i < TPMS_MODES.length; ++i) {
            (function (m) {
                var b = el('button', 'vmt-sm', TPMS_MODES[m], srow1);
                b.type = 'button';
                b.onclick = function () {
                    tpmsPrefs.tm = m;
                    saveTpmsPrefs();
                    updateTpmsBubble();
                };
                tmBtns.push(b);
                tpmsControls.push(b);
            }(i));
        }
        el('span', 'vmt-tlbl', '  ', srow1);
        for (i = 0; i < TPMS_UNITS.length; ++i) {
            (function (u) {
                var b = el('button', 'vmt-sm', TPMS_UNITS[u], srow1);
                b.type = 'button';
                b.onclick = function () {
                    tpmsPrefs.tu = u;
                    saveTpmsPrefs();
                    updateTpmsBubble();
                };
                tuBtns.push(b);
                tpmsControls.push(b);
            }(i));
        }
        for (i = 0; i < TPMS_TEMPS.length; ++i) {
            (function (tt) {
                var b = el('button', 'vmt-sm', TPMS_TEMPS[tt], srow1);
                b.type = 'button';
                b.onclick = function () {
                    tpmsPrefs.tt = tt;
                    saveTpmsPrefs();
                    updateTpmsBubble();
                };
                ttBtns.push(b);
                tpmsControls.push(b);
            }(i));
        }

        var srow2 = el('div', 'vmt-srow', null, tabTpmsEl);
        var thDefs = [
            {lbl: 'Min', key: 'tmin', min: 12, max: 25, step: 1},
            {lbl: 'Max', key: 'tmax', min: 24, max: 45, step: 1},
            {lbl: 'T\u00b0', key: 'ttmax', min: 50, max: 90, step: 5}
        ];
        for (i = 0; i < thDefs.length; ++i) {
            (function (cfg) {
                var box = el('span', 'vmt-tbox', null, srow2);
                el('span', 'vmt-tlbl', cfg.lbl, box);
                var dec = el('button', 'vmt-step', '-', box);
                dec.type = 'button';
                var val = el('span', 'vmt-tval', '', box);
                var inc = el('button', 'vmt-step', '+', box);
                inc.type = 'button';
                dec.onclick = function () {
                    var nv = tpmsPrefs[cfg.key] - cfg.step;
                    if (cfg.key === 'tmax' && nv <= tpmsPrefs.tmin) { return; }
                    if (nv < cfg.min) { nv = cfg.min; }
                    tpmsPrefs[cfg.key] = nv;
                    saveTpmsPrefs();
                    updateTpmsBubble();
                };
                inc.onclick = function () {
                    var nv = tpmsPrefs[cfg.key] + cfg.step;
                    if (cfg.key === 'tmin' && nv >= tpmsPrefs.tmax) { return; }
                    if (cfg.key === 'tmax' && nv <= tpmsPrefs.tmin) { return; }
                    if (nv > cfg.max) { nv = cfg.max; }
                    tpmsPrefs[cfg.key] = nv;
                    saveTpmsPrefs();
                    updateTpmsBubble();
                };
                thrValEls.push({el: val, cfg: cfg});
                tpmsControls.push(dec);
                tpmsControls.push(inc);
            }(thDefs[i]));
        }

        var srow3 = el('div', 'vmt-srow', null, tabTpmsEl);
        scanBtnRef = el('button', 'vmp-btn', 'Qu\u00e9t C33', srow3);
        scanBtnRef.type = 'button';
        scanBtnRef.style.marginLeft = '0';
        scanBtnRef.onclick = function () {
            sendTpmsCmd(tpmsState.sc ? 'scan/0' : 'scan/1');
        };
        swapBtnRef = el('button', 'vmp-btn', '\u0110\u1ea3o l\u1ed1p', srow3);
        swapBtnRef.type = 'button';
        swapBtnRef.onclick = function () {
            swapMode = !swapMode;
            swapFirst = -1;
            updatePanel();
        };
        forgetBtnRef = el('button', 'vmp-btn', 'Qu\u00ean C33', srow3);
        forgetBtnRef.type = 'button';
        forgetBtnRef.onclick = function () {
            swapMode = false;
            swapFirst = -1;
            sendTpmsCmd('forget');
        };
        tpmsControls.push(scanBtnRef);
        tpmsControls.push(swapBtnRef);
        tpmsControls.push(forgetBtnRef);

        scanListEl = el('div', 'vmt-scan', null, tabTpmsEl);

        rebuildControls();
        statusEl = el('div', 'vmp-status', '', panelEl);

        doneBarEl = el('div', '', 'Xong (L\u01b0u v\u1ecb tr\u00ed)', document.body);
        doneBarEl.id = 'vmhud-done';
        doneBarEl.onclick = stopPreview;
    }

    function updatePanel() {
        if (!panelEl) { return; }
        var i;
        tabVmEl.style.display = activeTab === 0 ? 'block' : 'none';
        tabTpmsEl.style.display = activeTab === 1 ? 'block' : 'none';
        tabVmBtn.className = 'vmp-tab' + (activeTab === 0 ? ' vmp-tab-on' : '');
        tabTpmsBtn.className = 'vmp-tab' + (activeTab === 1 ? ' vmp-tab-on' : '');

        for (i = 0; i < modeBtns.length; ++i) {
            modeBtns[i].className = 'vmp-opt vmp-mode' + (prefs.m === i ? ' vmp-on' : '');
        }
        for (i = 0; i < opBtns.length; ++i) {
            opBtns[i].className = 'vmp-opt vmp-op' + (prefs.op === OP_LEVELS[i] ? ' vmp-on' : '');
        }
        for (i = 0; i < tolBtns.length; ++i) {
            tolBtns[i].className = 'vmp-opt vmp-tol' + (prefs.tol === TOL_LEVELS[i] ? ' vmp-on' : '');
        }
        for (i = 0; i < toggleBtns.length; ++i) {
            var t = toggleBtns[i];
            var on = !!prefs[t.cfg.key];
            t.el.textContent = t.cfg.label + ': ' + (on ? 'B\u1eacT' : 'T\u1eaeT');
            t.el.className = 'vmp-tbtn' + (i % 2 === 1 ? ' vmp-tbtn-r' : '') + (on ? ' vmp-on' : '');
        }

        // Update TPMS tab controls
        for (i = 0; i < 4; ++i) {
            var w = tpmsState.w[i] || [-1, -128, 0, 0];
            var h = wheelHealth(w);
            var wc = wheelCards[i];
            var cls = 'vmt-big' + (i === 3 ? ' vmt-big-last' : '');
            if (swapMode && swapFirst === i) { cls += ' vmt-big-sel'; }
            else if (h === 1) { cls += ' vmt-big-warn'; }
            else if (h === 2) { cls += ' vmt-big-dang'; }
            wc.el.className = cls;
            wc.pv.textContent = (w[2] === 4) ? 'ERR' : (fmtPressure(w[0]) + (w[0] >= 0 ? (' ' + TPMS_UNITS[tpmsPrefs.tu]) : ''));
            wc.tv.textContent = wheelHealthText(w);
        }
        for (i = 0; i < tmBtns.length; ++i) {
            tmBtns[i].className = 'vmt-sm' + (tpmsPrefs.tm === i ? ' vmp-on' : '');
        }
        for (i = 0; i < tuBtns.length; ++i) {
            tuBtns[i].className = 'vmt-sm' + (tpmsPrefs.tu === i ? ' vmp-on' : '');
        }
        for (i = 0; i < ttBtns.length; ++i) {
            ttBtns[i].className = 'vmt-sm' + (tpmsPrefs.tt === i ? ' vmp-on' : '');
        }
        for (i = 0; i < thrValEls.length; ++i) {
            var th = thrValEls[i];
            if (th.cfg.key === 'ttmax') {
                th.el.textContent = fmtTemp(tpmsPrefs.ttmax);
            } else {
                th.el.textContent = fmtPressure(tpmsPrefs[th.cfg.key] * 10) + ' ' + TPMS_UNITS[tpmsPrefs.tu];
            }
        }
        scanBtnRef.textContent = tpmsState.sc ? 'D\u1eebng qu\u00e9t' : 'Qu\u00e9t C33';
        scanBtnRef.className = 'vmp-btn' + (tpmsState.sc ? ' vmp-on' : '');
        swapBtnRef.textContent = swapMode ? (swapFirst >= 0 ? 'Ch\u1ecdn b\u00e1nh 2...' : 'Ch\u1ecdn b\u00e1nh 1...') : '\u0110\u1ea3o l\u1ed1p';
        swapBtnRef.className = 'vmp-btn' + (swapMode ? ' vmp-on' : '');

        var sd = tpmsState.sd || [];
        var sKey = '';
        for (i = 0; i < sd.length && i < 4; ++i) { sKey += sd[i].join(',') + ';'; }
        if (sKey !== scanKey) {
            scanKey = sKey;
            while (scanListEl.firstChild) { scanListEl.removeChild(scanListEl.firstChild); }
            scanBtns = [];
            for (i = 0; i < sd.length && i < 4; ++i) {
                (function (dev) {
                    var b = el('button', 'vmt-dev', (dev[3] || 'TPMS') + ' (' + dev[2] + 'dBm)', scanListEl);
                    b.type = 'button';
                    b.onclick = function () {
                        sendTpmsCmd('pair/' + dev[0] + '/' + dev[1] + '/' + (dev[3] || 'TPMS'));
                    };
                    scanBtns.push(b);
                }(sd[i]));
            }
            rebuildControls();
        }

        for (i = 0; i < controls.length; ++i) {
            var ccls = controls[i].className.replace(/\s*vmp-focus/g, '');
            if (panelOpen && i === focusIdx) { ccls += ' vmp-focus'; }
            controls[i].className = ccls;
        }

        var now = new Date().getTime();
        if (!ready) {
            statusEl.textContent = '\u0110ang k\u1ebft n\u1ed1i vmhud_bled...';
        } else if (activeTab === 1) {
            if (swapNotice && now < swapNoticeUntil) {
                statusEl.textContent = swapNotice;
            } else if (!tpmsState.e) {
                statusEl.textContent = 'Ch\u01b0a th\u1ea5y ESP32 USB (/dev/ttyACM0). C\u1eafm ESP32-S3 \u0111\u1ec3 d\u00f9ng TPMS C33.';
            } else if (tpmsState.sc) {
                statusEl.textContent = '\u0110ang qu\u00e9t c\u1ea3m bi\u1ebfn iCar C33... (' + sd.length + ' thi\u1ebft b\u1ecb)';
            } else if (tpmsState.c) {
                statusEl.textContent = '\u0110\u00e3 k\u1ebft n\u1ed1i ' + (tpmsState.nm || tpmsState.mac) + ' | V\u1ecb tr\u00ed: ' + tpmsPrefs.tx + ', ' + tpmsPrefs.ty;
            } else if (tpmsState.mac) {
                statusEl.textContent = '\u0110ang ch\u1edd ' + (tpmsState.nm || tpmsState.mac) + ' k\u1ebft n\u1ed1i...';
            } else {
                statusEl.textContent = 'Ch\u01b0a gh\u00e9p iCar C33. B\u1ea5m "Qu\u00e9t C33" \u0111\u1ec3 t\u00ecm thi\u1ebft b\u1ecb.';
            }
        } else if (pending || tpmsPending) {
            statusEl.textContent = '\u0110ang l\u01b0u c\u00e0i \u0111\u1eb7t...';
        } else if (!liveState.c) {
            statusEl.textContent = '\u0110\u00e3 l\u01b0u. \u0110ang ch\u1edd t\u00edn hi\u1ec7u VietMap Live.';
        } else {
            statusEl.textContent = '\u0110\u00e3 k\u1ebft n\u1ed1i VietMap Live | V\u1ecb tr\u00ed: ' + prefs.x + ', ' + prefs.y;
        }
    }

    function startPreview() {
        previewMode = true;
        panelEl.style.display = 'none';
        doneBarEl.style.display = 'block';
        updateBubble();
    }

    function stopPreview() {
        previewMode = false;
        if (doneBarEl) { doneBarEl.style.display = 'none'; }
        if (panelOpen && panelEl) { panelEl.style.display = 'block'; }
        updatePanel();
        updateBubble();
    }

    function handleInput(key) {
        if (!panelOpen || !/^(cw|ccw|right|left|up|down|select|goBack)$/.test(key)) { return false; }
        var now = new Date().getTime();
        if (lastInput === key && now - lastInputAt < 45) { return true; }
        lastInput = key;
        lastInputAt = now;
        if (previewMode) {
            if (key === 'goBack' || key === 'select') { stopPreview(); }
            return true;
        }
        if (key === 'goBack') {
            closePanel();
        } else if (key === 'select') {
            if (controls[focusIdx]) { controls[focusIdx].click(); }
        } else if (/^(cw|down|right)$/.test(key)) {
            focusIdx = (focusIdx + 1) % controls.length;
        } else if (/^(ccw|up|left)$/.test(key)) {
            focusIdx = (focusIdx + controls.length - 1) % controls.length;
        }
        updatePanel();
        return true;
    }

    function onKeyDown(e) {
        var map = {77: 'cw', 78: 'ccw', 37: 'left', 38: 'up', 39: 'right', 40: 'down', 13: 'select', 8: 'goBack', 27: 'goBack'};
        var k = map[e.keyCode];
        if (k && handleInput(k)) {
            e.preventDefault();
            e.stopPropagation();
        }
    }

    function installControllerHooks() {
        var fw = window.framework;
        if (!fw || controllerHooks.length) { return; }
        function wrap(target, key) {
            if (!target || typeof target[key] !== 'function') { return; }
            var orig = target[key];
            var wrapped = function () {
                if (panelOpen) {
                    var i;
                    for (i = 0; i < arguments.length; ++i) {
                        if (typeof arguments[i] !== 'string') { continue; }
                        if (handleInput(arguments[i])) { return; }
                        if (/^(home|nav|music|phone|favorites)$/i.test(arguments[i])) {
                            closePanel();
                            break;
                        }
                    }
                }
                return orig.apply(this, arguments);
            };
            controllerHooks.push({target: target, key: key, orig: orig, wrapped: wrapped});
            target[key] = wrapped;
        }
        wrap(fw.multicontroller, 'controllerEventCallback');
        wrap(fw.common, 'handleControllerEvent');
    }

    function removeControllerHooks() {
        var i;
        for (i = controllerHooks.length - 1; i >= 0; --i) {
            var h = controllerHooks[i];
            if (h.target[h.key] === h.wrapped) { h.target[h.key] = h.orig; }
        }
        controllerHooks = [];
    }

    function openPanel() {
        buildPanel();
        panelOpen = true;
        previewMode = false;
        swapMode = false;
        swapFirst = -1;
        focusIdx = (activeTab === 0) ? prefs.m : 0;
        rebuildControls();
        openedApp = currentApp();
        openedCtx = currentCtx();
        document.addEventListener('keydown', onKeyDown, true);
        installControllerHooks();
        panelEl.style.display = 'block';
        doneBarEl.style.display = 'none';
        updatePanel();
        updateBubble();
        connectWs();
    }

    function closePanel() {
        if (!panelOpen) { return; }
        panelOpen = false;
        previewMode = false;
        swapMode = false;
        swapFirst = -1;
        if (panelEl) { panelEl.style.display = 'none'; }
        if (doneBarEl) { doneBarEl.style.display = 'none'; }
        document.removeEventListener('keydown', onKeyDown, true);
        removeControllerHooks();
        updateBubble();
    }

    var proto = systemApp.prototype;
    var origBuildList = proto._buildApplicationsDataList;
    var origSelect = proto._menuItemSelectCallback;
    if (typeof origBuildList !== 'function' || typeof origSelect !== 'function') { return; }

    proto._buildApplicationsDataList = function () {
        var list = origBuildList.apply(this, arguments);
        if (!list || !list.items || !list.items.push) { return list; }
        if (this._currentContext && this._currentContext.ctxtId !== 'Applications') { return list; }
        var i;
        for (i = 0; i < list.items.length; ++i) {
            if (list.items[i].appData && list.items[i].appData.appName === APP_NAME) {
                return list;
            }
        }
        list.items.push({
            appData: {
                appName: APP_NAME,
                isVisible: true,
                audioSourceId: 'None',
                mmuiEvent: '_VmHudOsdOpen'
            },
            text1: 'VietMap & TPMS',
            disabled: false,
            itemStyle: 'style01',
            hasCaret: false,
            vuiSelectable: false
        });
        list.itemCount = list.items.length;
        return list;
    };

    proto._menuItemSelectCallback = function (control, item) {
        if (item && item.appName === APP_NAME) {
            if (!panelOpen) { openPanel(); }
            return;
        }
        return origSelect.apply(this, arguments);
    };

    window.VMHudOsd = {
        rx: onRx
    };

    setTimeout(function () {
        connectWs();
        scheduleUiTick();
    }, 3000);
}());
