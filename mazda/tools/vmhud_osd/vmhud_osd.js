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

    var prefs = {
        m: 1,
        x: 610,
        y: 24,
        op: 100,
        sp: 1,
        cam: 0,
        la: 0,
        tol: 0,
        dbg: 0,
        rev: 0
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
    var ws = null;
    var reconnectTimer = null;
    var uiTimer = null;

    var cssEl = null;
    var bubbleEl = null;
    var bubbleKey = '';
    var drawnX = -9999;
    var drawnY = -9999;
    var drawnOp = -1;

    var panelEl = null;
    var doneBarEl = null;
    var statusEl = null;
    var focusIdx = 0;
    var controls = [];
    var modeBtns = [];
    var opBtns = [];
    var tolBtns = [];
    var toggleBtns = [];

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
            '.vmo-cell{display:table-cell;vertical-align:top}',
            '.vmo-pill{display:inline-block;padding:4px 6px;border-radius:36px;background:rgba(24,30,42,0.88);border:1px solid rgba(255,255,255,0.22);white-space:nowrap}',
            '.vmo-card{display:inline-block;background:rgba(24,30,42,0.90);border:1px solid rgba(255,255,255,0.22);border-radius:16px;padding:6px 8px;color:#fff}',
            '.vmo-vcard{border-radius:28px;padding:6px 5px;text-align:center}',
            '.vmo-ucard{border-radius:16px;padding:6px 8px;width:224px;box-sizing:border-box}',
            '.vmo-ring{position:relative;display:inline-block;vertical-align:middle;text-align:center}',
            '.vmo-ring img{display:block;width:100%;height:100%}',
            '.vmo-ring span{position:absolute;left:0;right:0;top:0;bottom:0;font-weight:bold;color:#111;text-align:center}',
            '.vmo-ring-over span{color:#fff}',
            '.vmo-spd-lbl{position:absolute;left:0;right:0;text-align:center;color:#d6e4f2;font-weight:bold}',
            '.vmo-ring-spd span{color:#fff}',
            '.vmo-hsep{height:1px;background:rgba(255,255,255,0.28);margin:5px 0}',
            '.vmo-vsep{display:inline-block;width:1px;height:36px;background:rgba(255,255,255,0.28);vertical-align:middle;margin:0 8px}',
            '.vmo-alert{display:inline-block;vertical-align:top;text-align:center;width:44px;margin:0 2px}',
            '.vmo-alert img{display:block;width:36px;height:36px;margin:0 auto}',
            '.vmo-alert .vmo-ring{width:36px;height:36px;margin:0 auto}',
            '.vmo-alert .vmo-ring span{font-size:15px;line-height:36px}',
            '.vmo-dist{display:block;color:#fff;font-size:12px;font-weight:bold;line-height:14px;margin-top:2px;white-space:nowrap}',
            '.vmo-stk-col{padding-left:5px}',
            '.vmo-stk-col img{display:block;width:34px;height:34px;margin-bottom:4px}',
            '.vmo-stk-row{padding-top:4px;white-space:nowrap}',
            '.vmo-stk-row img{display:inline-block;width:34px;height:34px;margin-right:4px}',
            '.vmo-lanes{text-align:center;background:rgba(12,18,28,0.75);border-radius:10px;padding:3px 4px;margin-bottom:5px;white-space:nowrap}',
            '.vmo-lanes img{display:inline-block;width:22px;height:28px;margin:0 1px}',
            '.vmo-urow{display:table;width:100%}',
            '.vmo-ucell{display:table-cell;vertical-align:middle}',
            '.vmo-unav img{width:34px;height:34px;vertical-align:middle}',
            '.vmo-unav span{font-size:18px;font-weight:bold;color:#fff;vertical-align:middle;margin-left:4px}',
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
            '.vmp-tbtn{display:inline-block;width:364px;height:46px;line-height:42px;text-align:left;padding:0 14px;margin:0 10px 8px 0;background:#1b2c3a;color:#edf4f8;border:2px solid #456076;border-radius:9px;font:bold 16px Arial,sans-serif;box-sizing:border-box;cursor:pointer}',
            '.vmp-tbtn-r{margin-right:0}',
            '.vmp-on{border-color:#78cdc0!important;background:#1f4a42!important}',
            '.vmp-focus{outline:2px solid #e6f7ff}',
            '.vmp-status{font-size:14px;color:#b2c9d8;margin-top:4px;min-height:18px}'
        ].join('\n');
    }

    function makeLimitRing(parent, limit, isOver, size, extraCls) {
        var wrap = el('span', 'vmo-ring' + (isOver ? ' vmo-ring-over' : '') + (extraCls ? (' ' + extraCls) : ''), null, parent);
        wrap.style.width = size + 'px';
        wrap.style.height = size + 'px';
        iconImg(isOver ? 'ring_over' : 'ring_lim', '', wrap);
        var txt = el('span', '', limit > 0 ? String(limit) : '--', wrap);
        var fs = limit >= 100 ? Math.round(size * 0.34) : Math.round(size * 0.42);
        txt.style.fontSize = fs + 'px';
        txt.style.lineHeight = size + 'px';
        return wrap;
    }

    function makeSpeedRing(parent, spd, size, extraCls) {
        var wrap = el('span', 'vmo-ring vmo-ring-spd' + (extraCls ? (' ' + extraCls) : ''), null, parent);
        wrap.style.width = size + 'px';
        wrap.style.height = size + 'px';
        iconImg('ring_spd', '', wrap);
        var num = el('span', '', spd >= 0 ? String(spd) : '--', wrap);
        num.style.fontSize = Math.round(size * 0.34) + 'px';
        num.style.lineHeight = Math.round(size * 0.78) + 'px';
        var unit = el('b', 'vmo-spd-lbl', 'km/h', wrap);
        unit.style.bottom = Math.round(size * 0.14) + 'px';
        unit.style.fontSize = Math.max(8, Math.round(size * 0.17)) + 'px';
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
            iconImg('s' + hex2(sticky[i]), '', col);
        }
    }

    function renderStickyRow(parent, sticky) {
        if (!sticky.length) { return; }
        var row = el('div', 'vmo-stk-row', null, parent);
        var i;
        for (i = 0; i < sticky.length; ++i) {
            iconImg('s' + hex2(sticky[i]), '', row);
        }
    }

    function placeBubble(left, top) {
        if (drawnX === left && drawnY === top) { return; }
        drawnX = left;
        drawnY = top;
        bubbleEl.style.left = left + 'px';
        bubbleEl.style.top = top + 'px';
    }

    function buildBubbleContent(st, mode, showSpd) {
        var upcoming = collectUpcoming(st);
        var sticky = collectSticky(st);
        while (bubbleEl.firstChild) {
            bubbleEl.removeChild(bubbleEl.firstChild);
        }

        var i;
        if (mode === 1) {
            var pill = el('div', 'vmo-pill', null, bubbleEl);
            if (showSpd) {
                makeSpeedRing(pill, st.spd, 50, 'vmo-mr6');
            }
            makeLimitRing(pill, st.lim, !!st.ov, 54, '');
            return;
        }

        if (mode === 2) {
            var wrap2 = el('div', 'vmo-wrap', null, bubbleEl);
            var main2 = el('div', 'vmo-cell', null, wrap2);
            var card2 = el('div', 'vmo-card', null, main2);
            var top2 = el('div', '', null, card2);
            top2.style.whiteSpace = 'nowrap';
            makeLimitRing(top2, st.lim, !!st.ov, 50, '');
            if (showSpd) {
                makeSpeedRing(top2, st.spd, 48, 'vmo-ml6');
            }
            if (upcoming.length) {
                el('div', 'vmo-hsep', null, card2);
                var bot2 = el('div', '', null, card2);
                bot2.style.textAlign = 'center';
                bot2.style.whiteSpace = 'nowrap';
                for (i = 0; i < upcoming.length; ++i) {
                    renderAlertSlot(bot2, upcoming[i]);
                }
            }
            renderStickyCol(wrap2, sticky);
            return;
        }

        if (mode === 3) {
            var card3 = el('div', 'vmo-card', null, bubbleEl);
            card3.style.whiteSpace = 'nowrap';
            if (showSpd) {
                makeSpeedRing(card3, st.spd, 46, 'vmo-mr6');
            }
            makeLimitRing(card3, st.lim, !!st.ov, 50, '');
            if (upcoming.length) {
                el('span', 'vmo-vsep', null, card3);
                for (i = 0; i < upcoming.length; ++i) {
                    renderAlertSlot(card3, upcoming[i]);
                }
            }
            renderStickyRow(bubbleEl, sticky);
            return;
        }

        if (mode === 4) {
            var wrap4 = el('div', 'vmo-wrap', null, bubbleEl);
            var main4 = el('div', 'vmo-cell', null, wrap4);
            var card4 = el('div', 'vmo-card vmo-vcard', null, main4);
            var lim4 = el('div', '', null, card4);
            makeLimitRing(lim4, st.lim, !!st.ov, 50, 'vmo-blk');
            if (showSpd) {
                var spd4 = el('div', 'vmo-mt6', null, card4);
                makeSpeedRing(spd4, st.spd, 46, 'vmo-blk');
            }
            if (upcoming.length) {
                el('div', 'vmo-hsep', null, card4);
                for (i = 0; i < upcoming.length; ++i) {
                    var slot4 = el('div', i > 0 ? 'vmo-mt6' : '', null, card4);
                    renderAlertSlot(slot4, upcoming[i]);
                }
            }
            renderStickyCol(wrap4, sticky);
            return;
        }

        // Mode 5: Ultra (lanes + maneuver + distance + speed limit + CAN speed + alerts)
        var card5 = el('div', 'vmo-card vmo-ucard', null, bubbleEl);
        if (st.ln && st.ln.length) {
            var laneRow = el('div', 'vmo-lanes', null, card5);
            for (i = 0; i < st.ln.length; ++i) {
                iconImg(laneIconName(st.ln[i]), '', laneRow);
            }
        }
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
        makeLimitRing(uright, st.lim, !!st.ov, 42, '');
        if (showSpd) {
            makeSpeedRing(uright, st.spd, 40, 'vmo-ml6');
        }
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

    function ensureBubble() {
        if (bubbleEl) { return; }
        ensureCss();
        bubbleEl = el('div', '', null, document.body);
        bubbleEl.id = 'vmhud-osd';
        bubbleEl.style.display = 'none';
        bubbleEl.addEventListener('touchstart', dragStart, false);
        bubbleEl.addEventListener('mousedown', dragStart, false);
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
            active = true;
            st = PREVIEW_STATE;
        } else if (!panelOpen && effMode > 0 && !isCam && ready && liveState.c) {
            var hasLim = liveState.lim >= 5 && liveState.lim <= 200;
            if (effMode === 1) {
                active = hasLim;
            } else {
                active = hasLim ||
                    liveState.st1 > 0 || liveState.st2 > 0 ||
                    collectUpcoming(liveState).length > 0 ||
                    (effMode === 5 && (liveState.nav || (liveState.ln && liveState.ln.length)));
            }
        }

        if (!active || isCam) {
            if (bubbleEl) { bubbleEl.style.display = 'none'; }
            if (drag) { drag = null; trackDrag(false); }
            return;
        }
        if (drag) { return; }

        ensureBubble();
        var key = [
            effMode, prefs.sp, prefs.cam,
            st.lim, st.spd, st.ov,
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

    function dragStart(e) {
        if (drag || (e.touches && e.touches.length !== 1) ||
            (!e.touches && typeof e.button === 'number' && e.button !== 0)) {
            return;
        }
        var now = new Date().getTime();
        if (e.touches) { lastTouchAt = now; }
        else if (now - lastTouchAt < 500) { return; }
        var pt = getPointer(e, null);
        if (!pt || !bubbleEl) { return; }
        drag = {
            dx: pt.clientX - drawnX,
            dy: pt.clientY - drawnY,
            left: drawnX,
            top: drawnY,
            sx: pt.clientX,
            sy: pt.clientY,
            maxX: maxPos(bubbleEl.offsetWidth, 'innerWidth', 800),
            maxY: maxPos(bubbleEl.offsetHeight, 'innerHeight', 480),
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
            placeBubble(drag.left, drag.top);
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
        if (e.type !== 'touchcancel' && pt) {
            dragUpdate(pt);
            moved = drag.moved;
            if (moved) {
                prefs.x = drag.left;
                prefs.y = drag.top;
            }
        }
        drag = null;
        trackDrag(false);
        if (moved) { savePrefs(); }
        updateBubble();
        e.preventDefault();
        e.stopPropagation();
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
            prefs.sp, prefs.cam, prefs.la, prefs.tol, prefs.dbg, prefs.rev
        ].join('/');
        try {
            ws.send(msg);
        } catch (err) {
            // Reconnect handler will retry pending save once socket recovers.
        }
    }

    function savePrefs() {
        prefs.rev = prefs.rev >= 2147483647 ? 1 : (prefs.rev + 1);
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
            if (pending) { sendSave(); }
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
            updatePanel();
            updateBubble();
            scheduleReconnect();
        };
        sock.onclose = function () {
            if (ws !== sock) { return; }
            ws = null;
            ready = false;
            liveState.c = 0;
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
        if (data.p && (!pending || data.p.rev === prefs.rev)) {
            if (!drag) {
                prefs.x = data.p.x;
                prefs.y = data.p.y;
            }
            prefs.m = data.p.m;
            prefs.op = OP_LEVELS.indexOf(data.p.op) >= 0 ? data.p.op : 100;
            prefs.sp = data.p.sp ? 1 : 0;
            prefs.cam = data.p.cam ? 1 : 0;
            prefs.la = data.p.la ? 1 : 0;
            prefs.tol = data.p.tol || 0;
            prefs.dbg = data.p.dbg ? 1 : 0;
            prefs.rev = data.p.rev || 0;
            pending = false;
        }
        updatePanel();
        updateBubble();
    }

    function buildPanel() {
        if (panelEl) { return; }
        ensureCss();
        panelEl = el('div', '', null, document.body);
        panelEl.id = 'vmhud-panel';

        var hdr = el('div', 'vmp-hdr', null, panelEl);
        el('h2', '', 'VietMap Overlay', hdr);
        var hbtns = el('div', 'vmp-hdr-btns', null, hdr);
        var previewBtn = el('button', 'vmp-btn', 'Xem th\u1eed / K\u00e9o', hbtns);
        previewBtn.type = 'button';
        previewBtn.onclick = startPreview;
        var backBtn = el('button', 'vmp-btn', 'Quay l\u1ea1i', hbtns);
        backBtn.type = 'button';
        backBtn.onclick = closePanel;

        el('div', 'vmp-lbl', 'B\u1ed1 c\u1ee5c hi\u1ec3n th\u1ecb', panelEl);
        var mrow = el('div', 'vmp-row', null, panelEl);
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
                controls.push(b);
            }(i));
        }

        var row2 = el('div', 'vmp-row', null, panelEl);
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
                controls.push(b);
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
                controls.push(b);
            }(TOL_LEVELS[i]));
        }

        var tgrid = el('div', 'vmp-tgrid', null, panelEl);
        var toggles = [
            {key: 'sp', label: 'Hi\u1ec7n t\u1ed1c \u0111\u1ed9 CAN'},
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
                controls.push(b);
            }(toggles[i], i));
        }

        controls.push(previewBtn);
        controls.push(backBtn);
        statusEl = el('div', 'vmp-status', '', panelEl);

        doneBarEl = el('div', '', 'Xong (L\u01b0u v\u1ecb tr\u00ed)', document.body);
        doneBarEl.id = 'vmhud-done';
        doneBarEl.onclick = stopPreview;
    }

    function updatePanel() {
        if (!panelEl) { return; }
        var i;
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
        for (i = 0; i < controls.length; ++i) {
            var cls = controls[i].className.replace(/\s*vmp-focus/g, '');
            if (panelOpen && i === focusIdx) { cls += ' vmp-focus'; }
            controls[i].className = cls;
        }
        if (!ready) {
            statusEl.textContent = '\u0110ang k\u1ebft n\u1ed1i vmhud_bled...';
        } else if (pending) {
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
        focusIdx = prefs.m;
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
            text1: 'VietMap Overlay',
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
