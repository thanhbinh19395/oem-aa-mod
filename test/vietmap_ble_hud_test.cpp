// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Host self-test for the VietMap Live (iPhone) BLE -> ESP32-S3 -> CMU HUD pipeline:
//   1. vmhud::build / Receiver / navigation (CMD 0x40 JPEG, keep-image, idle, nav-end)
//   2. vmhud::classifyGrid16 / classifyRgbImage (all quantized templates + negative rejection)
//   3. End-to-end distance/unit formatting and /tmp/vmnav format contract.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "hud_codec.h"
#include "h50_codec.h"
#include "arrow_classifier.h"
#include "speed_sign_classifier.h"
#include "traffic_sign_classifier.h"
#include "cph_telemetry.h"
#include "rgb_status.h"
#include "blmjcicarplay/hud/next_splim_policy.h"
#include "common/translit.h"

static int g_fail = 0;

#define CHECK(cond, msg) do {                                            \
        if (!(cond)) { printf("  FAIL: %s\n", (msg)); g_fail = 1; }      \
        else         { printf("  ok:   %s\n", (msg)); }                  \
    } while (0)

#define CHECK_EQ_U(got, exp, msg) do {                                   \
        unsigned long _g = (unsigned long)(got), _e = (unsigned long)(exp); \
        if (_g != _e) { printf("  FAIL: %s (got %lu, want %lu)\n",       \
                               (msg), _g, _e); g_fail = 1; }             \
        else          { printf("  ok:   %s = %lu\n", (msg), _g); }       \
    } while (0)

// Deterministic 32-bit checksum mock matching vmhud::Checksum contract.
static bool mock_checksum(const uint8_t *p, size_t n, const uint8_t *uid, uint8_t *out)
{
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 16777619u;
    for (size_t i = 0; i < 16; ++i) h = (h ^ uid[i]) * 16777619u;
    vmhud::put32(out, h);
    return true;
}

static std::vector<uint8_t> build_cmd40_payload(uint8_t dir,
                                                const std::vector<uint8_t> &img_or_keep,
                                                uint32_t dist_m,
                                                const char *next_road,
                                                const char *cur_road,
                                                uint16_t speed)
{
    std::vector<uint8_t> p;
    p.push_back(dir);
    uint8_t be[4];
    vmhud::put32(be, static_cast<uint32_t>(img_or_keep.size()));
    p.insert(p.end(), be, be + 4);
    p.insert(p.end(), img_or_keep.begin(), img_or_keep.end());
    vmhud::put32(be, dist_m);
    p.insert(p.end(), be, be + 4);

    size_t nlen = strlen(next_road);
    p.push_back(static_cast<uint8_t>(nlen));
    p.insert(p.end(), next_road, next_road + nlen);

    size_t clen = strlen(cur_road);
    p.push_back(static_cast<uint8_t>(clen));
    p.insert(p.end(), cur_road, cur_road + clen);

    // 10-byte tail: hours(2), min(1), sec(1), remDist(4), speed(2)
    p.push_back(0); p.push_back(0);
    p.push_back(12); p.push_back(34);
    vmhud::put32(be, 12345u);
    p.insert(p.end(), be, be + 4);
    p.push_back(static_cast<uint8_t>(speed >> 8));
    p.push_back(static_cast<uint8_t>(speed & 0xFF));
    return p;
}

struct RxCapture {
    int count = 0;
    vmhud::Nav lastNav;
    uint8_t lastCmd = 0;
    std::vector<uint8_t> lastImg;
};

static void on_rx_frame(const vmhud::Frame &frame, void *user)
{
    RxCapture *cap = static_cast<RxCapture *>(user);
    cap->lastCmd = frame.command;
    if (vmhud::navigation(frame, cap->lastNav)) {
        cap->count++;
        if (cap->lastNav.image && cap->lastNav.imageSize > 0) {
            cap->lastImg.assign(cap->lastNav.image, cap->lastNav.image + cap->lastNav.imageSize);
        } else {
            cap->lastImg.clear();
        }
    }
}

int main()
{
    printf("=== Test 1: CMD 0x40 with embedded JPEG payload (>2 KB, chunked 20B BLE writes) ===\n");
    {
        std::vector<uint8_t> fakeJpeg(2438, 0x5A);
        fakeJpeg[0] = 0xFF; fakeJpeg[1] = 0xD8;
        fakeJpeg[2436] = 0xFF; fakeJpeg[2437] = 0xD9;

        auto payload = build_cmd40_payload(0xFE, fakeJpeg, 150, "Quốc Lộ 13", "Đường Số 7", 45);
        std::vector<uint8_t> wire(payload.size() + 32, 0);
        size_t wlen = vmhud::build(0x40, payload.data(), payload.size(), 1700000000u,
                                   wire.data(), wire.size(), mock_checksum, false);
        CHECK(wlen > 2450, "CMD 0x40 wire frame built");

        vmhud::Receiver<8192> rx;
        RxCapture cap;
        for (size_t off = 0; off < wlen; off += 20) {
            size_t chunk = (wlen - off < 20) ? (wlen - off) : 20;
            rx.feed(wire.data() + off, chunk, mock_checksum, on_rx_frame, &cap);
        }
        CHECK_EQ_U(cap.count, 1, "decoded 1 CMD 0x40 frame");
        CHECK_EQ_U(cap.lastNav.direction, 0xFE, "direction=0xFE preserved");
        CHECK_EQ_U(cap.lastNav.distance, 150, "distance=150m");
        CHECK_EQ_U(cap.lastNav.speed, 45, "speed=45 km/h");
        CHECK_EQ_U(cap.lastNav.imageSize, 2438, "imageSize=2438 bytes");
        CHECK(!cap.lastNav.keepImage, "keepImage=false on new image");
        CHECK(cap.lastImg.size() == 2438 && cap.lastImg[0] == 0xFF && cap.lastImg[1] == 0xD8,
              "JPEG bytes intact after reassembly");
        CHECK(cap.lastNav.nextSize == strlen("Quốc Lộ 13") &&
              memcmp(cap.lastNav.next, "Quốc Lộ 13", cap.lastNav.nextSize) == 0,
              "nextRoad UTF-8 intact");
    }

    printf("\n=== Test 2: CMD 0x40 keep-previous-arrow (image_len=1, flag=1) ===\n");
    {
        std::vector<uint8_t> keep = { 0x01 };
        auto payload = build_cmd40_payload(0xFE, keep, 120, "Quốc Lộ 13", "", 40);
        uint8_t wire[256];
        size_t wlen = vmhud::build(0x40, payload.data(), payload.size(), 1700000001u,
                                   wire, sizeof(wire), mock_checksum, false);
        vmhud::Receiver<8192> rx;
        RxCapture cap;
        rx.feed(wire, wlen, mock_checksum, on_rx_frame, &cap);
        CHECK_EQ_U(cap.count, 1, "decoded keep-image CMD 0x40");
        CHECK(cap.lastNav.keepImage, "keepImage=true");
        CHECK_EQ_U(cap.lastNav.imageSize, 0, "imageSize=0 on keep-image");
        CHECK_EQ_U(cap.lastNav.distance, 120, "distance=120m");
    }

    printf("\n=== Test 3: CMD 0x40 idle/weather frame (distance=0xFFFFFFFF) ===\n");
    {
        std::vector<uint8_t> keep = { 0x01 };
        auto payload = build_cmd40_payload(0xFE, keep, 0xFFFFFFFFu, "30° mưa vừa", "", 0);
        uint8_t wire[256];
        size_t wlen = vmhud::build(0x40, payload.data(), payload.size(), 1700000002u,
                                   wire, sizeof(wire), mock_checksum, false);
        vmhud::Receiver<8192> rx;
        RxCapture cap;
        rx.feed(wire, wlen, mock_checksum, on_rx_frame, &cap);
        CHECK_EQ_U(cap.count, 1, "decoded idle frame");
        CHECK_EQ_U(cap.lastNav.distance, 0xFFFFFFFFu, "distance=0xFFFFFFFF signals nav idle");
    }

    printf("\n=== Test 4: Arrow classifier self-consistency across all %zu templates ===\n",
           vmhud::kArrowTemplateCount);
    {
        CHECK(vmhud::kArrowTemplateCount >= 50, "template bank populated (>=50 descriptors)");
        size_t matched = 0;
        for (size_t t = 0; t < vmhud::kArrowTemplateCount; ++t) {
            const vmhud::ArrowTemplate &tmpl = vmhud::kArrowTemplates[t];
            uint8_t luma[256];
            for (size_t i = 0; i < 256; ++i) {
                int v = 128 + static_cast<int>(tmpl.vec[i]);
                if (v < 0) v = 0;
                if (v > 255) v = 255;
                luma[i] = static_cast<uint8_t>(v);
            }
            vmhud::ArrowResult res;
            if (vmhud::classifyGrid16(luma, res) && res.icon == tmpl.icon && res.score >= 0.99f) {
                matched++;
            } else {
                printf("  MISS tmpl[%zu] want icon=%u got icon=%u score=%.4f margin=%.4f\n",
                       t, (unsigned)tmpl.icon, (unsigned)res.icon, res.score, res.margin);
            }
        }
        CHECK_EQ_U(matched, vmhud::kArrowTemplateCount, "all templates self-match with score>=0.99");
    }

    printf("\n=== Test 5: Arrow classifier rejects blank, solid, and checkerboard non-arrows ===\n");
    {
        uint8_t blank[256] = {0};
        vmhud::ArrowResult res;
        CHECK(!vmhud::classifyGrid16(blank, res), "all-black image rejected");

        uint8_t solid[256];
        memset(solid, 200, sizeof(solid));
        CHECK(!vmhud::classifyGrid16(solid, res), "uniform gray image rejected");

        uint8_t checker[256];
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 16; ++x)
                checker[y * 16 + x] = ((x + y) & 1) ? 255 : 0;
        CHECK(!vmhud::classifyGrid16(checker, res), "checkerboard noise rejected");
    }

    printf("\n=== Test 6: classifyRgbImage box-downsamples 60x60 RGB identically ===\n");
    {
        // Upsample template 0 to 60x60 RGB and verify exact icon match.
        const vmhud::ArrowTemplate &tmpl = vmhud::kArrowTemplates[0];
        std::vector<uint8_t> rgb(60 * 60 * 3, 0);
        for (int y = 0; y < 60; ++y) {
            int sy = (y * 16) / 60;
            for (int x = 0; x < 60; ++x) {
                int sx = (x * 16) / 60;
                int v = 128 + static_cast<int>(tmpl.vec[sy * 16 + sx]);
                if (v < 0) v = 0;
                if (v > 255) v = 255;
                size_t o = static_cast<size_t>((y * 60 + x) * 3);
                rgb[o] = rgb[o + 1] = rgb[o + 2] = static_cast<uint8_t>(v);
            }
        }
        vmhud::ArrowResult res;
        CHECK(vmhud::classifyRgbImage(rgb.data(), 60, 60, res), "60x60 RGB image classified");
        CHECK_EQ_U(res.icon, tmpl.icon, "60x60 RGB matched expected MazdaIcon");
    }

    printf("\n=== Test 7: CMD 0x01 2-slot camera/speed parser (current vs upcoming) ===\n");
    {
        // Case A: Single-slot steady driving at 60 km/h
        uint8_t p1[4] = { 0x01, 0x00, 0x64, 60 };
        vmhud::Frame f1; f1.command = 1; f1.payload = p1; f1.size = sizeof(p1);
        auto r1 = vmhud::parseCameraFrame(f1, 0);
        CHECK_EQ_U(r1.currentLimit, 60, "single-slot current=60");
        CHECK_EQ_U(r1.nextLimit, 0, "single-slot next=0");

        // Case B: Speed camera on same 60 km/h road -> no next-speed alert
        uint8_t p2[8] = { 0x02, 0x01, 0x2C, 60,  0x01, 0x00, 0x64, 60 };
        vmhud::Frame f2; f2.command = 1; f2.payload = p2; f2.size = sizeof(p2);
        auto r2 = vmhud::parseCameraFrame(f2, 60);
        CHECK_EQ_U(r2.currentLimit, 60, "same-limit camera current=60");
        CHECK_EQ_U(r2.nextLimit, 0, "same-limit camera next=0");

        // Case C: VietMap iOS 2-slot upcoming speed limit 50 at 250m while currently on 60 (slot 1 dist=100)
        uint8_t p3[8] = { 0x01, 0x00, 0xFA, 50,  0x01, 0x00, 0x64, 60 };
        vmhud::Frame f3; f3.command = 1; f3.payload = p3; f3.size = sizeof(p3);
        auto r3 = vmhud::parseCameraFrame(f3, 60);
        CHECK_EQ_U(r3.currentLimit, 60, "2-slot approaching 50: current stays 60");
        CHECK_EQ_U(r3.nextLimit, 50, "2-slot approaching 50: next=50");
        CHECK_EQ_U(r3.nextDist, 250, "2-slot approaching 50: nextDist=250m");

        // Case D: Same layout at 80m (< 100m dummy!) -> continuity still keeps current=60, next=50
        uint8_t p4[8] = { 0x01, 0x00, 0x50, 50,  0x01, 0x00, 0x64, 60 };
        vmhud::Frame f4; f4.command = 1; f4.payload = p4; f4.size = sizeof(p4);
        auto r4 = vmhud::parseCameraFrame(f4, 60);
        CHECK_EQ_U(r4.currentLimit, 60, "2-slot at 80m: current stays 60 (no premature flip)");
        CHECK_EQ_U(r4.nextLimit, 50, "2-slot at 80m: next=50");
        CHECK_EQ_U(r4.nextDist, 80, "2-slot at 80m: nextDist=80m");

        // Case E: Cold start (prev=0) with slot 0 real countdown 300m -> slot 0 is next, slot 1 (dummy 100) is current
        uint8_t p5[8] = { 0x01, 0x01, 0x2C, 80,  0x01, 0x00, 0x64, 60 };
        vmhud::Frame f5; f5.command = 1; f5.payload = p5; f5.size = sizeof(p5);
        auto r5 = vmhud::parseCameraFrame(f5, 0);
        CHECK_EQ_U(r5.currentLimit, 60, "cold-start current=60 (slot 1 dummy dist=100)");
        CHECK_EQ_U(r5.nextLimit, 80, "cold-start next=80 (slot 0 countdown=300m)");
        CHECK_EQ_U(r5.nextDist, 300, "cold-start nextDist=300m");

        // Case F: Reversed slot order (slot 0 current=60, slot 1 upcoming=50 with dummy 100)
        uint8_t p6[8] = { 0x01, 0x00, 0x00, 60,  0x01, 0x00, 0x64, 50 };
        vmhud::Frame f6; f6.command = 1; f6.payload = p6; f6.size = sizeof(p6);
        auto r6 = vmhud::parseCameraFrame(f6, 60);
        CHECK_EQ_U(r6.currentLimit, 60, "reversed-slot continuity current=60");
        CHECK_EQ_U(r6.nextLimit, 50, "reversed-slot continuity next=50");
        CHECK_EQ_U(r6.nextDist, 0, "reversed-slot dummy dist=100 normalized to 0");
    }

    printf("\n=== Test 8: Speed-sign classifier self-consistency across all %zu signs (30..120) ===\n",
           vmhud::kSpeedSignTemplateCount);
    {
        CHECK_EQ_U(vmhud::kSpeedSignTemplateCount, 10, "10 VietMap speed sign templates (30..120)");
        size_t matched = 0;
        for (size_t t = 0; t < vmhud::kSpeedSignTemplateCount; ++t) {
            const vmhud::SpeedSignTemplate &tmpl = vmhud::kSpeedSignTemplates[t];
            uint8_t luma[256];
            memset(luma, 128, sizeof(luma));
            size_t k = 0;
            for (size_t r = vmhud::kSpeedSignRowStart; r < vmhud::kSpeedSignRowEnd; ++r) {
                for (size_t c = vmhud::kSpeedSignColStart; c < vmhud::kSpeedSignColEnd; ++c) {
                    int v = 128 + static_cast<int>(tmpl.vec[k++]);
                    if (v < 0) v = 0;
                    if (v > 255) v = 255;
                    luma[r * 16 + c] = static_cast<uint8_t>(v);
                }
            }
            auto m = vmhud::classifySpeedSignLuma16(luma);
            if (m.limit == tmpl.limit && m.score >= 0.99f) {
                matched++;
            } else {
                printf("  MISS sign[%zu] want=%u got=%u score=%.4f margin=%.4f\n",
                       t, (unsigned)tmpl.limit, (unsigned)m.limit, m.score, m.margin);
            }
        }
        CHECK_EQ_U(matched, vmhud::kSpeedSignTemplateCount, "all 10 speed signs self-match >= 0.99");

        uint8_t blank[256] = {0};
        CHECK_EQ_U(vmhud::classifySpeedSignLuma16(blank).limit, 0, "blank image rejected as speed sign");
        uint8_t checker[256];
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 16; ++x)
                checker[y * 16 + x] = ((x + y) & 1) ? 255 : 0;
        CHECK_EQ_U(vmhud::classifySpeedSignLuma16(checker).limit, 0, "checkerboard rejected as speed sign");
    }

    printf("\n=== Test 9: 10-second Next-Speed-Limit HUD Alert + Deferred Nav Queue ===\n");
    {
        hud_next_splim::AlertController ctrl;
        hud_next_splim::IncomingAlert a1;
        a1.id = 1u; a1.limit = 50u; a1.dist_m = 250u;

        // t=1000ms: New alert id=1 arrives -> holds HUD until t=11000ms
        auto s0 = ctrl.step(1000, &a1, /*cp_guiding=*/true);
        CHECK(s0.active && s0.changed && !s0.just_ended, "alert id=1 activates at t=1000ms");
        CHECK_EQ_U(ctrl.limit(), 50, "alert limit=50");
        CHECK_EQ_U(ctrl.dist_m(), 250, "alert dist=250m");

        // t=3000ms: New navigation turn arrives -> queued, MUST NOT interrupt alert
        ctrl.on_nav_update();
        CHECK(ctrl.has_queued_nav(), "nav update queued during 10s alert");
        a1.dist_m = 180u;
        auto s1 = ctrl.step(3000, &a1, /*cp_guiding=*/true);
        CHECK(s1.active && s1.changed && !s1.just_ended, "same id updates distance without breaking hold");
        CHECK_EQ_U(ctrl.dist_m(), 180, "alert distance updated to 180m");

        // t=9500ms: Repeated same alert_id=1 MUST NOT extend timer past t=11000ms!
        auto s2 = ctrl.step(9500, &a1, /*cp_guiding=*/true);
        CHECK(s2.active && !s2.changed && !s2.just_ended, "still holding at t=9500ms (no redundant repaint)");

        // t=11000ms (exact 10.0s): Alert expires -> just_ended=true so queued nav flushes!
        auto s3 = ctrl.step(11000, &a1, /*cp_guiding=*/true);
        CHECK(!s3.active && s3.just_ended && !s3.run_deferred_clear,
              "alert ends at exact t=11000ms even while same id=1 still present");

        // t=12000ms: Same id=1 still in file -> MUST NOT re-trigger
        auto s4 = ctrl.step(12000, &a1, /*cp_guiding=*/true);
        CHECK(!s4.active && !s4.changed && !s4.just_ended, "same id=1 does not re-trigger after expiry");

        // t=15000ms: New alert id=2 (40 km/h); in-app nav_clear arrives at t=17000ms -> deferred until t=25000ms!
        hud_next_splim::IncomingAlert a2;
        a2.id = 2u; a2.limit = 40u; a2.dist_m = 150u;
        auto s5 = ctrl.step(15000, &a2, /*cp_guiding=*/true);
        CHECK(s5.active && s5.changed, "new alert id=2 activates at t=15000ms");
        CHECK(!ctrl.on_nav_clear(), "in-app nav_clear deferred during active 10s alert");
        auto s6 = ctrl.step(20000, nullptr, /*cp_guiding=*/false);
        CHECK(s6.active && !s6.just_ended, "alert stays active at t=20000ms even after /tmp/vmnextsplim gone");
        auto s7 = ctrl.step(25000, nullptr, /*cp_guiding=*/false);
        CHECK(!s7.active && s7.just_ended && s7.run_deferred_clear,
              "deferred nav_clear executes cleanly at t=25000ms");

        // Full session disconnect aborts active alert immediately
        hud_next_splim::IncomingAlert a3;
        a3.id = 3u; a3.limit = 80u; a3.dist_m = 0u;
        auto s8 = ctrl.step(30000, &a3, /*cp_guiding=*/false);
        CHECK(s8.active, "alert id=3 active");
        ctrl.on_full_clear();
        CHECK(!ctrl.active(), "full_clear aborts active alert immediately");
    }

    printf("\n=== Test 10: VietMap label transliteration for Mazda HUD font ===\n");
    {
        char label[64];
        strncpy(label, hud_next_splim::kAlertLabel, sizeof(label) - 1);
        label[sizeof(label) - 1] = '\0';
        hud_translit::fold(label, '?');
        CHECK(strcmp(label, "T\xC3\xB4" "c \xC4\x91\xC3\xB4 ti\xC3\xAAp theo") == 0,
              "\"Tốc độ tiếp theo\" folds cleanly to 1-/2-byte HUD glyphs (\"Tôc đô tiêp theo\")");
        // Ensure zero '?' fallback characters and zero 3-byte UTF-8 lead bytes (>= 0xE0)
        bool all_hud_safe = true;
        for (size_t i = 0; label[i]; ++i) {
            unsigned char ch = static_cast<unsigned char>(label[i]);
            if (ch == '?' || ch >= 0xE0u) { all_hud_safe = false; break; }
        }
        CHECK(all_hud_safe, "folded label contains zero unrenderable >=U+0800 code points");

        char over_label[64];
        strncpy(over_label, hud_next_splim::kOverspeedLabel, sizeof(over_label) - 1);
        over_label[sizeof(over_label) - 1] = '\0';
        hud_translit::fold(over_label, '?');
        CHECK(strcmp(over_label, "QU\xC3\x81 T\xC3\x94" "C") == 0,
              "\"QUÁ TỐC\" folds cleanly to 1-/2-byte HUD glyphs (\"QUÁ TÔC\")");
        bool over_hud_safe = true;
        for (size_t i = 0; over_label[i]; ++i) {
            unsigned char ch = static_cast<unsigned char>(over_label[i]);
            if (ch == '?' || ch >= 0xE0u) { over_hud_safe = false; break; }
        }
        CHECK(over_hud_safe, "folded overspeed label contains zero unrenderable >=U+0800 code points");
    }

    printf("\n=== Test 11: Traffic/prohibition sign classifier across all %zu templates ===\n",
           vmhud::kTrafficSignTemplateCount);
    {
        CHECK(vmhud::kTrafficSignTemplateCount >= 20, "traffic sign template bank populated (>=20)");
        size_t matched = 0;
        for (size_t t = 0; t < vmhud::kTrafficSignTemplateCount; ++t) {
            const vmhud::TrafficSignTemplate &tmpl = vmhud::kTrafficSignTemplates[t];
            uint8_t luma[256];
            int8_t rb8[64];
            for (size_t i = 0; i < 256; ++i) {
                int v = 128 + static_cast<int>(tmpl.vec[i]);
                if (v < 0) v = 0;
                if (v > 255) v = 255;
                luma[i] = static_cast<uint8_t>(v);
            }
            for (size_t j = 0; j < 64; ++j) {
                int v = static_cast<int>(lroundf(float(tmpl.vec[256 + j]) / 1.5f));
                if (v < -127) v = -127;
                if (v > 127) v = 127;
                rb8[j] = static_cast<int8_t>(v);
            }
            auto m = vmhud::classifyAlertGrids(luma, rb8);
            if (m.speedLimit == 0 && m.signCode == tmpl.signCode && m.score >= 0.98f && m.margin >= 0.04f) {
                matched++;
            } else {
                printf("  MISS traffic[%zu] want=0x%02X got=0x%02X (spd=%u) score=%.4f margin=%.4f\n",
                       t, (unsigned)tmpl.signCode, (unsigned)m.signCode, (unsigned)m.speedLimit,
                       m.score, m.margin);
            }
        }
        CHECK_EQ_U(matched, vmhud::kTrafficSignTemplateCount,
                   "all prohibition/area/camera sign templates self-match without cross-class confusion");

        uint8_t blankLuma[256] = {0};
        int8_t blankRb[64] = {0};
        auto blankRes = vmhud::classifyAlertGrids(blankLuma, blankRb);
        CHECK_EQ_U(blankRes.signCode, vmhud::kSignNone, "blank image rejected by traffic sign classifier");
    }

    printf("\n=== Test 12: CMD 0x06 approaching distance text parser & CMD 0x07/0x47 clear ===\n");
    {
        auto makeCmd06 = [](const char *txt, std::vector<uint8_t> &buf) -> vmhud::Frame {
            buf.assign(9, 0);
            buf[0] = 0x00; buf[1] = 0x20; // posX
            buf[2] = 0x00; buf[3] = 0x40; // posY
            buf[4] = 0x02;                // font
            buf[6] = 0xFF; buf[7] = 0xFF; buf[8] = 0xFF; // RGB
            size_t n = strlen(txt);
            buf.insert(buf.end(), txt, txt + n);
            buf.push_back(0x00);
            vmhud::Frame f;
            f.command = 0x06;
            f.payload = buf.data();
            f.size = buf.size();
            return f;
        };

        std::vector<uint8_t> b;
        char txt[vmhud::kMaxOverlayTextBytes + 1];
        CHECK(vmhud::extractOverlayText(makeCmd06("250 m", b), txt, sizeof(txt)) &&
                  strcmp(txt, "250 m") == 0,
              "CMD 0x06 '250 m' forwarded verbatim");
        CHECK(vmhud::extractOverlayText(makeCmd06("150m", b), txt, sizeof(txt)) &&
                  strcmp(txt, "150m") == 0,
              "CMD 0x06 '150m' forwarded verbatim");
        CHECK(vmhud::extractOverlayText(makeCmd06("  1.2 km \n", b), txt, sizeof(txt)) &&
                  strcmp(txt, "1.2 km") == 0,
              "CMD 0x06 '  1.2 km \\n' trimmed verbatim -> '1.2 km'");
        CHECK(vmhud::extractOverlayText(makeCmd06("0,85km", b), txt, sizeof(txt)) &&
                  strcmp(txt, "0,85km") == 0,
              "CMD 0x06 '0,85km' forwarded verbatim");
        CHECK(!vmhud::extractOverlayText(makeCmd06("   ", b), txt, sizeof(txt)),
              "CMD 0x06 blank string ignored");

        vmhud::Frame clr7; clr7.command = 0x07;
        vmhud::Frame clr47; clr47.command = 0x47;
        CHECK(vmhud::isOverlayTextClear(clr7) && vmhud::isOverlayTextClear(clr47),
              "CMD 0x07 and 0x47 recognized as overlay text clear");
    }

    printf("\n=== Test 13: CPH FFF9 binary frame codec (with raw CMD 0x06 text), XOR, overspeed & buckets ===\n");
    {
        vmhud::CphTelemetryState st;
        st.vietmapConnected = true;
        st.postedSpeedLimit = 60;
        st.currentSpeed = 61;
        st.overspeed = vmhud::evaluateOverspeed(60, 61, false);
        CHECK(!st.overspeed, "61 km/h on 60 limit does not trigger overspeed (+2 hysteresis)");
        st.currentSpeed = 63;
        st.overspeed = vmhud::evaluateOverspeed(60, 63, st.overspeed);
        CHECK(st.overspeed, "63 km/h on 60 limit triggers overspeed");
        st.currentSpeed = 61;
        st.overspeed = vmhud::evaluateOverspeed(60, 61, st.overspeed);
        CHECK(st.overspeed, "61 km/h stays overspeed until <= 60");
        st.currentSpeed = 60;
        st.overspeed = vmhud::evaluateOverspeed(60, 60, st.overspeed);
        CHECK(!st.overspeed, "60 km/h clears overspeed");

        st.upcomingSpeedLimit = 50;
        st.upcomingSpeedDistM = 295;
        st.stickySign1 = vmhud::kSignNoPassingStart;
        st.stickySign2 = vmhud::kSignNoParkingOdd;
        st.activeSignCode = vmhud::kSignResidentialStart;
        st.activeSignDistM = 220;
        st.upcomingSign2Code = vmhud::kSignTollStation;
        st.upcomingSign2DistM = 400;

        uint8_t wire[vmhud::kCphMaxFrameBytes];
        const size_t wireLen = vmhud::encodeCphFrame(st, wire);
        CHECK_EQ_U(wire[0], 0xA8, "magic byte 0xA8");
        CHECK_EQ_U(wire[1], 15, "0-lane length byte = 15");
        CHECK_EQ_U(wireLen, vmhud::kCphMinFrameBytes, "0-lane frame len = 18 bytes");
        CHECK_EQ_U(wire[16], 0, "0-lane laneCount byte = 0");

        vmhud::CphTelemetryState dec;
        CHECK(vmhud::decodeCphFrame(wire, wireLen, dec), "valid 0-lane CPH frame decoded");
        CHECK(dec.vietmapConnected && !dec.overspeed, "flags round-tripped");
        CHECK_EQ_U(dec.postedSpeedLimit, 60, "postedSpeedLimit=60");
        CHECK_EQ_U(dec.stickySign1, vmhud::kSignNoPassingStart, "stickySign1=noPassingStart");
        CHECK_EQ_U(dec.stickySign2, vmhud::kSignNoParkingOdd, "stickySign2=noParkingOdd");
        CHECK_EQ_U(dec.upcomingSpeedLimit, 50, "upcomingSpeedLimit=50");
        CHECK_EQ_U(dec.upcomingSpeedDistM, 295, "upcomingSpeedDistM=295");
        CHECK_EQ_U(dec.activeSignCode, vmhud::kSignResidentialStart, "activeSignCode=residentialStart");
        CHECK_EQ_U(dec.activeSignDistM, 220, "activeSignDistM=220");
        CHECK_EQ_U(dec.upcomingSign2Code, vmhud::kSignTollStation, "upcomingSign2Code=tollStation");
        CHECK_EQ_U(dec.upcomingSign2DistM, 400, "upcomingSign2DistM=400");
        CHECK_EQ_U(dec.laneCount, 0, "decoded laneCount=0");

        // Distance bucket checks: 50 / 100 / 300 / 500
        CHECK_EQ_U(vmhud::quantizeApproachBucket(0), 0, "bucket 0 -> 0");
        CHECK_EQ_U(vmhud::quantizeApproachBucket(45), 50, "bucket 45 -> 50");
        CHECK_EQ_U(vmhud::quantizeApproachBucket(50), 50, "bucket 50 -> 50");
        CHECK_EQ_U(vmhud::quantizeApproachBucket(80), 100, "bucket 80 -> 100");
        CHECK_EQ_U(vmhud::quantizeApproachBucket(250), 300, "bucket 250 -> 300");
        CHECK_EQ_U(vmhud::quantizeApproachBucket(350), 500, "bucket 350 -> 500");
        CHECK_EQ_U(vmhud::quantizeApproachBucket(600), 501, "bucket 600 -> 501");

        // Identical semantic state + 1 km/h GPS drift suppressed on CPH FFF9
        vmhud::CphTelemetryState nextTick = st;
        nextTick.currentSpeed = 59;
        CHECK(!vmhud::isCphSemanticChange(st, nextTick),
              "1 km/h GPS drift suppressed on CPH FFF9");

        // Overspeed transition triggers semantic change on CPH FFF9
        vmhud::CphTelemetryState overTick = st;
        overTick.overspeed = true;
        CHECK(vmhud::isCphSemanticChange(st, overTick),
              "overspeed transition triggers CPH semantic change");

        // Sub-bucket drift suppressed, bucket crossing triggers change
        nextTick.upcomingSpeedDistM = 210; // still 300m bucket
        CHECK(!vmhud::isCphSemanticChange(st, nextTick),
              "upcoming speed sub-bucket drift (295 -> 210, both 300m) suppressed");
        nextTick.upcomingSpeedDistM = 95;  // 100m bucket
        CHECK(vmhud::isCphSemanticChange(st, nextTick),
              "upcoming speed bucket crossing (295 -> 95, 300m -> 100m) triggers change");

        // Sticky sign change triggers semantic change
        vmhud::CphTelemetryState stickyTick = st;
        stickyTick.stickySign2 = vmhud::kSignNoParkingEven;
        CHECK(vmhud::isCphSemanticChange(st, stickyTick),
              "stickySign2 change triggers semantic change");

        // Corrupt XOR checksum byte -> rejected
        wire[wireLen - 1] ^= 0xFF;
        CHECK(!vmhud::decodeCphFrame(wire, wireLen, dec), "corrupted XOR byte rejected");

        // v2 0xA8 with optional 4-lane tail (22 bytes)
        vmhud::CphTelemetryState laneSt = st;
        laneSt.laneCount = 4;
        laneSt.lanes[0] = 54; laneSt.lanes[1] = 49; laneSt.lanes[2] = 31; laneSt.lanes[3] = 3;
        uint8_t laneWire[vmhud::kCphMaxFrameBytes];
        const size_t laneWireLen = vmhud::encodeCphFrame(laneSt, laneWire);
        CHECK_EQ_U(laneWire[0], 0xA8, "lane v2 magic byte 0xA8");
        CHECK_EQ_U(laneWire[1], 19, "lane v2 length byte = 15 + 4");
        CHECK_EQ_U(laneWireLen, 22, "lane v2 total len = 18 + 4 = 22 bytes");
        vmhud::CphTelemetryState laneDec;
        CHECK(vmhud::decodeCphFrame(laneWire, laneWireLen, laneDec), "lane v2 decoded cleanly");
        CHECK_EQ_U(laneDec.laneCount, 4, "decoded laneCount=4");
        CHECK(laneDec.lanes[0] == 54 && laneDec.lanes[1] == 49 &&
              laneDec.lanes[2] == 31 && laneDec.lanes[3] == 3,
              "decoded 4 lane codes match");
        CHECK(vmhud::isCphSemanticChange(st, laneSt), "lane presence triggers CPH semantic change");
        vmhud::CphTelemetryState laneMod = laneSt;
        laneMod.lanes[2] = 30;
        CHECK(vmhud::isCphSemanticChange(laneSt, laneMod), "lane code change triggers CPH semantic change");
        laneWire[laneWireLen - 1] ^= 0x01;
        CHECK(!vmhud::decodeCphFrame(laneWire, laneWireLen, laneDec), "corrupted lane v2 XOR rejected");

        // Verify CMD 0x01 Slot 0 camera alert extraction vs steady posted-limit records
        auto checkCmd01Alert = [](const uint8_t *payload, size_t n, uint8_t prevLim,
                                  uint8_t &outSign, uint16_t &outDist) -> bool {
            vmhud::Frame f;
            f.command = 1;
            f.payload = payload;
            f.size = n;
            const vmhud::CameraParseResult cam = vmhud::parseCameraFrame(f, prevLim);
            return vmhud::extractCmd01CameraAlert(f, cam, outSign, outDist);
        };
        uint8_t cSign = 0;
        uint16_t cDist = 0;
        // 1a) Ordinary 60 km/h road, no camera in Slot 0, Slot 1 has dummy 100m
        const uint8_t roadOnly[8] = {0, 0x00, 0x00, 0, 1, 0x00, 0x64, 60};
        CHECK(!checkCmd01Alert(roadOnly, 8, 60, cSign, cDist),
              "CMD 0x01 ordinary road (Slot 1 dummy 100m) does not false-trigger camera sign");
        // 1b) VietMap iOS 1-item sendCameraInformation on 60 km/h road (Slot 0 = {1, 100m, 60}, Slot 1 = {0,0,0,0})
        const uint8_t roadSlot0Only[8] = {1, 0x00, 0x64, 60, 0, 0x00, 0x00, 0};
        CHECK(!checkCmd01Alert(roadSlot0Only, 8, 60, cSign, cDist),
              "CMD 0x01 8-byte single-entry road limit in Slot 0 does not false-trigger Cam toc do");
        // 1c) 4-byte single-slot road speed limit with non-100m distance
        const uint8_t road4BNon100[4] = {1, 0x00, 0xFA, 60};
        CHECK(!checkCmd01Alert(road4BNon100, 4, 60, cSign, cDist),
              "CMD 0x01 4-byte single-slot road limit never false-triggers Cam toc do");
        // 1d) Duplicate dummy 100m in both slots
        const uint8_t dupDummy100[8] = {1, 0x00, 0x64, 60, 1, 0x00, 0x64, 60};
        CHECK(!checkCmd01Alert(dupDummy100, 8, 60, cSign, cDist),
              "CMD 0x01 duplicate 100m placeholder in both slots ignored");
        // 2) Same-limit speed camera at 350m on 60 km/h road -> disabled per user preference
        const uint8_t spdCam[8] = {1, 0x01, 0x5E, 60, 1, 0x00, 0x64, 60};
        CHECK(!checkCmd01Alert(spdCam, 8, 60, cSign, cDist),
              "CMD 0x01 same-limit speed camera suppressed (camera alerts disabled)");
        // 3) Red-light/traffic camera (type=2, lim=0) at 220m on 60 km/h road -> disabled per user preference
        const uint8_t trfCam[8] = {2, 0x00, 0xDC, 0, 1, 0x00, 0x64, 60};
        CHECK(!checkCmd01Alert(trfCam, 8, 60, cSign, cDist),
              "CMD 0x01 red-light camera suppressed (camera alerts disabled)");
        // 4) Upcoming 50 km/h zone at 300m on 60 km/h road -> owned by upcomingSpeedLimit, not camera sign
        const uint8_t nextZone[8] = {1, 0x01, 0x2C, 50, 1, 0x00, 0x64, 60};
        CHECK(!checkCmd01Alert(nextZone, 8, 60, cSign, cDist),
              "CMD 0x01 upcoming 50 km/h zone yields to upcomingSpeedLimit");
    }

    // ------------------------------------------------------------------
    // Section: Onboard RGB Status LED slow-blink state machine
    // ------------------------------------------------------------------
    printf("\n[RgbStatusBlinker]\n");
    {
        const uint8_t kB = 32;
        const vmhud::RgbColor kOff(0, 0, 0);
        const vmhud::RgbColor kRed    = vmhud::RgbStatusBlinker::slotColor(vmhud::RgbStatusBlinker::kSlotVietMap, kB);
        const vmhud::RgbColor kYellow = vmhud::RgbStatusBlinker::slotColor(vmhud::RgbStatusBlinker::kSlotCmu, kB);
        const vmhud::RgbColor kBlue   = vmhud::RgbStatusBlinker::slotColor(vmhud::RgbStatusBlinker::kSlotCph, kB);

        CHECK(kRed.r == kB && kRed.g == 0 && kRed.b == 0, "VietMap pending color is pure Red");
        CHECK(kYellow.r == kB && kYellow.g > 0 && kYellow.g < kB && kYellow.b == 0,
              "CMU pending color is warm Yellow (R + scaled G, B=0)");
        CHECK(kBlue.r == 0 && kBlue.g == 0 && kBlue.b == kB, "CarPlay Helper pending color is pure Blue");

        // 1) All 3 links waiting -> sequential slow cycle: Red -> Yellow -> Blue -> Red
        vmhud::RgbStatusBlinker b;
        const vmhud::RgbConnState none(false, false, false);
        CHECK(b.update(none, 0, kB) == kRed,       "t=0ms: starts with Red (VietMap waiting)");
        CHECK(b.update(none, 399, kB) == kRed,     "t=399ms: Red stays ON through 400ms window");
        CHECK(b.update(none, 400, kB) == kOff,     "t=400ms: Red turns OFF for 800ms dark gap");
        CHECK(b.update(none, 1199, kB) == kOff,    "t=1199ms: still in dark gap before Yellow");
        CHECK(b.update(none, 1200, kB) == kYellow, "t=1200ms: advances to Yellow (CMU waiting)");
        CHECK(b.update(none, 1600, kB) == kOff,    "t=1600ms: Yellow turns OFF");
        CHECK(b.update(none, 2400, kB) == kBlue,   "t=2400ms: advances to Blue (CPH waiting)");
        CHECK(b.update(none, 2800, kB) == kOff,    "t=2800ms: Blue turns OFF");
        CHECK(b.update(none, 3600, kB) == kRed,    "t=3600ms: wraps back to Red");

        // 2) Early-boot mid-pulse connect (< 400ms) -> immediate extinguish + clean 800ms gap
        b.reset();
        CHECK(b.update(none, 50, kB) == kRed, "t=50ms: Red ON");
        const vmhud::RgbConnState vmAndCmuOk(true, true, false);  // Only CPH waiting now
        CHECK(b.update(vmAndCmuOk, 150, kB) == kOff,
              "t=150ms: VietMap+CMU connect mid-pulse -> Red immediately OFF");
        CHECK(b.update(vmAndCmuOk, 949, kB) == kOff,
              "t=949ms: preserves full 800ms dark gap (modular uint32_t safe for t < 400ms)");
        CHECK(b.update(vmAndCmuOk, 950, kB) == kBlue,
              "t=950ms: skips connected CMU and blinks Blue (CPH waiting)");
        CHECK(b.update(vmAndCmuOk, 1350, kB) == kOff, "t=1350ms: Blue OFF");
        CHECK(b.update(vmAndCmuOk, 2150, kB) == kBlue, "t=2150ms: single pending link repeats Blue");

        // 3) All 3 connected -> LED completely OFF; subsequent disconnect resumes immediately
        const vmhud::RgbConnState allOk(true, true, true);
        CHECK(b.update(allOk, 2200, kB) == kOff, "t=2200ms: all 3 connected -> LED immediately OFF");
        CHECK(b.update(allOk, 50000, kB) == kOff, "t=50000ms: remains completely OFF while all 3 connected");

        const vmhud::RgbConnState cmuDropped(true, false, true);
        CHECK(b.update(cmuDropped, 60000, kB) == kYellow,
              "t=60000ms: CMU timeout -> immediately blinks Yellow");

        // 4) Two pending links (CMU ok, VietMap + CPH waiting) -> alternates Red <-> Blue only
        b.reset();
        const vmhud::RgbConnState cmuOnly(false, true, false);
        CHECK(b.update(cmuOnly, 1000, kB) == kRed,  "CMU-only ok: slot 0 -> Red");
        CHECK(b.update(cmuOnly, 2200, kB) == kBlue, "CMU-only ok: skips Yellow -> Blue");
        CHECK(b.update(cmuOnly, 3400, kB) == kRed,  "CMU-only ok: Blue -> Red");

        // 5) 32-bit millis() wraparound across 0xFFFFFFFF -> 0x00000000
        b.reset();
        const uint32_t tWrapStart = 0xFFFFFF00u;  // 256 ms before 32-bit rollover
        CHECK(b.update(cmuDropped, tWrapStart, kB) == kYellow, "wraparound: Yellow ON at 0xFFFFFF00");
        CHECK(b.update(cmuDropped, tWrapStart + 300u, kB) == kYellow, "wraparound: still ON across 0x0000002C");
        CHECK(b.update(cmuDropped, tWrapStart + 400u, kB) == kOff, "wraparound: OFF at +400ms past rollover");
        CHECK(b.update(cmuDropped, tWrapStart + 1200u, kB) == kYellow, "wraparound: next cycle ON at +1200ms");
    }

    // -------------------------------------------------------------------------
    // H50 BLE protocol codec (GATT FFFF / 9ABC / 1234)
    // -------------------------------------------------------------------------
    printf("\n[H50] VietMap Live H50 AES-CBC framing & telemetry tests\n");
    {
        // Reversible block-CBC mock (XOR with key + CBC chaining with iv) to exercise
        // 16-byte block alignment, IV chaining, and fragmented H50Receiver reassembly.
        auto mockAesCbc = [](bool encrypt, const uint8_t key[16], const uint8_t iv[16],
                             const uint8_t *in, uint8_t *out, size_t len) -> bool {
            if (!key || !iv || !in || !out || len == 0 || (len % 16u) != 0) return false;
            uint8_t chain[16];
            memcpy(chain, iv, 16);
            for (size_t off = 0; off < len; off += 16) {
                uint8_t blk[16];
                memcpy(blk, in + off, 16);
                if (encrypt) {
                    for (size_t i = 0; i < 16; ++i) out[off + i] = blk[i] ^ chain[i] ^ key[i];
                    memcpy(chain, out + off, 16);
                } else {
                    for (size_t i = 0; i < 16; ++i) out[off + i] = blk[i] ^ chain[i] ^ key[i];
                    memcpy(chain, blk, 16);
                }
            }
            return true;
        };

        // 1) Verify key & IV constants match VietMap Live 3.3.2
        CHECK(memcmp(vmhud::kH50AesKey, "Walkiz52832iLock", 16) == 0, "H50 AES key matches Walkiz52832iLock");
        CHECK(memcmp(vmhud::kH50AesIv,  "1234567890ABCDEF", 16) == 0, "H50 AES IV matches 1234567890ABCDEF");

        // 2) Handshake RX reply framing (rxEndIdxMode=true sets [6..7] = 9 + payloadLen)
        const char *seri = "VMS3SM000001";
        uint8_t enc[vmhud::kH50MaxFrameBytes];
        const size_t encLen = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdQuerySerial, reinterpret_cast<const uint8_t *>(seri), strlen(seri),
            0x6789ABCDu, enc, sizeof(enc), mockAesCbc, /*rxEndIdxMode=*/true);
        CHECK_EQ_U(encLen, 32, "H50 querySeri reply padded to 32 bytes (12+11=23 -> 32)");

        uint8_t dec[vmhud::kH50MaxFrameBytes];
        vmhud::H50Frame rf;
        CHECK(vmhud::h50DecryptAndParse(enc, encLen, mockAesCbc, dec, sizeof(dec), rf),
              "H50 querySeri reply decrypts & parses cleanly");
        CHECK_EQ_U(rf.command, vmhud::kH50CmdQuerySerial, "H50 reply cmd == 0xFB");
        CHECK_EQ_U(rf.wireLength, 9u + strlen(seri), "H50 reply [6..7] == 9 + payloadLen");
        CHECK(rf.payloadSize == strlen(seri) && memcmp(rf.payload, seri, strlen(seri)) == 0,
              "H50 reply payload matches serial verbatim");

        // 3) speedLimitAndStick (cmd=0x02) + fragmented BLE write reassembly
        const char *road = "Nguyen Hue";
        uint8_t splimPay[32];
        splimPay[0] = 60;                               // currentSpeedLimit = 60 km/h
        splimPay[1] = vmhud::kH50StickyNoPassingIn;     // sticky1 = no overtaking
        splimPay[2] = vmhud::kH50StickyNone;
        splimPay[3] = 1;                                // encoding flag
        splimPay[4] = static_cast<uint8_t>(strlen(road));
        memcpy(splimPay + 5, road, strlen(road));
        const size_t splimLen = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdSpeedLimitAndStick, splimPay, 5 + strlen(road),
            1700000001u, enc, sizeof(enc), mockAesCbc, /*rxEndIdxMode=*/false);
        CHECK_EQ_U(splimLen, 32, "H50 speedLimitAndStick padded to 32 bytes");

        vmhud::H50Receiver<> rx;
        int gotCount = 0;
        vmhud::H50SpeedLimitState gotSp{};
        std::string gotRoad;
        // Feed in 2 BLE chunks (20B + 12B) to verify fragmented reassembly
        auto onSpFrame = [&](const vmhud::H50Frame &f) {
            if (vmhud::h50ParseSpeedLimitAndStick(f, gotSp)) {
                ++gotCount;
                if (gotSp.roadName && gotSp.roadNameLen > 0) {
                    gotRoad.assign(reinterpret_cast<const char *>(gotSp.roadName), gotSp.roadNameLen);
                }
            }
        };
        rx.feed(enc, 20, mockAesCbc, onSpFrame);
        CHECK_EQ_U(gotCount, 0, "H50Receiver waits for second chunk");
        rx.feed(enc + 20, splimLen - 20, mockAesCbc, onSpFrame);
        CHECK_EQ_U(gotCount, 1, "H50Receiver reassembles fragmented 32B frame");
        CHECK_EQ_U(gotSp.currentSpeedLimit, 60, "H50 speedLimit == 60 km/h");
        CHECK_EQ_U(vmhud::h50StickyAlertToSignCode(gotSp.stickyAlert1), vmhud::kSignNoPassingStart,
                   "H50 sticky NoPassingIn -> kSignNoPassingStart");
        CHECK(gotRoad == road, "H50 roadName decoded verbatim");

        // 4) upcomingAlert (cmd=0x03): Slot 0 = SpeedLimit 50 @ 350m, Slot 1 = ResidentialIn @ 220m
        uint8_t upPay[10] = {
            vmhud::kH50AlertSpeedLimit,    0x00, 0x01, 0x5E, 50,   // 350 m, 50 km/h
            vmhud::kH50AlertResidentialIn, 0x00, 0x00, 0xDC, 0,    // 220 m
        };
        const size_t upLen = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdUpcomingAlert, upPay, sizeof(upPay),
            1700000002u, enc, sizeof(enc), mockAesCbc, /*rxEndIdxMode=*/false);
        vmhud::H50UpcomingAlerts gotUp{};
        int gotUpCount = 0;
        rx.feed(enc, upLen, mockAesCbc, [&](const vmhud::H50Frame &f) {
            if (vmhud::h50ParseUpcomingAlert(f, gotUp)) ++gotUpCount;
        });
        CHECK_EQ_U(gotUpCount, 1, "H50 upcomingAlert parsed");
        CHECK_EQ_U(gotUp.upcomingSpeedLimit, 50, "H50 upcoming speedLimit == 50 km/h");
        CHECK_EQ_U(gotUp.upcomingSpeedDistM, 350, "H50 upcoming speedDist == 350 m");
        CHECK_EQ_U(gotUp.signCode, vmhud::kSignResidentialStart, "H50 upcoming ResidentialIn -> kSignResidentialStart");
        CHECK_EQ_U(gotUp.signDistM, 220, "H50 upcoming signDist == 220 m");

        // 5) Camera, rest-area, stop-lane, and 4 parking sticky codes mapped distinctly
        uint8_t camPay[10] = {
            vmhud::kH50AlertSpeedLimitCamera, 0x00, 0x01, 0x90, 0, // 400m
            vmhud::kH50AlertTrafficCamera,    0x00, 0x00, 0xC8, 0, // 200m
        };
        const size_t camLen = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdUpcomingAlert, camPay, sizeof(camPay),
            1700000003u, enc, sizeof(enc), mockAesCbc, /*rxEndIdxMode=*/false);
        rx.feed(enc, camLen, mockAesCbc, [&](const vmhud::H50Frame &f) {
            vmhud::h50ParseUpcomingAlert(f, gotUp);
        });
        CHECK_EQ_U(gotUp.upcomingSpeedLimit, 0, "H50 camera-only alert has no speed limit");
        CHECK_EQ_U(gotUp.signCode, vmhud::kSignTrafficCamera, "H50 closer TrafficCamera sorted first");
        CHECK_EQ_U(gotUp.signDistM, 200, "H50 TrafficCamera dist == 200 m");
        CHECK_EQ_U(gotUp.sign2Code, vmhud::kSignSpeedCamera, "H50 second SpeedCamera preserved");
        CHECK_EQ_U(gotUp.sign2DistM, 400, "H50 SpeedCamera dist == 400 m");
        CHECK_EQ_U(vmhud::h50UpcomingAlertToSignCode(vmhud::kH50AlertPenaltyCamera), vmhud::kSignPenaltyCamera,
                   "H50 PenaltyCamera -> kSignPenaltyCamera");
        CHECK_EQ_U(vmhud::h50UpcomingAlertToSignCode(vmhud::kH50AlertSpeedLimitCheckpoint), vmhud::kSignSpeedCheckpoint,
                   "H50 SpeedLimitCheckpoint -> kSignSpeedCheckpoint");
        CHECK_EQ_U(vmhud::h50UpcomingAlertToSignCode(vmhud::kH50AlertNationalRestArea), vmhud::kSignRestArea,
                   "H50 NationalRestArea -> kSignRestArea");
        CHECK_EQ_U(vmhud::h50UpcomingAlertToSignCode(vmhud::kH50AlertStopLane), vmhud::kSignStopLane,
                   "H50 StopLane -> kSignStopLane");
        CHECK_EQ_U(vmhud::h50StickyAlertToSignCode(vmhud::kH50StickyNoParkNoStop), vmhud::kSignNoParkNoStop,
                   "H50 sticky NoParkNoStop -> kSignNoParkNoStop");
        CHECK_EQ_U(vmhud::h50StickyAlertToSignCode(vmhud::kH50StickyNoParking), vmhud::kSignNoParking,
                   "H50 sticky NoParking -> kSignNoParking");
        CHECK_EQ_U(vmhud::h50StickyAlertToSignCode(vmhud::kH50StickyNoParkingOdd), vmhud::kSignNoParkingOdd,
                   "H50 sticky NoParkingOdd -> kSignNoParkingOdd");
        CHECK_EQ_U(vmhud::h50StickyAlertToSignCode(vmhud::kH50StickyNoParkingEven), vmhud::kSignNoParkingEven,
                   "H50 sticky NoParkingEven -> kSignNoParkingEven");

        // 6) directionInfo (cmd=0x06) + updateGPSSpeed (cmd=0x50)
        const char *turnRoad = "Le Loi";
        uint8_t dirPay[32];
        dirPay[0] = vmhud::kH50ManeuverTurnLeft;
        dirPay[1] = 0x00; dirPay[2] = 0x01; dirPay[3] = 0x2C;  // 300 m
        dirPay[4] = 1;
        dirPay[5] = static_cast<uint8_t>(strlen(turnRoad));
        memcpy(dirPay + 6, turnRoad, strlen(turnRoad));
        const size_t dirLen = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdDirectionInfo, dirPay, 6 + strlen(turnRoad),
            1700000004u, enc, sizeof(enc), mockAesCbc, /*rxEndIdxMode=*/false);
        vmhud::H50DirectionInfo gotDir{};
        std::string gotTurnRoad;
        rx.feed(enc, dirLen, mockAesCbc, [&](const vmhud::H50Frame &f) {
            if (vmhud::h50ParseDirectionInfo(f, gotDir) && gotDir.roadName && gotDir.roadNameLen > 0) {
                gotTurnRoad.assign(reinterpret_cast<const char *>(gotDir.roadName), gotDir.roadNameLen);
            }
        });
        CHECK_EQ_U(gotDir.mazdaIcon, 2, "H50 TurnLeft -> Mazda HUD_LEFT (2)");
        CHECK_EQ_U(gotDir.distanceM, 300, "H50 directionInfo distance == 300 m");
        CHECK(gotTurnRoad == turnRoad, "H50 directionInfo roadName matches");
        CHECK_EQ_U(vmhud::h50ManeuverToMazdaIcon(vmhud::kH50ManeuverRoundaboutUturn),       37, "H50 RoundaboutUturn -> Mazda 37");
        CHECK_EQ_U(vmhud::h50ManeuverToMazdaIcon(vmhud::kH50ManeuverRoundaboutRight),       40, "H50 RoundaboutRight -> Mazda 40");
        CHECK_EQ_U(vmhud::h50ManeuverToMazdaIcon(vmhud::kH50ManeuverRoundaboutStraight),    43, "H50 RoundaboutStraight -> Mazda 43");
        CHECK_EQ_U(vmhud::h50ManeuverToMazdaIcon(vmhud::kH50ManeuverRoundaboutLeft),        46, "H50 RoundaboutLeft -> Mazda 46");

        uint8_t spdPay[1] = {74};
        const size_t spdLen = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdUpdateGpsSpeed, spdPay, 1,
            1700000005u, enc, sizeof(enc), mockAesCbc, /*rxEndIdxMode=*/false);
        uint8_t gotGps = 0;
        rx.feed(enc, spdLen, mockAesCbc, [&](const vmhud::H50Frame &f) {
            vmhud::h50ParseGpsSpeed(f, gotGps);
        });
        CHECK_EQ_U(gotGps, 74, "H50 updateGPSSpeed == 74 km/h");

        // 7) Concatenated two 16-byte frames in a single BLE write
        uint8_t q1[16];
        uint8_t q2[16];
        const size_t q1Len = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdQuerySerial, nullptr, 0,
            0x11111111u, q1, sizeof(q1), mockAesCbc, /*rxEndIdxMode=*/false);
        const size_t q2Len = vmhud::h50BuildEncryptedFrame(
            vmhud::kH50CmdQueryVersion, nullptr, 0,
            0x22222222u, q2, sizeof(q2), mockAesCbc, /*rxEndIdxMode=*/false);
        CHECK_EQ_U(q1Len, 16, "H50 0xFB query padded to 16 bytes");
        CHECK_EQ_U(q2Len, 16, "H50 0xFC query padded to 16 bytes");
        uint8_t joined[32];
        memcpy(joined, q1, 16);
        memcpy(joined + 16, q2, 16);
        rx.reset();
        uint8_t rxCmds[4] = {0};
        size_t rxCmdCount = 0;
        rx.feed(joined, sizeof(joined), mockAesCbc, [&](const vmhud::H50Frame &f) {
            if (rxCmdCount < 4) rxCmds[rxCmdCount++] = f.command;
        });
        CHECK_EQ_U(rxCmdCount, 2, "H50Receiver decodes both concatenated 16B frames in one write");
        CHECK_EQ_U(rxCmds[0], vmhud::kH50CmdQuerySerial, "First concatenated frame is 0xFB");
        CHECK_EQ_U(rxCmds[1], vmhud::kH50CmdQueryVersion, "Second concatenated frame is 0xFC");

        // 8) H50ReplyQueue FIFO ordering, backoff, wraparound, maxAttempts drop, and reset
        vmhud::H50ReplyQueue<4> rq;
        CHECK(rq.empty(), "H50ReplyQueue starts empty");
        CHECK(rq.push(vmhud::kH50CmdQuerySerial, 101u, 1000u), "Push 0xFB");
        CHECK(rq.push(vmhud::kH50CmdQueryVersion, 102u, 1000u), "Push 0xFC");
        CHECK(rq.push(vmhud::kH50CmdQueryObdVersion, 103u, 1000u), "Push 0x24");
        CHECK_EQ_U(rq.size(), 3, "H50ReplyQueue holds 3 queued replies without overwriting");
        CHECK(rq.front() != nullptr && rq.front()->cmd == vmhud::kH50CmdQuerySerial, "FIFO front is 0xFB");
        CHECK(rq.isFrontReady(1000u), "Front is immediately ready at enqueue time");

        // Failure #1 at t=1000 with 40ms backoff, maxAttempts=2 -> stays queued until t=1040
        CHECK(rq.recordFrontFailure(1000u, 40u, 2u), "First failure schedules retry");
        CHECK(!rq.isFrontReady(1039u), "Not ready before backoff elapses");
        CHECK(rq.isFrontReady(1040u), "Ready once backoff elapses");
        // Failure #2 reaches maxAttempts=2 -> drops 0xFB, advances to 0xFC
        CHECK(!rq.recordFrontFailure(1040u, 40u, 2u), "Second failure drops 0xFB at maxAttempts");
        CHECK_EQ_U(rq.size(), 2, "Remaining queued replies preserved after drop");
        CHECK(rq.front() != nullptr && rq.front()->cmd == vmhud::kH50CmdQueryVersion, "Next front is 0xFC");
        rq.pop();
        CHECK(rq.front() != nullptr && rq.front()->cmd == vmhud::kH50CmdQueryObdVersion, "Next front is 0x24");

        // Wraparound backoff check across UINT32_MAX
        CHECK(rq.recordFrontFailure(0xFFFFFFF0u, 40u, 3u), "Wraparound failure schedules retry past 0xFFFFFFFF");
        CHECK(!rq.isFrontReady(0xFFFFFFFFu), "Wraparound: not ready before target");
        CHECK(rq.isFrontReady(0x00000018u), "Wraparound: ready once wrapped target reached");

        rq.reset();
        CHECK(rq.empty() && rq.front() == nullptr, "H50ReplyQueue reset empties queue");

        // 9) H50 LaneInfo (0x05) parsing, centering, highlighting, and clamping
        {
            vmhud::H50Frame lf;
            vmhud::H50LaneInfo li;

            // 4 lanes centered in 9 slots: [0,0, left, straight, straightRight, right, 0,0,0]
            const uint8_t fourLanes[11] = {
                1, 9,
                vmhud::kH50LaneNone, vmhud::kH50LaneNone,
                vmhud::kH50LaneLeft, vmhud::kH50LaneStraight,
                vmhud::kH50LaneStraightRight, vmhud::kH50LaneRight,
                vmhud::kH50LaneNone, vmhud::kH50LaneNone, vmhud::kH50LaneNone,
            };
            lf.command = vmhud::kH50CmdLaneInfo;
            lf.payload = fourLanes;
            lf.payloadSize = sizeof(fourLanes);
            CHECK(vmhud::h50ParseLaneInfo(lf, li, /*HUD_RIGHT=*/3), "parse 4-lane centered strip");
            CHECK(li.active && li.count == 4, "4 active lanes extracted");
            CHECK_EQ_U(li.oemLanes[0], 54, "left lane greyed (54)");
            CHECK_EQ_U(li.oemLanes[1], 49, "straight lane greyed (49)");
            CHECK_EQ_U(li.oemLanes[2], 31, "straight+right combo highlights right (31)");
            CHECK_EQ_U(li.oemLanes[3], 3,  "right lane recommended (3)");
            CHECK_EQ_U(li.oemLanes[4], 0,  "slot 4 hidden");

            // Recompute for HUD_STRAIGHT (1) -> left & right greyed, straight & straight+right recommended
            vmhud::h50RecomputeOemLanes(li, /*HUD_STRAIGHT=*/1);
            CHECK_EQ_U(li.oemLanes[0], 54, "recompute straight: left greyed (54)");
            CHECK_EQ_U(li.oemLanes[1], 1,  "recompute straight: straight rec (1)");
            CHECK_EQ_U(li.oemLanes[2], 30, "recompute straight: straight+right highlights straight (30)");
            CHECK_EQ_U(li.oemLanes[3], 51, "recompute straight: right greyed (51)");

            // No-match maneuver (destination=8) -> all lanes recommended fallback
            vmhud::h50RecomputeOemLanes(li, /*HUD_DESTINATION=*/8);
            CHECK_EQ_U(li.oemLanes[0], 6,  "no-match fallback: left rec (6)");
            CHECK_EQ_U(li.oemLanes[1], 1,  "no-match fallback: straight rec (1)");
            CHECK_EQ_U(li.oemLanes[2], 30, "no-match fallback: straight+right detail rec (30)");
            CHECK_EQ_U(li.oemLanes[3], 3,  "no-match fallback: right rec (3)");

            // Inactive flag clears lane guidance
            const uint8_t offLanes[11] = {0, 9, 1, 5, 4, 0, 0, 0, 0, 0, 0};
            lf.payload = offLanes;
            lf.payloadSize = sizeof(offLanes);
            CHECK(vmhud::h50ParseLaneInfo(lf, li, 3), "parse activeFlag=0");
            CHECK(!li.active && li.count == 0, "activeFlag=0 clears lanes");

            // 9 active lanes center-cropped to 8
            const uint8_t nineLanes[11] = {
                1, 9,
                vmhud::kH50LaneLeft, vmhud::kH50LaneStraight, vmhud::kH50LaneStraight,
                vmhud::kH50LaneStraight, vmhud::kH50LaneStraight, vmhud::kH50LaneStraight,
                vmhud::kH50LaneStraight, vmhud::kH50LaneStraightRight, vmhud::kH50LaneRight,
            };
            lf.payload = nineLanes;
            lf.payloadSize = sizeof(nineLanes);
            CHECK(vmhud::h50ParseLaneInfo(lf, li, /*HUD_STRAIGHT=*/1), "parse 9 active lanes");
            CHECK(li.active && li.count == 8, "9 lanes cropped to 8");
            CHECK_EQ_U(li.rawLanes[0], vmhud::kH50LaneLeft, "first=0+(9-8)/2 keeps slot 0");
            CHECK_EQ_U(li.rawLanes[7], vmhud::kH50LaneStraightRight, "cropped slot 7 is straightRight");
            CHECK_EQ_U(li.oemLanes[0], 54, "cropped left greyed on straight");
            CHECK_EQ_U(li.oemLanes[7], 30, "cropped straightRight highlights straight");

            // Encrypted round-trip via H50Receiver
            uint8_t encLane[64];
            const size_t encLen = vmhud::h50BuildEncryptedFrame(
                vmhud::kH50CmdLaneInfo, fourLanes, sizeof(fourLanes),
                0x55667788u, encLane, sizeof(encLane), mockAesCbc, /*rxEndIdxMode=*/false);
            CHECK_EQ_U(encLen, 32, "H50 0x05 11B payload padded to 32 bytes");
            bool gotLane = false;
            rx.reset();
            rx.feed(encLane, encLen, mockAesCbc, [&](const vmhud::H50Frame &f) {
                gotLane = vmhud::h50ParseLaneInfo(f, li, /*HUD_RIGHT=*/3);
            });
            CHECK(gotLane && li.active && li.count == 4 && li.oemLanes[2] == 31,
                  "H50Receiver decodes encrypted 0x05 lane frame");
        }
    }

    if (g_fail) {
        printf("\nVIETMAP BLE HUD TEST SUITE FAILED\n");
        return 1;
    }
    printf("\nALL VIETMAP BLE HUD TESTS PASSED\n");
    return 0;
}
