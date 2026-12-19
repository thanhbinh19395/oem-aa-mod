// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Shared Mazda Connect (CMU150) OEM HUD lane-guidance codes and cluster glyph
// lookup tables (extracted byte-exact from svcjcinavi.so g_arrLaneInfoMapping).
//
// Header-only: plain enums and inline lookup function, no state and no I/O.

#ifndef LIBPATCH_COMMON_OEM_LANE_GLYPH_H
#define LIBPATCH_COMMON_OEM_LANE_GLYPH_H

#include <stdint.h>

// Per-slot hide sentinel expected by VBS_NAVI_SetRecommLaneReq on the D-Bus wire.
static constexpr uint8_t kVbsLaneHidden = 0xFF;

// OEM lane codes (0..70):
//   0      empty / hidden (mapped to kVbsLaneHidden on VBS_NAVI_SetRecommLaneReq)
//   1..22  recommended lane (single arrow, combo arrow, or HOV/bus/taxi)
//   23..48 recommended multi-direction lane with one highlighted direction
//   49..70 non-recommended (greyed neighbor) lane (base + 48)
enum OemLaneCode : uint8_t {
    OEM_LANE_NONE                       =  0,

    // -- recommended lane, one arrow --
    OEM_LANE_STRAIGHT                   =  1,
    OEM_LANE_SLIGHT_RIGHT               =  2,
    OEM_LANE_RIGHT                      =  3,
    OEM_LANE_SHARP_RIGHT                =  4,
    OEM_LANE_SLIGHT_LEFT                =  5,
    OEM_LANE_LEFT                       =  6,
    OEM_LANE_SHARP_LEFT                 =  7,

    // -- recommended lane, multiple arrows --
    OEM_LANE_COMBO_STRAIGHT_SLIGHT_R    =  8,
    OEM_LANE_COMBO_STRAIGHT_SLIGHT_L    =  9,
    OEM_LANE_COMBO_SLIGHT_L_S_SLIGHT_R  = 10,
    OEM_LANE_COMBO_STRAIGHT_RIGHT       = 11,
    OEM_LANE_COMBO_STRAIGHT_LEFT        = 12,
    OEM_LANE_COMBO_LEFT_STRAIGHT_RIGHT  = 13,
    OEM_LANE_COMBO_SLIGHT_R_SHARP_R     = 14,
    OEM_LANE_COMBO_SLIGHT_L_SHARP_L     = 15,
    OEM_LANE_COMBO_FORK                 = 16,
    OEM_LANE_COMBO_17_ALIAS_11          = 17,
    OEM_LANE_COMBO_18_ALIAS_12          = 18,
    OEM_LANE_COMBO_LEFT_RIGHT_T         = 19,

    // -- recommended lane, special lane types --
    OEM_LANE_HOV                        = 20,
    OEM_LANE_BUS                        = 21,
    OEM_LANE_TAXI                       = 22,

    // -- recommended multi-direction lane, one direction singled out --
    OEM_LANE_REC_C8_STRAIGHT            = 23,
    OEM_LANE_REC_C8_SLIGHT_R            = 24,
    OEM_LANE_REC_C9_STRAIGHT            = 25,
    OEM_LANE_REC_C9_SLIGHT_L            = 26,
    OEM_LANE_REC_C10_STRAIGHT           = 27,
    OEM_LANE_REC_C10_SLIGHT_L           = 28,
    OEM_LANE_REC_C10_SLIGHT_R           = 29,
    OEM_LANE_REC_C11_STRAIGHT           = 30,
    OEM_LANE_REC_C11_RIGHT              = 31,
    OEM_LANE_REC_C12_STRAIGHT           = 32,
    OEM_LANE_REC_C12_LEFT               = 33,
    OEM_LANE_REC_C13_STRAIGHT           = 34,
    OEM_LANE_REC_C13_LEFT               = 35,
    OEM_LANE_REC_C13_RIGHT              = 36,
    OEM_LANE_REC_C14_SLIGHT_R           = 37,
    OEM_LANE_REC_C14_SHARP_R            = 38,
    OEM_LANE_REC_C15_SLIGHT_L           = 39,
    OEM_LANE_REC_C15_SHARP_L            = 40,
    OEM_LANE_REC_C16_SLIGHT_L           = 41,
    OEM_LANE_REC_C16_SLIGHT_R           = 42,
    OEM_LANE_REC_43_ALIAS_30            = 43,
    OEM_LANE_REC_44_ALIAS_31            = 44,
    OEM_LANE_REC_45_ALIAS_32            = 45,
    OEM_LANE_REC_46_ALIAS_33            = 46,
    OEM_LANE_REC_C19_LEFT               = 47,
    OEM_LANE_REC_C19_RIGHT              = 48,

    // -- non-recommended (greyed neighbor) lanes: base + 48 --
    OEM_LANE_NR_STRAIGHT                = 49,
    OEM_LANE_NR_SLIGHT_RIGHT            = 50,
    OEM_LANE_NR_RIGHT                   = 51,
    OEM_LANE_NR_SHARP_RIGHT             = 52,
    OEM_LANE_NR_SLIGHT_LEFT             = 53,
    OEM_LANE_NR_LEFT                    = 54,
    OEM_LANE_NR_SHARP_LEFT              = 55,
    OEM_LANE_NR_COMBO_STRAIGHT_SLIGHT_R = 56,
    OEM_LANE_NR_COMBO_STRAIGHT_SLIGHT_L = 57,
    OEM_LANE_NR_COMBO_SLIGHT_L_S_SLIGHT_R = 58,
    OEM_LANE_NR_COMBO_STRAIGHT_RIGHT    = 59,
    OEM_LANE_NR_COMBO_STRAIGHT_LEFT     = 60,
    OEM_LANE_NR_COMBO_LEFT_STRAIGHT_RIGHT = 61,
    OEM_LANE_NR_COMBO_SLIGHT_R_SHARP_R  = 62,
    OEM_LANE_NR_COMBO_SLIGHT_L_SHARP_L  = 63,
    OEM_LANE_NR_COMBO_FORK              = 64,
    OEM_LANE_NR_COMBO_17_ALIAS_11       = 65,
    OEM_LANE_NR_COMBO_18_ALIAS_12       = 66,
    OEM_LANE_NR_COMBO_LEFT_RIGHT_T      = 67,
    OEM_LANE_NR_HOV                     = 68,
    OEM_LANE_NR_BUS                     = 69,
    OEM_LANE_NR_TAXI                    = 70,
};

// Table A = basic cluster (glyphs 0..35); Table B = extended cluster (glyphs 0..62).
enum OemLaneTable { OEM_LANE_TABLE_A = 0, OEM_LANE_TABLE_B = 1 };

// Convert OEM lane code (0..70) to cluster glyph ID; out-of-range -> 0 (empty).
inline uint8_t oem_lane_glyph(OemLaneCode code, OemLaneTable table)
{
    static const uint8_t A[71] = {
         0, 1, 2, 2, 3, 4, 4, 5, 1, 1, 1, 1,
         1, 1, 1, 1, 1, 1, 1, 1,19,20,21, 6,
         7, 8, 9,10,11,12, 6, 7, 8, 9,10,15,
        13,13,14,15,16,17,18, 6, 7, 8, 9, 9,
         7,22,23,23,24,25,25,26,27,28,29,27,
        28,29,30,31,32,30,31,32,33,34,35
    };
    static const uint8_t B[71] = {
         0, 1, 2,46, 3, 4,47, 5,40,43,36,41,
        44,37,42,45,38,41,44,39,19,20,21, 6,
         7, 8, 9,10,11,12,48,49,51,52,54,56,
        55,13,14,15,16,17,18,48,49,51,52,53,
        50,22,23,57,24,25,58,26,27,28,29,59,
        60,61,30,31,32,59,60,62,33,34,35
    };
    const unsigned c = static_cast<unsigned>(code);
    if (c > 70u) return 0u;
    return (table == OEM_LANE_TABLE_B) ? B[c] : A[c];
}

#endif  // LIBPATCH_COMMON_OEM_LANE_GLYPH_H
