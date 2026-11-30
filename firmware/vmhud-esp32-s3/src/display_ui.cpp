#include "display_ui.h"

#if defined(VMHUD_HAS_TFT)
#include "pin_config.h"
#include <TFT_eSPI.h>

#if defined(LCD_MODULE_CMD_1)
typedef struct {
  uint8_t cmd;
  uint8_t data[14];
  uint8_t len;
} lcd_cmd_t;

static const lcd_cmd_t kSt7789Init[] = {
    {0x11, {0}, 0 | 0x80},
    {0x3A, {0X05}, 1},
    {0xB2, {0X0B, 0X0B, 0X00, 0X33, 0X33}, 5},
    {0xB7, {0X75}, 1},
    {0xBB, {0X28}, 1},
    {0xC0, {0X2C}, 1},
    {0xC2, {0X01}, 1},
    {0xC3, {0X1F}, 1},
    {0xC6, {0X13}, 1},
    {0xD0, {0XA7}, 1},
    {0xD0, {0XA4, 0XA1}, 2},
    {0xD6, {0XA1}, 1},
    {0xE0, {0XF0, 0X05, 0X0A, 0X06, 0X06, 0X03, 0X2B, 0X32, 0X43, 0X36, 0X11, 0X10, 0X2B, 0X32}, 14},
    {0xE1, {0XF0, 0X08, 0X0C, 0X0B, 0X09, 0X24, 0X2B, 0X22, 0X43, 0X38, 0X15, 0X16, 0X2F, 0X37}, 14},
};

static void runLcdInitSequence(TFT_eSPI &tft) {
  for (uint8_t i = 0; i < (sizeof(kSt7789Init) / sizeof(lcd_cmd_t)); i++) {
    tft.writecommand(kSt7789Init[i].cmd);
    for (int j = 0; j < (kSt7789Init[i].len & 0x7f); j++) {
      tft.writedata(kSt7789Init[i].data[j]);
    }
    if (kSt7789Init[i].len & 0x80) {
      delay(120);
    }
  }
}
#endif

static TFT_eSPI g_tft;
static bool g_ready = false;

void displayInit() {
  pinMode(PIN_POWER_ON, OUTPUT);
  digitalWrite(PIN_POWER_ON, HIGH);
  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, LOW);

  g_tft.init();
#if defined(LCD_MODULE_CMD_1)
  runLcdInitSequence(g_tft);
#endif
  g_tft.setRotation(1);
  g_tft.fillScreen(TFT_BLACK);
  digitalWrite(PIN_LCD_BL, HIGH);
  g_ready = true;

  DisplayState initSt;
  displayUpdate(initSt, true);
}

static const char *shortSignLabel(uint8_t code) {
  switch (code) {
    case 0x10: return "CAM VUOT";
    case 0x11: return "HET CV";
    case 0x12: return "KDC IN";
    case 0x13: return "KDC OUT";
    case 0x14: return "CAM DO";
    case 0x15: return "TRAM THU";
    case 0x16: return "DUONG SAT";
    case 0x17: return "HAM";
    default:   return nullptr;
  }
}

void displayUpdate(const DisplayState &st, bool force) {
  if (!g_ready) {
    return;
  }

  // If force redraw, paint background and static frames
  if (force) {
    g_tft.fillScreen(TFT_BLACK);
  }

  // --- Top Bar (Y: 2..22) ---
  const char *modeLabel = !st.bleConnected ? "ADV" : (st.h50Mode ? "H50" : "H1");
  const uint16_t modeColor = !st.bleConnected ? TFT_ORANGE : (st.h50Mode ? TFT_CYAN : TFT_YELLOW);
  g_tft.setTextColor(modeColor, TFT_BLACK);
  g_tft.setTextPadding(48);
  g_tft.drawString(modeLabel, 4, 4, 2);

  g_tft.fillCircle(58, 12, 4, st.cmuConnected ? TFT_GREEN : TFT_RED);
  g_tft.setTextColor(st.cmuConnected ? TFT_GREEN : TFT_RED, TFT_BLACK);
  g_tft.setTextPadding(54);
  g_tft.drawString(st.cmuConnected ? "CMU:OK" : "CMU:NO", 66, 4, 2);

  g_tft.fillCircle(128, 12, 4, st.bleConnected ? TFT_GREEN : TFT_ORANGE);
  g_tft.setTextColor(st.bleConnected ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
  g_tft.setTextPadding(56);
  g_tft.drawString(st.bleConnected ? "BLE:OK" : "BLE:--", 136, 4, 2);

  g_tft.fillCircle(200, 12, 4, st.cphConnected ? TFT_CYAN : TFT_DARKGREY);
  g_tft.setTextColor(st.cphConnected ? TFT_CYAN : TFT_DARKGREY, TFT_BLACK);
  g_tft.setTextPadding(56);
  g_tft.drawString(st.cphConnected ? "CPH:OK" : "CPH:--", 208, 4, 2);

  g_tft.setTextColor(st.hudInfoOk ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK);
  g_tft.setTextPadding(48);
  g_tft.drawString(st.hudInfoOk ? "READY" : "WAIT", 268, 4, 2);

  // --- Speed Limit Section (Y: 26..92, Left) ---
  g_tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  g_tft.drawString("GIOI HAN", 4, 26, 2);

  g_tft.setTextPadding(92);
  if (st.postedLimit >= 5 && st.postedLimit <= 200) {
    g_tft.setTextColor(st.overspeed ? TFT_RED : TFT_ORANGE, TFT_BLACK);
    g_tft.drawNumber(st.postedLimit, 4, 44, 7);
    g_tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    g_tft.setTextPadding(42);
    g_tft.drawString("km/h", 102, 72, 2);
  } else {
    g_tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
    g_tft.drawString("--", 4, 44, 7);
    g_tft.setTextPadding(42);
    g_tft.drawString("    ", 102, 72, 2);
  }

  // --- Right Panel (Y: 26..92): NEXT speed limit, SIGN, GPS + NAV ---
  g_tft.setTextPadding(164);
  if (st.nextLimit >= 5 && st.nextLimit <= 200) {
    g_tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    char nxtStr[28];
    if (st.nextDist > 0) {
      snprintf(nxtStr, sizeof(nxtStr), "NEXT:%u (%um)", (unsigned)st.nextLimit, (unsigned)st.nextDist);
    } else {
      snprintf(nxtStr, sizeof(nxtStr), "NEXT:%u km/h", (unsigned)st.nextLimit);
    }
    g_tft.drawString(nxtStr, 152, 26, 4);
  } else {
    g_tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
    g_tft.drawString("NEXT: --", 152, 26, 4);
  }

  g_tft.setTextPadding(164);
  if (st.activeSignCode != 0) {
    g_tft.setTextColor(TFT_MAGENTA, TFT_BLACK);
    const char *lbl = shortSignLabel(st.activeSignCode);
    char sgnStr[32];
    if (lbl && st.activeSignDist > 0) {
      snprintf(sgnStr, sizeof(sgnStr), "SIGN:%s %um", lbl, (unsigned)st.activeSignDist);
    } else if (lbl) {
      snprintf(sgnStr, sizeof(sgnStr), "SIGN:%s", lbl);
    } else {
      snprintf(sgnStr, sizeof(sgnStr), "SIGN:0x%02X %um", (unsigned)st.activeSignCode, (unsigned)st.activeSignDist);
    }
    g_tft.drawString(sgnStr, 152, 54, 2);
  } else if (st.navIcon != 0) {
    g_tft.setTextColor(TFT_CYAN, TFT_BLACK);
    char navStr[32];
    snprintf(navStr, sizeof(navStr), "NAV: i%u (%lum)", (unsigned)st.navIcon, (unsigned long)st.navDist);
    g_tft.drawString(navStr, 152, 54, 2);
  } else {
    g_tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
    g_tft.drawString("SIGN: --", 152, 54, 2);
  }

  g_tft.setTextColor(st.overspeed ? TFT_RED : TFT_WHITE, TFT_BLACK);
  g_tft.setTextPadding(164);
  char spdStr[32];
  snprintf(spdStr, sizeof(spdStr), "GPS: %u km/h%s",
           (unsigned)st.currentSpeed, st.overspeed ? " !" : "");
  g_tft.drawString(spdStr, 152, 74, 2);

  // --- Road Name (Y: 96..112) ---
  g_tft.setTextColor(TFT_CYAN, TFT_BLACK);
  g_tft.setTextPadding(312);
  char roadLine[48];
  if (st.currentRoad.length() > 0) {
    if (st.currentRoad.length() > 28) {
      snprintf(roadLine, sizeof(roadLine), "Duong: %.28s...", st.currentRoad.c_str());
    } else {
      snprintf(roadLine, sizeof(roadLine), "Duong: %s", st.currentRoad.c_str());
    }
  } else {
    snprintf(roadLine, sizeof(roadLine), "Duong: --");
  }
  g_tft.drawString(roadLine, 4, 96, 2);

  // --- Divider (Y: 115) ---
  g_tft.drawFastHLine(0, 115, 320, TFT_DARKGREY);

  // --- H50 Debug Line (Y: 119..135) ---
  g_tft.setTextColor(TFT_GREENYELLOW, TFT_BLACK);
  g_tft.setTextPadding(312);
  char h50Line[64];
  snprintf(h50Line, sizeof(h50Line), "H50 #%lu cmd:0x%02X(%uB) HS:%c%c%c",
           (unsigned long)st.h50PktCount,
           (unsigned)st.h50LastCmd,
           (unsigned)st.h50LastLen,
           (st.h50HsMask & 1u) ? 'S' : '.',   // 0xFB Serial
           (st.h50HsMask & 2u) ? 'V' : '.',   // 0xFC Version
           (st.h50HsMask & 4u) ? 'O' : '.');  // 0x24 OBD
  g_tft.drawString(h50Line, 4, 119, 2);

  // --- CMU Sync Line (Y: 136..151) ---
  g_tft.setTextPadding(312);
  if (!st.cmuConnected) {
    g_tft.setTextColor(TFT_RED, TFT_BLACK);
    g_tft.drawString("CMU: NO CONN | VIETMAP-HUD-H50", 4, 136, 2);
  } else if (st.lastEmittedLimit >= 5 && st.lastEmittedLimit <= 200) {
    g_tft.setTextColor(TFT_GREEN, TFT_BLACK);
    char cmuLine[64];
    snprintf(cmuLine, sizeof(cmuLine), "CMU: OK | SPLIM %u (#%lu)",
             (unsigned)st.lastEmittedLimit, (unsigned long)st.splimTxCount);
    g_tft.drawString(cmuLine, 4, 136, 2);
  } else {
    g_tft.setTextColor(TFT_CYAN, TFT_BLACK);
    g_tft.drawString("CMU: OK (Waiting SPLIM...)", 4, 136, 2);
  }

  // --- Packet Counters & Uptime (Y: 153..169) ---
  g_tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  g_tft.setTextPadding(312);
  char diagLine[64];
  uint32_t sec = st.uptimeSec;
  snprintf(diagLine, sizeof(diagLine), "C:%lu N:%lu H:%lu | UP %02u:%02u:%02u",
           (unsigned long)st.camPktCount, (unsigned long)st.navPktCount, (unsigned long)st.hbPktCount,
           (unsigned)(sec / 3600), (unsigned)((sec % 3600) / 60), (unsigned)(sec % 60));
  g_tft.drawString(diagLine, 4, 153, 2);
}

#elif defined(VMHUD_HAS_OLED)
#include "pin_config.h"
#include <Wire.h>
#include <U8g2lib.h>

static U8G2_SSD1306_128X64_NONAME_F_HW_I2C g_u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE, /* clock=*/ OLED_SCL, /* data=*/ OLED_SDA);
static bool g_ready = false;

void displayInit() {
  Wire.begin(OLED_SDA, OLED_SCL);
  g_u8g2.begin();
  g_ready = true;
  DisplayState initSt;
  displayUpdate(initSt, true);
}

void displayUpdate(const DisplayState &st, bool /*force*/) {
  if (!g_ready) {
    return;
  }

  g_u8g2.clearBuffer();

  // Line 1: Header + CMU Status + BLE Status
  g_u8g2.setFont(u8g2_font_6x10_tr);
  g_u8g2.drawStr(0, 9, "VM");
  g_u8g2.drawStr(18, 9, st.cmuConnected ? "[C:OK]" : "[C:NO]");
  g_u8g2.drawStr(58, 9, st.bleConnected ? "[B:OK]" : "[B:ADV]");
  if (st.hudInfoOk) {
    g_u8g2.drawStr(104, 9, "H50");
  }

  // Line 2: Speed Limit & Camera distance
  g_u8g2.setFont(u8g2_font_7x14B_tr);
  char limBuf[32];
  if (st.postedLimit >= 5 && st.postedLimit <= 200) {
    if (st.camDist > 0 && st.camDist < 60000) {
      snprintf(limBuf, sizeof(limBuf), "LIM: %u (%um)", st.postedLimit, st.camDist);
    } else {
      snprintf(limBuf, sizeof(limBuf), "LIM: %u km/h", st.postedLimit);
    }
  } else {
    snprintf(limBuf, sizeof(limBuf), "LIM: --");
  }
  g_u8g2.drawStr(0, 24, limBuf);

  // Line 3: GPS Speed & Road
  g_u8g2.setFont(u8g2_font_6x10_tr);
  char spdBuf[32];
  snprintf(spdBuf, sizeof(spdBuf), "SPD: %u km/h", st.currentSpeed);
  g_u8g2.drawStr(0, 36, spdBuf);

  if (st.currentRoad.length() > 0) {
    char roadBuf[24];
    snprintf(roadBuf, sizeof(roadBuf), "%.20s", st.currentRoad.c_str());
    g_u8g2.drawStr(0, 47, roadBuf);
  } else {
    g_u8g2.drawStr(0, 47, "Road: --");
  }

  // Line 4: CMU UART Status & Packet count
  g_u8g2.drawHLine(0, 50, 128);
  char cmuBuf[32];
  if (!st.cmuConnected) {
    snprintf(cmuBuf, sizeof(cmuBuf), "CMU SPLIM: NO CONN");
  } else if (st.lastEmittedLimit >= 5 && st.lastEmittedLimit <= 200) {
    snprintf(cmuBuf, sizeof(cmuBuf), "CMU: %u (#%u)", st.lastEmittedLimit, (unsigned)st.splimTxCount);
  } else {
    snprintf(cmuBuf, sizeof(cmuBuf), "CMU: CONNECTED");
  }
  g_u8g2.drawStr(0, 61, cmuBuf);

  g_u8g2.sendBuffer();
}

#endif
