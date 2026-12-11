// GoPro Remote Controller - telecomando BLE per GoPro HERO11 Black
// Hardware: Waveshare ESP32-S3-Touch-AMOLED-1.75C
// Librerie: GFX Library for Arduino, SensorLib, XPowersLib, U8g2, NimBLE-Arduino (>=2.x)
// Placa: ESP32S3 Dev Module | Flash 16MB | PSRAM: OPI | USB CDC On Boot: Enabled
//        Partition: app3M_fat9M_16MB
//
// Gesti: tocca = azione, scorri a sinistra/destra = cambia pagina, tasto BOOT = scatto/REC.

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "Arduino_GFX_Library.h"
#include "TouchDrvCSTXXX.hpp"
#include <U8g2lib.h>
#include "pin_config.h"
#include <XPowersLib.h>
#include "gopro.h"

#define FW_VERSION "1.0"

Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *panel = new Arduino_CO5300(bus, LCD_RESET, 0, LCD_WIDTH, LCD_HEIGHT, 6, 0, 0, 0);
Arduino_Canvas *gfx = new Arduino_Canvas(LCD_WIDTH, LCD_HEIGHT, panel);
TouchDrvCST92xx touch;
XPowersPMU pmu;
Preferences ui;

// ---------------- colori ----------------
#define C565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
static const uint16_t BG = 0x0000, CARD = C565(24, 27, 34), CARD2 = C565(44, 49, 60), TXT = 0xFFFF,
                      DIM = C565(138, 145, 160), ACC = C565(0, 150, 255), REC = C565(255, 52, 52),
                      GRN = C565(60, 220, 120), WARN = C565(255, 176, 0);
#define CX 233
#define NPAGES 5

// ---------------- stato UI ----------------
static int page = 0;
static float pos = 0;               // posizione animata (in pagine)
static bool dragging = false;
static int dragDx = 0;
static uint8_t cfgBright = 160;
static uint16_t cfgOffSec = 60;     // 0 = mai
static bool cfgAuto = true;
static uint32_t lastTouchMs = 0;
static int curBright = -1;
static char toastTxt[44] = "";
static uint32_t toastUntil = 0;
static bool optRec = false;
static uint32_t optUntil = 0, recT0 = 0;
static bool dispRecPrev = false;
static uint32_t flashUntil = 0;
static bool locating = false;
static bool userConn = false;
static uint32_t forgetArm = 0;
static uint32_t lastEvt = 0;
static bool needRedraw = false;
static int setTries = 0;
static uint32_t gFlushUs = 0;
static int espPct = -1;
static bool espChg = false;
static uint32_t lastPmu = 0;
volatile bool gTouchIrq = false;
void IRAM_ATTR touchIsr() { gTouchIrq = true; }

enum Act : uint8_t { A_NONE, A_REC, A_MODE, A_TAG, A_LOCATE, A_SLEEP, A_OFF, A_RECONNECT, A_PAIR, A_SET,
                     A_BRI_DN, A_BRI_UP, A_TIMEOUT, A_AUTO, A_FORGET, A_CANCEL };
struct Hit { int16_t x, y, w, h; uint8_t act; int8_t arg; };
static Hit hits[24];
static int nHits = 0;
static int OX = 0;  // offset orizzontale della pagina che si sta disegnando

// ---------------- opzioni impostazioni video ----------------
struct Opt { const char *n; uint8_t v; };
static const Opt O_RES[] = {{"5.3K", 100}, {"5K", 24}, {"4K", 1}, {"2.7K", 4}, {"1080p", 9}};
static const Opt O_FPS[] = {{"240", 0}, {"120", 1}, {"60", 5}, {"30", 8}, {"24", 10}};
static const Opt O_LNS[] = {{"Wide", 0}, {"Lineare", 4}, {"SuperView", 3}, {"Max SV", 7}, {"HyperView", 9}};
static const Opt O_HS[] = {{"Off", 0}, {"On", 1}, {"Alta", 2}, {"Boost", 3}, {"Auto", 4}};
static const Opt *OPTS[GP_NSET] = {O_RES, O_FPS, O_LNS, O_HS};
static const uint8_t NOPT[GP_NSET] = {5, 5, 5, 5};
static const char *SET_LBL[GP_NSET] = {"Risoluzione", "Fotogrammi/s", "Lente", "Stabilizzazione"};
static const uint16_t OFF_OPTS[] = {0, 30, 60, 120, 300};

// ---------------- helper grafici ----------------
static void txt(const char *s, int x, int cy, const uint8_t *font, uint16_t col, int align = 1) {  // 0 sx, 1 centro, 2 dx
  gfx->setFont(font);
  gfx->setTextColor(col);
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  int px = align == 1 ? x - w / 2 - x1 : align == 2 ? x - w - x1 : x - x1;
  gfx->setCursor(px, cy - y1 - h / 2);
  gfx->print(s);
}
static int txtW(const char *s, const uint8_t *font) {
  gfx->setFont(font);
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  return w;
}
#define F_S u8g2_font_helvB10_tf
#define F_M u8g2_font_helvB14_tf
#define F_L u8g2_font_helvB18_tf
#define F_XL u8g2_font_helvB24_tf
#define F_N u8g2_font_logisoso28_tn
static void hit(int x, int y, int w, int h, Act a, int arg = 0) {
  if (OX != 0 || nHits >= 24) return;
  hits[nHits++] = {(int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, (uint8_t)a, (int8_t)arg};
}
static void button(int x, int y, int w, int h, const char *label, uint16_t fill, uint16_t tc, Act a, int arg = 0, const uint8_t *f = F_M) {
  gfx->fillRoundRect(x + OX, y, w, h, 14, fill);
  txt(label, x + OX + w / 2, y + h / 2, f, tc);
  hit(x, y, w, h, a, arg);
}
static void icon(int kind, int cx, int cy, int s, uint16_t c) {  // 0 video 1 foto 2 timelapse
  if (kind == 0) {
    gfx->fillRoundRect(cx - s, cy - s / 2, s * 3 / 2, s, 4, c);
    gfx->fillTriangle(cx + s / 2 + 3, cy, cx + s + 6, cy - s / 2, cx + s + 6, cy + s / 2, c);
  } else if (kind == 1) {
    gfx->fillRoundRect(cx - s, cy - s / 2 + 2, s * 2, s * 3 / 4 + s / 4, 5, c);
    gfx->fillRect(cx - s / 3, cy - s / 2 - 3, s * 2 / 3, 6, c);
    gfx->fillCircle(cx, cy + 3, s / 2 - 1, CARD);
    gfx->fillCircle(cx, cy + 3, s / 4, c);
  } else {
    gfx->drawCircle(cx, cy, s, c);
    gfx->drawCircle(cx, cy, s - 1, c);
    gfx->drawLine(cx, cy, cx, cy - s + 5, c);
    gfx->drawLine(cx, cy, cx + s / 2, cy + 3, c);
    gfx->fillCircle(cx, cy, 2, c);
  }
}
static const uint16_t MODE_COL[3] = {REC, 0xFFFF, WARN};
static const char *MODE_NAME[3] = {"Video", "Foto", "Timelapse"};

static void toast(const char *s, uint32_t ms = 2500) {
  strlcpy(toastTxt, s, sizeof(toastTxt));
  toastUntil = millis() + ms;
}
static void wakeUI() { lastTouchMs = millis(); }

// ---------------- stato derivato ----------------
static bool isReady() { return gp.state == GP_READY; }
static bool dispRec() {
  if (millis() < optUntil) return optRec;
  return gp.recording;
}
static void fmtTime(char *o, uint32_t s) { snprintf(o, 12, "%02u:%02u", (unsigned)(s / 60 % 100), (unsigned)(s % 60)); }

// ---------------- azioni ----------------
static void doRec() {
  wakeUI();
  if (!isReady()) {
    if (gp.state != GP_IDLE) return;
    userConn = true;
    if (gpHasSaved()) gpConnect(); else gpPair();
    return;
  }
  bool rec = dispRec();
  if (gp.mode == 1) { gpShutter(true); flashUntil = millis() + 180; return; }
  gpShutter(!rec);
  optRec = !rec;
  optUntil = millis() + 2500;
}
static void doAction(uint8_t act, int arg) {
  switch (act) {
    case A_REC: doRec(); break;
    case A_MODE: if (isReady()) gpMode(arg); else toast("Camera non connessa"); break;
    case A_TAG: if (isReady()) { gpHilight(); toast("Tag HiLight aggiunto"); } else toast("Camera non connessa"); break;
    case A_LOCATE: if (isReady()) { locating = !locating; gpLocate(locating); toast(locating ? "La GoPro suona" : "Suono fermato"); } else toast("Camera non connessa"); break;
    case A_SLEEP: if (isReady()) { gpSleep(); toast("GoPro in standby"); } else toast("Camera non connessa"); break;
    case A_OFF: if (isReady()) { gpPowerOff(); toast("GoPro spenta"); } else toast("Camera non connessa"); break;
    case A_RECONNECT: if (gp.state == GP_IDLE) { userConn = true; gpConnect(); } else if (isReady()) toast("Gia' connessa"); break;
    case A_PAIR: if (gp.state == GP_IDLE) { userConn = true; gpPair(); } else if (isReady()) { gpDisconnect(); toast("Disconnessa, riprova"); } break;
    case A_SET: {
      if (!isReady()) { toast("Camera non connessa"); break; }
      setTries = 0;
      int cur = gp.setVal[arg], idx = -1;
      for (int i = 0; i < NOPT[arg]; i++) if (OPTS[arg][i].v == cur) idx = i;
      idx = (idx + 1) % NOPT[arg];
      gpSetSetting(GP_SET_IDS[arg], OPTS[arg][idx].v);
      gp.setVal[arg] = OPTS[arg][idx].v;
      break;
    }
    case A_BRI_DN: cfgBright = max(20, (int)cfgBright - 30); ui.putUChar("bri", cfgBright); break;
    case A_BRI_UP: cfgBright = min(255, (int)cfgBright + 30); ui.putUChar("bri", cfgBright); break;
    case A_TIMEOUT: {
      int i = 0;
      for (int k = 0; k < 5; k++) if (OFF_OPTS[k] == cfgOffSec) i = k;
      cfgOffSec = OFF_OPTS[(i + 1) % 5];
      ui.putUShort("off", cfgOffSec);
      break;
    }
    case A_AUTO: cfgAuto = !cfgAuto; ui.putBool("auto", cfgAuto); gpSetAuto(cfgAuto); break;
    case A_FORGET:
      if (millis() < forgetArm) { gpForget(); forgetArm = 0; toast("Camera dimenticata"); }
      else { forgetArm = millis() + 3000; toast("Tocca ancora per confermare", 3000); }
      break;
    case A_CANCEL: gpCancel(); userConn = false; break;
  }
}

// ---------------- pagine ----------------
static void drawBattery(int x, int cy, int pct, uint16_t col) {
  gfx->drawRoundRect(x + OX, cy - 7, 26, 14, 3, col);
  gfx->fillRect(x + OX + 26, cy - 3, 3, 6, col);
  if (pct >= 0) {
    int w = constrain(pct, 0, 100) * 20 / 100;
    gfx->fillRect(x + OX + 3, cy - 4, w, 8, pct < 20 ? REC : col);
  }
}
static void title(const char *s) { txt(s, CX + OX, 58, F_M, DIM); }

static void pageHome() {
  char b[40];
  // connessione
  uint16_t dc = isReady() ? GRN : (gp.state == GP_IDLE ? DIM : WARN);
  const char *cs = isReady() ? (gp.name[0] ? gp.name : "GoPro") : gp.state == GP_IDLE ? "Non connessa" : gp.state == GP_SCANNING ? "Ricerca..." : gp.state == GP_CONNECTING ? "Connessione..." : "Pairing...";
  int w = txtW(cs, F_M) + 20;
  gfx->fillCircle(CX + OX - w / 2 + 6, 48, 6, dc);
  txt(cs, CX + OX - w / 2 + 20, 48, F_M, TXT, 0);
  // bateria camara + SD
  if (isReady()) {
    drawBattery(138, 78, gp.batPct, TXT);
    if (gp.batPct >= 0) snprintf(b, sizeof b, "%d%%", gp.batPct); else strcpy(b, "--");
    txt(b, 174 + OX, 78, F_S, TXT, 0);
    uint32_t gb = gp.sdKB / 1048576;
    if (gp.sdKB) snprintf(b, sizeof b, "SD %u GB", (unsigned)gb); else strcpy(b, "SD --");
    txt(b, 330 + OX, 78, F_S, DIM, 2);
  }
  // pulsante principale
  const int cx = CX + OX, cy = 214, R = 100;
  bool rec = isReady() && dispRec();
  uint16_t mc = MODE_COL[gp.mode];
  uint32_t t = millis();
  if (rec) {
    int pr = 4 + (int)(4 * (0.5f + 0.5f * sinf(t / 250.0f)));
    gfx->fillCircle(cx, cy, R + pr, REC);
    gfx->fillCircle(cx, cy, R - 6, BG);
    gfx->fillCircle(cx, cy, R - 12, C565(70, 10, 10));
    gfx->fillRoundRect(cx - 26, cy - 58, 52, 52, 10, TXT);
    fmtTime(b, (t - recT0) / 1000);
    txt(b, cx, cy + 46, F_N, TXT);
  } else if (!isReady()) {
    gfx->fillCircle(cx, cy, R + 4, CARD2);
    gfx->fillCircle(cx, cy, R - 4, gp.state == GP_IDLE ? ACC : CARD);
    if (gp.state == GP_IDLE) {
      txt(gpHasSaved() ? "CONNETTI" : "ACCOPPIA", cx, cy, F_L, TXT);
    } else {
      float a = t / 3.0f;
      gfx->fillArc(cx, cy, R - 14, R + 6, a, a + 100, ACC);
      txt("...", cx, cy, F_XL, TXT);
    }
  } else {
    gfx->fillCircle(cx, cy, R + 4, CARD2);
    gfx->fillCircle(cx, cy, R - 4, BG);
    gfx->fillCircle(cx, cy, R - 12, mc);
    uint16_t tc = gp.mode == 1 ? BG : TXT;
    txt(gp.mode == 1 ? "SCATTA" : gp.mode == 2 ? "AVVIA" : "REC", cx, cy, F_XL, tc);
  }
  hit(CX - R, cy - R, 2 * R, 2 * R, A_REC);
  // modos
  for (int i = 0; i < 3; i++) {
    int x = 79 + i * 108;
    bool sel = isReady() && gp.mode == i;
    gfx->fillRoundRect(x + OX, 342, 100, 34, 17, sel ? MODE_COL[i] : CARD);
    txt(i == 0 ? "VIDEO" : i == 1 ? "FOTO" : "TIMELAPSE", x + OX + 50, 359, F_S, sel ? (i == 1 ? BG : TXT) : DIM);
    hit(x, 342, 100, 34, A_MODE, i);
  }
  if (gp.overheat) txt("! CAMERA CALDA", CX + OX, 404, F_S, WARN);
  else txt("scorri per le impostazioni  >", CX + OX, 404, F_S, CARD2);
}

static void pageModes() {
  title("MODALITA'");
  for (int i = 0; i < 3; i++) {
    int y = 84 + i * 82;
    bool sel = isReady() && gp.mode == i;
    gfx->fillRoundRect(83 + OX, y, 300, 72, 16, sel ? CARD2 : CARD);
    if (sel) gfx->drawRoundRect(83 + OX, y, 300, 72, 16, MODE_COL[i]);
    icon(i, 130 + OX, y + 36, 16, MODE_COL[i]);
    txt(MODE_NAME[i], 170 + OX, y + 26, F_L, TXT, 0);
    txt(i == 0 ? "Registra filmati" : i == 1 ? "Scatta fotografie" : "Sequenze accelerate", 170 + OX, y + 52, F_S, DIM, 0);
    hit(83, y, 300, 72, A_MODE, i);
  }
  button(133, 334, 200, 44, "Tag HiLight", CARD2, WARN, A_TAG);
}

static void pageVideo() {
  title("IMPOSTAZIONI VIDEO");
  int ys[4] = {84, 154, 224, 294};
  for (int i = 0; i < GP_NSET; i++) {
    gfx->fillRoundRect(73 + OX, ys[i], 320, 62, 14, CARD);
    txt(SET_LBL[i], 93 + OX, ys[i] + 31, F_S, DIM, 0);
    const char *v = "--";
    for (int k = 0; k < NOPT[i]; k++) if (OPTS[i][k].v == gp.setVal[i]) v = OPTS[i][k].n;
    txt(v, 373 + OX, ys[i] + 31, F_L, isReady() ? ACC : DIM, 2);
    hit(73, ys[i], 320, 62, A_SET, i);
  }
  txt(isReady() ? "tocca una riga per cambiare" : "connetti la camera per modificare", CX + OX, 384, F_S, CARD2);
}

static void pageTools() {
  title("STRUMENTI");
  struct T { const char *l; uint16_t c; Act a; } t[6] = {
    {"Tag HiLight", WARN, A_TAG}, {"Trova GoPro", ACC, A_LOCATE}, {"Standby", TXT, A_SLEEP},
    {"Spegni", REC, A_OFF}, {"Riconnetti", GRN, A_RECONNECT}, {"Nuovo pairing", DIM, A_PAIR}};
  for (int i = 0; i < 6; i++) {
    int x = i % 2 ? 239 : 87, y = 88 + (i / 2) * 86;
    gfx->fillRoundRect(x + OX, y, 140, 76, 16, CARD);
    gfx->fillRoundRect(x + OX + 14, y + 14, 6, 48, 3, t[i].c);
    txt(t[i].l, x + OX + 30, y + 38, F_S, TXT, 0);
    hit(x, y, 140, 76, t[i].a);
  }
  txt(isReady() ? "Camera pronta" : "Camera non connessa", CX + OX, 372, F_S, isReady() ? GRN : DIM);
}

static void pageSettings() {
  title("TELECOMANDO");
  char b[32];
  // luminosita
  gfx->fillRoundRect(73 + OX, 84, 320, 54, 14, CARD);
  txt("Luminosita'", 93 + OX, 111, F_S, DIM, 0);
  snprintf(b, sizeof b, "%d%%", cfgBright * 100 / 255);
  txt(b, 300 + OX, 111, F_M, TXT);
  button(247, 94, 34, 34, "-", CARD2, TXT, A_BRI_DN);
  button(332, 94, 34, 34, "+", CARD2, TXT, A_BRI_UP);
  // timeout
  gfx->fillRoundRect(73 + OX, 148, 320, 54, 14, CARD);
  txt("Spegni schermo", 93 + OX, 175, F_S, DIM, 0);
  if (cfgOffSec == 0) strcpy(b, "mai"); else if (cfgOffSec < 60) snprintf(b, sizeof b, "%d s", cfgOffSec); else snprintf(b, sizeof b, "%d min", cfgOffSec / 60);
  txt(b, 373 + OX, 175, F_M, ACC, 2);
  hit(73, 148, 320, 54, A_TIMEOUT);
  // auto
  gfx->fillRoundRect(73 + OX, 212, 320, 54, 14, CARD);
  txt("Riconnessione auto", 93 + OX, 239, F_S, DIM, 0);
  txt(cfgAuto ? "ON" : "OFF", 373 + OX, 239, F_M, cfgAuto ? GRN : DIM, 2);
  hit(73, 212, 320, 54, A_AUTO);
  // bateria
  gfx->fillRoundRect(73 + OX, 276, 320, 54, 14, CARD);
  txt("Batteria telecomando", 93 + OX, 303, F_S, DIM, 0);
  if (espPct >= 0) snprintf(b, sizeof b, "%d%%%s", espPct, espChg ? " +" : ""); else strcpy(b, "--");
  txt(b, 373 + OX, 303, F_M, TXT, 2);
  // dimentica
  bool armed = millis() < forgetArm;
  button(113, 344, 240, 46, armed ? "Sicuro? Tocca ancora" : "Dimentica GoPro", armed ? REC : CARD2, armed ? TXT : REC, A_FORGET, 0, F_S);
  txt("v" FW_VERSION, CX + OX, 404, F_S, CARD2);
}

static void overlay() {
  if (!userConn || gp.state == GP_IDLE || gp.state == GP_READY) return;
  gfx->fillRoundRect(63, 123, 340, 220, 22, CARD);
  gfx->drawRoundRect(63, 123, 340, 220, 22, ACC);
  float a = millis() / 3.0f;
  gfx->fillArc(CX, 160, 8, 12, a, a + 120, ACC);
  if (gp.state == GP_SCANNING && gp.pairingMode) {
    txt("Metti la GoPro in pairing", CX, 192, F_M, TXT);
    txt("Preferenze > Connessioni >", CX, 222, F_S, DIM);
    txt("Collega dispositivo >", CX, 242, F_S, DIM);
    txt("GoPro App", CX, 262, F_S, DIM);
  } else {
    txt(gp.state == GP_PAIRING ? "Pairing in corso..." : "Connessione alla GoPro...", CX, 205, F_M, TXT);
    txt(gp.state == GP_PAIRING ? "conferma sulla camera se richiesto" : "attendi qualche secondo", CX, 235, F_S, DIM);
  }
  gfx->fillRoundRect(153, 288, 160, 40, 20, CARD2);
  txt("Annulla", CX, 308, F_S, TXT);
  nHits = 0;
  hits[nHits++] = {153, 288, 160, 40, A_CANCEL, 0};
}

static void render() {
  gfx->fillScreen(BG);
  nHits = 0;
  int p0 = (int)floorf(pos), p1 = p0 + 1;
  for (int p = p0; p <= p1; p++) {
    if (p < 0 || p >= NPAGES) continue;
    OX = (int)((p - pos) * LCD_WIDTH);
    if (abs(OX) >= LCD_WIDTH) continue;
    if (abs(OX) < 3) OX = 0;
    switch (p) {
      case 0: pageHome(); break;
      case 1: pageModes(); break;
      case 2: pageVideo(); break;
      case 3: pageTools(); break;
      case 4: pageSettings(); break;
    }
  }
  OX = 0;
  if (fabsf(pos - page) > 0.02f || dragging) nHits = 0;  // solo la pagina ferma e' interattiva
  // puntini pagina
  for (int i = 0; i < NPAGES; i++) {
    int x = CX + (i - NPAGES / 2) * 16;
    gfx->fillCircle(x, 432, i == page ? 4 : 3, i == page ? TXT : CARD2);
  }
  // toast
  if (millis() < toastUntil) {
    int w = txtW(toastTxt, F_S) + 36;
    gfx->fillRoundRect(CX - w / 2, 380, w, 32, 16, CARD2);
    txt(toastTxt, CX, 396, F_S, TXT);
  }
  overlay();
  if (millis() < flashUntil) gfx->fillScreen(TXT);
  uint32_t tf = micros();
  gfx->flush();
  gFlushUs = micros() - tf;
}

// ---------------- input ----------------
static void handleTouch() {
  static uint32_t lastPoll = 0;
  static bool wasPressed = false, swallow = false;
  static int sx, sy, lx, ly;
  static uint32_t st;
  if (millis() - lastPoll < 15) return;
  lastPoll = millis();
  if (!gTouchIrq && !wasPressed) return;
  gTouchIrq = false;
  Wire.beginTransmission(0x5A);
  if (Wire.endTransmission() != 0) return;
  int16_t x, y;
  bool pressed = touch.getPoint(&x, &y, 1) > 0;
  if (pressed && !wasPressed) {
    sx = lx = x; sy = ly = y; st = millis();
    swallow = curBright <= 0 || (cfgOffSec && millis() - lastTouchMs > cfgOffSec * 700UL);
    dragging = false;
    wakeUI();
  } else if (pressed) {
    lx = x; ly = y;
    wakeUI();
    if (!swallow && !dragging && abs(lx - sx) > 16 && abs(lx - sx) > abs(ly - sy)) dragging = true;
  } else if (wasPressed) {
    int dx = lx - sx, dy = ly - sy;
    if (swallow) {
    } else if (dragging) {
      if (dx < -70 && page < NPAGES - 1) page++;
      else if (dx > 70 && page > 0) page--;
      needRedraw = true;
    } else if (abs(dx) < 16 && abs(dy) < 16 && millis() - st < 700) {
      for (int i = 0; i < nHits; i++) {
        Hit &h = hits[i];
        if (sx >= h.x && sx < h.x + h.w && sy >= h.y && sy < h.y + h.h) { doAction(h.act, h.arg); needRedraw = true; break; }
      }
    }
    dragging = false;
    dragDx = 0;
  }
  wasPressed = pressed;
}

static void handleBoot() {
  static bool prev = false;
  static uint32_t t0 = 0;
  bool dn = digitalRead(KEY_BOOT_PIN) == LOW;
  if (dn && !prev) t0 = millis();
  if (!dn && prev && millis() - t0 > 40 && millis() - t0 < 800) {
    bool wasOff = curBright <= 0;
    wakeUI();
    if (!wasOff) doRec();
  }
  prev = dn;
}

static void updateBrightness() {
  uint32_t idle = millis() - lastTouchMs;
  int target = cfgBright;
  if (cfgOffSec) {
    if (idle > cfgOffSec * 1000UL) target = 0;
    else if (idle > cfgOffSec * 700UL) target = max(6, cfgBright / 4);
  }
  if (target != curBright) { panel->setBrightness(target); curBright = target; }
}

static void pollEvents() {
  if (gp.evtSeq != lastEvt) {
    lastEvt = gp.evtSeq;
    uint8_t id = gp.lastId, s = gp.lastStatus;
    if (s == 0) setTries = 0;
    if (s != 0) {
      bool isSet = false;
      for (int i = 0; i < GP_NSET; i++) if (GP_SET_IDS[i] == id) isSet = true;
      if (id == 0xFF) toast("Invio fallito");
      else if (isSet) {
        // combinazione non valida (risoluzione/fps dipendono l'una dall'altra): prova la successiva
        int si = 0;
        for (int i = 0; i < GP_NSET; i++) if (GP_SET_IDS[i] == id) si = i;
        if (setTries < NOPT[si] - 1) {
          setTries++;
          int idx = 0;
          for (int k = 0; k < NOPT[si]; k++) if (OPTS[si][k].v == gp.setVal[si]) idx = k;
          idx = (idx + 1) % NOPT[si];
          gpSetSetting(id, OPTS[si][idx].v);
          gp.setVal[si] = OPTS[si][idx].v;
        } else {
          setTries = 0;
          toast("Nessuna opzione valida ora");
          gpRefreshSettings();
        }
      }
      else { char b[44]; snprintf(b, sizeof b, "Comando rifiutato (0x%02X)", id); toast(b); }
    }
  }
  static GpState prevSt = GP_IDLE;
  if (gp.state != prevSt) {
    if (gp.state == GP_READY) { toast("GoPro connessa"); userConn = false; }
    if (gp.state == GP_IDLE) {
      if (gp.failReason == 1) toast("GoPro non trovata");
      else if (gp.failReason == 2) toast("Connessione fallita");
      else if (gp.failReason == 3) toast("Pairing fallito, riprova");
      userConn = false;
    }
    prevSt = gp.state;
  }
  bool r = isReady() && dispRec();
  if (r && !dispRecPrev) recT0 = (millis() < optUntil) ? millis() : gp.recStartMs;
  dispRecPrev = r;
  if (millis() - lastPmu > 3000) {
    lastPmu = millis();
    espPct = pmu.isBatteryConnect() ? pmu.getBatteryPercent() : -1;
    espChg = pmu.isCharging();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  pinMode(KEY_BOOT_PIN, INPUT_PULLUP);
  Wire.begin(IIC_SDA, IIC_SCL);
  Wire.setTimeOut(50);
  Wire.setTimeout(20);
  if (pmu.begin(Wire, AXP2101_SLAVE_ADDRESS, IIC_SDA, IIC_SCL)) {
    pmu.setBLDO1Voltage(3300);  // alimentazione OLED
    pmu.enableBLDO1();
    pmu.enableBattVoltageMeasure();
  }
  if (!gfx->begin(80000000)) Serial.println("gfx->begin() fallito");
  gfx->setUTF8Print(true);
  panel->setBrightness(cfgBright);

  touch.setPins(TP_RESET, TP_INT);
  bool ok = false;
  for (int i = 0; i < 3 && !ok; i++) { ok = touch.begin(Wire, 0x5A, IIC_SDA, IIC_SCL); if (!ok) delay(150); }
  if (!ok) Serial.println("CST9217 non rilevato");
  touch.reset();
  touch.setMaxCoordinates(LCD_WIDTH, LCD_HEIGHT);
  touch.setMirrorXY(true, true);
  pinMode(TP_INT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TP_INT), touchIsr, FALLING);

  ui.begin("ui", false);
  cfgBright = ui.getUChar("bri", 160);
  cfgOffSec = ui.getUShort("off", 60);
  cfgAuto = ui.getBool("auto", true);
  wakeUI();
  gpBegin(cfgAuto);
  Serial.println("GoPro Remote pronto");
}

static uint32_t uiSig() {
  uint32_t h = 2166136261u;
  auto mix = [&](uint32_t v) { h = (h ^ v) * 16777619u; };
  mix(page); mix(gp.state); mix(gp.pairingMode); mix(gp.mode); mix(gp.batPct + 1); mix(gp.sdKB >> 10);
  mix(gp.overheat); mix(isReady() && dispRec());
  if (isReady() && dispRec()) mix((millis() - recT0) / 1000);
  for (int i = 0; i < GP_NSET; i++) mix(gp.setVal[i] + 1);
  mix(millis() < toastUntil); mix(toastTxt[0] ^ (toastTxt[3] << 8)); mix(userConn); mix(cfgBright); mix(cfgOffSec);
  mix(cfgAuto); mix(espPct + 1); mix(espChg); mix(millis() < forgetArm); mix(millis() < flashUntil);
  mix(gp.name[0]);
  return h;
}

void loop() {
  static uint32_t lastFrame = 0, lastSig = 0;
  handleTouch();
  handleBoot();
  pollEvents();
  updateBrightness();
  pos = page;
  if (curBright == 0) { delay(30); return; }  // schermo spento: nessun disegno
  bool live = isReady() ? dispRec() : (gp.state != GP_IDLE);  // animazioni continue
  uint32_t sg = uiSig();
  bool due = needRedraw || sg != lastSig || (live && millis() - lastFrame >= 40);
  if (due) {
    lastFrame = millis(); lastSig = sg; needRedraw = false;
    uint32_t t0 = micros(); render(); uint32_t dt = micros() - t0;
    static uint32_t acc = 0, n = 0, mx = 0, lastLog = 0;
    acc += dt; n++; if (dt > mx) mx = dt;
    if (millis() - lastLog > 3000) { Serial.printf("render medio %u ms, max %u ms (%u frame), flush %u ms\n", (unsigned)(acc / n / 1000), (unsigned)(mx / 1000), (unsigned)n, (unsigned)(gFlushUs / 1000)); acc = n = mx = 0; lastLog = millis(); }
  } else delay(3);
}
