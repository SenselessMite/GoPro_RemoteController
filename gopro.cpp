#include "gopro.h"
#include <NimBLEDevice.h>
#include <Preferences.h>

GpStatus gp;
const uint8_t GP_SET_IDS[GP_NSET] = {2, 3, 121, 135};

#define U_SVC "0000fea6-0000-1000-8000-00805f9b34fb"
#define U_CMD "b5f90072-aa8d-11e3-9046-0002a5d5c51b"
#define U_CMD_RSP "b5f90073-aa8d-11e3-9046-0002a5d5c51b"
#define U_SET "b5f90074-aa8d-11e3-9046-0002a5d5c51b"
#define U_SET_RSP "b5f90075-aa8d-11e3-9046-0002a5d5c51b"
#define U_QRY "b5f90076-aa8d-11e3-9046-0002a5d5c51b"
#define U_QRY_RSP "b5f90077-aa8d-11e3-9046-0002a5d5c51b"

struct GpMsg { uint8_t ch; uint8_t len; uint8_t d[16]; };  // ch: 0 comandi, 1 impostazioni, 2 query
enum Req : uint8_t { REQ_NONE, REQ_PAIR, REQ_CONNECT, REQ_DISCONNECT };

static Preferences prefs;
static NimBLEClient *client = nullptr;
static NimBLERemoteCharacteristic *ch[3] = {nullptr, nullptr, nullptr};
static QueueHandle_t q;
static volatile Req req = REQ_NONE;
static volatile bool cancelFlag = false;
static bool autoConn = true;
static uint32_t nextTry = 0;
static uint32_t lastKeep = 0;

// ---------- salvataggio camera ----------
static bool loadSaved(std::string &addr, uint8_t &type) {
  prefs.begin("gopro", true);
  String a = prefs.getString("addr", "");
  type = prefs.getUChar("type", 0);
  String n = prefs.getString("name", "");
  prefs.end();
  if (a.length() < 11) return false;
  addr = a.c_str();
  strlcpy(gp.name, n.c_str(), sizeof(gp.name));
  return true;
}
bool gpHasSaved() { std::string a; uint8_t t; return loadSaved(a, t); }
static void save(const std::string &addr, uint8_t type, const std::string &name) {
  prefs.begin("gopro", false);
  prefs.putString("addr", addr.c_str());
  prefs.putUChar("type", type);
  prefs.putString("name", name.c_str());
  prefs.end();
}

// ---------- ricezione ----------
static void applyStatus(uint8_t id, uint32_t v) {
  switch (id) {
    case 70: gp.batPct = (int)v; break;
    case 10:
      if (v && !gp.recording) gp.recStartMs = millis();
      gp.recording = v != 0;
      break;
    case 8: gp.busy = v != 0; break;
    case 6: gp.overheat = v != 0; break;
    case 54: gp.sdKB = v; break;
    case 43: if (v >= 1000 && v <= 1002) gp.mode = (int)v - 1000; break;
  }
}
static void applySetting(uint8_t id, uint32_t v) {
  for (int i = 0; i < GP_NSET; i++)
    if (GP_SET_IDS[i] == id) gp.setVal[i] = (int)v;
}
// recorre las entradas id,len,valor; devuelve true si consume el paquete exacto
static bool walk(const uint8_t *p, int len, int off, bool apply, bool isStatus) {
  int i = off;
  while (i + 2 <= len) {
    uint8_t id = p[i], l = p[i + 1];
    if (i + 2 + l > len) return false;
    if (apply) {
      uint32_t v = 0;
      for (int k = 0; k < l && k < 4; k++) v = (v << 8) | p[i + 2 + k];
      if (isStatus) applyStatus(id, v); else applySetting(id, v);
    }
    i += 2 + l;
  }
  return i == len;
}
static void handle(int w, const uint8_t *p, int len) {
  if (len < 2) return;
  if (w == 0 || w == 1) {
    gp.lastId = p[0];
    gp.lastStatus = p[1];
    gp.evtSeq = gp.evtSeq + 1;
    return;
  }
  bool st = (p[0] == 0x13 || p[0] == 0x53 || p[0] == 0xD3);
  bool se = (p[0] == 0x12 || p[0] == 0x52 || p[0] == 0xD2);
  if (!st && !se) return;
  if (walk(p, len, 2, false, st)) walk(p, len, 2, true, st);        // con byte de estado
  else if (walk(p, len, 1, false, st)) walk(p, len, 1, true, st);   // sin el (push)
}
struct Rx { uint8_t buf[256]; int need = 0, have = 0; };
static Rx rxs[3];
static void rx(int w, const uint8_t *d, size_t n) {
  Rx &r = rxs[w];
  Serial.printf("RX%d:", w); for (size_t i = 0; i < n; i++) Serial.printf(" %02X", d[i]); Serial.println();
  if (n == 0) return;
  if (d[0] & 0x80) {  // continuacion
    if (!r.need) return;
    int c = min((int)n - 1, r.need - r.have);
    memcpy(r.buf + r.have, d + 1, c);
    r.have += c;
  } else {
    int type = (d[0] >> 5) & 3, hdr, len;
    if (type == 0) { len = d[0] & 0x1F; hdr = 1; }
    else if (type == 1) { if (n < 2) return; len = ((d[0] & 0x1F) << 8) | d[1]; hdr = 2; }
    else if (type == 2) { if (n < 3) return; len = (d[1] << 8) | d[2]; hdr = 3; }
    else return;
    if (len > (int)sizeof(r.buf) || len == 0) { r.need = 0; return; }
    r.need = len; r.have = 0;
    int c = min((int)n - hdr, len);
    if (c > 0) { memcpy(r.buf, d + hdr, c); r.have = c; }
  }
  if (r.need && r.have >= r.need) { int l = r.need; r.need = 0; handle(w, r.buf, l); }
}

// ---------- callbacks ----------
class ClientCb : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient *, int) override {
    gp.recording = false;
    gp.busy = false;
    if (gp.state == GP_READY) { gp.state = GP_IDLE; nextTry = millis() + 4000; }
  }
} clientCb;

static std::string foundAddr, foundName;
static uint8_t foundType = 0;
static bool found = false;
class ScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice *d) override {
    std::string n = d->getName();
    bool isGp = d->isAdvertisingService(NimBLEUUID((uint16_t)0xFEA6)) || n.rfind("GoPro", 0) == 0;
    if (!isGp) return;
    foundAddr = d->getAddress().toString();
    foundType = d->getAddressType();
    foundName = n;
    found = true;
    NimBLEDevice::getScan()->stop();
  }
} scanCb;

static NimBLERemoteCharacteristic *findChr(const char *uuid) {
  for (auto *s : client->getServices(false)) {  // senza refresh: un refresh invalida i puntatori gia' ottenuti
    auto *c = s->getCharacteristic(uuid);
    if (c) return c;
  }
  return nullptr;
}

static void sendRaw(uint8_t c, std::initializer_list<uint8_t> b) {
  GpMsg m; m.ch = c; m.len = b.size();
  int i = 0; for (uint8_t v : b) m.d[i++] = v;
  xQueueSend(q, &m, 0);
}

static bool discoverChars() {
  client->getServices(true);  // un'unica scoperta
  for (auto *s : client->getServices(false)) {
    Serial.printf("SVC %s\n", s->getUUID().toString().c_str());
    for (auto *c : s->getCharacteristics(false)) Serial.printf("  CHR %s\n", c->getUUID().toString().c_str());
  }
  ch[0] = findChr(U_CMD); ch[1] = findChr(U_SET); ch[2] = findChr(U_QRY);
  auto *r0 = findChr(U_CMD_RSP), *r1 = findChr(U_SET_RSP), *r2 = findChr(U_QRY_RSP);
  if (!ch[0] || !ch[1] || !ch[2] || !r0 || !r1 || !r2) return false;
  if (!r0->subscribe(true, [](NimBLERemoteCharacteristic *, uint8_t *d, size_t n, bool) { rx(0, d, n); })) return false;
  if (!r1->subscribe(true, [](NimBLERemoteCharacteristic *, uint8_t *d, size_t n, bool) { rx(1, d, n); })) return false;
  if (!r2->subscribe(true, [](NimBLERemoteCharacteristic *, uint8_t *d, size_t n, bool) { rx(2, d, n); })) return false;
  for (int i = 0; i < 3; i++) rxs[i].need = 0;
  return true;
}

static void connectFlow(bool pairing) {
  cancelFlag = false;
  gp.failReason = 0;
  gp.pairingMode = pairing;
  std::string addr; uint8_t type = 0; std::string name;
  if (pairing) {
    gp.state = GP_SCANNING;
    found = false;
    NimBLEScan *sc = NimBLEDevice::getScan();
    sc->setScanCallbacks(&scanCb, false);
    sc->setActiveScan(true);
    sc->setInterval(100);
    sc->setWindow(99);
    sc->getResults(25000, false);
    if (!found || cancelFlag) { gp.failReason = cancelFlag ? 0 : 1; gp.state = GP_IDLE; gp.pairingMode = false; return; }
    addr = foundAddr; type = foundType; name = foundName;
  } else {
    if (!loadSaved(addr, type)) { gp.state = GP_IDLE; return; }
    name = gp.name;
  }
  gp.state = GP_CONNECTING;
  if (client) { NimBLEDevice::deleteClient(client); client = nullptr; }
  client = NimBLEDevice::createClient();
  client->setClientCallbacks(&clientCb, false);
  client->setConnectTimeout(7000);
  NimBLEAddress a(addr, type);
  bool ok = client->connect(a, true, false, true);
  if (!ok || cancelFlag) {
    gp.failReason = cancelFlag ? 0 : 2; gp.state = GP_IDLE; gp.pairingMode = false;
    nextTry = millis() + 8000;
    return;
  }
  gp.state = GP_PAIRING;
  Serial.println("connesso, secureConnection...");
  bool sec = client->secureConnection();
  bool disc = false;
  for (int t = 0; sec && t < 3 && !disc && !cancelFlag; t++) {
    disc = discoverChars();
    if (!disc) vTaskDelay(pdMS_TO_TICKS(700));
  }
  if (!sec || !disc) {
    gp.failReason = 3;
    Serial.printf("pairing/discover FALLITO (sec=%d disc=%d)\n", sec, disc);
    if (!sec && !pairing) NimBLEDevice::deleteBond(a);  // la camera ha dimenticato il bond: serve un nuovo pairing
    client->disconnect();
    gp.state = GP_IDLE; gp.pairingMode = false;
    nextTry = millis() + (sec ? 2000 : 15000);
    return;
  }
  Serial.println("pronta");
  if (pairing) {
    save(addr, type, name);
    strlcpy(gp.name, name.c_str(), sizeof(gp.name));
  }
  gp.pairingMode = false;
  xQueueReset(q);
  gp.state = GP_READY;
  lastKeep = millis();
  // suscripcion a estados (bateria, grabando, duracion, SD...) y a impostaciones video
  sendRaw(2, {8, 0x53, 6, 8, 10, 13, 43, 54, 70});
  sendRaw(2, {5, 0x52, 2, 3, 121, 135});
}

static void bleTask(void *) {
  for (;;) {
    Req r = req;
    if (r == REQ_PAIR) { req = REQ_NONE; connectFlow(true); }
    else if (r == REQ_CONNECT) { req = REQ_NONE; connectFlow(false); }
    else if (r == REQ_DISCONNECT) {
      req = REQ_NONE;
      if (client && client->isConnected()) client->disconnect();
      gp.state = GP_IDLE; nextTry = millis() + 600000;
    }
    if (gp.state == GP_READY) {
      if (!client || !client->isConnected()) { gp.state = GP_IDLE; nextTry = millis() + 4000; }
      else {
        GpMsg m;
        while (xQueueReceive(q, &m, 0) == pdTRUE) {
          bool wok = ch[m.ch]->writeValue(m.d, m.len, true);
          Serial.printf("TX ch%d len%d ->%s:", m.ch, m.len, wok ? "ok" : "FAIL"); for (int i = 0; i < m.len; i++) Serial.printf(" %02X", m.d[i]); Serial.println();
          if (!wok) { gp.lastId = 0xFF; gp.lastStatus = 0xFF; gp.evtSeq = gp.evtSeq + 1; }
        }
        if (millis() - lastKeep > 3000) {  // la camara se duerme sin keep-alive
          lastKeep = millis();
          const uint8_t ka[] = {0x03, 0x5B, 0x01, 0x42};
          ch[1]->writeValue(ka, 4, true);
        }
      }
    } else if (autoConn && gp.state == GP_IDLE && nextTry && millis() > nextTry && gpHasSaved()) {
      nextTry = 0;
      connectFlow(false);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------- API ----------
void gpBegin(bool autoConnect) {
  autoConn = autoConnect;
  std::string a; uint8_t t;
  loadSaved(a, t);
  q = xQueueCreate(10, sizeof(GpMsg));
  NimBLEDevice::init("ESP32-GoPro");
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  nextTry = millis() + 1500;
  xTaskCreatePinnedToCore(bleTask, "ble", 8192, nullptr, 3, nullptr, 0);
}
void gpSetAuto(bool on) { autoConn = on; if (on) nextTry = millis() + 500; }
void gpPair() { if (gp.state == GP_IDLE) req = REQ_PAIR; }
void gpConnect() { if (gp.state == GP_IDLE) req = REQ_CONNECT; }
void gpCancel() {
  cancelFlag = true;
  if (gp.state == GP_SCANNING) NimBLEDevice::getScan()->stop();
}
void gpDisconnect() { req = REQ_DISCONNECT; }
void gpForget() {
  gpCancel();
  if (client && client->isConnected()) client->disconnect();
  NimBLEDevice::deleteAllBonds();
  prefs.begin("gopro", false); prefs.clear(); prefs.end();
  gp.name[0] = 0;
  gp.state = GP_IDLE;
  nextTry = 0;
}
void gpShutter(bool on) { sendRaw(0, {3, 0x01, 0x01, (uint8_t)(on ? 1 : 0)}); }
void gpMode(int m) {
  if (m < 0 || m > 2) return;
  uint16_t id = 1000 + m;
  sendRaw(0, {4, 0x3E, 0x02, (uint8_t)(id >> 8), (uint8_t)(id & 0xFF)});
  gp.mode = m;
}
void gpHilight() { sendRaw(0, {1, 0x18}); }
void gpLocate(bool on) { sendRaw(0, {3, 0x16, 0x01, (uint8_t)(on ? 1 : 0)}); }
void gpSleep() { sendRaw(0, {1, 0x05}); }
void gpPowerOff() { sendRaw(0, {1, 0x04}); }
void gpSetSetting(uint8_t id, uint8_t val) { sendRaw(1, {3, id, 1, val}); }
void gpRefreshSettings() { sendRaw(2, {5, 0x12, 2, 3, 121, 135}); }
