#pragma once
#include <Arduino.h>

// Client BLE per Open GoPro (HERO11 Black). Gira in un task FreeRTOS dedicato:
// l'interfaccia legge solo la struttura `gp` e chiama le funzioni gpXxx().
enum GpState : uint8_t { GP_IDLE, GP_SCANNING, GP_CONNECTING, GP_PAIRING, GP_READY };

#define GP_NSET 4  // impostazioni video seguite: risoluzione, fps, lente, stabilizzazione
extern const uint8_t GP_SET_IDS[GP_NSET];

struct GpStatus {
  volatile GpState state = GP_IDLE;
  volatile bool pairingMode = false;  // scansione per una camera nuova
  volatile bool recording = false;
  volatile bool busy = false;
  volatile bool overheat = false;
  volatile int batPct = -1;
  volatile uint32_t sdKB = 0;
  volatile int mode = 0;              // 0 video, 1 foto, 2 timelapse
  volatile uint32_t recStartMs = 0;
  volatile int setVal[GP_NSET] = {-1, -1, -1, -1};
  volatile uint32_t evtSeq = 0;       // +1 a ogni risposta ai comandi
  volatile uint8_t lastId = 0, lastStatus = 0;
  volatile uint8_t failReason = 0;    // 0 nessuno, 1 non trovata, 2 connessione, 3 pairing
  char name[24] = "";
};
extern GpStatus gp;

void gpBegin(bool autoConnect);
void gpSetAuto(bool on);
bool gpHasSaved();
void gpPair();        // cerca una camera nuova (in modalita pairing)
void gpConnect();     // si collega alla camera salvata
void gpCancel();
void gpDisconnect();
void gpForget();
void gpShutter(bool on);
void gpMode(int m);
void gpHilight();
void gpLocate(bool on);
void gpSleep();
void gpPowerOff();
void gpSetSetting(uint8_t id, uint8_t val);
void gpRefreshSettings();
