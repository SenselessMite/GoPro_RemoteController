# GoPro Remote Controller

Telecomando BLE con touchscreen per **GoPro HERO11 Black**, basato su ESP32-S3 e sul protocollo [Open GoPro](https://gopro.github.io/OpenGoPro/).

## Funzioni

- Pairing e riconnessione automatica alla camera salvata
- Avvio/stop registrazione, scatto foto, cambio modalità (video / foto / timelapse)
- HiLight tag, localizzazione camera, sleep e spegnimento
- Impostazioni video: risoluzione, fps, lente, stabilizzazione
- Stato camera: batteria, spazio SD, surriscaldamento, tempo di registrazione
- Gesti: tocco = azione, scorrimento sinistra/destra = cambia pagina, tasto BOOT = scatto/REC

## Hardware

[Waveshare ESP32-S3-Touch-AMOLED-1.75C](https://www.waveshare.com/) (display AMOLED 466x466). I pin sono in `pin_config.h`.

## Build (Arduino IDE)

Librerie: GFX Library for Arduino, SensorLib, XPowersLib, U8g2, NimBLE-Arduino (>= 2.x).

Impostazioni scheda:

- Board: ESP32S3 Dev Module
- Flash: 16MB
- PSRAM: OPI
- USB CDC On Boot: Enabled
- Partition: `app3M_fat9M_16MB`

## Struttura

| File | Contenuto |
|------|-----------|
| `GoPro_RemoteController.ino` | Interfaccia grafica, touch, gestione energia |
| `gopro.cpp` / `gopro.h` | Client BLE Open GoPro (task FreeRTOS dedicato) |
| `pin_config.h` | Pin della scheda Waveshare |

## Licenza

MIT, vedi `LICENSE`.
