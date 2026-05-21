# LED-Achterbahn – Portierung auf M5Stack Cardputer

Minimaler Port der `rollercoaster_finale`-Firmware auf den **M5Stack
Cardputer** (ESP32-S3, ST7789 240×135, integrierte Mini-Tastatur).

## Hardware

| Funktion       | Pin am Cardputer        | Hinweis                                 |
|----------------|-------------------------|-----------------------------------------|
| NeoPixel-Daten | **GPIO 4** (Cardputer „G4") | Externe 5 V-Versorgung verwenden     |
| 5 V LED-Strip  | externes Netzteil       | Cardputer-USB liefert nicht genug Strom |
| GND            | gemeinsam mit Cardputer | zwingend erforderlich                   |

> WS2812-Strips arbeiten in der Praxis auch mit 3,3 V-Datenpegel. Bei langen
> Strecken oder Aussetzern hilft ein Pegelwandler (z. B. 74HCT125) zwischen
> GPIO 4 und Daten-Pin des Streifens.

## Bedienung

| Drehencoder (Original) | Cardputer                                |
|------------------------|------------------------------------------|
| Drehen links           | `,` oder `;`                             |
| Drehen rechts          | `/` oder `.`                             |
| Druck                  | **ENTER**                                |
| Schnelldrehen          | Taste halten – Auto-Repeat beschleunigt  |

Auto-Repeat-Stufen:

* 0 – 400 ms: ein Tick pro Druck
* 400 ms – 1 s: 1 Tick alle 100 ms
* 1 s – 2 s: 2 Ticks alle 60 ms
* > 2 s: 5 Ticks alle 40 ms

## Build

Arduino IDE oder PlatformIO mit Arduino-Framework:

1. Boardverwalter-URL hinzufügen:
   `https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/arduino/package_m5stack_index.json`
2. Board **„M5Cardputer"** auswählen.
3. Bibliotheken installieren:
   * `M5Cardputer` (zieht `M5Unified` und `M5GFX` automatisch nach)
   * `Adafruit NeoPixel`
4. Sketch öffnen und flashen.

LittleFS wird beim ersten Start automatisch formatiert (`begin(true)`).

## Einstellungen (3. Menüpunkt)

Helligkeit, Wagen-Anzahl und Geschwindigkeit stehen unter
**EINSTELLUNGEN**. Werte landen in `/settings.bin` – die Strecke bleibt
beim Speichern erhalten.

| Taste     | Funktion                                  |
|-----------|-------------------------------------------|
| `;` / `.` | Zeile wählen                              |
| `,` / `/` | Wert ändern (mit Auto-Repeat)             |
| `ENTER`   | Speichern und zurück ins Menü             |

Wertebereiche:

* **Helligkeit:** 5 – 255 in 5er-Schritten
* **Wagen:** 1 – 10 (LEDs am Lead, nach hinten gebündelt)
* **Speed:** 0.25 – 3.0 × (skaliert `dt` der Physik)

## Unterschiede zur Original-Firmware

* Display 240×135 farbig statt 128×64 monochrom – Textgröße 2 ist Default.
* Kein Encoder mehr: die Tastatur liefert direkt `delta`/`enter`-Events
  pro Loop-Tick (kein RotaryEncoder-Shim, kein SH1106-Adapter).
* Tastatur als 2-Achsen-Eingabe: `,` / `/` horizontal, `;` / `.` vertikal.
  Einstellungs-Menü nutzt beide Achsen, andere Zustände werten beide
  Achsen als kombiniertes Delta.
* Hinweistexte verweisen auf „Pfeiltasten" und „ENTER" statt Drehencoder.
* Setup-Längenmodus nutzt direkt das Auto-Repeat der Tastatur – das
  zusätzliche `lengthSpeed`-Beschleunigungs-Polynom entfällt.
