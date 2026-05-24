// LED-Achterbahn - Portierung auf M5Stack Cardputer.
//
// Unterschiede zur ESP32-/SH1106-Variante (rollercoaster_finale):
//   Display: ST7789 240x135 (M5GFX) statt SH1106 OLED 128x64
//   Eingabe: Cardputer-Tastatur statt Drehencoder
//              ',' ';'  -> Delta -1     (links / runter)
//              '/' '.'  -> Delta +1     (rechts / hoch)
//              ENTER    -> Bestaetigen
//              Halten ab 400 ms -> Auto-Repeat, beschleunigt
//   LED-Pin: GPIO 4 (Cardputer-Pad G4, externe 5V-Versorgung empfohlen)
//
// Die Berechnungs- und Speicherlogik ist identisch zum Original.

#include <Arduino.h>
#include <M5Cardputer.h>
#include <Adafruit_NeoPixel.h>
#include <LittleFS.h>

#define LEDCFG_FILE   "/ledcfg.bin"
#define SETTINGS_FILE "/settings.bin"
#define LED_PIN       4

struct point2D {
  float x;
  float y;
};

enum UI_STATE {
  ST_MENU,
  ST_PLAY,
  ST_SETTINGS,
  ST_SETUP_WARNING,
  ST_SETUP_LENGTH,
  ST_NODE_START,
  ST_NODE_POS,
  ST_NODE_HEIGHT,
  ST_NODE_TYPE,
  ST_NODE_END,
  ST_EXPORT,
  ST_IMPORT,
};

UI_STATE uiState       = ST_MENU;
int      menuSelection = 0;
int      settingsRow   = 0;     // 0=brightness, 1=carts, 2=speed
bool     dirty         = true;

struct Settings {
  uint8_t brightness;   // 5..255    Hardware-Master (setBrightness)
  uint8_t cartCount;    // 1..10
  float   speedMul;     // 0.25..3.0
  uint8_t trackDim;     // 0..255    Blau-Kanal der Strecke
  uint8_t bahnhofDim;   // 0..255    Gelb am Bahnhof (Center)
  uint8_t trainDim;     // 0..255    Weiss am Wagen
  float   dropKick;     // 0.5..10.0 Startgeschwindigkeit am Drop
};
Settings settings = { 80, 1, 1.0f, 13, 30, 255, 0.5f };

// Import/Export-Status (Funktionen siehe weiter unten)
enum ImportPhase {
  IMP_IDLE,
  IMP_WAIT_HEADER,
  IMP_WAIT_FILE_OR_END,
  IMP_WAIT_DATA,
  IMP_SUCCESS,
  IMP_ERROR,
};
struct PendingFile {
  String   path;
  uint8_t* data;
  size_t   size;
};
static const size_t IMPORT_MAX_FILE  = 16384;
static const int    IMPORT_MAX_FILES = 4;
static const size_t IMPORT_MAX_LINE  = IMPORT_MAX_FILE * 2 + 64;

ImportPhase importPhase        = IMP_IDLE;
String      importLine;
String      importStatus;
String      importFilePath;
size_t      importFileSize     = 0;
uint8_t*    importFileBuf      = nullptr;
PendingFile importPending[IMPORT_MAX_FILES];
int         importPendingCount = 0;


/////////////////////////////////////////////////////
// E I N G A B E   ( T A S T A T U R )             //
/////////////////////////////////////////////////////

// Per-Frame-Events: Auto-Repeat beim Halten der Pfeiltasten;
// horizontale ('/' ',') und vertikale (';' '.') Achse getrennt verfuegbar.
// ENTER liefert eine Flanke pro Druck.
struct AxisHold {
  int           dir       = 0;
  unsigned long since     = 0;
  unsigned long lastTick  = 0;
  long          pending   = 0;
};
AxisHold holdH;   // ',' = -1   '/' = +1
AxisHold holdV;   // ';' = -1   '.' = +1
bool enterDown    = false;
bool enterPending = false;

static void updateAxis(AxisHold& h, int dir, unsigned long now) {
  if (dir == 0) { h.dir = 0; return; }

  if (dir != h.dir) {
    h.dir      = dir;
    h.since    = now;
    h.lastTick = now;
    h.pending += dir;
    return;
  }

  unsigned long held = now - h.since;
  if (held < 400) return;

  long          step;
  unsigned long interval;
  if      (held > 2000) { step = 5; interval = 40;  }
  else if (held > 1000) { step = 2; interval = 60;  }
  else                  { step = 1; interval = 100; }

  if (now - h.lastTick >= interval) {
    h.lastTick = now;
    h.pending += dir * step;
  }
}

void pollInput() {
  M5Cardputer.update();
  auto& kb = M5Cardputer.Keyboard;

  int  dirH     = 0;
  int  dirV     = 0;
  bool enterNow = false;

  if (kb.isPressed()) {
    auto state = kb.keysState();
    for (char c : state.word) {
      if      (c == ',') dirH = -1;
      else if (c == '/') dirH = +1;
      else if (c == ';') dirV = -1;
      else if (c == '.') dirV = +1;
    }
    enterNow = state.enter;
  }

  if (enterNow && !enterDown) enterPending = true;
  enterDown = enterNow;

  unsigned long now = millis();
  updateAxis(holdH, dirH, now);
  updateAxis(holdV, dirV, now);
}

int  popDelta()  { int d = holdH.pending + holdV.pending;
                   holdH.pending = 0; holdV.pending = 0; return d; }
int  popDeltaH() { int d = holdH.pending; holdH.pending = 0; return d; }
int  popDeltaV() { int d = holdV.pending; holdV.pending = 0; return d; }
bool popEnter()  { bool e = enterPending; enterPending = false; return e; }


/////////////////////////////////////////////////////////
// G L O B A L E   V A R I A B L E N                   //
/////////////////////////////////////////////////////////

Adafruit_NeoPixel strip(0, LED_PIN, NEO_GRB + NEO_KHZ800);
uint16_t ledCount;
uint16_t currentLED = 0;

struct Node {
  uint16_t pos;
  uint16_t height;
  uint8_t  type;
};

Node*    nodes       = nullptr;
uint16_t nodeCount   = 0;
Node     currentNode = {};

point2D*  points       = nullptr;
uint16_t  pointCount   = 0;
const int steps        = 200;
int       targetLength = 0;
const float tolerance  = 0.001f;

int startHeight;
int endHeight;

point2D p1, c1, c2, p2;

point2D*  bezierPoints     = nullptr;
uint16_t  bezierPointCount = 0;
const int intSteps         = 20;

struct SegmentData {
  float distance;
  float acc;
};

SegmentData* segments    = nullptr;
uint16_t     segmentCount = 0;

float    pos         = 0;
float    vel         = 0;
uint16_t startLedPos = 0;
unsigned long lastTime = 0;
int      currentSegment = 0;

// Bahnhof / Station-Modus
enum CartState { CART_NORMAL, CART_BRAKING, CART_STOPPED, CART_LIFTING };
CartState cartState           = CART_NORMAL;
unsigned long stoppedSince    = 0;
bool          hasBahnhof      = false;
float         bahnhofTrackPos = 0.0f;   // Stopp-Position (= letzte Bahnhof-LED)
float         brakeStartPos   = 0.0f;   // Vorab berechneter Brake-Zone-Anfang
float         brakeFromPos    = 0.0f;   // Tatsaechliche Pos beim Eintritt in BRAKING
float         brakeFromVel    = 0.0f;   // vel beim Eintritt in BRAKING
const float   STATION_WAIT_S  = 3.0f;
const float   LIFT_VELOCITY   = 1.5f;   // LEDs / sec
const float   START_VELOCITY  = 0.5f;
const float   MIN_VELOCITY    = 0.1f;


// Forward Declarations
void renderUI();
void drawMainMenu();
void drawSettings();
void drawSetupWarning();
void drawSetupLength();
void drawNodeStart();
void drawNodePos();
void drawNodeHeight();
void drawNodeType();
void drawRunning();
void drawSetupLeds();
void drawExport();
void drawImport();
void exportConfig();
void importReset();
void importPump();

void calculations();
void bezierCalculations();
void segmentCalculations();
void printPoints();
void printBezierPoints();
void printSegments();

bool loadPlayData();
void savePlayData();
bool loadSettings();
void saveSettings();
void moveLED();


/////////////////////////
// V O I D   S E T U P //
/////////////////////////

void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  M5Cardputer.Display.setRotation(1);
  M5Cardputer.Display.fillScreen(TFT_BLACK);
  M5Cardputer.Display.setTextColor(TFT_WHITE);
  M5Cardputer.Display.setTextSize(2);

  Serial.begin(115200);

  if (!LittleFS.begin(true)) {
    Serial.println(F("LittleFS Fehler!"));
  }

  ledCount = 1000;
  strip.updateLength(ledCount);
  strip.begin();
  strip.clear();
  strip.show();

  if (loadPlayData()) Serial.println("Play-Daten aus Flash geladen.");
  else                Serial.println("Keine gespeicherten Daten gefunden.");

  if (loadSettings()) Serial.println("Einstellungen aus Flash geladen.");
  else                Serial.println("Default-Einstellungen aktiv.");

  Serial.println("System bereit. Modus: MENU");
}


///////////////////////
// V O I D   L O O P //
///////////////////////

void loop() {
  pollInput();

  bool enter = popEnter();

  switch (uiState) {

    case ST_MENU: {
      int delta = popDelta();
      if (delta) {
        menuSelection = constrain(menuSelection + delta, 0, 4);
        dirty = true;
      }
      if (enter) {
        if (menuSelection == 0) {
          if (segments != nullptr) {
            uiState = ST_PLAY;
          } else {
            M5Cardputer.Display.fillScreen(TFT_BLACK);
            M5Cardputer.Display.setCursor(0, 0);
            M5Cardputer.Display.println("Keine Daten!");
            M5Cardputer.Display.println("Bitte zuerst");
            M5Cardputer.Display.println("Setup ausfuehren.");
            delay(2000);
          }
        } else if (menuSelection == 1) {
          uiState = ST_SETUP_WARNING;
        } else if (menuSelection == 2) {
          uiState     = ST_SETTINGS;
          settingsRow = 0;
        } else if (menuSelection == 3) {
          exportConfig();
          uiState = ST_EXPORT;
        } else {
          importReset();
          uiState = ST_IMPORT;
        }
        dirty = true;
      }
      break;
    }

    case ST_PLAY: {
      popDelta();  // Eingabe ignorieren waehrend Play
      moveLED();
      if (enter) {
        strip.clear();
        strip.show();
        uiState       = ST_MENU;
        menuSelection = 0;
        dirty         = true;
      }
      break;
    }

    case ST_SETTINGS: {
      int dV = popDeltaV();
      int dH = popDeltaH();
      if (dV) {
        settingsRow = constrain(settingsRow + dV, 0, 6);
        dirty = true;
      }
      if (dH) {
        switch (settingsRow) {
          case 0:
            settings.brightness =
              constrain((int)settings.brightness + dH * 5, 5, 255);
            strip.setBrightness(settings.brightness);
            break;
          case 1:
            settings.cartCount =
              constrain((int)settings.cartCount + dH, 1, 10);
            break;
          case 2:
            settings.speedMul =
              constrain(settings.speedMul + dH * 0.1f, 0.25f, 3.0f);
            break;
          case 3:
            settings.trackDim =
              constrain((int)settings.trackDim + dH * 5, 0, 255);
            break;
          case 4:
            settings.bahnhofDim =
              constrain((int)settings.bahnhofDim + dH * 5, 0, 255);
            break;
          case 5:
            settings.trainDim =
              constrain((int)settings.trainDim + dH * 5, 0, 255);
            break;
          case 6:
            settings.dropKick =
              constrain(settings.dropKick + dH * 0.5f, 0.5f, 10.0f);
            break;
        }
        dirty = true;
      }
      if (enter) {
        saveSettings();
        uiState       = ST_MENU;
        menuSelection = 2;
        dirty         = true;
      }
      break;
    }

    case ST_SETUP_WARNING: {
      int delta = popDelta();
      if (delta) {
        menuSelection = constrain(menuSelection + delta, 0, 1);
        dirty = true;
      }
      if (enter) {
        if (menuSelection == 0) {
          ledCount = 1000;
          strip.updateLength(ledCount);
          if (nodes != nullptr) delete[] nodes;
          nodes       = new Node[ledCount];
          nodeCount   = 0;
          currentNode = {};
          currentLED  = 0;
          uiState     = ST_SETUP_LENGTH;
          Serial.println("Node Setup resetted.");
        } else {
          uiState = ST_MENU;
          Serial.print("Returned to menu. Node Setup intact. nodeCount=");
          Serial.println(nodeCount);
        }
        menuSelection = 0;
        dirty         = true;
      }
      break;
    }

    case ST_SETUP_LENGTH: {
      int delta = popDelta();
      if (delta) {
        long next = (long)currentLED + delta;
        if (next < 0)            next = 0;
        if (next > 0xFFFF)       next = 0xFFFF;
        currentLED = (uint16_t)next;
        dirty = true;
      }
      if (enter) {
        ledCount = currentLED + 1;
        M5Cardputer.Display.fillScreen(TFT_BLACK);

        for (int i = currentLED; i >= 0; i--) {
          currentLED = i;
          strip.clear();
          strip.setPixelColor(0,           strip.Color(0, 0, 100));
          strip.setPixelColor(currentLED,  strip.Color(0, 100, 0));
          strip.setPixelColor(ledCount-1,  strip.Color(0, 0, 100));
          strip.show();
          delay(10);
        }

        currentLED = 0;
        uiState    = ST_NODE_START;
        dirty      = true;
      }
      break;
    }

    case ST_NODE_START: {
      int delta = popDelta();
      if (delta) {
        long next = (long)currentLED + delta;
        while (next < 0)               next += ledCount;
        while (next >= (long)ledCount) next -= ledCount;
        currentLED       = (uint16_t)next;
        currentNode.pos  = currentLED;
        dirty = true;
      }
      if (enter) {
        uiState = ST_NODE_HEIGHT;
        currentNode.height = 0;
        dirty   = true;
      }
      break;
    }

    case ST_NODE_POS: {
      int delta = popDelta();
      if (delta) {
        long next = (long)currentLED + delta;
        while (next < 0)               next += ledCount;
        while (next >= (long)ledCount) next -= ledCount;
        currentLED       = (uint16_t)next;
        currentNode.pos  = currentLED;
        dirty = true;
      }
      if (enter) {
        uiState = ST_NODE_HEIGHT;
        currentNode.height = 0;
        dirty   = true;
      }
      break;
    }

    case ST_NODE_HEIGHT: {
      int delta = popDelta();
      if (delta) {
        long next = (long)currentNode.height + delta;
        if (next < 0) next = 0;
        currentNode.height = (uint16_t)next;
        dirty = true;
      }
      if (enter) {
        if (nodeCount == 0) {
          currentNode.type = 0;  // Startpunkt
          nodes[nodeCount++] = currentNode;
          currentNode      = {};
          currentLED       = nodes[nodeCount - 1].pos;
          uiState          = ST_NODE_POS;
        } else {
          menuSelection = 1;
          uiState       = ST_NODE_TYPE;
        }
        dirty = true;
      }
      break;
    }

    case ST_NODE_TYPE: {
      int delta = popDelta();
      if (delta) {
        menuSelection      = constrain(menuSelection + delta, 1, 2);
        currentNode.type   = menuSelection;
        dirty = true;
      }
      if (enter) {
        if (nodeCount < ledCount) {
          nodes[nodeCount++] = currentNode;
          Serial.print("Node gespeichert. Gesamt: ");
          Serial.println(nodeCount);
        } else {
          Serial.println("Max Nodes erreicht!");
        }
        bool isEnd  = (currentNode.type == 2);
        currentNode = {};
        currentLED  = nodes[nodeCount - 1].pos;
        uiState     = isEnd ? ST_NODE_END : ST_NODE_POS;
        dirty       = true;
      }
      break;
    }

    case ST_NODE_END:
      M5Cardputer.Display.fillScreen(TFT_BLACK);
      M5Cardputer.Display.setCursor(0, 0);
      M5Cardputer.Display.println("Berechne...");

      strip.clear();
      strip.show();

      for (int i = 0; i < nodeCount; i++) {
        Serial.print("Node "); Serial.print(i);
        Serial.print(" -> pos: "); Serial.print(nodes[i].pos);
        Serial.print(", height: "); Serial.print(nodes[i].height);
        Serial.print(", type: ");   Serial.println(nodes[i].type);
      }

      startLedPos = nodes[0].pos;
      strip.updateLength(ledCount);

      calculations();
      printPoints();

      bezierCalculations();
      printBezierPoints();

      segmentCalculations();
      printSegments();

      // Bahnhof-Positionen im Track-Distanz-Raum berechnen
      hasBahnhof = (nodes[nodeCount - 1].type == 2);
      if (hasBahnhof) {
        int bahnhofBezIdx = (nodeCount - 1) * (intSteps - 1);
        float rawBahnhof  = (bahnhofBezIdx > 0)
                            ? segments[bahnhofBezIdx - 1].distance
                            : 0.0f;
        bahnhofTrackPos   = floorf(rawBahnhof);  // auf Integer snappen -> Wagen sitzt visuell mittig auf LED
        int brakeBezIdx   = (nodeCount - 2) * (intSteps - 1);
        brakeStartPos     = (brakeBezIdx > 0)
                            ? segments[brakeBezIdx - 1].distance
                            : 0.0f;
        Serial.print("Bahnhof @ "); Serial.print(bahnhofTrackPos);
        Serial.print("  Brake start @ "); Serial.println(brakeStartPos);
      }

      savePlayData();
      Serial.println("Neustart...");
      delay(500);
      ESP.restart();
      break;

    case ST_EXPORT: {
      if (enter) {
        uiState       = ST_MENU;
        menuSelection = 3;
        dirty         = true;
      }
      break;
    }

    case ST_IMPORT: {
      importPump();
      if (importPhase == IMP_SUCCESS) {
        dirty = true;
        renderUI();
        delay(800);
        ESP.restart();
      }
      if (enter) {
        importReset();
        uiState       = ST_MENU;
        menuSelection = 4;
        dirty         = true;
      }
      break;
    }
  }

  if (dirty) {
    renderUI();
    dirty = false;
  }
}


/////////////////////////////////
// M E N U E - G R A F I K E N //
/////////////////////////////////

void renderUI() {
  switch (uiState) {
    case ST_MENU:          drawMainMenu();    break;
    case ST_PLAY:          drawRunning();     break;
    case ST_SETTINGS:      drawSettings();    break;
    case ST_SETUP_WARNING: drawSetupWarning();break;
    case ST_SETUP_LENGTH:  drawSetupLength(); break;
    case ST_NODE_START:    drawNodeStart();   break;
    case ST_NODE_POS:      drawNodePos();     break;
    case ST_NODE_HEIGHT:   drawNodeHeight();  break;
    case ST_NODE_TYPE:     drawNodeType();    break;
    case ST_NODE_END:                         break;
    case ST_EXPORT:        drawExport();      break;
    case ST_IMPORT:        drawImport();      break;
  }
}

void drawMainMenu() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0,   5); d.println(menuSelection == 0 ? "> ABSPIELEN"     : "  ABSPIELEN");
  d.setCursor(0,  30); d.println(menuSelection == 1 ? "> KONFIGURIEREN" : "  KONFIGURIEREN");
  d.setCursor(0,  55); d.println(menuSelection == 2 ? "> EINSTELLUNGEN" : "  EINSTELLUNGEN");
  d.setCursor(0,  80); d.println(menuSelection == 3 ? "> EXPORTIEREN"   : "  EXPORTIEREN");
  d.setCursor(0, 105); d.println(menuSelection == 4 ? "> IMPORTIEREN"   : "  IMPORTIEREN");
}

void drawSettings() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);

  auto row = [&](int idx, int y, const char* label, int value) {
    d.setCursor(0, y);
    d.print(settingsRow == idx ? "> " : "  ");
    d.print(label);
    d.println(value);
  };
  auto rowF = [&](int idx, int y, const char* label, float value) {
    d.setCursor(0, y);
    d.print(settingsRow == idx ? "> " : "  ");
    d.print(label);
    d.println(value, 1);
  };

  row (0,   0, "Hell:    ", settings.brightness);
  row (1,  18, "Wagen:   ", settings.cartCount);
  rowF(2,  36, "Speed:   ", settings.speedMul);
  row (3,  54, "Track:   ", settings.trackDim);
  row (4,  72, "Bahnhof: ", settings.bahnhofDim);
  row (5,  90, "Zug:     ", settings.trainDim);
  rowF(6, 108, "Drop:    ", settings.dropKick);
}

void drawSetupWarning() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 10);
  d.println("Alle Daten");
  d.println("loeschen?");
  d.setCursor(0,  90); d.print(menuSelection == 0 ? "> JA"   : "  JA");
  d.setCursor(120, 90); d.print(menuSelection == 1 ? "> NEIN" : "  NEIN");
}

void drawSetupLength() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 0);
  d.println("Pfeiltasten:");
  d.println("LED-Cursor zur");
  d.println("letzten LED,");
  d.println("ENTER druecken.");
  d.setCursor(140, 110);
  d.print(currentLED + 1);
  drawSetupLeds();
}

void drawNodeStart() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 0);
  d.println("LED zum hoechsten");
  d.println("Streckenpunkt,");
  d.println("ENTER druecken.");
  d.setCursor(140, 110);
  d.print(currentLED);
  drawSetupLeds();
}

void drawNodePos() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 0);
  d.println("LED zum naechsten");
  d.println("Scheitelpunkt,");
  d.println("ENTER druecken.");
  d.setCursor(140, 110);
  d.print(currentLED);
  drawSetupLeds();
}

void drawNodeHeight() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 0);
  d.println("Hoehe einstellen,");
  d.println("ENTER druecken:");
  d.setTextSize(4);
  d.setCursor(80, 70);
  d.print(currentNode.height);
  drawSetupLeds();
}

void drawNodeType() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 0);
  d.println("Art des Punktes:");
  d.setCursor(0, 50);
  d.println(menuSelection == 1 ? "> Scheitelpunkt" : "  Scheitelpunkt");
  d.setCursor(0, 80);
  d.println(menuSelection == 2 ? "> Bahnhof"       : "  Bahnhof");
  drawSetupLeds();
}

void drawRunning() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 0);
  d.println("Wer hat noch nicht,");
  d.println("wer will noch mal?");
  d.println("Anschnallen bitte!");
  d.println("Die naechste Runde");
  d.println("geht los-os-os-s.");
}

void drawExport() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 10);
  d.println("Export an Serial");
  d.println("gesendet.");
  d.setCursor(0, 110);
  d.println("ENTER = zurueck");
}

void drawImport() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 10);
  d.println("Import (Serial)");
  d.setCursor(0, 50);
  d.setTextColor(importPhase == IMP_ERROR ? TFT_RED
                : importPhase == IMP_SUCCESS ? TFT_GREEN
                : TFT_WHITE);
  d.println(importStatus);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 110);
  d.println("ENTER = abbrechen");
}

void drawSetupLeds() {
  strip.clear();
  strip.setPixelColor(0,          strip.Color(0, 0, 100));
  strip.setPixelColor(ledCount-1, strip.Color(0, 0, 100));

  for (uint16_t i = 0; i < nodeCount; i++) {
    uint8_t r = 0, g = 0, b = 0;
    switch (nodes[i].type) {
      case 0: r = 80;  g = 80; b = 80;  break;  // Startpunkt: weiss
      case 1: r = 100; g = 0;  b = 100; break;  // Scheitelpunkt: pink
      case 2: r = 100; g = 100; b = 0;  break;  // Bahnhof: gelb
    }
    strip.setPixelColor(nodes[i].pos, strip.Color(r, g, b));
  }

  strip.setPixelColor(currentLED, strip.Color(0, 100, 0));
  strip.show();
}


///////////////////////////////////////////
// B E R E C H N U N G E N               //
///////////////////////////////////////////

point2D lerp(point2D a, point2D b, float t) {
  return { a.x + t * (b.x - a.x),
           a.y + t * (b.y - a.y) };
}

point2D bezier(point2D p1, point2D c1, point2D c2, point2D p2, float t) {
  point2D a = lerp(p1, c1, t);
  point2D b = lerp(c1, c2, t);
  point2D c = lerp(c2, p2, t);
  point2D d = lerp(a, b, t);
  point2D e = lerp(b, c, t);
  return lerp(d, e, t);
}

float bezierLength(float aValue) {
  p1 = {0,             (float)startHeight};
  c1 = {aValue / 2.0f, (float)startHeight};
  c2 = {aValue / 2.0f, (float)endHeight};
  p2 = {aValue,        (float)endHeight};

  float   length = 0;
  point2D prev   = bezier(p1, c1, c2, p2, 0);

  for (int i = 0; i < steps; i++) {
    float   t    = (float)i / (steps - 1);
    point2D curr = bezier(p1, c1, c2, p2, t);
    float   dx   = curr.x - prev.x;
    float   dy   = curr.y - prev.y;
    length += sqrt(dx*dx + dy*dy);
    prev    = curr;
  }
  return length;
}

float findA() {
  float low  = 0;
  float high = targetLength;
  while ((high - low) > tolerance) {
    float mid = (low + high) / 2.0f;
    float len = bezierLength(mid);
    if (len > targetLength) high = mid;
    else                    low  = mid;
  }
  return (low + high) / 2.0f;
}

void calculations() {
  if (points != nullptr) delete[] points;
  points = new point2D[ledCount];

  points[0] = {0, (float)nodes[0].height};
  pointCount = 1;

  for (int i = 0; i < nodeCount - 1; i++) {
    int posCurrent = nodes[i].pos;
    int posNext    = nodes[i+1].pos;
    targetLength   = (posNext >= posCurrent) ? (posNext - posCurrent)
                                             : ((ledCount - posCurrent) + posNext);
    startHeight = nodes[i].height;
    endHeight   = nodes[i+1].height;

    Serial.print("Segment "); Serial.print(i);
    Serial.print(": pos "); Serial.print(posCurrent);
    Serial.print(" -> "); Serial.print(posNext);
    Serial.print(" = "); Serial.print(targetLength); Serial.println(" LEDs");

    float a = findA();
    points[i+1] = {points[i].x + a, (float)nodes[i+1].height};
    pointCount++;

    Serial.print("a = "); Serial.println(a, 6);
  }

  // Kreis schliessen
  int posLast  = nodes[nodeCount-1].pos;
  int posFirst = nodes[0].pos;
  targetLength = (posFirst >= posLast) ? (posFirst - posLast)
                                       : ((ledCount - posLast) + posFirst);
  startHeight  = nodes[nodeCount-1].height;
  endHeight    = nodes[0].height;

  Serial.print("Closing: pos "); Serial.print(posLast);
  Serial.print(" -> ");          Serial.print(posFirst);
  Serial.print(" = ");           Serial.print(targetLength); Serial.println(" LEDs");

  float a = findA();
  points[pointCount] = {points[pointCount-1].x + a, (float)nodes[0].height};
  pointCount++;

  Serial.print("pointCount: "); Serial.println(pointCount);
}

void printPoints() {
  for (int i = 0; i < pointCount; i++) {
    Serial.print(i); Serial.print("  x=");
    Serial.print(points[i].x); Serial.print("  y=");
    Serial.println(points[i].y);
  }
}

void bezierCalculations() {
  if (bezierPoints != nullptr) delete[] bezierPoints;
  bezierPointCount = 0;
  bezierPoints     = new point2D[(pointCount - 1) * intSteps];

  for (int i = 0; i < pointCount - 1; i++) {
    p1 = points[i];
    p2 = points[i+1];
    float midX = (p1.x + p2.x) / 2.0f;
    c1 = { midX, p1.y };
    c2 = { midX, p2.y };

    for (int j = 0; j < intSteps; j++) {
      float t = (float)j / (intSteps - 1);
      point2D bp = bezier(p1, c1, c2, p2, t);
      if (i > 0 && j == 0) continue;
      bezierPoints[bezierPointCount++] = bp;
    }
  }
}

void printBezierPoints() {
  for (int i = 0; i < bezierPointCount; i++) {
    Serial.print(i); Serial.print("  x=");
    Serial.print(bezierPoints[i].x, 4); Serial.print("  y=");
    Serial.println(bezierPoints[i].y, 4);
  }
}

void segmentCalculations() {
  if (bezierPointCount < 2) return;

  if (segments != nullptr) delete[] segments;
  segmentCount = bezierPointCount;
  segments     = new SegmentData[segmentCount];

  for (int i = 0; i < segmentCount - 1; i++) {
    float dx = bezierPoints[i+1].x - bezierPoints[i].x;
    float dy = bezierPoints[i+1].y - bezierPoints[i].y;
    float distance = sqrt(dx*dx + dy*dy);

    float acc = 0.0f;
    if (distance > 0.0001f) acc = (-dy / distance) * 9.81f;

    segments[i].distance = (i == 0) ? distance : segments[i-1].distance + distance;
    segments[i].acc      = acc;
  }

  int   last         = segmentCount - 1;
  float lastDistance = ledCount - segments[last-1].distance;
  float dy           = bezierPoints[0].y - bezierPoints[last].y;
  float acc          = 0.0f;
  if (lastDistance > 0.0001f) acc = (-dy / lastDistance) * 9.81f;

  segments[last].distance = ledCount;
  segments[last].acc      = acc;
}

void printSegments() {
  for (int i = 0; i < segmentCount; i++) {
    Serial.print(i); Serial.print("  dist=");
    Serial.print(segments[i].distance, 4); Serial.print("  acc=");
    Serial.println(segments[i].acc, 4);
  }
}


///////////////////////////////////////////
// S A V E   /   L O A D   ( L i t t l e F S )
///////////////////////////////////////////

void savePlayData() {
  File f = LittleFS.open(LEDCFG_FILE, "w");
  if (!f) {
    Serial.println("Fehler: Datei konnte nicht geoeffnet werden!");
    return;
  }
  f.write((const uint8_t*)"ACH2",          4);
  f.write((uint8_t*)&ledCount,             sizeof(ledCount));
  f.write((uint8_t*)&startLedPos,          sizeof(startLedPos));
  uint8_t hasBahnhofByte = hasBahnhof ? 1 : 0;
  f.write(&hasBahnhofByte,                 1);
  f.write((uint8_t*)&bahnhofTrackPos,      sizeof(bahnhofTrackPos));
  f.write((uint8_t*)&brakeStartPos,        sizeof(brakeStartPos));
  f.write((uint8_t*)segments, sizeof(SegmentData) * segmentCount);
  f.close();

  Serial.print("Daten gespeichert: ");
  Serial.print(segmentCount); Serial.print(" Segmente, ");
  Serial.print(hasBahnhof ? "mit" : "ohne");
  Serial.println(" Bahnhof");
}

void saveSettings() {
  File f = LittleFS.open(SETTINGS_FILE, "w");
  if (!f) {
    Serial.println("Fehler: Settings konnten nicht geoeffnet werden!");
    return;
  }
  f.write((const uint8_t*)"SET2", 4);
  f.write(&settings.brightness, 1);
  f.write(&settings.cartCount,  1);
  f.write((uint8_t*)&settings.speedMul,  sizeof(float));
  f.write(&settings.trackDim,   1);
  f.write(&settings.bahnhofDim, 1);
  f.write(&settings.trainDim,   1);
  f.write((uint8_t*)&settings.dropKick,  sizeof(float));
  f.close();
  Serial.println("Einstellungen gespeichert.");
}

bool loadSettings() {
  if (!LittleFS.exists(SETTINGS_FILE)) return false;
  File f = LittleFS.open(SETTINGS_FILE, "r");
  if (!f) return false;

  size_t sz = f.size();
  if (sz < 4) { f.close(); return false; }

  char magic[4];
  f.read((uint8_t*)magic, 4);

  if (memcmp(magic, "SET2", 4) == 0) {
    f.read(&settings.brightness, 1);
    f.read(&settings.cartCount,  1);
    f.read((uint8_t*)&settings.speedMul,  sizeof(float));
    f.read(&settings.trackDim,   1);
    f.read(&settings.bahnhofDim, 1);
    f.read(&settings.trainDim,   1);
    f.read((uint8_t*)&settings.dropKick,  sizeof(float));
  } else {
    // alte Daten (kein Magic) - nur die ersten drei Felder lesen, Rest Default
    f.seek(0);
    f.read(&settings.brightness, 1);
    f.read(&settings.cartCount,  1);
    f.read((uint8_t*)&settings.speedMul, sizeof(float));
    settings.trackDim   = 13;
    settings.bahnhofDim = 30;
    settings.trainDim   = 255;
    settings.dropKick   = 0.5f;
  }
  f.close();

  if (settings.brightness < 5)     settings.brightness = 5;
  if (settings.cartCount  < 1)     settings.cartCount  = 1;
  if (settings.cartCount  > 10)    settings.cartCount  = 10;
  if (settings.speedMul   < 0.25f) settings.speedMul   = 0.25f;
  if (settings.speedMul   > 3.0f)  settings.speedMul   = 3.0f;
  if (settings.dropKick   < 0.5f)  settings.dropKick   = 0.5f;
  if (settings.dropKick   > 10.0f) settings.dropKick   = 10.0f;
  return true;
}

bool loadPlayData() {
  if (!LittleFS.exists(LEDCFG_FILE)) return false;

  File f = LittleFS.open(LEDCFG_FILE, "r");
  if (!f) return false;

  size_t fileSize = f.size();
  if (fileSize < 8) { f.close(); return false; }

  char magic[4];
  f.read((uint8_t*)magic, 4);

  size_t headerSize;
  bool   isV2 = (memcmp(magic, "ACH2", 4) == 0);

  if (isV2) {
    f.read((uint8_t*)&ledCount,        sizeof(ledCount));
    f.read((uint8_t*)&startLedPos,     sizeof(startLedPos));
    uint8_t hasBahnhofByte = 0;
    f.read(&hasBahnhofByte,            1);
    hasBahnhof = (hasBahnhofByte != 0);
    f.read((uint8_t*)&bahnhofTrackPos, sizeof(bahnhofTrackPos));
    f.read((uint8_t*)&brakeStartPos,   sizeof(brakeStartPos));
    headerSize = 4 + 2 + 2 + 1 + 4 + 4;
  } else {
    // v1: keine Magic, Datei beginnt direkt mit ledCount
    f.seek(0);
    f.read((uint8_t*)&ledCount,    sizeof(ledCount));
    f.read((uint8_t*)&startLedPos, sizeof(startLedPos));
    hasBahnhof = false;
    headerSize = 4;
  }

  segmentCount = (fileSize - headerSize) / sizeof(SegmentData);
  if (segmentCount == 0) { f.close(); return false; }

  if (segments != nullptr) delete[] segments;
  segments = new SegmentData[segmentCount];
  f.read((uint8_t*)segments, sizeof(SegmentData) * segmentCount);
  f.close();

  strip.updateLength(ledCount);

  Serial.print("Geladen: ");
  Serial.print(segmentCount); Serial.print(" Segmente, ledCount=");
  Serial.print(ledCount);     Serial.print(", startLedPos=");
  Serial.print(startLedPos);  Serial.print(", ");
  Serial.println(hasBahnhof ? "mit Bahnhof" : "ohne Bahnhof");
  return true;
}


///////////////////////////////////////////
// S E R I A L   E X P O R T   /   I M P O R T
///////////////////////////////////////////
//
// Wire-Protokoll (zeilenbasiert, hex-codiert):
//   ### LED-ACHTERBAHN EXPORT v1       (oder IMPORT v1 fuer Upload)
//   FILE /ledcfg.bin <size>
//   <2*size hex digits>
//   FILE /settings.bin <size>
//   <2*size hex digits>
//   ### END
//
// Begleitendes Tool: Code/tools/config_tool.py (download / upload).

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static bool importAcceptablePath(const String& p) {
  return p == LEDCFG_FILE || p == SETTINGS_FILE;
}

void importReset() {
  importPhase = IMP_WAIT_HEADER;
  importLine  = "";
  if (importFileBuf) { delete[] importFileBuf; importFileBuf = nullptr; }
  importFileSize = 0;
  importFilePath = "";
  for (int i = 0; i < importPendingCount; i++) {
    if (importPending[i].data) delete[] importPending[i].data;
    importPending[i] = {};
  }
  importPendingCount = 0;
  importStatus = "Warte auf Daten...";
  while (Serial.available()) Serial.read();
}

static void importFail(const char* msg) {
  importPhase  = IMP_ERROR;
  importStatus = msg;
  if (importFileBuf) { delete[] importFileBuf; importFileBuf = nullptr; }
  Serial.print("# IMPORT FEHLER: ");
  Serial.println(msg);
}

static void importCommit() {
  for (int i = 0; i < importPendingCount; i++) {
    File f = LittleFS.open(importPending[i].path, "w");
    if (!f) { importFail("Schreibfehler"); return; }
    f.write(importPending[i].data, importPending[i].size);
    f.close();
    Serial.print("# Geschrieben: ");
    Serial.print(importPending[i].path);
    Serial.print(" (");
    Serial.print(importPending[i].size);
    Serial.println(" Bytes)");
  }
  importPhase  = IMP_SUCCESS;
  importStatus = "OK. Neustart...";
}

static void importProcessLine(const String& l) {
  switch (importPhase) {
    case IMP_WAIT_HEADER:
      if (l == "### LED-ACHTERBAHN IMPORT v1" ||
          l == "### LED-ACHTERBAHN EXPORT v1") {
        importPhase  = IMP_WAIT_FILE_OR_END;
        importStatus = "Header OK";
      }
      break;

    case IMP_WAIT_FILE_OR_END:
      if (l == "### END") {
        importCommit();
      } else if (l.startsWith("FILE ")) {
        int sp = l.lastIndexOf(' ');
        if (sp <= 4) { importFail("FILE Syntax"); return; }
        String path = l.substring(5, sp);
        long   size = l.substring(sp + 1).toInt();
        if (!importAcceptablePath(path)) { importFail("Pfad nicht erlaubt"); return; }
        if (size <= 0 || (size_t)size > IMPORT_MAX_FILE) { importFail("Groesse ungueltig"); return; }
        if (importPendingCount >= IMPORT_MAX_FILES) { importFail("Zu viele Files"); return; }
        importFilePath = path;
        importFileSize = (size_t)size;
        importFileBuf  = new uint8_t[importFileSize];
        importPhase    = IMP_WAIT_DATA;
        importStatus   = String("Lese ") + path;
      } else if (l.length() > 0 && !l.startsWith("#")) {
        importFail("Unerwartete Zeile");
      }
      break;

    case IMP_WAIT_DATA: {
      if (l.length() < importFileSize * 2) { importFail("Hex zu kurz"); return; }
      for (size_t i = 0; i < importFileSize; i++) {
        int hi = hexVal(l[i * 2]);
        int lo = hexVal(l[i * 2 + 1]);
        if (hi < 0 || lo < 0) { importFail("Hex ungueltig"); return; }
        importFileBuf[i] = (uint8_t)((hi << 4) | lo);
      }
      importPending[importPendingCount].path = importFilePath;
      importPending[importPendingCount].data = importFileBuf;
      importPending[importPendingCount].size = importFileSize;
      importPendingCount++;
      importFileBuf = nullptr;
      importPhase   = IMP_WAIT_FILE_OR_END;
      break;
    }

    default:
      break;
  }
}

void importPump() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      String l = importLine;
      importLine = "";
      ImportPhase prev = importPhase;
      importProcessLine(l);
      if (importPhase != prev) dirty = true;
      if (importPhase == IMP_SUCCESS || importPhase == IMP_ERROR) return;
    } else {
      importLine += c;
      if (importLine.length() > IMPORT_MAX_LINE) {
        importFail("Zeile zu lang");
        importLine = "";
        return;
      }
    }
  }
}

static void serialDumpHexFile(const char* path) {
  if (!LittleFS.exists(path)) {
    Serial.print("# fehlt: "); Serial.println(path);
    return;
  }
  File f = LittleFS.open(path, "r");
  if (!f) {
    Serial.print("# open-fehler: "); Serial.println(path);
    return;
  }
  size_t sz = f.size();
  Serial.print("FILE ");
  Serial.print(path);
  Serial.print(' ');
  Serial.println(sz);
  static const char HEX[] = "0123456789ABCDEF";
  while (f.available()) {
    uint8_t b = (uint8_t)f.read();
    Serial.write(HEX[(b >> 4) & 0x0F]);
    Serial.write(HEX[b & 0x0F]);
  }
  Serial.println();
  f.close();
}

void exportConfig() {
  Serial.println();
  Serial.println("### LED-ACHTERBAHN EXPORT v1");
  serialDumpHexFile(LEDCFG_FILE);
  serialDumpHexFile(SETTINGS_FILE);
  Serial.println("### END");
}


/////////////////////////////////////////
// A B S P I E L E N   ( P L A Y )     //
/////////////////////////////////////////

int findSegment(float position) {
  if (position >= ledCount) position -= ledCount;
  if (position < 0)         position += ledCount;
  for (int i = 0; i < segmentCount; i++) {
    if (position < segments[i].distance) return i;
  }
  return segmentCount - 1;
}

void moveLED() {
  static bool initialized = false;
  if (!initialized) {
    if (hasBahnhof) {
      pos          = bahnhofTrackPos;
      vel          = 0.0f;
      cartState    = CART_STOPPED;
      stoppedSince = millis();
    } else {
      pos          = 0.0f;
      vel          = START_VELOCITY;
      cartState    = CART_NORMAL;
    }
    lastTime       = millis();
    currentSegment = 0;
    initialized    = true;
    Serial.println("Play gestartet!");
  }

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0f;
  if (dt > 0.05f) dt = 0.05f;
  if (dt <= 0.001f) return;
  lastTime = now;

  dt *= settings.speedMul;

  float acc = 0.0f;

  switch (cartState) {
    case CART_NORMAL: {
      currentSegment = findSegment(pos);
      acc = segments[currentSegment].acc;
      vel += acc * dt;
      if (vel < MIN_VELOCITY) vel = MIN_VELOCITY;
      pos += vel * dt;

      if (hasBahnhof && pos >= brakeStartPos && pos < bahnhofTrackPos) {
        cartState    = CART_BRAKING;
        brakeFromPos = pos;
        brakeFromVel = vel;
      } else if (pos >= ledCount) {
        pos -= ledCount;
        vel  = START_VELOCITY;
      }
      break;
    }

    case CART_BRAKING: {
      // Konstante Verzoegerung: vel(s) = vi * sqrt(1 - s/S) wobei
      // S = Brake-Distanz und s = bisher gebremste Strecke.
      // Ergibt sauberen Stop bei vel=0 genau am bahnhofTrackPos.
      float S = bahnhofTrackPos - brakeFromPos;
      if (S <= 0.001f) {
        pos          = bahnhofTrackPos;
        vel          = 0.0f;
        cartState    = CART_STOPPED;
        stoppedSince = now;
        break;
      }
      float progress = (pos - brakeFromPos) / S;
      if (progress >= 1.0f) {
        pos          = bahnhofTrackPos;
        vel          = 0.0f;
        cartState    = CART_STOPPED;
        stoppedSince = now;
        break;
      }
      vel  = brakeFromVel * sqrtf(1.0f - progress);
      pos += vel * dt;
      if (pos >= bahnhofTrackPos) {
        pos          = bahnhofTrackPos;
        vel          = 0.0f;
        cartState    = CART_STOPPED;
        stoppedSince = now;
      }
      break;
    }

    case CART_STOPPED: {
      pos = bahnhofTrackPos;
      vel = 0.0f;
      if ((now - stoppedSince) >= (unsigned long)(STATION_WAIT_S * 1000.0f)) {
        cartState = CART_LIFTING;
      }
      break;
    }

    case CART_LIFTING: {
      pos += LIFT_VELOCITY * dt;
      if (pos >= ledCount) {
        pos -= ledCount;
        vel       = settings.dropKick;
        cartState = CART_NORMAL;
      }
      break;
    }
  }

  if (pos < 0) pos += ledCount;

  uint8_t td = settings.trackDim;
  for (int i = 0; i < ledCount; i++) {
    strip.setPixelColor(i, strip.Color(0, 0, td));
  }

  // Bahnhof-Bande: bahnhofLed ist die Stop-LED, Marker verlaeuft 2 LEDs nach hinten.
  if (hasBahnhof) {
    uint8_t bd     = settings.bahnhofDim;
    uint8_t bdHalf = bd / 2;
    int bahnhofLed = ((int)bahnhofTrackPos + startLedPos) % ledCount;
    strip.setPixelColor(bahnhofLed,                              strip.Color(bd,     bd,     0));
    strip.setPixelColor((bahnhofLed + ledCount - 1) % ledCount,  strip.Color(bdHalf, bdHalf, 0));
    strip.setPixelColor((bahnhofLed + ledCount - 2) % ledCount,  strip.Color(bdHalf, bdHalf, 0));
  }

  // Wagen ueberzeichnet Bahnhof an seiner Position - so siehst du den Wagen
  // durchs gelbe Feld kriechen und sauber auf der Stop-LED zur Ruhe kommen.
  uint8_t trn   = settings.trainDim;
  int   ledPos  = ((int)pos + startLedPos) % ledCount;
  float frac    = pos - (int)pos;
  int   nextLed = (ledPos + 1) % ledCount;

  float wCurr = (1.0f - frac) * (1.0f - frac);
  float wNext = frac * frac;
  float wSum  = wCurr + wNext;
  uint8_t bCurr = (uint8_t)(trn * wCurr / wSum);
  uint8_t bNext = (uint8_t)(trn * wNext / wSum);

  if (bCurr > 0) strip.setPixelColor(ledPos,  strip.Color(bCurr, bCurr, bCurr));
  if (bNext > 0) strip.setPixelColor(nextLed, strip.Color(bNext, bNext, bNext));

  if (trn > 0) {
    for (int c = 1; c < settings.cartCount; c++) {
      int trail = ((int)pos - c + startLedPos);
      while (trail < 0) trail += ledCount;
      trail %= ledCount;
      strip.setPixelColor(trail, strip.Color(trn, trn, trn));
    }
  }

  strip.setBrightness(settings.brightness);
  strip.show();

  static unsigned long lastDebug = 0;
  if (now - lastDebug > 500) {
    Serial.print("pos="); Serial.print(pos, 2);
    Serial.print(" vel="); Serial.print(vel, 2);
    Serial.print(" seg="); Serial.print(currentSegment);
    Serial.print(" state=");
    switch (cartState) {
      case CART_NORMAL:  Serial.println("NORMAL");  break;
      case CART_BRAKING: Serial.println("BRAKING"); break;
      case CART_STOPPED: Serial.println("STOPPED"); break;
      case CART_LIFTING: Serial.println("LIFTING"); break;
    }
    lastDebug = now;
  }
}
