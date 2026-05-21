// LED-Achterbahn - Portierung auf M5Stack Cardputer.
//
// Unterschiede zur ESP32-/SH1106-Variante (rollercoaster_finale):
//   Display: ST7789 240x135 (M5GFX) statt SH1106 OLED 128x64
//   Eingabe: Cardputer-Tastatur statt Drehencoder
//              ',' ';'  -> Delta -1     (links / runter)
//              '/' '.'  -> Delta +1     (rechts / hoch)
//              ENTER    -> Bestaetigen
//              Halten ab 400 ms -> Auto-Repeat, beschleunigt
//   LED-Pin: GPIO 1 (HY2.0-Grove G1, externe 5V-Versorgung empfohlen)
//
// Die Berechnungs- und Speicherlogik ist identisch zum Original.

#include <Arduino.h>
#include <M5Cardputer.h>
#include <Adafruit_NeoPixel.h>
#include <LittleFS.h>

#define LEDCFG_FILE "/ledcfg.bin"
#define LED_PIN     1

struct point2D {
  float x;
  float y;
};

enum UI_STATE {
  ST_MENU,
  ST_PLAY,
  ST_SETUP_WARNING,
  ST_SETUP_LENGTH,
  ST_NODE_START,
  ST_NODE_POS,
  ST_NODE_HEIGHT,
  ST_NODE_TYPE,
  ST_NODE_END,
};

UI_STATE uiState       = ST_MENU;
int      menuSelection = 0;
bool     dirty         = true;


/////////////////////////////////////////////////////
// E I N G A B E   ( T A S T A T U R )             //
/////////////////////////////////////////////////////

// Per-Frame-Events: Auto-Repeat beim Halten von Pfeiltasten,
// ENTER liefert eine Flanke pro Druck.
int  holdDir        = 0;
unsigned long holdSince    = 0;
unsigned long holdLastTick = 0;
long pendingDelta   = 0;
bool enterDown      = false;
bool enterPending   = false;

void pollInput() {
  M5Cardputer.update();
  auto& kb = M5Cardputer.Keyboard;

  int  dir      = 0;
  bool enterNow = false;

  if (kb.isPressed()) {
    auto state = kb.keysState();
    for (char c : state.word) {
      if      (c == ',' || c == ';') dir = -1;
      else if (c == '/' || c == '.') dir = +1;
    }
    enterNow = state.enter;
  }

  if (enterNow && !enterDown) enterPending = true;
  enterDown = enterNow;

  unsigned long now = millis();

  if (dir == 0) { holdDir = 0; return; }

  if (dir != holdDir) {
    holdDir       = dir;
    holdSince     = now;
    holdLastTick  = now;
    pendingDelta += dir;
    return;
  }

  unsigned long held = now - holdSince;
  if (held < 400) return;

  long          step;
  unsigned long interval;
  if      (held > 2000) { step = 5; interval = 40;  }
  else if (held > 1000) { step = 2; interval = 60;  }
  else                  { step = 1; interval = 100; }

  if (now - holdLastTick >= interval) {
    holdLastTick  = now;
    pendingDelta += dir * step;
  }
}

int  popDelta() { int  d = pendingDelta; pendingDelta = 0;     return d; }
bool popEnter() { bool e = enterPending; enterPending = false; return e; }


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

uint8_t playBrightness = 80;


// Forward Declarations
void renderUI();
void drawMainMenu();
void drawSetupWarning();
void drawSetupLength();
void drawNodeStart();
void drawNodePos();
void drawNodeHeight();
void drawNodeType();
void drawRunning();
void drawSetupLeds();

void calculations();
void bezierCalculations();
void segmentCalculations();
void printPoints();
void printBezierPoints();
void printSegments();

bool loadPlayData();
void savePlayData();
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

  Serial.println("System bereit. Modus: MENU");
}


///////////////////////
// V O I D   L O O P //
///////////////////////

void loop() {
  pollInput();

  int  delta = popDelta();
  bool enter = popEnter();

  switch (uiState) {

    case ST_MENU:
      if (delta) {
        menuSelection = constrain(menuSelection + delta, 0, 1);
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
        } else {
          uiState = ST_SETUP_WARNING;
        }
        dirty = true;
      }
      break;

    case ST_PLAY:
      if (delta) playBrightness = constrain((int)playBrightness + delta * 10, 5, 255);
      moveLED();
      if (enter) {
        strip.clear();
        strip.show();
        uiState       = ST_MENU;
        menuSelection = 0;
        dirty         = true;
      }
      break;

    case ST_SETUP_WARNING:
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

    case ST_SETUP_LENGTH:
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

    case ST_NODE_START:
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

    case ST_NODE_POS:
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

    case ST_NODE_HEIGHT:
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
          currentLED       = 0;
          uiState          = ST_NODE_POS;
        } else {
          menuSelection = 1;
          uiState       = ST_NODE_TYPE;
        }
        dirty = true;
      }
      break;

    case ST_NODE_TYPE:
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
        currentLED  = 0;
        uiState     = isEnd ? ST_NODE_END : ST_NODE_POS;
        dirty       = true;
      }
      break;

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

      savePlayData();
      Serial.println("Neustart...");
      delay(500);
      ESP.restart();
      break;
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
    case ST_SETUP_WARNING: drawSetupWarning();break;
    case ST_SETUP_LENGTH:  drawSetupLength(); break;
    case ST_NODE_START:    drawNodeStart();   break;
    case ST_NODE_POS:      drawNodePos();     break;
    case ST_NODE_HEIGHT:   drawNodeHeight();  break;
    case ST_NODE_TYPE:     drawNodeType();    break;
    case ST_NODE_END:                         break;
  }
}

void drawMainMenu() {
  auto& d = M5Cardputer.Display;
  d.fillScreen(TFT_BLACK);
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE);
  d.setCursor(0, 30);
  d.println(menuSelection == 0 ? "> ABSPIELEN"     : "  ABSPIELEN");
  d.setCursor(0, 70);
  d.println(menuSelection == 1 ? "> KONFIGURIEREN" : "  KONFIGURIEREN");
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
  d.println(menuSelection == 2 ? "> Endpunkt"      : "  Endpunkt");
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

void drawSetupLeds() {
  strip.clear();
  strip.setPixelColor(0,          strip.Color(0, 0, 100));
  strip.setPixelColor(ledCount-1, strip.Color(0, 0, 100));

  for (uint16_t i = 0; i < nodeCount; i++) {
    uint8_t r = 0, g = 0, b = 0;
    switch (nodes[i].type) {
      case 0: r = 80;  g = 80; b = 80;  break;  // Startpunkt: weiss
      case 1: r = 100; g = 0;  b = 100; break;  // Scheitelpunkt: pink
      case 2: r = 100; g = 65; b = 0;   break;  // Tunnel/Endpunkt: orange
      case 3: r = 100; g = 0;  b = 0;   break;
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
  f.write((uint8_t*)&ledCount,    sizeof(ledCount));
  f.write((uint8_t*)&startLedPos, sizeof(startLedPos));
  f.write((uint8_t*)segments,     sizeof(SegmentData) * segmentCount);
  f.close();

  Serial.print("Daten gespeichert: ");
  Serial.print(segmentCount); Serial.print(" Segmente, ");
  Serial.print(4 + sizeof(SegmentData) * segmentCount);
  Serial.println(" Bytes");
}

bool loadPlayData() {
  if (!LittleFS.exists(LEDCFG_FILE)) return false;

  File f = LittleFS.open(LEDCFG_FILE, "r");
  if (!f) return false;

  size_t fileSize = f.size();
  if (fileSize < 4) { f.close(); return false; }

  f.read((uint8_t*)&ledCount,    sizeof(ledCount));
  f.read((uint8_t*)&startLedPos, sizeof(startLedPos));

  segmentCount = (fileSize - 4) / sizeof(SegmentData);
  if (segmentCount == 0) { f.close(); return false; }

  if (segments != nullptr) delete[] segments;
  segments = new SegmentData[segmentCount];
  f.read((uint8_t*)segments, sizeof(SegmentData) * segmentCount);
  f.close();

  strip.updateLength(ledCount);

  Serial.print("Geladen: ");
  Serial.print(segmentCount); Serial.print(" Segmente, ledCount=");
  Serial.print(ledCount);     Serial.print(", startLedPos=");
  Serial.println(startLedPos);
  return true;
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
    pos            = 0.0f;
    vel            = 0.5f;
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

  currentSegment = findSegment(pos);
  float acc = segments[currentSegment].acc;
  vel += acc * dt;

  const float minVel = 0.1f;
  if (vel < minVel) vel = minVel;

  pos += vel * dt;
  if (pos >= ledCount) { pos -= ledCount; vel = 0.5f; }
  if (pos < 0)           pos += ledCount;

  for (int i = 0; i < ledCount; i++) {
    strip.setPixelColor(i, strip.Color(0, 0, 13));
  }

  int   ledPos  = ((int)pos + startLedPos) % ledCount;
  float frac    = pos - (int)pos;
  int   nextLed = (ledPos + 1) % ledCount;

  float wCurr = (1.0f - frac) * (1.0f - frac);
  float wNext = frac * frac;
  float wSum  = wCurr + wNext;
  uint8_t bCurr = (uint8_t)(255 * wCurr / wSum);
  uint8_t bNext = (uint8_t)(255 * wNext / wSum);

  strip.setPixelColor(ledPos,  strip.Color(bCurr, bCurr, bCurr));
  strip.setPixelColor(nextLed, strip.Color(bNext, bNext, bNext));

  strip.setBrightness(playBrightness);
  strip.show();

  static unsigned long lastDebug = 0;
  if (now - lastDebug > 500) {
    Serial.print("pos="); Serial.print(pos, 2);
    Serial.print(" vel="); Serial.print(vel, 2);
    Serial.print(" seg="); Serial.print(currentSegment);
    Serial.print(" acc="); Serial.println(acc, 2);
    lastDebug = now;
  }
}
