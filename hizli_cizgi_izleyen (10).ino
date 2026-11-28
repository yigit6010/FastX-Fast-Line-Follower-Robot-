/*
  HIZLI CIZGI IZLEYEN ROBOT - Arduino Nano
  - 16'li sensor karti (uzerinde mux), RZ60S dijital mesafe sensoru (A1), QTR-1A x2 (enkoder),
    EC11 menu, 128x32 OLED (SSD1306), 2x NDT3055L
  Ozellikler: PID+Ki, kalkis rampasi, viraj yavaslatma, keskin donus, guvenli mod,
    mesafe profili, RZ60S ile kapi/engel, cizgi sayma, 90 derece donus, oto kalibrasyon,
    oto cizgi rengi, seri debug
  Kutuphane: Adafruit GFX + Adafruit SSD1306
*/
#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_GFX.h>

// ---------------- PINLER ----------------
#define ENC_A      2
#define ENC_B      3
#define ENC_SW     4
#define MUX_S0     5       // S0,S1,S2 = D5,D6,D7 (PORTD), S3 = D8 (PORTB)
#define MUX_S1     6
#define MUX_S2     7
#define MUX_S3     8
#define MUX_SIG    A0      // mux CIN -> ADC kanal 0
#define ADC_MUX    0
#define RZ60S_PIN  A1      // RZ60S dijital mesafe sensoru cikisi (sari kablo)
#define QTR_L      A6      // sol tekerlek enkoder (ADC kanal 6)
#define QTR_R      A7      // sag tekerlek enkoder (ADC kanal 7)
#define ADC_QL     6
#define ADC_QR     7
#define MOT_L      9       // OCR1A
#define MOT_R      10      // OCR1B
#define LED_PIN    13      // Nano uzerindeki LED

// ---------------- AYARLAR ----------------
#define NS              16
#define SENSOR_REVERSE  0      // sensor sirasi ters ise 1
#define ENC_STEPS       4      // EC11 bir tik = kac gecis (2 veya 4)
#define ENC_DIR         1      // menu yonu ters ise -1
#define WIN_MS          20     // hiz olcum penceresi
// --- Sensor gurultu ayarlari ---
#define ADC_PS          4      // ADC prescaler: 4=16 (hizli) 5=32 6=64 (daha yavas)
#define MUX_SETTLE_US   3      // mux kanal degisimi sonrasi bekleme (us)
#define SENSOR_AVG      1      // her sensorde ortalama alinan okuma sayisi (1-4)
#define SENSOR_FILT     1      // sensor filtresi (1=kapali, 2=hafif, 3-4=guclu)
#define D_FILT          0      // 1: Kd turev filtresi acik
#define WHEEL_DIA_MM    25     // Robotzade Linebond silikon teker 25 mm
#define WHEEL_CIRC_UM   (WHEEL_DIA_MM * 3142L)   // cevre (mikrometre)
#define ENC_EDGES_REV   8      // tekerlek basina enkoder gecisi (4 siyah serit = 8)

// OLED: SSD1306 (I2C, 128x32)
#include <Adafruit_SSD1306.h>
#define OLED_ADDR   0x3C
Adafruit_SSD1306 oled(128, 32, &Wire, -1);
#define C_WHITE SSD1306_WHITE
#define C_BLACK SSD1306_BLACK
#define C_INV   SSD1306_INVERSE

// ---------------- KONFIGURASYON ----------------
struct Cfg {
  uint16_t magic;
  int16_t base, vmax, kp, kd, line, encOn, boost, kpE, kiE, maxTL, maxTR;
  int16_t ki, bal, accel, curve, edgeT, tSpd, safe, dbg;
  int16_t profOn, pc1, pd1, pc2, pd2, pc3, pd3, door, obsCm, maxSec, cross, stopN, t90, calSpd, rzPol, rec, trackMm, pathStep, sensPitch, sensFront;
  uint16_t cmin[NS], cmax[NS];
} cfg;

// Tipler en uste (Arduino otomatik prototip hatasini onler)
struct Enc { int16_t lo, hi; bool st; uint16_t ticks; };
enum { A_START = 1, A_CAL, A_ACAL, A_MCAL, A_TEST, A_POS, A_VIEW, A_NOISE, A_ODO, A_SER, A_SERC, A_RZ, A_MAP, A_MAPS, A_MAPC, A_SAVE, A_RESET };
enum { T_ACT = 0, T_SUB, T_INT, T_DEC, T_ONOFF, T_LINE, T_POL };
enum { M_ROOT = 0, M_CAL, M_TEST, M_PID, M_ENC, M_RACE, M_MAP };
struct Item { uint8_t menu, type, arg; int16_t mn, mx; uint8_t st; };

void setDefaults() {
  cfg.magic = 0xA5CA;
  cfg.base = 120; cfg.vmax = 255;
  cfg.kp = 10;  cfg.kd = 60;     // /10 -> 1.0 ve 6.0
  cfg.line = 0;                  // 0: siyah cizgi, 1: beyaz cizgi
  cfg.encOn = 1; cfg.boost = 30;
  cfg.kpE = 8;  cfg.kiE = 16;
  cfg.maxTL = 0; cfg.maxTR = 0;
  cfg.ki = 0; cfg.bal = 0; cfg.accel = 300; cfg.curve = 100;
  cfg.edgeT = 0; cfg.tSpd = 120; cfg.safe = 0; cfg.dbg = 0;
  cfg.profOn = 0; cfg.pc1 = 50; cfg.pd1 = 10; cfg.pc2 = 500; cfg.pd2 = 10; cfg.pc3 = 700; cfg.pd3 = -10;
  cfg.door = 0; cfg.obsCm = 0; cfg.maxSec = 0; cfg.cross = 0; cfg.stopN = 0; cfg.t90 = 0; cfg.calSpd = 60; cfg.rzPol = 0;
  cfg.rec = 1; cfg.trackMm = 90; cfg.pathStep = 5; cfg.sensPitch = 8; cfg.sensFront = 70;
  for (uint8_t i = 0; i < NS; i++) { cfg.cmin[i] = 0; cfg.cmax[i] = 1023; }
}
void loadCfg() { EEPROM.get(0, cfg); if (cfg.magic != 0xA5CA) setDefaults(); }
void saveCfg() { EEPROM.put(0, cfg); }

// ---------------- ROTARY (EC11) ----------------
volatile int8_t encAcc = 0;
volatile uint8_t encSt = 0;
const int8_t encTbl[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void encISR() {
  encSt = ((encSt << 2) | ((PIND >> 2) & 3)) & 0x0F;
  encAcc += encTbl[encSt];
}
int8_t encStep() {
  int8_t r = 0;
  noInterrupts();
  if (encAcc >= ENC_STEPS)       { encAcc -= ENC_STEPS; r = 1; }
  else if (encAcc <= -ENC_STEPS) { encAcc += ENC_STEPS; r = -1; }
  interrupts();
  return r * ENC_DIR;
}
bool btnClick() {
  static bool last = false; static uint32_t t = 0;
  bool now = !digitalRead(ENC_SW);
  if (now != last && millis() - t > 30) {
    t = millis(); last = now;
    if (now) return true;
  }
  return false;
}

// ---------------- TEKERLEK ENKODERI (QTR-1A) ----------------
Enc encL, encR;
void resetEnc() { encL = {1023, 0, false, 0}; encR = {1023, 0, false, 0}; }
void encUpdate(Enc &e, int16_t v) {
  if (v < e.lo) e.lo = v;
  if (v > e.hi) e.hi = v;
  int16_t span = e.hi - e.lo;
  if (span < 80) return;
  int16_t mid = (e.hi + e.lo) / 2, h = span / 5;
  if (!e.st && v > mid + h)      { e.st = true;  e.ticks++; }
  else if (e.st && v < mid - h)  { e.st = false; e.ticks++; }
}

// ---------------- YOL (ODOMETRE) ----------------
uint16_t zeroL = 0, zeroR = 0;
void odoReset() { zeroL = encL.ticks; zeroR = encR.ticks; }
int32_t distCm() {                       // iki tekerlegin ortalamasi, cm
  uint32_t t = ((uint32_t)(uint16_t)(encL.ticks - zeroL) + (uint16_t)(encR.ticks - zeroR)) / 2;
  return (int32_t)(t * (WHEEL_CIRC_UM / 100L) / (ENC_EDGES_REV * 100L));
}

// ---------------- PIST (ENKODERLE YOL HESABI) ----------------
// Her pathStep cm'de bir robotun bakis acisi (0-255 = tam tur) kaydedilir.
// Aci: iki tekerlegin yol farkindan, yol: ortalamadan hesaplanir (float kullanilmaz).
#define PATH_MAX 128
uint8_t pathAng[PATH_MAX];                // robotun bakis acisi
int8_t pathOff[PATH_MAX];                 // cizginin robot ortasina gore yanal yeri (mm), -128 = cizgi yok
int8_t lineOffMm = -128;                  // anlik deger (kosu dongusu gunceller)
uint16_t pathN = 0;
int32_t poseTh = 0;                      // bakis acisi, 1/65536 tur
int32_t poseAcc = 0;                     // son kayittan beri yol, 0.01 mm
const int8_t SINQ[65] PROGMEM = {0, 3, 6, 9, 12, 16, 19, 22, 25, 28, 31, 34, 37, 40, 43, 46, 49, 51, 54, 57, 60, 63, 65, 68, 71, 73, 76, 78, 81, 83, 85, 88, 90, 92, 94, 96, 98, 100, 102, 104, 106, 107, 109, 111, 112, 113, 115, 116, 117, 118, 120, 121, 122, 122, 123, 124, 125, 125, 126, 126, 126, 127, 127, 127, 127};

int16_t sinA(uint8_t a) {                // sin(a) * 127, a: 0-255
  uint8_t q = a >> 6, i = a & 63;
  int8_t v = (int8_t)pgm_read_byte(&SINQ[(q & 1) ? 64 - i : i]);
  return (q & 2) ? -v : v;
}
int16_t cosA(uint8_t a) { return sinA(a + 64); }

void pathReset() { pathN = 0; poseTh = 0; poseAcc = 0; lineOffMm = -128; }

void poseUpdate(int16_t dTL, int16_t dTR) {          // son pencerede sayilan tik farklari
  const int32_t kTh = (WHEEL_CIRC_UM * 10430L) / (ENC_EDGES_REV * 1000L);
  const int32_t tickU = WHEEL_CIRC_UM / (ENC_EDGES_REV * 10L);
  poseTh += ((int32_t)(dTR - dTL) * kTh) / cfg.trackMm;    // sag fazla gittiyse sola doner
  poseAcc += ((int32_t)dTL + dTR) * tickU / 2;
  int32_t stepU = (int32_t)cfg.pathStep * 1000L;           // cm -> 0.01 mm
  while (poseAcc >= stepU && pathN < PATH_MAX) {
    poseAcc -= stepU;
    pathAng[pathN] = (uint8_t)((poseTh >> 8) & 0xFF);
    pathOff[pathN] = lineOffMm;
    pathN++;
  }
  if (pathN >= PATH_MAX) poseAcc = 0;
}

// ---------------- 16'LI SENSOR ----------------
int16_t sv[NS];
int32_t linePos = 7500, lastPos = 7500;

// Mux kanal secimi (hizli port yazimi): S0-S2 = PD5-PD7, S3 = PB0
inline void selectMuxChannel(uint8_t ch) {
  PORTD = (PORTD & 0x1F) | ((ch & 0x07) << 5);
  PORTB = (PORTB & 0xFE) | ((ch >> 3) & 0x01);
}

// Hizli analog okuma (analogRead yerine). Referans AVcc.
inline uint16_t fastAnalogRead(uint8_t ch) {
  ADMUX = (1 << REFS0) | (ch & 0x0F);
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC));
  return ADC;
}

uint16_t readRaw(uint8_t ch) {
#if SENSOR_REVERSE
  ch = 15 - ch;
#endif
  selectMuxChannel(ch);
  delayMicroseconds(MUX_SETTLE_US);      // mux oturma suresi
  uint16_t sum = 0;
  for (uint8_t k = 0; k < SENSOR_AVG; k++) sum += fastAnalogRead(ADC_MUX);
  return sum / SENSOR_AVG;
}

static int16_t fl[NS];                    // sensor filtre durumu

bool lineInv = true;                      // true: siyah cizgi (deger tersleniyor)

uint16_t readLine() {
  int32_t s = 0; uint16_t w = 0;
  for (uint8_t i = 0; i < NS; i++) {
    int16_t raw = readRaw(i);
    fl[i] = (fl[i] * (SENSOR_FILT - 1) + raw) / SENSOR_FILT;
    raw = fl[i];
    int16_t span = (int16_t)cfg.cmax[i] - (int16_t)cfg.cmin[i];
    if (span < 20) span = 20;
    int32_t n = ((int32_t)raw - cfg.cmin[i]) * 1000L / span;
    sv[i] = constrain(n, 0, 1000);
  }
  lineInv = (cfg.line == 0);               // 0: siyah cizgi, 1: beyaz cizgi

  for (uint8_t i = 0; i < NS; i++) {
    int32_t n = sv[i];
    if (lineInv) n = 1000 - n;
    if (n < 150) n = 0;
    sv[i] = n; w += n; s += n * i * 1000L;
  }
  if (w > 300) { linePos = s / w; lastPos = linePos; }
  else linePos = (lastPos < 6000) ? 0 : (lastPos > 9000 ? 15000 : 7500);   // kayip: son yone, ortadaysa duz
  return w;
}

// ---------------- RZ60S (dijital kizilotesi mesafe sensoru, 0-60 cm) ----------------
// cfg.rzPol = 0: cikis LOW iken engel var, 1: cikis HIGH iken engel var
bool obstacle() {
  return (digitalRead(RZ60S_PIN) == HIGH) == (cfg.rzPol != 0);
}

// ---------------- MENU (alt menulu, PROGMEM) ----------------
#define FLD(f) (offsetof(Cfg, f) / 2)
//   menu,   isim(<=13),     tip,    arg,        min, max, adim
#define ITEM_LIST(X) \
  X(M_ROOT,  "BASLAT",        T_ACT,  A_START,    0,   0,   0) \
  X(M_ROOT,  "KALIBRASYON",   T_SUB,  M_CAL,      0,   0,   0) \
  X(M_ROOT,  "TESTLER",       T_SUB,  M_TEST,     0,   0,   0) \
  X(M_ROOT,  "HIZ / PID",     T_SUB,  M_PID,      0,   0,   0) \
  X(M_ROOT,  "ENKODER",       T_SUB,  M_ENC,      0,   0,   0) \
  X(M_ROOT,  "YARIS",         T_SUB,  M_RACE,     0,   0,   0) \
  X(M_ROOT,  "PIST",          T_SUB,  M_MAP,      0,   0,   0) \
  X(M_ROOT,  "CIZGI RENGI",   T_LINE, FLD(line),  0,   1,   1) \
  X(M_ROOT,  "KAYDET",        T_ACT,  A_SAVE,     0,   0,   0) \
  X(M_ROOT,  "FABRIKA",       T_ACT,  A_RESET,    0,   0,   0) \
  X(M_CAL,   "OTO KALIB",     T_ACT,  A_ACAL,     0,   0,   0) \
  X(M_CAL,   "MANUEL KALIB",  T_ACT,  A_CAL,      0,   0,   0) \
  X(M_CAL,   "MOTOR KALIB",   T_ACT,  A_MCAL,     0,   0,   0) \
  X(M_CAL,   "KALIB HIZ",     T_INT,  FLD(calSpd),20, 150,  5) \
  X(M_CAL,   "SERI KALIB",    T_ACT,  A_SERC,     0,   0,   0) \
  X(M_TEST,  "SENSOR TEST",   T_ACT,  A_TEST,     0,   0,   0) \
  X(M_TEST,  "CIZGI KONUMU",  T_ACT,  A_POS,      0,   0,   0) \
  X(M_TEST,  "CIZGI GORUNTU", T_ACT,  A_VIEW,     0,   0,   0) \
  X(M_TEST,  "GURULTU TEST",  T_ACT,  A_NOISE,    0,   0,   0) \
  X(M_TEST,  "YOL TEST",      T_ACT,  A_ODO,      0,   0,   0) \
  X(M_TEST,  "SERI SENSOR",   T_ACT,  A_SER,      0,   0,   0) \
  X(M_TEST,  "RZ60S TEST",    T_ACT,  A_RZ,       0,   0,   0) \
  X(M_PID,   "HIZ",           T_INT,  FLD(base),  0, 255,   5) \
  X(M_PID,   "MAX HIZ",       T_INT,  FLD(vmax),  0, 255,   5) \
  X(M_PID,   "KP",            T_DEC,  FLD(kp),    0, 200,   1) \
  X(M_PID,   "KI",            T_INT,  FLD(ki),    0,  50,   1) \
  X(M_PID,   "KD",            T_DEC,  FLD(kd),    0, 400,   2) \
  X(M_PID,   "DENGE",         T_INT,  FLD(bal),  -40, 40,   1) \
  X(M_PID,   "DUZ BOOST",     T_INT,  FLD(boost), 0, 100,   5) \
  X(M_PID,   "KALKIS MS",     T_INT,  FLD(accel), 0,2000,  50) \
  X(M_PID,   "VIRAJ %",       T_INT,  FLD(curve),50, 100,   5) \
  X(M_PID,   "KESKIN DONUS",  T_ONOFF,FLD(edgeT), 0,   1,   1) \
  X(M_PID,   "DONUS HIZ",     T_INT,  FLD(tSpd), 40, 255,   5) \
  X(M_PID,   "GUVENLI MOD",   T_ONOFF,FLD(safe),  0,   1,   1) \
  X(M_ENC,   "ENKODER",       T_ONOFF,FLD(encOn), 0,   1,   1) \
  X(M_ENC,   "ENC KP",        T_INT,  FLD(kpE),   0,  64,   1) \
  X(M_ENC,   "ENC KI",        T_INT,  FLD(kiE),   0,  64,   1) \
  X(M_RACE,  "PROFIL",        T_ONOFF,FLD(profOn),0,   1,   1) \
  X(M_RACE,  "PRF1 CM",       T_INT,  FLD(pc1),   0,1000,  10) \
  X(M_RACE,  "PRF1 HIZ",      T_INT,  FLD(pd1),  -60, 60,   5) \
  X(M_RACE,  "PRF2 CM",       T_INT,  FLD(pc2),   0,1000,  10) \
  X(M_RACE,  "PRF2 HIZ",      T_INT,  FLD(pd2),  -60, 60,   5) \
  X(M_RACE,  "PRF3 CM",       T_INT,  FLD(pc3),   0,1000,  10) \
  X(M_RACE,  "PRF3 HIZ",      T_INT,  FLD(pd3),  -60, 60,   5) \
  X(M_RACE,  "RZ60S YON",     T_POL,  FLD(rzPol), 0,   1,   1) \
  X(M_RACE,  "KAPI BEKLE",    T_ONOFF,FLD(door),  0,   1,   1) \
  X(M_RACE,  "ENGEL DUR CM",  T_INT,  FLD(obsCm), 0,1000,  10) \
  X(M_RACE,  "MAKS SURE",     T_INT,  FLD(maxSec),0, 120,   1) \
  X(M_RACE,  "CIZGI SAY",     T_ONOFF,FLD(cross), 0,   1,   1) \
  X(M_RACE,  "CIZGI DUR",     T_INT,  FLD(stopN), 0,  20,   1) \
  X(M_RACE,  "90 DONUS",      T_ONOFF,FLD(t90),   0,   1,   1) \
  X(M_RACE,  "SERI CALISMA",  T_ONOFF,FLD(dbg),   0,   1,   1) \
  X(M_MAP,   "PIST KAYIT",    T_ONOFF,FLD(rec),   0,   1,   1) \
  X(M_MAP,   "PISTI GOSTER",  T_ACT,  A_MAP,      0,   0,   0) \
  X(M_MAP,   "PIST SERI",     T_ACT,  A_MAPS,     0,   0,   0) \
  X(M_MAP,   "PIST SIL",      T_ACT,  A_MAPC,     0,   0,   0) \
  X(M_MAP,   "TEKER ARALIK",  T_INT,  FLD(trackMm),40, 200, 2) \
  X(M_MAP,   "PIST ADIM CM",  T_INT,  FLD(pathStep),2,  20, 1) \
  X(M_MAP,   "SENSOR ARALIK", T_INT,  FLD(sensPitch),3, 20, 1) \
  X(M_MAP,   "SENSOR ONU MM", T_INT,  FLD(sensFront),0,200, 5)

#define X_NAME(m, n, t, a, mn, mx, st) n,
#define X_ITEM(m, n, t, a, mn, mx, st) { m, t, a, mn, mx, st },
const char NAMES[][14] PROGMEM = { ITEM_LIST(X_NAME) };
const Item ITEMS[] PROGMEM = { ITEM_LIST(X_ITEM) };
const uint8_t NI = sizeof(ITEMS) / sizeof(ITEMS[0]);

uint8_t lst[18], nl = 0;                 // gecerli menunun maddeleri (255 = GERI)

void buildMenu(uint8_t m) {
  nl = 0;
  if (m != M_ROOT) lst[nl++] = 255;
  for (uint8_t i = 0; i < NI; i++)
    if (pgm_read_byte(&ITEMS[i].menu) == m && nl < 18) lst[nl++] = i;
}

void fmtVal(const Item &it, char* b) {
  int v = *(((int16_t*)&cfg) + it.arg);
  switch (it.type) {
    case T_DEC:   snprintf_P(b, 9, PSTR("%d.%d"), v / 10, v % 10); break;
    case T_ONOFF: strcpy_P(b, v ? PSTR("ACIK") : PSTR("KAPALI")); break;
    case T_LINE:  strcpy_P(b, v == 0 ? PSTR("SIYAH") : PSTR("BEYAZ")); break;
    case T_POL:   strcpy_P(b, v ? PSTR("HIGH=ENG") : PSTR("LOW=ENG")); break;
    default:      snprintf_P(b, 9, PSTR("%d"), v);
  }
}

#define MENU_ROWS 4     // 128x32: 4 satir
#define ROW_H     8
void drawMenu(uint8_t sel, bool edit) {
  uint8_t first = sel > MENU_ROWS / 2 ? sel - MENU_ROWS / 2 : 0;
  if (nl <= MENU_ROWS) first = 0;
  else if (first > nl - MENU_ROWS) first = nl - MENU_ROWS;
  oled.clearDisplay();
  oled.setTextSize(1);
  for (uint8_t r = 0; r < MENU_ROWS && (uint8_t)(first + r) < nl; r++) {
    uint8_t idx = first + r, id = lst[idx];
    int y = r * ROW_H;
    bool s = (idx == sel);
    if (s) { oled.fillRect(0, y, 125, ROW_H, C_WHITE); oled.setTextColor(C_BLACK); }
    else   { oled.setTextColor(C_WHITE); }
    oled.setCursor(3, y + 1);
    if (id == 255) {
      oled.print(F("< GERI"));
    } else {
      oled.print((const __FlashStringHelper*)NAMES[id]);
      Item it; memcpy_P(&it, &ITEMS[id], sizeof(Item));
      if (it.type >= T_INT) {
        char b[9]; fmtVal(it, b);
        if (s && edit) {                       // duzenleme: deger siyah kutuda
          oled.fillRect(85, y, 40, ROW_H, C_BLACK);
          oled.setTextColor(C_WHITE);
        }
        oled.setCursor(88, y + 1); oled.print(b);
      } else if (s) {
        oled.setCursor(114, y + 1); oled.print('>');
      }
    }
  }
  // kaydirma cubugu
  const uint8_t trackH = MENU_ROWS * ROW_H;
  uint8_t th = max(4, trackH * MENU_ROWS / nl);
  if (th > trackH) th = trackH;
  uint8_t ty = (nl > 1) ? (uint16_t)(trackH - th) * sel / (nl - 1) : 0;
  oled.drawFastVLine(127, 0, trackH, C_WHITE);
  oled.fillRect(126, ty, 2, th, C_WHITE);
  oled.display();
}

void msgDraw(const __FlashStringHelper* a, const char* br, const __FlashStringHelper* bf) {
  oled.clearDisplay();
  oled.setTextColor(C_WHITE);
  uint8_t sz = (strlen_P((const char*)a) * 12 <= 128) ? 2 : 1;
  oled.setTextSize(sz);
  oled.setCursor(2, sz == 2 ? 0 : 6); oled.print(a);
  oled.setTextSize(1);
  oled.setCursor(2, 22);
  if (bf) oled.print(bf); else oled.print(br);
  oled.display();
}
void msg(const __FlashStringHelper* a, const char* b) { msgDraw(a, b, 0); }
void msg(const __FlashStringHelper* a, const __FlashStringHelper* b) { msgDraw(a, 0, b); }

// ---------------- ISLEVLER ----------------
void waitRelease() { while (digitalRead(ENC_SW) == LOW) delay(10); }

void flashLed() {
  for (uint8_t i = 0; i < 5; i++) {
    digitalWrite(LED_PIN, HIGH); delay(250);
    digitalWrite(LED_PIN, LOW);  delay(250);
  }
}

void calReset() {
  for (uint8_t i = 0; i < NS; i++) { cfg.cmin[i] = 1023; cfg.cmax[i] = 0; }
}
void sampleCal() {
  for (uint8_t i = 0; i < NS; i++) {
    uint16_t v = readRaw(i);
    if (v < cfg.cmin[i]) cfg.cmin[i] = v;
    if (v > cfg.cmax[i]) cfg.cmax[i] = v;
  }
}

void calibrate() {                       // manuel: robotu elle cizgi uzerinde gezdir
  msg(F("KALIBRASYON"), F("Cizgi uzerinde gezdir"));
  calReset();
  uint32_t t0 = millis(), tm = 0;
  while (millis() - t0 < 5000) {
    sampleCal();
    if (millis() - tm > 500) {
      tm = millis();
      char b[16]; snprintf_P(b, 16, PSTR("Kalan: %lu sn"), (5000 - (millis() - t0)) / 1000 + 1);
      msg(F("KALIBRASYON"), b);
    }
  }
  msg(F("TAMAM"), F("Kaydetmeyi unutma"));
  delay(1000);
}

void autoCalibrate() {                   // otomatik: robot sag-sol kivrilarak ilerler
  msg(F("OTO KALIB"), F("Cizgiye koy, 3 sn"));
  delay(3000);
  calReset();
  uint32_t t0 = millis();
  while (millis() - t0 < 5000) {
    if ((millis() - t0) / 350 & 1) { OCR1A = cfg.calSpd; OCR1B = 0; }
    else                           { OCR1A = 0; OCR1B = cfg.calSpd; }
    sampleCal();
    if (digitalRead(ENC_SW) == LOW) break;
  }
  OCR1A = 0; OCR1B = 0;
  waitRelease();
  msg(F("TAMAM"), F("Hazirlan, LED yanip soner"));
  flashLed();
  msg(F("TAMAM"), F("Kaydetmeyi unutma"));
  delay(800);
}

void serialCal() {
  msg(F("SERI KALIB"), F("Gonderiliyor"));
  Serial.println(F("--- 16'li kart: no min max fark ---"));
  for (uint8_t i = 0; i < NS; i++) {
    Serial.print(i); Serial.print(' '); Serial.print(cfg.cmin[i]); Serial.print(' ');
    Serial.print(cfg.cmax[i]); Serial.print(' '); Serial.println(cfg.cmax[i] - cfg.cmin[i]);
  }
  msg(F("TAMAM"), F("Seri porta yazildi"));
  delay(1200);
}

void serialSensors() {
  msg(F("SERI SENSOR"), F("9600 baud"));
  uint32_t tm = 0;
  for (;;) {
    if (btnClick()) return;
    readLine();
    if (millis() - tm < 250) continue;
    tm = millis();
    for (uint8_t i = 0; i < NS; i++) { Serial.print(i); Serial.print('='); Serial.print(sv[i]); Serial.print(' '); }
    Serial.print(F("| P:")); Serial.print(linePos);
    Serial.print(F(" RZ60S:")); Serial.print(obstacle() ? F("ENGEL") : F("yok"));
    Serial.println();
  }
}

void rzTest() {                          // RZ60S cikisini canli goster (yonu ayarlamak icin)
  uint32_t tm = 0;
  for (;;) {
    if (btnClick()) return;
    if (millis() - tm > 100) {
      tm = millis();
      bool o = obstacle();
      oled.clearDisplay();
      oled.setTextColor(C_WHITE);
      oled.setTextSize(2); oled.setCursor(2, 0);
      oled.print(o ? F("ENGEL VAR") : F("ENGEL YOK"));
      oled.setTextSize(1); oled.setCursor(2, 22);
      oled.print(F("Cikis: ")); oled.print(digitalRead(RZ60S_PIN) ? F("HIGH") : F("LOW"));
      oled.display();
    }
  }
}

void odoTest() {                         // tekerlegi elle cevir, gidilen yolu gor
  resetEnc(); odoReset();
  uint32_t tm = 0;
  for (;;) {
    if (btnClick()) return;
    encUpdate(encL, fastAnalogRead(ADC_QL));
    encUpdate(encR, fastAnalogRead(ADC_QR));
    if (millis() - tm > 150) {
      tm = millis();
      char b[16], c[24];
      snprintf_P(b, 16, PSTR("%ld cm"), distCm());
      snprintf_P(c, 24, PSTR("L:%u R:%u"), encL.ticks, encR.ticks);
      oled.clearDisplay();
      oled.setTextColor(C_WHITE);
      oled.setTextSize(2); oled.setCursor(2, 0);  oled.print(b);
      oled.setTextSize(1); oled.setCursor(2, 22); oled.print(c);
      oled.display();
    }
  }
}

void stepXY(uint8_t a, int32_t &x, int32_t &y) {     // birim: cm * 127
  x += (int32_t)cfg.pathStep * cosA(a);
  y += (int32_t)cfg.pathStep * sinA(a);
}

// k. noktadaki CIZGI konumu: robot + sensor onu + yanal ofset (sag = bakisin sagi)
bool linePoint(uint16_t k, int32_t x, int32_t y, int32_t &lx, int32_t &ly) {
  int8_t o = pathOff[k];
  if (o == -128) return false;                       // o anda cizgi gorunmuyordu
  uint8_t a = pathAng[k];
  lx = x + ((int32_t)cfg.sensFront * cosA(a) + (int32_t)o * sinA(a)) / 10;
  ly = y + ((int32_t)cfg.sensFront * sinA(a) - (int32_t)o * cosA(a)) / 10;
  return true;
}

void grow(int32_t px, int32_t py, int32_t &mnx, int32_t &mxx, int32_t &mny, int32_t &mxy) {
  if (px < mnx) mnx = px;
  if (px > mxx) mxx = px;
  if (py < mny) mny = py;
  if (py > mxy) mxy = py;
}

// Kaydedilen pisti ciz. EC11'i cevir: 0 = CIZGI (pist), 1 = ROBOT YOLU, 2 = BILGI
void mapScreen() {
  if (pathN < 2) { msg(F("PIST YOK"), F("Once kayitli kos")); delay(1500); return; }
  int32_t x = 0, y = 0, lx, ly, minx = 0, maxx = 0, miny = 0, maxy = 0;
  uint16_t seen = 0;
  for (uint16_t k = 0; k < pathN; k++) {
    stepXY(pathAng[k], x, y);
    grow(x, y, minx, maxx, miny, maxy);
    if (linePoint(k, x, y, lx, ly)) { seen++; grow(lx, ly, minx, maxx, miny, maxy); }
  }
  int32_t ex = x, ey = y;
  int32_t w = maxx - minx, h = maxy - miny, num, base;
  if (w * 30 >= h * 126) { base = w; num = 126; } else { base = h; num = 30; }
  if (base < 1) base = 1;
  int16_t ox = 1 + (126 - (int16_t)(w * num / base)) / 2;
  int16_t oy = 1 + (30 - (int16_t)(h * num / base)) / 2;

  uint8_t mode = 0;
  bool dirty = true;
  for (;;) {
    if (btnClick()) return;
    int8_t r = encStep();
    if (r) { mode = (mode + 3 + r) % 3; dirty = true; }
    if (!dirty) continue;
    dirty = false;
    oled.clearDisplay();
    oled.setTextColor(C_WHITE);
    oled.setTextSize(1);
    if (mode < 2) {
      x = 0; y = 0;
      bool pen = false, first = true;
      int16_t px = 0, py = 0;
      if (mode == 1) {                                          // robot yolu: baslangic noktasi
        px = ox + (int16_t)((0 - minx) * num / base);
        py = oy + (int16_t)((maxy - 0) * num / base);
        oled.drawRect(px - 2, py - 2, 5, 5, C_WHITE);
        pen = true; first = false;
      }
      for (uint16_t k = 0; k < pathN; k++) {
        stepXY(pathAng[k], x, y);
        int32_t qx = x, qy = y;
        if (mode == 0 && !linePoint(k, x, y, qx, qy)) { pen = false; continue; }   // cizgi kayip: kopar
        int16_t nx = ox + (int16_t)((qx - minx) * num / base);
        int16_t ny = oy + (int16_t)((maxy - qy) * num / base);
        if (pen) oled.drawLine(px, py, nx, ny, C_WHITE);
        if (first) { oled.drawRect(nx - 2, ny - 2, 5, 5, C_WHITE); first = false; }   // baslangic
        px = nx; py = ny; pen = true;
      }
      oled.fillRect(px - 1, py - 1, 3, 3, C_WHITE);             // bitis
      oled.setCursor(122, 0); oled.print(mode == 0 ? 'C' : 'R');
    } else {
      char b[24];
      snprintf_P(b, 24, PSTR("Yol:%d cm N:%d"), (int)(pathN * cfg.pathStep), (int)pathN);
      oled.setCursor(0, 0); oled.print(b);
      snprintf_P(b, 24, PSTR("Cizgi gorunen: %%%d"), (int)((uint32_t)seen * 100 / pathN));
      oled.setCursor(0, 11); oled.print(b);
      snprintf_P(b, 24, PSTR("Son: dx%d dy%d cm"), (int)(ex / 127), (int)(ey / 127));
      oled.setCursor(0, 22); oled.print(b);
    }
    oled.display();
  }
}

void mapSerial() {                       // PC'de ciz: robot (x,y) ve cizgi (cx,cy), mm
  msg(F("PIST SERI"), F("Gonderiliyor"));
  int32_t x = 0, y = 0, lx, ly;
  Serial.println(F("x_mm,y_mm,cx_mm,cy_mm"));
  for (uint16_t k = 0; k < pathN; k++) {
    stepXY(pathAng[k], x, y);
    Serial.print(x * 10 / 127); Serial.print(','); Serial.print(y * 10 / 127); Serial.print(',');
    if (linePoint(k, x, y, lx, ly)) {
      Serial.print(lx * 10 / 127); Serial.print(','); Serial.println(ly * 10 / 127);
    } else Serial.println(F(","));
  }
  msg(F("TAMAM"), F("Seri porta yazildi"));
  delay(1200);
}

void motorCal() {
  msg(F("MOTOR KALIB"), F("Tekerlek havada! 3sn"));
  delay(3000);
  resetEnc();
  OCR1A = 255; OCR1B = 255;
  uint32_t t0 = millis(); uint16_t sL = 0, sR = 0; bool got = false;
  while (millis() - t0 < 2000) {
    encUpdate(encL, fastAnalogRead(ADC_QL));
    encUpdate(encR, fastAnalogRead(ADC_QR));
    if (!got && millis() - t0 >= 1000) { got = true; sL = encL.ticks; sR = encR.ticks; }
  }
  OCR1A = 0; OCR1B = 0;
  cfg.maxTL = (int32_t)(encL.ticks - sL) * 16 * WIN_MS / 1000;
  cfg.maxTR = (int32_t)(encR.ticks - sR) * 16 * WIN_MS / 1000;
  int32_t vL = (int32_t)(encL.ticks - sL) * WHEEL_CIRC_UM / (ENC_EDGES_REV * 1000L);  // mm/s
  int32_t vR = (int32_t)(encR.ticks - sR) * WHEEL_CIRC_UM / (ENC_EDGES_REV * 1000L);
  char b[24];
  snprintf_P(b, 24, PSTR("L%d.%02d R%d.%02d m/s"), (int)(vL / 1000), (int)(vL % 1000 / 10),
           (int)(vR / 1000), (int)(vR % 1000 / 10));
  msg((cfg.maxTL > 0 && cfg.maxTR > 0) ? F("MAKS HIZ") : F("ENC YOK!"), b);
  delay(2000);
}

void sensorTest() {
  resetEnc();
  uint16_t pL = 0, pR = 0;
  uint32_t tm = millis();
  for (;;) {
    if (btnClick()) return;
    readLine();
    encUpdate(encL, fastAnalogRead(ADC_QL));
    encUpdate(encR, fastAnalogRead(ADC_QR));
    uint32_t dt = millis() - tm;
    if (dt > 120) {
      tm = millis();
      int32_t vL = (int32_t)(encL.ticks - pL) * WHEEL_CIRC_UM / (ENC_EDGES_REV * dt);  // mm/s
      int32_t vR = (int32_t)(encR.ticks - pR) * WHEEL_CIRC_UM / (ENC_EDGES_REV * dt);
      pL = encL.ticks; pR = encR.ticks;
      char b[24], c[24];
      snprintf_P(b, 24, PSTR("P:%5ld %s"), linePos, obstacle() ? "ENGEL" : "-");
      snprintf_P(c, 24, PSTR("VL%d.%02d VR%d.%02d m/s"), (int)(vL / 1000), (int)(vL % 1000 / 10),
               (int)(vR / 1000), (int)(vR % 1000 / 10));
      oled.clearDisplay();
      oled.setTextColor(C_WHITE);
      oled.setTextSize(1);
      for (uint8_t i = 0; i < NS; i++) {
        int h = sv[i] / 77;                       // 0..13
        oled.drawRect(i * 8, 0, 7, 15, C_WHITE);
        oled.fillRect(i * 8 + 1, 14 - h, 5, h, C_WHITE);
      }
      oled.setCursor(0, 16); oled.print(b);
      oled.setCursor(0, 24); oled.print(c);
      oled.display();
    }
  }
}

void linePositionScreen() {
  uint32_t tm = 0;
  for (;;) {
    if (btnClick()) return;
    uint16_t w = readLine();
    if (millis() - tm < 60) continue;
    tm = millis();
    bool lost = (w <= 300);
    int pct = (int)((linePos - 7500) / 75);          // -100 (sol) .. +100 (sag)
    int mx = 2 + (int)(linePos * 123 / 15000);

    oled.clearDisplay();
    oled.setTextColor(C_WHITE);
    oled.setTextSize(1);

    // konum cetveli (y 0..9)
    oled.drawFastHLine(2, 4, 124, C_WHITE);
    oled.drawFastVLine(2, 0, 9, C_WHITE);
    oled.drawFastVLine(125, 0, 9, C_WHITE);
    oled.drawFastVLine(64, 1, 7, C_WHITE);
    if (lost) oled.drawRect(mx - 3, 0, 7, 9, C_WHITE);
    else      oled.fillRect(mx - 3, 0, 7, 9, C_WHITE);

    // 16 sensor cubugu (y 11..21)
    for (uint8_t i = 0; i < NS; i++) {
      int h = sv[i] / 100;
      oled.fillRect(i * 8 + 1, 21 - h, 6, h, C_WHITE);
    }
    oled.drawFastHLine(0, 22, 128, C_WHITE);

    // yazi (y 24..31)
    char t[12];
    if (lost)              strcpy_P(t, PSTR("KAYIP!"));
    else if (abs(pct) < 8) strcpy_P(t, PSTR("ORTADA"));
    else if (pct < 0)      snprintf_P(t, 12, PSTR("<SOL %d"), -pct);
    else                   snprintf_P(t, 12, PSTR("SAG %d>"), pct);
    oled.setCursor((128 - strlen(t) * 6) / 2, 24);
    oled.print(t);
    if (obstacle()) { oled.setCursor(92, 24); oled.print(F("ENGEL")); }
    oled.display();
  }
}

// Cizgi goruntusu: siyah zemin uzerinde beyaz cizgi, asagi dogru akar
void lineViewScreen() {
  const uint8_t R = 7;                   // gecmis satir sayisi (her biri 4 px = 28 px)
  uint8_t cx[R], wd[R];
  memset(cx, 64, R); memset(wd, 0, R);
  uint32_t tm = 0;
  for (;;) {
    if (btnClick()) return;
    uint16_t w = readLine();
    if (millis() - tm < 45) continue;
    tm = millis();

    for (uint8_t i = 0; i < R - 1; i++) { cx[i] = cx[i + 1]; wd[i] = wd[i + 1]; }
    bool lost = (w <= 300);
    uint8_t on = 0;
    for (uint8_t i = 0; i < NS; i++) if (sv[i] > 400) on++;
    cx[R - 1] = (uint8_t)(linePos * 127 / 15000);
    wd[R - 1] = lost ? 0 : constrain(on * 8, 8, 64);

    oled.clearDisplay();
    oled.setTextColor(C_WHITE);
    oled.setTextSize(1);

    for (uint8_t r = 0; r < R; r++) {
      if (wd[r]) oled.fillRect((int)cx[r] - wd[r] / 2, r * 4, wd[r], 4, C_WHITE);
    }
    for (uint8_t y = 0; y < R * 4; y += 4) oled.drawPixel(64, y + 1, C_INV);   // orta kilavuz

    // alt sensor seridi (y 28..31)
    for (uint8_t i = 0; i < NS; i++) {
      if (sv[i] > 400) oled.fillRect(i * 8 + 1, 28, 6, 4, C_WHITE);
      else             oled.drawFastHLine(i * 8 + 2, 30, 4, C_WHITE);
    }
    if (lost) { oled.setCursor(43, 10); oled.print(F("CIZGI YOK")); }
    oled.display();
  }
}

// Gurultu testi: tum sensorlerde en buyuk tepe-tepe dalgalanma (ADC birimi)
uint16_t noiseP2P() {
  uint16_t mn[NS], mx[NS], worst = 0;
  for (uint8_t i = 0; i < NS; i++) { mn[i] = 1023; mx[i] = 0; }
  for (uint8_t k = 0; k < 60; k++)
    for (uint8_t i = 0; i < NS; i++) {
      uint16_t v = readRaw(i);
      if (v < mn[i]) mn[i] = v;
      if (v > mx[i]) mx[i] = v;
    }
  for (uint8_t i = 0; i < NS; i++) if (mx[i] - mn[i] > worst) worst = mx[i] - mn[i];
  return worst;
}

void noiseTest() {
  msg(F("GURULTU TEST"), F("Tekerlek havada!"));
  delay(2500);
  msg(F("GURULTU TEST"), F("Olculuyor..."));
  uint16_t quiet = noiseP2P();                 // motorlar kapali
  OCR1A = 120; OCR1B = 120; delay(600);
  uint16_t motor = noiseP2P();                 // motorlar calisiyor
  OCR1A = 0; OCR1B = 0;
  char b[24]; snprintf_P(b, 24, PSTR("Dur:%u Motor:%u"), quiet, motor);
  msg(F("SONUC"), b);
  while (!btnClick()) {}
}

int16_t profDelta(int32_t d) {           // mesafeye gore hiz ekleme
  if (!cfg.profOn) return 0;
  if (d < cfg.pc1) return cfg.pd1;
  if (d < cfg.pc2) return cfg.pd2;
  if (d < cfg.pc3) return cfg.pd3;
  return 0;
}

// 90 derece donus: motorlar tek yonlu oldugu icin bir tekerlek durur, digeri doner
void turn90(int8_t dir) {                // 1: sag, -1: sol
  digitalWrite(LED_PIN, HIGH);
  uint8_t sp = min(cfg.tSpd, cfg.vmax);
  if (dir > 0) { OCR1A = sp; OCR1B = 0; } else { OCR1A = 0; OCR1B = sp; }
  uint32_t t0 = millis();
  while (millis() - t0 < 700) {
    readLine();
    encUpdate(encL, fastAnalogRead(ADC_QL));
    encUpdate(encR, fastAnalogRead(ADC_QR));
    if (millis() - t0 > 120 && (sv[7] > 500 || sv[8] > 500) && sv[0] < 300 && sv[NS - 1] < 300) break;
  }
  OCR1A = 0; OCR1B = 0;
  digitalWrite(LED_PIN, LOW);
}

void runRobot() {
  waitRelease();
  resetEnc(); odoReset();
  if (cfg.door) {                        // kapi acilana (engel kalkana) kadar bekle
    msg(F("KAPI BEKLENIYOR"), F("Iptal: butona bas"));
    for (;;) {
      if (!obstacle()) break;
      if (digitalRead(ENC_SW) == LOW) { waitRelease(); return; }
    }
  } else {
    msg(F("HAZIR"), F("3 sn sonra basliyor"));
    delay(3000);
  }
  resetEnc(); odoReset();
  if (cfg.rec) pathReset();
  msg(F("CALISIYOR"), F("Durdur: butona bas"));

  int16_t last = 0, dF = 0, integral = 0, corrL = 0, corrR = 0, adjL = 0, adjR = 0;
  int16_t mL = 0, mR = 0;
  uint16_t pL = 0, pR = 0;
  uint8_t lines = 0, corners = 0, reason = 0;
  bool inCross = false;
  uint32_t tw = millis(), tStart = millis(), tDbg = 0;
  const int16_t scale = cfg.safe ? 75 : 100;      // guvenli mod: %75 hiz

  for (;;) {
    if (digitalRead(ENC_SW) == LOW) { reason = 0; break; }
    uint32_t el = millis() - tStart;
    if (cfg.maxSec && el > (uint32_t)cfg.maxSec * 1000UL) { reason = 1; break; }

    uint16_t wA = readLine();
    bool lostA = (wA <= 300);
    if (cfg.rec) {                                            // cizginin robot ortasina gore yeri (mm)
      if (lostA) lineOffMm = -128;
      else lineOffMm = (int8_t)constrain(((linePos - 7500) * cfg.sensPitch) / 1000, -127, 127);
    }
    encUpdate(encL, fastAnalogRead(ADC_QL));
    encUpdate(encR, fastAnalogRead(ADC_QR));
    int32_t dist = distCm();

    // engel: belirlenen yoldan sonra engel gorurse bekle
    if (cfg.obsCm && dist >= cfg.obsCm && obstacle()) {
      OCR1A = 0; OCR1B = 0;
      bool quit = false;
      for (;;) {
        if (!obstacle()) break;
        if (digitalRead(ENC_SW) == LOW) { quit = true; break; }
      }
      if (quit) { reason = 0; break; }
      integral = 0; last = 0; dF = 0; tw = millis();
      continue;
    }

    // dik cizgi sayma (cok sensor ayni anda cizgide)
    uint8_t onN = 0;
    for (uint8_t i = 0; i < NS; i++) if (sv[i] > 500) onN++;
    if (cfg.cross) {
      if (onN >= 12 && !inCross) {
        inCross = true; lines++;
        if (cfg.stopN && lines >= cfg.stopN) { reason = 2; break; }
      } else if (onN < 8) inCross = false;
    }
    bool cross = cfg.cross && inCross;

    // 90 derece kose
    if (cfg.t90 && !cross) {
      bool lClr = true, rClr = true;
      for (uint8_t i = 0; i < 6; i++) {
        if (sv[i] > 250) lClr = false;
        if (sv[NS - 1 - i] > 250) rClr = false;
      }
      int8_t dir = 0;
      if (lClr && sv[NS - 1] > 500 && sv[NS - 2] > 500) dir = 1;
      else if (rClr && sv[0] > 500 && sv[1] > 500) dir = -1;
      if (dir) {
        turn90(dir); corners++; odoReset();
        if (cfg.rec) poseUpdate((int16_t)(encL.ticks - pL), (int16_t)(encR.ticks - pR));
        pL = encL.ticks; pR = encR.ticks; mL = 0; mR = 0;
        integral = 0; last = 0; dF = 0; tw = millis();
        continue;
      }
    }

    int16_t eA = (linePos - 7500) / 10;                       // -750..750
    int16_t e = eA;
    if (cross) e = 0;                                         // dik cizgide duz git
#if D_FILT
    dF = (dF * 3 + (e - last)) / 4;                  // turev filtresi
#else
    dF = e - last;
#endif
    integral = constrain(integral + e, -4000, 4000);
    if (lostA || cross) integral = 0;
    int16_t out = (int16_t)(((int32_t)cfg.kp * e + (int32_t)cfg.kd * dF) / 10
                            + (int32_t)cfg.ki * integral / 1000);
    last = e;

    int16_t b = cfg.base, vm = cfg.vmax;
    bool straight = (abs(eA) < 60) && !lostA;
    if (straight && cfg.boost) b += cfg.boost;                 // duz yol: hizlan
    b += profDelta(dist);                                      // mesafe profili
    if (cfg.curve < 100 && abs(eA) >= 350 && abs(eA) < 550) { // orta viraj: yavasla
      b = (int32_t)b * cfg.curve / 100;
      vm = (int32_t)vm * cfg.curve / 100;
    }
    b = (int32_t)b * scale / 100;
    vm = (int32_t)vm * scale / 100;
    if (cfg.accel > 0 && el < (uint32_t)cfg.accel) {           // kalkis rampasi
      int16_t rp = 30 + (70L * el) / cfg.accel;
      b = (int32_t)b * rp / 100;
      vm = (int32_t)vm * rp / 100;
    }
    if (cross && b > 60) b = 60;
    if (b < 0) b = 0;

    int16_t cL = constrain(b + out + cfg.bal, 0, vm);
    int16_t cR = constrain(b - out - cfg.bal, 0, vm);
    bool pivot = false;
    if (cfg.edgeT && !cross) {                                 // cizgi uca kaydi: keskin don
      int16_t sp = min(cfg.tSpd, vm);
      if (linePos <= 2500)       { cL = 0;  cR = sp; pivot = true; }
      else if (linePos >= 12500) { cL = sp; cR = 0;  pivot = true; }
    }

    if (millis() - tw >= WIN_MS) {
      tw += WIN_MS;
      int16_t dTL = (int16_t)(encL.ticks - pL), dTR = (int16_t)(encR.ticks - pR);
      mL = (mL * 3 + dTL * 16) / 4; pL = encL.ticks;
      mR = (mR * 3 + dTR * 16) / 4; pR = encR.ticks;
      if (cfg.rec) poseUpdate(dTL, dTR);
      if (cfg.encOn && cfg.maxTL > 0 && cfg.maxTR > 0) {
        int16_t tL = (int32_t)cL * cfg.maxTL / 255;
        int16_t tR = (int32_t)cR * cfg.maxTR / 255;
        int16_t eL = tL - mL, eR = tR - mR;
        corrL = constrain(corrL + (int32_t)eL * cfg.kiE / 64, -100, 100);
        corrR = constrain(corrR + (int32_t)eR * cfg.kiE / 64, -100, 100);
        if (cL == 0) corrL = 0;
        if (cR == 0) corrR = 0;
        adjL = corrL + (int32_t)eL * cfg.kpE / 16;
        adjR = corrR + (int32_t)eR * cfg.kpE / 16;
      } else { adjL = 0; adjR = 0; }
    }

    OCR1A = constrain(cL + (pivot ? 0 : adjL), 0, 255);
    OCR1B = constrain(cR + (pivot ? 0 : adjR), 0, 255);

    if (cfg.dbg && millis() - tDbg > 100) {                    // seri debug (10 Hz)
      tDbg = millis();
      Serial.print(F("P:")); Serial.print(linePos);
      Serial.print(F(" D:")); Serial.println(dist);
    }
  }
  OCR1A = 0; OCR1B = 0;
  waitRelease();
  char b2[24];
  snprintf_P(b2, 24, PSTR("C%d 90:%d %ldcm"), (int)lines, (int)corners, distCm());
  msg(reason == 2 ? F("BITIS") : (reason == 1 ? F("SURE DOLDU") : F("DURDU")), b2);
  delay(2000);
  if (cfg.rec && pathN > 1) mapScreen();                 // kosu bitince pisti goster
}

void doAction(uint8_t a) {
  switch (a) {
    case A_START: runRobot(); break;
    case A_CAL:   calibrate(); break;
    case A_ACAL:  autoCalibrate(); break;
    case A_MCAL:  motorCal(); break;
    case A_TEST:  sensorTest(); break;
    case A_POS:   linePositionScreen(); break;
    case A_VIEW:  lineViewScreen(); break;
    case A_NOISE: noiseTest(); break;
    case A_ODO:   odoTest(); break;
    case A_SER:   serialSensors(); break;
    case A_SERC:  serialCal(); break;
    case A_RZ:    rzTest(); break;
    case A_MAP:   mapScreen(); break;
    case A_MAPS:  mapSerial(); break;
    case A_MAPC:  pathReset(); msg(F("PIST SILINDI"), F("")); delay(800); break;
    case A_SAVE:  saveCfg(); msg(F("KAYDEDILDI"), F("")); delay(800); break;
    case A_RESET: setDefaults(); msg(F("FABRIKA AYARI"), F("Yuklendi")); delay(800); break;
  }
}

// ---------------- ARDUINO ----------------
void setup() {
  pinMode(MOT_L, OUTPUT); pinMode(MOT_R, OUTPUT);
  pinMode(MUX_S0, OUTPUT); pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT); pinMode(MUX_S3, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP); pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(RZ60S_PIN, INPUT);

  // Timer1 phase-correct PWM, ~31 kHz (D9=OCR1A, D10=OCR1B)
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM10);
  TCCR1B = _BV(CS10);
  OCR1A = 0; OCR1B = 0;

  ADCSRA = (ADCSRA & 0xF8) | ADC_PS;   // ADC prescaler

  Serial.begin(9600);
  loadCfg();
  oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  Wire.setClock(400000);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encISR, CHANGE);
  buildMenu(M_ROOT);
  msg(F("LINE FOLLOWER"), F("Nano - 16 sensor"));
  delay(1200);
}

void loop() {
  static uint8_t sel = 0, rootSel = 0;
  static bool edit = false, dirty = true;

  int8_t s = encStep();
  if (s) {
    if (edit) {
      Item it; memcpy_P(&it, &ITEMS[lst[sel]], sizeof(Item));
      int16_t* vp = ((int16_t*)&cfg) + it.arg;
      *vp = constrain(*vp + s * (int16_t)it.st, it.mn, it.mx);
    } else {
      sel = (sel + nl + s) % nl;
    }
    dirty = true;
  }
  if (btnClick()) {
    uint8_t id = lst[sel];
    if (id == 255) {                                   // geri
      buildMenu(M_ROOT); sel = rootSel; edit = false;
    } else {
      Item it; memcpy_P(&it, &ITEMS[id], sizeof(Item));
      if (it.type == T_ACT)      doAction(it.arg);
      else if (it.type == T_SUB) { rootSel = sel; buildMenu(it.arg); sel = 0; }
      else                       edit = !edit;
    }
    dirty = true;
  }
  if (dirty) { drawMenu(sel, edit); dirty = false; }
}
