/*
  NIBIRU 2026 - HARTA INTERACTIVA (LVGL) + NOTIFICARI + BLUETOOTH OPTIONAL
  Placa ESP32 cu ecran tactil 2.8" 240x320 (ESP32-2432S028), tinuta vertical (USB-ul jos)

  Interfata si animatiile sunt facute cu LVGL 9. LovyanGFX ramane doar "driverul" care
  trimite pixelii la ecran si citeste touch-ul.

  Ce face:
    1. La pornire: ecran de bun venit cu optiunea (NU e obligatorie) de a conecta telefonul
       prin Bluetooth Low Energy. "Mai tarziu" sau asteptare 20 s -> harta.
    2. Pe harta vin anunturi, pe rand:
         RECLAMA SPONSOR (Coca-Cola, BT, eMAG) -> TOT ECRANUL, 10 secunde, cu culorile si animatia marcii;
           "Skip" se poate apasa abia dupa 5 secunde ("Skip in 5, 4, 3...")
         10 s pauza -> un ARTIST sau INFLUENCER -> notificare mica de sus, 3 secunde
         10 s pauza -> urmatoarea reclama  (deci 20 s intre doua reclame)
       "Detalii" deschide pagina anuntului. Cat timp tii degetul pe ecran, nu dispar.
    3. Cand anuntul dispare singur apare balonul pe harta: albastru = sponsor,
       roz = artist, verde = influencer. Atinge balonul -> se sparge -> pagina cu detalii.
       Daca apesi "Inchide" la un artist / influencer, balonul lui NU mai apare.
       Un balon neatins zboara singur dupa 60 s (ca harta sa nu fie aglomerata).
    4. Butonul albastru Bluetooth din dreapta-jos a hartii deschide oricand conectarea la telefon.
    5. Butonul rosu SOS: sirena (difuzor mic de 8 ohmi pus in conectorul "SPEAK" al placii),
       LED-ul clipeste rosu/albastru, pe ecran apare locatia ta in timp real pe harta, iar
       coordonatele GPS (alese la intamplare in zona NIBIRU) se trimit la fiecare secunda
       pe PC prin cablu (Serial Monitor, 115200) si pe telefon. "ANULEAZA SOS" opreste totul.

  Telefonul (optional): aplicatia nRF Connect / LightBlue, serviciul "Nordic UART".
  Placa trimite anunturile pe telefon. De pe telefon poti trimite:
    urmator  -> vine imediat urmatorul anunt
    ajutor   -> lista de comenzi
    orice alt text -> apare ca notificare pe ecran

  Anunturile se modifica in fisierul anunturi.h.

  Touch: prima data apare o calibrare cu 5 tinte (atinge exact centrul fiecareia).
  Ca s-o refaci: tine degetul pe ecran cand pornesti placa.

  Comenzi de test din Serial Monitor (115200, "Newline"):
    N = anuntul urmator   A k = arata anuntul k (0 = primul)   P = opreste / porneste demo-ul   O = SOS pornit/oprit
    T x y = atingere simulata la x,y   S = captura ecran (date binare)   C = refa calibrarea touch
  In Serial Monitor apare si "Atingere x=.. y=.." la fiecare atingere reala (pentru verificarea touch-ului).

  Arduino IDE:
    Placa:            ESP32 Dev Module
    Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)   <-- OBLIGATORIU (programul e mare)
    Biblioteci:       LovyanGFX, lvgl (9.x) + fisierul lv_conf.h pus in Documente\Arduino\libraries
*/

#include <Preferences.h>
#include <esp_heap_caps.h>
#include <LovyanGFX.hpp>
#include <lvgl.h>
#include <BLE.h>
#include "anunturi.h"
#include "orbit_navigation.h"
#include "img_harta.h"
#include "img_fundal.h"
#include "img_tema.h"
#include "img_baloane.h"

const uint8_t ROTATIE   = 6;     // 6 = vertical cu USB-ul jos; 4 = vertical cu USB-ul sus
const bool    INVERSARE = true;  // culori corecte pe placa ta

// culori tema
const uint32_t ALB = 0xFFFFFF, LILA = 0xE1CDFA, LILA_INCH = 0xB496DC, TEXT = 0xEEE4FC;
const uint32_t MOV_INCHIS = 0x2E1450, BORDURA = 0xD7A0FF, ALBASTRU_BT = 0x2F6BFF, VERDE_BT = 0x18A058;
#define C(hex) lv_color_hex(hex)

const int LED_R = 4, LED_G = 16, LED_B = 17;    // LED-ul RGB de pe spate (activ pe LOW)

// structuri folosite mai jos (declarate aici, inaintea functiilor, pentru Arduino IDE)
struct BalonUI {
  lv_obj_t *img, *linie, *punct, *inel;
  lv_point_precise_t puncte[2];
  int x, y;
  uint32_t aparutMs;
  bool sparge;
};
struct Bucata { lv_obj_t* o; float x0, y0, vx, vy; uint8_t tip; };   // tip: 0 bucata, 1 cos, 2 text, 3 blitz

// =====================================================================
//                    ECRAN + TOUCH (LovyanGFX ca driver)
// =====================================================================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341_2 _panel;
  lgfx::Bus_SPI         _bus;
  lgfx::Light_PWM       _light;
  lgfx::Touch_XPT2046   _touch;
public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host = SPI2_HOST;  cfg.spi_mode = 0;
      cfg.freq_write = 27000000; cfg.freq_read = 16000000;
      cfg.spi_3wire = false;     cfg.use_lock = true;  cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = 14; cfg.pin_mosi = 13; cfg.pin_miso = 12; cfg.pin_dc = 2;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs = 15; cfg.pin_rst = -1; cfg.pin_busy = -1;
      cfg.panel_width = 240; cfg.panel_height = 320;
      cfg.offset_x = 0; cfg.offset_y = 0; cfg.offset_rotation = 0;
      cfg.readable = true; cfg.invert = INVERSARE; cfg.rgb_order = false;
      cfg.dlen_16bit = false; cfg.bus_shared = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl = 21; cfg.invert = false; cfg.freq = 44100; cfg.pwm_channel = 7;
      _light.config(cfg);
      _panel.setLight(&_light);
    }
    {
      auto cfg = _touch.config();
      cfg.spi_host = SPI3_HOST; cfg.freq = 1000000;
      cfg.pin_sclk = 25; cfg.pin_mosi = 32; cfg.pin_miso = 39; cfg.pin_cs = 33; cfg.pin_int = 36;
      cfg.bus_shared = false;
      cfg.x_min = 300; cfg.x_max = 3900; cfg.y_min = 200; cfg.y_max = 3800;
      cfg.offset_rotation = 0;
      _touch.config(cfg);
      _panel.setTouch(&_touch);
    }
    setPanel(&_panel);
  }
};

LGFX tft;
Preferences memorie;

// ---------- trimiterea imaginii la ecran (+ captura pentru test) ----------
bool captura = false;

static void flushCb(lv_display_t* d, const lv_area_t* a, uint8_t* px) {
  int32_t w = a->x2 - a->x1 + 1, h = a->y2 - a->y1 + 1;
  if (captura) {
    Serial.printf("Z %d %d %d %d\n", (int)a->x1, (int)a->y1, (int)a->x2, (int)a->y2);
    Serial.write(px, w * h * 2);
  }
  tft.pushImage(a->x1, a->y1, w, h, (const lgfx::rgb565_t*)px);
  lv_display_flush_ready(d);
}

// ---------- citirea touch-ului, cu filtru pentru zgomot ----------
bool     atins = false;          // degetul e pe ecran acum
int32_t  atX = 0, atY = 0;       // ultima pozitie buna
uint8_t  atCitiri = 0;
bool     saltSuspect = false;
int32_t  simX = 0, simY = 0;     // atingere simulata (comanda T din Serial)
uint32_t simPanaLa = 0;

// calibrarea: pozitia pe ecran = combinatie liniara a valorilor brute de la touch
//   x = k[0]*rx + k[1]*ry + k[2]      y = k[3]*rx + k[4]*ry + k[5]
float calK[6] = { 0, 0, 0, 0, 0, 0 };

bool citesteTouch(int32_t& x, int32_t& y) {
  int32_t rx, ry;
  if (!tft.getTouchRaw(&rx, &ry)) return false;
  x = constrain(lroundf(calK[0] * rx + calK[1] * ry + calK[2]), 0, 239);
  y = constrain(lroundf(calK[3] * rx + calK[4] * ry + calK[5]), 0, 319);
  return true;
}

static void touchCb(lv_indev_t*, lv_indev_data_t* d) {
  int32_t x = 0, y = 0;
  bool p;
  if ((int32_t)(simPanaLa - millis()) > 0) {
    p = true; x = simX; y = simY;
  } else {
    p = citesteTouch(x, y);
    if (p) {
      if (atCitiri < 2) atCitiri++;
      if (atCitiri < 2) p = false;                       // prima citire dupa contact e instabila
      else if (atins && (abs(x - atX) > 40 || abs(y - atY) > 40) && !saltSuspect) {
        saltSuspect = true; x = atX; y = atY;            // salt brusc: il accept doar daca se repeta
      } else saltSuspect = false;
    } else {
      atCitiri = 0; saltSuspect = false;
    }
  }
  if (p && !atins) Serial.printf("Atingere x=%d y=%d\n", (int)x, (int)y);
  atins = p;
  if (p) { atX = x; atY = y; }
  d->point.x = atX;
  d->point.y = atY;
  d->state = p ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

static uint32_t tickCb() { return millis(); }

// =====================================================================
//     CALIBRARE TOUCH (5 tinte, facuta direct in orientarea ecranului)
//     Ruleaza singura prima data; o refaci tinand degetul pe ecran la pornire.
// =====================================================================
const uint16_t FUNDAL_CAL = 0x2004, ALB16 = 0xFFFF, GALBEN16 = 0xFFE0, VERDE16 = 0x07E0;
const int CAL_N = 5;
const int16_t CAL_X[CAL_N] = { 30, 210, 210, 30, 120 };
const int16_t CAL_Y[CAL_N] = { 30, 30, 290, 290, 160 };

void textCal(const char* t, int y, const lgfx::IFont* f = &fonts::FreeSans9pt7b, uint16_t c = ALB16) {
  tft.setTextDatum(middle_center);
  tft.setFont(f);
  tft.setTextColor(c, FUNDAL_CAL);
  tft.drawString(t, 120, y);
}

void tinta(int x, int y, uint16_t c) {
  tft.drawCircle(x, y, 14, c);
  tft.drawCircle(x, y, 13, c);
  tft.fillCircle(x, y, 3, c);
  tft.drawFastHLine(x - 22, y, 45, c);
  tft.drawFastVLine(x, y - 22, 45, c);
}

bool calSarita = false;   // doar pentru test: "X" in Serial Monitor sare peste calibrare (fara s-o salveze)

// asteapta o atingere stabila, intoarce media valorilor brute, apoi asteapta ridicarea degetului
void atingereStabila(int32_t& rx, int32_t& ry) {
  int32_t x, y;
  while (true) {
    while (!tft.getTouchRaw(&x, &y)) {
      if (Serial.available() && Serial.read() == 'X') { calSarita = true; return; }
      delay(5);
    }
    delay(80);                                         // lasa contactul sa se aseze
    int32_t sx = 0, sy = 0, n = 0, mnx = 99999, mxx = -1, mny = 99999, mxy = -1;
    for (int k = 0; k < 24; k++) {
      if (!tft.getTouchRaw(&x, &y)) break;
      sx += x; sy += y; n++;
      mnx = min(mnx, x); mxx = max(mxx, x); mny = min(mny, y); mxy = max(mxy, y);
      delay(6);
    }
    if (n >= 16 && mxx - mnx < 90 && mxy - mny < 90) { rx = sx / n; ry = sy / n; break; }
  }
  uint32_t t0 = millis();
  while (millis() - t0 < 150) { if (tft.getTouchRaw(&x, &y)) t0 = millis(); delay(5); }
}

double det3(const double m[3][3]) {
  return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
       - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
       + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

// potrivire prin metoda celor mai mici patrate: tinta = k0*rx + k1*ry + k2
bool potrivire(const int32_t* rx, const int32_t* ry, const int16_t* tinte, float* k) {
  double M[3][3] = {}, v[3] = {};
  for (int i = 0; i < CAL_N; i++) {
    double r[3] = { (double)rx[i], (double)ry[i], 1.0 };
    for (int a = 0; a < 3; a++) {
      v[a] += r[a] * tinte[i];
      for (int b = 0; b < 3; b++) M[a][b] += r[a] * r[b];
    }
  }
  double D = det3(M);
  if (fabs(D) < 1e-6) return false;
  for (int c = 0; c < 3; c++) {
    double T[3][3];
    memcpy(T, M, sizeof(T));
    for (int r = 0; r < 3; r++) T[r][c] = v[r];
    k[c] = (float)(det3(T) / D);
  }
  return true;
}

void calibreazaAcum() {
  Serial.println("Calibrare touch: astept atingerile pe ecran");
  for (int incercare = 1; ; incercare++) {
    int32_t rx[CAL_N], ry[CAL_N];
    for (int i = 0; i < CAL_N; i++) {
      tft.fillScreen(FUNDAL_CAL);
      int ty = (i == CAL_N - 1) ? 70 : 160;            // textul nu sta peste tinta din centru
      textCal("Calibrare touch", ty - 22, &fonts::FreeSansBold9pt7b);
      textCal("Atinge exact centrul tintei", ty + 2);
      char nr[16]; snprintf(nr, sizeof(nr), "%d / %d", i + 1, CAL_N);
      textCal(nr, ty + 26, &fonts::FreeSans9pt7b, GALBEN16);
      tinta(CAL_X[i], CAL_Y[i], GALBEN16);
      atingereStabila(rx[i], ry[i]);
      if (calSarita) { Serial.println("Calibrare sarita (test)"); return; }
      tinta(CAL_X[i], CAL_Y[i], VERDE16);
      Serial.printf("Calibrare %d: tinta (%d,%d) brut (%d,%d)\n", i + 1, CAL_X[i], CAL_Y[i], (int)rx[i], (int)ry[i]);
      delay(250);
    }
    float k[6];
    bool ok = potrivire(rx, ry, CAL_X, k) && potrivire(rx, ry, CAL_Y, k + 3);
    float eroareMax = 999;
    if (ok) {
      eroareMax = 0;
      for (int i = 0; i < CAL_N; i++) {
        float ex = k[0] * rx[i] + k[1] * ry[i] + k[2] - CAL_X[i];
        float ey = k[3] * rx[i] + k[4] * ry[i] + k[5] - CAL_Y[i];
        float e = sqrtf(ex * ex + ey * ey);
        eroareMax = max(eroareMax, e);
        Serial.printf("  tinta %d: eroare %.1f px\n", i + 1, e);
      }
    }
    Serial.printf("Calibrare incercarea %d: eroare maxima %.1f px\n", incercare, eroareMax);
    if (ok && (eroareMax <= 12 || incercare >= 3)) {
      memcpy(calK, k, sizeof(calK));
      memorie.begin("nibiru", false);
      memorie.putBytes("cal5", calK, sizeof(calK));
      memorie.end();
      break;
    }
    tft.fillScreen(FUNDAL_CAL);
    textCal("Mai incercam o data", 150, &fonts::FreeSansBold9pt7b, GALBEN16);
    textCal("Atinge cat mai exact centrul", 176);
    delay(1800);
  }

  // verificare: apare un punct exact unde atingi
  tft.fillScreen(FUNDAL_CAL);
  textCal("Gata! Verificare:", 130, &fonts::FreeSansBold9pt7b, VERDE16);
  textCal("atinge ecranul - punctul", 156);
  textCal("trebuie sa apara sub deget", 178);
  uint32_t ultim = millis();
  while (millis() - ultim < 5000) {
    int32_t x, y;
    if (citesteTouch(x, y)) { tft.fillCircle(x, y, 4, GALBEN16); ultim = millis(); }
    delay(10);
  }
}

bool incarcaCalibrare() {
  memorie.begin("nibiru", true);
  bool ok = memorie.getBytesLength("cal5") == sizeof(calK);
  if (ok) memorie.getBytes("cal5", calK, sizeof(calK));
  memorie.end();
  return ok;
}

void calibrareTouch(bool fortat) {
  if (!fortat && incarcaCalibrare()) {
    Serial.printf("Calibrare incarcata: %.4f %.4f %.1f | %.4f %.4f %.1f\n",
                  calK[0], calK[1], calK[2], calK[3], calK[4], calK[5]);
    return;
  }
  calibreazaAcum();
}

// =====================================================================
//                              IMAGINI
// =====================================================================
lv_image_dsc_t dscHarta, dscFundal, dscBanner, dscIcon30, dscIcon40, dscIcon72, dscBalon[3], dscCos;

void imagine(lv_image_dsc_t& d, const uint8_t* data, uint32_t size, uint16_t w, uint16_t h, bool alfa) {
  memset(&d, 0, sizeof(d));
  d.header.magic  = LV_IMAGE_HEADER_MAGIC;
  d.header.cf     = alfa ? LV_COLOR_FORMAT_RGB565A8 : LV_COLOR_FORMAT_RGB565;
  d.header.w      = w;
  d.header.h      = h;
  d.header.stride = w * 2;
  d.data_size     = size;
  d.data          = data;
}

void incarcaImagini() {
  imagine(dscHarta,  IMG_HARTA,  sizeof(IMG_HARTA),  240, 320, false);
  imagine(dscFundal, IMG_FUNDAL, sizeof(IMG_FUNDAL), 240, 320, false);
  imagine(dscBanner, IMG_BANNER, sizeof(IMG_BANNER), 214, 80, true);
  imagine(dscIcon30, IMG_ICON30, sizeof(IMG_ICON30), 30, 30, true);
  imagine(dscIcon40, IMG_ICON40, sizeof(IMG_ICON40), 40, 40, true);
  imagine(dscIcon72, IMG_ICON72, sizeof(IMG_ICON72), 72, 72, true);
  imagine(dscBalon[BALON_ROZ],      IMG_BALON_ROZ,      sizeof(IMG_BALON_ROZ),      BALON_W, BALON_H, true);
  imagine(dscBalon[BALON_ALBASTRU], IMG_BALON_ALBASTRU, sizeof(IMG_BALON_ALBASTRU), BALON_W, BALON_H, true);
  imagine(dscBalon[BALON_VERDE],    IMG_BALON_VERDE,    sizeof(IMG_BALON_VERDE),    BALON_W, BALON_H, true);
  imagine(dscCos, IMG_COS, sizeof(IMG_COS), BALON_W, BALON_H - COS_Y, true);
}

// =====================================================================
//                       UNELTE PENTRU INTERFATA
// =====================================================================
lv_obj_t* ecranNou() {
  lv_obj_t* s = lv_obj_create(NULL);
  lv_obj_remove_style_all(s);
  lv_obj_set_style_bg_color(s, C(0x1E0A3C), 0);
  lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
  lv_obj_remove_flag(s, LV_OBJ_FLAG_SCROLLABLE);
  return s;
}

lv_obj_t* imagineObj(lv_obj_t* p, const lv_image_dsc_t* d, int x, int y) {
  lv_obj_t* i = lv_image_create(p);
  lv_image_set_src(i, d);
  lv_obj_set_pos(i, x, y);
  return i;
}

lv_obj_t* grup(lv_obj_t* p) {
  lv_obj_t* g = lv_obj_create(p);
  lv_obj_remove_style_all(g);
  lv_obj_set_size(g, 240, 320);
  lv_obj_remove_flag(g, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
  return g;
}

// panou de "sticla": dreptunghi rotunjit semi-transparent cu margine luminoasa
lv_obj_t* panou(lv_obj_t* p, int x, int y, int w, int h, int r, uint32_t bg, lv_opa_t bgOpa,
                uint32_t bord = 0, lv_opa_t bordOpa = 0, int bordLat = 1) {
  lv_obj_t* o = lv_obj_create(p);
  lv_obj_remove_style_all(o);
  lv_obj_set_pos(o, x, y);
  lv_obj_set_size(o, w, h);
  lv_obj_set_style_radius(o, r, 0);
  lv_obj_set_style_bg_color(o, C(bg), 0);
  lv_obj_set_style_bg_opa(o, bgOpa, 0);
  if (bordOpa) {
    lv_obj_set_style_border_width(o, bordLat, 0);
    lv_obj_set_style_border_color(o, C(bord), 0);
    lv_obj_set_style_border_opa(o, bordOpa, 0);
  }
  lv_obj_remove_flag(o, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
  return o;
}

// text pe UN singur rand: daca w > 0, latimea si inaltimea sunt fixe si textul prea lung
// se termina cu "..." (nu mai trece pe randul urmator peste alt text)
lv_obj_t* text(lv_obj_t* p, const char* t, const lv_font_t* f, uint32_t c, int x, int y, int w = 0) {
  lv_obj_t* l = lv_label_create(p);
  lv_obj_set_style_text_font(l, f, 0);
  lv_obj_set_style_text_color(l, C(c), 0);
  if (w) {
    lv_obj_set_size(l, w, lv_font_get_line_height(f));
    lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_DOTS);
  }
  lv_label_set_text(l, t);
  lv_obj_set_pos(l, x, y);
  return l;
}

lv_obj_t* textCentru(lv_obj_t* p, const char* t, const lv_font_t* f, uint32_t c, int y) {
  lv_obj_t* l = lv_label_create(p);
  lv_obj_set_style_text_font(l, f, 0);
  lv_obj_set_style_text_color(l, C(c), 0);
  lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_width(l, 224);
  lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_WRAP);
  lv_label_set_text(l, t);
  lv_obj_set_pos(l, 8, y);
  return l;
}

lv_obj_t* pastila(lv_obj_t* p, const char* t, uint32_t bg, uint32_t fg) {
  lv_obj_t* l = lv_label_create(p);
  lv_label_set_text(l, t);
  lv_obj_set_style_text_font(l, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(l, C(fg), 0);
  lv_obj_set_style_bg_color(l, C(bg), 0);
  lv_obj_set_style_bg_opa(l, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(l, 9, 0);
  lv_obj_set_style_pad_hor(l, 7, 0);
  lv_obj_set_style_pad_ver(l, 2, 0);
  return l;
}

// buton mare, usor de apasat: zona de atingere marita + efect vizibil la apasare
lv_obj_t* buton(lv_obj_t* p, int x, int y, int w, int h, const char* t, bool principal,
                lv_event_cb_t cb, void* ud = nullptr, const lv_font_t* f = &lv_font_montserrat_16) {
  lv_obj_t* b = lv_button_create(p);
  lv_obj_remove_style_all(b);
  lv_obj_set_pos(b, x, y);
  lv_obj_set_size(b, w, h);
  lv_obj_set_style_radius(b, 12, 0);
  lv_obj_set_style_border_width(b, 1, 0);
  lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
  if (principal) {
    lv_obj_set_style_bg_color(b, C(0xD246D7), 0);
    lv_obj_set_style_bg_grad_color(b, C(0x9B3CE6), 0);
    lv_obj_set_style_bg_grad_dir(b, LV_GRAD_DIR_HOR, 0);
    lv_obj_set_style_border_color(b, C(0xFFC3FF), 0);
    lv_obj_set_style_border_opa(b, 210, 0);
    lv_obj_set_style_bg_color(b, C(0x9A2E9E), LV_STATE_PRESSED);
    lv_obj_set_style_bg_grad_color(b, C(0x6E28A8), LV_STATE_PRESSED);
  } else {
    lv_obj_set_style_bg_color(b, C(ALB), 0);
    lv_obj_set_style_bg_opa(b, 38, 0);
    lv_obj_set_style_border_color(b, C(0xD7AFF5), 0);
    lv_obj_set_style_border_opa(b, 150, 0);
    lv_obj_set_style_bg_opa(b, 95, LV_STATE_PRESSED);
  }
  lv_obj_set_style_translate_y(b, 2, LV_STATE_PRESSED);
  lv_obj_set_ext_click_area(b, 8);
  lv_obj_remove_flag(b, LV_OBJ_FLAG_SCROLL_ON_FOCUS);
  lv_obj_t* l = lv_label_create(b);
  lv_label_set_text(l, t);
  lv_obj_set_style_text_font(l, f, 0);
  lv_obj_set_style_text_color(l, C(ALB), 0);
  lv_obj_center(l);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
  return b;
}

typedef void (*FunctieAnim)(void*, int32_t);
void anim(void* var, FunctieAnim cb, int32_t de, int32_t la, uint32_t durata,
          lv_anim_path_cb_t cale = lv_anim_path_linear, uint32_t intarziere = 0,
          bool repeta = false, bool invers = false, bool aplicaDinStart = true) {
  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, var);
  lv_anim_set_exec_cb(&a, cb);
  lv_anim_set_values(&a, de, la);
  lv_anim_set_duration(&a, durata);
  lv_anim_set_path_cb(&a, cale);
  lv_anim_set_delay(&a, intarziere);
  lv_anim_set_early_apply(&a, aplicaDinStart);
  if (repeta) lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);
  if (invers) lv_anim_set_reverse_duration(&a, durata);
  lv_anim_start(&a);
}

static void animX(void* o, int32_t v)       { lv_obj_set_x((lv_obj_t*)o, v); }
static void animY(void* o, int32_t v)       { lv_obj_set_y((lv_obj_t*)o, v); }
static void animTranslY(void* o, int32_t v) { lv_obj_set_style_translate_y((lv_obj_t*)o, v, 0); }
static void animScala(void* o, int32_t v)   { lv_image_set_scale((lv_obj_t*)o, v); }

// ---------- mesaj scurt (toast) ----------
lv_obj_t* toast = nullptr;
static void toastGata(lv_timer_t*) { if (toast) { lv_obj_delete(toast); toast = nullptr; } }

void arataToast(const char* t) {
  if (toast) lv_obj_delete(toast);
  toast = lv_label_create(lv_layer_top());
  lv_label_set_text(toast, t);
  lv_obj_set_style_text_font(toast, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_color(toast, C(ALB), 0);
  lv_obj_set_style_bg_color(toast, C(0x1E0A32), 0);
  lv_obj_set_style_bg_opa(toast, 235, 0);
  lv_obj_set_style_border_color(toast, C(BORDURA), 0);
  lv_obj_set_style_border_width(toast, 1, 0);
  lv_obj_set_style_radius(toast, 14, 0);
  lv_obj_set_style_pad_hor(toast, 14, 0);
  lv_obj_set_style_pad_ver(toast, 8, 0);
  lv_obj_align(toast, LV_ALIGN_BOTTOM_MID, 0, -70);
  lv_timer_t* tm = lv_timer_create(toastGata, 2500, nullptr);
  lv_timer_set_repeat_count(tm, 1);
}

// =====================================================================
//                         STAREA APLICATIEI
// =====================================================================
bool     inAplicatie   = false;   // am trecut de ecranul de bun venit
uint8_t  posSponsor    = 0;       // al catelea sponsor urmeaza
uint8_t  posAltul      = 0;       // al catelea artist / influencer urmeaza
uint8_t  afisate       = 0;
bool     randSponsor   = true;    // urmeaza un sponsor (pe tot ecranul)
uint32_t urmatorMs     = 0;
bool     demoOprit     = false;
uint32_t startAfisatMs = 0;

char  telText[128] = "";
Anunt anuntTelefon = { TELEFON, "Mesaj de pe telefon", "Mesaj nou primit", telText,
                       "MESAJ PRIMIT", telText, "Telefonul tau", "Chiar acum", "Chiar acum", -1, -1 };

// ecrane
lv_obj_t *scrStart, *scrHarta, *scrDetalii;
void intraInAplicatie();
void arataDetalii(const Anunt* a, bool live);
void arataNotif(const Anunt* a, int idx);
void trimiteTelefon(const String& s);

// =====================================================================
//                     BLUETOOTH LOW ENERGY (optional)
// =====================================================================
BLEStream bleSerial;
bool   bleActiv = false, bleEsuat = false, bleConectat = false;
String numeBLE;
// ORBIT v1: bounded, newline-delimited RX. Legacy text still accepts idle framing.
static char bufTelefon[121];
static size_t bleRxLen = 0;
static bool bleRxDiscard = false;
static uint32_t ultimCaracterMs = 0;
extern bool sosActiv;
static bool orbitCommand(const char* line, bool viaBLE);
static void orbitReply(const char* line, bool viaBLE);
static int orbitX = 115, orbitY = 261; // DEMO: embedded map pixels (0..239, 0..319)
static lv_obj_t* orbitMarker = nullptr;
static lv_obj_t *navLine = nullptr, *navButton = nullptr, *navStatus = nullptr, *navMenu = nullptr;
static OrbitNav::Route navRoute;
static int navDestination = -1, navStart = -1;
static lv_point_precise_t navPoints[OrbitNav::N + 1];
static void orbitUpdateMarker();
static void navReport(bool viaBLE);
static void navUpdate();
static void navForeground();
static void navCloseMenu();

lv_obj_t *btnBT, *lblBT, *btnSOS;                                // butoanele de pe harta
void pornesteSOS();
lv_obj_t *grupBunVenit, *grupBT, *lblAuto, *btBulina, *btSimbol, *btInel[2], *lblBTStare, *lblBTNume, *lblBTContinua;
int ultimAuto = -1;

void actualizeazaButonBT() {
  uint32_t c = bleConectat ? VERDE_BT : (bleEsuat ? 0x6A5A80 : ALBASTRU_BT);
  lv_obj_set_style_bg_color(btnBT, C(c), 0);
  lv_label_set_text(lblBT, bleConectat ? LV_SYMBOL_OK : LV_SYMBOL_BLUETOOTH);
}

void actualizeazaPanouBT() {
  lv_label_set_text_fmt(lblBTNume, "Cauta pe telefon: %s", numeBLE.length() ? numeBLE.c_str() : "NIBIRU");
  bool inele = false;
  if (bleEsuat) {
    lv_label_set_text(lblBTStare, "Bluetooth indisponibil");
    lv_obj_set_style_text_color(lblBTStare, C(0xFF7A8A), 0);
    lv_obj_set_style_bg_color(btBulina, C(0x6A5A80), 0);
    lv_label_set_text(btSimbol, LV_SYMBOL_BLUETOOTH);
  } else if (bleConectat) {
    lv_label_set_text(lblBTStare, "Conectat!");
    lv_obj_set_style_text_color(lblBTStare, C(0x6CF0A0), 0);
    lv_obj_set_style_bg_color(btBulina, C(0x28B464), 0);
    lv_label_set_text(btSimbol, LV_SYMBOL_OK);
  } else {
    lv_label_set_text(lblBTStare, "Se asteapta telefonul...");
    lv_obj_set_style_text_color(lblBTStare, C(ALB), 0);
    lv_obj_set_style_bg_color(btBulina, C(ALBASTRU_BT), 0);
    lv_label_set_text(btSimbol, LV_SYMBOL_BLUETOOTH);
    inele = true;
  }
  for (auto* r : btInel) {
    if (inele) lv_obj_remove_flag(r, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(r, LV_OBJ_FLAG_HIDDEN);
  }
  lv_label_set_text(lblBTContinua, inAplicatie ? "Inapoi la harta" : "Continua fara telefon");
}

void pornesteBLE() {
  if (bleActiv) return;
  uint64_t mac = ESP.getEfuseMac();
  char n[20];
  snprintf(n, sizeof(n), "NIBIRU-%02X%02X", (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));
  numeBLE = n;
  BTStatus s = bleSerial.begin(numeBLE);
  bleActiv = (bool)s;
  bleEsuat = !bleActiv;
  Serial.printf("BLE %s: %s\n", numeBLE.c_str(), bleActiv ? "pornit" : "eroare");
  actualizeazaButonBT();
  actualizeazaPanouBT();
}

void trimiteTelefon(const String& s) { if (bleConectat) bleSerial.println(s); }

static void dupaConectare(lv_timer_t*) {
  if (!bleConectat || sosActiv) return;
  trimiteTelefon("Bun venit la NIBIRU 2026! Aici primesti anunturile. Scrie 'ajutor' pentru comenzi.");
  if (lv_screen_active() == scrStart && !lv_obj_has_flag(grupBT, LV_OBJ_FLAG_HIDDEN)) {
    if (!inAplicatie) intraInAplicatie();
    else lv_screen_load_anim(scrHarta, LV_SCREEN_LOAD_ANIM_MOVE_RIGHT, 260, 0, false);
  }
}

void comandaTelefon(String s) {
  s.trim();
  if (!s.length()) return;
  String m = s; m.toLowerCase();
  if (sosActiv && m != "ajutor" && m != "help" && m != "?") {
    trimiteTelefon("ORBIT|ERR|SOS_ACTIVE");
    return;
  }
  if (m == "urmator" || m == "next") {
    urmatorMs = millis(); demoOprit = false;
    trimiteTelefon("OK, vine urmatorul anunt.");
  } else if (m == "ajutor" || m == "help" || m == "?") {
    trimiteTelefon("Comenzi: 'urmator' = anuntul urmator. Orice alt text apare ca notificare pe ecran.");
  } else {
    strncpy(telText, s.c_str(), sizeof(telText) - 1);
    telText[sizeof(telText) - 1] = 0;
    arataNotif(&anuntTelefon, -1);
    trimiteTelefon("Mesaj afisat pe ecran.");
  }
}

void bleLoop() {
  if (!bleActiv) return;
  bool c = bleSerial.isConnected();
  if (c != bleConectat) {
    bleConectat = c;
    bleRxLen = 0;
    bleRxDiscard = false;
    actualizeazaButonBT();
    actualizeazaPanouBT();
    if (c) {
      if (!sosActiv) {
        arataToast(LV_SYMBOL_BLUETOOTH "  Telefon conectat");
        lv_timer_t* t = lv_timer_create(dupaConectare, 1500, nullptr);
        lv_timer_set_repeat_count(t, 1);
      }
    } else {
      if (!sosActiv) arataToast("Telefon deconectat");
    }
  }
  if (!c) return;
  // Max 64 received bytes per application iteration.
  for (unsigned budget = 64; budget && bleSerial.available(); --budget) {
    int ch = bleSerial.read();
    if (ch < 0) break;
    ultimCaracterMs = millis();
    if (ch == '\n' || ch == '\r') {
      if (!bleRxDiscard && bleRxLen) {
        bufTelefon[bleRxLen] = 0;
        if (!orbitCommand(bufTelefon, true)) comandaTelefon(String(bufTelefon));
      }
      bleRxLen = 0;
      bleRxDiscard = false;
    } else if (!bleRxDiscard) {
      if (ch == 0 || bleRxLen >= sizeof(bufTelefon) - 1) {
        bleRxDiscard = true;
        bleRxLen = 0;
        orbitReply("ORBIT|ERR|FRAME", true);
      } else bufTelefon[bleRxLen++] = (char)ch;
    }
  }
  // Compatibility with old nRF Connect text commands, never execute a partial ORBIT frame.
  if (!bleRxDiscard && bleRxLen && !bleSerial.available() && millis() - ultimCaracterMs > 200) {
    bufTelefon[bleRxLen] = 0;
    // Partial prefixes (O, OR, ... ORBIT|) are also reserved until newline.
    const size_t prefixLen = bleRxLen < 6 ? bleRxLen : 6;
    if (strncmp(bufTelefon, "ORBIT|", prefixLen) != 0) {
      comandaTelefon(String(bufTelefon));
      bleRxLen = 0;
    }
  }
}

// =====================================================================
//                    ECRANUL DE BUN VENIT / CONECTARE
// =====================================================================
static void animInelBT(void* o, int32_t v) {        // v: 76 -> 150
  lv_obj_t* r = (lv_obj_t*)o;
  lv_obj_set_size(r, v, v);
  lv_obj_set_pos(r, 120 - v / 2, 118 - v / 2);
  lv_obj_set_style_border_opa(r, (150 - v) * 220 / 74, 0);
}

void arataPanouBT() {
  lv_obj_add_flag(grupBunVenit, LV_OBJ_FLAG_HIDDEN);
  lv_obj_remove_flag(grupBT, LV_OBJ_FLAG_HIDDEN);
  actualizeazaPanouBT();
}

static void onConecteaza(lv_event_t*) { pornesteBLE(); arataPanouBT(); }
static void onMaiTarziu(lv_event_t*)  { intraInAplicatie(); }
static void onContinua(lv_event_t*) {
  if (!inAplicatie) intraInAplicatie();
  else lv_screen_load_anim(scrHarta, LV_SCREEN_LOAD_ANIM_MOVE_RIGHT, 260, 0, false);
}

void construiesteStart() {
  scrStart = ecranNou();
  imagineObj(scrStart, &dscFundal, 0, 0);

  // --- bun venit ---
  grupBunVenit = grup(scrStart);
  imagineObj(grupBunVenit, &dscIcon72, 84, 16);
  textCentru(grupBunVenit, "Bun venit la", &lv_font_montserrat_16, LILA, 94);
  textCentru(grupBunVenit, "NIBIRU 2026!", &lv_font_montserrat_24, ALB, 114);
  textCentru(grupBunVenit, "Conecteaza telefonul prin Bluetooth ca sa primesti anunturile si pe telefon. Este optional.",
             &lv_font_montserrat_14, TEXT, 148);
  buton(grupBunVenit, 12, 222, 216, 44, LV_SYMBOL_BLUETOOTH "  CONECTEAZA", true, onConecteaza);
  lv_obj_t* b2 = buton(grupBunVenit, 12, 274, 216, 38, "Mai tarziu", false, onMaiTarziu, nullptr, &lv_font_montserrat_14);
  lblAuto = lv_obj_get_child(b2, 0);

  // --- conectare Bluetooth ---
  grupBT = grup(scrStart);
  lv_obj_add_flag(grupBT, LV_OBJ_FLAG_HIDDEN);
  textCentru(grupBT, "Conectare telefon", &lv_font_montserrat_20, ALB, 22);
  for (int k = 0; k < 2; k++) {
    btInel[k] = panou(grupBT, 82, 80, 76, 76, LV_RADIUS_CIRCLE, ALBASTRU_BT, LV_OPA_TRANSP, 0x5AA0FF, LV_OPA_COVER, 2);
    anim(btInel[k], animInelBT, 76, 150, 1800, lv_anim_path_ease_out, k * 900, true);
  }
  btBulina = panou(grupBT, 82, 80, 76, 76, LV_RADIUS_CIRCLE, ALBASTRU_BT, LV_OPA_COVER, ALB, LV_OPA_60, 2);
  btSimbol = lv_label_create(btBulina);
  lv_obj_set_style_text_font(btSimbol, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(btSimbol, C(ALB), 0);
  lv_label_set_text(btSimbol, LV_SYMBOL_BLUETOOTH);
  lv_obj_center(btSimbol);
  lblBTStare = textCentru(grupBT, "", &lv_font_montserrat_16, ALB, 176);
  lblBTNume  = textCentru(grupBT, "", &lv_font_montserrat_14, LILA, 198);
  textCentru(grupBT, "Deschide nRF Connect sau LightBlue pe telefon si apasa CONNECT la acest nume.",
             &lv_font_montserrat_12, LILA_INCH, 222);
  lv_obj_t* bc = buton(grupBT, 12, 274, 216, 40, "", false, onContinua);
  lblBTContinua = lv_obj_get_child(bc, 0);
}

// =====================================================================
//                               HARTA
// =====================================================================
static void onBTHarta(lv_event_t*) {
  Serial.println("Buton Bluetooth apasat");
  pornesteBLE();
  arataPanouBT();
  lv_screen_load_anim(scrStart, LV_SCREEN_LOAD_ANIM_MOVE_LEFT, 260, 0, false);
}

static void onSOSHarta(lv_event_t*) {
  Serial.println("Buton SOS apasat");
  pornesteSOS();
}

// NAVIGATE v0.2: one line object, one position marker, on-demand menu.
static void navForeground() {
  if (orbitMarker) lv_obj_move_foreground(orbitMarker);
  if (navStatus) lv_obj_move_foreground(navStatus);
  if (navButton) lv_obj_move_foreground(navButton);
  if (btnBT) lv_obj_move_foreground(btnBT);
  if (btnSOS) lv_obj_move_foreground(btnSOS);
  if (navMenu) lv_obj_move_foreground(navMenu);
  if (btnSOS) lv_obj_move_foreground(btnSOS); // keep SOS reachable even while choosing a destination
}
static void orbitUpdateMarker() {
  if (!orbitMarker) return;
  lv_obj_set_pos(orbitMarker, constrain(orbitX - 9, 0, 222), constrain(orbitY - 9, 0, 302));
  navForeground();
}
static void navUpdate() {
  if (!navLine || !navStatus) return;
  if (navDestination < 0) {
    navStart = -1; navRoute.count = 0;
    lv_obj_add_flag(navLine, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(navStatus, "POZITIE DEMO");
    return;
  }
  const uint8_t start = OrbitNav::nearest(orbitX, orbitY);
  if (navStart != start) {
    navStart = start;
    OrbitNav::shortest(start, OrbitNav::destinations[navDestination].node, navRoute);
  }
  if (!navRoute.count) {
    lv_obj_add_flag(navLine, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(navStatus, "DEMO: fara traseu");
    return;
  }
  navPoints[0].x = orbitX; navPoints[0].y = orbitY;
  for (uint8_t i=0; i<navRoute.count; ++i) {
    const auto& p = OrbitNav::nodes[navRoute.ids[i]];
    navPoints[i+1].x = p.x; navPoints[i+1].y = p.y;
  }
  lv_line_set_points(navLine, navPoints, navRoute.count+1);
  lv_obj_remove_flag(navLine, LV_OBJ_FLAG_HIDDEN);
  lv_obj_invalidate(navLine);
  lv_label_set_text_fmt(navStatus, "DEMO: %s", OrbitNav::destinations[navDestination].name);
  navForeground();
}
static void navReport(bool viaBLE) {
  if (navDestination < 0) { orbitReply("ORBIT|NAV|STOP", viaBLE); return; }
  if (!navRoute.count) { orbitReply("ORBIT|NAV|NO_PATH", viaBLE); return; }
  char line[120];
  const unsigned length = navRoute.length + OrbitNav::offsetLength(orbitX, orbitY, navRoute.ids[0]);
  int n = snprintf(line, sizeof(line), "ORBIT|NAV|%d|%u|", navDestination, length);
  for (uint8_t i=0; i<navRoute.count && n>0 && (size_t)n<sizeof(line); ++i) {
    n += snprintf(line+n, sizeof(line)-n, "%s%u", i?",":"", (unsigned)navRoute.ids[i]);
  }
  if (n>0 && (size_t)n<sizeof(line)) orbitReply(line, viaBLE);
}
static void navCloseMenu() {
  if (navMenu) { lv_obj_add_flag(navMenu, LV_OBJ_FLAG_HIDDEN); lv_obj_delete_async(navMenu); navMenu = nullptr; }
}
static void navSetDestination(int id, bool viaBLE) {
  if (sosActiv) { orbitReply("ORBIT|ERR|SOS_ACTIVE", viaBLE); return; }
  navDestination = id; navStart = -1;
  navCloseMenu(); navUpdate(); navReport(viaBLE);
}
static void navChoose(lv_event_t* e) {
  navSetDestination((int)(intptr_t)lv_event_get_user_data(e), bleConectat);
}
static void navToggleMenu(lv_event_t*) {
  if (sosActiv) return;
  if (navMenu) { navCloseMenu(); return; }
  navMenu = panou(scrHarta, 5, 37, 171, 253, 12, 0x141414, LV_OPA_COVER, 0xFFA0D1, LV_OPA_COVER, 2);
  lv_obj_add_flag(navMenu, LV_OBJ_FLAG_CLICKABLE);
  for (size_t i=0; i<OrbitNav::D; ++i) {
    lv_obj_t* choice = buton(navMenu, 5, 4+(int)i*27, 159, 25, OrbitNav::destinations[i].name, false, navChoose, (void*)(intptr_t)i, &lv_font_montserrat_12);
    lv_obj_set_ext_click_area(choice, 0);
  }
  lv_obj_t* stop = buton(navMenu, 5, 220, 159, 28, "Opreste traseul", true, navChoose, (void*)(intptr_t)-1, &lv_font_montserrat_12);
  lv_obj_set_ext_click_area(stop, 0);
  navForeground();
}

void construiesteHarta() {
  scrHarta = ecranNou();
  imagineObj(scrHarta, &dscHarta, 0, 0);
  navLine = lv_line_create(scrHarta);
  lv_obj_remove_style_all(navLine);
  lv_obj_set_pos(navLine, 0, 0);
  lv_obj_set_size(navLine, 240, 320);
  lv_obj_set_style_line_width(navLine, 4, 0);
  lv_obj_set_style_line_color(navLine, C(0x005B85), 0);
  lv_obj_set_style_line_opa(navLine, LV_OPA_COVER, 0);
  lv_obj_set_style_line_rounded(navLine, true, 0);
  lv_obj_remove_flag(navLine, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
  lv_obj_add_flag(navLine, LV_OBJ_FLAG_HIDDEN);
  orbitMarker = panou(scrHarta, orbitX - 9, orbitY - 9, 18, 18,
                      LV_RADIUS_CIRCLE, 0xFF369D, LV_OPA_COVER, 0x141414, LV_OPA_COVER, 2);
  lv_obj_t* center = panou(orbitMarker, 4, 4, 10, 10, LV_RADIUS_CIRCLE, ALB, LV_OPA_COVER);
  lv_obj_center(center);
  navStatus = pastila(scrHarta, "POZITIE DEMO", 0x141414, ALB);
  lv_obj_set_pos(navStatus, 4, 4);
  lv_obj_set_width(navStatus, 153);
  lv_label_set_long_mode(navStatus, LV_LABEL_LONG_MODE_DOTS);
  navButton = buton(scrHarta, 164, 3, 73, 30, "TRASEU", true, navToggleMenu, nullptr, &lv_font_montserrat_12);

  // legenda culorilor
  lv_obj_t* leg = lv_obj_create(scrHarta);
  lv_obj_remove_style_all(leg);
  lv_obj_set_pos(leg, 4, 296);
  lv_obj_set_size(leg, LV_SIZE_CONTENT, 20);
  lv_obj_set_style_bg_color(leg, C(0x1E0A32), 0);
  lv_obj_set_style_bg_opa(leg, 200, 0);
  lv_obj_set_style_radius(leg, 10, 0);
  lv_obj_set_style_pad_hor(leg, 7, 0);
  lv_obj_set_style_pad_column(leg, 4, 0);
  lv_obj_set_flex_flow(leg, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(leg, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_remove_flag(leg, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
  const char* nume[3] = { "Sponsor", "Artist", "Influencer" };
  for (int t = 0; t < 3; t++) {
    lv_obj_t* p = panou(leg, 0, 0, 9, 9, LV_RADIUS_CIRCLE, STILURI[t].culoare, LV_OPA_COVER, ALB, LV_OPA_COVER, 1);
    if (t) lv_obj_set_style_margin_left(p, 4, 0);
    text(leg, nume[t], &lv_font_montserrat_12, ALB, 0, 0);
  }

  // butonul Bluetooth (mereu disponibil)
  btnBT = lv_button_create(scrHarta);
  lv_obj_remove_style_all(btnBT);
  lv_obj_set_pos(btnBT, 182, 232);
  lv_obj_set_size(btnBT, 54, 54);
  lv_obj_set_style_radius(btnBT, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_opa(btnBT, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(btnBT, 3, 0);
  lv_obj_set_style_border_color(btnBT, C(ALB), 0);
  lv_obj_set_style_border_opa(btnBT, 230, 0);
  lv_obj_set_style_bg_color(btnBT, C(0x1A3A9A), LV_STATE_PRESSED);
  lv_obj_set_style_translate_y(btnBT, 2, LV_STATE_PRESSED);
  lv_obj_set_ext_click_area(btnBT, 12);
  lblBT = lv_label_create(btnBT);
  lv_obj_set_style_text_font(lblBT, &lv_font_montserrat_24, 0);
  lv_obj_set_style_text_color(lblBT, C(ALB), 0);
  lv_label_set_text(lblBT, LV_SYMBOL_BLUETOOTH);
  lv_obj_center(lblBT);
  lv_obj_add_event_cb(btnBT, onBTHarta, LV_EVENT_CLICKED, nullptr);
  actualizeazaButonBT();

  // butonul SOS (deasupra celui de Bluetooth)
  btnSOS = lv_button_create(scrHarta);
  lv_obj_remove_style_all(btnSOS);
  lv_obj_set_pos(btnSOS, 182, 160);
  lv_obj_set_size(btnSOS, 54, 54);
  lv_obj_set_style_radius(btnSOS, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(btnSOS, C(0xE0182D), 0);
  lv_obj_set_style_bg_opa(btnSOS, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(btnSOS, 3, 0);
  lv_obj_set_style_border_color(btnSOS, C(ALB), 0);
  lv_obj_set_style_bg_color(btnSOS, C(0x9A0F1F), LV_STATE_PRESSED);
  lv_obj_set_style_translate_y(btnSOS, 2, LV_STATE_PRESSED);
  lv_obj_set_ext_click_area(btnSOS, 4);
  lv_obj_t* l = lv_label_create(btnSOS);
  lv_label_set_text(l, "SOS");
  lv_obj_set_style_text_font(l, &lv_font_montserrat_16, 0);
  lv_obj_set_style_text_color(l, C(ALB), 0);
  lv_obj_center(l);
  lv_obj_add_event_cb(btnSOS, onSOSHarta, LV_EVENT_CLICKED, nullptr);
  navForeground();
}

// =====================================================================
//                               BALOANE
// =====================================================================
BalonUI baloane[NR_ANUNTURI] = {};

static void animInel(void* o, int32_t v) {           // cerc care pulseaza la locatie
  lv_obj_t* r = (lv_obj_t*)o;
  intptr_t c = (intptr_t)lv_obj_get_user_data(r);
  int cx = c >> 16, cy = c & 0xFFFF, s = 8 + v * 22 / 1000;
  lv_obj_set_size(r, s, s);
  lv_obj_set_pos(r, cx - s / 2, cy - s / 2);
  lv_obj_set_style_border_opa(r, 255 - v * 255 / 1000, 0);
}

void stergeObj(lv_obj_t*& o, bool async) {
  if (!o) return;
  if (async) lv_obj_delete_async(o); else lv_obj_delete(o);
  o = nullptr;
}

void stergeDecor(BalonUI& b) {
  stergeObj(b.linie, false); stergeObj(b.inel, false); stergeObj(b.punct, false);
}

void stergeBalon(int i, bool async = false) {
  BalonUI& b = baloane[i];
  stergeDecor(b);
  stergeObj(b.img, async);
}

static void onBalonApasat(lv_event_t* e) {
  int i = (intptr_t)lv_event_get_user_data(e);
  if (baloane[i].sparge || !baloane[i].img) return;
  lv_image_set_scale(baloane[i].img, lv_event_get_code(e) == LV_EVENT_PRESSED ? 300 : 256);
}
static void onBalon(lv_event_t* e);

void creeazaBalon(int i) {
  const Anunt& a = ANUNTURI[i];
  const StilTip& st = STILURI[a.tip];
  if (st.balon == FARA_BALON) return;
  stergeBalon(i);
  BalonUI& b = baloane[i];
  int cx = constrain(a.x, BALON_W / 2 + 2, 238 - BALON_W / 2);
  b.x = cx - BALON_W / 2;
  b.y = max(0, a.y - 10 - BALON_H);
  b.sparge = false;
  b.aparutMs = millis();

  // linie punctata de la cos la locatie
  b.puncte[0].x = cx;   b.puncte[0].y = b.y + BALON_H - 1;
  b.puncte[1].x = a.x;  b.puncte[1].y = a.y - 4;
  b.linie = lv_line_create(scrHarta);
  lv_line_set_points(b.linie, b.puncte, 2);
  lv_obj_set_style_line_width(b.linie, 2, 0);
  lv_obj_set_style_line_color(b.linie, C(ALB), 0);
  lv_obj_set_style_line_opa(b.linie, 220, 0);
  lv_obj_set_style_line_dash_width(b.linie, 2, 0);
  lv_obj_set_style_line_dash_gap(b.linie, 2, 0);

  // locatia: cerc care pulseaza + punct colorat
  b.inel = panou(scrHarta, a.x - 4, a.y - 4, 8, 8, LV_RADIUS_CIRCLE, st.culoare, LV_OPA_TRANSP, st.culoare, LV_OPA_COVER, 2);
  lv_obj_set_user_data(b.inel, (void*)(intptr_t)((a.x << 16) | a.y));
  anim(b.inel, animInel, 0, 1000, 1300, lv_anim_path_ease_out, 0, true);
  b.punct = panou(scrHarta, a.x - 5, a.y - 5, 10, 10, LV_RADIUS_CIRCLE, st.culoare, LV_OPA_COVER, ALB, LV_OPA_COVER, 2);

  // balonul (zona de atingere mai mare decat desenul)
  b.img = imagineObj(scrHarta, &dscBalon[st.balon], b.x, b.y);
  lv_image_set_pivot(b.img, BALON_W / 2, BALON_H * 85 / 100);
  lv_obj_add_flag(b.img, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_set_ext_click_area(b.img, 12);
  lv_obj_add_event_cb(b.img, onBalon, LV_EVENT_CLICKED, (void*)(intptr_t)i);
  lv_obj_add_event_cb(b.img, onBalonApasat, LV_EVENT_PRESSED, (void*)(intptr_t)i);
  lv_obj_add_event_cb(b.img, onBalonApasat, LV_EVENT_RELEASED, (void*)(intptr_t)i);
  lv_obj_add_event_cb(b.img, onBalonApasat, LV_EVENT_PRESS_LOST, (void*)(intptr_t)i);
  anim(b.img, animScala, 30, 256, 600, lv_anim_path_overshoot);                        // se umfla
  anim(b.img, animTranslY, -3, 3, 1300, lv_anim_path_ease_in_out, 0, true, true);      // pluteste

  navForeground();
  trimiteTelefon(String("A inceput: ") + a.titluNotif + " (" + a.unde + ")");
}

// ---------- spargere ----------
static void animBucata(lv_anim_t* a, int32_t v) {
  Bucata* b = (Bucata*)lv_anim_get_user_data(a);
  float f = v * 30 / 1000.0f;                       // ~30 "cadre"
  switch (b->tip) {
    case 0:
      lv_obj_set_pos(b->o, (int32_t)(b->x0 + b->vx * f * (1 - f / 90)), (int32_t)(b->y0 + b->vy * f + 0.12f * f * f));
      lv_obj_set_style_bg_opa(b->o, v < 650 ? 255 : (1000 - v) * 255 / 350, 0);
      break;
    case 1:
      lv_obj_set_pos(b->o, (int32_t)b->x0, (int32_t)(b->y0 - 3 * f + 0.25f * f * f));
      lv_image_set_rotation(b->o, (int32_t)(f * 45));
      lv_obj_set_style_image_opa(b->o, v < 700 ? 255 : (1000 - v) * 255 / 300, 0);
      break;
    case 2:
      lv_obj_set_style_translate_y(b->o, -v * 20 / 1000, 0);
      lv_obj_set_style_text_opa(b->o, v < 550 ? 255 : (1000 - v) * 255 / 450, 0);
      break;
    case 3: {
      int s = 14 + v * 76 / 1000;
      lv_obj_set_size(b->o, s, s);
      lv_obj_set_pos(b->o, (int32_t)b->x0 - s / 2, (int32_t)b->y0 - s / 2);
      lv_obj_set_style_bg_opa(b->o, 230 - v * 230 / 1000, 0);
      break;
    }
  }
}

static void gataBucata(lv_anim_t* a) {
  Bucata* b = (Bucata*)lv_anim_get_user_data(a);
  lv_obj_delete_async(b->o);
  delete b;
}

void animBucataStart(lv_obj_t* o, float x0, float y0, float vx, float vy, uint8_t tip, uint32_t durata, lv_anim_path_cb_t cale) {
  Bucata* b = new Bucata{ o, x0, y0, vx, vy, tip };
  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, o);
  lv_anim_set_custom_exec_cb(&a, animBucata);
  lv_anim_set_user_data(&a, b);
  lv_anim_set_values(&a, 0, 1000);
  lv_anim_set_duration(&a, durata);
  lv_anim_set_path_cb(&a, cale);
  lv_anim_set_completed_cb(&a, gataBucata);
  lv_anim_start(&a);
}

static void finalSpargere(lv_timer_t* t) {
  int i = (intptr_t)lv_timer_get_user_data(t);
  stergeBalon(i);
  arataDetalii(&ANUNTURI[i], true);
}

void explozie(int i) {
  BalonUI& b = baloane[i];
  const StilTip& st = STILURI[ANUNTURI[i].tip];
  int dy = lv_obj_get_style_translate_y(b.img, LV_PART_MAIN);
  int cx = b.x + BALON_W / 2, cy = b.y + BALON_H * 2 / 5 + dy;
  lv_obj_add_flag(b.img, LV_OBJ_FLAG_HIDDEN);

  // blitz
  lv_obj_t* f = panou(scrHarta, cx - 7, cy - 7, 14, 14, LV_RADIUS_CIRCLE, ALB, LV_OPA_COVER);
  animBucataStart(f, cx, cy, 0, 0, 3, 300, lv_anim_path_ease_out);

  // bucati de balon + confetti
  const uint32_t confetti[] = { 0xFFD600, 0x00DCFF, 0xFFFFFF, 0xFF4FA0, 0x8CFF78 };
  for (int k = 0; k < 20; k++) {
    float ung = random(0, 628) / 100.0f, r = random(0, 14), v = random(16, 42) / 10.0f;
    bool conf = k % 3 == 0;
    int s = random(2, 6);
    uint32_t c = conf ? confetti[k % 5] : (k % 2 ? st.culoare : 0xFFFFFF & (st.culoare | 0x404040));
    lv_obj_t* o = panou(scrHarta, cx, cy, s + 1, conf ? 2 : s, conf ? 1 : LV_RADIUS_CIRCLE, c, LV_OPA_COVER);
    animBucataStart(o, cx + cosf(ung) * r, cy + sinf(ung) * r, cosf(ung) * v, sinf(ung) * v - 1.2f, 0, 850, lv_anim_path_linear);
  }

  // cosul cade
  lv_obj_t* cos = imagineObj(scrHarta, &dscCos, b.x, b.y + COS_Y + dy);
  lv_image_set_pivot(cos, BALON_W / 2, (BALON_H - COS_Y) / 2);
  animBucataStart(cos, b.x, b.y + COS_Y + dy, 0, 0, 1, 800, lv_anim_path_linear);

  // "POP!"
  for (int k = 0; k < 2; k++) {
    lv_obj_t* l = lv_label_create(scrHarta);
    lv_label_set_text(l, "POP!");
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(l, C(k ? 0xFFD600 : 0x5C1E8C), 0);
    lv_obj_update_layout(l);
    lv_obj_set_pos(l, cx - lv_obj_get_width(l) / 2 + (k ? 0 : 2), cy - 12 + (k ? 0 : 2));
    animBucataStart(l, 0, 0, 0, 0, 2, 700, lv_anim_path_ease_out);
  }

  lv_timer_t* t = lv_timer_create(finalSpargere, 900, (void*)(intptr_t)i);
  lv_timer_set_repeat_count(t, 1);
}

static void animUmflare(void* o, int32_t v) {         // se umfla prea tare si tremura
  lv_image_set_scale((lv_obj_t*)o, 256 + v * 90 / 1000);
  lv_image_set_rotation((lv_obj_t*)o, (int32_t)(sinf(v * 0.06f) * 40));
}
static void umflareGata(lv_anim_t* a) { explozie((intptr_t)lv_anim_get_user_data(a)); }

void spargeBalon(int i) {
  BalonUI& b = baloane[i];
  if (!b.img || b.sparge) return;
  b.sparge = true;
  lv_anim_delete(b.img, nullptr);
  lv_obj_remove_flag(b.img, LV_OBJ_FLAG_CLICKABLE);
  lv_image_set_pivot(b.img, BALON_W / 2, BALON_H * 2 / 5);
  lv_image_set_scale(b.img, 256);
  stergeDecor(b);
  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, b.img);
  lv_anim_set_exec_cb(&a, animUmflare);
  lv_anim_set_values(&a, 0, 1000);
  lv_anim_set_duration(&a, 260);
  lv_anim_set_user_data(&a, (void*)(intptr_t)i);
  lv_anim_set_completed_cb(&a, umflareGata);
  lv_anim_start(&a);
  trimiteTelefon(String("Ai deschis: ") + ANUNTURI[i].titluNotif);
}

static void onBalon(lv_event_t* e) { spargeBalon((intptr_t)lv_event_get_user_data(e)); }

// ---------- balonul neatins zboara (doar daca BALON_TIMP_SEC > 0) ----------
static void animZbor(void* o, int32_t v) {
  lv_obj_set_style_translate_y((lv_obj_t*)o, -v * 340 / 1000, 0);
  lv_image_set_scale((lv_obj_t*)o, 256 - v * 90 / 1000);
}
static void zborGata(lv_anim_t* a) { stergeBalon((intptr_t)lv_anim_get_user_data(a), true); }

void zboaraBalon(int i) {
  BalonUI& b = baloane[i];
  if (!b.img || b.sparge) return;
  b.sparge = true;
  lv_anim_delete(b.img, nullptr);
  lv_obj_remove_flag(b.img, LV_OBJ_FLAG_CLICKABLE);
  stergeDecor(b);
  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, b.img);
  lv_anim_set_exec_cb(&a, animZbor);
  lv_anim_set_values(&a, 0, 1000);
  lv_anim_set_duration(&a, 2600);
  lv_anim_set_path_cb(&a, lv_anim_path_ease_in);
  lv_anim_set_user_data(&a, (void*)(intptr_t)i);
  lv_anim_set_completed_cb(&a, zborGata);
  lv_anim_start(&a);
}

// =====================================================================
//              NOTIFICAREA (vine de sus, sta 3 s, apoi balonul)
// =====================================================================
lv_obj_t *nCard = nullptr, *nBara = nullptr;
const Anunt* nA = nullptr;
int nIdx = -1;                    // indexul anuntului (-1 = mesaj de pe telefon)
uint32_t nAparut = 0;

static void timerBalon(lv_timer_t* t) { if (!sosActiv) creeazaBalon((intptr_t)lv_timer_get_user_data(t)); }
static void stergeVarGata(lv_anim_t* a) { lv_obj_delete_async((lv_obj_t*)lv_anim_get_user_data(a)); }

// faraBalon = ai apasat "Inchide" -> balonul NU mai apare (si cel vechi, daca era, zboara)
void ascundeNotif(bool imediat, bool faraBalon = false) {
  if (!nCard) return;
  lv_obj_t* c = nCard;
  int idx = nIdx;
  nCard = nBara = nullptr;
  nA = nullptr;
  nIdx = -1;
  lv_anim_delete(c, nullptr);
  lv_obj_remove_flag(c, LV_OBJ_FLAG_CLICKABLE);

  // notificarea s-a terminat singura -> apare balonul
  if (idx >= 0 && faraBalon) zboaraBalon(idx);
  else if (idx >= 0) {
    lv_timer_t* t = lv_timer_create(timerBalon, imediat ? 1 : 230, (void*)(intptr_t)idx);
    lv_timer_set_repeat_count(t, 1);
  }

  if (imediat) { lv_obj_delete_async(c); return; }
  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, c);
  lv_anim_set_exec_cb(&a, animY);
  lv_anim_set_values(&a, lv_obj_get_y(c), -140);
  lv_anim_set_duration(&a, 240);
  lv_anim_set_path_cb(&a, lv_anim_path_ease_in);
  lv_anim_set_user_data(&a, c);
  lv_anim_set_completed_cb(&a, stergeVarGata);
  lv_anim_start(&a);
}

void deschideNotif() {
  if (!nCard || !nA) return;
  const Anunt* a = nA;
  ascundeNotif(false);
  arataDetalii(a, false);
}

static void onNotifClick(lv_event_t*)    { Serial.println("Notificare: deschide"); deschideNotif(); }
static void onNotifInchide(lv_event_t*)  { Serial.println("Notificare: inchide (fara balon)"); ascundeNotif(false, true); }
static void onNotifGest(lv_event_t*) {
  lv_indev_t* in = lv_indev_active();
  if (lv_indev_get_gesture_dir(in) == LV_DIR_TOP) { lv_indev_wait_release(in); ascundeNotif(false, true); }
}

void arataNotif(const Anunt* a, int idx) {
  if (sosActiv) return;
  ascundeNotif(true);                         // daca mai era una, dispare imediat (si apare balonul ei)
  const StilTip& st = STILURI[a->tip];

  nCard = lv_obj_create(lv_layer_top());
  lv_obj_remove_style_all(nCard);
  lv_obj_set_size(nCard, 228, 128);
  lv_obj_set_pos(nCard, 6, -138);
  lv_obj_set_style_radius(nCard, 18, 0);
  lv_obj_set_style_bg_color(nCard, C(MOV_INCHIS), 0);
  lv_obj_set_style_bg_grad_color(nCard, C(0x4B2378), 0);
  lv_obj_set_style_bg_grad_dir(nCard, LV_GRAD_DIR_VER, 0);
  lv_obj_set_style_bg_opa(nCard, 242, 0);
  lv_obj_set_style_border_width(nCard, 2, 0);
  lv_obj_set_style_border_color(nCard, C(st.culoare), 0);
  lv_obj_set_style_border_opa(nCard, 230, 0);
  lv_obj_set_style_bg_opa(nCard, LV_OPA_COVER, LV_STATE_PRESSED);
  lv_obj_add_flag(nCard, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_remove_flag(nCard, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_GESTURE_BUBBLE | LV_OBJ_FLAG_SCROLL_CHAIN));
  lv_obj_add_event_cb(nCard, onNotifClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_add_event_cb(nCard, onNotifGest, LV_EVENT_GESTURE, nullptr);

  imagineObj(nCard, &dscIcon40, 10, 10);
  panou(nCard, 38, 38, 14, 14, LV_RADIUS_CIRCLE, st.culoare, LV_OPA_COVER, ALB, LV_OPA_COVER, 2);   // bulina tipului
  text(nCard, a->titluNotif, &lv_font_montserrat_16, ALB, 60, 8, 156);
  lv_obj_t* r2 = text(nCard, a->subtitluNotif, &lv_font_montserrat_14, ALB, 60, 28, 156);
  lv_obj_set_style_text_color(r2, C(st.culoare), 0);
  text(nCard, a->textNotif, &lv_font_montserrat_12, LILA, 60, 47, 156);

  nBara = lv_bar_create(nCard);                       // cat mai sta notificarea pe ecran
  lv_obj_remove_style_all(nBara);
  lv_obj_set_pos(nBara, 10, 68);
  lv_obj_set_size(nBara, 204, 4);
  lv_bar_set_range(nBara, 0, 1000);
  lv_bar_set_value(nBara, 1000, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(nBara, C(ALB), 0);
  lv_obj_set_style_bg_opa(nBara, 40, 0);
  lv_obj_set_style_radius(nBara, 2, 0);
  lv_obj_set_style_bg_color(nBara, C(st.culoare), LV_PART_INDICATOR);
  lv_obj_set_style_bg_opa(nBara, LV_OPA_COVER, LV_PART_INDICATOR);
  lv_obj_set_style_radius(nBara, 2, LV_PART_INDICATOR);

  lv_obj_t* bi = buton(nCard, 8, 80, 102, 38, LV_SYMBOL_CLOSE "  Inchide", false, onNotifInchide, nullptr, &lv_font_montserrat_14);
  lv_obj_t* bd = buton(nCard, 114, 80, 102, 38, "Detalii  " LV_SYMBOL_RIGHT, true, onNotifClick, nullptr, &lv_font_montserrat_14);
  lv_obj_set_ext_click_area(bi, 12);
  lv_obj_set_ext_click_area(bd, 12);

  nA = a; nIdx = idx; nAparut = millis();
  anim(nCard, animY, -138, 6, 380, lv_anim_path_ease_out);
}

// degetul e pe notificare? (atunci nu o ascundem)
bool degetPeNotif() {
  if (!nCard || !atins) return false;
  lv_area_t ar;
  lv_obj_get_coords(nCard, &ar);
  return atX >= ar.x1 && atX <= ar.x2 && atY >= ar.y1 && atY <= ar.y2;
}

// =====================================================================
//     SPONSORI PE TOT ECRANUL (5 s, culorile si animatiile fiecarei marci)
// =====================================================================
lv_obj_t *sEcran = nullptr, *sBara = nullptr, *sSkip = nullptr, *sSkipLbl = nullptr;
int sSkipRamas = 0;
const Anunt* sA = nullptr;
int sIdx = -1;
uint32_t sAparut = 0;

// unelte mici: schimba ceva doar daca s-a schimbat (mai putin de redesenat)
void arata(lv_obj_t* o, bool vizibil) {
  if (vizibil == !lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN)) return;
  if (vizibil) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}
void culoareFundal(lv_obj_t* o, uint32_t c) {
  if (!lv_color_eq(lv_obj_get_style_bg_color(o, LV_PART_MAIN), C(c))) lv_obj_set_style_bg_color(o, C(c), 0);
}
float iesireLina(float t)  { t = 1 - t; return 1 - t * t * t; }
float intrareLina(float t) { return t * t * t; }
float saritura(float t) {                                 // cade si sare de 2 ori
  const float n = 7.5625f, d = 2.75f;
  if (t < 1 / d)   return n * t * t;
  if (t < 2 / d)   { t -= 1.5f / d;   return n * t * t + 0.75f; }
  if (t < 2.5f / d){ t -= 2.25f / d;  return n * t * t + 0.9375f; }
  t -= 2.625f / d; return n * t * t + 0.984375f;
}

// alege cel mai mare font la care textul incape pe latime (altfel ultimul font + "...")
void potrivesteFont(lv_obj_t* l, const lv_font_t* const* fonturi, int n, int maxW) {
  for (int k = 0; k < n; k++) {
    lv_obj_set_style_text_font(l, fonturi[k], 0);
    lv_obj_update_layout(l);
    if (lv_obj_get_width(l) <= maxW) return;
  }
  lv_obj_set_width(l, maxW);
  lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_DOTS);
}

static void animLatime(void* o, int32_t v) { lv_obj_set_width((lv_obj_t*)o, v); }
static void animOpa(void* o, int32_t v)    { lv_obj_set_style_bg_opa((lv_obj_t*)o, v, 0); }
static void animArc(void* o, int32_t v)    { lv_arc_set_value((lv_obj_t*)o, v); }
static void animPuls(void* o, int32_t v) {                // eticheta "pulseaza" (un inel care se stinge)
  lv_obj_set_style_outline_width((lv_obj_t*)o, v * 7 / 1000, 0);
  lv_obj_set_style_outline_opa((lv_obj_t*)o, 230 - v * 230 / 1000, 0);
}

// bula care urca si se leagana (pozitia de start si distanta sunt in user_data)
static void animBula(void* o, int32_t v) {
  lv_obj_t* b = (lv_obj_t*)o;
  uint32_t d = (uint32_t)(uintptr_t)lv_obj_get_user_data(b);
  int x0 = d & 0x3FF, y0 = (d >> 10) & 0x3FF, dist = (d >> 20) & 0x3FF;
  float f = v / 1000.0f;
  lv_obj_set_pos(b, x0 + (int)(sinf(f * 8.0f + x0) * 5), y0 - (int)(f * dist));
}
void bula(lv_obj_t* p, int x0, int y0, int dist, int d, lv_opa_t opa, uint32_t durata, uint32_t intarziere) {
  lv_obj_t* b = panou(p, x0, 400, d, d, LV_RADIUS_CIRCLE, ALB, opa, ALB, 190, 1);
  lv_obj_set_user_data(b, (void*)(uintptr_t)(x0 | (y0 << 10) | (dist << 20)));
  anim(b, animBula, 0, 1000, durata, lv_anim_path_linear, intarziere, true, false, false);
}

// ---------- Coca-Cola: raze de soare, doza care rasare, bule, valul alb ----------
lv_point_precise_t sRazaP[8][2];
lv_point_precise_t sValP[2][13];
const lv_point_precise_t VAL_DOZA[6] = { {0, 8}, {10, 3}, {21, 8}, {31, 13}, {41, 8}, {50, 3} };

static void animRaze(void* o, int32_t v) {                // razele se rotesc incet in jurul dozei
  lv_obj_t* sc = (lv_obj_t*)o;
  for (int k = 0; k < 8; k++) {
    float u = (v / 10.0f + k * 45) * 0.0174533f;
    sRazaP[k][0].x = 120;                     sRazaP[k][0].y = 56;
    sRazaP[k][1].x = 120 + cosf(u) * 150;     sRazaP[k][1].y = 56 + sinf(u) * 150;
    lv_line_set_points(lv_obj_get_child(sc, k), sRazaP[k], 2);
  }
}

static void animVal(void* o, int32_t v) {                 // valul alb de sub nume curge
  lv_obj_t* l = (lv_obj_t*)o;
  int k = (int)(intptr_t)lv_obj_get_user_data(l);
  float faza = v * 0.00628f, A = k ? 3.5f : 5.5f;
  for (int i = 0; i < 13; i++) {
    sValP[k][i].x = i * 20;
    sValP[k][i].y = 9 + A * sinf(i * 0.55f + faza + k * 0.9f);
  }
  lv_line_set_points(l, sValP[k], 13);
}

void scenaCocaCola(lv_obj_t* e, const EcranSponsor& s) {
  for (int k = 0; k < 14; k++)                              // bule pe tot ecranul (in spatele textelor)
    bula(e, random(4, 226), 330, 380, random(4, 13), random(25, 70), random(2600, 4600), random(0, 2500));

  for (int k = 0; k < 2; k++) {                             // valul alb
    lv_obj_t* l = lv_line_create(e);
    lv_obj_set_pos(l, 0, 72 + k * 8);
    lv_obj_set_style_line_width(l, k ? 3 : 6, 0);
    lv_obj_set_style_line_color(l, C(ALB), 0);
    lv_obj_set_style_line_opa(l, k ? 150 : 255, 0);
    lv_obj_set_style_line_rounded(l, true, 0);
    lv_obj_set_user_data(l, (void*)(intptr_t)k);
    anim(l, animVal, 0, 1000, 1800, lv_anim_path_linear, 0, true);
  }

  lv_obj_t* sc = panou(e, 0, 94, 240, 100, 0, 0, LV_OPA_TRANSP);
  for (int k = 0; k < 8; k++) {                             // copiii 0..7: razele
    lv_obj_t* r = lv_line_create(sc);
    lv_obj_set_size(r, 240, 100);
    lv_obj_set_style_line_width(r, 18, 0);
    lv_obj_set_style_line_color(r, C(ALB), 0);
    lv_obj_set_style_line_opa(r, 26, 0);
  }
  anim(sc, animRaze, 0, 3600, 14000, lv_anim_path_linear, 0, true);

  lv_obj_t* halou = panou(sc, 75, 11, 90, 90, LV_RADIUS_CIRCLE, ALB, 40);
  anim(halou, animOpa, 20, 70, 900, lv_anim_path_ease_in_out, 0, true, true);

  // doza: intra de jos, apoi pluteste
  lv_obj_t* doza = panou(sc, 92, 110, 56, 96, 0, 0, LV_OPA_TRANSP);
  lv_obj_t* corp = panou(doza, 2, 8, 52, 80, 8, 0xF01020, LV_OPA_COVER, 0x7A0008, LV_OPA_COVER, 1);
  lv_obj_set_style_bg_grad_color(corp, C(0x9C0010), 0);
  lv_obj_set_style_bg_grad_dir(corp, LV_GRAD_DIR_HOR, 0);
  panou(corp, 7, 4, 5, 70, 3, ALB, 70);                     // luciu
  for (int k = 0; k < 2; k++) {                             // valul alb de pe doza
    lv_obj_t* l = lv_line_create(corp);
    lv_line_set_points(l, VAL_DOZA, 6);
    lv_obj_set_pos(l, 0, 28 + k * 9);
    lv_obj_set_style_line_width(l, k ? 2 : 4, 0);
    lv_obj_set_style_line_color(l, C(ALB), 0);
    lv_obj_set_style_line_rounded(l, true, 0);
  }
  panou(doza, 6, 3, 44, 9, 4, 0xD9DCE3, LV_OPA_COVER, 0x8A8F99, LV_OPA_COVER, 1);    // capacul
  panou(doza, 22, 0, 12, 5, 2, 0xAEB4BF, LV_OPA_COVER);                              // inelul de deschidere
  panou(doza, 8, 85, 40, 7, 3, 0xC3C8D0, LV_OPA_COVER, 0x8A8F99, LV_OPA_COVER, 1);   // fundul
  anim(doza, animY, 110, 4, 700, lv_anim_path_overshoot, 200);
  anim(doza, animTranslY, -2, 2, 1100, lv_anim_path_ease_in_out, 1000, true, true);

  for (int k = 0; k < 7; k++)                               // bulele care ies din doza
    bula(sc, random(100, 136), 10, 60, random(3, 6), 130, random(900, 1500), 950 + random(0, 1200));
}

// ---------- BT: card care plateste contactless + dungi tricolore ----------
static void animBT(void* o, int32_t v) {
  lv_obj_t* sc   = (lv_obj_t*)o;
  lv_obj_t* ecr  = lv_obj_get_child(lv_obj_get_child(sc, 0), 0);
  lv_obj_t* card = lv_obj_get_child(sc, 4);
  int x;                                                    // cardul vine, sta la terminal, pleaca
  if (v < 220)      x = -112 + (int)(134 * iesireLina(v / 220.0f));
  else if (v < 820) x = 22;
  else              x = 22 - (int)(134 * intrareLina((v - 820) / 180.0f));
  lv_obj_set_x(card, x);
  int pas = (v >= 240 && v < 640) ? (v - 240) / 50 : -1;    // undele contactless, de 2 ori
  for (int k = 0; k < 3; k++) {
    lv_obj_t* a = lv_obj_get_child(sc, 1 + k);
    lv_opa_t op = (pas >= 0 && pas % 4 > k) ? LV_OPA_COVER : LV_OPA_TRANSP;
    if (lv_obj_get_style_arc_opa(a, LV_PART_MAIN) != op) lv_obj_set_style_arc_opa(a, op, 0);
  }
  bool ok = v >= 640 && v < 960;                            // plata aprobata
  culoareFundal(ecr, ok ? 0x3CD278 : 0x8FD3FF);
  arata(lv_obj_get_child(ecr, 0), ok);
}

void scenaBT(lv_obj_t* e, const EcranSponsor& s) {
  const uint32_t tri[3] = { 0x4D8DFF, 0xFFD200, 0xE4002B };
  for (int k = 0; k < 3; k++) {                             // dungile tricolore cresc pe rand
    lv_obj_t* d = panou(e, 24 + k * 64, 80, 0, 5, 2, tri[k], LV_OPA_COVER);
    anim(d, animLatime, 0, 64, 380, lv_anim_path_ease_out, 250 + k * 160);
  }
  lv_obj_t* luciu = panou(e, -30, 80, 24, 5, 2, ALB, 170);   // o sclipire trece peste dungi
  anim(luciu, animX, -30, 240, 1500, lv_anim_path_ease_in_out, 900, true);

  lv_obj_t* sc = panou(e, 0, 94, 240, 100, 0, 0, LV_OPA_TRANSP);
  // copilul 0: terminalul de plata
  lv_obj_t* pos = panou(sc, 152, 4, 64, 92, 12, 0x1B2333, LV_OPA_COVER, 0x5A6A85, LV_OPA_COVER, 2);
  lv_obj_t* ecr = panou(pos, 7, 7, 46, 30, 5, 0x8FD3FF, LV_OPA_COVER);
  lv_obj_t* bifa = text(ecr, LV_SYMBOL_OK, &lv_font_montserrat_20, ALB, 0, 0);
  lv_obj_center(bifa);
  lv_obj_add_flag(bifa, LV_OBJ_FLAG_HIDDEN);
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++) panou(pos, 8 + c * 16, 46 + r * 12, 12, 8, 2, ALB, 120);
  // copiii 1..3: undele contactless
  for (int k = 0; k < 3; k++) {
    lv_obj_t* a = lv_arc_create(sc);
    lv_obj_remove_style_all(a);
    int d = 16 + k * 14;
    lv_obj_set_size(a, d, d);
    lv_obj_set_pos(a, 128 - d / 2, 50 - d / 2);
    lv_arc_set_bg_angles(a, 305, 55);
    lv_obj_set_style_arc_width(a, 3, 0);
    lv_obj_set_style_arc_color(a, C(s.accent), 0);
    lv_obj_set_style_arc_rounded(a, true, 0);
    lv_obj_set_style_arc_opa(a, LV_OPA_TRANSP, 0);
    lv_obj_remove_flag(a, LV_OBJ_FLAG_CLICKABLE);
  }
  // copilul 4: cardul
  lv_obj_t* card = panou(sc, -112, 20, 100, 62, 9, s.accent, LV_OPA_COVER, 0xFFF0A0, 200, 1);
  lv_obj_set_style_bg_grad_color(card, C(0xFFA000), 0);
  lv_obj_set_style_bg_grad_dir(card, LV_GRAD_DIR_HOR, 0);
  panou(card, 11, 18, 18, 13, 3, 0xF3DD8C, LV_OPA_COVER, 0x9C7A2A, LV_OPA_COVER, 1);  // cipul
  lv_obj_t* bt = text(card, "BT", &lv_font_montserrat_20, s.textAccent, 0, 0);
  lv_obj_align(bt, LV_ALIGN_TOP_RIGHT, -8, 3);
  text(card, "****  2026", &lv_font_montserrat_12, s.textAccent, 11, 40);
  anim(sc, animBT, 0, 1000, 3000, lv_anim_path_linear, 0, true);
}

// ---------- eMAG: colete care cad in easybox + cronometru "2 min" ----------
static void animEmag(void* o, int32_t v) {
  lv_obj_t* sc = (lv_obj_t*)o;
  lv_obj_t* dulap = lv_obj_get_child(sc, 1);
  for (int k = 0; k < 3; k++) {
    lv_obj_t* colet = lv_obj_get_child(sc, 2 + k);
    lv_obj_t* usa   = lv_obj_get_child(dulap, 1 + k);
    int t0 = 60 + k * 200, y = -30;
    bool plin = false;
    if (v >= 930 || v < t0) y = -30;                                            // asteapta sus
    else if (v < t0 + 180)  y = -30 + (int)(54 * saritura((v - t0) / 180.0f));   // cade si sare
    else if (v < t0 + 300)  y = 24;                                             // sta pe usa
    else                    plin = true;                                        // e inauntru -> usa verde
    lv_obj_set_y(colet, y);
    culoareFundal(usa, plin ? 0x3CD278 : 0xF1F3F7);
    arata(lv_obj_get_child(usa, 1), plin);
  }
}

void scenaEmag(lv_obj_t* e, const EcranSponsor& s) {
  lv_obj_t* b1 = panou(e, -60, 80, 60, 5, 2, s.accent, LV_OPA_COVER);   // dungi "de viteza"
  anim(b1, animX, -60, 240, 1300, lv_anim_path_ease_in_out, 0, true);
  lv_obj_t* b2 = panou(e, -40, 88, 40, 3, 1, ALB, 200);
  anim(b2, animX, -40, 240, 1300, lv_anim_path_ease_in_out, 350, true);

  lv_obj_t* sc = panou(e, 0, 94, 240, 100, 0, 0, LV_OPA_TRANSP);
  // copilul 0: cronometrul
  lv_obj_t* arc = lv_arc_create(sc);
  lv_obj_remove_style_all(arc);
  lv_obj_set_size(arc, 82, 82);
  lv_obj_set_pos(arc, 14, 9);
  lv_arc_set_rotation(arc, 270);
  lv_arc_set_bg_angles(arc, 0, 360);
  lv_arc_set_range(arc, 0, 100);
  lv_arc_set_value(arc, 0);
  lv_obj_set_style_radius(arc, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(arc, C(ALB), 0);
  lv_obj_set_style_bg_opa(arc, 30, 0);
  lv_obj_set_style_arc_width(arc, 7, 0);
  lv_obj_set_style_arc_color(arc, C(ALB), 0);
  lv_obj_set_style_arc_opa(arc, 60, 0);
  lv_obj_set_style_arc_width(arc, 7, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(arc, C(s.accent), LV_PART_INDICATOR);
  lv_obj_set_style_arc_opa(arc, LV_OPA_COVER, LV_PART_INDICATOR);
  lv_obj_set_style_arc_rounded(arc, true, LV_PART_INDICATOR);
  lv_obj_remove_flag(arc, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_t* min2 = text(arc, "2 min", &lv_font_montserrat_16, ALB, 0, 0);
  lv_obj_center(min2);
  anim(arc, animArc, 0, 100, 3000, lv_anim_path_ease_in_out, 0, true);
  // copilul 1: easybox-ul (usile de sus = copiii 1..3 ai dulapului)
  lv_obj_t* dulap = panou(sc, 116, 2, 108, 96, 8, s.accent, LV_OPA_COVER, ALB, 150, 2);
  text(dulap, "easybox", &lv_font_montserrat_12, ALB, 8, 1);
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++) {
      lv_obj_t* u = panou(dulap, 6 + c * 33, 18 + r * 25, 30, 21, 3, 0xF1F3F7, LV_OPA_COVER, 0xC5CBD6, LV_OPA_COVER, 1);
      panou(u, 21, 5, 3, 8, 1, 0x9AA3B2, LV_OPA_COVER);                  // manerul
      if (r == 0) {
        lv_obj_t* ok = text(u, LV_SYMBOL_OK, &lv_font_montserrat_14, ALB, 0, 0);
        lv_obj_center(ok);
        lv_obj_add_flag(ok, LV_OBJ_FLAG_HIDDEN);
      }
    }
  // copiii 2..4: coletele
  for (int k = 0; k < 3; k++) {
    lv_obj_t* p = panou(sc, 127 + k * 33, -30, 24, 18, 3, 0xC98A4B, LV_OPA_COVER, 0x8C5A2B, LV_OPA_COVER, 1);
    panou(p, 9, 0, 4, 16, 0, 0xEFD2A4, LV_OPA_COVER);                    // banda adeziva
  }
  anim(sc, animEmag, 0, 1000, 3600, lv_anim_path_linear, 0, true);
}

// ---------- ecranul comun (texte, butoane, bara de timp) ----------
void ascundeSponsor(bool imediat) {
  if (!sEcran) return;
  lv_obj_t* e = sEcran;
  int idx = sIdx;
  bool laStanga = sA && sA->ecran && sA->ecran->animatie == ANIM_CONTACTLESS;
  sEcran = sBara = nullptr;
  sA = nullptr;
  sIdx = -1;
  lv_anim_delete(e, nullptr);

  // ecranul sponsorului s-a terminat -> apare balonul lui pe harta
  if (idx >= 0) {
    lv_timer_t* t = lv_timer_create(timerBalon, imediat ? 1 : 260, (void*)(intptr_t)idx);
    lv_timer_set_repeat_count(t, 1);
  }

  if (imediat) { lv_obj_delete_async(e); return; }
  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, e);
  lv_anim_set_exec_cb(&a, laStanga ? animX : animY);
  lv_anim_set_values(&a, laStanga ? lv_obj_get_x(e) : lv_obj_get_y(e), laStanga ? -240 : 320);
  lv_anim_set_duration(&a, 280);
  lv_anim_set_path_cb(&a, lv_anim_path_ease_in);
  lv_anim_set_user_data(&a, e);
  lv_anim_set_completed_cb(&a, stergeVarGata);
  lv_anim_start(&a);
}

static void onSponsorSkip(lv_event_t*) {
  if (!sEcran || millis() - sAparut < SKIP_DUPA_SEC * 1000UL) return;
  Serial.println("Sponsor: skip");
  ascundeSponsor(false);
}
static void onSponsorDetalii(lv_event_t*) {
  if (!sEcran) return;
  Serial.println("Sponsor: detalii");
  const Anunt* a = sA;
  ascundeSponsor(true);
  arataDetalii(a, false);
}

void arataSponsor(int idx) {
  if (sosActiv) return;
  ascundeNotif(true);
  ascundeSponsor(true);
  const Anunt* a = &ANUNTURI[idx];
  const EcranSponsor& s = *a->ecran;

  lv_obj_t* e = lv_obj_create(lv_layer_top());
  lv_obj_remove_style_all(e);
  lv_obj_set_size(e, 240, 320);
  lv_obj_set_style_bg_color(e, C(s.fundalSus), 0);
  lv_obj_set_style_bg_grad_color(e, C(s.fundalJos), 0);
  lv_obj_set_style_bg_grad_dir(e, LV_GRAD_DIR_VER, 0);
  lv_obj_set_style_bg_opa(e, LV_OPA_COVER, 0);
  lv_obj_add_flag(e, LV_OBJ_FLAG_CLICKABLE);                // atingerile nu ajung la harta de dedesubt
  lv_obj_remove_flag(e, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_GESTURE_BUBBLE | LV_OBJ_FLAG_SCROLL_CHAIN));

  switch (s.animatie) {                                     // animatia marcii (in spatele textelor)
    case ANIM_BULE:        scenaCocaCola(e, s); break;
    case ANIM_CONTACTLESS: scenaBT(e, s);       break;
    case ANIM_COLETE:      scenaEmag(e, s);     break;
  }

  lv_obj_t* sus = text(e, "SPONSOR OFICIAL  " LV_SYMBOL_BULLET "  NIBIRU 2026", &lv_font_montserrat_12, ALB, 0, 0);
  lv_obj_set_style_text_opa(sus, 220, 0);
  lv_obj_align(sus, LV_ALIGN_TOP_MID, 0, 5);

  static const lv_font_t* const F_MARCA[] = { &lv_font_montserrat_48, &lv_font_montserrat_40, &lv_font_montserrat_28 };
  static const lv_font_t* const F_TITLU[] = { &lv_font_montserrat_24, &lv_font_montserrat_20, &lv_font_montserrat_16 };
  lv_obj_t* umbra = text(e, s.marca, F_MARCA[0], s.fundalJos, 0, 0);
  lv_obj_set_style_text_opa(umbra, 170, 0);
  lv_obj_t* marca = text(e, s.marca, F_MARCA[0], ALB, 0, 0);
  potrivesteFont(marca, F_MARCA, 3, 228);
  lv_obj_set_style_text_font(umbra, lv_obj_get_style_text_font(marca, LV_PART_MAIN), 0);
  lv_obj_align(umbra, LV_ALIGN_TOP_MID, 2, 19);
  lv_obj_align(marca, LV_ALIGN_TOP_MID, 0, 16);

  lv_obj_t* titlu = text(e, s.titlu, F_TITLU[0], ALB, 0, 0);
  potrivesteFont(titlu, F_TITLU, 3, 228);
  lv_obj_align(titlu, LV_ALIGN_TOP_MID, 0, 196);

  lv_obj_t* info = text(e, s.info, &lv_font_montserrat_14, ALB, 6, 224, 228);
  lv_obj_set_style_text_align(info, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_opa(info, 225, 0);

  lv_obj_t* of = pastila(e, s.oferta, s.accent, s.textAccent);
  lv_obj_set_style_text_font(of, &lv_font_montserrat_14, 0);
  lv_obj_set_style_radius(of, 11, 0);
  lv_obj_set_style_pad_hor(of, 10, 0);
  lv_obj_set_style_pad_ver(of, 3, 0);
  lv_obj_set_style_outline_color(of, C(s.accent), 0);
  lv_obj_align(of, LV_ALIGN_TOP_MID, 0, 246);
  anim(of, animPuls, 0, 1000, 1200, lv_anim_path_ease_out, 300, true);

  // "Skip": primele 5 secunde e blocat si numara invers ("Skip in 5", "Skip in 4", ...)
  lv_obj_t* bi = buton(e, 6, 272, 110, 38, "", false, onSponsorSkip, nullptr, &lv_font_montserrat_14);
  lv_obj_set_style_bg_color(bi, C(0x000000), 0);
  lv_obj_set_style_bg_opa(bi, 70, 0);
  lv_obj_set_style_bg_opa(bi, 130, LV_STATE_PRESSED);
  lv_obj_set_style_border_color(bi, C(ALB), 0);
  lv_obj_set_style_bg_opa(bi, 35, LV_STATE_DISABLED);
  lv_obj_set_style_border_opa(bi, 70, LV_STATE_DISABLED);
  lv_obj_set_style_text_opa(bi, 150, LV_STATE_DISABLED);
  sSkip = bi;
  sSkipLbl = lv_obj_get_child(bi, 0);
  sSkipRamas = SKIP_DUPA_SEC;
  if (SKIP_DUPA_SEC > 0) {
    lv_obj_add_state(bi, LV_STATE_DISABLED);
    lv_label_set_text_fmt(sSkipLbl, "Skip in %d", (int)SKIP_DUPA_SEC);
  } else lv_label_set_text(sSkipLbl, "Skip  " LV_SYMBOL_NEXT);
  lv_obj_t* bd = buton(e, 124, 272, 110, 38, "Detalii  " LV_SYMBOL_RIGHT, false, onSponsorDetalii, nullptr, &lv_font_montserrat_14);
  lv_obj_set_style_bg_color(bd, C(s.accent), 0);
  lv_obj_set_style_bg_opa(bd, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_opa(bd, 190, LV_STATE_PRESSED);
  lv_obj_set_style_border_color(bd, C(ALB), 0);
  lv_obj_set_style_text_color(lv_obj_get_child(bd, 0), C(s.textAccent), 0);
  lv_obj_set_ext_click_area(bi, 12);
  lv_obj_set_ext_click_area(bd, 12);

  sBara = lv_bar_create(e);                                 // cat mai sta sponsorul pe ecran
  lv_obj_remove_style_all(sBara);
  lv_obj_set_pos(sBara, 6, 315);
  lv_obj_set_size(sBara, 228, 4);
  lv_bar_set_range(sBara, 0, 1000);
  lv_bar_set_value(sBara, 1000, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(sBara, C(ALB), 0);
  lv_obj_set_style_bg_opa(sBara, 50, 0);
  lv_obj_set_style_radius(sBara, 2, 0);
  lv_obj_set_style_bg_color(sBara, C(s.accent), LV_PART_INDICATOR);
  lv_obj_set_style_bg_opa(sBara, LV_OPA_COVER, LV_PART_INDICATOR);
  lv_obj_set_style_radius(sBara, 2, LV_PART_INDICATOR);

  sEcran = e; sA = a; sIdx = idx; sAparut = millis();
  switch (s.animatie) {                                     // fiecare marca intra altfel
    case ANIM_CONTACTLESS: anim(e, animX, 240, 0, 380, lv_anim_path_ease_out); break;   // din dreapta
    case ANIM_COLETE:      anim(e, animY, -320, 0, 650, lv_anim_path_bounce);  break;   // cade si sare
    default:               anim(e, animY, 320, 0, 420, lv_anim_path_ease_out); break;   // urca de jos
  }
}

// =====================================================================
//              PAGINA DE DETALII (stil "mesaj oficial")
// =====================================================================
lv_obj_t *dTitlu, *dPillTip, *dPillStare, *dDesc, *dSimbol[2], *dUnde, *dCand;

static void onInapoi(lv_event_t*) { lv_screen_load_anim(scrHarta, LV_SCREEN_LOAD_ANIM_MOVE_RIGHT, 260, 0, false); }

void construiesteDetalii() {
  scrDetalii = ecranNou();
  imagineObj(scrDetalii, &dscFundal, 0, 0);

  // antet
  lv_obj_t* inapoi = lv_button_create(scrDetalii);
  lv_obj_remove_style_all(inapoi);
  lv_obj_set_pos(inapoi, 2, 2);
  lv_obj_set_size(inapoi, 46, 42);
  lv_obj_set_style_radius(inapoi, 12, 0);
  lv_obj_set_style_bg_color(inapoi, C(ALB), 0);
  lv_obj_set_style_bg_opa(inapoi, 50, LV_STATE_PRESSED);
  lv_obj_set_ext_click_area(inapoi, 6);
  lv_obj_t* sag = lv_label_create(inapoi);
  lv_label_set_text(sag, LV_SYMBOL_LEFT);
  lv_obj_set_style_text_font(sag, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(sag, C(ALB), 0);
  lv_obj_center(sag);
  lv_obj_add_event_cb(inapoi, onInapoi, LV_EVENT_CLICKED, nullptr);

  imagineObj(scrDetalii, &dscIcon30, 50, 8);
  text(scrDetalii, "NIBIRU FESTIVAL", &lv_font_montserrat_16, ALB, 86, 6, 150);
  lv_obj_t* rand = lv_obj_create(scrDetalii);
  lv_obj_remove_style_all(rand);
  lv_obj_set_pos(rand, 86, 26);
  lv_obj_set_size(rand, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(rand, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(rand, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_column(rand, 5, 0);
  lv_obj_remove_flag(rand, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
  text(rand, "Mesaj Oficial " LV_SYMBOL_BULLET " Acum", &lv_font_montserrat_12, 0xB9A5E1, 0, 0);
  lv_obj_t* bifa = panou(rand, 0, 0, 15, 15, LV_RADIUS_CIRCLE, 0xAA82FA, LV_OPA_COVER);
  lv_obj_t* ok = lv_label_create(bifa);
  lv_label_set_text(ok, LV_SYMBOL_OK);
  lv_obj_set_style_text_font(ok, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(ok, C(ALB), 0);
  lv_obj_center(ok);
  panou(scrDetalii, 0, 46, 240, 1, 0, ALB, 30);

  // cardul de sticla (fiecare text are zona lui fixa -> nimic nu se suprapune)
  lv_obj_t* card = panou(scrDetalii, 6, 52, 228, 218, 16, 0x9670C8, 56, 0xE1AAFF, 160);
  dTitlu = text(card, "", &lv_font_montserrat_20, 0xFFF8EB, 8, 6, 210);
  imagineObj(card, &dscBanner, 6, 34);
  dPillTip = pastila(card, "", 0xFFFFFF, 0x1E0A32);
  lv_obj_set_pos(dPillTip, 12, 40);
  dPillStare = pastila(card, "", 0xE61E50, ALB);
  lv_obj_align(dPillStare, LV_ALIGN_TOP_RIGHT, -14, 40);

  dDesc = lv_label_create(card);
  lv_obj_set_style_text_font(dDesc, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_color(dDesc, C(TEXT), 0);
  lv_obj_set_pos(dDesc, 8, 119);
  lv_obj_set_size(dDesc, 210, 3 * lv_font_get_line_height(&lv_font_montserrat_14));
  lv_label_set_long_mode(dDesc, LV_LABEL_LONG_MODE_DOTS);

  lv_obj_t* info = panou(card, 8, 172, 210, 42, 10, ALB, 22, 0xD7AFF5, 90);
  const char* simb[2] = { LV_SYMBOL_GPS, LV_SYMBOL_BELL };
  for (int k = 0; k < 2; k++) {
    int y = 3 + k * 19;
    dSimbol[k] = text(info, simb[k], &lv_font_montserrat_14, ALB, 8, y);
    lv_obj_t* v = text(info, "", &lv_font_montserrat_14, ALB, 30, y, 172);
    if (k == 0) { dUnde = v; lv_label_set_long_mode(v, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR); }  // locatia lunga defileaza
    else dCand = v;
  }

  buton(scrDetalii, 6, 276, 228, 40, LV_SYMBOL_GPS "  VEZI HARTA OFICIALA", true, onInapoi);
}

void arataDetalii(const Anunt* a, bool live) {
  if (sosActiv) return;
  const StilTip& st = STILURI[a->tip];
  lv_label_set_text(dTitlu, a->titlu);
  lv_label_set_text(dPillTip, st.eticheta);
  lv_obj_set_style_bg_color(dPillTip, C(st.culoare), 0);
  lv_label_set_text(dDesc, a->descriere);
  lv_label_set_text(dUnde, a->unde);
  for (auto* s : dSimbol) lv_obj_set_style_text_color(s, C(st.culoare), 0);
  if (a->tip == TELEFON) {
    lv_label_set_text(dPillStare, "NOU");
    lv_obj_set_style_bg_color(dPillStare, C(st.culoare), 0);
    lv_obj_set_style_text_color(dPillStare, C(0x1E0A32), 0);
    lv_label_set_text(dCand, a->acum);
  } else if (live) {
    lv_label_set_text(dPillStare, LV_SYMBOL_BULLET " LIVE");
    lv_obj_set_style_bg_color(dPillStare, C(0xE61E50), 0);
    lv_obj_set_style_text_color(dPillStare, C(ALB), 0);
    lv_label_set_text(dCand, a->acum);
  } else {
    lv_label_set_text(dPillStare, "IN CURAND");
    lv_obj_set_style_bg_color(dPillStare, C(0xFFB428), 0);
    lv_obj_set_style_text_color(dPillStare, C(0x1E0A32), 0);
    lv_label_set_text(dCand, a->cand);
  }
  if (lv_screen_active() != scrDetalii)
    lv_screen_load_anim(scrDetalii, LV_SCREEN_LOAD_ANIM_MOVE_LEFT, 260, 0, false);
}

// =====================================================================
//   SOS: sirena + locatia ta in timp real (pe ecran, pe PC prin cablu, pe telefon)
// =====================================================================
const int SOS_DIFUZOR = 26;   // conectorul "SPEAK" de pe placa (difuzor mic de 8 ohmi)
const int SOS_CANAL   = 4;    // canal PWM separat de cel al luminii ecranului

bool     sosActiv = false, sosMut = false;
lv_obj_t *sosEcran = nullptr, *sosHarta, *sosPin, *sosCoord, *sosLanga, *sosInfo, *sosIcon = nullptr;
float    sosX = 0, sosY = 0;            // pozitia pe harta, in pixeli
uint32_t sosStartMs = 0, sosUrmMs = 0;
int      sosNr = 0, sosFrecv = -1;

double latDin(float y) { return HARTA_LAT_SUS - (HARTA_LAT_SUS - HARTA_LAT_JOS) * y / 320.0; }
double lonDin(float x) { return HARTA_LON_ST + (HARTA_LON_DR - HARTA_LON_ST) * x / 240.0; }

const char* reperApropiat(float x, float y) {
  int best = 0;
  float dMin = 1e9;
  for (int k = 0; k < NR_REPERE; k++) {
    float dx = REPERE[k].x - x, dy = REPERE[k].y - y, d = dx * dx + dy * dy;
    if (d < dMin) { dMin = d; best = k; }
  }
  return REPERE[best].nume;
}

void sunet(int f) {                                       // 0 = liniste
  if (f == sosFrecv) return;
  sosFrecv = f;
  ledcWriteTone(SOS_DIFUZOR, f);
  if (sosIcon) lv_label_set_text(sosIcon, f == 0 ? LV_SYMBOL_MUTE : (f > 800 ? LV_SYMBOL_VOLUME_MAX : LV_SYMBOL_VOLUME_MID));
}

static void animInelSOS(void* o, int32_t v) {             // cercuri rosii care pornesc din punctul tau
  lv_obj_t* r = (lv_obj_t*)o;
  int s = 16 + v * 52 / 1000;
  lv_obj_set_size(r, s, s);
  lv_obj_set_pos(r, 8 - s / 2, 8 - s / 2);
  lv_obj_set_style_border_opa(r, 255 - v * 255 / 1000, 0);
}
static void animBannerSOS(void* o, int32_t v) {           // bannerul rosu "pulseaza"
  lv_obj_set_style_bg_color((lv_obj_t*)o, lv_color_mix(C(0xFF2D45), C(0x8E0A1C), (uint8_t)v), 0);
}

// harta se misca astfel incat punctul tau sa fie in fereastra vizibila (y 62..200)
int sosDeplasareHarta(float y) { return constrain(131 - (int)y, -120, 62); }

void sosActualizeaza() {
  // Same simulated position as the main map. No GPS or fabricated accuracy.
  sosX = orbitX;
  sosY = orbitY;
  double lat = latDin(sosY), lon = lonDin(sosX);
  sosNr++;
  uint32_t sec = (millis() - sosStartMs) / 1000;
  const char* langa = reperApropiat(sosX, sosY);

  char t[96];
  snprintf(t, sizeof t, "%.5f\xC2\xB0 N   %.5f\xC2\xB0 E", lat, lon);
  lv_label_set_text(sosCoord, t);
  lv_label_set_text_fmt(sosLanga, LV_SYMBOL_GPS "  Langa: %s", langa);
  lv_label_set_text_fmt(sosInfo, "Simulare  " LV_SYMBOL_BULLET "  #%d", sosNr);

  int px = (int)sosX - 8, py = (int)sosY - 8;              // punctul se muta lin la noua pozitie
  if (lv_obj_get_x(sosPin) != px) anim(sosPin, animX, lv_obj_get_x(sosPin), px, 800, lv_anim_path_ease_in_out);
  if (lv_obj_get_y(sosPin) != py) anim(sosPin, animY, lv_obj_get_y(sosPin), py, 800, lv_anim_path_ease_in_out);
  int dy = sosDeplasareHarta(sosY);
  if (abs(dy - lv_obj_get_y(sosHarta)) > 10) anim(sosHarta, animY, lv_obj_get_y(sosHarta), dy, 800, lv_anim_path_ease_in_out);

  // pe PC (Serial Monitor, prin cablul USB)
  Serial.printf("SOS DEMO #%d | %02u:%02u | x=%d y=%d | %.5f N, %.5f E (estimare harta) | langa: %s\n",
                sosNr, (unsigned)(sec / 60), (unsigned)(sec % 60), orbitX, orbitY, lat, lon, langa);
  // pe telefon (daca e conectat), la fiecare 5 secunde
  if (sosNr % 5 == 1) {
    snprintf(t, sizeof t, "SOS DEMO! x=%d y=%d - langa %s", orbitX, orbitY, langa);
    trimiteTelefon(t);
  }
}

static void onSOSAnuleaza(lv_event_t*);
static void onSOSMut(lv_event_t*) {
  sosMut = !sosMut;
  Serial.println(sosMut ? "SOS: sunet oprit" : "SOS: sunet pornit");
}

void pornesteSOS() {
  if (sosActiv) return;
  navCloseMenu();
  ascundeNotif(true);
  ascundeSponsor(true);
  sosActiv = true; sosMut = false; sosNr = 0;
  sosX = orbitX; sosY = orbitY; // pozitie comuna, demonstrativa
  sosStartMs = millis(); sosUrmMs = millis();

  lv_obj_t* e = lv_obj_create(lv_layer_top());
  lv_obj_remove_style_all(e);
  lv_obj_set_size(e, 240, 320);
  lv_obj_set_style_bg_color(e, C(0x1E0A32), 0);
  lv_obj_set_style_bg_opa(e, LV_OPA_COVER, 0);
  lv_obj_add_flag(e, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_remove_flag(e, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_GESTURE_BUBBLE | LV_OBJ_FLAG_SCROLL_CHAIN));
  sosEcran = e;

  // harta (se misca dupa tine) + punctul tau cu cercuri care pulseaza
  sosHarta = panou(e, 0, sosDeplasareHarta(sosY), 240, 320, 0, 0, LV_OPA_TRANSP);
  imagineObj(sosHarta, &dscHarta, 0, 0);
  sosPin = panou(sosHarta, (int)sosX - 8, (int)sosY - 8, 16, 16, 0, 0, LV_OPA_TRANSP);
  lv_obj_add_flag(sosPin, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
  for (int k = 0; k < 2; k++) {
    lv_obj_t* r = panou(sosPin, 0, 0, 16, 16, LV_RADIUS_CIRCLE, 0xE0182D, LV_OPA_TRANSP, 0xE0182D, LV_OPA_COVER, 3);
    anim(r, animInelSOS, 0, 1000, 1300, lv_anim_path_ease_out, k * 650, true);
  }
  panou(sosPin, 0, 0, 16, 16, LV_RADIUS_CIRCLE, 0xE0182D, LV_OPA_COVER, ALB, LV_OPA_COVER, 3);
  panou(e, 0, 62, 240, 138, 0, 0, LV_OPA_TRANSP, 0xFF2D45, 210, 3);   // rama rosie in jurul hartii

  // bannerul de sus
  lv_obj_t* b = panou(e, 0, 0, 240, 62, 0, 0xFF2D45, LV_OPA_COVER);
  anim(b, animBannerSOS, 0, 255, 550, lv_anim_path_ease_in_out, 0, true, true);
  text(b, LV_SYMBOL_WARNING " SOS ACTIV", &lv_font_montserrat_24, ALB, 10, 6);
  text(b, "DEMO - fara confirmare", &lv_font_montserrat_12, ALB, 12, 38, 172);
  lv_obj_t* bm = buton(b, 188, 8, 46, 46, LV_SYMBOL_VOLUME_MAX, false, onSOSMut, nullptr, &lv_font_montserrat_24);
  lv_obj_set_style_bg_color(bm, C(0x000000), 0);
  lv_obj_set_style_bg_opa(bm, 60, 0);
  lv_obj_set_style_border_color(bm, C(ALB), 0);
  sosIcon = lv_obj_get_child(bm, 0);

  // panoul de jos cu locatia
  panou(e, 0, 200, 240, 120, 0, 0x1E0A32, 245);
  lv_obj_t* live = panou(e, 10, 207, 8, 8, LV_RADIUS_CIRCLE, 0xFF2D45, LV_OPA_COVER);
  anim(live, animOpa, LV_OPA_COVER, 40, 500, lv_anim_path_ease_in_out, 0, true, true);
  text(e, "POZITIE SIMULATA", &lv_font_montserrat_12, 0xFF8A98, 24, 204);
  sosCoord = text(e, "", &lv_font_montserrat_16, ALB, 10, 220, 222);
  sosLanga = text(e, "", &lv_font_montserrat_14, 0xFFD0D6, 10, 240, 222);
  sosInfo  = text(e, "", &lv_font_montserrat_12, LILA, 10, 258, 222);
  lv_obj_t* ba = buton(e, 8, 276, 224, 38, LV_SYMBOL_CLOSE "  ANULEAZA SOS", false, onSOSAnuleaza);
  lv_obj_set_style_bg_color(ba, C(0xE0182D), 0);
  lv_obj_set_style_bg_opa(ba, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_opa(ba, 180, LV_STATE_PRESSED);
  lv_obj_set_style_border_color(ba, C(ALB), 0);
  lv_obj_set_ext_click_area(ba, 6);

  Serial.println();
  Serial.println("==================== SOS NIBIRU ====================");
  Serial.println("SOS DEMO local activ. Pozitia simulata se afiseaza la fiecare secunda:");
}

void opresteSOS() {
  if (!sosActiv) return;
  sosActiv = false;
  sosIcon = nullptr;
  sunet(0);
  lv_obj_delete_async(sosEcran);
  sosEcran = nullptr;
  uint32_t sec = (millis() - sosStartMs) / 1000;
  Serial.printf("SOS anulat dupa %02u:%02u.\n", (unsigned)(sec / 60), (unsigned)(sec % 60));
  Serial.println("====================================================");
  trimiteTelefon("SOS anulat.");
  if ((int32_t)(urmatorMs - millis()) < 5000) urmatorMs = millis() + 5000;   // anunturile revin peste 5 s
}
static void onSOSAnuleaza(lv_event_t*) { opresteSOS(); }

void sosLoop() {
  if (!sosActiv) return;
  uint32_t acum = millis();
  sunet(sosMut ? 0 : ((acum / 450) % 2 ? 960 : 640));       // sirena pe doua tonuri
  if ((int32_t)(acum - sosUrmMs) >= 0) { sosUrmMs = acum + 1000; sosActualizeaza(); }
}

// =====================================================================
//                       PROGRAM (planificator + timere)
// =====================================================================
void intraInAplicatie() {
  if (inAplicatie) return;
  inAplicatie = true;
  urmatorMs = millis() + DEMO_START_SEC * 1000UL;
  lv_screen_load_anim(scrHarta, LV_SCREEN_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

void declanseaza(int i) {
  if (sosActiv) return;
  const Anunt& a = ANUNTURI[i];
  Serial.printf("Anunt %d: %s\n", i, a.titluNotif);
  if (a.ecran) arataSponsor(i);                       // sponsor -> tot ecranul
  else { ascundeSponsor(true); arataNotif(&a, i); }   // artist / influencer -> notificare de sus
  trimiteTelefon(String("[") + STILURI[a.tip].eticheta + "] " + a.titluNotif + " - " + a.subtitluNotif +
                 ": " + a.textNotif + " (" + a.unde + ")");
}

// urmatorul anunt de felul cerut (pe tot ecranul sau notificare), pornind de la pozitia data
int urmatorDeFel(bool ecranIntreg, uint8_t& poz) {
  for (int k = 0; k < NR_ANUNTURI; k++) {
    int i = (poz + k) % NR_ANUNTURI;
    if ((ANUNTURI[i].ecran != nullptr) == ecranIntreg) { poz = (i + 1) % NR_ANUNTURI; return i; }
  }
  return -1;
}

void planificator() {
  uint32_t acum = millis();
  // anunturile vin doar cand esti pe harta (nu te intrerup cand citesti detaliile);
  // daca a venit timpul cat erai in alta parte, anuntul apare imediat ce revii pe harta
  // Ordinea: RECLAMA (10 s) -> 10 s -> artist/influencer -> 10 s -> RECLAMA ...  (20 s intre reclame)
  // Cat timp e activ SOS-ul nu vine niciun anunt.
  bool peHarta = lv_screen_active() == scrHarta;
  if (peHarta && !sosActiv && !demoOprit && navDestination < 0 && !navMenu && (int32_t)(acum - urmatorMs) >= 0) {
    int nrIntreg = 0;
    for (int k = 0; k < NR_ANUNTURI; k++) nrIntreg += ANUNTURI[k].ecran != nullptr;
    bool amandoua = nrIntreg > 0 && nrIntreg < NR_ANUNTURI;    // exista si sponsori, si notificari
    bool sponsor = amandoua ? randSponsor : nrIntreg > 0;
    int i = urmatorDeFel(sponsor, sponsor ? posSponsor : posAltul);
    if (i >= 0) {
      declanseaza(i);
      uint32_t pauza = SPONSOR_PAUZA_SEC * 1000UL;
      if (sponsor) urmatorMs = acum + SPONSOR_TIMP_SEC * 1000UL + (amandoua ? pauza / 2 : pauza);
      else         urmatorMs = acum + (amandoua ? pauza - pauza / 2 : NOTIF_TIMP_SEC * 1000UL + pauza);
      randSponsor = !sponsor;
      if (!DEMO_REPETA && ++afisate >= NR_ANUNTURI) demoOprit = true;
    }
  }
  if (BALON_TIMP_SEC) {
    for (int i = 0; i < NR_ANUNTURI; i++) {
      BalonUI& b = baloane[i];
      if (b.img && !b.sparge && acum - b.aparutMs > BALON_TIMP_SEC * 1000UL) zboaraBalon(i);
    }
  }
}

static void timerUI(lv_timer_t*) {
  // bun venit: trece singur la harta
  if (!inAplicatie && lv_screen_active() == scrStart && !lv_obj_has_flag(grupBunVenit, LV_OBJ_FLAG_HIDDEN)) {
    int ramas = (int)START_AUTO_SEC - (int)((millis() - startAfisatMs) / 1000);
    if (ramas <= 0) intraInAplicatie();
    else if (ramas != ultimAuto) { ultimAuto = ramas; lv_label_set_text_fmt(lblAuto, "Mai tarziu (%d)", ramas); }
  }
  // notificarea: bara de timp + dispare singura (dar nu cat timp tii degetul pe ea)
  if (nCard) {
    uint32_t total = NOTIF_TIMP_SEC * 1000UL, trecut = millis() - nAparut;
    if (degetPeNotif() && trecut > total - 800) { nAparut = millis() - (total - 800); trecut = total - 800; }
    if (trecut >= total) ascundeNotif(false);
    else lv_bar_set_value(nBara, 1000 - (int32_t)((uint64_t)trecut * 1000 / total), LV_ANIM_OFF);
  }
  // reclama sponsorului: bara de timp, "Skip in 5..1" -> "Skip", dispare singura dupa 10 s
  if (sEcran) {
    uint32_t total = SPONSOR_TIMP_SEC * 1000UL, trecut = millis() - sAparut;
    if (atins && trecut > total - 800) { sAparut = millis() - (total - 800); trecut = total - 800; }
    int ramas = (int)SKIP_DUPA_SEC - (int)(trecut / 1000);
    if (ramas > 0) {
      if (ramas != sSkipRamas) { sSkipRamas = ramas; lv_label_set_text_fmt(sSkipLbl, "Skip in %d", ramas); }
    } else if (lv_obj_has_state(sSkip, LV_STATE_DISABLED)) {
      lv_obj_remove_state(sSkip, LV_STATE_DISABLED);
      lv_label_set_text(sSkipLbl, "Skip  " LV_SYMBOL_NEXT);
    }
    if (trecut >= total) ascundeSponsor(false);
    else lv_bar_set_value(sBara, 1000 - (int32_t)((uint64_t)trecut * 1000 / total), LV_ANIM_OFF);
  }
}

// ---------- comenzi de test din Serial Monitor ----------
String cmdSerial;

void capturaEcran() {
  Serial.println("CAPTURA_START");
  captura = true;
  lv_obj_invalidate(lv_screen_active());
  lv_refr_now(NULL);
  captura = false;
  Serial.println("CAPTURA_STOP");
}

static void orbitPrintMemory() {
  const uint32_t internalCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  const uint32_t dmaCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA;
  Serial.printf("ORBIT H | BLE=%s | SOS=%s | RECLAMA=%s\n",
                bleConectat ? "connected" : (bleActiv ? "active" : "off"),
                sosActiv ? "on" : "off", sEcran ? "on" : "off");
  Serial.printf("Free heap: %u bytes\n", (unsigned)ESP.getFreeHeap());
  Serial.printf("Min free heap: %u bytes\n", (unsigned)ESP.getMinFreeHeap());
  Serial.printf("Internal free: %u bytes\n", (unsigned)heap_caps_get_free_size(internalCaps));
  Serial.printf("Internal largest block: %u bytes\n", (unsigned)heap_caps_get_largest_free_block(internalCaps));
  Serial.printf("DMA free: %u bytes\n", (unsigned)heap_caps_get_free_size(dmaCaps));
  Serial.printf("DMA largest block: %u bytes\n", (unsigned)heap_caps_get_largest_free_block(dmaCaps));
}

// Shared ORBIT protocol: no allocations in parsing, strict integer range.
static void orbitReply(const char* line, bool viaBLE) {
  Serial.println(line);
  if (viaBLE && bleConectat) bleSerial.println(line);
}

static bool orbitReadCoord(const char*& p, unsigned limit, int& value) {
  if (*p < '0' || *p > '9') return false;
  unsigned n = 0;
  do {
    n = n * 10u + (unsigned)(*p++ - '0');
    if (n > limit) return false;
  } while (*p >= '0' && *p <= '9');
  value = (int)n;
  return true;
}

static bool orbitCommand(const char* line, bool viaBLE) {
  if (strncmp(line, "ORBIT|", 6) != 0) return false;
  const char* p = line + 6;
  char response[96];
  if (strcmp(p, "PING") == 0) {
    orbitReply("ORBIT|PONG|1", viaBLE);
  } else if (strcmp(p, "STATUS") == 0) {
    snprintf(response, sizeof(response), "ORBIT|STATUS|BLE=%s|SOS=%u|POS=%d,%d|DEMO=1",
             bleConectat ? "connected" : (bleActiv ? "active" : "off"),
             (unsigned)sosActiv, orbitX, orbitY);
    orbitReply(response, viaBLE);
  } else if (strcmp(p, "NAV?") == 0) {
    navReport(viaBLE);
  } else if (strcmp(p, "NAV|STOP") == 0) {
    navSetDestination(-1, viaBLE);
  } else if (strncmp(p, "NAV|", 4) == 0) {
    p += 4; int id;
    if (!orbitReadCoord(p, OrbitNav::D - 1, id) || *p != 0) orbitReply("ORBIT|ERR|NAV_RANGE", viaBLE);
    else navSetDestination(id, viaBLE);
  } else if (strcmp(p, "POS?") == 0) {
    snprintf(response, sizeof(response), "ORBIT|POS|%d|%d|DEMO", orbitX, orbitY);
    orbitReply(response, viaBLE);
  } else if (strncmp(p, "POS|", 4) == 0) {
    p += 4;
    int x, y;
    if (!orbitReadCoord(p, 239, x) || *p != '|') {
      orbitReply("ORBIT|ERR|POS_RANGE", viaBLE);
    } else {
      ++p;
      if (!orbitReadCoord(p, 319, y) || *p != 0) {
        orbitReply("ORBIT|ERR|POS_RANGE", viaBLE);
      } else {
        if (x != orbitX || y != orbitY) {
          orbitX = x; orbitY = y;
          orbitUpdateMarker();
          navUpdate();
        }
        snprintf(response, sizeof(response), "ORBIT|POS|%d|%d|DEMO", orbitX, orbitY);
        orbitReply(response, viaBLE);
        if (navDestination >= 0) navReport(viaBLE);
      }
    }
  } else orbitReply("ORBIT|ERR|UNKNOWN", viaBLE);
  return true;
}

void comandaSerial(String s) {
  s.trim();
  if (orbitCommand(s.c_str(), false)) return;
  if (s == "H") orbitPrintMemory();
  else if (sosActiv && s != "O") Serial.println("ORBIT|ERR|SOS_ACTIVE");
  else if (s == "S") capturaEcran();
  else if (s == "N") { urmatorMs = millis(); demoOprit = false; Serial.println("OK urmator"); }
  else if (s == "P") { demoOprit = !demoOprit; Serial.println(demoOprit ? "Demo oprit" : "Demo pornit"); }
  else if (s == "O") { if (sosActiv) opresteSOS(); else pornesteSOS(); }
  else if (s.startsWith("A ")) {                      // arata acum anuntul cu numarul dat (0 = primul)
    int k = s.substring(2).toInt();
    if (k >= 0 && k < NR_ANUNTURI) declanseaza(k);
  }
  else if (s == "C") {                                // refa calibrarea: sterge-o si reporneste
    memorie.begin("nibiru", false); memorie.remove("cal5"); memorie.end();
    Serial.println("Calibrare stearsa, repornesc...");
    delay(100);
    ESP.restart();
  }
  else if (s.startsWith("T ")) {
    int sp = s.indexOf(' ', 2);
    simX = s.substring(2, sp).toInt();
    simY = s.substring(sp + 1).toInt();
    simPanaLa = millis() + 150;
  }
  else if (s.length()) Serial.println("Comenzi: H = memorie, N = anuntul urmator, A k = anuntul k, P = pauza demo, O = SOS, T x y = atingere, S = captura ecran, C = recalibrare");
}

void serialLoop() {
  static bool discard = false;
  for (unsigned budget = 64; budget && Serial.available(); --budget) {
    int c = Serial.read();
    if (c < 0) break;
    if (c == '\n' || c == '\r') {
      if (!discard && cmdSerial.length()) comandaSerial(cmdSerial);
      cmdSerial = "";
      discard = false;
    } else if (!discard) {
      if (c == 0 || cmdSerial.length() >= 40) {
        discard = true; cmdSerial = "";
        Serial.println("ORBIT|ERR|FRAME");
      } else cmdSerial += (char)c;
    }
  }
}

void led(uint32_t c) {
  static uint32_t previous = UINT32_MAX;
  if (c == previous) return;
  previous = c;
  digitalWrite(LED_R, ((c >> 16) & 0xFF) > 150 ? LOW : HIGH);
  digitalWrite(LED_G, ((c >> 8) & 0xFF) > 150 ? LOW : HIGH);
  digitalWrite(LED_B, (c & 0xFF) > 150 ? LOW : HIGH);
}

static bool orbitReady = false;

void setup() {
  Serial.begin(115200);
  pinMode(LED_R, OUTPUT); pinMode(LED_G, OUTPUT); pinMode(LED_B, OUTPUT);
  led(0);
  ledcAttachChannel(SOS_DIFUZOR, 1000, 10, SOS_CANAL);   // difuzorul (sirena SOS)
  sunet(0);
  randomSeed(esp_random());

  tft.init();
  tft.setRotation(ROTATIE);
  tft.setBrightness(200);

  delay(100);
  int32_t x, y;
  bool recalibrare = tft.getTouchRaw(&x, &y) > 0;  // degetul pe ecran la pornire -> recalibrare
  if (recalibrare) {
    tft.fillScreen(FUNDAL_CAL);
    textCal("Ridica degetul...", 160, &fonts::FreeSansBold9pt7b);
    while (tft.getTouchRaw(&x, &y)) delay(10);
    delay(300);
  }
  calibrareTouch(recalibrare);

  // LVGL
  lv_init();
  lv_tick_set_cb(tickCb);
  lv_display_t* disp = lv_display_create(240, 320);
  lv_display_set_flush_cb(disp, flushCb);
  const uint32_t BUF = 240 * 40 * 2;
  void* b1 = heap_caps_malloc(BUF, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!b1) {
    Serial.println("ORBIT FATAL: display buffer allocation failed");
    tft.fillScreen(FUNDAL_CAL);
    textCal("Display memory error", 160);
    return;
  }
  void* b2 = heap_caps_malloc(BUF, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!b2) Serial.println("ORBIT WARN: single display buffer");
  lv_display_set_buffers(disp, b1, b2, BUF, LV_DISPLAY_RENDER_MODE_PARTIAL);
  lv_indev_t* indev = lv_indev_create();
  lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
  lv_indev_set_read_cb(indev, touchCb);

  incarcaImagini();
  construiesteHarta();
  construiesteDetalii();
  construiesteStart();
  lv_timer_create(timerUI, 40, nullptr);

  lv_screen_load(scrStart);
  startAfisatMs = millis();
  orbitReady = true;
  Serial.println("ORBIT NAVIGATE v0.2 | protocol 1 | DEMO");
  Serial.printf("NIBIRU pornit. Memorie libera: %u\n", (unsigned)ESP.getFreeHeap());
}

void loop() {
  if (!orbitReady) { delay(100); return; }
  lv_timer_handler();
  serialLoop();
  bleLoop();
  if (inAplicatie) planificator();
  sosLoop();
  bool clipeste = (millis() / 300) % 2;                 // LED-ul de pe spate clipeste in culoarea anuntului
  if (sosActiv) led((millis() / 250) % 2 ? 0xFF0000 : 0x0000FF);   // SOS: rosu / albastru
  else if (clipeste && sEcran && sA) led(sA->ecran->fundalSus);
  else if (clipeste && nCard && nA) led(STILURI[nA->tip].culoare);
  else led(0);
  delay(3);
}
