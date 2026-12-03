// ============================================================================
//  sensores.h  -  Lectura y calibracion de DS18B20, pH (ADS1115) y TDS
//  Librerias (Gestor de librerias de Arduino):
//    - OneWire (Paul Stoffregen)
//    - DallasTemperature (Miles Burton)
//    - Adafruit ADS1X15
//  Placa: "ESP32 Dev Module" (arduino-esp32 2.x o 3.x)
// ============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_ADS1X15.h>
#include <Preferences.h>
#include "config.h"

// ---------------------------------------------------------------------------
//  Utilidades
// ---------------------------------------------------------------------------
// Media recortada: descarta el minimo y el maximo. Devuelve media y desviacion.
static void mediaRecortada(float *v, int n, float &media, float &desv) {
  for (int i = 1; i < n; i++) {                     // ordenacion por insercion
    float x = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  int a = (n > 4) ? 1 : 0, b = (n > 4) ? n - 1 : n;
  double s = 0; for (int i = a; i < b; i++) s += v[i];
  media = (float)(s / (b - a));
  double q = 0; for (int i = a; i < b; i++) q += (v[i] - media) * (v[i] - media);
  desv = (b - a > 1) ? (float)sqrt(q / (b - a - 1)) : 0.0f;
}

// ---------------------------------------------------------------------------
//  1) Temperatura: 2 x DS18B20 en un bus (modo normal, 12 bits, sin bloqueo)
// ---------------------------------------------------------------------------
struct LecturaTemp {
  float t1 = NAN, t2 = NAN, prom = NAN;
  bool ok1 = false, ok2 = false;
  bool difExcesiva = false;           // |t1-t2| > TEMP_DIF_MAX_C
};

class BusTemp {
 public:
  BusTemp() : _ow(PIN_ONEWIRE), _ds(&_ow) {}
  int begin() {
    _ds.begin();
    _ds.setResolution(12);            // 0,0625 C ; 750 ms
    _ds.setWaitForConversion(false);  // no bloquear: se espera con millis()
    _n = _ds.getDeviceCount();
    _ok[0] = _ok[1] = false;
    for (int i = 0; i < 2 && i < _n; i++) _ok[i] = _ds.getAddress(_dir[i], i);
    return _n;
  }
  int cantidad() const { return _n; }
  void intercambiar() {               // cambia cual sonda es "1" y cual "2"
    uint8_t t[8]; memcpy(t, _dir[0], 8); memcpy(_dir[0], _dir[1], 8); memcpy(_dir[1], t, 8);
    bool b = _ok[0]; _ok[0] = _ok[1]; _ok[1] = b;
  }
  void iniciar() { _ds.requestTemperatures(); _t0 = millis(); _pendiente = true; }
  bool listo() const { return _pendiente && (millis() - _t0 >= 800); } // 750 ms + margen
  bool pendiente() const { return _pendiente; }
  LecturaTemp leer() {
    LecturaTemp r; _pendiente = false;
    if (_ok[0]) { r.t1 = _ds.getTempC(_dir[0]); r.ok1 = valida(r.t1); }
    if (_ok[1]) { r.t2 = _ds.getTempC(_dir[1]); r.ok2 = valida(r.t2); }
    if (r.ok1 && r.ok2) { r.prom = 0.5f * (r.t1 + r.t2); r.difExcesiva = fabsf(r.t1 - r.t2) > TEMP_DIF_MAX_C; }
    else if (r.ok1) r.prom = r.t1;
    else if (r.ok2) r.prom = r.t2;
    return r;
  }
  // Medicion bloqueante (para pruebas simples)
  LecturaTemp medir() { iniciar(); while (!listo()) delay(5); return leer(); }
  void direccion(int i, char *buf) const {   // "28-AA-BB-..." para imprimir
    buf[0] = 0; if (i >= 2 || !_ok[i]) return;
    for (int k = 0; k < 8; k++) { char t[4]; snprintf(t, sizeof t, k ? "-%02X" : "%02X", _dir[i][k]); strcat(buf, t); }
  }
 private:
  static bool valida(float t) {       // -127 = desconectado ; 85,0 = valor de arranque
    return t > -55.0f && t < 125.0f && t != DEVICE_DISCONNECTED_C && t != 85.0f;
  }
  OneWire _ow; DallasTemperature _ds;
  uint8_t _dir[2][8]; bool _ok[2]; int _n = 0; uint32_t _t0 = 0; bool _pendiente = false;
};

// ---------------------------------------------------------------------------
//  2) pH: modulo pH-4502C -> divisor 2 x 10 k -> ADS1115 (AIN1), +/-4,096 V
//     Modelo: V = V_iso + m25 * ((T+273,15)/298,15) * (pH - 7)
//     V_iso: tension en pH 7 (punto isopotencial, no depende de T)
//     m25  : pendiente a 25 C en V/pH, en el dominio del ADS1115 (negativa
//            en este modulo: la tension baja al subir el pH)
//     La temperatura corrige la pendiente (ecuacion de Nernst).
// ---------------------------------------------------------------------------
struct CalPH {
  float vIso = NAN, m25 = NAN;        // parametros calibrados
  bool ok = false;
  // puntos usados (para el informe)
  float ph1 = NAN, v1 = NAN, t1 = NAN, ph2 = NAN, v2 = NAN, t2 = NAN;
};

// Valores nominales SOLO para pruebas sin calibrar (modulo tipico ~0,18 V/pH
// a la salida del modulo, la mitad tras el divisor). VERIFICAR con tu modulo.
#define PH_NOMINAL_VISO  1.250f
#define PH_NOMINAL_M25  (-0.090f)

static float phDesdeVolt(float v, float tC, const CalPH &c) {
  float viso = c.ok ? c.vIso : PH_NOMINAL_VISO;
  float m25  = c.ok ? c.m25  : PH_NOMINAL_M25;
  if (isnan(tC)) tC = 25.0f;
  float m = m25 * (tC + 273.15f) / 298.15f;
  return 7.0f + (v - viso) / m;
}

// Calcula vIso y m25 con dos tampones medidos a (posiblemente) distinta T.
static bool calcularCalPH(CalPH &c, float ph1, float v1, float t1, float ph2, float v2, float t2) {
  float a1 = ((t1 + 273.15f) / 298.15f) * (ph1 - 7.0f);
  float a2 = ((t2 + 273.15f) / 298.15f) * (ph2 - 7.0f);
  if (fabsf(a1 - a2) < 0.5f) return false;           // tampones demasiado parecidos
  float m25 = (v1 - v2) / (a1 - a2);
  float viso = v1 - m25 * a1;
  c.m25 = m25; c.vIso = viso; c.ok = true;
  c.ph1 = ph1; c.v1 = v1; c.t1 = t1; c.ph2 = ph2; c.v2 = v2; c.t2 = t2;
  return true;
}

class SensorPH {
 public:
  bool begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000);                           // 100 kHz a traves del ISO1540
    if (!_ads.begin(ADS_DIRECCION, &Wire)) return false;
    _ads.setGain(GAIN_ONE);                          // +/-4,096 V ; 125 uV/LSB
    _ads.setDataRate(RATE_ADS1115_128SPS);
    return true;
  }
  // Lectura en voltios (dominio ADS1115). Devuelve media recortada y desviacion.
  float leerVolt(float *desv = nullptr, int n = PH_N_MUESTRAS) {
    float buf[128]; if (n > 128) n = 128;
    for (int i = 0; i < n; i++) buf[i] = _ads.computeVolts(_ads.readADC_SingleEnded(ADS_CANAL_PH));
    float m, d; mediaRecortada(buf, n, m, d);
    if (desv) *desv = d;
    return m;
  }
 private:
  Adafruit_ADS1115 _ads;
};

// ---------------------------------------------------------------------------
//  3) TDS / CE: modulo TDS V1.0 -> ADC1 (GPIO35, 11 dB). Energizado por GPIO26.
//     Polinomio del fabricante (DFRobot Gravity TDS, supuesto igual al SEN0244):
//        EC25[uS/cm] = 133,42 V^3 - 255,86 V^2 + 857,39 V
//     con V compensada por temperatura: V / (1 + 0,02 (T - 25))   (Cap. 7, ec. CE a 25 C)
//     Calibracion con patron(es) de conductividad: 1 punto (factor k) o 2 puntos (recta).
// ---------------------------------------------------------------------------
struct CalTDS {
  int n = 0;                                          // 0, 1 o 2 puntos
  float ref[2] = {NAN, NAN};                          // uS/cm del patron
  float raw[2] = {NAN, NAN};                          // uS/cm medido sin calibrar (a 25 C)
};

static float ecBruta25(float vVolt, float tC) {
  if (isnan(tC)) tC = 25.0f;
  float vc = vVolt / (1.0f + 0.02f * (tC - 25.0f));
  float ec = 133.42f * vc * vc * vc - 255.86f * vc * vc + 857.39f * vc;
  return ec < 0 ? 0 : ec;
}

// Aplica la calibracion (uS/cm a 25 C).
static float ecCalibrada(float ecRaw, const CalTDS &c) {
  if (c.n == 0) return ecRaw;
  if (c.n == 1) return ecRaw * (c.ref[0] / c.raw[0]);
  float den = c.raw[1] - c.raw[0];
  if (fabsf(den) < 1.0f) return ecRaw * (c.ref[0] / c.raw[0]);
  float a = (c.ref[1] - c.ref[0]) / den;
  float b = c.ref[0] - a * c.raw[0];
  return a * ecRaw + b;
}

class SensorTDS {
 public:
  void begin() {
    pinMode(PIN_TDS_PWR, OUTPUT); digitalWrite(PIN_TDS_PWR, LOW);
    analogSetPinAttenuation(PIN_TDS_ADC, ADC_11db);
    analogReadResolution(12);
  }
  void energizar(bool on) { digitalWrite(PIN_TDS_PWR, on ? HIGH : LOW); }
  // Mide: energiza, espera, promedia y apaga (si apagar=true). Voltios en el pin del ADC.
  float leerVolt(float *desv = nullptr, bool apagar = true) {
    energizar(true); delay(TDS_ESPERA_MS);
    float buf[128]; int n = TDS_N_MUESTRAS > 128 ? 128 : TDS_N_MUESTRAS;
    for (int i = 0; i < n; i++) { buf[i] = analogReadMilliVolts(PIN_TDS_ADC) / 1000.0f; delayMicroseconds(800); }
    if (apagar) energizar(false);
    float m, d; mediaRecortada(buf, n, m, d);
    if (desv) *desv = d;
    return m;
  }
};

// ---------------------------------------------------------------------------
//  4) Flotadores (contacto seco a GND, pull-up interno, antirrebote simple)
// ---------------------------------------------------------------------------
class Flotadores {
 public:
  void begin() { pinMode(PIN_FLOT_BAJO, INPUT_PULLUP); pinMode(PIN_FLOT_ALTO, INPUT_PULLUP); }
  // Nivel bajo: contacto CERRADO (LOW) = nivel correcto. Abierto = falta solucion o cable roto.
  bool nivelMinimoOK() { return leer(PIN_FLOT_BAJO) == LOW; }
  // Nivel alto: contacto CERRADO (LOW) = tanque lleno (no anadir agua).
  bool nivelMaximo()   { return leer(PIN_FLOT_ALTO) == LOW; }
 private:
  static int leer(int pin) {                         // 5 lecturas iguales seguidas
    int a = digitalRead(pin);
    for (int i = 0; i < 4; i++) { delay(2); if (digitalRead(pin) != a) return HIGH; }
    return a;
  }
};

// ---------------------------------------------------------------------------
//  Persistencia de calibraciones en NVS
// ---------------------------------------------------------------------------
static void guardarCalPH(const CalPH &c) {
  Preferences p; p.begin("cal_ph", false);
  p.putFloat("viso", c.vIso); p.putFloat("m25", c.m25);
  p.putFloat("ph1", c.ph1); p.putFloat("v1", c.v1); p.putFloat("t1", c.t1);
  p.putFloat("ph2", c.ph2); p.putFloat("v2", c.v2); p.putFloat("t2", c.t2);
  p.putBool("ok", c.ok); p.end();
}
static CalPH cargarCalPH() {
  CalPH c; Preferences p; p.begin("cal_ph", true);
  c.ok = p.getBool("ok", false);
  if (c.ok) { c.vIso = p.getFloat("viso", NAN); c.m25 = p.getFloat("m25", NAN);
    c.ph1 = p.getFloat("ph1", NAN); c.v1 = p.getFloat("v1", NAN); c.t1 = p.getFloat("t1", NAN);
    c.ph2 = p.getFloat("ph2", NAN); c.v2 = p.getFloat("v2", NAN); c.t2 = p.getFloat("t2", NAN); }
  p.end(); return c;
}
static void borrarCalPH() { Preferences p; p.begin("cal_ph", false); p.clear(); p.end(); }

static void guardarCalTDS(const CalTDS &c) {
  Preferences p; p.begin("cal_tds", false);
  p.putInt("n", c.n);
  p.putFloat("ref0", c.ref[0]); p.putFloat("raw0", c.raw[0]);
  p.putFloat("ref1", c.ref[1]); p.putFloat("raw1", c.raw[1]); p.end();
}
static CalTDS cargarCalTDS() {
  CalTDS c; Preferences p; p.begin("cal_tds", true);
  c.n = p.getInt("n", 0);
  if (c.n >= 1) { c.ref[0] = p.getFloat("ref0", NAN); c.raw[0] = p.getFloat("raw0", NAN); }
  if (c.n >= 2) { c.ref[1] = p.getFloat("ref1", NAN); c.raw[1] = p.getFloat("raw1", NAN); }
  p.end(); return c;
}
static void borrarCalTDS() { Preferences p; p.begin("cal_tds", false); p.clear(); p.end(); }
