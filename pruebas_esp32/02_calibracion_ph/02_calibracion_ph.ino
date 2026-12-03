// ============================================================================
//  PRUEBA 2 - Calibracion del pH (pH-4502C + ADS1115) con compensacion de T
//  Hardware: electrodo BNC -> modulo pH-4502C -> divisor 2x10k -> ADS1115 (AIN1)
//            DS18B20 en el mismo liquido que el electrodo (mide la T de cada tampon).
//  Modelo: pH = 7 + (V - V_iso) / ( m25 * (T+273,15)/298,15 )   (Nernst)
//  PROCEDIMIENTO (comandos por monitor serie, 115200, "Nueva linea"):
//    1. Enjuaga el electrodo con agua destilada y secalo con suavidad.
//    2. Sumergelo en el tampon de 7,00 junto al DS18B20 y envia:   c1 7.00
//    3. Enjuaga y sumergelo en el tampon de 4,01 y envia:          c2 4.01
//       (el valor puede ajustarse a la T real del tampon segun la tabla del fabricante)
//    4. Envia 'g' para guardar en la memoria NVS.
//    5. Verificacion: sumerge el tampon de 10,01 y envia:          x 10.01
//  Otros: v (lectura continua on/off) | p (ver parametros) | l (cargar NVS) | r (borrar)
//  Cada captura espera a que la lectura sea estable (rango < 3 mV en 10 s) o
//  se fuerza con 'f'.
// ============================================================================
#include "sensores.h"

BusTemp temp; SensorPH sph; CalPH cal;
bool continuo = true;

// Primer punto y segundo punto pendientes
bool tengo1 = false, tengo2 = false;
float P1ph, P1v, P1t, P2ph, P2v, P2t;

float tempActual() {                     // temperatura medida (bloqueante, 0,8 s)
  LecturaTemp r = temp.medir();
  if (isnan(r.prom)) { Serial.println("# AVISO: sin lectura de temperatura, se usa 25,0 C"); return 25.0f; }
  if (r.difExcesiva) Serial.println("# AVISO: las sondas difieren mas de 2 C");
  return r.prom;
}

// Espera estabilidad y devuelve la media de voltaje y la temperatura promedio.
bool capturar(float &vOut, float &tOut) {
  const int VENT = 10; float ventana[VENT]; int k = 0, llenas = 0;
  uint32_t t0 = millis(); bool forzar = false;
  Serial.println("# Esperando estabilidad (rango < 3 mV en 10 s)... 'f' para forzar");
  while (millis() - t0 < 180000UL) {
    while (Serial.available()) if (Serial.read() == 'f') forzar = true;
    float v = sph.leerVolt(); ventana[k] = v; k = (k + 1) % VENT; if (llenas < VENT) llenas++;
    float mn = 1e9, mx = -1e9; for (int i = 0; i < llenas; i++) { mn = min(mn, ventana[i]); mx = max(mx, ventana[i]); }
    Serial.printf("#   V=%.4f  rango(10s)=%.1f mV\n", v, (mx - mn) * 1000.0f);
    if ((llenas == VENT && (mx - mn) < 0.003f) || forzar) break;
    delay(700);
  }
  // Promedio final de 10 lecturas
  double s = 0; for (int i = 0; i < 10; i++) { s += sph.leerVolt(); delay(100); }
  vOut = (float)(s / 10.0); tOut = tempActual();
  return true;
}

void imprimirParametros() {
  if (!cal.ok) { Serial.println("# Sin calibracion: se usan valores NOMINALES (solo referencia)"); return; }
  Serial.printf("# V_iso (pH 7) = %.4f V | m25 = %.5f V/pH (ADS) = %.1f mV/pH en la salida del modulo\n",
                cal.vIso, cal.m25, fabsf(cal.m25) * 2000.0f);
  Serial.printf("# Punto 1: pH %.2f  V=%.4f  T=%.2f C | Punto 2: pH %.2f  V=%.4f  T=%.2f C\n",
                cal.ph1, cal.v1, cal.t1, cal.ph2, cal.v2, cal.t2);
  Serial.println("# Un electrodo ideal da 59,16 mV/pH a 25 C antes de la ganancia del modulo;");
  Serial.println("# compara la pendiente entre calibraciones: una caida >10-15 % indica electrodo gastado. (VERIFICAR ganancia del modulo)");
}

void setup() {
  Serial.begin(115200); delay(500);
  Serial.println("\n# PRUEBA 2: calibracion de pH con compensacion de temperatura");
  temp.begin();
  if (!sph.begin()) Serial.println("# ERROR: no se encuentra el ADS1115 (revisa I2C, ISO1540 y la alimentacion de 5V_S)");
  cal = cargarCalPH();
  Serial.println(cal.ok ? "# Calibracion cargada desde NVS" : "# Sin calibracion guardada");
  imprimirParametros();
  Serial.println("# Comandos: c1 <pH> | c2 <pH> | g | x <pH> | v | p | l | r");
  Serial.println("ms,T_C,V_ads,desv_mV,pH");
}

void loop() {
  static uint32_t tAnt = 0;
  if (Serial.available()) {
    String l = Serial.readStringUntil('\n'); l.trim();
    if (l.startsWith("c1") || l.startsWith("c2")) {
      float val = l.substring(2).toFloat(); if (val < 1 || val > 13) val = (l[1] == '1') ? 7.00f : 4.01f;
      float v, t; Serial.printf("# Capturando tampon pH %.2f ...\n", val); capturar(v, t);
      if (l[1] == '1') { P1ph = val; P1v = v; P1t = t; tengo1 = true; }
      else             { P2ph = val; P2v = v; P2t = t; tengo2 = true; }
      Serial.printf("# Punto guardado: pH %.2f  V=%.4f V  T=%.2f C\n", val, v, t);
      if (tengo1 && tengo2) {
        if (calcularCalPH(cal, P1ph, P1v, P1t, P2ph, P2v, P2t)) { Serial.println("# Calibracion calculada (no guardada todavia: envia 'g')"); imprimirParametros(); }
        else Serial.println("# ERROR: los dos tampones deben diferir en al menos 1 unidad de pH");
      }
    } else if (l == "g") {
      if (cal.ok) { guardarCalPH(cal); Serial.println("# Calibracion guardada en NVS"); } else Serial.println("# Nada que guardar");
    } else if (l.startsWith("x")) {
      float val = l.substring(1).toFloat(); if (val < 1) val = 10.01f;
      float v, t; capturar(v, t); float ph = phDesdeVolt(v, t, cal);
      Serial.printf("# VERIFICACION: tampon %.2f -> medido %.3f (error %+.3f pH, T=%.2f C)\n", val, ph, ph - val, t);
      Serial.println(fabsf(ph - val) <= 0.25f ? "# CUMPLE |error| <= 0,25 pH (criterio de diseno)" : "# NO CUMPLE |error| <= 0,25 pH");
    } else if (l == "v") continuo = !continuo;
    else if (l == "p") imprimirParametros();
    else if (l == "l") { cal = cargarCalPH(); imprimirParametros(); }
    else if (l == "r") { borrarCalPH(); cal = CalPH(); tengo1 = tengo2 = false; Serial.println("# Calibracion borrada"); }
  }
  if (continuo && millis() - tAnt >= 1500) {
    tAnt = millis(); float t = tempActual(); float d; float v = sph.leerVolt(&d);
    Serial.printf("%lu,%.2f,%.4f,%.2f,%.3f%s\n", (unsigned long)millis(), t, v, d * 1000.0f,
                  phDesdeVolt(v, t, cal), cal.ok ? "" : "  (SIN CALIBRAR)");
  }
}
