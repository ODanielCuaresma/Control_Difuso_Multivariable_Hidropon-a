// ============================================================================
//  PRUEBA 3 - Calibracion del TDS / CE con compensacion por temperatura
//  Hardware: modulo TDS V1.0 -> GPIO35 (ADC1, 11 dB), alimentado desde GPIO26 solo al medir.
//            DS18B20 en el mismo liquido (mide la T de cada patron).
//  Calculo: EC25 = 133,42 V^3 - 255,86 V^2 + 857,39 V  [uS/cm], con V/(1+0,02 (T-25)).
//  PROCEDIMIENTO (monitor serie 115200, "Nueva linea"):
//    1. Enjuaga la sonda con agua destilada. Sumergela (sin tocar el fondo ni las paredes)
//       en el patron de 1413 uS/cm junto al DS18B20 y espera ~1 min a que se equilibre la T.
//    2. Envia:   c1 1413     -> calibracion de 1 punto (factor k)
//    3. (Opcional, 2 puntos) con un patron cercano a 1,8 mS/cm o 2,76 mS/cm:  c2 2760
//    4. 'g' guarda en NVS.  'x <uS/cm>' verifica con otro patron.
//  Otros: v (lectura continua) | p (parametros) | l (cargar) | r (borrar)
//  NOTA: el patron de 1413 uS/cm esta definido a 25 C; la compensacion lo lleva a 25 C.
// ============================================================================
#include "sensores.h"

BusTemp temp; SensorTDS tds; CalTDS cal;
bool continuo = true;

float tempActual() {
  LecturaTemp r = temp.medir();
  if (isnan(r.prom)) { Serial.println("# AVISO: sin lectura de temperatura, se usa 25,0 C"); return 25.0f; }
  return r.prom;
}

// Promedio de varias lecturas tras energizar el modulo (cada una con su ciclo ON/OFF).
void leerRaw(float &ecRaw, float &v, float &t, float &desv) {
  t = tempActual();
  double sv = 0; float dmax = 0;
  for (int i = 0; i < 5; i++) { float d; sv += tds.leerVolt(&d); dmax = max(dmax, d); delay(200); }
  v = (float)(sv / 5.0); desv = dmax;
  ecRaw = ecBruta25(v, t);
}

void imprimirParametros() {
  Serial.printf("# Puntos de calibracion: %d\n", cal.n);
  if (cal.n >= 1) Serial.printf("#   P1: patron %.0f uS/cm, medido %.1f uS/cm (k=%.4f)\n", cal.ref[0], cal.raw[0], cal.ref[0] / cal.raw[0]);
  if (cal.n >= 2) Serial.printf("#   P2: patron %.0f uS/cm, medido %.1f uS/cm\n", cal.ref[1], cal.raw[1]);
  Serial.println("# Factor TDS=0,5: ppm = uS/cm x 0,5 ; mS/cm = uS/cm / 1000");
}

void setup() {
  Serial.begin(115200); delay(500);
  Serial.println("\n# PRUEBA 3: calibracion de TDS/CE con compensacion de temperatura");
  temp.begin(); tds.begin();
  cal = cargarCalTDS(); Serial.println(cal.n ? "# Calibracion cargada desde NVS" : "# Sin calibracion guardada");
  imprimirParametros();
  Serial.println("# Comandos: c1 <uS/cm> | c2 <uS/cm> | g | x <uS/cm> | v | p | l | r");
  Serial.println("ms,T_C,V_adc,desv_mV,EC_raw_uS,EC_cal_mS");
}

void loop() {
  static uint32_t tAnt = 0;
  if (Serial.available()) {
    String l = Serial.readStringUntil('\n'); l.trim();
    if (l.startsWith("c1") || l.startsWith("c2")) {
      float ref = l.substring(2).toFloat(); if (ref < 100) ref = 1413.0f;
      float ec, v, t, d; leerRaw(ec, v, t, d);
      int i = (l[1] == '1') ? 0 : 1;
      if (i == 1 && cal.n < 1) { Serial.println("# Primero calibra el punto 1 (c1)"); }
      else {
        cal.ref[i] = ref; cal.raw[i] = ec; cal.n = i + 1;
        Serial.printf("# Punto %d: patron %.0f uS/cm | V=%.4f V (desv %.1f mV) | T=%.2f C | medido %.1f uS/cm\n", i + 1, ref, v, d * 1000, t, ec);
        imprimirParametros();
        Serial.println("# (no guardada todavia: envia 'g')");
      }
    } else if (l == "g") { if (cal.n) { guardarCalTDS(cal); Serial.println("# Guardado en NVS"); } else Serial.println("# Nada que guardar"); }
    else if (l.startsWith("x")) {
      float ref = l.substring(1).toFloat(); float ec, v, t, d; leerRaw(ec, v, t, d);
      float m = ecCalibrada(ec, cal);
      Serial.printf("# VERIFICACION: patron %.0f -> medido %.0f uS/cm (error %+.1f %% ; %+.3f mS/cm)\n", ref, m, 100.0f * (m - ref) / ref, (m - ref) / 1000.0f);
      Serial.println(fabsf(m - ref) <= 100.0f ? "# CUMPLE |error| <= 0,1 mS/cm (criterio de diseno)" : "# NO CUMPLE |error| <= 0,1 mS/cm");
    } else if (l == "v") continuo = !continuo;
    else if (l == "p") imprimirParametros();
    else if (l == "l") { cal = cargarCalTDS(); imprimirParametros(); }
    else if (l == "r") { borrarCalTDS(); cal = CalTDS(); Serial.println("# Calibracion borrada"); }
  }
  if (continuo && millis() - tAnt >= 3000) {
    tAnt = millis(); float ec, v, t, d; leerRaw(ec, v, t, d);
    Serial.printf("%lu,%.2f,%.4f,%.2f,%.1f,%.3f%s\n", (unsigned long)millis(), t, v, d * 1000, ec, ecCalibrada(ec, cal) / 1000.0f, cal.n ? "" : "  (SIN CALIBRAR)");
  }
}
