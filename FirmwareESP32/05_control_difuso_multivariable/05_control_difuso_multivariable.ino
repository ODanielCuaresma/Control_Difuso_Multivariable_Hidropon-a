// ============================================================================
//  PRUEBA 5 - Control difuso MULTIVARIABLE (pH y CE, con temperatura) - Sugeno
//  Motor y supervisor: fuzzy_hidro.h  (44 reglas Sugeno + supervisor).
//  Pines: config.h (leidos del esquematico V2.0).
//
//  MODO_SIMULADO = 1 (por defecto): no necesita sensores ni bombas. Una planta simplificada
//     (tanque de 40 L) corre dentro del ESP32 con tiempo acelerado y el controlador la regula.
//     Las salidas PWM salen por los pines de las bombas (conecta LED + resistencia para verlas).
//  MODO_SIMULADO = 0: usa los sensores reales (sensores.h) y las calibraciones guardadas en NVS.
//     Hazlo primero SIN reactivos (bombas con agua) y con SOLO_OBSERVAR = 1: calcula las acciones
//     pero NO activa las bombas.
//
//  Comandos (serial, 115200):
//     m0 | m1 | m2   estrategia: 0 = multivariable (44 reglas), 1 = independiente (30), 2 = ON/OFF
//     ph=6.5 | ce=1.6   objetivos          a   auto/detenido          s   estado
//     r   reglas activas con las entradas actuales
//     t   mide el TIEMPO DE INFERENCIA en este ESP32 (sustento: costo de calculo de Sugeno)
//     pH+0.8 | ce+0.5 | T+4   perturbaciones (solo en simulacion)
//  Telemetria CSV: t_s,pH,CE,T,e_pH,e_CE,u_pH,u_CE,fase,bombas,alarmas,var,modo
// ============================================================================
#define MODO_SIMULADO   1
#define SOLO_OBSERVAR   0     // 1 = calcula pero no activa bombas (recomendado en modo real al inicio)
#define USAR_MODBUS     1     // 1 = servidor Modbus TCP (ver modbus_hidro.h); el control sigue siendo autonomo
#define ACELERACION     30    // factor de tiempo del modo simulado (30 = 1 s real -> 30 s simulados)

#include "config.h"
#include "fuzzy_hidro.h"
#if !MODO_SIMULADO
  #include "sensores.h"
#endif
#if USAR_MODBUS
  #include "config_red.h"
  #include "modbus_hidro.h"
#endif
using namespace hidro;

Controlador ctl;
Salidas sal = {};
#if USAR_MODBUS
ModbusHidro mb; ExtrasModbus ext;
#endif
const int PINES[N_BOMBAS] = {PIN_BOMBA_ACIDO, PIN_BOMBA_BASE, PIN_BOMBA_AB, PIN_BOMBA_C, PIN_BOMBA_AGUA};
uint32_t tSim = 0;                          // reloj simulado (ms)

// ------------------------------- PLANTA SIMULADA ---------------------------
// Misma planta que python/hidro.py (supuestos a identificar en el banco):
//  alcalinidad B [mmol/L]: pH = 6,35 + log10(B/A0) ; CE C [mS/cm] ; tanque V = 40 L
//  acido/base 1 N ; nutrientes (AB y C): +0,0044 mS/cm por mL, consumen 0,30 mmol/L por mS/cm
//  agua pura: diluye C y B ; deriva: CE sube 0,15 mS/cm/dia y el pH sube ~0,3/dia
#if MODO_SIMULADO
struct Planta {
  float V = 40.0f, B = 2.0f, C = 1.1f, T = 23.0f;
  const float A0 = 0.1416f, pKa = 6.35f, kAcid = 0.30f, cNut = 0.0044f;
  float pHm = 7.5f, ceM = 1.1f;            // medidos (con retardo de sonda)
  float pend[N_BOMBAS] = {0, 0, 0, 0, 0};  // mL dosificados aun sin mezclar
  float pHreal() const { return pKa + log10f(B / A0); }
  void aplicar(int i, float ml) {
    switch (i) {
      case B_ACIDO: B -= ml / V; C += 0.001f * ml; break;
      case B_BASE:  B += ml / V; C += 0.001f * ml; break;
      case B_AB: case B_C: { float dC = cNut * ml; C += dC; B -= kAcid * dC; break; }
      case B_AGUA:  { float k = V / (V + ml / 1000.0f); C = 0.05f + (C - 0.05f) * k; B *= k; break; }
    }
    if (B < 0.02f) B = 0.02f;
  }
  // dosis[i] = mL entregados desde la ultima llamada (el controlador los contabiliza al inicio del pulso)
  void paso(float dt, const Salidas &s, const float *dosis) {
    for (int i = 0; i < N_BOMBAS; i++) pend[i] += dosis[i];
    float f = 1.0f - expf(-dt / (s.recirc ? 90.0f : 600.0f));
    for (int i = 0; i < N_BOMBAS; i++) { float m = pend[i] * f; pend[i] -= m; aplicar(i, m); }
    C += dt * 1.7e-6f * (1.0f + 0.08f * (T - 23.0f));
    B += dt * B * 1.33e-5f * (1.0f + 0.05f * (T - 23.0f));
    pHm += (pHreal() - pHm) * (1.0f - expf(-dt / 15.0f));
    ceM += (C - ceM) * (1.0f - expf(-dt / 10.0f));
  }
};
Planta planta;
float mlPrev[N_BOMBAS] = {0, 0, 0, 0, 0};
Medicion medir() {
  Medicion m; m.pH = planta.pHm + 0.01f * ((rand() % 201) - 100) / 100.0f;
  m.ce = planta.ceM + 0.02f * ((rand() % 201) - 100) / 100.0f; m.T = planta.T;
  m.valido = true; m.nivelMinOK = true; m.nivelMaxLleno = false; return m;
}
#else
BusTemp temp; SensorPH sph; SensorTDS tdsS; Flotadores flot; CalPH calPH; CalTDS calTDS;
float ultT = 25.0f, ultT1 = NAN, ultT2 = NAN;
Medicion medir() {                          // secuencia: T -> pH (TDS apagado) -> CE
  Medicion m; LecturaTemp r = temp.medir(); bool tok = !isnan(r.prom); if (tok) ultT = r.prom; ultT1 = r.t1; ultT2 = r.t2;
  tdsS.energizar(false);
  float v = sph.leerVolt(); m.pH = phDesdeVolt(v, ultT, calPH);
  m.ce = ecCalibrada(ecBruta25(tdsS.leerVolt(), ultT), calTDS) / 1000.0f; m.T = ultT;
  m.valido = tok && m.pH > 3 && m.pH < 11 && m.ce >= 0 && m.ce < 5;
  m.nivelMinOK = flot.nivelMinimoOK(); m.nivelMaxLleno = flot.nivelMaximo(); return m;
}
#endif

// ------------------------------- Salidas -----------------------------------
void aplicarSalidas(const Salidas &s) {
  for (int i = 0; i < N_BOMBAS; i++) {
    uint32_t d = SOLO_OBSERVAR ? 0 : (uint32_t)(s.duty[i] * ((1 << PWM_BITS) - 1));
    PWM_ESCRIBIR(PINES[i], i, d);
  }
  digitalWrite(PIN_RECIRC, (s.recirc && !SOLO_OBSERVAR) ? HIGH : LOW);
}

const char *nomFase[] = {"ESPERA", "PREPARA", "DOSIFICA", "MEZCLA", "BLOQUEADO"};
const char *nomBomba[] = {"pH-", "pH+", "AB", "C", "AGUA"};
void telemetria(const Medicion &m) {
  char b[24] = "-";
  if (ctl.fase == F_PREPARA || ctl.fase == F_DOSIFICA) { b[0] = 0;
    for (int i = 0; i < ctl.nBombasActivas; i++) { if (b[0]) strcat(b, "+"); strcat(b, nomBomba[ctl.bombasActivas[i]]); } }
  Serial.printf("%lu,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%s,%u,%d,%d\n",
    (unsigned long)(tSim / 1000), m.pH, m.ce, m.T, ctl.ePH, ctl.eCE, ctl.upH, ctl.uCE, nomFase[ctl.fase], b, ctl.alarmas, ctl.varCorrigiendo, (int)ctl.modo);
}

// Mide cuanto tarda una inferencia en ESTE microcontrolador (dato para el capitulo de software)
void medirTiempoInferencia() {
  EntradasDifusas in = {-0.4f, 0.1f, 0.3f, -0.2f, 0.5f}; SalidasDifusas o; volatile float sumidero = 0;
  const int N = 2000;
  uint32_t t0 = micros(); for (int i = 0; i < N; i++) { in.ep = -0.9f + 1.8f * (i % 100) / 100.0f; inferir(in, o, N_REGLAS); sumidero += o.upH + o.uCE; }
  float us44 = (micros() - t0) / (float)N;
  t0 = micros(); for (int i = 0; i < N; i++) { in.ep = -0.9f + 1.8f * (i % 100) / 100.0f; inferir(in, o, N_REGLAS_INDEP); sumidero += o.upH + o.uCE; }
  float us30 = (micros() - t0) / (float)N;
  Serial.printf("# Tiempo por inferencia: 44 reglas = %.1f us ; 30 reglas = %.1f us (periodo de decision = %lu ms)\n", us44, us30, (unsigned long)ctl.p.tDec);
}

void setup() {
  Serial.begin(115200); delay(500);
  Serial.println("\n# PRUEBA 5: control difuso multivariable Sugeno (pines del esquematico V2.0)");
  for (int i = 0; i < N_BOMBAS; i++) { PWM_ADJUNTAR(PINES[i], i); PWM_ESCRIBIR(PINES[i], i, 0); }
  pinMode(PIN_RECIRC, OUTPUT); digitalWrite(PIN_RECIRC, LOW);
#if MODO_SIMULADO
  planta.B = planta.A0 * powf(10.0f, 7.5f - planta.pKa); planta.C = 1.10f;   // arranque: pH 7,5 (alto) y CE 1,10 (baja)
  Serial.printf("# MODO SIMULADO (x%d): pH inicial 7,5 y CE inicial 1,10 mS/cm; objetivos %.2f y %.2f\n", ACELERACION, ctl.p.phObj, ctl.p.ceObj);
#else
  temp.begin(); tdsS.begin(); sph.begin(); flot.begin(); calPH = cargarCalPH(); calTDS = cargarCalTDS();
  Serial.printf("# MODO REAL %s. Calibracion pH: %s, TDS: %d punto(s)\n", SOLO_OBSERVAR ? "(SOLO OBSERVAR)" : "(ACTUA)", calPH.ok ? "si" : "NO", calTDS.n);
#endif
  ctl.iniciar(0);
#if USAR_MODBUS
  mb.iniciar(ctl); mb.conectarRed(WIFI_SSID, WIFI_CLAVE);
  Serial.printf("# Modbus TCP: puerto %d, unidad %d (sin red el control continua)\n", MODBUS_PUERTO, MODBUS_ID);
#endif
  medirTiempoInferencia();
  Serial.println("t_s,pH,CE_mScm,T_C,e_pH,e_CE,u_pH,u_CE,fase,bombas,alarmas,var,modo");
}

void loop() {
  static uint32_t ultReal = 0, ultTel = 0;
  uint32_t ahoraReal = millis();
#if USAR_MODBUS
  mb.atender(ctl, ahoraReal, tSim);                                         // red: trabajo acotado, no bloquea
#endif
#if MODO_SIMULADO
  uint32_t dtReal = ahoraReal - ultReal; if (dtReal < 100) return;           // paso de 100 ms reales
  ultReal = ahoraReal; tSim += dtReal * ACELERACION;
  float dosis[N_BOMBAS]; for (int i = 0; i < N_BOMBAS; i++) { dosis[i] = ctl.mlTotal[i] - mlPrev[i]; mlPrev[i] = ctl.mlTotal[i]; }
  planta.paso(dtReal * ACELERACION / 1000.0f, sal, dosis);
  Medicion m = medir();
  sal = ctl.paso(tSim, m);
  aplicarSalidas(sal);
  if (tSim - ultTel >= 30000UL) { ultTel = tSim; telemetria(m); }          // una fila cada 30 s simulados
#if USAR_MODBUS
  ext.simulado = true; ext.soloObservar = SOLO_OBSERVAR; ext.t1 = ext.t2 = m.T; ext.calPH = ext.calCE = true; ext.edadMs = 0;
  mb.publicar(ctl, m, sal, ext, ahoraReal);
#endif
#else
  tSim = ahoraReal;
  static Medicion m = {6.5f, 1.6f, 23.0f, false, true, false}; static uint32_t tMed = 0;
  // No se mide durante un pulso (PREPARA/DOSIFICA): la lectura bloquea ~1 s y el pulso de C dura ~1,4 s
  bool puedeMedir = (ctl.fase == F_ESPERA || ctl.fase == F_MEZCLA || ctl.fase == F_BLOQUEADO);
  if (puedeMedir && (ahoraReal - tMed >= 10000UL || tMed == 0)) { tMed = ahoraReal; m = medir(); }
  sal = ctl.paso(tSim, m); aplicarSalidas(sal);
  if (ahoraReal - ultTel >= 10000UL) { ultTel = ahoraReal; telemetria(m); }
#if USAR_MODBUS
  ext.simulado = false; ext.soloObservar = SOLO_OBSERVAR; ext.t1 = ultT1; ext.t2 = ultT2; ext.calPH = calPH.ok; ext.calCE = calTDS.n > 0;
  ext.edadMs = ahoraReal - tMed; mb.publicar(ctl, m, sal, ext, ahoraReal);
#endif
#endif
  while (Serial.available()) {
    String l = Serial.readStringUntil('\n'); l.trim();
    if (l.startsWith("ph=")) { ctl.p.phObj = l.substring(3).toFloat(); Serial.printf("# pH objetivo %.2f\n", ctl.p.phObj); }
    else if (l.startsWith("ce=")) { ctl.p.ceObj = l.substring(3).toFloat(); Serial.printf("# CE objetivo %.2f\n", ctl.p.ceObj); }
    else if (l == "m0") { ctl.modo = MODO_MULTI; Serial.println("# MULTIVARIABLE (44 reglas)"); }
    else if (l == "m1") { ctl.modo = MODO_INDEP; Serial.println("# INDEPENDIENTE (30 reglas)"); }
    else if (l == "m2") { ctl.modo = MODO_ONOFF; Serial.println("# ON/OFF (dosis fija)"); }
    else if (l == "a") { ctl.ordenAutomatico(!ctl.automatico, tSim); Serial.println(ctl.automatico ? "# AUTO" : "# DETENIDO"); }
    else if (l == "t") medirTiempoInferencia();
    else if (l == "s") Serial.printf("# fase %s | mL/h: pH- %.1f pH+ %.1f AB %.1f C %.1f agua %.1f | pulsos %lu\n", nomFase[ctl.fase],
        ctl.mlHora[0], ctl.mlHora[1], ctl.mlHora[2], ctl.mlHora[3], ctl.mlHora[4], (unsigned long)ctl.pulsos);
#if MODO_SIMULADO
    else if (l.startsWith("pH+")) { float d = l.substring(3).toFloat(); planta.B *= powf(10.0f, d); Serial.println("# perturbacion de pH aplicada"); }
    else if (l.startsWith("ce+")) { planta.C += l.substring(3).toFloat(); Serial.println("# perturbacion de CE aplicada"); }
    else if (l.startsWith("T+"))  { planta.T += l.substring(2).toFloat(); Serial.printf("# T = %.1f\n", planta.T); }
#endif
    else if (l == "r") { EntradasDifusas in = {ctl.ePH, ctl.dPH, ctl.eCE, ctl.dCE, ctl.eT}; SalidasDifusas o; inferir(in, o);
      Serial.printf("# reglas activas (indice:grado) con e_pH=%.2f e_CE=%.2f:", ctl.ePH, ctl.eCE);
      for (int i = 0; i < N_REGLAS; i++) if (o.fuego[i] > 0.05f) Serial.printf(" %d:%.2f", i, o.fuego[i]);
      Serial.println(); }
  }
}
