// ============================================================================
//  fuzzy_hidro.h  -  Control difuso MULTIVARIABLE de pH y CE (con temperatura)
//  Tesis: sistema hidroponico modular inteligente (ESP32, control difuso, IoT)
//
//  C++ puro (sin dependencias de Arduino): compila en el ESP32 y en un PC, para
//  poder comparar numericamente con el motor de Python (python/hidro.py).
//
//  Estructura
//   * Entradas normalizadas: e_pH, e_CE (error / ancho de banda, saturado a +-1),
//     d_pH, d_CE (variacion del error entre dos decisiones) y e_T (T respecto del centro).
//   * Inferencia: Sugeno de orden cero (promedio ponderado de singletons), AND = minimo.
//     Decision de la tesis: SUGENO (la salida es numerica -> ciclo de trabajo D del PWM).
//   * Particiones: triangulares con hombros en los extremos (suman 1: particion de Ruspini).
//     La temperatura usa trapecio en "Normal" (zona de insensibilidad) y tambien suma 1.
//   * Salidas: u_pH, u_CE en [-1, 1].  u>0 BAJA la variable, u<0 la SUBE:
//        pH: u>0 acido,  u<0 base      |  CE: u>0 agua pura,  u<0 nutrientes (AB + C).
//   * Base de 44 reglas = 15 de pH + 15 de CE + 14 de ACOPLAMIENTO (hipotesis de diseno).
//   * Modos de comparacion (para validar el metodo):
//        MODO_MULTI = 44 reglas | MODO_INDEP = 30 reglas (dos lazos independientes)
//        MODO_ONOFF = linea base de umbrales (dosis fija).
//
//  Encima del difuso hay un SUPERVISOR (reglas nitidas): confirmacion, una variable a la
//  vez (pH primero), espera de mezcla, limite de dosis por hora, bloqueo por CE alta,
//  exclusion con la recirculacion, nivel y lecturas invalidas.
//
//  Bombas (5 canales de 5 V + recirculacion de 12 V en otro canal):
//     pH- (acido) | pH+ (base) | AB (premezcla A+B) | C (calcio) | agua pura
//  AB y C se dosifican JUNTAS en proporcion fija relCAB = V_C / V_AB (ver Params).
//  Con MODO_MULTI, cada pulso de nutrientes lleva ademas un pulso corto de base (ffBase) que compensa la acidificacion.
// ============================================================================
#pragma once
#include <math.h>
#include <stdint.h>

namespace hidro {

// ----------------------------------------------------------------------------
//  Parametros (los marcados PEND se ajustan con la validacion en banco)
// ----------------------------------------------------------------------------
enum Modo { MODO_MULTI = 0, MODO_INDEP = 1, MODO_ONOFF = 2 };

struct Params {
  // Objetivos y bandas. Objetivo = centro de la banda.
  float phObj   = 6.5f,  phAncho  = 1.0f;      // banda 6,0 - 7,0
  float ceObj   = 1.6f,  ceAncho  = 0.4f;      // banda 1,4 - 1,8 mS/cm
  float tObj    = 23.85f, tMedio  = 5.55f;     // banda 18,3 - 29,4 C (centro y semiancho)
  float ceMaxNut = 1.8f;                        // sobre este valor no se dosifican nutrientes
  // Normalizacion de la variacion
  float kDelta  = 4.0f;                         // SINTONIZAR: d = kDelta * (e_ahora - e_antes)
  // Temporizacion (ms)
  uint32_t tDec      = 60000UL;                 // periodo de decision
  uint32_t tConfirma = 90000UL;                 // t_c: tiempo fuera de banda antes de actuar (60-120 s)
  uint32_t tMezcla   = 180000UL;                // t_m: espera de mezcla (2-5 min)
  uint32_t tPulso    = 5000UL;                  // t_p: duracion del pulso (bomba AB, acido, base, agua)
  uint32_t tApagaRec = 2000UL;                  // recirculacion apagada antes de dosificar
  uint32_t recOn     = 5UL * 60000UL;           // t_on de la recirculacion (PEND)
  uint32_t recPeriodo = 15UL * 60000UL;         // T_rec (PEND)
  // Zona muerta y PWM
  float u0     = 0.10f;                         // PEND: |u| menor no dosifica
  float dMin   = 0.35f, dMax = 1.00f;           // PEND: ciclo con que la bomba empieza a girar / maximo
  // Caudal de cada peristaltica (PEND: curvas Q(D) medidas con probeta) [mL/s]
  float qMin   = 0.15f, qMax = 0.80f;
  // Proporcion de la mezcla de nutrientes: volumen de C por volumen de AB (PEND).
  // Kit 5/2/2 mL/L: si AB es A+B sin diluir, V_C/V_AB = 2/7. Cambia si el premix se diluye.
  float relCAB = 2.0f / 7.0f;
  // Compensacion de la acidificacion: al dosificar nutrientes (solo MODO_MULTI) se anade un pulso corto de base
  // de duracion ffBase * tPulso. Nominal 0,07 con k = 0,3 mmol/L por mS/cm, c_nut = 0,0044 mS/cm por mL, V = 40 L,
  // base 1 N y mismo caudal (PEND: medir k y el caudal de la bomba de base). 0 = sin compensacion.
  float ffBase = 0.07f;
  // La compensacion se atenua cuando el pH esta sobre el objetivo (los nutrientes ya lo bajan): factor = clamp((ffEMax - e_pH)/ffEMax, 0, 1).
  float ffEMax = 0.25f;                         // 0 = sin atenuacion
  // Limite de dosis por reactivo y por hora [mL] (PEND V_max)
  float vMaxHora[5] = {30.0f, 30.0f, 100.0f, 30.0f, 1500.0f};   // acido, base, AB, C, agua
  // Histeresis de la correccion
  float eEntra = 0.5f;                          // |e|>0,5 = fuera de banda
  float eSale  = 0.2f;                          // se deja de corregir con |e|<0,2
  float uOnOff = 0.6f;                          // salida fija de la linea base ON/OFF
};

// ----------------------------------------------------------------------------
//  Conjuntos de pertenencia (particiones que suman 1)
// ----------------------------------------------------------------------------
static inline float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }

// Error: 5 conjuntos MN, N, Z, P, MP (centros -1, -0,5, 0, 0,5, 1); hombros en los extremos
static inline float muE(int i, float x) {
  switch (i) {
    case 0: return clampf((-0.5f - x) / 0.5f, 0.0f, 1.0f);
    case 4: return clampf((x - 0.5f) / 0.5f, 0.0f, 1.0f);
    default: { float c = -1.0f + 0.5f * i; return clampf(1.0f - fabsf(x - c) / 0.5f, 0.0f, 1.0f); }
  }
}
// Variacion: 3 conjuntos Bajando, Estable, Subiendo
static inline float muD(int j, float x) {
  switch (j) {
    case 0: return clampf(-x / 0.5f, 0.0f, 1.0f);
    case 2: return clampf(x / 0.5f, 0.0f, 1.0f);
    default: return clampf(1.0f - fabsf(x) / 0.5f, 0.0f, 1.0f);
  }
}
// Temperatura: Baja, Normal (trapecio), Alta. Transiciones de igual ancho -> suman 1.
//   Baja: 1 en x<=-1, 0 en x>=-0,4 | Normal: meseta entre -0,4 y 0,4 | Alta: 0 en x<=0,4, 1 en x>=1
static inline float muT(int k, float x) {
  switch (k) {
    case 0: return clampf((-0.4f - x) / 0.6f, 0.0f, 1.0f);
    case 2: return clampf((x - 0.4f) / 0.6f, 0.0f, 1.0f);
    default: { float a = clampf((x + 1.0f) / 0.6f, 0.0f, 1.0f), b = clampf((1.0f - x) / 0.6f, 0.0f, 1.0f); return a < b ? a : b; }
  }
}

// ----------------------------------------------------------------------------
//  Singletons de salida
// ----------------------------------------------------------------------------
static const float GN = -1.0f, PN = -0.4f, NU = 0.0f, PP = 0.4f, GP = 1.0f;
static const float SIN = 9.0f;          // la regla no opina sobre esa salida
static const int8_t X = -1;             // antecedente "cualquiera"

struct Regla {
  int8_t ep, dp, ec, dc, et;            // conjuntos (-1 = no se usa)
  float cp, cc;                         // singleton para u_pH y u_CE (SIN = no aporta)
  float w;                              // prioridad (peso de la regla)
};

static const int N_REGLAS = 44;
static const int N_REGLAS_INDEP = 30;   // bloques A y B: dos lazos independientes
static const Regla REGLAS[N_REGLAS] = {
  // ---- Bloque A: pH (error x variacion) --------------------------------------
  { 0, 0, X, X, X, GN, SIN, 1 }, { 0, 1, X, X, X, GN, SIN, 1 }, { 0, 2, X, X, X, PN, SIN, 1 },
  { 1, 0, X, X, X, GN, SIN, 1 }, { 1, 1, X, X, X, PN, SIN, 1 }, { 1, 2, X, X, X, NU, SIN, 1 },
  { 2, 0, X, X, X, PN, SIN, 1 }, { 2, 1, X, X, X, NU, SIN, 1 }, { 2, 2, X, X, X, PP, SIN, 1 },
  { 3, 0, X, X, X, NU, SIN, 1 }, { 3, 1, X, X, X, PP, SIN, 1 }, { 3, 2, X, X, X, GP, SIN, 1 },
  { 4, 0, X, X, X, PP, SIN, 1 }, { 4, 1, X, X, X, GP, SIN, 1 }, { 4, 2, X, X, X, GP, SIN, 1 },
  // ---- Bloque B: CE (error x variacion) --------------------------------------
  { X, X, 0, 0, X, SIN, GN, 1 }, { X, X, 0, 1, X, SIN, GN, 1 }, { X, X, 0, 2, X, SIN, PN, 1 },
  { X, X, 1, 0, X, SIN, GN, 1 }, { X, X, 1, 1, X, SIN, PN, 1 }, { X, X, 1, 2, X, SIN, NU, 1 },
  { X, X, 2, 0, X, SIN, PN, 1 }, { X, X, 2, 1, X, SIN, NU, 1 }, { X, X, 2, 2, X, SIN, PP, 1 },
  { X, X, 3, 0, X, SIN, NU, 1 }, { X, X, 3, 1, X, SIN, PP, 1 }, { X, X, 3, 2, X, SIN, GP, 1 },
  { X, X, 4, 0, X, SIN, PP, 1 }, { X, X, 4, 1, X, SIN, GP, 1 }, { X, X, 4, 2, X, SIN, GP, 1 },
  // ---- Bloque C: acoplamiento pH-CE-T (multivariable) -------------------------
  // C1/C2  pH muy fuera de banda: la CE espera (el pH se corrige primero)
  { 0, X, X, X, X, SIN, NU, 3 },
  { 4, X, X, X, X, SIN, NU, 3 },
  // C3/C4  pH alto y CE baja: los nutrientes acidifican y ayudan; se refuerza la dosis de nutrientes (no se toca el pH)
  { 3, X, 1, X, X, SIN, GN, 2 },
  { 3, X, 0, X, X, SIN, GN, 2 },
  // C5/C6  pH bajo y CE baja: se refuerza la base; NO se frena la CE (el supervisor ya da prioridad al pH)
  { 1, X, 1, X, X, GN, SIN, 2 },
  { 1, X, 0, X, X, GN, SIN, 2 },
  // C7/C8  temperatura alta: la evaporacion concentra la CE; se refuerza el agua
  { X, X, 2, X, 2, SIN, PP, 1 },
  { X, X, 3, X, 2, SIN, GP, 1 },
  // C9/C10 temperatura baja: menor absorcion; se modera la dosis de nutrientes
  { X, X, 1, X, 0, SIN, PN, 2 },
  { X, X, 0, X, 0, SIN, PN, 2 },
  // C11/C12 pH bajo y CE alta: el agua pura diluye la alcalinidad y baja mas el pH; primero se sube el pH
  { 1, X, 3, X, X, GN, NU, 2 },
  { 1, X, 4, X, X, GN, NU, 2 },
  // C13/C14 pH alto y CE alta: el agua corrige ambas; no se anade acido
  { 3, X, 3, X, X, NU, GP, 2 },
  { 3, X, 4, X, X, NU, GP, 2 },
};

// ----------------------------------------------------------------------------
//  Motor de inferencia (Sugeno de orden cero)
// ----------------------------------------------------------------------------
struct EntradasDifusas { float ep, dp, ec, dc, et; };   // ya normalizadas, en [-1,1]
struct SalidasDifusas  { float upH, uCE; float fuego[N_REGLAS]; };

static inline float minf3(float a, float b) { return a < b ? a : b; }

static inline void inferir(const EntradasDifusas &in, SalidasDifusas &out, int nReglas = N_REGLAS) {
  float numP = 0, denP = 0, numC = 0, denC = 0;
  for (int i = 0; i < N_REGLAS; i++) out.fuego[i] = 0.0f;
  for (int i = 0; i < nReglas; i++) {
    const Regla &r = REGLAS[i];
    float m = 1.0f;
    if (r.ep >= 0) m = minf3(m, muE(r.ep, in.ep));
    if (r.dp >= 0) m = minf3(m, muD(r.dp, in.dp));
    if (r.ec >= 0) m = minf3(m, muE(r.ec, in.ec));
    if (r.dc >= 0) m = minf3(m, muD(r.dc, in.dc));
    if (r.et >= 0) m = minf3(m, muT(r.et, in.et));
    float f = m * r.w;
    out.fuego[i] = m;
    if (r.cp != SIN) { numP += f * r.cp; denP += f; }
    if (r.cc != SIN) { numC += f * r.cc; denC += f; }
  }
  out.upH = denP > 1e-6f ? clampf(numP / denP, -1.0f, 1.0f) : 0.0f;
  out.uCE = denC > 1e-6f ? clampf(numC / denC, -1.0f, 1.0f) : 0.0f;
}

// Normalizacion de las entradas
static inline float normE(float x, float obj, float ancho) { return clampf((x - obj) / ancho, -1.0f, 1.0f); }

// ----------------------------------------------------------------------------
//  Supervisor / controlador completo
// ----------------------------------------------------------------------------
enum Bomba { B_ACIDO = 0, B_BASE, B_AB, B_C, B_AGUA, N_BOMBAS };
enum Fase  { F_ESPERA = 0, F_PREPARA, F_DOSIFICA, F_MEZCLA, F_BLOQUEADO };

struct Medicion {
  float pH, ce, T;           // ce en mS/cm, T en C
  bool  valido;              // todas las lecturas validas y en rango fisico
  bool  nivelMinOK;          // flotador bajo CERRADO = hay solucion
  bool  nivelMaxLleno;       // flotador alto CERRADO = tanque lleno (no anadir agua)
};

struct Salidas {
  bool  recirc;              // bomba de recirculacion (ON/OFF)
  float duty[N_BOMBAS];      // ciclo de trabajo 0..1 de cada peristaltica
};

// Alarmas (bits)
enum { AL_LECTURA = 1, AL_NIVEL_MIN = 2, AL_LIMITE_DOSIS = 4, AL_CE_ALTA = 8, AL_NIVEL_MAX = 16 };

class Controlador {
 public:
  Params p;
  Modo modo = MODO_MULTI;
  // Estado visible para telemetria
  Fase fase = F_ESPERA;
  float ePH = 0, eCE = 0, dPH = 0, dCE = 0, eT = 0, upH = 0, uCE = 0;
  uint8_t alarmas = 0;
  int varCorrigiendo = -1;           // 0 = pH, 1 = CE, -1 = ninguna
  float mlHora[N_BOMBAS] = {0, 0, 0, 0, 0};
  float mlTotal[N_BOMBAS] = {0, 0, 0, 0, 0};
  uint32_t pulsos = 0;
  bool automatico = true;
  uint8_t bombasActivas[3] = {0, 0, 0}; int nBombasActivas = 0; float dutyActual = 0;   // pulso en curso
  uint32_t tOn[N_BOMBAS] = {0, 0, 0, 0, 0};                                         // ms encendida en el pulso

  void iniciar(uint32_t ahora) { tDecision = ahora; tHora = ahora; tRec = ahora; reciOn = false; }

  // --- Ordenes externas (Modbus, comandos serie). Se llaman desde el mismo bucle que paso(): sin concurrencia. ---
  // Detener cancela un pulso en preparacion/dosificacion (no se reanuda uno antiguo al volver a automatico).
  void ordenAutomatico(bool a, uint32_t ahora) {
    if (!a && (fase == F_PREPARA || fase == F_DOSIFICA)) { fase = F_ESPERA; nBombasActivas = 0; tDecision = ahora; tRec = ahora; reciOn = false; }
    if (!a) { armado[0] = armado[1] = false; fuera[0] = fuera[1] = false; varCorrigiendo = -1; hayPrev = false; }
    automatico = a;
  }
  // Tras cambiar objetivos o tiempos: se descartan tendencias y confirmaciones (la banda cambio de referencia).
  void reiniciarTendencias() { armado[0] = armado[1] = false; fuera[0] = fuera[1] = false; hayPrev = false; varCorrigiendo = -1; }
  // Reconocer una alarma no elimina su causa: solo libera el enganche de cuota, que se vuelve a activar si persiste.
  void reconocerAlarmas() { limiteDosis = false; }

  // Se llama con frecuencia (p. ej. cada 100 ms) y devuelve las salidas actuales.
  Salidas paso(uint32_t ahora, const Medicion &m) {
    Salidas s; s.recirc = reciOn; for (int i = 0; i < N_BOMBAS; i++) s.duty[i] = 0;

    // Ventana horaria de dosis
    if (ahora - tHora >= 3600000UL) { tHora = ahora; limiteDosis = false; for (int i = 0; i < N_BOMBAS; i++) mlHora[i] = 0; }

    // Alarmas y seguridad inmediata (se evaluan siempre)
    alarmas = 0;
    if (!m.valido) alarmas |= AL_LECTURA;
    if (!m.nivelMinOK) alarmas |= AL_NIVEL_MIN;
    if (m.nivelMaxLleno) alarmas |= AL_NIVEL_MAX;
    if (m.ce > p.ceMaxNut) alarmas |= AL_CE_ALTA;
    if (limiteDosis) alarmas |= AL_LIMITE_DOSIS;
    bool seguro = m.nivelMinOK;                      // sin solucion: nada se enciende
    if (!seguro) { fase = F_BLOQUEADO; reciOn = false; s.recirc = false; return s; }
    if (fase == F_BLOQUEADO) { fase = F_ESPERA; tRec = ahora; }
    if (!automatico) { s.recirc = temporizadorRecirc(ahora); return s; }

    switch (fase) {
      case F_ESPERA: {
        s.recirc = temporizadorRecirc(ahora);
        if (ahora - tDecision >= p.tDec) { tDecision = ahora; decidir(ahora, m); }
        break;
      }
      case F_PREPARA:                                // recirculacion OFF antes del pulso
        reciOn = false; s.recirc = false;
        if (ahora - tFase >= p.tApagaRec) { fase = F_DOSIFICA; tFase = ahora; pulsos++; contabilizar(); }
        break;
      case F_DOSIFICA:                               // pulso con ciclo D; C se apaga antes que AB
        reciOn = false; s.recirc = false;
        for (int i = 0; i < nBombasActivas; i++) {
          uint8_t b = bombasActivas[i];
          if (ahora - tFase < tOn[b]) s.duty[b] = dutyActual;
        }
        if (ahora - tFase >= p.tPulso) { fase = F_MEZCLA; tFase = ahora; reciOn = true; }
        break;
      case F_MEZCLA:                                 // recirculacion ON, sin decidir
        reciOn = true; s.recirc = true;
        if (ahora - tFase >= p.tMezcla) { fase = F_ESPERA; tDecision = ahora; tRec = ahora; }
        break;
      default: break;
    }
    return s;
  }

 private:
  uint32_t tDecision = 0, tHora = 0, tRec = 0, tFase = 0;
  uint32_t tFuera[2] = {0, 0};
  bool fuera[2] = {false, false}, armado[2] = {false, false};
  float ePrevPH = 0, ePrevCE = 0; bool hayPrev = false;
  bool reciOn = false, limiteDosis = false;

  bool temporizadorRecirc(uint32_t ahora) {          // t_on cada T_rec
    uint32_t dt = ahora - tRec;
    if (!reciOn && dt >= p.recPeriodo - p.recOn) { reciOn = true; tRec = ahora; }
    else if (reciOn && dt >= p.recOn) { reciOn = false; tRec = ahora; }
    return reciOn;
  }

  float caudal(float d) const {                      // mL/s en funcion de D (lineal, PEND curva real)
    float x = clampf((d - p.dMin) / (p.dMax - p.dMin), 0.0f, 1.0f);
    return p.qMin + (p.qMax - p.qMin) * x;
  }
  float mlPulso(uint8_t b) const { return caudal(dutyActual) * (tOn[b] / 1000.0f); }
  void contabilizar() {
    for (int i = 0; i < nBombasActivas; i++) { uint8_t b = bombasActivas[i]; float ml = mlPulso(b); mlHora[b] += ml; mlTotal[b] += ml; }
  }

  void decidir(uint32_t ahora, const Medicion &m) {
    if (!m.valido) { armado[0] = armado[1] = false; fuera[0] = fuera[1] = false; hayPrev = false; return; }
    // Entradas difusas
    float nPH = normE(m.pH, p.phObj, p.phAncho), nCE = normE(m.ce, p.ceObj, p.ceAncho);
    ePH = nPH; eCE = nCE; eT = clampf((m.T - p.tObj) / p.tMedio, -1.0f, 1.0f);
    dPH = hayPrev ? clampf(p.kDelta * (nPH - ePrevPH), -1.0f, 1.0f) : 0.0f;
    dCE = hayPrev ? clampf(p.kDelta * (nCE - ePrevCE), -1.0f, 1.0f) : 0.0f;
    ePrevPH = nPH; ePrevCE = nCE; hayPrev = true;
    if (modo == MODO_ONOFF) {
      upH = (nPH > 0 ? 1.0f : -1.0f) * p.uOnOff; uCE = (nCE > 0 ? 1.0f : -1.0f) * p.uOnOff;
    } else {
      EntradasDifusas in = { ePH, dPH, eCE, dCE, eT };
      SalidasDifusas out; inferir(in, out, modo == MODO_INDEP ? N_REGLAS_INDEP : N_REGLAS);
      upH = out.upH; uCE = out.uCE;
    }

    // Confirmacion (t_c) con histeresis: entra con |e|>eEntra, sale con |e|<eSale
    float e[2] = { fabsf(nPH), fabsf(nCE) };
    for (int v = 0; v < 2; v++) {
      if (e[v] > p.eEntra) { if (!fuera[v]) { fuera[v] = true; tFuera[v] = ahora; } if (ahora - tFuera[v] >= p.tConfirma) armado[v] = true; }
      else { fuera[v] = false; if (e[v] < p.eSale) armado[v] = false; }
    }
    varCorrigiendo = armado[0] ? 0 : (armado[1] ? 1 : -1);        // una variable a la vez; pH primero
    if (varCorrigiendo < 0) return;

    float u = (varCorrigiendo == 0) ? upH : uCE;
    if (fabsf(u) < p.u0) return;                                   // zona muerta

    // Seleccion de bomba(s)
    nBombasActivas = 0;
    if (varCorrigiendo == 0) { bombasActivas[nBombasActivas++] = (u > 0) ? B_ACIDO : B_BASE; }
    else if (u > 0) { if (m.nivelMaxLleno) return; bombasActivas[nBombasActivas++] = B_AGUA; }   // tanque lleno: no mas agua
    else {
      if (m.ce > p.ceMaxNut) return;                               // CE alta: solo agua
      bombasActivas[nBombasActivas++] = B_AB; bombasActivas[nBombasActivas++] = B_C;             // AB y C juntas
    }
    dutyActual = p.dMin + (p.dMax - p.dMin) * fabsf(u);            // ecuacion (u -> D)
    // Tiempo encendida de cada bomba en el pulso: AB y las demas, t_p; C, relCAB * t_p
    for (int i = 0; i < N_BOMBAS; i++) tOn[i] = p.tPulso;
    tOn[B_C] = (uint32_t)(p.relCAB * (float)p.tPulso);
    // Limite de dosis por hora
    for (int i = 0; i < nBombasActivas; i++) {
      uint8_t b = bombasActivas[i];
      if (mlHora[b] + mlPulso(b) > p.vMaxHora[b]) { limiteDosis = true; alarmas |= AL_LIMITE_DOSIS; return; }
    }
    // Compensacion de la acidificacion: pulso corto de base con los nutrientes (si no excede su limite horario)
    if (modo == MODO_MULTI && p.ffBase > 0.0f && nBombasActivas == 2 && bombasActivas[0] == B_AB) {
      float fac = (p.ffEMax <= 0.0f) ? 1.0f : clampf((p.ffEMax - ePH) / p.ffEMax, 0.0f, 1.0f);
      tOn[B_BASE] = (uint32_t)(fac * p.ffBase * (float)p.tPulso);
      if (tOn[B_BASE] >= 50 && mlHora[B_BASE] + mlPulso(B_BASE) <= p.vMaxHora[B_BASE]) bombasActivas[nBombasActivas++] = B_BASE;
    }
    fase = F_PREPARA; tFase = ahora;
  }
};

}  // namespace hidro
