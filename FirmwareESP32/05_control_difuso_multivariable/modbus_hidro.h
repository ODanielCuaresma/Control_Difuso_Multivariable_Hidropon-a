// ============================================================================
//  modbus_hidro.h  -  Integracion Modbus TCP del modulo hidroponico (ESP32, Wi-Fi). PRELIMINAR.
//  Servidor en el puerto 502; el lazo de control sigue siendo autonomo: si no hay red, el control continua.
//  Estructura cooperativa, sin bloqueos:
//     atender(ctl, ahora, tCtl)   en CADA iteracion: acepta clientes, lee tramas, responde, aplica ordenes
//     publicar(ctl, ...)    cada 1 s: copia consistente de mediciones y estado a los registros
//  Mapa (direcciones desde 0; ver Tabla de registros del Cap. 11):
//   IR0 pH x100 | IR1 CE x100 | IR2 T usada x100 (int16) | IR3 nivel (b0 minimo OK, b1 maximo activo)
//   IR4 alarmas (b0 lectura, b1 nivel min, b2 cuota, b3 CE alta, b4 nivel max, b5 discrepancia termica,
//        b6 calibracion ausente, b7 lectura antigua) | IR5 estado (0 espera,1 prep.,2 dosis,3 mezcla,4 bloqueado)
//   IR6 latido (+1/s) | IR7 T1 x100 | IR8 T2 x100 (int16; 0x8000 = no valida)
//   IR9 calidad (b0 lectura valida, b1 T1, b2 T2, b3 cal. pH, b4 cal. CE, b5 simulacion, b6 solo observar,
//        b7 parametros pendientes de aplicar) | IR10 antiguedad de la lectura [s]
//   IR11 salidas (b0 recirc., b1 pH-, b2 pH+, b3 AB, b4 C, b5 agua) | IR12 id del modulo | IR13 version del mapa
//   IR14 RSSI (valor absoluto, dBm) | IR15 conexiones aceptadas
//   HR0 objetivo pH x100 | HR1 objetivo CE x100 | HR2 tiempo de mezcla [s]   (se aplican al concluir el ciclo)
//   C0 automatico (1) / detenido (0), inmediato | C1 reconocer alarmas (pulso; se restablece solo)
//  Seguridad: Modbus TCP basico NO tiene autenticacion ni cifrado -> solo red local protegida (ver Cap. 11).
//  No existe ninguna orden directa de bombas. Las escrituras fuera de rango se rechazan con excepcion 03.
// ============================================================================
#pragma once
#include <WiFi.h>
#include "modbus_core.h"
#include "fuzzy_hidro.h"

#ifndef MODBUS_PUERTO
#define MODBUS_PUERTO 502
#endif
#ifndef MODBUS_ID
#define MODBUS_ID 1
#endif
#define MODBUS_VERSION_MAPA 1
// Intervalos aceptados en esta etapa. Hoy solo estan aprobados 6,50 y 1,60 (ampliar exige validacion del banda).
#ifndef MB_PH_MIN
#define MB_PH_MIN 650
#define MB_PH_MAX 650
#endif
#ifndef MB_CE_MIN
#define MB_CE_MIN 160
#define MB_CE_MAX 160
#endif
#define MB_MEZCLA_MIN 60
#define MB_MEZCLA_MAX 600
#define MB_MAX_CLIENTES 2
#define MB_TRAMA_PARCIAL_MS 2000UL      // una trama incompleta no puede esperar mas de esto
#define MB_INACTIVIDAD_MS   60000UL     // un cliente sin trafico se desconecta (libera el cupo)
#define MB_LECTURA_ANTIGUA_S 20         // > 2 ciclos de adquisicion (10 s)

namespace hidro {

struct ExtrasModbus {                    // datos que no estan en Medicion
  float t1 = NAN, t2 = NAN;              // temperaturas individuales (NAN = sonda no valida)
  bool calPH = false, calCE = false;     // calibraciones aceptadas
  bool simulado = false, soloObservar = false;
  uint32_t edadMs = 0;                   // antiguedad de la ultima lectura valida
};

class ModbusHidro {
 public:
  modbus::Servidor srv;
  uint16_t conexiones = 0;

  ModbusHidro() : _server(MODBUS_PUERTO) { srv.idUnidad = MODBUS_ID; srv.ctx = this; srv.valida = &valida; srv.aplica = &aplica; }

  // Valores iniciales de HR a partir de la configuracion activa
  void iniciar(const Controlador &c) {
    srv.hr[0] = (uint16_t)(c.p.phObj * 100.0f + 0.5f); srv.hr[1] = (uint16_t)(c.p.ceObj * 100.0f + 0.5f);
    srv.hr[2] = (uint16_t)(c.p.tMezcla / 1000UL); srv.co[0] = c.automatico ? 1 : 0; srv.co[1] = 0;
    srv.ir[12] = MODBUS_ID; srv.ir[13] = MODBUS_VERSION_MAPA;
  }

  void conectarRed(const char *ssid, const char *clave) {      // no bloquea; WiFi reintenta solo
    WiFi.mode(WIFI_STA); WiFi.setAutoReconnect(true); WiFi.begin(ssid, clave);
  }

  // ---- Servicio de red: se llama en cada iteracion del bucle; trabajo acotado ---------------------------
  void atender(Controlador &c, uint32_t ahora, uint32_t tCtl) {   // ahora: reloj real (red); tCtl: reloj del controlador
    if (!_servidorActivo && WiFi.status() == WL_CONNECTED) { _server.begin(); _servidorActivo = true; }
    if (_servidorActivo && WiFi.status() != WL_CONNECTED) { for (int i = 0; i < MB_MAX_CLIENTES; i++) cerrar(i); _servidorActivo = false; }
    if (_servidorActivo) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
      WiFiClient nuevo = _server.accept();
#else
      WiFiClient nuevo = _server.available();
#endif
      if (nuevo) {
        int libre = -1; for (int i = 0; i < MB_MAX_CLIENTES; i++) if (!_cli[i].connected()) { libre = i; break; }
        if (libre < 0) nuevo.stop();                              // sin cupo: se rechaza
        else { _cli[libre] = nuevo; _n[libre] = 0; _tIni[libre] = ahora; _tAct[libre] = ahora; conexiones++; srv.ir[15] = conexiones; }
      }
      for (int i = 0; i < MB_MAX_CLIENTES; i++) servir(i, ahora);
    }
    // Ordenes ya aceptadas
    if (_ordenAuto >= 0) { Serial.printf("# Modbus: orden %s\n", _ordenAuto ? "AUTOMATICO" : "DETENER"); c.ordenAutomatico(_ordenAuto == 1, tCtl); _ordenAuto = -1; }
    if (srv.co[1]) { c.reconocerAlarmas(); srv.co[1] = 0; }
    // Parametros pendientes: se aplican al concluir el ciclo activo y antes de decidir de nuevo
    if (_pend && c.fase == F_ESPERA) {
      if (_pendMask & 1) c.p.phObj = srv.hr[0] / 100.0f;
      if (_pendMask & 2) c.p.ceObj = srv.hr[1] / 100.0f;
      if (_pendMask & 4) c.p.tMezcla = (uint32_t)srv.hr[2] * 1000UL;
      Serial.printf("# Modbus: parametros aplicados (pH %.2f, CE %.2f, mezcla %lu s)\n", c.p.phObj, c.p.ceObj, (unsigned long)(c.p.tMezcla / 1000UL));
      c.reiniciarTendencias(); _pend = false; _pendMask = 0; aplicados++;
    }
  }

  // ---- Copia consistente a los registros (cada 1 s) ------------------------------------------------------
  void publicar(const Controlador &c, const Medicion &m, const Salidas &s, const ExtrasModbus &x, uint32_t ahora) {
    if (ahora - _tPub < 1000UL && _tPub != 0) return;
    _tPub = ahora; _latido++;
    uint16_t *ir = srv.ir;
    ir[0] = esc(m.pH * 100.0f); ir[1] = esc(m.ce * 100.0f); ir[2] = (uint16_t)(int16_t)lroundf(m.T * 100.0f);
    ir[3] = (m.nivelMinOK ? 1 : 0) | (m.nivelMaxLleno ? 2 : 0);
    uint16_t al = c.alarmas;
    bool disc = !isnan(x.t1) && !isnan(x.t2) && fabsf(x.t1 - x.t2) > 2.0f;
    if (disc) al |= 32;
    if (!x.simulado && !(x.calPH && x.calCE)) al |= 64;
    if (x.edadMs / 1000UL > MB_LECTURA_ANTIGUA_S) al |= 128;
    ir[4] = al; ir[5] = (uint16_t)c.fase; ir[6] = _latido;
    ir[7] = t16(x.t1); ir[8] = t16(x.t2);
    ir[9] = (m.valido ? 1 : 0) | (!isnan(x.t1) ? 2 : 0) | (!isnan(x.t2) ? 4 : 0) | (x.calPH ? 8 : 0) | (x.calCE ? 16 : 0) |
            (x.simulado ? 32 : 0) | (x.soloObservar ? 64 : 0) | (_pend ? 128 : 0);
    uint32_t edad = x.edadMs / 1000UL; ir[10] = edad > 65535UL ? 65535 : (uint16_t)edad;
    ir[11] = (s.recirc ? 1 : 0) | (s.duty[0] > 0 ? 2 : 0) | (s.duty[1] > 0 ? 4 : 0) | (s.duty[2] > 0 ? 8 : 0) | (s.duty[3] > 0 ? 16 : 0) | (s.duty[4] > 0 ? 32 : 0);
    ir[14] = WiFi.status() == WL_CONNECTED ? (uint16_t)abs(WiFi.RSSI()) : 0;
    srv.co[0] = c.automatico ? 1 : 0;
  }

  uint32_t aplicados = 0, rechazadas = 0;

 private:
  WiFiServer _server; WiFiClient _cli[MB_MAX_CLIENTES];
  uint8_t _buf[MB_MAX_CLIENTES][modbus::MAX_ADU]; size_t _n[MB_MAX_CLIENTES] = {0, 0};
  uint32_t _tIni[MB_MAX_CLIENTES] = {0, 0}, _tAct[MB_MAX_CLIENTES] = {0, 0}, _tPub = 0;
  bool _servidorActivo = false, _pend = false; uint8_t _pendMask = 0; int _ordenAuto = -1; uint16_t _latido = 0;

  static uint16_t esc(float v) { return v < 0 ? 0 : (v > 65535.0f ? 65535 : (uint16_t)lroundf(v)); }
  static uint16_t t16(float t) { return isnan(t) ? (uint16_t)0x8000 : (uint16_t)(int16_t)lroundf(t * 100.0f); }
  void cerrar(int i) { if (_cli[i]) _cli[i].stop(); _n[i] = 0; }

  void servir(int i, uint32_t ahora) {
    if (!_cli[i].connected()) { _n[i] = 0; return; }
    if (ahora - _tAct[i] > MB_INACTIVIDAD_MS) { cerrar(i); return; }
    int disp = _cli[i].available();
    if (disp > 0) {                                                   // acumula sin superar el buffer
      size_t cab = modbus::MAX_ADU - _n[i]; size_t leer = (size_t)disp < cab ? (size_t)disp : cab;
      if (leer == 0) { cerrar(i); return; }
      int r = _cli[i].read(_buf[i] + _n[i], leer); if (r > 0) { _n[i] += (size_t)r; if (_n[i] == (size_t)r) _tIni[i] = ahora; }
    }
    for (int rep = 0; rep < 4 && _n[i] >= 7; rep++) {                 // hasta 4 tramas por pasada
      uint16_t len = (uint16_t)((_buf[i][4] << 8) | _buf[i][5]); size_t total = (size_t)6 + len;
      if (_buf[i][2] != 0 || _buf[i][3] != 0 || len < 2 || total > modbus::MAX_ADU) { srv.nMalformadas++; cerrar(i); return; }
      if (_n[i] < total) break;                                       // trama incompleta: espera mas bytes
      uint8_t resp[modbus::MAX_ADU]; size_t rl = srv.procesar(_buf[i], total, resp);
      if (rl == 0 && _buf[i][6] != srv.idUnidad && _buf[i][6] != 0 && _buf[i][6] != 255) { /* otra unidad: sin respuesta */ }
      else if (rl == 0) { cerrar(i); return; }                        // trama mal formada
      else _cli[i].write(resp, rl);
      _tAct[i] = ahora; _n[i] -= total; for (size_t k = 0; k < _n[i]; k++) _buf[i][k] = _buf[i][total + k];
      _tIni[i] = ahora;
    }
    if (_n[i] > 0 && ahora - _tIni[i] > MB_TRAMA_PARCIAL_MS) cerrar(i);   // trama detenida a medias
  }

  static bool valida(char tipo, uint16_t dir, uint16_t v, void *p) {
    ModbusHidro *self = (ModbusHidro *)p; bool ok = true;
    if (tipo == 'H') {
      if (dir == 0) ok = v >= MB_PH_MIN && v <= MB_PH_MAX;
      else if (dir == 1) ok = v >= MB_CE_MIN && v <= MB_CE_MAX;
      else if (dir == 2) ok = v >= MB_MEZCLA_MIN && v <= MB_MEZCLA_MAX;
    }
    if (!ok) { self->rechazadas++; Serial.printf("# Modbus: escritura rechazada (%c%u = %u)\n", tipo, dir, v); }
    return ok;
  }
  static void aplica(char tipo, uint16_t dir, uint16_t v, void *p) {
    ModbusHidro *self = (ModbusHidro *)p;
    if (tipo == 'H') { self->_pend = true; self->_pendMask |= (uint8_t)(1 << dir); }
    else if (tipo == 'C' && dir == 0) self->_ordenAuto = v ? 1 : 0;      // C1 se procesa en atender()
  }
};

}  // namespace hidro
