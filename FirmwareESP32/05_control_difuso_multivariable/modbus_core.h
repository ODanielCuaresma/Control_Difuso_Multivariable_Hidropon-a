// ============================================================================
//  modbus_core.h  -  Servidor Modbus TCP minimo (ADU/PDU), SIN dependencias de Arduino ni de red.
//  Procesa UNA trama completa (cabecera MBAP + PDU) y construye la respuesta. El transporte (WiFiServer)
//  vive en modbus_hidro.h. Como no depende de la plataforma, el mismo archivo se compila en PC y se prueba
//  contra un cliente Modbus real (python/prueba_modbus.py).
//
//  Funciones: 01 leer bobinas | 03 leer retencion | 04 leer entrada | 05 escribir bobina |
//             06 escribir registro | 16 escribir varios registros.   Otras -> excepcion 01.
//  Excepciones: 01 funcion, 02 direccion, 03 valor, (04 fallo del dispositivo: no se usa).
//  Tramas mal formadas (protocolo <> 0, longitud inconsistente, > 260 bytes) -> procesar() devuelve 0 y el
//  transporte cierra la conexion. Unidad distinta de la propia (salvo 0 y 255) -> sin respuesta.
//  Las escrituras se VALIDAN completas antes de aplicarse (FC16 es atomica).
// ============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace modbus {

enum { FC_LEER_BOBINAS = 1, FC_LEER_RETENCION = 3, FC_LEER_ENTRADA = 4, FC_ESCRIBIR_BOBINA = 5, FC_ESCRIBIR_REG = 6, FC_ESCRIBIR_REGS = 16 };
enum { EXC_FUNCION = 1, EXC_DIRECCION = 2, EXC_VALOR = 3 };
static const int N_IR = 16, N_HR = 3, N_CO = 2;
static const size_t MAX_ADU = 260;                    // 7 (MBAP+unidad) + 253 (PDU maximo)

class Servidor {
 public:
  uint16_t ir[N_IR];                                  // registros de entrada (solo lectura para el cliente)
  uint16_t hr[N_HR];                                  // registros de retencion (ultimo valor ACEPTADO)
  uint8_t  co[N_CO];                                  // bobinas
  uint8_t  idUnidad = 1;
  // valida(tipo 'H' | 'C', direccion, valor, ctx) -> true si se acepta. aplica(...) se llama tras aceptar.
  bool (*valida)(char, uint16_t, uint16_t, void *) = nullptr;
  void (*aplica)(char, uint16_t, uint16_t, void *) = nullptr;
  void *ctx = nullptr;
  uint32_t nPeticiones = 0, nExcepciones = 0, nMalformadas = 0;

  Servidor() { for (int i = 0; i < N_IR; i++) ir[i] = 0; for (int i = 0; i < N_HR; i++) hr[i] = 0; for (int i = 0; i < N_CO; i++) co[i] = 0; }

  // req: trama completa recibida (n bytes). resp: buffer >= MAX_ADU. Devuelve bytes a enviar, o 0 (nada / cerrar).
  size_t procesar(const uint8_t *req, size_t n, uint8_t *resp) {
    if (n < 8 || n > MAX_ADU) { nMalformadas++; return 0; }
    uint16_t pid = rd(req + 2), len = rd(req + 4);
    if (pid != 0 || len != n - 6 || len < 2) { nMalformadas++; return 0; }
    uint8_t unidad = req[6];
    if (unidad != idUnidad && unidad != 0 && unidad != 255) return 0;
    nPeticiones++;
    const uint8_t *pdu = req + 7; size_t pl = n - 7;
    for (int i = 0; i < 4; i++) resp[i] = req[i];                   // identificador de transaccion y protocolo
    resp[6] = req[6];
    size_t k = 0;                                                   // longitud del PDU de respuesta
    uint8_t fc = pdu[0];
    uint8_t *r = resp + 7;
    switch (fc) {
      case FC_LEER_BOBINAS: {
        if (pl != 5) return malformada();
        uint16_t a = rd(pdu + 1), q = rd(pdu + 3);
        if (q < 1 || q > 2000) return exc(resp, fc, EXC_VALOR);
        if ((uint32_t)a + q > N_CO) return exc(resp, fc, EXC_DIRECCION);
        uint8_t nb = (uint8_t)((q + 7) / 8); r[0] = fc; r[1] = nb;
        for (int i = 0; i < nb; i++) r[2 + i] = 0;
        for (uint16_t i = 0; i < q; i++) if (co[a + i]) r[2 + i / 8] |= (uint8_t)(1 << (i % 8));
        k = 2 + nb; break;
      }
      case FC_LEER_RETENCION: case FC_LEER_ENTRADA: {
        if (pl != 5) return malformada();
        uint16_t a = rd(pdu + 1), q = rd(pdu + 3); int N = (fc == FC_LEER_ENTRADA) ? N_IR : N_HR;
        if (q < 1 || q > 125) return exc(resp, fc, EXC_VALOR);
        if ((uint32_t)a + q > (uint32_t)N) return exc(resp, fc, EXC_DIRECCION);
        r[0] = fc; r[1] = (uint8_t)(2 * q);
        for (uint16_t i = 0; i < q; i++) wr(r + 2 + 2 * i, fc == FC_LEER_ENTRADA ? ir[a + i] : hr[a + i]);
        k = 2 + 2 * q; break;
      }
      case FC_ESCRIBIR_BOBINA: {
        if (pl != 5) return malformada();
        uint16_t a = rd(pdu + 1), v = rd(pdu + 3);
        if (v != 0x0000 && v != 0xFF00) return exc(resp, fc, EXC_VALOR);
        if (a >= N_CO) return exc(resp, fc, EXC_DIRECCION);
        uint16_t b = (v == 0xFF00) ? 1 : 0;
        if (valida && !valida('C', a, b, ctx)) return exc(resp, fc, EXC_VALOR);
        co[a] = (uint8_t)b; if (aplica) aplica('C', a, b, ctx);
        for (int i = 0; i < 5; i++) r[i] = pdu[i];
        k = 5; break;
      }
      case FC_ESCRIBIR_REG: {
        if (pl != 5) return malformada();
        uint16_t a = rd(pdu + 1), v = rd(pdu + 3);
        if (a >= N_HR) return exc(resp, fc, EXC_DIRECCION);
        if (valida && !valida('H', a, v, ctx)) return exc(resp, fc, EXC_VALOR);
        hr[a] = v; if (aplica) aplica('H', a, v, ctx);
        for (int i = 0; i < 5; i++) r[i] = pdu[i];
        k = 5; break;
      }
      case FC_ESCRIBIR_REGS: {
        if (pl < 6) return malformada();
        uint16_t a = rd(pdu + 1), q = rd(pdu + 3); uint8_t bc = pdu[5];
        if (q < 1 || q > 123 || bc != 2 * q || pl != (size_t)6 + bc) return exc(resp, fc, EXC_VALOR);
        if ((uint32_t)a + q > N_HR) return exc(resp, fc, EXC_DIRECCION);
        if (valida) for (uint16_t i = 0; i < q; i++) if (!valida('H', a + i, rd(pdu + 6 + 2 * i), ctx)) return exc(resp, fc, EXC_VALOR);
        for (uint16_t i = 0; i < q; i++) { uint16_t v = rd(pdu + 6 + 2 * i); hr[a + i] = v; if (aplica) aplica('H', a + i, v, ctx); }
        r[0] = fc; wr(r + 1, a); wr(r + 3, q); k = 5; break;
      }
      default: return exc(resp, fc, EXC_FUNCION);
    }
    wr(resp + 4, (uint16_t)(k + 1));                                // longitud = unidad + PDU
    return 7 + k;
  }

 private:
  static uint16_t rd(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
  static void wr(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
  size_t malformada() { nMalformadas++; return 0; }
  size_t exc(uint8_t *resp, uint8_t fc, uint8_t codigo) {
    nExcepciones++; resp[7] = (uint8_t)(fc | 0x80); resp[8] = codigo; wr(resp + 4, 3); return 9;
  }
};

}  // namespace modbus
