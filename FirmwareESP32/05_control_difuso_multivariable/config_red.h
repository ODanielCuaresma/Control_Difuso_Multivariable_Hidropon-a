// ============================================================================
//  config_red.h  -  Credenciales de red (NO subir a un repositorio publico).
//  Modbus TCP basico no cifra ni autentica: usar solo en una red local protegida (idealmente VLAN o router
//  dedicado del modulo). Reserva una IP fija en el router (DHCP estatico) para el ESP32.
// ============================================================================
#pragma once
#define WIFI_SSID   "TU_WIFI"        // red de 2,4 GHz
#define WIFI_CLAVE  "TU_CLAVE"
