// ============================================================================
//  config.h  -  Pines y parametros comunes de los sketches de prueba
//  Tesis: sistema hidroponico modular (ESP32 + control difuso + Modbus TCP)
//
//  PINES LEIDOS DEL ESQUEMATICO V2.0 (EasyEDA, hoja 1):
//    1-Wire GP4 | TDS: salida GP35, alimentacion GP26 | I2C: SDA GP21, SCL GP22
//    Canales de potencia (PC817 + AO3400A): GP13, GP17, GP19, GP25, GP27 (5 V) y GP33 (12 V).
//  Los flotadores NO estan en la placa: GP32 (nivel bajo) y GP18 (nivel alto) son una
//  asignacion de diseno (ambos admiten pull-up interno y no son pines de arranque).
// ============================================================================
#pragma once
#include <Arduino.h>

// ---- Sensores ---------------------------------------------------------------
#define PIN_ONEWIRE      4    // bus 1-Wire con 2 x DS18B20 (pull-up R4 4k7 a 3V3)
#define PIN_TDS_ADC      35   // ADC1_CH7, solo lectura (U10, modulo TDS)
#define PIN_TDS_PWR      26   // alimenta el modulo TDS solo al medir (U10)
#define PIN_I2C_SDA      21   // ISO1540 (lado 3V3) -> ADS1115
#define PIN_I2C_SCL      22
#define ADS_DIRECCION    0x48 // ADDR a GND
#define ADS_CANAL_PH     1    // el esquematico rotula la entrada del pH como AIN1

// ---- Flotadores (contacto seco entre GPIO y GND, pull-up interno) ----------
#define PIN_FLOT_BAJO    32   // CERRADO con nivel correcto (asignacion de diseno)
#define PIN_FLOT_ALTO    18   // CERRADO al llegar al nivel maximo (asignacion de diseno)

// ---- Canales de potencia (via PC817 + AO3400A), orden de la tesis ----------
#define PIN_BOMBA_ACIDO  13   // canal 1: peristaltica pH-  (U15, Q1, 5 V)
#define PIN_BOMBA_BASE   17   // canal 2: peristaltica pH+  (U16, Q2, 5 V)
#define PIN_BOMBA_AB     19   // canal 3: solucion AB premezclada (U17, Q3, 5 V)
#define PIN_BOMBA_C      25   // canal 4: solucion C (U18, Q4, 5 V)
#define PIN_BOMBA_AGUA   27   // canal 5: agua pura (U19, Q5, 5 V)
#define PIN_RECIRC       33   // canal 6: bomba SHX800 de 12 V, solo ON/OFF (U20, Q6)

// ---- PWM de las peristalticas (LEDC) ----------------------------------------
#define PWM_FREC_HZ      1000 // PEND: f_PWM definitiva (probada con el PC817)
#define PWM_BITS         10   // PEND: n bits

// ---- Parametros del ADC y la medicion ---------------------------------------
#define PH_N_MUESTRAS    40   // muestras por lectura de pH (se descartan extremos)
#define TDS_N_MUESTRAS   64   // muestras por lectura de TDS
#define TDS_ESPERA_MS    500  // tiempo de estabilizacion tras energizar el TDS (PEND: medir)
#define TEMP_DIF_MAX_C   2.0f // diferencia maxima entre las dos sondas (Cap. 10)

// ---- Compatibilidad LEDC entre arduino-esp32 2.x y 3.x ---------------------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define PWM_ADJUNTAR(pin, canal) ledcAttach((pin), PWM_FREC_HZ, PWM_BITS)
  #define PWM_ESCRIBIR(pin, canal, duty) ledcWrite((pin), (duty))
#else
  #define PWM_ADJUNTAR(pin, canal) do { ledcSetup((canal), PWM_FREC_HZ, PWM_BITS); ledcAttachPin((pin), (canal)); } while (0)
  #define PWM_ESCRIBIR(pin, canal, duty) ledcWrite((canal), (duty))
#endif
