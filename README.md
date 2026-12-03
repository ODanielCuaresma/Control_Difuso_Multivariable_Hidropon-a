# Sistema hidropónico modular inteligente: firmware del ESP32

Código fuente que acompaña la tesis **"Sistema Hidropónico Modular Inteligente con ESP32, Control Difuso e Integración IoT"**, de Oswaldo Daniel Cuaresma Huaman, Universidad Nacional de Ingeniería, 2026. Este repositorio corresponde al Anexo A de la tesis.

El firmware controla el pH y la conductividad eléctrica (CE) de la solución nutritiva de un módulo de lechuga con técnica NFT, tomando en cuenta la temperatura. El control es difuso de tipo Sugeno, con 44 reglas y un supervisor de compensación de acidificación, y se acompaña de un servidor Modbus TCP para leer el estado y escribir órdenes desde una interfaz de supervisión.

## Relación con la tesis

| Contenido del repositorio | Capítulo de la tesis |
|---|---|
| Sensores, bombas y PWM | Capítulo 7, instrumentación y actuación |
| Reglas, funciones de pertenencia y supervisor | Capítulo 8, control difuso multivariable |
| Modbus TCP | Capítulo 9, fundamentos de IoT |
| Pines y placa | Capítulo 10, diseño del sistema y del hardware |
| Estructura del firmware, Modbus y pruebas | Capítulo 11, diseño del software |

Los valores de los parámetros del controlador son los de la tabla de parámetros del Capítulo 11. Si se cambian aquí, deben cambiarse también en la tesis, y al revés.

## Hardware

- ESP32 DevKit V1 de 30 pines.
- Dos sondas DS18B20 de temperatura, sensor de pH con convertidor ADS1115 por I2C y sensor TDS analógico para la CE.
- Seis canales de potencia con optoacoplador PC817 y MOSFET AO3400A: cinco para bombas peristálticas de 5 V y uno para la bomba de recirculación de 12 V.
- Los pines están en `config.h` y salen del esquemático de la placa, descrito en el Capítulo 10.

## Contenido

| Archivo | Qué hace |
|---|---|
| `05_control_difuso_multivariable.ino` | Programa principal: lazo de control, comandos por puerto serie y servidor Modbus |
| `config.h` | Pines y parámetros comunes |
| `config_red_ejemplo.h` | Plantilla de credenciales Wi-Fi, ver la sección siguiente |
| `sensores.h` | Lectura de temperatura, pH y CE, y calibración guardada en memoria NVS |
| `fuzzy_hidro.h` | Motor difuso Sugeno con las 44 reglas y el supervisor |
| `modbus_core.h` | Protocolo Modbus TCP, independiente de la plataforma |
| `modbus_hidro.h` | Servidor Modbus sobre Wi-Fi y enlace con el controlador |
| `02_calibracion_ph.ino` | Calibración de dos puntos del electrodo de pH |
| `03_calibracion_tds.ino` | Calibración de uno o dos puntos del sensor de CE |

## Credenciales de red

El archivo con la red Wi-Fi real **no debe subirse al repositorio**. En el repositorio solo va la plantilla `config_red_ejemplo.h`, con los valores `TU_WIFI` y `TU_CLAVE`. Para compilar, copia la plantilla con el nombre `config_red.h` y escribe tus propios datos. Agrega `config_red.h` al archivo `.gitignore`.

## Cómo compilar

1. Instala el Arduino IDE y el soporte para placas ESP32.
2. Instala las bibliotecas `OneWire`, `DallasTemperature` y `Adafruit ADS1X15`. `WiFi`, `Wire` y `Preferences` vienen con el soporte de ESP32.
3. Abre `05_control_difuso_multivariable.ino`, elige la placa ESP32 Dev Module y compila.

Al inicio del programa principal hay tres opciones:

- `MODO_SIMULADO`. En 1, que es el valor por defecto, el controlador regula una planta simulada dentro del ESP32 y no necesita sensores ni bombas. En 0 usa los sensores reales y las calibraciones guardadas.
- `SOLO_OBSERVAR`. En 1 calcula las acciones pero no activa las bombas. Se recomienda en modo real al empezar.
- `USAR_MODBUS`. En 1 activa el servidor Modbus TCP.

Por el puerto serie, a 115200 baudios, se aceptan comandos para cambiar de estrategia, fijar objetivos, ver el estado y las reglas activas, y medir el tiempo de inferencia.

## Modbus TCP

El servidor escucha en el puerto 502. El protocolo básico no tiene autenticación ni cifrado, por lo que solo debe usarse en una red local protegida. El lazo de control es autónomo: si no hay red, el control continúa. El mapa de registros está descrito en el Capítulo 11.

## Simulación

Los escenarios de simulación del Capítulo 11 se corrieron con una réplica en Python del mismo motor y del mismo supervisor. La réplica usa una planta supuesta, no medida, y sus resultados son un avance de diseño, no una validación.

## Cómo citar

Cuaresma Huaman, O. D. (2026). *Sistema hidropónico modular inteligente con ESP32, control difuso e integración IoT* [Tesis, Universidad Nacional de Ingeniería].
