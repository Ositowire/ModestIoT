# Simulacro completo — Maersk ReeferGuard Edge Node

**Iker Gabriel Barturen Panez · U202312629 · NRC 8735**

## Entrega Wokwi

El proyecto está en `reeferguard-wokwi/` y en `eb8735u202312629.zip`. El ZIP contiene `sketch.ino`, `diagram.json`, `libraries.txt` y las tres clases de cabecera `.h`: `ReeferConfig.h`, `ReeferStatus.h` y `ReeferGuardDevice.h`. **No hay archivos `.cpp`**. Esta guía es material de estudio y no va dentro del ZIP. La pregunta 1 y la presentación las realiza el estudiante.

## Cómo abrir y probar en Wokwi

1. Crea un proyecto **ESP32 → Arduino** en [Wokwi](https://wokwi.com/projects/new/esp32). No elijas Arduino Uno ni MicroPython.
2. Sustituye el contenido de `sketch.ino` y `diagram.json` con los archivos de `reeferguard-wokwi/`.
3. En la flecha junto a las pestañas, elige **New file...** y crea `libraries.txt`, `ReeferConfig.h`, `ReeferStatus.h` y `ReeferGuardDevice.h`, copiando el contenido de cada archivo. `libraries.txt` debe incluir `MQTT` y `Modest-IoT-Nano-Framework`.
4. Pulsa **Start the simulation**. La primera compilación puede tardar por la cola pública. Abre el monitor serial a **115200 baudios**.
5. Inicia sesión en Wokwi, guarda el proyecto y comparte su URL pública si necesitas presentarlo.

## Componentes y cableado

| Elemento | Señales ESP32 | Función |
|---|---|---|
| Botón verde Inicio | GPIO 25 y GND | Abre `inspectionActive` y activa muestreo rápido. |
| Botón rojo Fin | GPIO 26 y GND | Cierra la sesión y activa muestreo reducido. |
| DHT22 | DATA GPIO 15; 3V3 y GND | Temperatura y humedad de la carga. |
| HC-SR04 puerta | TRIG GPIO 5; ECHO GPIO 18; 5V y GND | Apertura de puerta. |
| HC-SR04 ventila | TRIG GPIO 19; ECHO GPIO 23; 5V y GND | Apertura de ventila. |
| Relé | IN GPIO 4; 5V y GND | Energizado sólo en `ERROR`. En Wokwi se usa la configuración `pnp` para entrada activa alta. |
| LCD 1602 I2C | SDA GPIO 21; SCL GPIO 22; 5V y GND | Estado, CPI y avisos. Dirección `0x27`. |

La MAC simulada es `26:29:7A:4C:81:5E`: el prefijo `26:29` procede de los últimos cuatro dígitos de `U202312629`; los demás octetos completan una dirección personalizada. El programa lee la MAC del hardware simulado.

## Reglas exactas del caso

| Regla | Expresión y frontera |
|---|---|
| Apertura | Puerta **>40 cm** **o** ventila **>40 cm**. Exactamente 40 no activa la condición. |
| Condensación severa | Humedad **>90 %** **y** temperatura **>12 °C**. Deben cumplirse ambas. |
| Temperatura crítica | Temperatura **<1 °C** **o** **>15 °C**. Exactamente 1 y 15 no son críticas por sí solas. |
| `ERROR` | Temperatura crítica **o** (apertura **y** condensación). Prioridad máxima; relé encendido. |
| `FAULT` | Apertura **o** condensación sin `ERROR`; relé apagado. |
| `ACTIVE` | Sin alertas y sesión iniciada con botón Inicio. |
| `STAND_BY` | Sin alertas al arranque o después del botón Fin. No se usa temporizador de inactividad ni `deep sleep`. |
| Retroiluminación | Encendida en `ACTIVE`, `FAULT` y `ERROR`; apagada en `STAND_BY` sin alerta. |
| Telemetría | Un JSON cada **10 s**, incluso en `STAND_BY`. |

`CPI = clamp(100 - abs(temperatureC - 8) / 8 * 100 - max(0, (humidityPct - 70) * 0.5), 0, 100)`. El LCD y el JSON muestran el valor redondeado a entero. No debes cambiar constantes del `.ino` para simular condiciones: **haz clic sobre el DHT22 o sobre cada HC-SR04 en Wokwi y ajusta sus controles**, y presiona los botones físicos dibujados.

## Pruebas de repaso y salida esperada

La lectura del DHT22 en `STAND_BY` tarda hasta 10 s; en `ACTIVE` hasta 2 s. Los HC-SR04 se revisan cada 1 s en reposo y cada 200 ms en inspección. Los botones se comprueban cada 50 ms; mantenlos presionados unos 200 ms durante la prueba. Después de cambiar una perilla, espera la lectura y el siguiente JSON de 10 s.

| Prueba | Ajustes | Estado, LCD y terminal esperados |
|---|---|---|
| Arranque nominal | T=8 °C, H=60 %, puerta=15 cm, ventila=15 cm | `STAND_BY`, CPI 100, relé apagado, LCD sin luz. `[Telemetry]` con `operationMode:"STAND_BY"`, `inspectionActive:false`, `systemState:"STAND_BY"`, `cargoPreservationIndex:100`. |
| Inicio | Pulsa botón verde | `[Mode] ACTIVE`; `[State] STAND_BY -> ACTIVE`; pantalla encendida y `INSPECT ON|100%` (abreviación por las 16 columnas del LCD); JSON con `inspectionActive:true`. |
| Fin | Pulsa botón rojo | `[Mode] STAND_BY`; pantalla sin luz y lecturas reducidas. El JSON continúa cada 10 s. |
| Apertura | Puerta=41 cm, resto nominal | `FAULT`, línea 2 `ALERT: DOOR OPEN`; relé apagado. Igual si sólo la ventila supera 40 cm. |
| Condensación | T=13 °C, H=95 %, ambos ultrasonidos=15 cm | `FAULT`, línea 2 `ALERT: MOISTURE`, CPI 25. |
| Falla compuesta | T=13 °C, H=95 %, puerta=41 cm | `ERROR`, línea 1 `!! CARGO FAIL !!`, relé energizado; JSON `relayEngaged:true`, CPI 25. |
| Temperatura alta crítica | T=16 °C, H=60 %, ultrasonidos=15 cm | `ERROR`, línea 1 `!! CRIT TEMP !!`, relé energizado, CPI 0. |
| Temperatura baja crítica | T=0 °C, H=60 %, ultrasonidos=15 cm | Mismo `ERROR` crítico y CPI 0. |
| Recuperación | Devuelve T=8 °C, H=60 %, puerta y ventila=15 cm | `[State] ERROR -> ACTIVE` si la sesión sigue abierta, o `-> STAND_BY` si se cerró; `[Relay] OFF`. |
| Fin durante alerta | Con puerta=41 cm, pulsa Fin | `operationMode:"STAND_BY"` e `inspectionActive:false`, pero `systemState:"FAULT"` y luz encendida hasta cerrar la puerta. |
| Fronteras estrictas | Puerta=40 cm; luego H=90 %, T=12 °C; T=1 °C o 15 °C | Esos valores exactos no disparan los umbrales correspondientes. La resolución de la perilla puede requerir valores próximos. |
| CPI sin alarma | T=8 °C, H=80 % | CPI 95 y estado operativo normal. |

El texto de `createdAt` debe ser una fecha UTC ISO 8601 (`YYYY-MM-DDTHH:MM:SSZ`) después de sincronizar NTP. Si aún no hay hora de red, se envía `UNSYNCED` de forma explícita; nunca se hace pasar el tiempo de encendido por fecha real.

## Arquitectura que conviene explicar en el examen

`Button/DhtSensor/UltrasonicSensor → Event → ReeferGuardDevice.on() → Command/handle() → RelayActuator y CharacterLcdDisplay`. El `SamplingScheduler` genera las lecturas de acuerdo con el modo. Una consulta (`GetReeferStatusQuery`) construye una instantánea inmutable; `ReeferTelemetryPackage` serializa los siete campos; la tarea de red del framework publica por `MqttGatewayClient`. `loop()` sólo cede tiempo a FreeRTOS.

Las clases auxiliares y de dominio están en archivos `.h`; `sketch.ino` crea el `Device` en `setup()` y deja `loop()` inhibido. Se reutilizan los sensores y actuadores existentes del framework; no se crean descendientes vacíos. El código usa nombres y comentarios Doxygen en inglés, constantes para pines y umbrales, y registra empresa, autor y modos al iniciar.

## Alcance de MQTT

Se usa `Wokwi-GUEST`, `broker.hivemq.com:1883` y el tema `maersk/reeferguard/u202312629/telemetry` como **endpoint de simulación**. El caso no proporciona credenciales ni dirección de Captain Peter o TOS. Para verificar publicación externa, suscríbete al tema con un cliente MQTT compatible. El monitor serial permite verificar cada JSON aunque el broker público no responda: se muestra una vez por muestra y, tras dos intentos fallidos, se descarta esa muestra para que la siguiente de 10 s siga avanzando. El framework añade `timestamp` y `sequence` de envoltura a los siete campos pedidos.

## Lista de revisión antes de entregar

- [ ] El ZIP abre y tiene seis archivos en su raíz: `.ino`, `.json`, `.txt` y tres `.h`; ningún `.cpp`.
- [ ] `libraries.txt` contiene exactamente las dos bibliotecas y las dos líneas de comentario indicadas.
- [ ] El proyecto compila y la consola muestra Maersk, autor, código, MAC y modos.
- [ ] Se prueban ambos botones, los dos ultrasonidos, DHT22, prioridad de estados, LCD y relé.
- [ ] El JSON aparece cada 10 s, con MAC personalizada, fecha/hora y los siete campos.
- [ ] Se ha guardado el proyecto Wokwi y se ha copiado su URL real si se requiere compartirlo.
