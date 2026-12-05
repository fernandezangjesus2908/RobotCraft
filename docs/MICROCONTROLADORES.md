# Enlace con microcontroladores (ESP32)

RobotCraft puede enviar la pose calculada a un ESP32 y recibir su telemetría por
WiFi. El objetivo es que el banco de cinemática sirva también como consola de
pruebas para un robot real o un prototipo de servos.

```text
┌──────────────────┐        TCP · puerto 4210        ┌──────────────┐
│ RobotCraft Studio│  Q <q1..q6> / STOP / PING  ───▶ │    ESP32     │
│  (cliente TCP)   │  ◀─── STATE / ACK / PONG / ERR   │ (servidor)   │
└──────────────────┘                                 └──────┬───────┘
                                                            │ PWM
                                                     ┌──────▼───────┐
                                                     │ 6 servos /   │
                                                     │ drivers      │
                                                     └──────────────┘
```

El ESP32 es el servidor: escucha en el puerto **4210** y la aplicación se
conecta a su IP. No hay nube, ni broker MQTT, ni dependencias de Python en el
camino de control.

## Qué incluye el repositorio

| Ruta | Contenido |
|------|-----------|
| `firmware/esp32/robotcraft_tcp/` | Firmware de ejemplo para PlatformIO |
| `scripts/esp32-simulator.py` | Simulador TCP sin hardware |
| `crates/app/src/link.rs` | Cliente TCP, protocolo y pruebas |
| Pestaña **Enlace** de la GUI | Conexión, envío, telemetría y registro |

## Probar sin hardware

El simulador implementa el mismo protocolo que el firmware. Es la forma más
rápida de probar la interfaz y el flujo bidireccional.

```bash
python3 scripts/esp32-simulator.py
```

Por defecto escucha en `0.0.0.0:4210`. También puedes usar otra interfaz o
puerto:

```bash
python3 scripts/esp32-simulator.py --host 127.0.0.1 --port 4210
```

En RobotCraft:

1. Abre la pestaña **Enlace**.
2. Escribe `127.0.0.1` y el puerto `4210`.
3. Pulsa **Conectar**. Debe aparecer `ESP32-Simulador`.
4. Activa **Enviar automáticamente al mover el robot** y mueve las
   articulaciones o el objetivo.
5. Activa **Seguir la telemetría del ESP32** para que el robot 3D siga el estado
   devuelto por la placa.

El simulador mueve las articulaciones a 90°/s y responde a `STOP`.

![Pestaña Enlace conectada al simulador](img/captura-enlace.png)

En la captura, J3 todavía está en rampa hacia la consigna: la columna **Δ**
muestra la diferencia entre el objetivo y la telemetría.

## Flashear el ESP32

### Requisitos

- ESP32 con WiFi de 2,4 GHz.
- PlatformIO Core o la extensión de PlatformIO para VS Code.
- Fuente externa de 5–6 V para los servos. **No alimentes seis servos desde el
  regulador del ESP32.**
- Servos de 180° (SG90, MG996R, etc.) o drivers adecuados.

El firmware está fijado a `espressif32@6.12.0` y `ESP32Servo@3.2.1`; el CI lo
compila en cada cambio para detectar incompatibilidades.

### Configurar

```bash
cd firmware/esp32/robotcraft_tcp
cp include/secrets.example.h include/secrets.h
```

Edita `include/secrets.h`:

```cpp
#define WIFI_SSID "MI_RED"
#define WIFI_PASSWORD "MI_CLAVE"
```

Los pines por defecto son:

| Junta | GPIO |
|-------|-----:|
| J1 | 13 |
| J2 | 12 |
| J3 | 14 |
| J4 | 27 |
| J5 | 26 |
| J6 | 25 |

Cámbialos en `SERVO_PINS` según tu placa y tu cableado. Los servos se conectan a
la fuente externa; el GND de la fuente y el GND del ESP32 deben estar unidos.

### Compilar y subir

```bash
pio run -t upload
pio device monitor
```

El monitor serie muestra la IP asignada. También se anuncia por mDNS como
`robotcraft.local`, aunque en algunos sistemas hace falta usar la IP directa.

### Activar los servos

Por seguridad, el firmware arranca en **modo simulación**: recibe consignas y
devuelve telemetría, pero no mueve servos. Cuando el cableado y la alimentación
estén verificados, descomenta en `include/secrets.h`:

```cpp
#define ENABLE_SERVO_OUTPUT 1
```

Vuelve a compilar y subir. Los servos se mueven con una rampa de 60°/s. El
firmware limita las articulaciones a ±170° y mapea ese rango al recorrido útil
del servo.

## Usar la pestaña Enlace

- **Host / Puerto**: IP del ESP32 y `4210`.
- **Conectar**: abre la conexión TCP.
- **Enviar pose**: manda los seis ángulos actuales en grados.
- **Enviar automáticamente**: manda la pose cuando cambia, como máximo a 10 Hz.
- **Seguir la telemetría**: sustituye la pose 3D por `STATE` y pasa a modo
  Directa. Útil para comprobar lo que está haciendo la placa.
- **STOP**: pide a la placa que detenga el movimiento.
- **Objetivo y telemetría**: compara consigna, posición recibida y diferencia
  por articulación.
- **Registro del enlace**: conexión, dispositivo, errores y ACK.

La conexión se ejecuta en un hilo aparte; la interfaz no se bloquea si el ESP32
no responde. Un fallo de red no cierra la aplicación.

> El `STOP` de la aplicación es una parada de software. Para un robot real,
> instala una parada de emergencia física que corte la alimentación de los
> servos y no dependa del WiFi.

## Protocolo

- Transporte: **TCP**.
- Puerto por defecto: **4210**.
- Codificación: **UTF-8**, una orden por línea terminada en `\n`.
- Ángulos: **grados**.
- Longitud máxima recomendada de línea: **160 caracteres**.

### Aplicación → ESP32

| Línea | Significado |
|-------|-------------|
| `Q <q1> <q2> <q3> <q4> <q5> <q6>` | Consigna de las seis articulaciones |
| `STOP` | Detener el movimiento |
| `PING` | Comprobar que la placa responde |

Ejemplo:

```text
Q 0.000 45.000 -120.000 0.000 45.000 0.000
```

### ESP32 → aplicación

| Línea | Significado |
|-------|-------------|
| `HELLO ROBOTCRAFT 1 <nombre>` | Presentación y versión del protocolo |
| `STATE <q1> ... <q6>` | Posición actual o estimada, cada 100 ms |
| `ACK Q` | Consigna aceptada |
| `ACK STOP` | Parada aceptada |
| `PONG` | Respuesta a `PING` |
| `ERR <texto>` | Error de sintaxis o de límites |

La aplicación ignora líneas desconocidas y valida que `STATE` tenga seis
números finitos. El firmware valida las consignas antes de mover.

### Añadir encoders

El ejemplo usa la posición suavizada como telemetría. Si tu robot tiene
encoders, sustituye `current_q` por la lectura real en `send_state()` y adapta
`update_motion()` para cerrar el lazo. El protocolo no cambia.

## Seguridad y red

- Usa una red WiFi de confianza. El protocolo **no tiene autenticación ni TLS**.
- No expongas el puerto 4210 a Internet ni hagas *port forwarding* al ESP32.
- Si necesitas acceso remoto, usa una VPN.
- Abre el puerto solo en la red local. En Windows, el Firewall puede preguntar
  la primera vez que RobotCraft se conecte.
- Verifica los límites articulares y el sentido de giro antes de activar los
  servos.
- Alimenta los servos con una fuente dimensionada para la corriente de pico.
- Añade un interruptor o relé de parada de emergencia en la alimentación.

## Problemas frecuentes

| Síntoma | Causa probable | Solución |
|---------|----------------|----------|
| `No se pudo conectar` | IP incorrecta o puerto cerrado | Comprueba la IP en el monitor serie y el puerto 4210 |
| La conexión se queda en «Conectando» | WiFi de 5 GHz o red aislada | El ESP32 solo usa 2,4 GHz; revisa el aislamiento de clientes |
| `La placa cerró la conexión` | El ESP32 se reinició o expulsó al cliente | Revisa la alimentación y el monitor serie |
| No llegan `STATE` | El cliente no está conectado o el firmware no envía | Espera 100 ms; comprueba el registro |
| Los servos no se mueven | `ENABLE_SERVO_OUTPUT` vale 0 | Actívalo después de revisar el cableado |
| Un servo gira al revés | Sentido mecánico invertido | Cambia su valor en `SERVO_DIRECTION` |
| El robot se mueve solo al desconectar | No se detectó el cierre | El firmware para el cliente al perder la conexión; revisa la versión |
| El puerto está ocupado | Otro programa usa 4210 | Cambia el puerto en firmware y en la GUI |

## Alternativas

El protocolo es deliberadamente pequeño para poder implementarlo en otras
placas. Un STM32 con un módulo WiFi, un Raspberry Pi Pico W o un ESP8266 pueden
exponer el mismo servidor TCP. La app solo necesita seis ángulos `STATE` y
aceptar `Q`/`STOP`.

Para un enlace USB serie no hace falta cambiar la GUI: se puede añadir un
pequeño puente serie↔TCP en Python o en la propia placa. La interfaz de RobotCraft
sigue siendo TCP.
