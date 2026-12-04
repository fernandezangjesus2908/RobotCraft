# Firmware ESP32 · RobotCraft TCP

Servidor TCP de ejemplo que recibe consignas de RobotCraft Studio y devuelve
telemetría cada 100 ms.

```bash
cp include/secrets.example.h include/secrets.h
# edita WiFi y, cuando el cableado esté listo, ENABLE_SERVO_OUTPUT
pio run -t upload
pio device monitor
```

- Placa por defecto: `esp32dev`.
- Puerto TCP: **4210**.
- Pines de servo: 13, 12, 14, 27, 26, 25.
- Sin `ENABLE_SERVO_OUTPUT`, la placa simula el movimiento y sigue enviando
  `STATE`.
- Alimenta los servos con una fuente externa y une los GND.

La guía completa, el protocolo y las medidas de seguridad están en
[`docs/MICROCONTROLADORES.md`](../../../docs/MICROCONTROLADORES.md).
