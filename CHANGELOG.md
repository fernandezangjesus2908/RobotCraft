# Cambios

## 0.1.0 — 2026-12-03

Primera versión pública de RobotCraft Studio.

- Aplicación nativa con `egui`/`eframe` y visor 3D por software.
- Robot 6R con parámetros DH editables y límites articulares.
- Cinemática directa, Jacobiano geométrico e IK numérica DLS con traza.
- Exportación STEP AP203 de ensamblaje y de las siete piezas.
- CLI headless para generar STEP y consultar la pose.
- Enlace WiFi/TCP bidireccional con ESP32: consignas, telemetría y STOP.
- Firmware de ejemplo para ESP32 y simulador TCP sin hardware.
- Núcleo con ABI C, header para C++, SDK estático/dinámico y wrapper de
  Python basado en `ctypes`.
- AppImage para Linux y empaquetado portable para Windows.
- Documentación de arquitectura, STEP, API y compilación en Windows.
- CI para tests, ejemplos de C++/Python, compilación del firmware ESP32 y
  releases multiplataforma.
