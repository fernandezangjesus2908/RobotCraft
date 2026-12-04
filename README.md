<p align="center">
  <img src="assets/branding/robotcraft-256.png" width="112" alt="RobotCraft">
</p>

<h1 align="center">RobotCraft Studio</h1>

<p align="center">
  Banco de cinemática para un robot de 6 ejes, nativo en Rust.<br>
  Cinemática directa e inversa en vivo, Jacobiano, ajuste de parámetros DH y exportación STEP.
</p>

<p align="center">
  <img alt="Rust" src="https://img.shields.io/badge/Rust-1.85%2B-2b2520?logo=rust&logoColor=white">
  <img alt="egui" src="https://img.shields.io/badge/GUI-egui%20%2F%20eframe-5b5bd6">
  <img alt="STEP" src="https://img.shields.io/badge/STEP-AP203-2f7d5a">
  <img alt="Licencia" src="https://img.shields.io/badge/licencia-MIT-5b5bd6">
</p>

![Interfaz de RobotCraft Studio](docs/img/captura.png)

## Qué es

RobotCraft Studio es una aplicación de escritorio para **probar y entender la
cinemática de un brazo robótico 6R**. No usa webview ni motores 3D externos:
la interfaz está dibujada con `egui` y el visor 3D se rasteriza por software.

- **Cinemática directa (FK)** con sliders articulares y lectura instantánea de
  la pose del efector.
- **Cinemática inversa (IK)** numérica con Jacobiano geométrico, amortiguación
  DLS y búsqueda de línea. El objetivo se edita en posición y RPY.
- **Parámetros DH editables** (θ offset, d, a, α) y límites articulares.
- **Jacobiano 6×6** visible y copiable.
- **Traza de convergencia** del solver, error de posición/orientación, tiempo de
  cálculo y memoria RSS.
- **Exportación STEP AP203**: un ensamblaje completo o las 7 piezas por separado.
- **Núcleo reutilizable** desde C++ y Python mediante una ABI C estable.
- **Modo headless** para generar STEP desde scripts y CI.
- **Enlace ESP32 por WiFi/TCP** bidireccional: envía consignas, recibe
  telemetría y compara objetivo y estado real.

## Inicio rápido

### AppImage (Linux)

Descarga `RobotCraft-<versión>-x86_64.AppImage` desde la sección de releases y:

```bash
chmod +x RobotCraft-0.1.0-x86_64.AppImage
./RobotCraft-0.1.0-x86_64.AppImage
```

Si tu sistema no tiene FUSE:

```bash
./RobotCraft-0.1.0-x86_64.AppImage --appimage-extract-and-run
```

La AppImage incluye el binario, las fuentes y el icono. No necesita instalar
Rust ni Python.

### Compilar desde el código

Requisitos: Rust 1.85 o superior, un entorno gráfico Linux (X11 o Wayland) y
las dependencias habituales de `eframe` (X11/Wayland, OpenGL). En Arch Linux:

```bash
sudo pacman -S --needed base-devel rust
```

Compilar y abrir:

```bash
cargo build --release -p robotcraft-app
./target/release/robotcraft
```

Comprobar el núcleo:

```bash
cargo test -p robotcraft-core
```

Generar la AppImage:

```bash
./scripts/build-appimage.sh
```

## Interfaz

- **Movimiento · Directa**: mueve las articulaciones J1–J6 y observa la pose
  resultante.
- **Movimiento · Inversa**: edita la posición X/Y/Z y los ángulos roll/pitch/yaw
  del objetivo; el solver calcula las articulaciones.
- **Cálculos**: estado del solver, iteraciones, error, tiempo, traza, matriz de
  pose homogénea, RPY, articulaciones y consumo de memoria.
- **Jacobiano**: matriz 6×6 con velocidades lineal y angular.
- **STEP**: carpeta de salida, exportación de ensamblaje o piezas y registro de
  operaciones.
- **Enlace**: conexión TCP con un ESP32, envío manual o automático de la pose,
  telemetría por articulación, STOP y registro del protocolo.
- **Parámetros DH**: ventana de edición con restauración a los valores por
  defecto.

En el visor: arrastra con el botón izquierdo para orbitar, usa la rueda para
acercar/alejar y el botón derecho para desplazar. `Encuadrar` vuelve a centrar
el robot.

## Modo headless

El mismo binario funciona sin pantalla, útil para CI o para automatizar
exportaciones:

```bash
# Versión
./target/release/robotcraft --version

# Pose del efector con la articulación q2 a 60° y q3 a −90°
./target/release/robotcraft --fk --q 0,60,-90,0,30,0

# Ensamblaje STEP
./target/release/robotcraft --export-step salida/robot.step

# Las 7 piezas, cada una en su archivo
./target/release/robotcraft --export-parts salida/piezas
```

`--q` recibe seis ángulos en **grados**, separados por comas. Sin `--q` se usa
la pose de inicio. Añade `--silent` para no imprimir el resumen.

## Enlace con ESP32

La pestaña **Enlace** convierte a RobotCraft en una consola para un robot real.
El ESP32 actúa como servidor TCP en el puerto `4210`; la app se conecta, envía
las seis articulaciones en grados y recibe `STATE` con la posición de la placa.

```text
RobotCraft  ── Q <q1..q6> / STOP / PING ──▶  ESP32
            ◀── HELLO / STATE / ACK / ERR ──
```

- Envío manual de la pose o automático al mover el robot (máx. 10 Hz).
- Telemetría con objetivo, valor real y diferencia por articulación.
- Modo «Seguir telemetría» para que el visor 3D reproduzca el estado del ESP32.
- STOP de software y registro del protocolo.

El firmware de ejemplo para PlatformIO está en
`firmware/esp32/robotcraft_tcp/` (Arduino + ESP32Servo). Para probar sin
hardware:

```bash
python3 scripts/esp32-simulator.py
# En la GUI: host 127.0.0.1, puerto 4210, Conectar
```

Guía completa, cableado, protocolo y seguridad:
[docs/MICROCONTROLADORES.md](docs/MICROCONTROLADORES.md).

> El enlace no usa TLS ni autenticación. Úsalo en una red local de confianza y
> mantén una parada de emergencia física para los servos.

## Usar el núcleo desde C++

La API está en `crates/core/include/robotcraft_core.h`. Ejemplo mínimo:

```cpp
#include "robotcraft_core.h"

RcRobot robot{};
rc_robot_default(&robot);

double q[6] = {0.0, 1.047, -1.571, 0.0, 0.524, 0.0};
double t[16];
rc_forward_kinematics(&robot, q, t);
// t en fila mayor; t[3], t[7], t[11] son X, Y, Z del TCP en mm.
```

Compilación directa desde el repositorio:

```bash
cargo build --release -p robotcraft-core
g++ -std=c++17 -O2 bindings/cpp/example.cpp \
    -I crates/core/include -L target/release -lrobotcraft_core \
    "-Wl,-rpath,$PWD/target/release" -o robotcraft-cpp
./robotcraft-cpp
```

O con CMake:

```bash
cmake -S bindings/cpp -B build/cpp
cmake --build build/cpp
./build/cpp/example
```

El ejemplo completo incluye FK, IK y exportación STEP opcional:

```bash
./robotcraft-cpp salida.step
```

## Usar el núcleo desde Python

El módulo usa solo `ctypes`; no requiere PyO3, NumPy ni compilación de
extensiones.

```bash
cargo build --release -p robotcraft-core
PYTHONPATH=bindings/python \
ROBOTCRAFT_LIB="$PWD/target/release/librobotcraft_core.so" \
python3 bindings/python/examples/demo.py
```

```python
import math
from robotcraft import Robot

robot = Robot.default()
q = [0, math.radians(60), math.radians(-90), 0, math.radians(30), 0]

pose = robot.fk(q)
solved, info = robot.ik(pose, seed=[0.0] * 6)
print(info.converged, info.iterations, info.pos_error)

robot.export_step_assembly(solved, "robot.step")
robot.export_step_parts(solved, "piezas")
```

El cargador busca la biblioteca en `ROBOTCRAFT_LIB`, junto al paquete, en
`target/release` y en las rutas del sistema. `robotcraft.library_path()` indica
qué archivo se cargó.

## SDK para C++ y Python

El script de empaquetado compila el núcleo y genera un archivo listo para
distribuir:

```bash
./scripts/package-sdk.sh
# dist/robotcraft-sdk-x86_64-unknown-linux-gnu.tar.gz
```

Incluye `include/`, `lib/` (compartida y estática), ejemplos de C++ y el módulo
de Python.

## Exportación STEP

- Esquema **AP203** (`CONFIG_CONTROL_DESIGN`).
- B-Rep **facetado**: cilindros aproximados con 24 caras planas.
- Unidades en **milímetros**.
- Ensamblaje con Base y Link_1…Link_6, o un archivo por pieza.
- Los sólidos se validan internamente como mallas cerradas y orientables antes
  de escribir el archivo.

El STEP sirve para intercambio, revisión visual y docencia. **No es un modelo
fabricable**: no incluye tolerancias, roscas, chaflanes, GD&T ni superficies
NURBS. Los cilindros se ven poligonales al hacer zoom. Se puede abrir en
FreeCAD, SolidWorks, Inventor y otros programas compatibles con AP203.

Más detalles en [docs/STEP.md](docs/STEP.md).

## Arquitectura

```text
crates/core/      Robot 6R, FK, Jacobiano, IK DLS, mallas y exportador STEP
  include/        Cabecera C para C++ y otros lenguajes
crates/app/       GUI nativa con egui/eframe y visor 3D por software
bindings/cpp/     Ejemplo y CMake
bindings/python/  Envoltorio ctypes y ejemplo
firmware/esp32/   Firmware de ejemplo para el enlace WiFi/TCP
packaging/        AppImage, escritorio y recursos de Windows
scripts/          Build de AppImage, SDK y simulador ESP32
docs/             Arquitectura, STEP, microcontroladores y guía de Windows
```

El perfil `release` usa `opt-level = "z"`, LTO thin, un solo codegen unit y
símbolos eliminados para reducir tamaño y memoria. El núcleo no asigna en el
bucle del solver: usa matrices de tamaño fijo de `nalgebra` y una traza de 64
muestras como máximo.

Medidas orientativas en un equipo de escritorio: FK en pocos microsegundos, IK
en decenas de microsegundos y RSS de la GUI en torno a 60–80 MB (incluye el
driver gráfico).

## Documentación

- [Arquitectura y algoritmo](docs/ARQUITECTURA.md)
- [Formato STEP y límites](docs/STEP.md)
- [Enlace con ESP32 y protocolo TCP](docs/MICROCONTROLADORES.md)
- [Compilar un `.exe` de Windows](docs/WINDOWS.md)
- [Referencia de la ABI C](docs/API.md)
- [Cambios de cada versión](CHANGELOG.md)
- [Contribuir](CONTRIBUTING.md)

## Estado

RobotCraft 0.1.0 es una base funcional y didáctica. Cosas que ya funcionan:
FK/IK, edición DH, Jacobiano, visor, exportación STEP, CLI, ABI C y ejemplos de
C++/Python. Ideas siguientes: presets de robots, reproducción de trayectorias,
validación STEP con OpenCascade y empaquetado firmado para macOS.

Las mallas se validan internamente, pero el proyecto no incluye FreeCAD en CI.
Si encuentras un STEP que no abra en tu CAD, abre una incidencia con el archivo
y la versión usada.

## Licencia

MIT. Consulta [LICENSE](LICENSE).

Las tipografías **Inter** y **JetBrains Mono** se distribuyen bajo SIL Open Font
License; las licencias están en `assets/fonts/`.
# RobotCraft
