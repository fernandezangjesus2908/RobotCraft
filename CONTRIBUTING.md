# Contribuir a RobotCraft

Gracias por el interés. Este proyecto es pequeño y prioriza cambios claros,
probados y documentados.

## Preparar el entorno

```bash
git clone https://github.com/fernandezangjesus2908/RobotCraft.git
cd robotcraft
cargo test -p robotcraft-core
cargo build -p robotcraft-app
./target/debug/robotcraft
```

Requisitos: Rust 1.85+, Linux con X11/Wayland para la GUI. Para las pruebas de
C++ y Python:

```bash
cargo build -p robotcraft-core
g++ -std=c++17 -O2 bindings/cpp/example.cpp \
    -I crates/core/include -L target/debug -lrobotcraft_core \
    "-Wl,-rpath,$PWD/target/debug" -o /tmp/robotcraft-cpp
/tmp/robotcraft-cpp

PYTHONPATH=bindings/python \
ROBOTCRAFT_LIB="$PWD/target/debug/librobotcraft_core.so" \
python3 bindings/python/examples/demo.py
```

## Antes de enviar un cambio

1. Ejecuta `cargo fmt --all`.
2. Ejecuta `cargo clippy --workspace --all-targets -- -D warnings` si tu versión
   de Clippy no añade falsos positivos con las dependencias.
3. Ejecuta `cargo test --workspace`.
4. Prueba la GUI y, si tocas STEP, exporta un archivo y ábrelo en un CAD.
5. Prueba C++ y Python si modificas `ffi.rs` o la cabecera.

En la medida de lo posible, añade un test que falle antes del cambio y pase
después. Los tests del núcleo están en los módulos de `crates/core/src/`.

## Estilo

- Sigue el estilo existente: Rust idiomático, nombres en inglés en la API
  pública y textos de interfaz en español.
- Documenta las funciones públicas con `///`.
- No añadas dependencias sin justificar el coste en tamaño o memoria.
- Evita `unwrap()` en rutas de producción; usa `Result` y mensajes de error
  claros.
- Mantén la ABI C estable: si cambias una estructura o firma, actualiza
  `robotcraft_core.h`, `docs/API.md` y los ejemplos.
- Para la GUI, respeta la paleta y los componentes de `theme.rs`.
- No incluyas archivos generados (`target/`, `dist/`, STEP de prueba).

## Mensajes de commit

Se aceptan mensajes en español o inglés. Se recomienda:

```text
tipo(alcance): resumen breve

Cuerpo opcional con el porqué del cambio.
```

Tipos habituales: `feat`, `fix`, `docs`, `test`, `refactor`, `build`, `ci`.

Ejemplos:

```text
feat(ik): añadir búsqueda de línea configurable
fix(step): validar caras antes de escribir el archivo
docs(windows): documentar el empaquetado con MSVC
```

## Pull requests

- Describe el problema y la solución.
- Indica cómo lo probaste (Linux/Windows, versión de Rust, CAD usado).
- Mantén el PR enfocado; separa refactors grandes de cambios funcionales.
- Si afecta a la interfaz, adjunta una captura.
- Si afecta a STEP, adjunta el archivo generado o un enlace, e indica el
  programa CAD con el que lo abriste.

## Áreas donde ayudar

- Presets de robots y herramientas de calibración.
- Trayectorias y reproducción de movimientos.
- Validación STEP con OpenCascade en CI.
- Empaquetado firmado para macOS.
- Traducción de la interfaz al inglés manteniendo el español.
- Pruebas en Windows 10/11 y en portátiles con GPU integrada.

## Licencia

Al contribuir aceptas que tu aportación se publique bajo la licencia MIT del
proyecto. No incluyas código de terceros sin una licencia compatible.
