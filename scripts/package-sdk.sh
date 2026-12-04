#!/usr/bin/env bash
# Empaqueta el SDK de RobotCraft para Linux: biblioteca, cabecera C,
# ejemplos de C++ y módulo de Python.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VERSION="$(sed -n 's/^version = "\(.*\)"/\1/p' "$ROOT/Cargo.toml" | head -1)"
TRIPLE="$(rustc -vV | sed -n 's/^host: //p')"
DIST="$ROOT/dist"
NAME="robotcraft-sdk-$TRIPLE"
OUT="$DIST/$NAME"

echo "RobotCraft $VERSION · $TRIPLE"

cargo build --release -p robotcraft-core --manifest-path "$ROOT/Cargo.toml"

rm -rf "$OUT"
mkdir -p "$OUT/include" "$OUT/lib" "$OUT/cpp" "$OUT/python/robotcraft" "$OUT/python/examples"

cp "$ROOT/crates/core/include/robotcraft_core.h" "$OUT/include/"
cp "$ROOT/target/release/librobotcraft_core.so" "$OUT/lib/"
cp "$ROOT/target/release/librobotcraft_core.a" "$OUT/lib/"

cp "$ROOT/bindings/cpp/example.cpp" "$ROOT/bindings/cpp/CMakeLists.txt" "$OUT/cpp/"
cp "$ROOT/bindings/python/robotcraft/__init__.py" "$OUT/python/robotcraft/"
cp "$ROOT/bindings/python/examples/demo.py" "$OUT/python/examples/"
cp "$ROOT/LICENSE" "$OUT/LICENSE" 2>/dev/null || true

printf '%s\n' "$VERSION" > "$OUT/VERSION"

cat > "$OUT/README.md" <<'EOF'
# SDK de RobotCraft

Núcleo de cinemática 6R y exportación STEP para C++ y Python.

## Contenido

```
include/robotcraft_core.h   ABI C documentada
lib/librobotcraft_core.so   biblioteca compartida
lib/librobotcraft_core.a    biblioteca estática
cpp/example.cpp             ejemplo de C++
python/robotcraft/          módulo de Python (ctypes)
python/examples/demo.py     ejemplo de Python
```

## C++

```bash
g++ -std=c++17 -O2 cpp/example.cpp \
    -I include -L lib -lrobotcraft_core \
    -Wl,-rpath,"$PWD/lib" -o robotcraft-cpp
./robotcraft-cpp salida.step
```

Con CMake:

```bash
cmake -S cpp -B build -DROBOTCRAFT_INCLUDE="$PWD/include" -DROBOTCRAFT_LIB_DIR="$PWD/lib"
cmake --build build
./build/example
```

## Python

```bash
export PYTHONPATH="$PWD/python"
export ROBOTCRAFT_LIB="$PWD/lib/librobotcraft_core.so"
python3 python/examples/demo.py
```

## Unidades

Longitudes en milímetros y ángulos en radianes, igual que la ABI C.

El STEP es AP203 con B-Rep facetado: válido para intercambio y revisión,
no para fabricación de precisión.
EOF

tar -C "$DIST" -czf "$DIST/$NAME.tar.gz" "$NAME"
echo "SDK: $DIST/$NAME.tar.gz"
