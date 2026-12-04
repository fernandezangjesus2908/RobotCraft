#!/usr/bin/env bash
# Construye la AppImage de RobotCraft. No requiere FUSE: appimagetool se
# ejecuta con --appimage-extract-and-run.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VERSION="$(sed -n 's/^version = "\(.*\)"/\1/p' "$ROOT/Cargo.toml" | head -1)"
ARCH="$(uname -m)"
DIST="$ROOT/dist"
TOOLS="$DIST/tools"
APPDIR="$DIST/RobotCraft.AppDir"
OUT="$DIST/RobotCraft-$VERSION-$ARCH.AppImage"

echo "RobotCraft $VERSION · AppImage $ARCH"

cargo build --release -p robotcraft-app --manifest-path "$ROOT/Cargo.toml"

rm -rf "$APPDIR"
mkdir -p \
    "$APPDIR/usr/bin" \
    "$APPDIR/usr/share/applications" \
    "$APPDIR/usr/share/icons/hicolor/512x512/apps" \
    "$APPDIR/usr/share/doc/robotcraft"

install -m 755 "$ROOT/target/release/robotcraft" "$APPDIR/usr/bin/robotcraft"
install -m 644 "$ROOT/packaging/appimage/robotcraft.desktop" \
    "$APPDIR/usr/share/applications/robotcraft.desktop"
install -m 644 "$ROOT/assets/branding/robotcraft-512.png" \
    "$APPDIR/usr/share/icons/hicolor/512x512/apps/robotcraft.png"
install -m 644 "$ROOT/LICENSE" "$APPDIR/usr/share/doc/robotcraft/LICENSE" 2>/dev/null || true
install -m 755 "$ROOT/packaging/appimage/AppRun" "$APPDIR/AppRun"

# Archivos que AppImage espera en la raíz del AppDir.
cp "$APPDIR/usr/share/applications/robotcraft.desktop" "$APPDIR/robotcraft.desktop"
cp "$APPDIR/usr/share/icons/hicolor/512x512/apps/robotcraft.png" "$APPDIR/robotcraft.png"

# appimagetool se descarga una sola vez en dist/tools.
TOOL="$TOOLS/appimagetool-$ARCH.AppImage"
mkdir -p "$TOOLS"
if [ ! -x "$TOOL" ]; then
    echo "Descargando appimagetool..."
    curl -fL --retry 3 \
        "https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-$ARCH.AppImage" \
        -o "$TOOL"
    chmod +x "$TOOL"
fi

rm -f "$OUT"
ARCH="$ARCH" "$TOOL" --appimage-extract-and-run --no-appstream "$APPDIR" "$OUT"
chmod +x "$OUT"

echo "AppImage: $OUT"
