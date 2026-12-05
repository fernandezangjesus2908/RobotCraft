# Compilar RobotCraft para Windows

RobotCraft es un binario nativo de Rust. En Windows no hay webview, instalador
ni dependencias de Python: la aplicación es un único `.exe` que usa OpenGL del
sistema. Esta guía produce:

- `robotcraft.exe` para abrir la GUI;
- un ZIP portable;
- un SDK con la DLL del núcleo para C++ y Python.

## Requisitos

1. **Windows 10 u 11 de 64 bits.**
2. **Rust** con el toolchain MSVC:

   ```powershell
   winget install Rustlang.Rustup
   rustup default stable-x86_64-pc-windows-msvc
   ```

   O descarga `rustup-init.exe` desde <https://rustup.rs> y elige
   `x86_64-pc-windows-msvc`.

3. **Visual Studio Build Tools 2022** con la carga de trabajo
   *Desarrollo para el escritorio con C++*. Incluye MSVC, Windows SDK y el
   enlazador que Rust necesita. No hace falta instalar el IDE completo.
4. **Git** (opcional) y **CMake** (opcional, solo para el ejemplo de C++).

Comprueba el entorno en una PowerShell nueva:

```powershell
rustc --version
cargo --version
```

Si `cargo` no aparece, cierra y vuelve a abrir la terminal para que se actualice
el `PATH`.

## Compilar la aplicación

```powershell
git clone https://github.com/fernandezangjesus2908/RobotCraft.git
cd robotcraft
cargo build --release -p robotcraft-app
```

El resultado es:

```text
target\release\robotcraft.exe
```

Pruébalo:

```powershell
.\target\release\robotcraft.exe --version
.\target\release\robotcraft.exe
```

También puedes generar un STEP sin abrir la ventana:

```powershell
.\target\release\robotcraft.exe --export-step salida\robot.step
```

Si el `.exe` no arranca por falta de OpenGL, actualiza los drivers de la GPU.
En máquinas virtuales o escritorios remotos puede ser necesario habilitar
aceleración 3D.

## Crear el ZIP portable

El script `packaging\windows\build.ps1` compila la app y el núcleo, y genera la
aplicación portable y el SDK:

```powershell
powershell -ExecutionPolicy Bypass -File packaging\windows\build.ps1
```

Resultado en `dist\`:

```text
RobotCraft-0.1.0-windows-x86_64.zip
robotcraft-sdk-x86_64-pc-windows-msvc.zip
```

El ZIP de la aplicación contiene `robotcraft.exe`, `README.md`, `LICENSE` y la
documentación. No requiere instalación: se descomprime y se ejecuta.

Para omitir la compilación si ya tienes los binarios:

```powershell
powershell -ExecutionPolicy Bypass -File packaging\windows\build.ps1 -SkipBuild
```

## SDK para C++

Compila el núcleo:

```powershell
cargo build --release -p robotcraft-core
```

En `target\release\` aparecen:

```text
robotcraft_core.dll        biblioteca en tiempo de ejecución
robotcraft_core.dll.lib    import library para MSVC
robotcraft_core.lib        biblioteca estática
robotcraft_core.pdb        símbolos (opcional)
```

Compila el ejemplo con MSVC desde una *Developer PowerShell for VS 2022*:

```powershell
cl /std:c++17 /O2 /EHsc `
   /I crates\core\include `
   bindings\cpp\example.cpp `
   /link /LIBPATH:target\release robotcraft_core.dll.lib
```

Copia `robotcraft_core.dll` junto a `example.exe` antes de ejecutarlo:

```powershell
Copy-Item target\release\robotcraft_core.dll .
.\example.exe salida.step
```

Si prefieres enlazar estáticamente, usa `robotcraft_core.lib` en lugar de la
import library; el `.exe` no necesitará la DLL.

Con CMake:

```powershell
cmake -S bindings\cpp -B build\cpp `
  -DROBOTCRAFT_INCLUDE="$PWD\crates\core\include" `
  -DROBOTCRAFT_LIB_DIR="$PWD\target\release"
cmake --build build\cpp --config Release
.\build\cpp\Release\example.exe salida.step
```

El ejemplo detecta `robotcraft_core.dll.lib`, enlaza la import library y copia
`robotcraft_core.dll` junto al `.exe`. Si solo tienes la biblioteca estática,
enlaza `robotcraft_core.lib` manualmente.

## SDK para Python

El módulo usa `ctypes`, así que solo necesita la DLL:

```powershell
$env:PYTHONPATH = "$PWD\bindings\python"
$env:ROBOTCRAFT_LIB = "$PWD\target\release\robotcraft_core.dll"
python bindings\python\examples\demo.py
```

También puedes copiar `robotcraft_core.dll` dentro de
`bindings\python\robotcraft\`; el cargador la encuentra junto al paquete.

Python 3.10 o superior. No hace falta compilar una extensión ni instalar
NumPy.

## Compilación cruzada desde Linux

Si quieres generar el `.exe` sin una máquina Windows, usa el target GNU. La
calidad y las pruebas son mejores con MSVC, pero para CI o una compilación
rápida funciona:

```bash
sudo pacman -S --needed mingw-w64-gcc
rustup target add x86_64-pc-windows-gnu
cargo build --release --target x86_64-pc-windows-gnu -p robotcraft-app
```

El binario queda en:

```text
target/x86_64-pc-windows-gnu/release/robotcraft.exe
```

Para el núcleo:

```bash
cargo build --release --target x86_64-pc-windows-gnu -p robotcraft-core
```

Genera `robotcraft_core.dll` y `librobotcraft_core.dll.a`. Enlaza desde MinGW
con `-lrobotcraft_core` y copia la DLL junto al ejecutable.

> **Nota:** `eframe` usa `winit` y OpenGL. La compilación GNU funciona, pero
> MSVC es la ruta recomendada para distribuir la app en Windows.

## GitHub Actions

El repositorio incluye un workflow de release que compila en `windows-latest`
con MSVC y publica el ZIP portable y el SDK. Para crear una release:

```bash
git tag v0.1.0
git push origin v0.1.0
```

El workflow también se puede ejecutar a mano desde la pestaña **Actions**.
Consulta `.github/workflows/release.yml`.

## Enlace con ESP32

La pestaña **Enlace** usa TCP y funciona igual que en Linux. El ESP32 es el
servidor; configura su IP y el puerto `4210` en la interfaz.

- La primera vez, Windows Firewall puede pedir permiso para que RobotCraft se
  conecte a la red local. Acepta solo para redes privadas.
- Usa una red WiFi de 2,4 GHz. El ESP32 no se conecta a redes de 5 GHz.
- Si el nombre `robotcraft.local` no resuelve, usa la IP que muestra el monitor
  serie del ESP32.
- El protocolo no tiene TLS ni autenticación; no lo expongas a Internet.

La guía del firmware, el protocolo y el simulador están en
[`docs/MICROCONTROLADORES.md`](MICROCONTROLADORES.md).

## Problemas frecuentes

| Síntoma | Causa probable | Solución |
|---------|----------------|----------|
| `link.exe not found` | faltan Build Tools o no estás en Developer PowerShell | instala la carga C++ y abre la terminal correcta |
| `cargo` no se reconoce | `PATH` desactualizado | cierra y abre PowerShell |
| La ventana no abre | OpenGL limitado (VM/escritorio remoto) | actualiza drivers o usa una máquina con GPU |
| `python` no carga la DLL | ruta o arquitectura incorrecta | define `ROBOTCRAFT_LIB` con la ruta absoluta y usa Python de 64 bits |
| El ZIP se bloquea al ejecutar | Mark of the Web | clic derecho → Propiedades → Desbloquear |
| `LNK1104: cannot open robotcraft_core.lib` | no se compiló el núcleo | ejecuta `cargo build --release -p robotcraft-core` |

## Diferencias con Linux

- Linux distribuye una **AppImage**; Windows usa un **ZIP portable**.
- En Windows no hay `xdg-open`; el botón *Abrir carpeta* usa el Explorador.
- Las rutas de exportación por defecto usan `%USERPROFILE%\RobotCraft\exports`.
- El núcleo se distribuye como DLL + import library en lugar de `.so` + `.a`.

El resto de la interfaz, la API y el formato STEP son idénticos.
