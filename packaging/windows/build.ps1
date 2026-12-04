# Construye los artefactos de Windows: aplicación portable y SDK.
#
# Uso (PowerShell, desde cualquier carpeta):
#   powershell -ExecutionPolicy Bypass -File packaging\windows\build.ps1
#
# Genera:
#   dist\RobotCraft-<versión>-windows-x86_64.zip
#   dist\robotcraft-sdk-x86_64-pc-windows-msvc.zip

param(
    [string]$Version = "",
    [switch]$SkipBuild
)

$ErrorActionPreference = "Stop"

$Root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$Dist = Join-Path $Root "dist"

if (-not $Version) {
    $line = Select-String -Path (Join-Path $Root "Cargo.toml") -Pattern '^version = "(.*)"' |
        Select-Object -First 1
    if (-not $line) { throw "No se pudo leer la versión de Cargo.toml" }
    $Version = $line.Matches[0].Groups[1].Value
}

Write-Host "RobotCraft $Version · Windows x86_64" -ForegroundColor Cyan

if (-not $SkipBuild) {
    cargo build --release -p robotcraft-app --manifest-path (Join-Path $Root "Cargo.toml")
    cargo build --release -p robotcraft-core --manifest-path (Join-Path $Root "Cargo.toml")
}

$Release = Join-Path $Root "target\release"
$AppName = "RobotCraft-$Version-windows-x86_64"
$AppDir = Join-Path $Dist $AppName
$SdkName = "robotcraft-sdk-x86_64-pc-windows-msvc"
$SdkDir = Join-Path $Dist $SdkName

Remove-Item -Recurse -Force $AppDir -ErrorAction SilentlyContinue
Remove-Item -Recurse -Force $SdkDir -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force -Path $AppDir, $SdkDir | Out-Null

# Aplicación portable.
Copy-Item (Join-Path $Release "robotcraft.exe") $AppDir
Copy-Item (Join-Path $Root "LICENSE") $AppDir
Copy-Item (Join-Path $Root "README.md") $AppDir
Copy-Item (Join-Path $Root "docs") $AppDir -Recurse

# SDK de C++ y Python.
$SdkLib = Join-Path $SdkDir "lib"
$SdkPython = Join-Path $SdkDir "python\robotcraft"
$SdkCpp = Join-Path $SdkDir "cpp"
New-Item -ItemType Directory -Force -Path $SdkLib, $SdkPython, $SdkCpp | Out-Null

$libArtifacts = @(
    "robotcraft_core.dll",
    "robotcraft_core.dll.lib",
    "robotcraft_core.lib",
    "robotcraft_core.pdb"
)
foreach ($artifact in $libArtifacts) {
    $path = Join-Path $Release $artifact
    if (Test-Path $path) {
        Copy-Item $path $SdkLib
    }
}
Copy-Item (Join-Path $Root "crates\core\include\robotcraft_core.h") (Join-Path $SdkDir "include")
Copy-Item (Join-Path $Root "bindings\cpp\example.cpp") $SdkCpp
Copy-Item (Join-Path $Root "bindings\cpp\CMakeLists.txt") $SdkCpp
Copy-Item (Join-Path $Root "bindings\python\robotcraft\__init__.py") $SdkPython
$SdkExamples = Join-Path $SdkDir "python\examples"
New-Item -ItemType Directory -Force -Path $SdkExamples | Out-Null
Copy-Item (Join-Path $Root "bindings\python\examples\demo.py") $SdkExamples
Copy-Item (Join-Path $Root "LICENSE") $SdkDir

@'
# SDK de RobotCraft para Windows

- `lib\robotcraft_core.dll`: biblioteca en tiempo de ejecución.
- `lib\robotcraft_core.dll.lib`: biblioteca de importación para MSVC.
- `lib\robotcraft_core.lib`: biblioteca estática (si se generó).
- `include\robotcraft_core.h`: ABI C.
- `cpp\`: ejemplo y CMake.
- `python\robotcraft\`: módulo de Python.

Copia `robotcraft_core.dll` junto a tu `.exe` o al directorio del módulo de
Python. En Python también puedes definir `ROBOTCRAFT_LIB` con la ruta completa.
'@ | Set-Content (Join-Path $SdkDir "README.md") -Encoding UTF8

# Comprimir.
$appZip = Join-Path $Dist "$AppName.zip"
$sdkZip = Join-Path $Dist "$SdkName.zip"
Remove-Item -Force $appZip, $sdkZip -ErrorAction SilentlyContinue
Compress-Archive -Path (Join-Path $AppDir "*") -DestinationPath $appZip
Compress-Archive -Path (Join-Path $SdkDir "*") -DestinationPath $sdkZip

Write-Host "Aplicación: $appZip" -ForegroundColor Green
Write-Host "SDK:        $sdkZip" -ForegroundColor Green
