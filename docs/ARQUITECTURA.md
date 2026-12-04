# Arquitectura

RobotCraft se organiza como un workspace de Cargo con un núcleo sin interfaz y
una aplicación de escritorio. El núcleo se puede enlazar desde Rust, C++ o
Python; la GUI es solo un consumidor más de esa API.

```text
robotcraft/
├── crates/core/        robotcraft-core
│   ├── src/robot.rs        modelo 6R y operaciones de alto nivel
│   ├── src/kinematics.rs   FK, Jacobiano e IK DLS
│   ├── src/geometry.rs     mallas facetadas de base y eslabones
│   ├── src/step.rs         escritor STEP AP203
│   ├── src/ffi.rs          ABI C para otros lenguajes
│   └── include/            robotcraft_core.h
├── crates/app/         robotcraft-app
│   ├── src/main.rs         CLI + arranque de la GUI
│   ├── src/app.rs          composición de la interfaz
│   ├── src/link.rs         cliente TCP del enlace ESP32
│   ├── src/theme.rs        paleta y estilos tipo Craft
│   └── src/viewport.rs     visor 3D por software
├── bindings/cpp/       ejemplo de C++ y CMake
├── bindings/python/    envoltorio ctypes
├── firmware/esp32/     firmware de ejemplo del servidor TCP
├── packaging/          AppImage y recursos de Windows
├── scripts/            build-appimage.sh, package-sdk.sh, simulador
└── docs/               esta documentación
```

## Modelo del robot

El robot es una cadena cinemática de 6 articulaciones rotacionales descrita con
Denavit–Hartenberg clásico:

```text
A_i(θ_i) = RotZ(θ_i) · TransZ(d_i) · TransX(a_i) · RotX(α_i)
θ_i = q_i + θ_offset_i
```

Cada fila de la tabla DH tiene `theta_offset`, `d`, `a` y `alpha`. Las
longitudes están en milímetros y los ángulos en radianes. Además de la tabla, el
robot guarda `q_min[6]` y `q_max[6]`.

La pose por defecto busca una silueta legible:

| Junta | q inicial |
|-------|-----------|
| J1 | 0° |
| J2 | 45° |
| J3 | −120° |
| J4 | 0° |
| J5 | 45° |
| J6 | 0° |

## Cinemática directa

`forward()` recorre la cadena:

```text
T_0 = I
T_{i+1} = T_i · A_i
TCP = T_6
```

Se guardan las siete matrices (`frames[0]` base, `frames[6]` efector) porque el
Jacobiano y la geometría necesitan el origen y el eje de cada articulación.

## Jacobiano geométrico

Para cada articulación `i`:

```text
z_i = R_i · [0, 0, 1]^T
p_i = T_i · [0, 0, 0]^T
J_v,i = z_i × (p_TCP − p_i)
J_ω,i = z_i
```

El resultado es una matriz 6×6: tres filas de velocidad lineal (mm/rad) y tres
de velocidad angular (rad/rad). El Jacobiano se muestra en la pestaña
correspondiente y se copia con formato de texto.

## Cinemática inversa

Se usa **mínimos cuadrados amortiguados (DLS)** en lugar de una solución
analítica para que el robot siga siendo editable: al cambiar la tabla DH, la IK
sigue funcionando sin derivar una nueva fórmula cerrada.

Por cada iteración:

1. Se calcula la pose actual y el error:
   - posición: `p_obj − p_actual` (mm);
   - orientación: vector de rotación del error relativo (rad).
2. Se pondera la orientación (`ori_weight = 250`) para que tenga un peso
   comparable a la posición en milímetros.
3. Se resuelve `(J Jᵀ + λ²I) y = e` con `λ = 20` y luego `Δq = Jᵀ y`.
4. Se limita el paso a `0.55` rad y se aplica una búsqueda de línea con hasta 7
   reducciones a la mitad. El paso se acepta solo si reduce el error.
5. Se recortan las articulaciones a sus límites.
6. Se repite hasta converger o llegar a 48 iteraciones.

Criterio de convergencia: error de posición ≤ `0.05 mm` y error de orientación
≤ `0.001 rad`. La traza guarda hasta 64 valores de la norma del error para
dibujar la curva de convergencia.

La semilla es la configuración actual del robot. Por eso, en la GUI, mover el
objetivo mientras el robot está en una pose cercana produce soluciones estables;
si el objetivo cambia mucho, el solver puede caer en otra rama.

Parámetros de `IkOptions`:

| Campo | Valor por defecto | Significado |
|-------|------------------:|-------------|
| `max_iters` | 48 | iteraciones máximas |
| `pos_tol` | 0.05 mm | tolerancia de posición |
| `ori_tol` | 0.001 rad | tolerancia de orientación |
| `damping` | 20.0 | amortiguación DLS |
| `max_step` | 0.55 rad | norma máxima de Δq |
| `ori_weight` | 250.0 | peso de la orientación |

## Geometría y visor

`build_parts()` genera la base y seis eslabones a partir de las matrices de la
FK. Cada eslabón combina:

- un cilindro de articulación (hub) en el origen de la junta;
- una barra cilíndrica entre el origen y el siguiente frame;
- en el último eslabón, un pequeño flange de herramienta.

Los cilindros tienen 24 segmentos, tapas poligonales y caras orientadas hacia
fuera. Cada malla se puede validar como cerrada (`validate_closed()`): cada
arista dirigida aparece exactamente una vez y tiene su opuesta, lo que también
garantiza una orientación consistente.

El visor no usa GPU ni un motor 3D:

1. Proyecta los vértices con una cámara en perspectiva (FOV 0.72 rad).
2. Descarta caras traseras comparando la normal con el vector cámara.
3. Ordena las caras por profundidad (pintor).
4. Pinta un único `egui::Mesh` triangulado con color plano sombreado.

Se usa un mesh triangulado en vez de `Shape::convex_polygon` para evitar
artefactos de antialiasing en caras casi de canto y para reducir el número de
primitivas. La ventana pide 4× MSAA para suavizar siluetas.

La rejilla, los ejes del mundo, el marco del TCP, el objetivo y la sombra del
suelo se dibujan con primitivas 2D de `egui`. No hay dependencia de `wgpu` en el
núcleo.

## Exportador STEP

`step.rs` escribe un archivo de texto ISO 10303-21 con:

- contexto de aplicación `config_control_design` (AP203);
- unidades en milímetros;
- un `FACETED_BREP` por cada sólido;
- un ensamblaje con transformaciones de identidad (la geometría ya está en
  coordenadas del mundo) y productos separados por pieza;
- nombres seguros y metadatos de producto.

Antes de escribir, recorre todas las mallas y llama a `validate_closed()`. Si
alguna no es cerrada, devuelve un error y no genera un STEP parcial.

La exportación por piezas crea una carpeta con `Base.step`, `Link_1.step` …
`Link_6.step`. La exportación de ensamblaje crea un solo archivo con las siete
piezas.

## ABI C

`ffi.rs` expone una superficie mínima y estable:

- `RcRobot`: tabla DH y límites.
- `RcIkInfo`: resultado resumido de IK.
- Funciones `rc_*` con enteros de error y `rc_last_error()` por hilo.
- `catch_unwind` en todas las funciones para que un pánico no cruce la frontera
  C.
- Validación de punteros, NaN, matrices homogéneas y rotaciones ortonormales.

El header `robotcraft_core.h` documenta unidades y orden de memoria. La
biblioteca se compila como `rlib`, `cdylib` y `staticlib`.

## Rendimiento y memoria

- Matrices de tamaño fijo (`Matrix4<f64>`, `SMatrix<f64, 6, 6>`): no hay
  asignaciones dinámicas en FK/IK.
- La traza del solver es un array de 64 `f64`.
- La geometría se reconstruye solo cuando cambia la pose.
- El perfil `release` usa `opt-level = "z"`, LTO thin, un codegen unit y strip
  de símbolos para reducir el tamaño del binario y la AppImage.
- La GUI mide RSS con `memory-stats` y lo muestra en la barra de estado.

## Flujo de la GUI

```text
slider / objetivo
        │
        ▼
   marca dirty
        │
        ▼
    recompute()
        ├── clamp de articulaciones
        ├── IK (si el modo es inversa)
        ├── FK
        ├── Jacobiano
        └── build_parts()
        │
        ▼
   repintado del visor y de los paneles
```

El repintado se solicita cada 500 ms para actualizar tiempos y memoria, y de
inmediato cuando cambia un control. Los cálculos son síncronos y suficientemente
rápidos para no necesitar hilos de trabajo.

## Enlace con ESP32

El módulo `crates/app/src/link.rs` implementa un cliente TCP sin dependencias
externas. El ESP32 es el servidor y la app se conecta a `host:4210`.

```text
hilo de enlace          hilo lector
─────────────────       ─────────────────
comandos de la GUI ──▶  Q / STOP  ──▶ socket
eventos a la GUI   ◀──  HELLO / STATE / ACK / ERR
```

- La GUI no bloquea: la conexión, la escritura y la lectura viven en hilos
  propios.
- La comunicación usa un `mpsc` en cada dirección y un `AtomicBool` para el
  cierre ordenado.
- `STATE` se interpreta como seis ángulos en grados. Si el usuario activa
  «Seguir telemetría», la app actualiza `q`, pasa a modo Directa y recalcula
  FK, Jacobiano y mallas.
- El envío automático está limitado a 10 Hz y solo manda la pose cuando cambia.
- El protocolo es texto UTF-8 con una orden por línea; no hay binario, TLS ni
  autenticación. La guía completa está en
  [MICROCONTROLADORES.md](MICROCONTROLADORES.md).
