# ABI C de RobotCraft

La cabecera está en [`crates/core/include/robotcraft_core.h`](../crates/core/include/robotcraft_core.h).
Todas las funciones usan enlace C, enteros de error y memoria gestionada por el
llamador. No hay callbacks ni estado global mutable (salvo el último error, que
es local a cada hilo).

## Unidades y convenciones

- Longitudes: **milímetros**.
- Ángulos: **radianes**.
- Matrices 4×4: 16 `double` en orden **fila mayor** (row-major).
- La matriz debe ser homogénea: última fila `[0, 0, 0, 1]`.
- La submatriz de rotación debe ser ortonormal (tolerancia `1e-3`).
- El robot usa Denavit–Hartenberg clásico.
- `theta_offset` se suma a `q` antes de calcular la transformación.

## Estructuras

```c
typedef struct RcRobot {
    double d[6];
    double a[6];
    double alpha[6];
    double theta_offset[6];
    double q_min[6];
    double q_max[6];
} RcRobot;

typedef struct RcIkInfo {
    int32_t converged;    /* 1 = sí, 0 = no */
    int32_t iterations;
    double pos_error;     /* mm */
    double ori_error;     /* rad */
    double error_norm;    /* error ponderado, mm */
    double elapsed_us;    /* microsegundos */
} RcIkInfo;
```

`RcRobot` se puede obtener con `rc_robot_default()` y modificar antes de
llamar a las demás funciones. El núcleo valida que `q_min < q_max` y que todos
los valores sean finitos.

## Códigos de error

| Código | Valor | Significado |
|--------|------:|-------------|
| `RC_OK` | 0 | operación correcta |
| `RC_ERR_NULL` | −1 | puntero nulo |
| `RC_ERR_INVALID` | −2 | parámetros o matriz inválidos |
| `RC_ERR_EXPORT` | −3 | error de escritura o malla inválida |
| `RC_ERR_INTERNAL` | −4 | pánico contenido en Rust |

`rc_last_error()` devuelve el mensaje del último error **del hilo actual**. El
puntero es válido hasta la siguiente llamada al núcleo en ese hilo; cópialo si
lo necesitas después. En éxito el mensaje se limpia.

## Funciones

### `uint32_t rc_version(void)`

Versión empaquetada `0xMMmmpp`. Para 0.1.0 devuelve `0x00010000`.

### `const char *rc_version_string(void)`

Cadena estática, por ejemplo `"0.1.0"`.

### `const char *rc_last_error(void)`

Último error del hilo; cadena vacía si no hubo error.

### `int rc_robot_default(RcRobot *out)`

Carga el robot didáctico: tabla DH, límites de ±170° y offsets a cero.

### `int rc_forward_kinematics(const RcRobot *robot, const double q[6], double out_t[16])`

Calcula la pose del efector y escribe 16 doubles en `out_t`, fila mayor. No
recorta `q` a los límites; el llamador es responsable de hacerlo si lo necesita.

### `int rc_inverse_kinematics(const RcRobot *robot, const double target_t[16], const double seed[6], double out_q[6], RcIkInfo *out_info)`

Resuelve la IK con DLS. `out_info` puede ser `NULL` si solo interesan los
ángulos. La semilla se recorta a los límites articulares. La función devuelve
`RC_OK` aunque el solver no converja: comprueba `out_info->converged` y los
errores.

### `int rc_export_step_assembly(const RcRobot *robot, const double q[6], const char *path_utf8)`

Escribe un único STEP con todas las piezas. Crea las carpetas intermedias. La
ruta debe ser UTF-8 válido y no vacía.

### `int rc_export_step_parts(const RcRobot *robot, const double q[6], const char *directory_utf8)`

Crea `directory` y escribe `Base.step`, `Link_1.step` … `Link_6.step`.

## Propiedad y seguridad

- Ninguna función reserva memoria que deba liberar el llamador.
- Los punteros de entrada solo se leen durante la llamada.
- `RcIkInfo` y las matrices de salida son del llamador.
- Todas las funciones capturan pánicos de Rust; un fallo interno se convierte
  en `RC_ERR_INTERNAL`.
- El mismo `RcRobot` se puede compartir entre hilos para lecturas concurrentes.
- `rc_last_error()` es thread-local.

## Ejemplo C++

```cpp
#include "robotcraft_core.h"
#include <cstdio>

int main() {
    RcRobot robot{};
    if (rc_robot_default(&robot) != RC_OK) {
        std::fprintf(stderr, "%s\n", rc_last_error());
        return 1;
    }

    double q[6] = {0.0, 1.0471975512, -1.5707963268, 0.0, 0.5235987756, 0.0};
    double t[16];
    if (rc_forward_kinematics(&robot, q, t) != RC_OK) {
        std::fprintf(stderr, "%s\n", rc_last_error());
        return 1;
    }

    std::printf("TCP: %.3f %.3f %.3f mm\n", t[3], t[7], t[11]);
    return 0;
}
```

Compilación (Linux):

```bash
cargo build --release -p robotcraft-core
g++ -std=c++17 -O2 mi_programa.cpp \
    -I crates/core/include -L target/release -lrobotcraft_core \
    "-Wl,-rpath,$PWD/target/release" -o mi_programa
```

En Windows con MSVC, enlaza la biblioteca de importación generada junto al DLL
(`robotcraft_core.dll` + `robotcraft_core.dll.lib`) o usa la biblioteca estática
`robotcraft_core.lib`.

## Ejemplo Python

```python
from robotcraft import Robot

robot = Robot.default()
pose = robot.fk([0.0] * 6)
q, info = robot.ik(pose, seed=[0.0] * 6)
print(info.converged, info.pos_error)
```

El módulo `bindings/python/robotcraft` envuelve estas mismas funciones con
`ctypes`. Consulta [bindings/python/robotcraft/__init__.py](../bindings/python/robotcraft/__init__.py)
para ver la conversión de estructuras y la búsqueda de la biblioteca.
