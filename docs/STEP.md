# Exportación STEP

RobotCraft genera archivos **STEP AP203** (`CONFIG_CONTROL_DESIGN`) con
geometría de frontera facetada. El objetivo es intercambiar la pose del robot y
sus piezas con programas CAD, no producir un plano de fabricación.

## Qué se exporta

La escena contiene siete piezas:

| Pieza | Contenido |
|-------|-----------|
| `Base` | pedestal y columna de la base |
| `Link_1` … `Link_6` | hub de articulación + barra de eslabón |

La base tiene 2 sólidos; cada eslabón tiene 1, 2 o 3 sólidos según su geometría.
En la pose inicial se exportan **14 sólidos** y **364 caras**.

La geometría ya está transformada a coordenadas del mundo por la cinemática
directa. El archivo de ensamblaje crea un único producto con todos los
`FACETED_BREP` y un `ADVANCED_BREP_SHAPE_REPRESENTATION`; no se genera un árbol
de subproductos con transformaciones relativas. Para editar una pieza por
separado, usa la exportación por piezas.

Sistema de coordenadas:

- origen en el centro de la base, sobre el suelo de la escena;
- **Z** hacia arriba;
- unidades en **milímetros**;
- la base ocupa aproximadamente `z ∈ [−120, 0]`.

## Cómo se genera

Cada sólido se escribe como:

```text
CARTESIAN_POINT → POLY_LOOP → FACE_OUTER_BOUND → FACE
→ CLOSED_SHELL → FACETED_BREP
```

Las caras son polígonos planos convexos. Los cilindros se aproximan con 24
segmentos: un cilindro aporta 24 caras laterales y 2 tapas. La incertidumbre
global declarada es `1.0E-4`.

Antes de escribir el archivo se valida la topología de cada malla:

- todos los vértices son finitos;
- cada cara tiene al menos 3 índices válidos;
- cada arista dirigida aparece una sola vez;
- cada arista tiene su opuesta, lo que implica una superficie cerrada y
  orientable.

Si una malla falla, la exportación devuelve error y no se escribe un STEP
incompleto.

## Desde la interfaz

1. Abre la pestaña **STEP**.
2. Indica la carpeta de salida (por defecto `~/RobotCraft/exports`).
3. Pulsa **Ensamblaje** para un archivo único o **7 piezas** para una carpeta
   con `Base.step` y `Link_1.step` … `Link_6.step`.
4. El registro muestra sólidos, caras y tamaño; el botón **Abrir carpeta** lanza
   el gestor de archivos del sistema.

Los nombres incluyen la fecha UTC:

```text
robotcraft_assembly_20261203_204500.step
piezas_20261203_204500/Base.step
```

## Desde la CLI

```bash
robotcraft --export-step salida/robot.step
robotcraft --export-parts salida/piezas --q 0,45,-90,0,30,0
```

`--q` usa grados. La carpeta se crea si no existe.

## Desde C++ y Python

```cpp
rc_export_step_assembly(&robot, q, "robot.step");
rc_export_step_parts(&robot, q, "piezas");
```

```python
robot.export_step_assembly(q, "robot.step")
robot.export_step_parts(q, "piezas")
```

## Cómo abrirlo

- **FreeCAD**: `Archivo → Abrir`, selecciona el `.step`. Si no ves el modelo,
  pulsa `Ver → Ajustar todo`.
- **SolidWorks / Inventor**: `Abrir` y elige el formato STEP; acepta las
  opciones por defecto de importación.
- **Visores online**: cualquier visor STEP que soporte AP203.

Al hacer zoom verás las caras planas de los cilindros. Es esperado: no hay
superficies NURBS.

## Límites conocidos

- **No es fabricable**: no hay tolerancias dimensionales, GD&T, roscas,
  chaflanes, radios de acuerdo ni documentación de plano.
- **Cilindros facetados**: 24 segmentos producen un contorno poligonal visible.
- **Sin jerarquía de ensamblaje**: el archivo de ensamblaje es un producto único
  con todos los cuerpos en coordenadas del mundo.
- **Sin materiales ni colores**: STEP AP203 no transporta la paleta de la GUI.
- **Sin cinemática**: el STEP es una foto de la pose, no un mecanismo con
  restricciones ni articulaciones.
- **Precisión**: suficiente para revisión visual y docencia; para fabricación
  habría que reconstruir la geometría con operaciones CAD reales.

## Verificación

El proyecto no incluye FreeCAD en CI, pero puedes comprobar la topología del
núcleo con:

```bash
cargo test -p robotcraft-core
```

Los tests cubren mallas cerradas, FK, Jacobiano e IK. Si un CAD rechaza un
archivo, abre una incidencia indicando el programa, su versión y el STEP
generado.
