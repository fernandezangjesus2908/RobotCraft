"""RobotCraft Core para Python.

Envoltorio fino sobre la ABI C de RobotCraft. No depende de NumPy ni de
PyO3: usa ``ctypes`` de la biblioteca estándar.

La biblioteca compartida se busca en este orden:

1. La variable de entorno ``ROBOTCRAFT_LIB`` (ruta al .so/.dylib/.dll).
2. Junto al paquete (``sdk/lib`` en el SDK distribuido).
3. ``target/release`` y ``target/debug`` del repositorio.
4. La ruta del sistema (``ctypes.util.find_library``).

Ejemplo::

    from robotcraft import Robot
    import math

    robot = Robot.default()
    q = [0.0, math.radians(60), math.radians(-90), 0.0, math.radians(30), 0.0]
    pose = robot.fk(q)
    solved, info = robot.ik(pose, seed=[0.0] * 6)
"""

from __future__ import annotations

import ctypes
import ctypes.util
import math
import os
from dataclasses import dataclass
from pathlib import Path

__all__ = [
    "Robot",
    "IkInfo",
    "RobotCraftError",
    "N",
    "version",
    "version_string",
    "last_error",
    "library_path",
]

N = 6
RC_OK = 0

_LIB_NAMES = (
    "librobotcraft_core.so",
    "librobotcraft_core.dylib",
    "robotcraft_core.dll",
)


class RobotCraftError(RuntimeError):
    """Error devuelto por el núcleo de RobotCraft."""

    def __init__(self, message: str, code: int | None = None) -> None:
        super().__init__(message)
        self.code = code


class RcRobot(ctypes.Structure):
    _fields_ = [
        ("d", ctypes.c_double * N),
        ("a", ctypes.c_double * N),
        ("alpha", ctypes.c_double * N),
        ("theta_offset", ctypes.c_double * N),
        ("q_min", ctypes.c_double * N),
        ("q_max", ctypes.c_double * N),
    ]


class RcIkInfo(ctypes.Structure):
    _fields_ = [
        ("converged", ctypes.c_int32),
        ("iterations", ctypes.c_int32),
        ("pos_error", ctypes.c_double),
        ("ori_error", ctypes.c_double),
        ("error_norm", ctypes.c_double),
        ("elapsed_us", ctypes.c_double),
    ]


def _candidate_paths() -> list[Path]:
    candidates: list[Path] = []
    env = os.environ.get("ROBOTCRAFT_LIB")
    if env:
        candidates.append(Path(env).expanduser())

    here = Path(__file__).resolve().parent
    for directory in (
        here,
        here / "lib",
        here.parent / "lib",
        here.parent.parent / "lib",
        here.parent.parent.parent / "target" / "release",
        here.parent.parent.parent / "target" / "debug",
        Path.cwd(),
        Path.cwd() / "target" / "release",
        Path.cwd() / "target" / "debug",
    ):
        for name in _LIB_NAMES:
            candidates.append(directory / name)
    return candidates


def _load_library() -> tuple[ctypes.CDLL, Path | None]:
    for candidate in _candidate_paths():
        if candidate.is_file():
            return ctypes.CDLL(str(candidate)), candidate

    found = ctypes.util.find_library("robotcraft_core")
    if found:
        return ctypes.CDLL(found), Path(found)

    searched = "\n".join(f"  · {path}" for path in _candidate_paths()[:8])
    raise RobotCraftError(
        "No se encontró la biblioteca de RobotCraft.\n"
        "Compila con `cargo build --release -p robotcraft-core` o define\n"
        "ROBOTCRAFT_LIB=/ruta/a/librobotcraft_core.so.\n"
        f"Rutas comprobadas:\n{searched}"
    )


_LIB, _LIB_PATH = _load_library()

_LIB.rc_version.restype = ctypes.c_uint32
_LIB.rc_version.argtypes = []
_LIB.rc_version_string.restype = ctypes.c_char_p
_LIB.rc_version_string.argtypes = []
_LIB.rc_last_error.restype = ctypes.c_char_p
_LIB.rc_last_error.argtypes = []
_LIB.rc_robot_default.restype = ctypes.c_int32
_LIB.rc_robot_default.argtypes = [ctypes.POINTER(RcRobot)]
_LIB.rc_forward_kinematics.restype = ctypes.c_int32
_LIB.rc_forward_kinematics.argtypes = [
    ctypes.POINTER(RcRobot),
    ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(ctypes.c_double),
]
_LIB.rc_inverse_kinematics.restype = ctypes.c_int32
_LIB.rc_inverse_kinematics.argtypes = [
    ctypes.POINTER(RcRobot),
    ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(RcIkInfo),
]
_LIB.rc_export_step_assembly.restype = ctypes.c_int32
_LIB.rc_export_step_assembly.argtypes = [
    ctypes.POINTER(RcRobot),
    ctypes.POINTER(ctypes.c_double),
    ctypes.c_char_p,
]
_LIB.rc_export_step_parts.restype = ctypes.c_int32
_LIB.rc_export_step_parts.argtypes = [
    ctypes.POINTER(RcRobot),
    ctypes.POINTER(ctypes.c_double),
    ctypes.c_char_p,
]


def last_error() -> str:
    """Último mensaje de error del hilo actual."""
    value = _LIB.rc_last_error()
    return value.decode("utf-8", "replace") if value else ""


def version() -> str:
    """Versión legible del núcleo, p. ej. ``0.1.0``."""
    value = _LIB.rc_version_string()
    return value.decode("utf-8", "replace") if value else "desconocida"


def version_number() -> int:
    """Versión empaquetada: ``0xMMmmpp``."""
    return int(_LIB.rc_version())


def library_path() -> str:
    """Ruta de la biblioteca compartida cargada."""
    return str(_LIB_PATH) if _LIB_PATH else "?"


def _check(code: int, what: str) -> None:
    if code == RC_OK:
        return
    message = last_error() or f"código de error {code}"
    raise RobotCraftError(f"{what}: {message}", code)


def _as_q(q) -> tuple[ctypes.c_double * N, list[float]]:
    values = [float(value) for value in q]
    if len(values) != N:
        raise ValueError(f"se esperaban {N} ángulos articulares, llegaron {len(values)}")
    if not all(math.isfinite(value) for value in values):
        raise ValueError("los ángulos deben ser finitos")
    return (ctypes.c_double * N)(*values), values


def _as_matrix(target) -> tuple[ctypes.c_double * 16, list[list[float]]]:
    if hasattr(target, "tolist"):
        target = target.tolist()
    if target and isinstance(target[0], (list, tuple)):
        flat = [float(target[row][col]) for row in range(4) for col in range(4)]
        matrix = [[float(target[row][col]) for col in range(4)] for row in range(4)]
    else:
        flat = [float(value) for value in target]
        if len(flat) != 16:
            raise ValueError("la matriz debe tener 16 valores (4×4, fila mayor)")
        matrix = [flat[row * 4 : row * 4 + 4] for row in range(4)]
    return (ctypes.c_double * 16)(*flat), matrix


@dataclass(frozen=True)
class IkInfo:
    """Resultado numérico de una resolución de cinemática inversa."""

    converged: bool
    iterations: int
    pos_error: float
    ori_error: float
    error_norm: float
    elapsed_us: float

    @classmethod
    def _from_c(cls, raw: RcIkInfo) -> "IkInfo":
        return cls(
            converged=bool(raw.converged),
            iterations=int(raw.iterations),
            pos_error=float(raw.pos_error),
            ori_error=float(raw.ori_error),
            error_norm=float(raw.error_norm),
            elapsed_us=float(raw.elapsed_us),
        )


class Robot:
    """Robot 6R con parámetros DH clásicos.

    Longitudes en milímetros y ángulos en radianes, igual que la ABI C.
    """

    def __init__(self, raw: RcRobot | None = None) -> None:
        self._raw = raw if raw is not None else RcRobot()

    @classmethod
    def default(cls) -> "Robot":
        """Carga el robot didáctico incluido en RobotCraft."""
        raw = RcRobot()
        _check(_LIB.rc_robot_default(ctypes.byref(raw)), "rc_robot_default")
        return cls(raw)

    # --- parámetros DH -------------------------------------------------
    @property
    def d(self) -> list[float]:
        return list(self._raw.d)

    @d.setter
    def d(self, values) -> None:
        self._raw.d[:] = [float(value) for value in values]

    @property
    def a(self) -> list[float]:
        return list(self._raw.a)

    @a.setter
    def a(self, values) -> None:
        self._raw.a[:] = [float(value) for value in values]

    @property
    def alpha(self) -> list[float]:
        return list(self._raw.alpha)

    @alpha.setter
    def alpha(self, values) -> None:
        self._raw.alpha[:] = [float(value) for value in values]

    @property
    def theta_offset(self) -> list[float]:
        return list(self._raw.theta_offset)

    @theta_offset.setter
    def theta_offset(self, values) -> None:
        self._raw.theta_offset[:] = [float(value) for value in values]

    @property
    def q_min(self) -> list[float]:
        return list(self._raw.q_min)

    @q_min.setter
    def q_min(self, values) -> None:
        self._raw.q_min[:] = [float(value) for value in values]

    @property
    def q_max(self) -> list[float]:
        return list(self._raw.q_max)

    @q_max.setter
    def q_max(self, values) -> None:
        self._raw.q_max[:] = [float(value) for value in values]

    def set_dh(
        self,
        d=None,
        a=None,
        alpha=None,
        theta_offset=None,
        q_min=None,
        q_max=None,
    ) -> None:
        """Actualiza los parámetros DH y los límites articulares."""
        if d is not None:
            self.d = d
        if a is not None:
            self.a = a
        if alpha is not None:
            self.alpha = alpha
        if theta_offset is not None:
            self.theta_offset = theta_offset
        if q_min is not None:
            self.q_min = q_min
        if q_max is not None:
            self.q_max = q_max

    def clamp_q(self, q) -> list[float]:
        """Recorta los ángulos a los límites articulares."""
        q, values = _as_q(q)
        return [
            min(max(value, low), high)
            for value, low, high in zip(values, self.q_min, self.q_max)
        ]

    # --- cinemática ----------------------------------------------------
    def fk(self, q) -> list[list[float]]:
        """Cinemática directa. Devuelve una matriz 4×4 (listas anidadas)."""
        c_q, _ = _as_q(q)
        out = (ctypes.c_double * 16)()
        _check(
            _LIB.rc_forward_kinematics(ctypes.byref(self._raw), c_q, out),
            "rc_forward_kinematics",
        )
        return [[out[row * 4 + col] for col in range(4)] for row in range(4)]

    def ik(self, target, seed) -> tuple[list[float], IkInfo]:
        """Cinemática inversa DLS. Devuelve ``(q, info)``."""
        c_target, _ = _as_matrix(target)
        c_seed, _ = _as_q(seed)
        out_q = (ctypes.c_double * N)()
        raw_info = RcIkInfo()
        _check(
            _LIB.rc_inverse_kinematics(
                ctypes.byref(self._raw),
                c_target,
                c_seed,
                out_q,
                ctypes.byref(raw_info),
            ),
            "rc_inverse_kinematics",
        )
        return list(out_q), IkInfo._from_c(raw_info)

    # --- exportación ---------------------------------------------------
    def export_step_assembly(self, q, path) -> str:
        """Exporta todo el robot a un único archivo STEP AP203."""
        c_q, _ = _as_q(q)
        target = str(Path(path).expanduser())
        _check(
            _LIB.rc_export_step_assembly(
                ctypes.byref(self._raw), c_q, target.encode("utf-8")
            ),
            "rc_export_step_assembly",
        )
        return target

    def export_step_parts(self, q, directory) -> str:
        """Exporta Base y Link_1..Link_6 a ``directory``."""
        c_q, _ = _as_q(q)
        target = str(Path(directory).expanduser())
        _check(
            _LIB.rc_export_step_parts(
                ctypes.byref(self._raw), c_q, target.encode("utf-8")
            ),
            "rc_export_step_parts",
        )
        return target

    # --- utilidades ----------------------------------------------------
    def q_degrees(self, q) -> list[float]:
        """Convierte radianes a grados (comodidad para GUI/scripts)."""
        return [math.degrees(value) for value in q]

    def q_radians(self, degrees) -> list[float]:
        """Convierte grados a radianes."""
        return [math.radians(value) for value in degrees]

    def __repr__(self) -> str:
        return (
            "Robot.default("
            f"a={[round(value, 2) for value in self.a]}, "
            f"d={[round(value, 2) for value in self.d]})"
        )
