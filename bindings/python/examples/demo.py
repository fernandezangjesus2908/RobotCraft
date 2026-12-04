#!/usr/bin/env python3
"""Ejemplo de RobotCraft desde Python (FK, IK y exportación STEP)."""

from __future__ import annotations

import math
import sys
from pathlib import Path

from robotcraft import Robot, library_path, version


def main() -> int:
    robot = Robot.default()
    print(f"RobotCraft {version()} · biblioteca: {library_path()}")

    # Pose de inicio (grados): J2 = 60°, J3 = -90°, J5 = 30°.
    q = [0.0, 60.0, -90.0, 0.0, 30.0, 0.0]
    q = [math.radians(value) for value in q]

    pose = robot.fk(q)
    print("TCP:", tuple(round(pose[row][3], 3) for row in range(3)), "mm")

    seed = [math.radians(value) for value in (5.0, 50.0, -80.0, 10.0, 20.0, 5.0)]
    solved, info = robot.ik(pose, seed)
    print(
        "IK:",
        f"convergió={info.converged}",
        f"iteraciones={info.iterations}",
        f"error={info.pos_error:.6f} mm",
        f"tiempo={info.elapsed_us:.0f} µs",
    )
    print("q:", [round(math.degrees(value), 2) for value in solved])

    if len(sys.argv) > 1:
        output = Path(sys.argv[1])
        if output.suffix.lower() == ".step":
            robot.export_step_assembly(solved, output)
        else:
            robot.export_step_parts(solved, output)
        print("Exportado en", output)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
