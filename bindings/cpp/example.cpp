// Ejemplo de uso del núcleo RobotCraft desde C++ mediante la ABI C.
//
// Compilación rápida (desde la raíz del repositorio):
//   cargo build --release -p robotcraft-core
//   g++ -std=c++17 -O2 bindings/cpp/example.cpp \
//       -I crates/core/include -L target/release -lrobotcraft_core \
//       -Wl,-rpath,$PWD/target/release -o /tmp/robotcraft-cpp
//   /tmp/robotcraft-cpp
//
// Exportación STEP opcional:
//   /tmp/robotcraft-cpp salida.step

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "robotcraft_core.h"

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double deg(double value) { return value * kPi / 180.0; }
constexpr double rad2deg(double value) { return value * 180.0 / kPi; }

void check(int code, const char* what) {
    if (code == RC_OK) {
        return;
    }
    std::fprintf(stderr, "%s: %s\n", what, rc_last_error());
    std::exit(1);
}
}  // namespace

int main(int argc, char** argv) {
    RcRobot robot{};
    check(rc_robot_default(&robot), "rc_robot_default");

    // Pose de inicio: J2 = 60°, J3 = -90°, J5 = 30°.
    double q[6] = {deg(0.0), deg(60.0), deg(-90.0), deg(0.0), deg(30.0), deg(0.0)};

    double transform[16] = {};
    check(rc_forward_kinematics(&robot, q, transform), "rc_forward_kinematics");

    std::printf("RobotCraft %s\n", rc_version_string());
    std::printf("TCP: %.3f %.3f %.3f mm\n",
                transform[3], transform[7], transform[11]);

    // Resolver la misma pose con una semilla distinta.
    double seed[6] = {deg(5.0), deg(50.0), deg(-80.0), deg(10.0), deg(20.0), deg(5.0)};
    double solved[6] = {};
    RcIkInfo info{};
    check(rc_inverse_kinematics(&robot, transform, seed, solved, &info),
          "rc_inverse_kinematics");

    std::printf("IK: convergió=%d iteraciones=%d error=%.6f mm (%.0f µs)\n",
                info.converged, info.iterations, info.pos_error, info.elapsed_us);
    std::printf("q  = [");
    for (int i = 0; i < 6; ++i) {
        std::printf("%s%7.2f°", i == 0 ? "" : ", ", rad2deg(solved[i]));
    }
    std::printf("]\n");

    if (argc > 1) {
        check(rc_export_step_assembly(&robot, solved, argv[1]),
              "rc_export_step_assembly");
        std::printf("STEP guardado en %s\n", argv[1]);
    }

    return 0;
}
