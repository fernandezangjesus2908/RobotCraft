/*
 * RobotCraft Core — ABI C
 * -----------------------
 * Robot 6R con cinemática directa/inversa y exportación STEP AP203.
 *
 * Compilación:
 *   cargo build --release -p robotcraft-core
 *   Linux:   target/release/librobotcraft_core.so  (y .a)
 *   Windows: target/release/robotcraft_core.dll
 *
 * Unidades:
 *   longitudes (d, a) ....... milímetros
 *   ángulos (alpha, theta,
 *            q, q_min, q_max) radianes
 *
 * Las matrices 4x4 se pasan en orden row-major (16 doubles).
 * Las funciones devuelven 0 en éxito o un código negativo. Usa
 * rc_last_error() para obtener el mensaje del último error del hilo.
 */

#ifndef ROBOTCRAFT_CORE_H
#define ROBOTCRAFT_CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RC_OK 0
#define RC_ERR_NULL -1
#define RC_ERR_INVALID -2
#define RC_ERR_EXPORT -3
#define RC_ERR_INTERNAL -4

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

/* Versión empaquetada: 0xMMmmpp (major, minor, patch). */
uint32_t rc_version(void);

/* Versión legible, estática. */
const char *rc_version_string(void);

/* Último error del hilo actual. Válido hasta la siguiente llamada. */
const char *rc_last_error(void);

/* Carga el robot didáctico por defecto. */
int rc_robot_default(RcRobot *out);

/* Cinemática directa. out_t_row_major = 16 doubles. */
int rc_forward_kinematics(const RcRobot *robot,
                          const double q[6],
                          double out_t_row_major[16]);

/* Cinemática inversa DLS. out_info puede ser NULL. */
int rc_inverse_kinematics(const RcRobot *robot,
                          const double target_t_row_major[16],
                          const double seed[6],
                          double out_q[6],
                          RcIkInfo *out_info);

/* Exporta todo el robot en un único STEP. */
int rc_export_step_assembly(const RcRobot *robot,
                            const double q[6],
                            const char *path_utf8);

/* Exporta cada pieza a <directorio>/<pieza>.step. */
int rc_export_step_parts(const RcRobot *robot,
                         const double q[6],
                         const char *directory_utf8);

#ifdef __cplusplus
}
#endif

#endif /* ROBOTCRAFT_CORE_H */
