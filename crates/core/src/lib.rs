//! RobotCraft Core: cinemática de un robot 6R, Jacobiano geométrico,
//! cinemática inversa numérica y exportación STEP facetada.
//!
//! El crate se compila como `rlib`, `cdylib` y `staticlib` para poder usarse
//! desde Rust, C++, Python y otros lenguajes con ABI C.

pub mod ffi;
pub mod geometry;
pub mod kinematics;
pub mod robot;
pub mod step;

pub use ffi::{
    rc_export_step_assembly, rc_export_step_parts, rc_forward_kinematics, rc_inverse_kinematics,
    rc_last_error, rc_robot_default, rc_version, rc_version_string, RcIkInfo, RcRobot,
};
pub use geometry::{Mesh, Part, GROUND_Z};
pub use kinematics::{
    forward, geometric_jacobian, matrix_from_rpy, matrix_to_rpy, rpy_to_matrix, solve_ik, FkResult,
    IkOptions, IkResult, Mat3, Mat4, Mat6, Vec6,
};
pub use robot::{DhRow, Robot, N};
pub use step::{write_assembly, write_parts, StepReport};
