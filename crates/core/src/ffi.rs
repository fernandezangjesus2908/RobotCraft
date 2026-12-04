//! ABI C estable para reutilizar el núcleo desde C++, Python u otros lenguajes.

// La ABI recibe punteros crudos por diseño. Cada función valida los punteros
// (nulos, alineación y contenido) antes de leerlos y captura los pánicos, así
// que el contrato seguro vive en el header y no en el tipo `unsafe` de Rust.
#![allow(clippy::not_unsafe_ptr_arg_deref)]

use std::cell::RefCell;
use std::ffi::{c_char, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;

use nalgebra::Matrix4;

use crate::kinematics::{IkOptions, Mat4};
use crate::robot::{DhRow, Robot, N};

pub const RC_OK: i32 = 0;
pub const RC_ERR_NULL: i32 = -1;
pub const RC_ERR_INVALID: i32 = -2;
pub const RC_ERR_EXPORT: i32 = -3;
pub const RC_ERR_INTERNAL: i32 = -4;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RcRobot {
    pub d: [f64; N],
    pub a: [f64; N],
    pub alpha: [f64; N],
    pub theta_offset: [f64; N],
    pub q_min: [f64; N],
    pub q_max: [f64; N],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RcIkInfo {
    pub converged: i32,
    pub iterations: i32,
    pub pos_error: f64,
    pub ori_error: f64,
    pub error_norm: f64,
    pub elapsed_us: f64,
}

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::new(CString::new("").unwrap());
}

fn set_last_error(message: impl AsRef<str>) {
    let clean = message.as_ref().replace('\0', " ");
    LAST_ERROR.with(|slot| {
        if let Ok(value) = CString::new(clean) {
            *slot.borrow_mut() = value;
        }
    });
}

fn get_last_error_ptr() -> *const c_char {
    LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

fn guard<F: FnOnce() -> i32>(body: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(body)) {
        Ok(code) => code,
        Err(_) => {
            set_last_error("Error interno de RobotCraft");
            RC_ERR_INTERNAL
        }
    }
}

unsafe fn robot_from_ptr(ptr: *const RcRobot) -> Result<Robot, i32> {
    if ptr.is_null() {
        set_last_error("Puntero de robot nulo");
        return Err(RC_ERR_NULL);
    }
    let raw = unsafe { &*ptr };
    let mut robot = Robot::default_robot();
    for i in 0..N {
        robot.dh[i] = DhRow {
            theta_offset: raw.theta_offset[i],
            d: raw.d[i],
            a: raw.a[i],
            alpha: raw.alpha[i],
        };
        robot.q_min[i] = raw.q_min[i];
        robot.q_max[i] = raw.q_max[i];
    }
    if !robot.is_valid() {
        set_last_error("Parámetros del robot inválidos");
        return Err(RC_ERR_INVALID);
    }
    Ok(robot)
}

unsafe fn read_q(ptr: *const f64) -> Result<[f64; N], i32> {
    if ptr.is_null() {
        set_last_error("Puntero de articulaciones nulo");
        return Err(RC_ERR_NULL);
    }
    let mut q = [0.0; N];
    for (i, slot) in q.iter_mut().enumerate() {
        *slot = unsafe { *ptr.add(i) };
        if !slot.is_finite() {
            set_last_error("Ángulo articular no finito");
            return Err(RC_ERR_INVALID);
        }
    }
    Ok(q)
}

unsafe fn read_mat4(ptr: *const f64) -> Result<Mat4, i32> {
    if ptr.is_null() {
        set_last_error("Puntero de matriz nulo");
        return Err(RC_ERR_NULL);
    }
    let mut values = [0.0f64; 16];
    for (i, slot) in values.iter_mut().enumerate() {
        *slot = unsafe { *ptr.add(i) };
        if !slot.is_finite() {
            set_last_error("Matriz con valores no finitos");
            return Err(RC_ERR_INVALID);
        }
    }
    if (values[12] - 0.0).abs() > 1e-9
        || (values[13] - 0.0).abs() > 1e-9
        || (values[14] - 0.0).abs() > 1e-9
        || (values[15] - 1.0).abs() > 1e-9
    {
        set_last_error("La matriz objetivo no es homogénea");
        return Err(RC_ERR_INVALID);
    }

    let transform = Matrix4::from_row_slice(&values);
    let rotation = transform.fixed_view::<3, 3>(0, 0);
    let identity = rotation.transpose() * rotation;
    for row in 0..3 {
        for col in 0..3 {
            let expected = if row == col { 1.0 } else { 0.0 };
            if (identity[(row, col)] - expected).abs() > 1e-3 {
                set_last_error("La rotación objetivo no es ortonormal");
                return Err(RC_ERR_INVALID);
            }
        }
    }
    Ok(transform)
}

unsafe fn path_from_ptr(ptr: *const c_char) -> Result<PathBuf, i32> {
    if ptr.is_null() {
        set_last_error("Ruta nula");
        return Err(RC_ERR_NULL);
    }
    let text = unsafe { CStr::from_ptr(ptr) }.to_str().map_err(|_| {
        set_last_error("La ruta no es UTF-8 válido");
        RC_ERR_INVALID
    })?;
    if text.trim().is_empty() {
        set_last_error("La ruta está vacía");
        return Err(RC_ERR_INVALID);
    }
    Ok(PathBuf::from(text))
}

#[no_mangle]
pub extern "C" fn rc_version() -> u32 {
    0x0001_0000
}

#[no_mangle]
pub extern "C" fn rc_version_string() -> *const c_char {
    c"0.1.0".as_ptr()
}

/// Devuelve el último mensaje de error del hilo actual.
/// El puntero es válido hasta la siguiente llamada al núcleo en este hilo.
#[no_mangle]
pub extern "C" fn rc_last_error() -> *const c_char {
    get_last_error_ptr()
}

#[no_mangle]
pub extern "C" fn rc_robot_default(out: *mut RcRobot) -> i32 {
    guard(|| {
        if out.is_null() {
            set_last_error("Puntero de salida nulo");
            return RC_ERR_NULL;
        }
        let robot = Robot::default_robot();
        let raw = RcRobot {
            d: robot.dh.map(|row| row.d),
            a: robot.dh.map(|row| row.a),
            alpha: robot.dh.map(|row| row.alpha),
            theta_offset: robot.dh.map(|row| row.theta_offset),
            q_min: robot.q_min,
            q_max: robot.q_max,
        };
        unsafe { *out = raw };
        set_last_error("");
        RC_OK
    })
}

#[no_mangle]
pub extern "C" fn rc_forward_kinematics(
    robot: *const RcRobot,
    q: *const f64,
    out_t_row_major: *mut f64,
) -> i32 {
    guard(|| {
        if out_t_row_major.is_null() {
            set_last_error("Puntero de salida nulo");
            return RC_ERR_NULL;
        }
        let robot = match unsafe { robot_from_ptr(robot) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let q = match unsafe { read_q(q) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let transform = robot.fk(&q).end;
        for row in 0..4 {
            for col in 0..4 {
                unsafe {
                    *out_t_row_major.add(row * 4 + col) = transform[(row, col)];
                }
            }
        }
        set_last_error("");
        RC_OK
    })
}

#[no_mangle]
pub extern "C" fn rc_inverse_kinematics(
    robot: *const RcRobot,
    target_t_row_major: *const f64,
    seed: *const f64,
    out_q: *mut f64,
    out_info: *mut RcIkInfo,
) -> i32 {
    guard(|| {
        if out_q.is_null() {
            set_last_error("Puntero de salida nulo");
            return RC_ERR_NULL;
        }
        let robot = match unsafe { robot_from_ptr(robot) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let target = match unsafe { read_mat4(target_t_row_major) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let seed = match unsafe { read_q(seed) } {
            Ok(value) => value,
            Err(code) => return code,
        };

        let result = robot.ik(&target, &seed, IkOptions::default());
        for (i, value) in result.q.iter().enumerate() {
            unsafe {
                *out_q.add(i) = *value;
            }
        }
        if !out_info.is_null() {
            let info = RcIkInfo {
                converged: result.converged as i32,
                iterations: result.iterations as i32,
                pos_error: result.pos_error,
                ori_error: result.ori_error,
                error_norm: result.error_norm,
                elapsed_us: result.elapsed_us,
            };
            unsafe { *out_info = info };
        }
        set_last_error("");
        RC_OK
    })
}

#[no_mangle]
pub extern "C" fn rc_export_step_assembly(
    robot: *const RcRobot,
    q: *const f64,
    path_utf8: *const c_char,
) -> i32 {
    guard(|| {
        let robot = match unsafe { robot_from_ptr(robot) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let q = match unsafe { read_q(q) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let path = match unsafe { path_from_ptr(path_utf8) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        match robot.export_step_assembly(&q, &path) {
            Ok(_) => {
                set_last_error("");
                RC_OK
            }
            Err(error) => {
                set_last_error(error);
                RC_ERR_EXPORT
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn rc_export_step_parts(
    robot: *const RcRobot,
    q: *const f64,
    directory_utf8: *const c_char,
) -> i32 {
    guard(|| {
        let robot = match unsafe { robot_from_ptr(robot) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let q = match unsafe { read_q(q) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        let directory = match unsafe { path_from_ptr(directory_utf8) } {
            Ok(value) => value,
            Err(code) => return code,
        };
        match robot.export_step_parts(&q, &directory) {
            Ok(_) => {
                set_last_error("");
                RC_OK
            }
            Err(error) => {
                set_last_error(error);
                RC_ERR_EXPORT
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ffi_roundtrip() {
        let mut raw = RcRobot {
            d: [0.0; N],
            a: [0.0; N],
            alpha: [0.0; N],
            theta_offset: [0.0; N],
            q_min: [-1.0; N],
            q_max: [1.0; N],
        };
        assert_eq!(rc_robot_default(&mut raw), RC_OK);

        let q = [0.0; N];
        let mut t = [0.0f64; 16];
        assert_eq!(
            rc_forward_kinematics(&raw, q.as_ptr(), t.as_mut_ptr()),
            RC_OK
        );
        assert!(t.iter().all(|v| v.is_finite()));

        let seed = [0.0; N];
        let mut out_q = [0.0; N];
        let mut info = RcIkInfo {
            converged: 0,
            iterations: 0,
            pos_error: 0.0,
            ori_error: 0.0,
            error_norm: 0.0,
            elapsed_us: 0.0,
        };
        assert_eq!(
            rc_inverse_kinematics(
                &raw,
                t.as_ptr(),
                seed.as_ptr(),
                out_q.as_mut_ptr(),
                &mut info
            ),
            RC_OK
        );
        assert_eq!(info.converged, 1);
    }
}
