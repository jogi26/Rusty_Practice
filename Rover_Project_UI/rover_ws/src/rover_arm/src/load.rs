//! How hard gravity twists the base servo.
//!
//! The base axis is tilted 45 degrees, so an outstretched arm tries to swing round
//! it. Straight out and turned sideways, that is 1.6 times what the servo can hold.
//! Masses and lengths match rover-arm/analysis/physical_checks.py (kg and metres).

use crate::joints::{Joint, Pose};

/// 60% of the DS3218's stall torque, in N m.
pub const BASE_LIMIT: f64 = 1.18;

const UPPER_ARM_LENGTH: f64 = 0.380;
const FOREARM_OFFSET: f64 = 0.040;
const SHOULDER_HEIGHT: f64 = 0.055;
/// (mass, distance along the part)
const TURNTABLE: (f64, f64) = (0.207, 0.035);
const UPPER_ARM: [(f64, f64); 3] = [(0.057, 0.060), (0.032, 0.208), (0.192, 0.350)];
/// The last entry is a full 250 g bottle.
const FOREARM: [(f64, f64); 4] = [
    (0.067, 0.040),
    (0.035, 0.200),
    (0.160, 0.385),
    (0.250, 0.481),
];

/// Whether a positive angle moves each joint the way the CAD model calls positive:
/// base towards +Y, shoulder and elbow outward and down. 1.0 or -1.0.
#[derive(Debug, Clone, Copy)]
pub struct Signs {
    pub base: f64,
    pub shoulder: f64,
    pub elbow: f64,
}

type Vector = [f64; 3];

/// `a * x + b * y`
fn mix(a: Vector, x: f64, b: Vector, y: f64) -> Vector {
    std::array::from_fn(|i| a[i] * x + b[i] * y)
}

/// Torque about the base axis in N m. Always positive.
pub fn base_torque(pose: &Pose, signs: &Signs) -> f64 {
    let yaw = (signs.base * pose.get(Joint::Base)).to_radians();
    let shoulder = (signs.shoulder * pose.get(Joint::Shoulder)).to_radians();
    let forearm = shoulder + (signs.elbow * pose.get(Joint::Elbow)).to_radians();

    let c = 0.5_f64.sqrt();
    let axis = [c, 0.0, c];
    let outward = mix([c, 0.0, -c], yaw.cos(), [0.0, 1.0, 0.0], yaw.sin());
    let along_upper = mix(axis, shoulder.cos(), outward, shoulder.sin());
    let along_forearm = mix(axis, forearm.cos(), outward, forearm.sin());
    let across_forearm = mix(outward, forearm.cos(), axis, -forearm.sin());

    let shoulder_at = mix(axis, SHOULDER_HEIGHT, axis, 0.0);
    let elbow_at = mix(shoulder_at, 1.0, along_upper, UPPER_ARM_LENGTH);
    let forearm_from = mix(elbow_at, 1.0, across_forearm, FOREARM_OFFSET);

    let twist = |mass: f64, at: Vector| -mass * 9.81 * (axis[0] * at[1] - axis[1] * at[0]);
    let mut total = twist(TURNTABLE.0, mix(axis, TURNTABLE.1, axis, 0.0));
    for (mass, distance) in UPPER_ARM {
        total += twist(mass, mix(shoulder_at, 1.0, along_upper, distance));
    }
    for (mass, distance) in FOREARM {
        total += twist(mass, mix(forearm_from, 1.0, along_forearm, distance));
    }
    total.abs()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Expected values were printed by `base_torque` in rover-arm/pi/arm_test.py.
    #[test]
    fn matches_the_python_version() {
        let signs = Signs {
            base: 1.0,
            shoulder: 1.0,
            elbow: 1.0,
        };
        for (base, shoulder, elbow, expected) in [
            (0.0, 0.0, 0.0, 0.0),
            (90.0, 90.0, 0.0, 3.2142390519663135),
            (90.0, 0.0, 0.0, 0.14206397488005187),
            (-45.0, 60.0, 30.0, 2.0941744545577343),
            (120.0, -20.0, -170.0, 0.47988951784885586),
            (20.0, 90.0, -45.0, 1.0005999698675667),
        ] {
            let pose = Pose::default()
                .with(Joint::Base, base)
                .with(Joint::Shoulder, shoulder)
                .with(Joint::Elbow, elbow);
            let torque = base_torque(&pose, &signs);
            assert!(
                (torque - expected).abs() < 1e-9,
                "{base} {shoulder} {elbow}: {torque}"
            );
        }
    }
}
