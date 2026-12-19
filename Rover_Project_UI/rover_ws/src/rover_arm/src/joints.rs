//! Which servos move which joint, and how joint angles become servo angles.
//!
//! Joint angles are degrees from the joint's middle. Servo angles are 0 to 270.

/// How far each servo can turn, in degrees.
pub const SERVO_RANGE: f64 = 270.0;
const SERVO_MIDDLE: f64 = SERVO_RANGE / 2.0;

/// PCA9685 channels, in the order used by every `[_; 6]` in this crate:
/// base, shoulder A, shoulder B, elbow A, elbow B, gripper.
pub const CHANNELS: [u8; 6] = [0, 1, 2, 3, 5, 4];
pub const SERVO_NAMES: [&str; 6] = [
    "base",
    "shoulder_a",
    "shoulder_b",
    "elbow_a",
    "elbow_b",
    "gripper",
];

/// Pulse length at 0 and at 270 degrees, in microseconds, for each servo.
/// NOT yet checked on the real servos. The two shoulder servos (DS3235SG) are a
/// different model from the others (DS3218) and may need different numbers.
pub const PULSE_US: [(f64, f64); 6] = [(500.0, 2500.0); 6];

/// The two servos of a pair may differ by this much before we stop trusting them.
const PAIR_TOLERANCE: f64 = 2.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Joint {
    Base,
    Shoulder,
    Elbow,
    Gripper,
}

impl Joint {
    pub const ALL: [Joint; 4] = [Joint::Base, Joint::Shoulder, Joint::Elbow, Joint::Gripper];

    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "base" => Some(Joint::Base),
            "shoulder" => Some(Joint::Shoulder),
            "elbow" => Some(Joint::Elbow),
            "gripper" => Some(Joint::Gripper),
            _ => None,
        }
    }

    /// The range the CAD model was checked for collisions in.
    pub fn limits(self) -> (f64, f64) {
        match self {
            Joint::Base | Joint::Shoulder => (-120.0, 120.0),
            Joint::Elbow => (-170.0, 75.0),
            Joint::Gripper => (0.0, 30.0),
        }
    }

    /// The elbow needs more travel on one side, so its horns are fitted off-centre.
    fn horn_offset(self) -> f64 {
        if self == Joint::Elbow { 47.5 } else { 0.0 }
    }

    /// This joint's servos, as positions in `CHANNELS`, and the way each one faces.
    /// The shoulder and elbow have two servos back to back, so one turns the other way.
    fn servos(self) -> &'static [(usize, f64)] {
        match self {
            Joint::Base => &[(0, 1.0)],
            Joint::Shoulder => &[(1, 1.0), (2, -1.0)],
            Joint::Elbow => &[(3, 1.0), (4, -1.0)],
            Joint::Gripper => &[(5, 1.0)],
        }
    }
}

/// An angle for every joint, in the order of `Joint::ALL`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pose([f64; 4]);

impl Pose {
    pub fn get(&self, joint: Joint) -> f64 {
        self.0[joint as usize]
    }

    pub fn with(mut self, joint: Joint, degrees: f64) -> Self {
        self.0[joint as usize] = degrees;
        self
    }
}

/// Small corrections, one per servo, so that 0 really is the middle of the joint.
#[derive(Debug, Clone, Copy, Default)]
pub struct Trim(pub [f64; 6]);

impl Trim {
    /// The servo angles that put `joint` at `degrees`.
    pub fn servo_angles(&self, joint: Joint, degrees: f64) -> impl Iterator<Item = (usize, f64)> {
        let (low, high) = joint.limits();
        let turned = degrees.clamp(low, high) + joint.horn_offset();
        joint.servos().iter().map(move |&(servo, facing)| {
            let angle = SERVO_MIDDLE + facing * turned + self.0[servo];
            (servo, angle.clamp(0.0, SERVO_RANGE))
        })
    }

    /// Works backwards from servo angles to the pose. `None` if they make no sense
    /// for this arm, in which case the position must be treated as unknown.
    pub fn pose(&self, servo_angles: &[f64; 6]) -> Option<Pose> {
        let mut pose = Pose::default();
        for joint in Joint::ALL {
            let mut readings = joint.servos().iter().map(|&(servo, facing)| {
                facing * (servo_angles[servo] - SERVO_MIDDLE - self.0[servo]) - joint.horn_offset()
            });
            let first = readings.next()?;
            if readings.any(|other| (other - first).abs() > PAIR_TOLERANCE) {
                return None;
            }
            let (low, high) = joint.limits();
            if first < low - PAIR_TOLERANCE || first > high + PAIR_TOLERANCE {
                return None;
            }
            pose = pose.with(joint, first.clamp(low, high));
        }
        Some(pose)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn angles(trim: &Trim, pose: Pose) -> [f64; 6] {
        let mut all = [0.0; 6];
        for joint in Joint::ALL {
            for (servo, angle) in trim.servo_angles(joint, pose.get(joint)) {
                all[servo] = angle;
            }
        }
        all
    }

    #[test]
    fn paired_servos_turn_opposite_ways() {
        let angles = angles(
            &Trim::default(),
            Pose::default().with(Joint::Shoulder, 20.0),
        );
        assert_eq!((angles[1], angles[2]), (155.0, 115.0));
    }

    #[test]
    fn every_limit_fits_in_the_servo_range() {
        for joint in Joint::ALL {
            let (low, high) = joint.limits();
            for degrees in [low, high] {
                for (_, angle) in Trim::default().servo_angles(joint, degrees) {
                    assert!(
                        angle > 0.0 && angle < SERVO_RANGE,
                        "{joint:?} at {degrees}: {angle}"
                    );
                }
            }
        }
    }

    #[test]
    fn pose_survives_a_round_trip() {
        let trim = Trim([1.0, -2.0, 0.5, 0.0, 3.0, -1.0]);
        let pose = Pose([30.0, -40.0, -100.0, 10.0]);
        let back = trim.pose(&angles(&trim, pose)).unwrap();
        for joint in Joint::ALL {
            assert!((back.get(joint) - pose.get(joint)).abs() < 1e-9);
        }
    }

    #[test]
    fn disagreeing_pair_means_position_unknown() {
        let mut all = angles(&Trim::default(), Pose::default());
        all[2] += 10.0;
        assert_eq!(Trim::default().pose(&all), None);
    }
}
