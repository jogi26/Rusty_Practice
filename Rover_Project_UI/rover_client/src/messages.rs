//! The ROS messages this app uses, as rosbridge sends them (JSON).
//!
//! Fields here must match the .msg files. The custom ones are in
//! rover_ws/src/rover_msgs/msg. Fields we don't list are ignored.

use serde::Deserialize;
use serde_json::{Value, json};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveCommand {
    /// Forward speed, m/s.
    pub linear: f64,
    /// Turn rate, rad/s. Positive turns left.
    pub angular: f64,
}

impl DriveCommand {
    pub const STOP: Self = Self {
        linear: 0.0,
        angular: 0.0,
    };

    /// As a geometry_msgs/Twist.
    pub fn to_twist(self) -> Value {
        json!({
            "linear": { "x": self.linear, "y": 0.0, "z": 0.0 },
            "angular": { "x": 0.0, "y": 0.0, "z": self.angular },
        })
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct DriveStatus {
    pub left_speed: f32,
    pub right_speed: f32,
    pub is_moving: bool,
    pub command_stale: bool,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ChamberStatus {
    pub compressing: bool,
    pub ejecting: bool,
    pub door_open: bool,
    pub deposit_count: u32,
}

/// The parts of sensor_msgs/BatteryState we show. ROS uses NaN for "not
/// measured", which arrives as null.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct BatteryState {
    pub voltage: Option<f32>,
    /// 0.0 to 1.0.
    pub percentage: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ArmCommand {
    /// `joint` is one of `JOINTS`; degrees are from the joint's middle.
    Move {
        joint: &'static str,
        degrees: f32,
    },
    Stop,
    Centre,
}

impl ArmCommand {
    /// As a rover_msgs/ArmCommand.
    pub fn to_message(self) -> Value {
        match self {
            Self::Move { joint, degrees } => {
                json!({ "action": "move", "joint": joint, "degrees": degrees })
            }
            Self::Stop => json!({ "action": "stop" }),
            Self::Centre => json!({ "action": "centre" }),
        }
    }
}

/// Each joint and its limits in degrees. The arm enforces these itself; they are
/// repeated here only to set the ends of the sliders.
pub const JOINTS: [(&str, std::ops::RangeInclusive<f32>); 4] = [
    ("base", -120.0..=120.0),
    ("shoulder", -120.0..=120.0),
    ("elbow", -170.0..=75.0),
    ("gripper", 0.0..=30.0),
];

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ArmStatus {
    pub position_known: bool,
    pub moving: bool,
    pub base: f32,
    pub shoulder: f32,
    pub elbow: f32,
    pub gripper: f32,
    pub note: String,
}

impl ArmStatus {
    /// Angles in the order of `JOINTS`.
    pub fn angles(&self) -> [f32; 4] {
        [self.base, self.shoulder, self.elbow, self.gripper]
    }
}
