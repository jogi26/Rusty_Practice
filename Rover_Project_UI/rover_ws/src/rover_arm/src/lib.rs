//! Arm logic with no ROS in it, so it can be tested anywhere.
//!
//! The channels, limits, speeds and load model come from the arm's own project,
//! rover-arm/pi/arm_test.py. If they change there, change them here too.

pub mod joints;
pub mod load;
pub mod motion;
#[cfg(target_os = "linux")]
pub mod pca9685;
pub mod servos;
