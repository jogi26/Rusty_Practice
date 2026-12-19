//! The boundary between the drive logic and the H-bridge.

use crate::control::WheelSpeeds;

pub trait Motors {
    fn set(&mut self, speeds: WheelSpeeds) -> Result<(), Box<dyn std::error::Error>>;
}

/// Prints speed changes and moves nothing.
#[derive(Default)]
pub struct SimulatedMotors {
    last: WheelSpeeds,
}

impl Motors for SimulatedMotors {
    fn set(&mut self, speeds: WheelSpeeds) -> Result<(), Box<dyn std::error::Error>> {
        if speeds != self.last {
            println!(
                "simulated motors: left {:+.2} m/s, right {:+.2} m/s",
                speeds.left, speeds.right
            );
            self.last = speeds;
        }
        Ok(())
    }
}
