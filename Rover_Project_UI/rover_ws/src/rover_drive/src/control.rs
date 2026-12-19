//! Turns "go this fast, turn this fast" into a speed for each wheel, and stops
//! the rover when commands stop arriving.

use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WheelSpeeds {
    /// m/s, forward is positive.
    pub left: f64,
    pub right: f64,
}

impl WheelSpeeds {
    pub const STOPPED: Self = Self {
        left: 0.0,
        right: 0.0,
    };
}

#[derive(Debug, Clone, Copy)]
pub struct DriveConfig {
    /// Distance between the left and right wheels, in metres.
    pub wheel_separation: f64,
    /// Fastest a wheel can go, in m/s.
    pub max_wheel_speed: f64,
    /// Stop if no command has arrived for this long.
    pub command_timeout: Duration,
}

pub struct DriveController {
    config: DriveConfig,
    last_command: Option<(WheelSpeeds, Instant)>,
}

impl DriveController {
    pub fn new(config: DriveConfig) -> Self {
        Self {
            config,
            last_command: None,
        }
    }

    /// `linear` is forward speed in m/s. `angular` is turn rate in rad/s, where
    /// positive turns left (the ROS convention).
    pub fn command(&mut self, linear: f64, angular: f64, now: Instant) {
        self.last_command = Some((self.wheel_speeds(linear, angular), now));
    }

    /// The speeds to use right now, or `None` if the last command is too old.
    pub fn current(&self, now: Instant) -> Option<WheelSpeeds> {
        let (speeds, received) = self.last_command?;
        let age = now.saturating_duration_since(received);
        (age <= self.config.command_timeout).then_some(speeds)
    }

    fn wheel_speeds(&self, linear: f64, angular: f64) -> WheelSpeeds {
        // A NaN or infinity must never reach the motors.
        if !linear.is_finite() || !angular.is_finite() {
            return WheelSpeeds::STOPPED;
        }
        let turn = angular * self.config.wheel_separation / 2.0;
        let (left, right) = (linear - turn, linear + turn);

        // If one wheel would go too fast, slow both by the same ratio. Limiting
        // only the fast one would change the direction the rover steers.
        let fastest = left.abs().max(right.abs());
        let scale = if fastest > self.config.max_wheel_speed {
            self.config.max_wheel_speed / fastest
        } else {
            1.0
        };
        WheelSpeeds {
            left: left * scale,
            right: right * scale,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMEOUT: Duration = Duration::from_millis(500);

    fn speeds(linear: f64, angular: f64) -> WheelSpeeds {
        let now = Instant::now();
        let mut drive = controller();
        drive.command(linear, angular, now);
        drive.current(now).unwrap()
    }

    fn controller() -> DriveController {
        DriveController::new(DriveConfig {
            wheel_separation: 0.4,
            max_wheel_speed: 0.5,
            command_timeout: TIMEOUT,
        })
    }

    #[test]
    fn straight_drives_both_wheels_equally() {
        assert_eq!(
            speeds(0.3, 0.0),
            WheelSpeeds {
                left: 0.3,
                right: 0.3
            }
        );
    }

    #[test]
    fn positive_angular_turns_left() {
        assert_eq!(
            speeds(0.0, 1.0),
            WheelSpeeds {
                left: -0.2,
                right: 0.2
            }
        );
    }

    #[test]
    fn too_fast_is_scaled_without_changing_the_curve() {
        let s = speeds(1.0, 1.0); // would be 0.8 and 1.2
        assert!((s.right - 0.5).abs() < 1e-9);
        assert!((s.left / s.right - 0.8 / 1.2).abs() < 1e-9);
    }

    #[test]
    fn bad_numbers_stop_the_rover() {
        assert_eq!(speeds(f64::NAN, 0.0), WheelSpeeds::STOPPED);
        assert_eq!(speeds(0.1, f64::INFINITY), WheelSpeeds::STOPPED);
    }

    #[test]
    fn stops_when_commands_stop() {
        let start = Instant::now();
        let mut drive = controller();
        assert_eq!(drive.current(start), None);
        drive.command(0.3, 0.0, start);
        assert!(drive.current(start + TIMEOUT).is_some());
        assert_eq!(
            drive.current(start + TIMEOUT + Duration::from_millis(1)),
            None
        );
    }
}
