//! The boundary between the arm logic and the servo board.

use std::error::Error;

use crate::joints::{CHANNELS, PULSE_US, SERVO_NAMES, SERVO_RANGE};

pub trait Servos {
    /// The angles the board is already holding the servos at, or `None` if it
    /// isn't driving all of them (for example, it has just been powered on).
    fn held_angles(&mut self) -> Result<Option<[f64; 6]>, Box<dyn Error>>;

    /// `servo` is a position in `CHANNELS`; `degrees` is 0 to 270.
    fn set(&mut self, servo: usize, degrees: f64) -> Result<(), Box<dyn Error>>;
}

/// Prints where each servo would go, in 10 degree steps, and moves nothing.
#[derive(Default)]
pub struct SimulatedServos {
    printed: [Option<i64>; 6],
}

impl Servos for SimulatedServos {
    fn held_angles(&mut self) -> Result<Option<[f64; 6]>, Box<dyn Error>> {
        Ok(None)
    }

    fn set(&mut self, servo: usize, degrees: f64) -> Result<(), Box<dyn Error>> {
        let step = (degrees / 10.0).round() as i64;
        if self.printed[servo].replace(step) != Some(step) {
            println!(
                "simulated servo {} (channel {}): {degrees:.0} degrees",
                SERVO_NAMES[servo], CHANNELS[servo]
            );
        }
        Ok(())
    }
}

/// Turns angles into the PCA9685's units. It splits each 50 Hz cycle into 4096
/// counts, and a pulse is the number of counts the signal stays on.
pub struct PulseScale {
    counts_per_us: f64,
}

/// Divides the chip's clock down to 50 Hz: 25 MHz / 4096 / 50, less one.
pub const PRESCALE: u8 = 121;

impl PulseScale {
    /// `oscillator_hz` is nominally 25 MHz but varies between boards.
    pub fn new(oscillator_hz: f64) -> Self {
        Self {
            counts_per_us: oscillator_hz / (f64::from(PRESCALE) + 1.0) / 1e6,
        }
    }

    pub fn counts(&self, servo: usize, degrees: f64) -> u16 {
        let (shortest, longest) = PULSE_US[servo];
        let fraction = degrees.clamp(0.0, SERVO_RANGE) / SERVO_RANGE;
        ((shortest + fraction * (longest - shortest)) * self.counts_per_us).round() as u16
    }

    pub fn degrees(&self, servo: usize, counts: u16) -> f64 {
        let (shortest, longest) = PULSE_US[servo];
        (f64::from(counts) / self.counts_per_us - shortest) / (longest - shortest) * SERVO_RANGE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_pulses() {
        let scale = PulseScale::new(25e6);
        assert_eq!(scale.counts(0, 0.0), 102); // 500 us
        assert_eq!(scale.counts(0, 135.0), 307); // 1500 us
        assert_eq!(scale.counts(0, 270.0), 512); // 2500 us
    }

    #[test]
    fn reading_back_a_pulse_gives_the_same_pulse() {
        let scale = PulseScale::new(25e6);
        for counts in 103..=512 {
            assert_eq!(scale.counts(0, scale.degrees(0, counts)), counts);
        }
    }
}
