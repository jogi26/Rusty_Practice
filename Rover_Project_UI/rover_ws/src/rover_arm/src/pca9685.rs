//! Driver for the PCA9685 servo board.
//!
//! The chip keeps sending the last pulses on its own, even if this program stops.
//! That holds the arm up, and lets us read back where it is when we start again.

use std::{error::Error, thread, time::Duration};

use i2cdev::{core::I2CDevice, linux::LinuxI2CDevice};

use crate::{
    joints::CHANNELS,
    servos::{PRESCALE, PulseScale, Servos},
};

const ADDRESS: u16 = 0x40;

// Registers
const MODE1: u8 = 0x00;
const FIRST_CHANNEL: u8 = 0x06; // four registers per channel: ON low, ON high, OFF low, OFF high
const ALL_CHANNELS_OFF_HIGH: u8 = 0xFD;
const PRESCALE_REGISTER: u8 = 0xFE;

// Bits in MODE1
const SLEEP: u8 = 0x10;
const AUTO_INCREMENT: u8 = 0x20; // lets one write fill several registers in a row
/// In a channel's "OFF high" register: no pulses at all.
const FULL_OFF: u8 = 0x10;

pub struct Pca9685 {
    device: LinuxI2CDevice,
    scale: PulseScale,
}

impl Pca9685 {
    pub fn open(bus: &str, oscillator_hz: f64) -> Result<Self, Box<dyn Error>> {
        let mut device = LinuxI2CDevice::new(bus, ADDRESS).map_err(|e| {
            format!("cannot open {bus}: {e}. Is I2C enabled, and are you in the i2c group?")
        })?;
        let mode = device.smbus_read_byte_data(MODE1).map_err(|e| {
            format!("no PCA9685 answered at address 0x40 on {bus}: {e}. Check the wiring")
        })?;
        let awake = mode & SLEEP == 0;

        if awake && device.smbus_read_byte_data(PRESCALE_REGISTER)? == PRESCALE {
            // Already running, perhaps holding the arm up. Putting it to sleep to set
            // it up again would drop the arm, so leave the pulses alone.
            device.smbus_write_byte_data(MODE1, AUTO_INCREMENT)?;
        } else {
            device.smbus_write_byte_data(ALL_CHANNELS_OFF_HIGH, FULL_OFF)?;
            // The clock divider can only be changed while the chip is asleep.
            device.smbus_write_byte_data(MODE1, AUTO_INCREMENT | SLEEP)?;
            device.smbus_write_byte_data(PRESCALE_REGISTER, PRESCALE)?;
            device.smbus_write_byte_data(MODE1, AUTO_INCREMENT)?;
            thread::sleep(Duration::from_millis(5)); // for its clock to start
        }
        Ok(Self {
            device,
            scale: PulseScale::new(oscillator_hz),
        })
    }
}

impl Servos for Pca9685 {
    fn held_angles(&mut self) -> Result<Option<[f64; 6]>, Box<dyn Error>> {
        let mut angles = [0.0; 6];
        for (servo, channel) in CHANNELS.into_iter().enumerate() {
            let off = FIRST_CHANNEL + 4 * channel + 2;
            let low = self.device.smbus_read_byte_data(off)?;
            let high = self.device.smbus_read_byte_data(off + 1)?;
            let counts = u16::from_le_bytes([low, high & 0x0F]);
            if high & FULL_OFF != 0 || counts == 0 {
                return Ok(None);
            }
            angles[servo] = self.scale.degrees(servo, counts);
        }
        Ok(Some(angles))
    }

    fn set(&mut self, servo: usize, degrees: f64) -> Result<(), Box<dyn Error>> {
        let [low, high] = self.scale.counts(servo, degrees).to_le_bytes();
        // Switch on at count 0 and off at `counts`. The chip applies all four at once.
        self.device
            .write(&[FIRST_CHANNEL + 4 * CHANNELS[servo], 0, 0, low, high])?;
        Ok(())
    }
}
