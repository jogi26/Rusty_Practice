//! Driver for a TB6612FNG H-bridge board wired to the Pi 5's own pins.
//!
//! Speed comes from the Pi's PWM hardware, which keeps running even if this program
//! crashes. The STBY pin is what makes that safe: the board switches both motors off
//! whenever STBY is low. See `check_pins_release` for the setting this depends on.

use std::{
    error::Error,
    fs,
    io::{self, ErrorKind},
    path::{Path, PathBuf},
    thread,
    time::{Duration, Instant},
};

use gpiocdev::{Request, line::Value};

use crate::{control::WheelSpeeds, motors::Motors};

// Wiring. These are GPIO numbers, not positions on the header.
const LEFT: MotorPins = MotorPins {
    forward: "GPIO23",
    backward: "GPIO24",
    pwm_channel: 0,
}; // PWMA on GPIO12
const RIGHT: MotorPins = MotorPins {
    forward: "GPIO27",
    backward: "GPIO22",
    pwm_channel: 1,
}; // PWMB on GPIO13
const STANDBY: &str = "GPIO25";

/// 20 kHz: too high to hear, and well under the board's 100 kHz limit.
const PWM_PERIOD_NS: u32 = 50_000;
/// How the Pi 5's PWM hardware for GPIO 12 and 13 appears in /sys.
const PWM_DEVICE: &str = "1f00098000.pwm";
const PERSIST_SETTING: &str = "/sys/module/pinctrl_rp1/parameters/persist_gpio_outputs";

struct MotorPins {
    forward: &'static str,
    backward: &'static str,
    pwm_channel: u32,
}

pub struct Tb6612 {
    standby: Request,
    left: Motor,
    right: Motor,
    max_wheel_speed: f64,
}

impl Tb6612 {
    /// `reversed` is for a motor that turns the wrong way because of how it is wired.
    pub fn open(
        max_wheel_speed: f64,
        left_reversed: bool,
        right_reversed: bool,
    ) -> Result<Self, Box<dyn Error>> {
        check_pins_release()?;
        // First, so the motors are off while the rest is set up.
        let standby = output(STANDBY)?;
        Ok(Self {
            standby,
            left: Motor::open(&LEFT, left_reversed)?,
            right: Motor::open(&RIGHT, right_reversed)?,
            max_wheel_speed,
        })
    }
}

impl Motors for Tb6612 {
    fn set(&mut self, speeds: WheelSpeeds) -> Result<(), Box<dyn Error>> {
        if speeds == WheelSpeeds::STOPPED {
            // Standby first: it works even if something below fails.
            self.standby.set_lone_value(Value::Inactive)?;
        }
        self.left.set(speeds.left / self.max_wheel_speed)?;
        self.right.set(speeds.right / self.max_wheel_speed)?;
        if speeds != WheelSpeeds::STOPPED {
            self.standby.set_lone_value(Value::Active)?;
        }
        Ok(())
    }
}

impl Drop for Tb6612 {
    fn drop(&mut self) {
        let _ = self.standby.set_lone_value(Value::Inactive);
    }
}

struct Motor {
    forward: Request,
    backward: Request,
    pwm: Pwm,
    reversed: bool,
    last: f64,
}

impl Motor {
    fn open(pins: &MotorPins, reversed: bool) -> Result<Self, Box<dyn Error>> {
        Ok(Self {
            forward: output(pins.forward)?,
            backward: output(pins.backward)?,
            pwm: Pwm::open(pins.pwm_channel)?,
            reversed,
            last: 0.0,
        })
    }

    /// -1.0 is full speed backward, 1.0 is full speed forward.
    fn set(&mut self, power: f64) -> Result<(), Box<dyn Error>> {
        let power = if self.reversed { -power } else { power }.clamp(-1.0, 1.0);
        if power == self.last {
            return Ok(());
        }
        if power.signum() != self.last.signum() || power == 0.0 || self.last == 0.0 {
            // Never have both direction pins on, and change direction with no power.
            self.pwm.set(0.0)?;
            self.forward.set_lone_value(Value::Inactive)?;
            self.backward.set_lone_value(Value::Inactive)?;
            if power > 0.0 {
                self.forward.set_lone_value(Value::Active)?;
            } else if power < 0.0 {
                self.backward.set_lone_value(Value::Active)?;
            }
        }
        self.pwm.set(power.abs())?;
        self.last = power;
        Ok(())
    }
}

/// One channel of the Pi's PWM hardware, controlled through files in /sys.
struct Pwm {
    folder: PathBuf,
}

impl Pwm {
    fn open(channel: u32) -> Result<Self, Box<dyn Error>> {
        let chip = find_pwm_chip()?;
        let folder = chip.join(format!("pwm{channel}"));
        if !folder.exists() {
            fs::write(chip.join("export"), channel.to_string()).map_err(|e| {
                format!(
                    "cannot use PWM in {}: {e}. Are the udev rules installed?",
                    chip.display()
                )
            })?;
        }
        // The udev rule that gives us access runs just after the folder appears.
        // Period must not be shorter than the pulse, so clear an old pulse first. This
        // fails harmlessly on a channel that has never been used.
        let period = folder.join("period");
        wait_for_access(&period)?;
        let _ = fs::write(folder.join("duty_cycle"), "0");
        fs::write(&period, PWM_PERIOD_NS.to_string())?;
        let pwm = Self { folder };
        pwm.set(0.0)?;
        wait_for_access(&pwm.folder.join("enable"))?;
        fs::write(pwm.folder.join("enable"), "1")?;
        Ok(pwm)
    }

    /// 0.0 is off, 1.0 is always on.
    fn set(&self, fraction: f64) -> io::Result<()> {
        let on = (fraction * f64::from(PWM_PERIOD_NS)).round() as u32;
        fs::write(self.folder.join("duty_cycle"), on.to_string())
    }
}

fn wait_for_access(file: &Path) -> Result<(), Box<dyn Error>> {
    let give_up = Instant::now() + Duration::from_secs(2);
    loop {
        match fs::OpenOptions::new().write(true).open(file) {
            Ok(_) => return Ok(()),
            Err(e) if e.kind() == ErrorKind::PermissionDenied && Instant::now() < give_up => {
                thread::sleep(Duration::from_millis(50));
            }
            Err(e) => {
                return Err(format!(
                    "cannot write {}: {e}. Are the udev rules installed?",
                    file.display()
                )
                .into());
            }
        }
    }
}

/// The chip's number differs between kernels, so look for the hardware behind it.
fn find_pwm_chip() -> Result<PathBuf, Box<dyn Error>> {
    for entry in fs::read_dir("/sys/class/pwm")? {
        let path = entry?.path();
        if fs::canonicalize(&path)?
            .to_string_lossy()
            .contains(PWM_DEVICE)
        {
            return Ok(path);
        }
    }
    Err("the Pi's PWM is not enabled; see dtoverlay=pwm-2chan in the README".into())
}

/// Claims a pin as an output that starts low.
fn output(name: &str) -> Result<Request, Box<dyn Error>> {
    let line = gpiocdev::find_named_line(name)
        .ok_or_else(|| format!("no pin called {name}; are you in the gpio group?"))?;
    Request::builder()
        .with_consumer("rover_drive")
        .with_found_line(&line)
        .as_output(Value::Inactive)
        .request()
        .map_err(|e| format!("cannot use {name}: {e}").into())
}

/// By default a Pi 5 leaves output pins as they were when a program ends. If this
/// program crashed while driving, STBY would stay high and the rover would drive on.
/// With the setting off, STBY is released and falls low, and the motors stop.
fn check_pins_release() -> Result<(), Box<dyn Error>> {
    let setting = fs::read_to_string(PERSIST_SETTING)
        .map_err(|e| format!("cannot read {PERSIST_SETTING}: {e}"))?;
    if setting.trim() == "N" {
        return Ok(());
    }
    Err(
        "refusing to drive: the motors would keep running if this program crashed. \
         Add pinctrl_rp1.persist_gpio_outputs=n to /boot/firmware/cmdline.txt and reboot"
            .into(),
    )
}
