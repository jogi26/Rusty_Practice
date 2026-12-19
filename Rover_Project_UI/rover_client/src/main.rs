//! Laptop app for the rover: shows its status and drives it with the keyboard.
//!
//! Usage: rover_client [ws://ADDRESS:9090]

mod messages;
mod rosbridge;
mod video;

use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, Key, RichText, TextureHandle, TextureOptions};
use messages::{ArmCommand, ArmStatus, BatteryState, DriveCommand, JOINTS};
use rosbridge::{Link, Received, Rosbridge, State};
use video::Video;

const DEFAULT_URL: &str = "ws://rover:9090";
/// Data older than this is marked as old.
const OLD_AFTER: Duration = Duration::from_secs(2);
/// How long a problem stays on screen after it last happened.
const PROBLEM_SHOWN_FOR: Duration = Duration::from_secs(5);
const GOOD: Color32 = Color32::from_rgb(60, 160, 90);
const WARNING: Color32 = Color32::from_rgb(205, 125, 30);

fn main() -> eframe::Result {
    let url = std::env::args()
        .nth(1)
        .unwrap_or_else(|| DEFAULT_URL.into());
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([980.0, 760.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Rover Control",
        options,
        Box::new(|_| {
            Ok(Box::new(App {
                url,
                rover: None,
                speed: 0.2,
                turn_rate: 0.8,
                arm_targets: None,
                arm_supported: false,
                show_video: true,
                video: None,
                picture: None,
            }))
        }),
    )
}

struct App {
    url: String,
    rover: Option<Rosbridge>,
    /// m/s
    speed: f64,
    /// rad/s
    turn_rate: f64,
    /// Slider positions, in the order of `JOINTS`. Start where the arm is.
    arm_targets: Option<[f32; 4]>,
    /// Ticked by the user before the arm's first, sudden move.
    arm_supported: bool,
    show_video: bool,
    video: Option<Video>,
    picture: Option<TextureHandle>,
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        egui::CentralPanel::default().show(ui, |ui| {
            let state = self.rover.as_ref().map(Rosbridge::state);
            self.connection_bar(ui, state.as_ref());
            ui.separator();
            match state {
                Some(state) => {
                    ui.columns(2, |columns| {
                        self.video_panel(&mut columns[0]);
                        self.drive_panel(&mut columns[0], &state);
                        self.arm_panel(&mut columns[1], &state);
                        status_panels(&mut columns[1], &state);
                    });
                    if let Some(problem) = &state.problem
                        && problem.at.elapsed() < PROBLEM_SHOWN_FOR
                    {
                        ui.colored_label(WARNING, format!("Unreadable message: {}", problem.value));
                    }
                }
                None => {
                    ui.label("Enter the rover's address and connect.");
                }
            }
        });
        if self.rover.is_some() {
            // Keeps held keys fresh and the "old data" marks up to date.
            ui.ctx().request_repaint_after(Duration::from_millis(50));
        }
    }
}

impl App {
    fn connection_bar(&mut self, ui: &mut egui::Ui, state: Option<&State>) {
        ui.horizontal(|ui| {
            let connected = self.rover.is_some();
            ui.add_enabled(
                !connected,
                egui::TextEdit::singleline(&mut self.url).desired_width(260.0),
            );
            if connected {
                if ui.button("Disconnect").clicked() {
                    self.rover = None;
                    self.video = None;
                    self.picture = None;
                    self.arm_targets = None;
                    self.arm_supported = false;
                }
            } else if ui.button("Connect").clicked() {
                let ctx = ui.ctx().clone();
                self.rover = Some(Rosbridge::connect(self.url.trim().into(), move || {
                    ctx.request_repaint()
                }));
            }
            match state.map(|s| &s.link) {
                None => ui.label("Not connected"),
                Some(Link::Connecting) => ui.label("Connecting..."),
                Some(Link::Connected) => ui.colored_label(GOOD, "Connected"),
                Some(Link::Lost(why)) => ui.colored_label(WARNING, format!("Retrying: {why}")),
            };
        });
    }

    fn drive_panel(&mut self, ui: &mut egui::Ui, state: &State) {
        ui.heading("Drive");
        ui.label("Hold W A S D. Let go to stop.");
        ui.add(egui::Slider::new(&mut self.speed, 0.05..=0.5).text("speed, m/s"));
        ui.add(egui::Slider::new(&mut self.turn_rate, 0.2..=2.0).text("turning, rad/s"));

        let command = ui.input(|i| {
            let axis =
                |plus, minus| f64::from(i8::from(i.key_down(plus)) - i8::from(i.key_down(minus)));
            let command = DriveCommand {
                linear: axis(Key::W, Key::S) * self.speed,
                angular: axis(Key::A, Key::D) * self.turn_rate,
            };
            // Another window may have taken the keyboard while a key was down.
            (i.focused && command != DriveCommand::STOP).then_some(command)
        });
        if let Some(rover) = &self.rover {
            rover.drive(command);
        }

        ui.add_space(8.0);
        reading(ui, "Motors", state.drive.as_ref(), |ui, drive| {
            ui.label(format!(
                "left {:+.2} m/s, right {:+.2} m/s",
                drive.left_speed, drive.right_speed
            ));
            ui.label(match (drive.is_moving, drive.command_stale) {
                (true, _) => "Moving",
                (false, true) => "Stopped: no drive commands",
                (false, false) => "Stopped",
            });
        });
    }

    fn video_panel(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("Live view");
            // Off means off: nothing is sent over the WiFi.
            ui.checkbox(&mut self.show_video, "on");
        });
        if !self.show_video {
            self.video = None;
            self.picture = None;
            return;
        }
        let ctx = ui.ctx().clone();
        let video = self.video.get_or_insert_with(|| {
            Video::connect(self.url.trim().into(), move || ctx.request_repaint())
        });
        if let Some(picture) = video.take_picture() {
            match &mut self.picture {
                Some(texture) => texture.set(picture, TextureOptions::LINEAR),
                None => {
                    self.picture = Some(ui.ctx().load_texture(
                        "camera",
                        picture,
                        TextureOptions::LINEAR,
                    ))
                }
            }
        }
        if let Some(texture) = &self.picture {
            ui.add(egui::Image::new(texture).max_width(ui.available_width()));
        }
        match (video.problem(), video.age()) {
            (Some(problem), _) => ui.colored_label(WARNING, problem),
            (None, None) => ui.weak("No picture yet"),
            (None, Some(age)) if age > OLD_AFTER => ui.colored_label(
                WARNING,
                format!("Frozen: last picture {} s ago", age.as_secs()),
            ),
            (None, Some(_)) => ui.colored_label(GOOD, "Live"),
        };
        ui.add_space(8.0);
    }

    fn arm_panel(&mut self, ui: &mut egui::Ui, state: &State) {
        ui.heading("Arm");
        let (Some(rover), Some(arm)) = (&self.rover, &state.arm) else {
            ui.weak("No data yet");
            return;
        };
        let usable = state.link == Link::Connected && arm.at.elapsed() < OLD_AFTER;
        if !usable {
            ui.colored_label(WARNING, "Not hearing from the arm");
        }
        let arm: &ArmStatus = &arm.value;

        if arm.position_known {
            self.arm_supported = false;
            let targets = self.arm_targets.get_or_insert_with(|| arm.angles());
            egui::Grid::new("joints").show(ui, |ui| {
                for (((joint, limits), target), now) in
                    JOINTS.into_iter().zip(targets).zip(arm.angles())
                {
                    ui.label(joint);
                    ui.add(
                        egui::Slider::new(target, limits)
                            .suffix("°")
                            .fixed_decimals(0),
                    );
                    if ui
                        .add_enabled(usable && !arm.moving, egui::Button::new("Go"))
                        .clicked()
                    {
                        rover.arm(ArmCommand::Move {
                            joint,
                            degrees: *target,
                        });
                    }
                    ui.weak(format!("now {now:.0}°"));
                    ui.end_row();
                }
            });
        } else {
            self.arm_targets = None;
            ui.colored_label(WARNING, "The arm's position is unknown. Centring makes every joint jump to its middle at full speed.");
            ui.checkbox(
                &mut self.arm_supported,
                "The arm is supported and nobody is in reach",
            );
        }
        ui.horizontal(|ui| {
            let may_centre = usable && !arm.moving && (arm.position_known || self.arm_supported);
            if ui
                .add_enabled(may_centre, egui::Button::new("Centre"))
                .clicked()
            {
                rover.arm(ArmCommand::Centre);
                self.arm_targets = Some([0.0; 4]);
            }
            if ui.button(RichText::new("Stop arm").strong()).clicked() {
                rover.arm(ArmCommand::Stop);
            }
            if arm.moving {
                ui.label("Moving");
            }
        });
        if !arm.note.is_empty() {
            ui.colored_label(WARNING, format!("Refused: {}", arm.note));
        }
        ui.add_space(8.0);
    }
}

fn status_panels(ui: &mut egui::Ui, state: &State) {
    ui.heading("Status");
    reading(ui, "Drive battery", state.drive_battery.as_ref(), battery);
    reading(
        ui,
        "Chamber battery",
        state.chamber_battery.as_ref(),
        battery,
    );
    reading(ui, "Chamber", state.chamber.as_ref(), |ui, chamber| {
        let activity = match (chamber.compressing, chamber.ejecting) {
            (true, _) => "Compressing",
            (false, true) => "Ejecting",
            (false, false) => "Idle",
        };
        ui.label(activity);
        ui.label(if chamber.door_open {
            "Door open"
        } else {
            "Door closed"
        });
        ui.label(format!(
            "{} objects since last eject",
            chamber.deposit_count
        ));
    });
}

fn battery(ui: &mut egui::Ui, battery: &BatteryState) {
    let number = |value: Option<f32>, unit, scale: f32| match value {
        Some(value) => format!("{:.1}{unit}", value * scale),
        None => "not measured".into(),
    };
    ui.label(format!("Voltage: {}", number(battery.voltage, " V", 1.0)));
    ui.label(format!(
        "Charge: {}",
        number(battery.percentage, "%", 100.0)
    ));
}

/// Shows a title and the latest value, saying so if it is missing or old.
fn reading<T>(
    ui: &mut egui::Ui,
    title: &str,
    latest: Option<&Received<T>>,
    show: impl FnOnce(&mut egui::Ui, &T),
) {
    ui.group(|ui| {
        ui.set_width(ui.available_width());
        ui.strong(title);
        match latest {
            None => {
                ui.weak("No data yet");
            }
            Some(latest) => {
                let age = Instant::now().saturating_duration_since(latest.at);
                if age > OLD_AFTER {
                    ui.label(
                        RichText::new(format!("Old data, {} s ago", age.as_secs())).color(WARNING),
                    );
                }
                show(ui, &latest.value);
            }
        }
    });
}
