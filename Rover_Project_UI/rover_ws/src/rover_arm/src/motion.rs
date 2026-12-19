//! Moves one joint at a time, smoothly, and refuses moves that aren't safe.

use std::{collections::VecDeque, f64::consts::PI, time::Duration};

use crate::{
    joints::{Joint, Pose},
    load::{BASE_LIMIT, Signs, base_torque},
};

/// Call `Arm::tick` this often.
pub const TICK: Duration = Duration::from_millis(20);

const MAX_SPEED: f64 = 60.0; // degrees per second
const MAX_ACCELERATION: f64 = 90.0; // degrees per second squared
/// Ticks between joints when centring from an unknown position: half a second.
const CENTRE_PAUSE: u32 = 25;
/// How many points along a move are checked for base load.
const LOAD_CHECKS: u32 = 20;

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    Move { joint: Joint, degrees: f64 },
    Stop,
    Centre,
}

#[derive(Debug)]
enum Activity {
    Idle,
    /// `ticks` counts up to `total`. Counting ticks, not time, means a program that
    /// stalls for a moment carries on smoothly instead of jumping to catch up.
    Moving {
        joint: Joint,
        from: f64,
        to: f64,
        ticks: u32,
        total: u32,
    },
    /// Position unknown: send each joint to its middle in turn.
    FirstCentre {
        ticks: u32,
    },
}

pub struct Arm {
    signs: Signs,
    /// `None` until we know where the arm is.
    pose: Option<Pose>,
    activity: Activity,
    waiting: VecDeque<(Joint, f64)>,
    note: String,
}

impl Arm {
    pub fn new(pose: Option<Pose>, signs: Signs) -> Self {
        Self {
            signs,
            pose,
            activity: Activity::Idle,
            waiting: VecDeque::new(),
            note: String::new(),
        }
    }

    pub fn pose(&self) -> Option<Pose> {
        self.pose
    }

    pub fn is_moving(&self) -> bool {
        !matches!(self.activity, Activity::Idle) || !self.waiting.is_empty()
    }

    /// Why the last command was refused. Empty if it wasn't.
    pub fn note(&self) -> &str {
        &self.note
    }

    pub fn refuse(&mut self, why: impl Into<String>) {
        self.note = why.into();
    }

    pub fn command(&mut self, command: Command) {
        self.note.clear();
        if command == Command::Stop {
            self.activity = Activity::Idle;
            self.waiting.clear();
            return;
        }
        if self.is_moving() {
            return self.refuse("still moving; stop first");
        }
        match (command, self.pose) {
            (Command::Move { .. }, None) => {
                self.refuse("position unknown; support the arm and centre it first")
            }
            (Command::Move { degrees, .. }, _) if !degrees.is_finite() => {
                self.refuse("not a valid angle")
            }
            (Command::Move { joint, degrees }, Some(_)) => {
                let (low, high) = joint.limits();
                self.waiting.push_back((joint, degrees.clamp(low, high)));
            }
            (Command::Centre, Some(_)) => {
                // Fold in from the far end, and turn the base last.
                for joint in [Joint::Gripper, Joint::Elbow, Joint::Shoulder, Joint::Base] {
                    self.waiting.push_back((joint, 0.0));
                }
            }
            (Command::Centre, None) => self.activity = Activity::FirstCentre { ticks: 0 },
            (Command::Stop, _) => unreachable!("handled above"),
        }
    }

    /// Advances by one tick. Returns a joint to write and its new angle, if any.
    pub fn tick(&mut self) -> Option<(Joint, f64)> {
        if matches!(self.activity, Activity::Idle) {
            self.start_next();
        }
        match &mut self.activity {
            Activity::Idle => None,
            Activity::Moving {
                joint,
                from,
                to,
                ticks,
                total,
            } => {
                *ticks += 1;
                let progress = 0.5 - 0.5 * (PI * f64::from(*ticks) / f64::from(*total)).cos();
                let (joint, degrees) = (*joint, *from + (*to - *from) * progress);
                if ticks >= total {
                    self.activity = Activity::Idle;
                }
                self.pose = self.pose.map(|pose| pose.with(joint, degrees));
                Some((joint, degrees))
            }
            Activity::FirstCentre { ticks } => {
                let (step, pause) = (*ticks / CENTRE_PAUSE, *ticks % CENTRE_PAUSE);
                *ticks += 1;
                match Joint::ALL.get(step as usize) {
                    Some(&joint) if pause == 0 => Some((joint, 0.0)),
                    Some(_) => None,
                    None => {
                        self.pose = Some(Pose::default());
                        self.activity = Activity::Idle;
                        None
                    }
                }
            }
        }
    }

    fn start_next(&mut self) {
        let (Some((joint, to)), Some(pose)) = (self.waiting.pop_front(), self.pose) else {
            return;
        };
        let from = pose.get(joint);
        if let Err(why) = self.check_load(pose, joint, to) {
            self.waiting.clear();
            return self.refuse(why);
        }
        // Long enough that the cosine curve never passes the top speed or acceleration.
        let distance = (to - from).abs();
        let for_speed = PI * distance / (2.0 * MAX_SPEED);
        let for_acceleration = (PI * PI * distance / (2.0 * MAX_ACCELERATION)).sqrt();
        let total = (for_speed.max(for_acceleration) / TICK.as_secs_f64())
            .ceil()
            .max(1.0) as u32;
        self.activity = Activity::Moving {
            joint,
            from,
            to,
            ticks: 0,
            total,
        };
    }

    fn check_load(&self, pose: Pose, joint: Joint, to: f64) -> Result<(), String> {
        let from = pose.get(joint);
        // If the arm is already overloaded, moves that make it better must still work.
        let allowed = BASE_LIMIT.max(base_torque(&pose, &self.signs) + 1e-6);
        for step in 1..=LOAD_CHECKS {
            let degrees = from + (to - from) * f64::from(step) / f64::from(LOAD_CHECKS);
            let torque = base_torque(&pose.with(joint, degrees), &self.signs);
            if torque > allowed {
                return Err(format!(
                    "too much load on the base servo ({torque:.1} of {BASE_LIMIT:.1} N m); fold the elbow in first"
                ));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIGNS: Signs = Signs {
        base: 1.0,
        shoulder: 1.0,
        elbow: 1.0,
    };

    fn centred() -> Arm {
        Arm::new(Some(Pose::default()), SIGNS)
    }

    fn go(joint: Joint, degrees: f64) -> Command {
        Command::Move { joint, degrees }
    }

    /// Runs until the arm is idle and returns everything it wrote.
    fn finish(arm: &mut Arm) -> Vec<(Joint, f64)> {
        let mut written = Vec::new();
        for _ in 0..5000 {
            written.extend(arm.tick());
            if !arm.is_moving() {
                return written;
            }
        }
        panic!("never finished");
    }

    #[test]
    fn moves_smoothly_and_lands_on_target() {
        let mut arm = centred();
        arm.command(go(Joint::Elbow, -100.0));
        let written = finish(&mut arm);
        assert_eq!(written.last(), Some(&(Joint::Elbow, -100.0)));
        assert_eq!(arm.pose().unwrap().get(Joint::Elbow), -100.0);

        let dt = TICK.as_secs_f64();
        let angles: Vec<f64> = std::iter::once(0.0)
            .chain(written.iter().map(|w| w.1))
            .collect();
        let speeds: Vec<f64> = angles.windows(2).map(|a| (a[1] - a[0]) / dt).collect();
        assert!(speeds.iter().all(|s| s.abs() <= MAX_SPEED + 0.01));
        assert!(
            speeds
                .windows(2)
                .all(|s| ((s[1] - s[0]) / dt).abs() <= MAX_ACCELERATION + 0.1)
        );
    }

    #[test]
    fn targets_are_kept_inside_the_limits() {
        let mut arm = centred();
        arm.command(go(Joint::Gripper, 90.0));
        assert_eq!(finish(&mut arm).last(), Some(&(Joint::Gripper, 30.0)));
    }

    #[test]
    fn will_not_move_until_the_position_is_known() {
        let mut arm = Arm::new(None, SIGNS);
        arm.command(go(Joint::Base, 10.0));
        assert_eq!(arm.tick(), None);
        assert!(arm.note().contains("unknown"));

        arm.command(Command::Centre);
        let written = finish(&mut arm);
        assert_eq!(written, Joint::ALL.map(|joint| (joint, 0.0)));
        assert_eq!(arm.pose(), Some(Pose::default()));
    }

    #[test]
    fn interrupted_first_centre_leaves_position_unknown() {
        let mut arm = Arm::new(None, SIGNS);
        arm.command(Command::Centre);
        arm.tick();
        arm.command(Command::Stop);
        assert_eq!(arm.pose(), None);
        assert!(!arm.is_moving());
    }

    #[test]
    fn refuses_to_overload_the_base() {
        let mut arm = Arm::new(Some(Pose::default().with(Joint::Shoulder, 90.0)), SIGNS);
        arm.command(go(Joint::Base, 90.0));
        assert_eq!(arm.tick(), None);
        assert!(arm.note().contains("load"), "{}", arm.note());
        assert_eq!(arm.pose().unwrap().get(Joint::Base), 0.0);
    }

    #[test]
    fn an_overloaded_arm_can_still_move_to_safety() {
        let overloaded = Pose::default()
            .with(Joint::Shoulder, 90.0)
            .with(Joint::Base, 90.0);
        let mut arm = Arm::new(Some(overloaded), SIGNS);
        arm.command(go(Joint::Base, 0.0));
        finish(&mut arm);
        assert_eq!(arm.pose().unwrap().get(Joint::Base), 0.0);
    }

    #[test]
    fn stop_holds_the_arm_where_it_is() {
        let mut arm = centred();
        arm.command(go(Joint::Base, 60.0));
        for _ in 0..30 {
            arm.tick();
        }
        arm.command(Command::Stop);
        let held = arm.pose().unwrap().get(Joint::Base);
        assert!(held > 0.0 && held < 60.0);
        assert_eq!(arm.tick(), None);
        assert_eq!(arm.pose().unwrap().get(Joint::Base), held);
    }

    #[test]
    fn a_second_move_is_refused_while_moving() {
        let mut arm = centred();
        arm.command(go(Joint::Gripper, 20.0));
        arm.tick();
        arm.command(go(Joint::Base, 10.0));
        assert!(arm.note().contains("still moving"));
        finish(&mut arm);
        assert_eq!(arm.pose().unwrap().get(Joint::Base), 0.0);
    }
}
