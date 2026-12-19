//! ROS node: follows /arm/command, moves the servos, publishes /arm/status.

use std::{
    cell::RefCell,
    error::Error,
    rc::Rc,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

use futures::{StreamExt, executor::LocalPool, future, task::LocalSpawnExt};
use r2r::{
    QosProfile,
    rover_msgs::msg::{ArmCommand, ArmStatus},
};
use rover_arm::{
    joints::{Joint, SERVO_NAMES, Trim},
    load::Signs,
    motion::{Arm, Command, TICK},
    servos::{Servos, SimulatedServos},
};

const STATUS_PERIOD: Duration = Duration::from_millis(100);

fn main() -> Result<(), Box<dyn Error>> {
    let running = Arc::new(AtomicBool::new(true));
    let handler_flag = running.clone();
    ctrlc::set_handler(move || handler_flag.store(false, Ordering::Relaxed))?;

    let mut node = r2r::Node::create(r2r::Context::create()?, "rover_arm", "")?;
    let mut trim = Trim::default();
    for (name, value) in SERVO_NAMES.iter().zip(&mut trim.0) {
        *value = parameter(&node, &format!("trim_{name}"))?;
    }
    let signs = Signs {
        base: sign(&node, "sign_base")?,
        shoulder: sign(&node, "sign_shoulder")?,
        elbow: sign(&node, "sign_elbow")?,
    };

    let mut servos = open_servos(&node)?;
    let pose = servos.held_angles()?.and_then(|angles| trim.pose(&angles));
    println!("arm position at start: {pose:?}");
    let arm = Rc::new(RefCell::new(Arm::new(pose, signs)));

    let commands =
        node.subscribe::<ArmCommand>("/arm/command", QosProfile::default().keep_last(10))?;
    let status =
        node.create_publisher::<ArmStatus>("/arm/status", QosProfile::default().keep_last(1))?;
    let mut pool = LocalPool::new();
    let on_command = arm.clone();
    pool.spawner()
        .spawn_local(commands.for_each(move |message| {
            let mut arm = on_command.borrow_mut();
            match read_command(&message) {
                Some(command) => arm.command(command),
                None => arm.refuse(format!(
                    "unknown instruction {:?} {:?}",
                    message.action, message.joint
                )),
            }
            future::ready(())
        }))?;

    let mut next_tick = Instant::now();
    let mut next_status = Instant::now();
    while running.load(Ordering::Relaxed) {
        node.spin_once(next_tick.saturating_duration_since(Instant::now()));
        pool.run_until_stalled();
        let now = Instant::now();
        if now >= next_tick {
            next_tick = now + TICK;
            let step = arm.borrow_mut().tick();
            if let Some((joint, degrees)) = step {
                for (servo, angle) in trim.servo_angles(joint, degrees) {
                    if let Err(error) = servos.set(servo, angle) {
                        // Stop here but stay running, so the app can show why. The
                        // board goes on holding the arm by itself.
                        let mut arm = arm.borrow_mut();
                        arm.command(Command::Stop);
                        arm.refuse(format!("the servo board did not answer: {error}"));
                        break;
                    }
                }
            }
        }
        if now >= next_status {
            next_status = now + STATUS_PERIOD;
            status.publish(&describe(&arm.borrow()))?;
        }
    }
    // The servos are left holding. Switching them off would drop the arm.
    Ok(())
}

fn read_command(message: &ArmCommand) -> Option<Command> {
    match message.action.as_str() {
        "stop" => Some(Command::Stop),
        "centre" => Some(Command::Centre),
        "move" => {
            let joint = Joint::from_name(&message.joint)?;
            Some(Command::Move {
                joint,
                degrees: f64::from(message.degrees),
            })
        }
        _ => None,
    }
}

fn describe(arm: &Arm) -> ArmStatus {
    let pose = arm.pose().unwrap_or_default();
    ArmStatus {
        position_known: arm.pose().is_some(),
        moving: arm.is_moving(),
        base: pose.get(Joint::Base) as f32,
        shoulder: pose.get(Joint::Shoulder) as f32,
        elbow: pose.get(Joint::Elbow) as f32,
        gripper: pose.get(Joint::Gripper) as f32,
        note: arm.note().into(),
    }
}

fn open_servos(node: &r2r::Node) -> Result<Box<dyn Servos>, Box<dyn Error>> {
    match parameter::<String>(node, "servo_driver")?.as_str() {
        "simulated" => Ok(Box::new(SimulatedServos::default())),
        #[cfg(target_os = "linux")]
        "pca9685" => {
            let bus: String = parameter(node, "i2c_bus")?;
            let oscillator_hz: f64 = parameter(node, "oscillator_hz")?;
            if !(20e6..=30e6).contains(&oscillator_hz) {
                return Err(format!(
                    "oscillator_hz should be near 25000000.0, got {oscillator_hz}"
                )
                .into());
            }
            Ok(Box::new(rover_arm::pca9685::Pca9685::open(
                &bus,
                oscillator_hz,
            )?))
        }
        other => Err(format!("servo_driver must be simulated or pca9685, got {other}").into()),
    }
}

fn sign(node: &r2r::Node, name: &str) -> Result<f64, Box<dyn Error>> {
    match parameter(node, name)? {
        value if value == 1.0 || value == -1.0 => Ok(value),
        value => Err(format!("parameter {name} must be 1.0 or -1.0, got {value}").into()),
    }
}

/// Reads a required setting from config/rover.yaml.
fn parameter<T>(node: &r2r::Node, name: &str) -> Result<T, Box<dyn Error>>
where
    r2r::ParameterValue: TryInto<Option<T>, Error = r2r::WrongParameterType>,
{
    node.get_parameter::<Option<T>>(name)?.ok_or_else(|| {
        format!("parameter {name} is not set; start with the rover_bringup launch file").into()
    })
}
