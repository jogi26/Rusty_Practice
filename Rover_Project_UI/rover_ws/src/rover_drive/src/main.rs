//! ROS node: subscribes to /cmd_vel, drives the motors, publishes /drive/status.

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
use r2r::{QosProfile, geometry_msgs::msg::Twist, rover_msgs::msg::DriveStatus};
use rover_drive::{
    control::{DriveConfig, DriveController, WheelSpeeds},
    motors::{Motors, SimulatedMotors},
};

/// How often the motors are updated and the timeout is checked.
const TICK: Duration = Duration::from_millis(50);

fn main() -> Result<(), Box<dyn Error>> {
    let running = Arc::new(AtomicBool::new(true));
    let handler_flag = running.clone();
    ctrlc::set_handler(move || handler_flag.store(false, Ordering::Relaxed))?;

    let mut node = r2r::Node::create(r2r::Context::create()?, "rover_drive", "")?;
    let max_wheel_speed = positive_parameter(&node, "max_wheel_speed")?;
    let controller = Rc::new(RefCell::new(DriveController::new(DriveConfig {
        wheel_separation: positive_parameter(&node, "wheel_separation")?,
        max_wheel_speed,
        command_timeout: Duration::try_from_secs_f64(positive_parameter(
            &node,
            "command_timeout",
        )?)?,
    })));

    // Keep only the newest command: an old one is never worth acting on.
    let latest_only = QosProfile::default().keep_last(1);
    let commands = node.subscribe::<Twist>("/cmd_vel", latest_only.clone())?;
    let status = node.create_publisher::<DriveStatus>("/drive/status", latest_only)?;

    let mut pool = LocalPool::new();
    let on_command = controller.clone();
    pool.spawner().spawn_local(commands.for_each(move |twist| {
        on_command
            .borrow_mut()
            .command(twist.linear.x, twist.angular.z, Instant::now());
        future::ready(())
    }))?;

    let mut motors = open_motors(&node, max_wheel_speed)?;
    let result = run(
        &running,
        &mut node,
        &mut pool,
        &controller,
        motors.as_mut(),
        &status,
    );

    // Runs after Ctrl+C, `ros2 launch` shutting down, or an error in the loop.
    motors.set(WheelSpeeds::STOPPED)?;
    result
}

fn run(
    running: &AtomicBool,
    node: &mut r2r::Node,
    pool: &mut LocalPool,
    controller: &RefCell<DriveController>,
    motors: &mut dyn Motors,
    status: &r2r::Publisher<DriveStatus>,
) -> Result<(), Box<dyn Error>> {
    let mut next_tick = Instant::now();
    while running.load(Ordering::Relaxed) {
        node.spin_once(Duration::from_millis(10));
        pool.run_until_stalled();

        let now = Instant::now();
        if now < next_tick {
            continue;
        }
        next_tick = now + TICK;

        let current = controller.borrow().current(now);
        let speeds = current.unwrap_or(WheelSpeeds::STOPPED);
        motors.set(speeds)?;
        status.publish(&DriveStatus {
            left_speed: speeds.left as f32,
            right_speed: speeds.right as f32,
            is_moving: speeds != WheelSpeeds::STOPPED,
            command_stale: current.is_none(),
        })?;
    }
    Ok(())
}

fn open_motors(node: &r2r::Node, max_wheel_speed: f64) -> Result<Box<dyn Motors>, Box<dyn Error>> {
    match parameter::<String>(node, "motor_driver")?.as_str() {
        "simulated" => Ok(Box::new(SimulatedMotors::default())),
        #[cfg(target_os = "linux")]
        "tb6612" => Ok(Box::new(rover_drive::tb6612::Tb6612::open(
            max_wheel_speed,
            parameter(node, "left_reversed")?,
            parameter(node, "right_reversed")?,
        )?)),
        other => Err(format!("motor_driver must be simulated or tb6612, got {other}").into()),
    }
}

fn positive_parameter(node: &r2r::Node, name: &str) -> Result<f64, Box<dyn Error>> {
    match parameter(node, name)? {
        value if f64::is_finite(value) && value > 0.0 => Ok(value),
        value => Err(format!("parameter {name} must be above zero, got {value}").into()),
    }
}

/// Reads a required setting from config/rover.yaml. There is no fallback value,
/// because guessing the size of the rover would make it drive wrongly.
fn parameter<T>(node: &r2r::Node, name: &str) -> Result<T, Box<dyn Error>>
where
    r2r::ParameterValue: TryInto<Option<T>, Error = r2r::WrongParameterType>,
{
    node.get_parameter::<Option<T>>(name)?.ok_or_else(|| {
        format!("parameter {name} is not set; start with the rover_bringup launch file").into()
    })
}
