//! Talks to the rover over rosbridge: JSON messages on a WebSocket.
//!
//! Everything network-related is in this file, so it can be swapped for another
//! transport (Zenoh, for example) without touching the UI.

use std::{
    io::{self, ErrorKind},
    net::{TcpStream, ToSocketAddrs},
    sync::{
        Arc, Mutex, MutexGuard,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use serde::de::DeserializeOwned;
use serde_json::{Value, json};
use tungstenite::{Message, WebSocket, http::Uri};

use crate::messages::{
    ArmCommand, ArmStatus, BatteryState, ChamberStatus, DriveCommand, DriveStatus,
};

pub type Error = Box<dyn std::error::Error + Send + Sync>;

const CMD_VEL: (&str, &str) = ("/cmd_vel", "geometry_msgs/msg/Twist");
const ARM_COMMAND: (&str, &str) = ("/arm/command", "rover_msgs/msg/ArmCommand");
const SUBSCRIPTIONS: [(&str, &str); 5] = [
    ("/arm/status", "rover_msgs/msg/ArmStatus"),
    ("/drive/status", "rover_msgs/msg/DriveStatus"),
    ("/chamber/status", "rover_msgs/msg/ChamberStatus"),
    ("/battery/drive", "sensor_msgs/msg/BatteryState"),
    ("/battery/chamber", "sensor_msgs/msg/BatteryState"),
];

/// How often a drive command is repeated. The rover stops after 0.5 s of silence.
const COMMAND_PERIOD: Duration = Duration::from_millis(100);
/// A command the UI hasn't refreshed for this long is dropped. This covers the
/// window being hidden or frozen while a key is held.
const COMMAND_EXPIRY: Duration = Duration::from_millis(300);
const PING_PERIOD: Duration = Duration::from_secs(1);
/// With no reply to pings for this long, treat the link as dead and reconnect.
const LINK_TIMEOUT: Duration = Duration::from_secs(4);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
const RETRY_DELAY: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, PartialEq)]
pub enum Link {
    Connecting,
    Connected,
    /// Not connected, trying again. Holds the reason.
    Lost(String),
}

/// A message and when it arrived, so the UI can tell when data is old.
#[derive(Debug, Clone)]
pub struct Received<T> {
    pub value: T,
    pub at: Instant,
}

#[derive(Debug, Clone)]
pub struct State {
    pub link: Link,
    pub arm: Option<Received<ArmStatus>>,
    pub drive: Option<Received<DriveStatus>>,
    pub chamber: Option<Received<ChamberStatus>>,
    pub drive_battery: Option<Received<BatteryState>>,
    pub chamber_battery: Option<Received<BatteryState>>,
    /// Last message from the rover that could not be read.
    pub problem: Option<Received<String>>,
    command: Option<(DriveCommand, Instant)>,
    arm_commands: Vec<ArmCommand>,
}

/// A connection that keeps itself alive until dropped.
pub struct Rosbridge {
    state: Arc<Mutex<State>>,
    running: Arc<AtomicBool>,
}

impl Rosbridge {
    /// `on_change` runs on the network thread whenever there is something new.
    pub fn connect(url: String, on_change: impl Fn() + Send + 'static) -> Self {
        let state = Arc::new(Mutex::new(State {
            link: Link::Connecting,
            arm: None,
            drive: None,
            chamber: None,
            drive_battery: None,
            chamber_battery: None,
            problem: None,
            command: None,
            arm_commands: Vec::new(),
        }));
        let running = Arc::new(AtomicBool::new(true));

        let (thread_state, thread_running) = (state.clone(), running.clone());
        thread::spawn(move || {
            while thread_running.load(Ordering::Relaxed) {
                if let Err(error) = run(&url, &thread_state, &thread_running, &on_change) {
                    let mut state = lock(&thread_state);
                    state.link = Link::Lost(error.to_string());
                    state.arm_commands.clear();
                    drop(state);
                    on_change();
                    thread::sleep(RETRY_DELAY);
                }
            }
        });
        Self { state, running }
    }

    pub fn state(&self) -> State {
        lock(&self.state).clone()
    }

    /// Call repeatedly while driving, and with `None` when not. Only the newest
    /// command is kept, so a slow link never builds up a queue of old ones.
    pub fn drive(&self, command: Option<DriveCommand>) {
        lock(&self.state).command = command.map(|c| (c, Instant::now()));
    }

    /// Sends one instruction to the arm. Does nothing without a connection, because
    /// an instruction that arrived later could move the arm when nobody expects it.
    pub fn arm(&self, command: ArmCommand) {
        let mut state = lock(&self.state);
        if state.link == Link::Connected {
            state.arm_commands.push(command);
        }
    }
}

impl Drop for Rosbridge {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
    }
}

/// One connection, from opening it until it fails or the app disconnects.
fn run(
    url: &str,
    state: &Mutex<State>,
    running: &AtomicBool,
    on_change: &impl Fn(),
) -> Result<(), Error> {
    let mut socket = open(url)?;
    send(
        &mut socket,
        json!({ "op": "advertise", "topic": CMD_VEL.0, "type": CMD_VEL.1 }),
    )?;
    send(
        &mut socket,
        json!({ "op": "advertise", "topic": ARM_COMMAND.0, "type": ARM_COMMAND.1 }),
    )?;
    for (topic, kind) in SUBSCRIPTIONS {
        // The rover may publish faster than anyone can read; 10 a second is plenty.
        send(
            &mut socket,
            json!({
                "op": "subscribe", "topic": topic, "type": kind,
                "throttle_rate": 100, "queue_length": 1,
            }),
        )?;
    }
    lock(state).link = Link::Connected;
    on_change();

    let mut last_heard = Instant::now();
    let mut next_ping = Instant::now();
    let mut next_command = Instant::now();
    let mut was_driving = false;

    loop {
        let now = Instant::now();
        let stopping = !running.load(Ordering::Relaxed);

        let command = match lock(state).command {
            Some((command, set_at)) if !stopping && now - set_at < COMMAND_EXPIRY => Some(command),
            _ => None,
        };
        match command {
            Some(command) if now >= next_command => {
                send(&mut socket, publish(command))?;
                next_command = now + COMMAND_PERIOD;
                was_driving = true;
            }
            // Say stop once, then go quiet so something else (Nav2) can drive.
            None if was_driving => {
                send(&mut socket, publish(DriveCommand::STOP))?;
                next_command = now;
                was_driving = false;
            }
            _ => {}
        }

        let arm_commands = std::mem::take(&mut lock(state).arm_commands);
        for command in arm_commands {
            send(
                &mut socket,
                json!({ "op": "publish", "topic": ARM_COMMAND.0, "msg": command.to_message() }),
            )?;
        }

        if stopping {
            let _ = socket.close(None);
            let _ = socket.flush();
            return Ok(());
        }
        if now >= next_ping {
            socket.send(Message::Ping(Default::default()))?;
            next_ping = now + PING_PERIOD;
        }

        match socket.read() {
            Ok(message) => {
                last_heard = Instant::now();
                if let Message::Text(text) = message {
                    let mut state = lock(state);
                    if let Err(error) = receive(&mut state, &text) {
                        state.problem = Some(Received {
                            value: error.to_string(),
                            at: Instant::now(),
                        });
                    }
                    drop(state);
                    on_change();
                }
            }
            Err(tungstenite::Error::Io(e))
                if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) =>
            {
                if last_heard.elapsed() > LINK_TIMEOUT {
                    return Err("the rover stopped responding".into());
                }
            }
            Err(error) => return Err(error.into()),
        }
    }
}

pub fn open(url: &str) -> Result<WebSocket<TcpStream>, Error> {
    let uri: Uri = url.parse()?;
    if uri.scheme_str() != Some("ws") {
        return Err("the address must start with ws://".into());
    }
    let host = uri
        .host()
        .ok_or("the address has no host name")?
        .trim_matches(['[', ']']);
    let port = uri.port_u16().unwrap_or(9090);

    let mut last_error = io::Error::new(ErrorKind::NotFound, "host name not found");
    for address in (host, port).to_socket_addrs()? {
        match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
            Ok(stream) => {
                stream.set_nodelay(true)?;
                stream.set_read_timeout(Some(CONNECT_TIMEOUT))?;
                stream.set_write_timeout(Some(CONNECT_TIMEOUT))?;
                let (socket, _) = tungstenite::client(url, stream)
                    .map_err(|e| format!("not a rosbridge server: {e}"))?;
                // From here on reads return quickly, so the loop can send commands on time.
                socket
                    .get_ref()
                    .set_read_timeout(Some(Duration::from_millis(20)))?;
                return Ok(socket);
            }
            Err(error) => last_error = error,
        }
    }
    Err(last_error.into())
}

pub fn send(socket: &mut WebSocket<TcpStream>, value: Value) -> Result<(), Error> {
    Ok(socket.send(Message::text(value.to_string()))?)
}

fn publish(command: DriveCommand) -> Value {
    json!({ "op": "publish", "topic": CMD_VEL.0, "msg": command.to_twist() })
}

fn receive(state: &mut State, text: &str) -> Result<(), Error> {
    let mut packet: Value = serde_json::from_str(text)?;
    let message = packet["msg"].take();
    match packet["op"].as_str() {
        Some("publish") => match packet["topic"].as_str() {
            Some("/arm/status") => state.arm = Some(parse(message)?),
            Some("/drive/status") => state.drive = Some(parse(message)?),
            Some("/chamber/status") => state.chamber = Some(parse(message)?),
            Some("/battery/drive") => state.drive_battery = Some(parse(message)?),
            Some("/battery/chamber") => state.chamber_battery = Some(parse(message)?),
            _ => {}
        },
        // rosbridge reports its own errors this way, e.g. an unknown message type.
        Some("status") if packet["level"] == "error" => return Err(message.to_string().into()),
        _ => {}
    }
    Ok(())
}

fn parse<T: DeserializeOwned>(message: Value) -> Result<Received<T>, Error> {
    Ok(Received {
        value: serde_json::from_value(message)?,
        at: Instant::now(),
    })
}

fn lock(state: &Mutex<State>) -> MutexGuard<'_, State> {
    state.lock().expect("the other thread panicked")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{net::TcpListener, sync::mpsc};

    /// Runs a pretend rosbridge, connects to it, and checks both directions.
    #[test]
    fn drives_and_receives_status() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("ws://{}", listener.local_addr().unwrap());
        let (tx, packets) = mpsc::channel::<Value>();
        thread::spawn(move || {
            let mut socket = tungstenite::accept(listener.accept().unwrap().0).unwrap();
            let status = json!({ "op": "publish", "topic": "/drive/status", "msg": {
                "left_speed": 0.1, "right_speed": 0.2, "is_moving": true, "command_stale": false } });
            let battery = json!({ "op": "publish", "topic": "/battery/drive", "msg": {
                "voltage": 12.1, "percentage": null, "present": true } });
            socket.send(Message::text(status.to_string())).unwrap();
            socket.send(Message::text(battery.to_string())).unwrap();
            while let Ok(message) = socket.read() {
                if let Message::Text(text) = message {
                    let _ = tx.send(serde_json::from_str(&text).unwrap());
                }
            }
        });

        let rover = Rosbridge::connect(url, || {});
        let next = || packets.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(next()["topic"], "/cmd_vel");
        assert_eq!(next()["topic"], "/arm/command");
        for (topic, _) in SUBSCRIPTIONS {
            assert_eq!(next()["topic"], topic);
        }

        // Set once and never refreshed: it must be sent, then expire into a stop.
        rover.drive(Some(DriveCommand {
            linear: 0.3,
            angular: -0.5,
        }));
        let first = next();
        assert_eq!(first["msg"]["linear"]["x"], 0.3);
        assert_eq!(first["msg"]["angular"]["z"], -0.5);
        let last = std::iter::from_fn(|| packets.recv_timeout(Duration::from_secs(1)).ok())
            .last()
            .unwrap();
        assert_eq!(last["msg"], DriveCommand::STOP.to_twist());

        rover.arm(ArmCommand::Move {
            joint: "elbow",
            degrees: -30.0,
        });
        let sent = next();
        assert_eq!(sent["topic"], "/arm/command");
        assert_eq!(
            sent["msg"],
            json!({ "action": "move", "joint": "elbow", "degrees": -30.0 })
        );

        let state = rover.state();
        assert_eq!(state.link, Link::Connected);
        assert!(state.problem.is_none());
        assert!(state.drive.unwrap().value.is_moving);
        assert_eq!(state.drive_battery.unwrap().value.percentage, None);
    }
}
