//! Live video from the rover.
//!
//! This uses its own connection, so a slow picture can never hold up a drive command.

use std::{
    io::ErrorKind,
    sync::{
        Arc, Mutex, MutexGuard,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use eframe::egui::ColorImage;
use serde::Deserialize;
use serde_json::json;
use tungstenite::Message;
use zune_jpeg::{
    JpegDecoder,
    zune_core::{bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions},
};

use crate::rosbridge::{Error, open, send};

const TOPIC: &str = "/camera/image_raw/compressed";
const PING_PERIOD: Duration = Duration::from_secs(1);
/// Longer than for driving: pictures queue ahead of ping replies on a slow link.
const LINK_TIMEOUT: Duration = Duration::from_secs(8);
const RETRY_DELAY: Duration = Duration::from_secs(1);

#[derive(Default)]
struct Shared {
    /// The newest picture, until the UI takes it.
    picture: Option<ColorImage>,
    last_picture: Option<Instant>,
    problem: Option<String>,
}

/// A video connection that keeps itself alive until dropped.
pub struct Video {
    shared: Arc<Mutex<Shared>>,
    running: Arc<AtomicBool>,
}

impl Video {
    /// `on_picture` runs on the video thread for each new picture.
    pub fn connect(url: String, on_picture: impl Fn() + Send + 'static) -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let running = Arc::new(AtomicBool::new(true));
        let (thread_shared, thread_running) = (shared.clone(), running.clone());
        thread::spawn(move || {
            while thread_running.load(Ordering::Relaxed) {
                if let Err(error) = run(&url, &thread_shared, &thread_running, &on_picture) {
                    lock(&thread_shared).problem = Some(error.to_string());
                    thread::sleep(RETRY_DELAY);
                }
            }
        });
        Self { shared, running }
    }

    /// The newest picture, if there is one the UI hasn't had yet.
    pub fn take_picture(&self) -> Option<ColorImage> {
        lock(&self.shared).picture.take()
    }

    /// How long ago the last picture arrived.
    pub fn age(&self) -> Option<Duration> {
        lock(&self.shared).last_picture.map(|at| at.elapsed())
    }

    pub fn problem(&self) -> Option<String> {
        lock(&self.shared).problem.clone()
    }
}

impl Drop for Video {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
    }
}

fn run(
    url: &str,
    shared: &Mutex<Shared>,
    running: &AtomicBool,
    on_picture: &impl Fn(),
) -> Result<(), Error> {
    let mut socket = open(url)?;
    // CBOR sends the picture as plain bytes. JSON would make it a third bigger.
    send(
        &mut socket,
        json!({
            "op": "subscribe", "topic": TOPIC, "type": "sensor_msgs/msg/CompressedImage",
            "compression": "cbor", "throttle_rate": 100, "queue_length": 1,
        }),
    )?;
    lock(shared).problem = None;

    let mut last_heard = Instant::now();
    let mut next_ping = Instant::now();
    let mut newest = None;
    while running.load(Ordering::Relaxed) {
        let now = Instant::now();
        if now >= next_ping {
            socket.send(Message::Ping(Default::default()))?;
            next_ping = now + PING_PERIOD;
        }
        match socket.read() {
            Ok(message) => {
                last_heard = Instant::now();
                if let Message::Binary(bytes) = message {
                    newest = Some(bytes);
                }
            }
            // Nothing more is waiting, so `newest` really is the newest. Skipping the
            // others is what stops the picture falling further and further behind.
            Err(tungstenite::Error::Io(e))
                if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) =>
            {
                if let Some(bytes) = newest.take() {
                    let decoded = decode(&bytes);
                    let mut shared = lock(shared);
                    match decoded {
                        Ok(picture) => {
                            shared.picture = Some(picture);
                            shared.last_picture = Some(Instant::now());
                            shared.problem = None;
                        }
                        Err(error) => shared.problem = Some(format!("unreadable picture: {error}")),
                    }
                    drop(shared);
                    on_picture();
                }
                if last_heard.elapsed() > LINK_TIMEOUT {
                    return Err("the video stopped responding".into());
                }
            }
            Err(error) => return Err(error.into()),
        }
    }
    let _ = socket.close(None);
    let _ = socket.flush();
    Ok(())
}

/// A rosbridge "publish" packet holding a sensor_msgs/CompressedImage.
#[derive(Deserialize)]
struct Packet {
    msg: CompressedImage,
}

#[derive(Deserialize)]
struct CompressedImage {
    #[serde(with = "serde_bytes")]
    data: Vec<u8>,
}

fn decode(packet: &[u8]) -> Result<ColorImage, Error> {
    let packet: Packet = ciborium::from_reader(packet)?;
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut jpeg = JpegDecoder::new_with_options(ZCursor::new(packet.msg.data), options);
    let pixels = jpeg.decode().map_err(|e| format!("{e:?}"))?;
    let (width, height) = jpeg.dimensions().ok_or("no size")?;
    // `from_rgb` panics if these don't match.
    if pixels.len() != width * height * 3 {
        return Err("wrong amount of data".into());
    }
    Ok(ColorImage::from_rgb([width, height], &pixels))
}

fn lock(shared: &Mutex<Shared>) -> MutexGuard<'_, Shared> {
    shared.lock().expect("the other thread panicked")
}

#[cfg(test)]
mod tests {
    use super::*;
    use ciborium::cbor;
    use std::net::TcpListener;

    /// A 16 x 8 picture, solid red.
    const JPEG: &[u8] = include_bytes!("../tests/red_16x8.jpg");

    fn packet(data: &[u8]) -> Vec<u8> {
        let packet = cbor!({
            "op" => "publish",
            "topic" => TOPIC,
            "msg" => {
                "header" => { "stamp" => { "sec" => 1, "nanosec" => 2 }, "frame_id" => "camera" },
                "format" => "jpeg",
                "data" => ciborium::Value::Bytes(data.to_vec()),
            },
        });
        let mut bytes = Vec::new();
        ciborium::into_writer(&packet.unwrap(), &mut bytes).unwrap();
        bytes
    }

    #[test]
    fn damaged_pictures_are_errors_not_crashes() {
        assert!(decode(b"nonsense").is_err());
        assert!(decode(&packet(b"not a jpeg")).is_err());
        assert!(decode(&packet(&JPEG[..40])).is_err());
    }

    #[test]
    fn shows_pictures_from_the_rover() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("ws://{}", listener.local_addr().unwrap());
        thread::spawn(move || {
            let mut socket = tungstenite::accept(listener.accept().unwrap().0).unwrap();
            let request = socket.read().unwrap().into_text().unwrap();
            assert!(request.contains("\"cbor\""));
            socket.send(Message::binary(packet(JPEG))).unwrap();
            while socket.read().is_ok() {}
        });

        let video = Video::connect(url, || {});
        let give_up = Instant::now() + Duration::from_secs(3);
        let picture = loop {
            if let Some(picture) = video.take_picture() {
                break picture;
            }
            assert!(
                Instant::now() < give_up,
                "no picture: {:?}",
                video.problem()
            );
            thread::sleep(Duration::from_millis(10));
        };
        assert_eq!(picture.resolution(), [16, 8]);
        let [red, green, _, _] = picture.pixels()[0].to_array();
        assert!(red > 240 && green < 20, "red {red}, green {green}");
        assert!(video.take_picture().is_none());
    }
}
