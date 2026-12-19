//! ROS node: publishes a USB webcam on /camera/image_raw/compressed.
//!
//! The webcam already compresses each picture to JPEG. We pass those on untouched,
//! which costs the Pi almost no CPU or memory.

use std::{
    error::Error,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc::{self, RecvTimeoutError, SyncSender, TrySendError},
    },
    thread,
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use r2r::{
    QosProfile, builtin_interfaces::msg::Time, sensor_msgs::msg::CompressedImage,
    std_msgs::msg::Header,
};
use v4l::{
    Format, FourCC, buffer::Type, io::traits::CaptureStream, prelude::*, video::Capture,
    video::capture::Parameters,
};

const RETRY_DELAY: Duration = Duration::from_secs(2);
/// rosbridge silently drops messages over 1 MB.
const MAX_BYTES: usize = 900_000;

struct Camera {
    device: String,
    width: u32,
    height: u32,
    fps: u32,
}

fn main() -> Result<(), Box<dyn Error>> {
    let running = Arc::new(AtomicBool::new(true));
    let handler_flag = running.clone();
    ctrlc::set_handler(move || handler_flag.store(false, Ordering::Relaxed))?;

    let mut node = r2r::Node::create(r2r::Context::create()?, "rover_camera", "")?;
    let camera = Camera {
        device: node.get_parameter("device")?,
        width: positive(&node, "width")?,
        height: positive(&node, "height")?,
        fps: positive(&node, "fps")?,
    };
    // Best effort: if a picture is lost, the next one is more useful than a resend.
    let images = node.create_publisher::<CompressedImage>(
        "/camera/image_raw/compressed",
        QosProfile::sensor_data().keep_last(1),
    )?;

    // Waiting for the camera blocks, so it gets its own thread.
    let (sender, pictures) = mpsc::sync_channel(1);
    thread::spawn(move || {
        loop {
            // Covers a camera that is missing, busy, or unplugged while running.
            let Err(error) = capture(&camera, &sender);
            eprintln!("camera {}: {error}. Trying again", camera.device);
            thread::sleep(RETRY_DELAY);
        }
    });

    while running.load(Ordering::Relaxed) {
        node.spin_once(Duration::ZERO);
        match pictures.recv_timeout(Duration::from_millis(100)) {
            Ok(data) => images.publish(&CompressedImage {
                header: Header {
                    stamp: now()?,
                    frame_id: "camera_optical_frame".into(),
                },
                format: "jpeg".into(),
                data,
            })?,
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return Err("the camera thread stopped".into()),
        }
    }
    Ok(())
}

/// Sends pictures until something goes wrong.
fn capture(
    camera: &Camera,
    sender: &SyncSender<Vec<u8>>,
) -> Result<std::convert::Infallible, Box<dyn Error>> {
    let device = Device::with_path(&camera.device)?;
    let jpeg = FourCC::new(b"MJPG");
    // The driver picks the nearest thing it can do, so check what we actually got.
    let format = device.set_format(&Format::new(camera.width, camera.height, jpeg))?;
    if format.fourcc != jpeg {
        return Err(format!("it cannot send JPEG at {}x{}", camera.width, camera.height).into());
    }
    device.set_params(&Parameters::with_fps(camera.fps))?;
    println!(
        "camera {}: {}x{}",
        camera.device, format.width, format.height
    );

    let mut stream = MmapStream::with_buffers(&device, Type::VideoCapture, 4)?;
    stream.set_timeout(Duration::from_secs(2));
    loop {
        let (buffer, info) = stream.next()?;
        // The buffer is bigger than the picture; only the first part is filled.
        let picture = buffer.get(..info.bytesused as usize).unwrap_or_default();
        // USB glitches can produce cut-off pictures. A JPEG always starts like this.
        if !picture.starts_with(&[0xFF, 0xD8]) {
            continue;
        }
        if picture.len() > MAX_BYTES {
            return Err(format!(
                "pictures are too big ({} bytes); use a smaller size",
                picture.len()
            )
            .into());
        }
        // If the last picture is still waiting, drop this one instead of falling behind.
        if let Err(TrySendError::Disconnected(_)) = sender.try_send(picture.to_vec()) {
            return Err("the node has stopped".into());
        }
    }
}

fn positive(node: &r2r::Node, name: &str) -> Result<u32, Box<dyn Error>> {
    let value: i64 = node.get_parameter(name)?;
    match u32::try_from(value) {
        Ok(value) if value > 0 => Ok(value),
        _ => Err(format!("parameter {name} must be above zero, got {value}").into()),
    }
}

fn now() -> Result<Time, Box<dyn Error>> {
    let since_1970 = SystemTime::now().duration_since(UNIX_EPOCH)?;
    Ok(Time {
        sec: since_1970.as_secs() as i32,
        nanosec: since_1970.subsec_nanos(),
    })
}
