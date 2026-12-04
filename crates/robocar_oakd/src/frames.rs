//! Conversion from DepthAI frames to sensor_msgs/Image.

use depthai::common::ImageFrameType;
use ros_env::sensor_msgs::msg::Image;

/// ROS encoding and bytes per pixel for the packed formats the node requests.
pub fn encoding(fmt: ImageFrameType) -> Option<(&'static str, u32)> {
    Some(match fmt {
        ImageFrameType::RGB888i => ("rgb8", 3),
        ImageFrameType::BGR888i => ("bgr8", 3),
        ImageFrameType::GRAY8 | ImageFrameType::RAW8 => ("mono8", 1),
        // Stereo depth: little-endian u16 millimetres.
        ImageFrameType::RAW16 => ("16UC1", 2),
        _ => return None,
    })
}

pub fn to_image(
    fmt: Option<ImageFrameType>,
    width: u32,
    height: u32,
    data: Vec<u8>,
    frame_id: &str,
) -> Result<Image, String> {
    let fmt = fmt.ok_or("frame of unknown type")?;
    let (enc, bpp) = encoding(fmt).ok_or_else(|| format!("unsupported frame type {fmt:?}"))?;
    let step = width * bpp;
    let need = step as usize * height as usize;
    if data.len() < need {
        return Err(format!("{fmt:?} {width}x{height}: {} bytes, expected {need}", data.len()));
    }
    let mut data = data;
    data.truncate(need);
    Ok(Image {
        header: robocar_nodes::header(frame_id),
        height,
        width,
        encoding: enc.to_string(),
        is_bigendian: 0,
        step,
        data,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rgb_and_depth() {
        let img = to_image(Some(ImageFrameType::RGB888i), 4, 2, vec![0; 24], "f").unwrap();
        assert_eq!((img.encoding.as_str(), img.step, img.data.len()), ("rgb8", 12, 24));
        let d = to_image(Some(ImageFrameType::RAW16), 4, 2, vec![0; 20], "f").unwrap();
        assert_eq!((d.encoding.as_str(), d.step, d.data.len()), ("16UC1", 8, 16));
        assert_eq!(d.header.frame_id, "f");
    }

    #[test]
    fn rejects_short_and_unknown() {
        assert!(to_image(Some(ImageFrameType::RGB888i), 4, 2, vec![0; 23], "f").is_err());
        assert!(to_image(Some(ImageFrameType::NV12), 4, 2, vec![0; 48], "f").is_err());
        assert!(to_image(None, 4, 2, vec![0; 48], "f").is_err());
    }
}
