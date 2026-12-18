//! Bounded decoder for first-person images sent by the MCP viewer.
use image::{ColorType, ImageDecoder, Limits, codecs::png::PngDecoder};
use std::io::Cursor;

pub const SIZE: (u32, u32) = (960, 540);

pub fn rgb8(png: &[u8]) -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    // Check the actual PNG header before allocating a pixel buffer. Metadata
    // on the MCP envelope alone does not establish the decoded dimensions.
    let mut limits = Limits::default();
    limits.max_image_width = Some(SIZE.0);
    limits.max_image_height = Some(SIZE.1);
    limits.max_alloc = Some(8 * 1024 * 1024);
    let decoder = PngDecoder::with_limits(Cursor::new(png), limits)?;
    if decoder.dimensions() != SIZE || decoder.color_type() != ColorType::Rgb8 {
        return Err("expected a 960 × 540 RGB8 camera frame".into());
    }
    let mut rgb = vec![0; decoder.total_bytes() as usize];
    decoder.read_image(&mut rgb)?;
    if rgb.iter().all(|&v| v == 0) {
        return Err("black onboard camera frame".into());
    }
    Ok(rgb)
}

#[cfg(test)]
mod tests {
    use super::*;
    use image::{ExtendedColorType, ImageEncoder, codecs::png::PngEncoder};

    #[test]
    fn only_a_usable_onboard_rgb_image_reaches_the_policy() {
        let encode = |width, height, color| {
            let mut png = Vec::new();
            PngEncoder::new(&mut png)
                .write_image(
                    &vec![color; (width * height * 3) as usize],
                    width,
                    height,
                    ExtendedColorType::Rgb8,
                )
                .unwrap();
            png
        };
        assert!(rgb8(b"bad png").is_err());
        assert!(rgb8(&encode(2, 2, 30)).is_err());
        assert!(rgb8(&encode(960, 540, 0)).is_err());
        let pixels = rgb8(&encode(960, 540, 30)).unwrap();
        assert_eq!(pixels.len(), 960 * 540 * 3);
        assert!(pixels.iter().all(|&v| v == 30));
    }
}
