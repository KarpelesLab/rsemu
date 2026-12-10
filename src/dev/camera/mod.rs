//! CMOS camera sensors on SCCB and a parallel DVP port, fed with frames the
//! host supplies.
//!
//! The QR-code camera of an air-gapped wallet: Foundation's Passport carries an
//! OmniVision OVM7690 CameraCube on its STM32H7's DCMI, Blockstream's Jade a
//! GalaxyCore GC0308 on an ESP32, and Krux an OV7740, OV2640, GC0328 or GC2145
//! on a Kendryte K210's DVP. A PSBT reaches those devices as a QR code held in
//! front of the lens, so emulating one end to end needs a camera — and the
//! picture in front of the lens is a host input like a keystroke.
//!
//! # The three seams
//!
//! ```text
//!   host ── camera:<name> ──► Scene ──► camera.sensor ──► DvpPort ──► st.dcmi
//!          (record/replay)    (what the   (SCCB register   (named      (or any other
//!                              lens sees)  map per model)   rendezvous) parallel receiver)
//! ```
//!
//! * **[`scene`]** is the host's end: a named host object holding the
//!   [`Image`] in front of the lens. It is a *door* in the record/replay sense
//!   ([`crate::core::record`]): a new picture crosses into the machine as a
//!   recorded `(instant, payload)` on the channel `camera:<name>`, so a
//!   scripted run that shows a QR code at some instant replays bit for bit.
//!   A picture is a level, like a finger on a touch panel: it stays until the
//!   next one, and it is saved with the sensor so a rewind restores it.
//! * **`camera.sensor`** ([`sensor`]) is the part: an I²C/SCCB target with
//!   the register map of one [`Model`], its `pwdn` and `resetb` pins, and a
//!   conversion of the scene into the bytes the part would drive onto its
//!   data bus in the format, size and orientation the registers select.
//! * **[`dvp`]** is the typed parallel port — not pins. A receiver asks
//!   [`CameraSensor::frame`] for the next frame at its own frame boundary and
//!   gets a [`DvpFrame`]: the active lines as samples, plus the timing and
//!   polarities the receiver needs to decide what it would have latched.
//!   Nothing observes `PCLK` edges one by one, so nothing is modelled at that
//!   grain; the receiver schedules the frame on its own clock, which is the
//!   pixel clock (`st.dcmi`'s module documentation has the timeline).
//!
//! # What the sensor converts, and what it never does
//!
//! The host hands over RGB888, 8-bit grey, or a JPEG byte stream
//! ([`Image`]). The scene is stretched over the part's whole pixel array;
//! the sensor's scaler takes its input window of the array ([`Crop`], where
//! a model decodes one — otherwise the whole array) and scales it to the
//! output size by **area averaging**: each output pixel is the mean of the
//! scene over its exact footprint, fractional edges weighted, as the optics
//! and the scaler of a real part integrate light. Nearest neighbour would
//! drop and double scene columns, and a dense QR code whose modules land
//! 2.75 pixels wide comes out as an irregular mix of 2- and 3-pixel modules
//! no decoder reads. The arithmetic is integer fixed point throughout. The
//! sensor then applies mirror and flip, and emits YUV 4:2:2 in any of its four byte orders, RGB565, Y8, or 8/10-bit
//! Bayer RAW, using ITU-R BT.601's integer studio-swing equations for the
//! luma and chroma (Recommendation BT.601-7, §2.5.1, the 8-bit coefficients
//! rounded as written there). **A JPEG is passed through, never encoded**: a
//! sensor in JPEG mode (the OV2640's `IMAGE_MODE.JPEG`) outputs the host's
//! bytes when the scene is a JPEG and an empty frame when it is not, and a
//! sensor in a raw or YUV mode facing a JPEG scene sees mid-grey, because
//! nothing here decodes one either.
//!
//! [`Image::from_png`] (feature `camera-png`) loads a still PNG through the
//! permitted `oxideav-png`, so a test or a front end can put a QR code
//! rendered to a PNG in front of the lens.
//!
//! # Not modelled
//!
//! Exposure, gain and white balance (a scene is what it is; the AE/AWB
//! registers are storage and the issue asks for plausible constants, which is
//! what the defaults are), the sensors' PLLs and clock dividers (the receiver's
//! clock domain *is* the pixel clock — see `st.dcmi`), and MIPI CSI. Most of a
//! vendor init table is opaque writes: stored, read back, and decoded only for
//! format, size, orientation, sync polarity, blanking, test pattern and
//! standby, per model.
//!
//! No emulator source and no operating-system driver of any licence was
//! consulted. Each model's file names its sources.

use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::error::{Error, Result};

pub mod dvp;
pub mod scene;
pub mod sensor;

mod scale;

mod gc0308;
mod gc0328;
mod gc2145;
mod ov2640;
mod ov7740;
mod ovm7690;

pub use dvp::{CameraSensor, DvpFrame, DvpTiming};
pub use sensor::{CLASS, CLASS_NAME, Sensor};

// ---------------------------------------------------------------------------
// models
// ---------------------------------------------------------------------------

/// Which part a `camera.sensor` is.
///
/// A selector: new parts are appended, never inserted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[non_exhaustive]
pub enum Model {
    /// OmniVision OVM7690, the 640×480 CameraCube (Foundation Passport).
    Ovm7690,
    /// OmniVision OV7740, 656×488 (Krux on the Maix boards).
    Ov7740,
    /// OmniVision OV2640, 1600×1200 with a JPEG engine (Krux, ESP32 boards).
    Ov2640,
    /// GalaxyCore GC0308, 640×480 (Blockstream Jade).
    Gc0308,
    /// GalaxyCore GC0328, 640×480 (Krux on the Maix Amigo and Dock).
    Gc0328,
    /// GalaxyCore GC2145, 1600×1200 (Krux on the Yahboom and WonderMV).
    Gc2145,
}

impl Model {
    /// Every model, in declaration order.
    pub const ALL: [Model; 6] = [
        Model::Ovm7690,
        Model::Ov7740,
        Model::Ov2640,
        Model::Gc0308,
        Model::Gc0328,
        Model::Gc2145,
    ];

    /// The name a machine file writes for `model`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Model::Ovm7690 => "ovm7690",
            Model::Ov7740 => "ov7740",
            Model::Ov2640 => "ov2640",
            Model::Gc0308 => "gc0308",
            Model::Gc0328 => "gc0328",
            Model::Gc2145 => "gc2145",
        }
    }

    /// The model a machine file's `model` names.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] naming the models there are.
    pub fn parse(name: &str) -> Result<Model> {
        Model::ALL
            .into_iter()
            .find(|m| m.name() == name)
            .ok_or_else(|| {
                Error::Property(alloc::format!(
                    "model: `{name}` is not a sensor this tree models: one of {}",
                    MODEL_NAMES.join(", ")
                ))
            })
    }

    /// The seven-bit SCCB address the part answers at.
    #[must_use]
    pub fn address(self) -> u8 {
        self.spec().address
    }

    /// The chip identifier the part reports, as its ID registers read it,
    /// most significant byte first.
    #[must_use]
    pub fn chip_id(self) -> u32 {
        self.spec().chip_id
    }

    pub(crate) fn spec(self) -> &'static sensor::Spec {
        match self {
            Model::Ovm7690 => &ovm7690::SPEC,
            Model::Ov7740 => &ov7740::SPEC,
            Model::Ov2640 => &ov2640::SPEC,
            Model::Gc0308 => &gc0308::SPEC,
            Model::Gc0328 => &gc0328::SPEC,
            Model::Gc2145 => &gc2145::SPEC,
        }
    }
}

/// The names [`Model::parse`] accepts, for the schema.
pub const MODEL_NAMES: [&str; 6] = ["ovm7690", "ov7740", "ov2640", "gc0308", "gc0328", "gc2145"];

// ---------------------------------------------------------------------------
// output formats
// ---------------------------------------------------------------------------

/// The order of the four bytes that carry two YUV 4:2:2 pixels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum YuvOrder {
    /// `Y0 Cb Y1 Cr`.
    Yuyv,
    /// `Y0 Cr Y1 Cb`.
    Yvyu,
    /// `Cb Y0 Cr Y1`.
    Uyvy,
    /// `Cr Y0 Cb Y1`.
    Vyuy,
}

/// The colour filter array a RAW output samples, named by its first two rows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Bayer {
    /// `B G` over `G R`.
    Bggr,
    /// `G B` over `R G`.
    Gbrg,
    /// `G R` over `B G`.
    Grbg,
    /// `R G` over `G B`.
    Rggb,
}

/// What a sensor drives onto its data bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PixelFormat {
    /// YUV 4:2:2, two bytes a pixel.
    Yuv422(YuvOrder),
    /// RGB565, two bytes a pixel, high byte first unless `swap`.
    Rgb565 {
        /// Low byte first.
        swap: bool,
    },
    /// Luma only, a byte a pixel.
    Y8,
    /// 8-bit Bayer RAW, a byte a pixel.
    Raw8(Bayer),
    /// 10-bit Bayer RAW, a 10-bit sample a pixel on a 10-bit bus.
    Raw10(Bayer),
    /// A JPEG byte stream: the host's, passed through.
    Jpeg,
}

impl PixelFormat {
    /// Bus samples per pixel (`PCLK`s a pixel takes).
    #[must_use]
    pub const fn samples_per_pixel(self) -> u32 {
        match self {
            // A JPEG line is sent in chunks of a YUV line's length.
            PixelFormat::Yuv422(_) | PixelFormat::Rgb565 { .. } | PixelFormat::Jpeg => 2,
            _ => 1,
        }
    }

    /// The data bus width the format needs.
    #[must_use]
    pub const fn bus_bits(self) -> u8 {
        match self {
            PixelFormat::Raw10(_) => 10,
            _ => 8,
        }
    }
}

// ---------------------------------------------------------------------------
// the host's picture
// ---------------------------------------------------------------------------

/// What a host picture's pixels are.
#[derive(Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum ImageData {
    /// Packed `R G B`, three bytes a pixel, rows top to bottom.
    Rgb888(Vec<u8>),
    /// One byte of grey a pixel.
    Gray8(Vec<u8>),
    /// A JPEG file's bytes, passed through to a sensor in JPEG mode.
    Jpeg(Vec<u8>),
}

impl fmt::Debug for ImageData {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (kind, len) = match self {
            ImageData::Rgb888(d) => ("Rgb888", d.len()),
            ImageData::Gray8(d) => ("Gray8", d.len()),
            ImageData::Jpeg(d) => ("Jpeg", d.len()),
        };
        write!(f, "{kind}({len} bytes)")
    }
}

/// A still picture in front of the lens, as the host supplies it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Image {
    width: u32,
    height: u32,
    data: ImageData,
}

/// The largest side an [`Image`] may have: far beyond any sensor here, and
/// small enough that a hostile recording cannot ask for gigabytes.
pub const MAX_SIDE: u32 = 8192;

/// An image the host handed over that cannot be one.
fn image_error(message: alloc::string::String) -> Error {
    Error::Config {
        at: alloc::string::String::from("camera image"),
        message,
    }
}

/// Payload tags of [`Image::encode`].
const TAG_RGB888: u8 = 1;
const TAG_GRAY8: u8 = 2;
const TAG_JPEG: u8 = 3;

impl Image {
    fn checked(width: u32, height: u32, data: ImageData) -> Result<Image> {
        let bad = |m: &str| Err(image_error(alloc::format!("a camera image {m}")));
        if !matches!(data, ImageData::Jpeg(_))
            && (width == 0 || height == 0 || width > MAX_SIDE || height > MAX_SIDE)
        {
            return bad(&alloc::format!(
                "of {width}x{height} pixels; each side must be 1 to {MAX_SIDE}"
            ));
        }
        let pixels = u64::from(width) * u64::from(height);
        match &data {
            ImageData::Rgb888(d) if d.len() as u64 != pixels * 3 => {
                return bad("whose RGB888 data is not three bytes a pixel");
            }
            ImageData::Gray8(d) if d.len() as u64 != pixels => {
                return bad("whose grey data is not a byte a pixel");
            }
            _ => {}
        }
        Ok(Image {
            width,
            height,
            data,
        })
    }

    /// A packed RGB888 picture.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if a side is zero or above [`MAX_SIDE`], or `rgb` is
    /// not `3 × width × height` bytes.
    pub fn rgb888(width: u32, height: u32, rgb: Vec<u8>) -> Result<Image> {
        Image::checked(width, height, ImageData::Rgb888(rgb))
    }

    /// An 8-bit grey picture — what a rendered QR code is.
    ///
    /// # Errors
    ///
    /// As [`Image::rgb888`], with a byte a pixel.
    pub fn gray8(width: u32, height: u32, grey: Vec<u8>) -> Result<Image> {
        Image::checked(width, height, ImageData::Gray8(grey))
    }

    /// A JPEG byte stream, to be passed through untouched by a sensor in JPEG
    /// mode. The size is the host's statement of it and is not checked
    /// against the stream, which nothing here parses.
    #[must_use]
    pub fn jpeg(width: u32, height: u32, bytes: Vec<u8>) -> Image {
        Image {
            width,
            height,
            data: ImageData::Jpeg(bytes),
        }
    }

    /// Decode a PNG into an RGB888 picture (alpha dropped).
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if the bytes are not a PNG the decoder accepts, or
    /// the picture is out of [`Image::rgb888`]'s bounds.
    #[cfg(feature = "camera-png")]
    #[cfg_attr(docsrs, doc(cfg(feature = "camera-png")))]
    pub fn from_png(bytes: &[u8]) -> Result<Image> {
        let rgb = oxideav_png::decode_rgb8(bytes)
            .map_err(|e| image_error(alloc::format!("a camera image is not a usable PNG: {e}")))?;
        Image::rgb888(rgb.width, rgb.height, rgb.data)
    }

    /// Width in pixels.
    #[must_use]
    pub fn width(&self) -> u32 {
        self.width
    }

    /// Height in pixels.
    #[must_use]
    pub fn height(&self) -> u32 {
        self.height
    }

    /// The pixels.
    #[must_use]
    pub fn data(&self) -> &ImageData {
        &self.data
    }

    /// The JPEG stream, if this is one.
    #[must_use]
    pub fn jpeg_bytes(&self) -> Option<&[u8]> {
        match &self.data {
            ImageData::Jpeg(b) => Some(b),
            _ => None,
        }
    }

    /// The pixel at `(x, y)` as `(R, G, B)`. A JPEG has no pixels anyone here
    /// can see, and reads mid-grey.
    #[must_use]
    pub fn rgb_at(&self, x: u32, y: u32) -> (u8, u8, u8) {
        let i = (y as usize) * (self.width as usize) + x as usize;
        match &self.data {
            ImageData::Rgb888(d) => (d[i * 3], d[i * 3 + 1], d[i * 3 + 2]),
            ImageData::Gray8(d) => (d[i], d[i], d[i]),
            ImageData::Jpeg(_) => (128, 128, 128),
        }
    }

    /// The image as a record/replay payload: a tag byte (1 RGB888, 2 grey,
    /// 3 JPEG), the width and height as little-endian `u32`s, then the data.
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let (tag, data) = match &self.data {
            ImageData::Rgb888(d) => (TAG_RGB888, d),
            ImageData::Gray8(d) => (TAG_GRAY8, d),
            ImageData::Jpeg(d) => (TAG_JPEG, d),
        };
        let mut out = Vec::with_capacity(9 + data.len());
        out.push(tag);
        out.extend_from_slice(&self.width.to_le_bytes());
        out.extend_from_slice(&self.height.to_le_bytes());
        out.extend_from_slice(data);
        out
    }

    /// The inverse of [`Image::encode`].
    ///
    /// # Errors
    ///
    /// [`Error::Config`] on an unknown tag, a short header, or data of the
    /// wrong length.
    pub fn decode(payload: &[u8]) -> Result<Image> {
        if payload.len() < 9 {
            return Err(image_error(alloc::string::String::from(
                "a camera image payload shorter than its header",
            )));
        }
        let width = u32::from_le_bytes([payload[1], payload[2], payload[3], payload[4]]);
        let height = u32::from_le_bytes([payload[5], payload[6], payload[7], payload[8]]);
        let data = payload[9..].to_vec();
        match payload[0] {
            TAG_RGB888 => Image::rgb888(width, height, data),
            TAG_GRAY8 => Image::gray8(width, height, data),
            TAG_JPEG => Ok(Image::jpeg(width, height, data)),
            tag => Err(image_error(alloc::format!(
                "a camera image payload with the unknown tag {tag}"
            ))),
        }
    }
}

// ---------------------------------------------------------------------------
// conversion
// ---------------------------------------------------------------------------

/// BT.601 studio-swing luma of an 8-bit RGB triple: `16 + (66R + 129G + 25B +
/// 128) / 256` (ITU-R BT.601-7 §2.5.1, the 8-bit integer form).
#[must_use]
pub fn luma(r: u8, g: u8, b: u8) -> u8 {
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    (16 + ((66 * r + 129 * g + 25 * b + 128) >> 8)) as u8
}

/// BT.601 blue-difference chroma: `128 + (-38R - 74G + 112B + 128) / 256`.
#[must_use]
pub fn chroma_b(r: u8, g: u8, b: u8) -> u8 {
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    (128 + ((-38 * r - 74 * g + 112 * b + 128) >> 8)).clamp(0, 255) as u8
}

/// BT.601 red-difference chroma: `128 + (112R - 94G - 18B + 128) / 256`.
#[must_use]
pub fn chroma_r(r: u8, g: u8, b: u8) -> u8 {
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    (128 + ((112 * r - 94 * g - 18 * b + 128) >> 8)).clamp(0, 255) as u8
}

/// The eight bars of the colour-bar test pattern, left to right: white,
/// yellow, cyan, green, magenta, red, blue, black — the conventional order of
/// a 100 % bar chart. What a part's own pattern looks like in detail is not
/// documented by any of the datasheets here; this one is recognisable and is
/// the same for every model.
pub const COLOUR_BARS: [(u8, u8, u8); 8] = [
    (255, 255, 255),
    (255, 255, 0),
    (0, 255, 255),
    (0, 255, 0),
    (255, 0, 255),
    (255, 0, 0),
    (0, 0, 255),
    (0, 0, 0),
];

/// Where a sensor's scaler takes its input: a window of the pixel array the
/// scene is stretched over.
///
/// The scene fills the whole `array_width × array_height` array; the
/// `width × height` window from `(x, y)` is what the scaler scales to the
/// output size. A window reaching past the array is pulled back inside it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Crop {
    /// The pixel array's width.
    pub array_width: u32,
    /// The pixel array's height.
    pub array_height: u32,
    /// The window's left edge, in array pixels.
    pub x: u32,
    /// The window's top edge, in array pixels.
    pub y: u32,
    /// The window's width, in array pixels.
    pub width: u32,
    /// The window's height, in array pixels.
    pub height: u32,
}

impl Crop {
    /// The window `width × height` from `(x, y)` of an
    /// `array_width × array_height` array.
    #[must_use]
    pub fn new(
        array_width: u32,
        array_height: u32,
        x: u32,
        y: u32,
        width: u32,
        height: u32,
    ) -> Crop {
        Crop {
            array_width,
            array_height,
            x,
            y,
            width,
            height,
        }
    }

    /// A `width × height` window centred on an `array_width × array_height`
    /// array (a side larger than the array is the whole of it).
    #[must_use]
    pub fn centred(array_width: u32, array_height: u32, width: u32, height: u32) -> Crop {
        let (width, height) = (width.min(array_width), height.min(array_height));
        Crop::new(
            array_width,
            array_height,
            (array_width - width) / 2,
            (array_height - height) / 2,
            width,
            height,
        )
    }
}

/// How a sensor's image source is to be rendered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Render {
    /// The output format.
    pub format: PixelFormat,
    /// Output width in pixels.
    pub width: u32,
    /// Output height in pixels.
    pub height: u32,
    /// Mirror left to right.
    pub mirror: bool,
    /// Flip top to bottom.
    pub flip: bool,
    /// Colour bars instead of the scene.
    pub test_pattern: bool,
    /// The scaler's input window, or `None` for the whole scene.
    pub crop: Option<Crop>,
}

impl Render {
    /// A render of `width × height` in `format`, upright and of the scene.
    #[must_use]
    pub fn new(format: PixelFormat, width: u32, height: u32) -> Render {
        Render {
            format,
            width,
            height,
            mirror: false,
            flip: false,
            test_pattern: false,
            crop: None,
        }
    }

    /// The same, mirrored and flipped as given.
    #[must_use]
    pub fn oriented(mut self, mirror: bool, flip: bool) -> Render {
        self.mirror = mirror;
        self.flip = flip;
        self
    }

    /// The same, showing colour bars when `on`.
    #[must_use]
    pub fn with_test_pattern(mut self, on: bool) -> Render {
        self.test_pattern = on;
        self
    }

    /// The same, scaling only `crop` of the array the scene fills.
    #[must_use]
    pub fn with_crop(mut self, crop: Crop) -> Render {
        self.crop = Some(crop);
        self
    }
}

/// The scene as the scaler delivers it, before orientation and conversion.
enum Scaled {
    /// One colour everywhere: black with no scene, mid-grey facing a JPEG.
    Flat(u8),
    /// A byte of grey a pixel.
    Grey(Vec<u8>),
    /// Three bytes a pixel.
    Rgb(Vec<u8>),
}

/// Area-average `image` through `r`'s crop to `w × h`.
fn scale_scene(image: Option<&Image>, r: &Render, w: u32, h: u32) -> Scaled {
    let Some(img) = image else {
        return Scaled::Flat(0);
    };
    let size = (img.width, img.height);
    let geometry = match r.crop {
        Some(c) => scale::Geometry {
            array: (c.array_width, c.array_height),
            window: (c.x, c.y, c.width, c.height),
        },
        None => scale::Geometry {
            array: size,
            window: (0, 0, size.0, size.1),
        },
    };
    match &img.data {
        ImageData::Rgb888(d) => Scaled::Rgb(scale::resample::<3>(d, size, geometry, (w, h))),
        ImageData::Gray8(d) => Scaled::Grey(scale::resample::<1>(d, size, geometry, (w, h))),
        ImageData::Jpeg(_) => Scaled::Flat(128),
    }
}

/// Render `image` (or black, with none) as the active lines a sensor drives:
/// one `Vec` of bus samples per line.
///
/// The scene is stretched over the pixel array, and the scaler's input
/// window ([`Render::crop`], the whole array without one) is scaled to the
/// output size by area averaging — each output pixel the mean of the scene
/// over its footprint, in integer fixed point — then mirrored and flipped,
/// then converted. A JPEG format passes the host's JPEG through in
/// lines of `2 × width` bytes (the last one short), and an empty frame when
/// the scene is not a JPEG: nothing here encodes one.
#[must_use]
pub fn render(image: Option<&Image>, r: &Render) -> Vec<Vec<u16>> {
    if r.format == PixelFormat::Jpeg {
        let Some(bytes) = image.and_then(Image::jpeg_bytes) else {
            return Vec::new();
        };
        let chunk = (2 * r.width.max(1)) as usize;
        return bytes
            .chunks(chunk)
            .map(|c| c.iter().map(|&b| u16::from(b)).collect())
            .collect();
    }
    let (w, h) = (r.width.max(1), r.height.max(1));
    let scaled = if r.test_pattern {
        Scaled::Flat(0)
    } else {
        scale_scene(image, r, w, h)
    };
    let pixel = |x: u32, y: u32| -> (u8, u8, u8) {
        let sx = if r.mirror { w - 1 - x } else { x };
        let sy = if r.flip { h - 1 - y } else { y };
        if r.test_pattern {
            return COLOUR_BARS[((sx * 8) / w) as usize];
        }
        let i = sy as usize * w as usize + sx as usize;
        match &scaled {
            Scaled::Flat(v) => (*v, *v, *v),
            Scaled::Grey(d) => (d[i], d[i], d[i]),
            Scaled::Rgb(d) => (d[3 * i], d[3 * i + 1], d[3 * i + 2]),
        }
    };
    let mut lines = Vec::with_capacity(h as usize);
    for y in 0..h {
        let mut line = Vec::with_capacity((w * r.format.samples_per_pixel()) as usize);
        match r.format {
            PixelFormat::Yuv422(order) => {
                let mut x = 0;
                while x < w {
                    let p0 = pixel(x, y);
                    let p1 = if x + 1 < w { pixel(x + 1, y) } else { p0 };
                    let y0 = luma(p0.0, p0.1, p0.2);
                    let y1 = luma(p1.0, p1.1, p1.2);
                    let avg = |a: u8, b: u8| (u16::from(a) + u16::from(b)).div_ceil(2) as u8;
                    let cb = avg(chroma_b(p0.0, p0.1, p0.2), chroma_b(p1.0, p1.1, p1.2));
                    let cr = avg(chroma_r(p0.0, p0.1, p0.2), chroma_r(p1.0, p1.1, p1.2));
                    let four = match order {
                        YuvOrder::Yuyv => [y0, cb, y1, cr],
                        YuvOrder::Yvyu => [y0, cr, y1, cb],
                        YuvOrder::Uyvy => [cb, y0, cr, y1],
                        YuvOrder::Vyuy => [cr, y0, cb, y1],
                    };
                    let n = if x + 1 < w { 4 } else { 2 };
                    line.extend(four[..n].iter().map(|&b| u16::from(b)));
                    x += 2;
                }
            }
            PixelFormat::Rgb565 { swap } => {
                for x in 0..w {
                    let (red, g, b) = pixel(x, y);
                    let v =
                        (u16::from(red >> 3) << 11) | (u16::from(g >> 2) << 5) | u16::from(b >> 3);
                    let [hi, lo] = v.to_be_bytes();
                    if swap {
                        line.extend([u16::from(lo), u16::from(hi)]);
                    } else {
                        line.extend([u16::from(hi), u16::from(lo)]);
                    }
                }
            }
            PixelFormat::Y8 => {
                for x in 0..w {
                    let (red, g, b) = pixel(x, y);
                    line.push(u16::from(luma(red, g, b)));
                }
            }
            PixelFormat::Raw8(cfa) | PixelFormat::Raw10(cfa) => {
                for x in 0..w {
                    let (red, g, b) = pixel(x, y);
                    let site = ((y & 1) << 1) | (x & 1);
                    // The four sites, as `[0,0] [0,1] [1,0] [1,1]`.
                    let order = match cfa {
                        Bayer::Bggr => [b, g, g, red],
                        Bayer::Gbrg => [g, b, red, g],
                        Bayer::Grbg => [g, red, b, g],
                        Bayer::Rggb => [red, g, g, b],
                    };
                    let v = order[site as usize];
                    line.push(if matches!(r.format, PixelFormat::Raw10(_)) {
                        (u16::from(v) << 2) | (u16::from(v) >> 6)
                    } else {
                        u16::from(v)
                    });
                }
            }
            PixelFormat::Jpeg => unreachable!("handled above"),
        }
        lines.push(line);
    }
    lines
}

/// The low eight bits of every sample of `lines`, concatenated: what an 8-bit
/// receiver capturing the whole frame stores, so a test can compare a
/// captured buffer against [`render`].
#[must_use]
pub fn flatten(lines: &[Vec<u16>]) -> Vec<u8> {
    let mut out = vec![];
    for line in lines {
        out.extend(line.iter().map(|&s| s as u8));
    }
    out
}

/// Shared handle type the scene and the sensor keep.
pub(crate) type SharedImage = Option<Arc<Image>>;

#[cfg(test)]
mod tests;
