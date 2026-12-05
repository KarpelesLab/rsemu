//! What is in front of the lens: the host's end of a camera.
//!
//! A [`Scene`] is a named host object, opened by name from a sensor's
//! `new(props)` (its `scene` property, default [`DEFAULT_SCENE`]) and by the
//! host from the same build's table, the way a touch panel's port is
//! (`focaltech.ft6x06`). The picture is a non-deterministic input, so it
//! crosses into the machine through the record/replay seam and nowhere else
//! (`ROADMAP.md` §4.5): [`channel`] is the channel a recorder registers,
//! [`sink`] applies a recorded payload, and a sealed host table wires a scene
//! up by itself — or refuses a board whose camera the recorder does not know.
//!
//! ```text
//! machine file:  object cam "camera.sensor" { model = "ovm7690", scene = "camera" }
//! device:        scene::attach(props, "camera")  ──┐
//! host:          scene::open(&hosts, "camera")   ──┴─► the same Arc<Scene>
//! host shows:    recorder.post(&scene::channel("camera"), &image.encode())
//! ```
//!
//! A picture is a **level**: it stays until the next one replaces it, and the
//! sensor samples it at each frame it starts. A payload is one
//! [`Image::encode`]; an empty payload takes the picture away (the lens sees
//! black).

use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Image, SharedImage};
use crate::core::error::Result;
use crate::core::hosts::{HostKind, HostObjects};
use crate::core::props::Props;
use crate::core::record::{Channel, FnSink, InputSink};
use crate::core::sync::{LockRank, Mutex};

/// The scene a sensor opens when the machine file names none.
pub const DEFAULT_SCENE: &str = "camera";

/// The kind a scene is filed under: a door, which feeds itself.
pub const KIND: HostKind = HostKind::door("camera", make_sink);

/// The picture in front of a lens.
pub struct Scene {
    state: Mutex<(SharedImage, u64)>,
}

impl fmt::Debug for Scene {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = self.state.lock();
        f.debug_struct("Scene")
            .field("image", &s.0)
            .field("generation", &s.1)
            .finish()
    }
}

impl Default for Scene {
    fn default() -> Scene {
        Scene::new()
    }
}

impl Scene {
    /// Nothing in front of the lens.
    #[must_use]
    pub fn new() -> Scene {
        Scene {
            state: Mutex::with_rank(LockRank::WIRE, (None, 0)),
        }
    }

    /// Put `image` in front of the lens, or take the picture away.
    ///
    /// The device end of the record/replay channel. A host that is not
    /// replaying a recording posts on [`channel`] instead of calling this, so
    /// that the change is logged.
    pub fn show(&self, image: Option<Image>) {
        self.set(image.map(Arc::new));
    }

    pub(crate) fn set(&self, image: SharedImage) {
        let mut s = self.state.lock();
        s.0 = image;
        s.1 = s.1.wrapping_add(1);
    }

    /// The picture, if any.
    #[must_use]
    pub fn image(&self) -> SharedImage {
        self.state.lock().0.clone()
    }

    /// The picture with a counter that moves whenever it is replaced, so a
    /// sensor can tell a new picture from the one it has converted.
    #[must_use]
    pub fn snapshot(&self) -> (SharedImage, u64) {
        let s = self.state.lock();
        (s.0.clone(), s.1)
    }
}

/// The scene `name` in `hosts`, creating it on first mention: the host side.
///
/// # Errors
///
/// [`crate::Error::Config`] if another kind of object holds the name.
pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Scene>> {
    hosts.open(KIND, name, Scene::new)
}

/// The scene `name` in the build `props` belong to: the device side, from
/// `new(props)`. A `Props` of no build gets a private scene.
///
/// # Errors
///
/// As [`open`].
pub fn attach(props: &Props, name: &str) -> Result<Arc<Scene>> {
    props.host(KIND, name, Scene::new)
}

/// The scene called `name`, if it has been opened.
///
/// # Errors
///
/// As [`open`].
pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Scene>>> {
    hosts.get(KIND, name)
}

/// Every open scene name, in order.
#[must_use]
pub fn names(hosts: &HostObjects) -> Vec<String> {
    hosts.names(KIND)
}

/// The record/replay channel of the scene `name`: `camera:<name>`.
#[must_use]
pub fn channel(name: &str) -> Channel {
    Channel::new(KIND, name)
}

/// What to post on [`channel`] to show `image` (or, with `None`, nothing).
#[must_use]
pub fn payload(image: Option<&Image>) -> Vec<u8> {
    image.map(Image::encode).unwrap_or_default()
}

/// The [`InputSink`] that applies a recorded payload to `scene`.
///
/// A payload that does not decode is dropped rather than aborting a replay:
/// it could not have been produced by [`payload`]. No rewind hook — the
/// picture is saved with the sensor that sees it, so a rewind restores it.
#[must_use]
pub fn sink(scene: &Arc<Scene>) -> Arc<dyn InputSink> {
    let scene = Arc::clone(scene);
    Arc::new(FnSink::new("camera", move |payload: &[u8]| {
        if payload.is_empty() {
            scene.show(None);
        } else if let Ok(image) = Image::decode(payload) {
            scene.show(Some(image));
        }
    }))
}

/// [`sink`], through the erased handle the host-object table holds.
fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
    Some(sink(&Arc::clone(object).downcast::<Scene>().ok()?))
}
