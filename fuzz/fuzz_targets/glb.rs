//! The app's reader of binary glTF files. It is a module of the program, so its file is taken in here with the one it calls
//! (`facets`), and what it hands on to the 3D view is stood in for.
#![no_main]

use bevy::prelude::*;
use libfuzzer_sys::fuzz_target;

type Message = (&'static str, String);

#[derive(Default)]
#[allow(dead_code)]
struct StandardMaterial {
    base_color: Color,
    alpha_mode: AlphaMode,
    metallic: f32,
    perceptual_roughness: f32,
}

#[derive(Default)]
enum AlphaMode {
    #[default]
    Opaque,
    Blend,
}

struct Body;

impl Body {
    fn of(points: Vec<Vec3>, normals: Vec<Vec3>, _look: Option<StandardMaterial>) -> Self {
        assert_eq!(points.len(), normals.len());
        assert!(points.iter().all(|p| p.is_finite()));
        Self
    }
}

#[allow(dead_code)]
#[path = "../../crates/sim-app/src/facets.rs"]
mod facets;

mod sim_app {
    pub(crate) use super::facets;
}

#[path = "../../crates/sim-app/src/cad_files/glb.rs"]
mod glb;

/// The crate `gltf` gives up on some broken files with a panic (an accessor there is not, a length below the header's),
/// which the app catches (`cad_files::read`): those are passed over, any other ends the run.
fn pass_over_the_crates_own_panics() {
    let abort = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        if !info.location().is_some_and(|l| l.file().contains("gltf-1.") || l.file().contains("gltf-json-")) {
            abort(info);
        }
    }));
}

fuzz_target!(init: pass_over_the_crates_own_panics(), |bytes: &[u8]| {
    let _ = std::panic::catch_unwind(|| glb::read(bytes).is_ok());
});
