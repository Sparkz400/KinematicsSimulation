//! CAD files in STEP (`step::read`): the input as the file, behind a STEP file's first line where it has none. Coarse
//! triangles: the finer ones cost time and find nothing else.
#![no_main]

use libfuzzer_sys::fuzz_target;
use sim_components::step::read;

fuzz_target!(|bytes: &[u8]| {
    let first: &[u8] = if bytes.starts_with(b"ISO-10303-21") { b"" } else { b"ISO-10303-21;DATA;" };
    let Ok(model) = read(&[first, bytes].concat(), 1e-2) else { return };
    for solid in &model.solids {
        assert!(solid.inertia.iter().flatten().chain(&solid.com).chain([&solid.volume]).all(|v| v.is_finite()));
        for face in &solid.faces {
            assert!(face.positions.iter().chain(&face.normals).flatten().all(|v| v.is_finite()));
            assert!(face.triangles.iter().flatten().all(|i| (*i as usize) < face.positions.len()));
        }
    }
});
