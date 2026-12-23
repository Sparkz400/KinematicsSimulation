//! CAD files in STEP (`step::read`): the input as the file, and behind a STEP file's first line, so that the entities are
//! reached without it.
#![no_main]

use libfuzzer_sys::fuzz_target;
use sim_components::step::read;

fuzz_target!(|bytes: &[u8]| {
    for file in [bytes.to_vec(), [b"ISO-10303-21;DATA;", bytes].concat()] {
        let Ok(model) = read(&file, 1e-3) else { continue };
        for solid in &model.solids {
            assert!(solid.inertia.iter().flatten().chain(&solid.com).chain([&solid.volume]).all(|v| v.is_finite()));
            for face in &solid.faces {
                assert!(face.positions.iter().chain(&face.normals).flatten().all(|v| v.is_finite()));
                assert!(face.triangles.iter().flatten().all(|i| (*i as usize) < face.positions.len()));
            }
        }
    }
});
