//! Drawings (`dxf::found`, `dxf::read`): the input as the file, with the unit it states and with one given.
#![no_main]

use libfuzzer_sys::fuzz_target;
use sim_components::dxf::{Drawing, found, read};
use sim_components::path::Piece;

fuzz_target!(|text: &str| {
    for unit in [None, Some(1e-3)] {
        let drawing = Drawing { unit, lift: 0.01, ..Drawing::default() };
        if let Ok(found) = found(text, &drawing) {
            assert!(found.open.iter().flatten().flatten().all(|v| v.is_finite()));
        }
        for piece in read(text, &[0.0; 3], Some(0.2), &drawing).into_iter().flatten().flat_map(|run| run.pieces) {
            assert!(match piece {
                Piece::Line(v) | Piece::Spline(v) => v.iter().all(|x| x.is_finite()),
                Piece::Arc { to, centre, .. } => to.iter().chain(&centre).all(|x| x.is_finite()),
            });
        }
    }
});
