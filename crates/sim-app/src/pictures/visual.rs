//! Compare the actual frames of the renderer at rest. Keep the mean colour
//! and the mean local contrast of small regions, not a hash of individual
//! pixels (which would depend on the driver and dithering).
use super::*;
use std::collections::BTreeMap;
use std::path::Path;

const WIDTH: usize = 20;
const HEIGHT: usize = 15;
const REFERENCE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../tools/render-reference.csv");

fn signature(w: usize, h: usize, rgba: &[[u8; 4]]) -> Vec<u8> {
    assert_eq!(rgba.len(), w * h);
    assert!(w >= WIDTH && h >= HEIGHT);
    let mut bins = [[0_u64; 5]; WIDTH * HEIGHT];
    for (i, p) in rgba.iter().enumerate() {
        let (x, y) = (i % w, i / w);
        let b = &mut bins[x * WIDTH / w + (y * HEIGHT / h) * WIDTH];
        for k in 0..3 {
            b[k] += u64::from(p[k]);
            if x > 0 {
                b[3] += u64::from(p[k].abs_diff(rgba[i - 1][k]));
            }
            if y > 0 {
                b[3] += u64::from(p[k].abs_diff(rgba[i - w][k]));
            }
        }
        b[4] += 1;
    }
    bins.into_iter()
        .flat_map(|[r, g, b, d, n]| {
            // Four times the mean channel difference to the left and above.
            [r, g, b, (d * 4 + 3) / 6].map(|v| ((v + n / 2) / n).min(255) as u8)
        })
        .collect()
}

fn read(path: &Path) -> Vec<u8> {
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let kind = bevy::image::ImageType::Extension("png");
    let formats = bevy::image::CompressedImageFormats::NONE;
    let image = Image::from_buffer(&bytes, kind, formats, true, default(), RenderAssetUsages::default()).unwrap();
    let (w, h) = (image.width() as usize, image.height() as usize);
    signature(w, h, image.data.as_ref().unwrap().as_chunks::<4>().0)
}

fn names() -> Vec<String> {
    let mut names = vec![];
    for (name, _) in subjects() {
        for (side, ..) in SIDES {
            names.push(format!("{}-{side}", picture_name(&name)));
        }
    }
    names.sort();
    names
}

fn reference() -> BTreeMap<String, Vec<u8>> {
    let mut rows = BTreeMap::new();
    for line in std::fs::read_to_string(REFERENCE).unwrap().lines() {
        let (id, values) = line.split_once(',').unwrap();
        assert_eq!(values.len(), WIDTH * HEIGHT * 8);
        let values = (0..values.len()).step_by(2).map(|i| u8::from_str_radix(&values[i..i + 2], 16).unwrap()).collect();
        assert!(rows.insert(id.to_string(), values).is_none());
    }
    assert_eq!(rows.keys().cloned().collect::<Vec<_>>(), names());
    rows
}

/// RMS across all channels and regions, and the worst region. A small
/// missing component can be nearly invisible in a whole-frame score.
fn difference(a: &[u8], b: &[u8]) -> (f64, u8) {
    assert_eq!(a.len(), b.len());
    let mut peak = 0;
    let mut sum = 0.;
    for (&x, &y) in a.iter().zip(b) {
        let delta = x.abs_diff(y);
        peak = peak.max(delta);
        sum += f64::from(delta).powi(2);
    }
    ((sum / a.len() as f64).sqrt(), peak)
}

#[test]
fn catches_a_local_change_even_if_the_mean_colour_is_unchanged() {
    let mut pixels = vec![[128, 128, 128, 255]; WIDTH * HEIGHT * 4];
    let flat = signature(WIDTH * 2, HEIGHT * 2, &pixels);
    pixels[0][1] = 0;
    pixels[1][1] = 255;
    let edge = signature(WIDTH * 2, HEIGHT * 2, &pixels);
    assert_eq!(&flat[..3], &edge[..3]);
    assert!(difference(&flat, &edge).1 > 32);
    assert_eq!(difference(&flat, &flat), (0., 0));
}

#[test]
fn references_cover_the_whole_registry_and_all_files() {
    for (id, values) in reference() {
        assert!(values.as_chunks::<4>().0.iter().any(|p| p[3] > 4), "blank {id}");
    }
}

#[test]
#[ignore = "reads the output of every_machine_from_two_sides"]
fn compare_all_views() {
    let dir = std::path::PathBuf::from(std::env::var_os("SIM_PICTURES").unwrap());
    if std::env::var_os("SIM_RECORD_REFERENCE").is_some() {
        use std::fmt::Write;
        let mut out = String::new();
        for id in names() {
            write!(out, "{id},").unwrap();
            for value in read(&dir.join(format!("{id}.png"))) {
                write!(out, "{value:02x}").unwrap();
            }
            out.push('\n');
        }
        // Never overwrite the reviewed reference in the repository.
        std::fs::write(dir.join("candidate.csv"), out).unwrap();
        return;
    }
    let mut changes = vec![];
    for (id, expected) in reference() {
        let got = read(&dir.join(format!("{id}.png")));
        let (rms, peak) = difference(&expected, &got);
        println!("{id},{rms:.3},{peak}");
        if rms > 2.0 || peak > 32 {
            changes.push(id);
        }
    }
    assert!(changes.is_empty(), "review these views: {changes:?}");
}
