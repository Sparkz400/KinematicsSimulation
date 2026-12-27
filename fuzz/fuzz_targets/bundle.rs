//! The zip a bundle comes as (`rerun`): no more comes out than went in, and what is written of it is read again.
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    let Some(files) = sim_fmi::unzip(bytes).filter(|files| !files.is_empty()) else { return };
    assert!(files.iter().map(|(name, data)| name.len() + data.len()).sum::<usize>() <= bytes.len());
    assert_eq!(sim_fmi::unzip(&sim_fmi::zip(&files)), Some(files));
});
