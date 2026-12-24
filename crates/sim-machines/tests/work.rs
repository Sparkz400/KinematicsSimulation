//! The work of a simulated second, counted instead of timed: a gate that a shared runner's speed cannot move. Each
//! registered machine runs its default cycle with every signal sampled after every base step, and what the code did is
//! counted per simulated second:
//!
//! - `allocations`: calls of the heap's allocator, in thousands. In any build.
//! - `regions`: how often the regions of this workspace's code ran (branches, loop bodies, closures, functions), in
//!   millions: the compiler's own coverage counters, so one more evaluation, one more round of a fixed point or a
//!   finite difference in place of a formula shows. Only in a build with them (`tools/work.sh`, the CI job `work`).
//!
//! Neither may be more than `ALLOWED` above `tests/work.txt`. Between 16 and 23 November 2026 the delta-linear, the
//! palletiser, the hexapod and the cable robots became up to four times slower without a test that saw it: timings on
//! shared runners differ by 10 to 20 % (bench.yml only warns). A change that needs more work on purpose writes the file
//! anew, and the review sees by how much: `UPDATE_WORK=1 sh tools/work.sh`.

use sim_components::{Command, Sim};
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

struct Counting;
static ALLOCATIONS: AtomicU64 = AtomicU64::new(0);

// SAFETY: every call goes to the system's allocator as it came; the count beside it allocates nothing.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Relaxed);
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, at: *mut u8, layout: Layout) {
        unsafe { System.dealloc(at, layout) }
    }
    unsafe fn realloc(&self, at: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Relaxed);
        unsafe { System.realloc(at, layout, size) }
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// The sum of the coverage counters: how many regions have run since the process started.
#[cfg(ks_work)]
fn regions() -> Option<u64> {
    unsafe extern "C" {
        fn __llvm_profile_begin_counters() -> *const u8;
        fn __llvm_profile_end_counters() -> *const u8;
    }
    // SAFETY: the profiler's runtime keeps its aligned 64-bit counters in one block between the two; only this thread
    // runs. On Windows the block's start is a byte of its own ahead of the first counter: up to the next aligned place.
    unsafe {
        let (from, to) = (__llvm_profile_begin_counters(), __llvm_profile_end_counters());
        let from = from.add(from.align_offset(8));
        let counters = std::slice::from_raw_parts(from.cast::<u64>(), to.offset_from(from) as usize / 8);
        Some(counters.iter().fold(0, |sum, c| sum.wrapping_add(std::ptr::read_volatile(c))))
    }
}
#[cfg(not(ks_work))]
fn regions() -> Option<u64> {
    None
}

/// Simulated seconds counted, after as many run in (the cycle's start plans and fills buffers).
const SPAN_S: f64 = 0.05;
/// How much more than the stored count passes. The counts are the same on every run; between platforms the last bits of
/// sin and cos move an iteration here and there.
const ALLOWED: f64 = 1.1;

/// Per simulated second: thousands of allocations, and millions of regions where the build counts them.
fn work(entry: &sim_core::MachineEntry, edits: &[&str]) -> [Option<f64>; 2] {
    let mut cfg = entry.config();
    edits.iter().for_each(|edit| cfg.set_text(edit).unwrap());
    let mut sim = Sim::new(entry, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
    sim.command(Command::StartCycle).unwrap();
    let mut signals = Vec::new();
    let mut run = |sim: &mut Sim| {
        sim.run(SPAN_S, |s| {
            signals.clear();
            s.sample(&mut signals);
        });
    };
    run(&mut sim);
    let before = (ALLOCATIONS.load(Relaxed), regions());
    run(&mut sim);
    let after = (ALLOCATIONS.load(Relaxed), regions());
    let ran = after.1.zip(before.1).map(|(a, b)| a.wrapping_sub(b) as f64 / SPAN_S / 1e6);
    [Some((after.0 - before.0) as f64 / SPAN_S / 1e3), ran]
}

/// One test, so that no other thread's work is counted.
#[test]
fn no_machine_takes_more_work_a_simulated_second_than_it_did() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/work.txt");
    let stored = std::fs::read_to_string(path).unwrap_or_default();
    let update = std::env::var_os("UPDATE_WORK").is_some();
    let kept = |id: &str| -> [Option<f64>; 2] {
        let mut fields =
            stored.lines().find_map(|l| l.strip_prefix(id)?.strip_prefix(' ')).unwrap_or("").split_whitespace();
        std::array::from_fn(|_| fields.next().and_then(|f| f.parse().ok()))
    };
    let (mut lines, mut worse) = (Vec::new(), Vec::new());
    // And one arm on a base that acts back in shifts and tilts, whose matrices cost more than the arm if worked out by
    // unit speeds: 54 times the arm alone until they came from its own dynamics.
    let arm = sim_machines::MACHINES.iter().find(|m| m.id == "scara").unwrap();
    let base = ["effects.base_compliance = true", "effects.base_reaction = true"];
    let plain = sim_machines::MACHINES.iter().map(|entry| (entry.id, *entry, &[][..]));
    for (id, entry, edits) in plain.chain([("scara-on-a-base", *arm, &base[..])]) {
        let (now, before) = (work(entry, edits), kept(id));
        println!("{id:18} {now:?}, stored {before:?}");
        for (k, what) in ["thousand allocations", "million regions"].iter().enumerate() {
            match (now[k], before[k]) {
                // A tenth of a unit, so that a count near 0 has room too.
                (Some(n), Some(b)) if n > ALLOWED * b + 0.1 => {
                    worse.push(format!("{id}: {n:.2} {what} a simulated second, {b:.2} before"));
                }
                (Some(_), None) => worse.push(format!("{id}: no {what} stored")),
                _ => {}
            }
        }
        let field = |k: usize| now[k].or(before[k]).map_or("-".into(), |v| format!("{v:.2}"));
        lines.push(format!("{id} {} {}", field(0), field(1)));
    }
    if update {
        let head = "# Per machine, a simulated second of the default cycle with every signal sampled at every base step:\n\
                    # thousands of allocations, millions of code regions run (tests/work.rs; UPDATE_WORK=1 sh tools/work.sh).\n";
        std::fs::write(path, format!("{head}{}\n", lines.join("\n"))).unwrap();
        return;
    }
    assert!(worse.is_empty(), "more work than tests/work.txt has (see tests/work.rs):\n{}", worse.join("\n"));
}
