//! A separate test binary so the process-wide budget cannot change other tests.
use sim_components::analysis::{
    Cancelled, Progress, check_cancelled, on_all_cores, on_all_cores_until, set_max_threads, with_progress,
};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

/// Two outer runs that each ask for two inner runs may use at most two
/// simultaneous workers. Their completion order must not affect the result.
#[test]
fn nested_and_concurrent_batches_share_the_worker_limit() {
    set_max_threads(2);
    let busy = AtomicUsize::new(0);
    let peak = AtomicUsize::new(0);
    let batch = || {
        on_all_cores(2, |i| {
            on_all_cores(2, |j| {
                peak.fetch_max(busy.fetch_add(1, Relaxed) + 1, Relaxed);
                std::thread::sleep(std::time::Duration::from_millis(20));
                busy.fetch_sub(1, Relaxed);
                i * 2 + j
            })
        })
    };
    let (a, b) = std::thread::scope(|s| {
        let a = s.spawn(batch);
        (batch(), a.join().unwrap())
    });
    assert_eq!(a, vec![vec![0, 1], vec![2, 3]]);
    assert_eq!(b, a);
    assert!(peak.load(Relaxed) <= 2, "workers in use: {}", peak.load(Relaxed));
}

/// The first run that is enough is the first in order, not in time, and those after it are stopped where they are; a
/// stopped job stops them all.
#[test]
fn the_runs_after_the_first_that_is_enough_are_stopped() {
    set_max_threads(2);
    let endless = || loop {
        check_cancelled();
        std::thread::yield_now();
    };
    let third = std::sync::atomic::AtomicBool::new(false);
    let work = |run: usize| match run {
        0 => 0,
        // Slower than the third, which is enough, too: 50 ms were not under load, where it had not begun yet. Not for
        // ever: where other processes hold the slots there is one worker, and the third waits for this run.
        1 => {
            let begun = std::time::Instant::now();
            while !third.load(Relaxed) && begun.elapsed().as_secs() < 5 {
                std::thread::yield_now();
            }
            1
        }
        2 => {
            third.store(true, Relaxed);
            2
        }
        _ => endless(),
    };
    let runs = on_all_cores_until(4, work, |n| *n > 0);
    assert_eq!(runs, [Some(0), Some(1), third.load(Relaxed).then_some(2), None]);
    let progress = std::sync::Arc::new(Progress::default());
    let stop = progress.clone();
    std::thread::spawn(move || stop.cancel.store(true, Relaxed));
    let stopped = with_progress(&progress, || on_all_cores_until(2, |_| -> usize { endless() }, |_| true));
    assert_eq!(stopped, Err(Cancelled));
}
