//! Runs on all cores, counted, and stopped where the job they belong to is cancelled.

use std::sync::{Condvar, Mutex};

/// Shared across independent callers, including the app's different view jobs.
/// A sub-job runs in the slot already owned by its caller. Waiting for a
/// second slot while holding the first would deadlock at full utilisation.
static ACTIVE: Mutex<usize> = Mutex::new(0);
static FREE: Condvar = Condvar::new();
thread_local! {
    static WORKING: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

// Empty lock files outlive the worker, the lock itself cannot. Never
// unlink a busy slot, which would let a second process lock a new inode.
// All processes sharing the temp directory compete for the same CPUs.
struct Slots(usize, Vec<std::fs::File>);

#[cfg(not(target_family = "wasm"))]
fn claim(dir: &std::path::Path, limit: usize, wanted: usize) -> std::io::Result<Vec<std::fs::File>> {
    use std::fs::{OpenOptions, TryLockError};
    let mut held = Vec::new();
    let start = std::process::id() as usize % limit;
    for offset in 0..limit {
        if held.len() == wanted {
            break;
        }
        let slot = (start + offset) % limit;
        let file = OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(dir.join(format!("kinematics-worker-{slot}.lock")))?;
        match file.try_lock() {
            Ok(()) => held.push(file),
            Err(TryLockError::WouldBlock) => (),
            Err(TryLockError::Error(e)) => return Err(e),
        }
    }
    Ok(held)
}

fn reserve(wanted: usize) -> Slots {
    #[cfg(target_family = "wasm")]
    return Slots(wanted, Vec::new());
    #[cfg(not(target_family = "wasm"))]
    {
        let cpus = std::thread::available_parallelism().map_or(1, usize::from);
        let limit = std::env::var("SIM_ANALYSIS_TOTAL_THREADS")
            .ok()
            .and_then(|v| v.parse::<std::num::NonZeroUsize>().ok())
            .map_or(cpus, |n| n.get().min(cpus));
        let locks = sim_core::files::place(&std::env::temp_dir()).and_then(|dir| claim(&dir, limit, wanted));
        // A sandboxed rerun or read-only host still has a serial path.
        match locks {
            Ok(locks) => Slots(locks.len(), locks),
            Err(_) => Slots(1, Vec::new()),
        }
    }
}
impl Slots {
    fn take(count: usize) -> Self {
        if WORKING.get() {
            return Self(0, Vec::new());
        }
        let mut active = ACTIVE.lock().unwrap();
        loop {
            let take = threads().saturating_sub(*active).min(count);
            if take > 0 {
                let held = reserve(take);
                if held.0 > 0 {
                    *active += held.0;
                    return held;
                }
            }
            // Cancellation unwinds. Never unwind with the counter locked.
            active = FREE.wait_timeout(active, std::time::Duration::from_millis(25)).unwrap().0;
            drop(active);
            check_cancelled();
            active = ACTIVE.lock().unwrap();
        }
    }
}

impl Drop for Slots {
    fn drop(&mut self) {
        if self.0 != 0 {
            self.1.clear();
            *ACTIVE.lock().unwrap() -= self.0;
            FREE.notify_all();
        }
    }
}

struct Worker(bool);
impl Drop for Worker {
    fn drop(&mut self) {
        WORKING.set(self.0);
    }
}

/// The thread budget for parallel batches. Zero uses the environment and available processors.
static MAX_THREADS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// Limits the threads the analyses run their cycles on to `count` (0: automatic). The results
/// do not depend on it, only the time they take.
pub fn set_max_threads(count: usize) {
    MAX_THREADS.store(count, std::sync::atomic::Ordering::Relaxed);
}

/// How many threads `on_all_cores` starts at most: one per processor, or `set_max_threads`. For other work in parallel
/// too, so that it keeps to the same share.
pub fn threads() -> usize {
    match MAX_THREADS.load(std::sync::atomic::Ordering::Relaxed) {
        0 => {
            let available = std::thread::available_parallelism().map_or(1, |n| n.get());
            // A test runner already spreads independent processes over all cores.
            let fallback = if std::env::var_os("NEXTEST").is_some() { 1 } else { available };
            std::env::var("SIM_ANALYSIS_THREADS")
                .ok()
                .and_then(|s| s.parse::<std::num::NonZeroUsize>().ok())
                .map_or(fallback, |n| n.get().min(available))
        }
        count => count,
    }
}

/// What `set_worker_start` was given.
static WORKER_START: std::sync::OnceLock<fn()> = std::sync::OnceLock::new();

/// Has every thread `on_all_cores` starts call `start` first: how a front end with a window ranks them below it. The
/// first call counts.
pub fn set_worker_start(start: fn()) {
    let _ = WORKER_START.set(start);
}

/// Whether a window waits for this thread (`set_window`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Window {
    No,
    /// Its next frame does: what takes longer than a frame belongs in another thread.
    Yes,
    /// As `Yes`, and work that takes longer (`heavy`) panics: for tests.
    Guarded,
}

thread_local! {
    static WINDOW: std::cell::Cell<Window> = const { std::cell::Cell::new(Window::No) };
}

/// Says whether a window waits for this thread, and gives back what was said before.
pub fn set_window(window: Window) -> Window {
    WINDOW.replace(window)
}

/// Whether a window waits for this thread: work a caller elsewhere would wait for is then done in the background.
pub fn on_window() -> bool {
    WINDOW.get() != Window::No
}

/// At the start of work that takes longer than a frame of a window may: named and refused where the thread is guarded.
#[track_caller]
pub fn heavy(what: &str) {
    assert!(WINDOW.get() != Window::Guarded, "{what} on the window's thread: the window stands still meanwhile");
}

thread_local! {
    /// The job this thread works for (`with_progress`); `on_all_cores` hands it on to its worker threads.
    static JOB: std::cell::RefCell<Option<std::sync::Arc<Progress>>> = const { std::cell::RefCell::new(None) };
}

/// The payload of the unwind that ends a cancelled job: it is raised with `resume_unwind`, so no panic message is
/// printed, and `with_progress` turns it back into `Err(Cancelled)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cancelled;

/// Puts a job in as this thread's current one and puts the previous one back when dropped, also when unwinding.
struct JobGuard(Option<std::sync::Arc<Progress>>);

impl JobGuard {
    fn install(job: Option<std::sync::Arc<Progress>>) -> Self {
        JobGuard(JOB.with(|slot| slot.replace(job)))
    }
}

impl Drop for JobGuard {
    fn drop(&mut self) {
        JOB.with(|slot| *slot.borrow_mut() = self.0.take());
    }
}

pub(super) fn current_job() -> Option<std::sync::Arc<Progress>> {
    JOB.with(|slot| slot.borrow().clone())
}

/// Runs `job` as the job `progress` describes: every batch of runs it starts (`on_all_cores`) is counted in `progress`
/// and stops once `progress.cancel` is set, which ends `job` with `Err(Cancelled)`. A panic of `job` stays a panic.
pub fn with_progress<T>(progress: &std::sync::Arc<Progress>, job: impl FnOnce() -> T) -> Result<T, Cancelled> {
    let _guard = JobGuard::install(Some(progress.clone()));
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(job)) {
        Ok(value) => Ok(value),
        Err(payload) if payload.is::<Cancelled>() => Err(Cancelled),
        Err(payload) => std::panic::resume_unwind(payload),
    }
}

thread_local! {
    /// What `on_step` installed on this thread.
    static ON_STEP: std::cell::Cell<Option<fn(f64)>> = const { std::cell::Cell::new(None) };
}

/// Calls `hook` with the base step's length after every base step any simulation on this thread takes (`None`: no
/// call): how a front end without threads (the browser module) tells how far a long analysis has got. It sees time
/// simulated, not a share of a total, which a warm start does not know beforehand.
pub fn on_step(hook: Option<fn(f64)>) {
    ON_STEP.set(hook);
}

/// After a base step of `dt` (`Sim::step`).
pub(crate) fn stepped(dt: f64) {
    if let Some(hook) = ON_STEP.get() {
        hook(dt);
    }
}

/// Runs `work`, one long run on this thread, and counts the time it simulates in the current job as per cent of `whole`
/// seconds. How many passes a warm start takes is not known beforehand: a run longer than thought stays at 99.
pub fn in_per_cent<T>(whole: f64, work: impl FnOnce() -> T) -> T {
    thread_local! {
        /// The time simulated so far, and `whole`, s.
        static TIME: std::cell::Cell<(f64, f64)> = const { std::cell::Cell::new((0.0, 1.0)) };
    }
    fn count(dt: f64) {
        let (time, whole) = TIME.get();
        TIME.set((time + dt, whole));
        let share = |time: f64| (100.0 * time / whole).min(99.0) as usize;
        if share(time + dt) > share(time)
            && let Some(job) = current_job()
        {
            job.done.store(share(time + dt), std::sync::atomic::Ordering::Relaxed);
        }
    }
    struct Unhook(Option<fn(f64)>);
    impl Drop for Unhook {
        fn drop(&mut self) {
            on_step(self.0);
        }
    }
    let _before = Unhook(ON_STEP.get());
    TIME.set((0.0, whole));
    plan_steps(100);
    on_step(Some(count));
    work()
}

/// Ends the current job at once (an unwind to `with_progress`) where it was cancelled; does nothing outside a job. For
/// the long loops that do not go through `on_all_cores`.
pub fn check_cancelled() {
    if current_job().is_some_and(|job| job.stopped()) {
        std::panic::resume_unwind(Box::new(Cancelled));
    }
}

/// Adds `count` planned steps to the current job's total (none outside a job), for sequential work.
pub(crate) fn plan_steps(count: usize) {
    if let Some(job) = current_job() {
        job.total.fetch_add(count, std::sync::atomic::Ordering::Relaxed);
    }
}

/// Counts one step of sequential work as done in the current job (none outside a job).
pub(crate) fn step_done() {
    if let Some(job) = current_job() {
        job.done.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }
}

/// Split a mutable array into whole rows without per-pixel locks. Shares
/// the analysis budget but not the outer job's step counter. Nested jobs
/// keep their worker and small buffers do not pay for thread creation.
pub fn in_rows<T: Send>(data: &mut [T], width: usize, work: impl Fn(usize, &mut [T]) + Sync) {
    assert!(width > 0 && data.len().is_multiple_of(width));
    if data.is_empty() {
        return;
    }
    let height = data.len() / width;
    let slots = Slots::take(height.min(threads()).min(data.len().div_ceil(16384)));
    if slots.0 <= 1 {
        let _worker = Worker(WORKING.replace(true));
        work(0, data);
        return;
    }
    let rows = height.div_ceil(slots.0);
    std::thread::scope(|scope| {
        let mut bands = data.chunks_mut(rows * width);
        let first = bands.next().unwrap();
        for (i, band) in bands.enumerate() {
            let work = &work;
            scope.spawn(move || {
                let _worker = Worker(WORKING.replace(true));
                work((i + 1) * rows, band);
            });
        }
        let _worker = Worker(WORKING.replace(true));
        work(0, first);
    });
}

/// `work(0..count)` on all processors, in the order of the index: for runs that do not depend on each other. Inside a
/// job (`with_progress`) the runs are counted, no new run starts once the job is cancelled, and the call then ends the
/// job with the `Cancelled` unwind.
pub fn on_all_cores<T: Send>(count: usize, work: impl Fn(usize) -> T + Sync) -> Vec<T> {
    heavy("on_all_cores");
    let job = current_job();
    check_cancelled();
    if count == 0 {
        return Vec::new();
    }
    plan_steps(count);
    let slots = Slots::take(count);
    if slots.0 <= 1 {
        let _worker = Worker(WORKING.replace(true));
        let out = (0..count)
            .map(|i| {
                check_cancelled();
                let value = work(i);
                step_done();
                value
            })
            .collect();
        check_cancelled();
        return out;
    }
    let cancelled = || job.as_ref().is_some_and(|job| job.stopped());
    let next = std::sync::atomic::AtomicUsize::new(0);
    let worker = || -> Vec<(usize, T)> {
        // A nested `on_all_cores` in a run sees the job from this worker thread, too.
        let _worker = Worker(WORKING.replace(true));
        let _guard = JobGuard::install(job.clone());
        let mut done = Vec::new();
        loop {
            if cancelled() {
                return done;
            }
            let run = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if run >= count {
                return done;
            }
            done.push((run, work(run)));
            step_done();
        }
    };
    let mut runs = std::thread::scope(|scope| {
        let ranked = || {
            WORKER_START.get().inspect(|start| start());
            worker()
        };
        let workers: Vec<_> = (0..slots.0).map(|_| scope.spawn(ranked)).collect();
        // All joined before one is passed on: a worker left to the scope would replace the payload.
        let joined: Vec<_> = workers.into_iter().map(|worker| worker.join()).collect();
        let mut runs = Vec::new();
        for result in joined {
            match result {
                Ok(done) => runs.extend(done),
                Err(payload) if payload.is::<Cancelled>() => std::panic::resume_unwind(payload),
                Err(_) => panic!("a run of the cycle panicked"),
            }
        }
        runs
    });
    drop(slots);
    if cancelled() {
        std::panic::resume_unwind(Box::new(Cancelled));
    }
    runs.sort_by_key(|(run, _)| *run);
    runs.into_iter().map(|(_, run)| run).collect()
}

/// `on_all_cores` up to the first run whose result is `enough`: the runs after it are stopped where they are and have no
/// result. Those before it run to their end, so the first one that is enough is the same however the runs fall.
pub fn on_all_cores_until<T: Send>(
    count: usize,
    work: impl Fn(usize) -> T + Sync,
    enough: impl Fn(&T) -> bool + Sync,
) -> Vec<Option<T>> {
    let within = current_job();
    let part = |_| std::sync::Arc::new(Progress { within: within.clone(), ..Progress::default() });
    let parts: Vec<_> = (0..count).map(part).collect();
    on_all_cores(count, |run| {
        // Asked, not unwound: on one thread a run is stopped before it starts, and WebAssembly cannot unwind.
        if parts[run].stopped() {
            return None;
        }
        let found = with_progress(&parts[run], || work(run)).ok()?;
        if enough(&found) {
            parts[run + 1..].iter().for_each(|later| later.cancel.store(true, std::sync::atomic::Ordering::Relaxed));
        }
        Some(found)
    })
}

/// A long measurement's progress, read from another thread: measurements done, measurements planned so far (the
/// refinement adds to them), and a switch that stops it (`velocity_loop_responses` then answers `cancelled`).
#[derive(Debug, Default)]
pub struct Progress {
    pub done: std::sync::atomic::AtomicUsize,
    pub total: std::sync::atomic::AtomicUsize,
    pub cancel: std::sync::atomic::AtomicBool,
    /// The job this one is a part of: stopping that stops this one.
    within: Option<std::sync::Arc<Progress>>,
}

impl Progress {
    /// Whether this job, or the one it is a part of, was stopped.
    fn stopped(&self) -> bool {
        self.cancel.load(std::sync::atomic::Ordering::Relaxed) || self.within.as_ref().is_some_and(|job| job.stopped())
    }
}

/// The key of the error a cancelled measurement answers with (`ConfigError::Invalid`).
pub const CANCELLED: &str = "cancelled";

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

    #[test]
    #[cfg(not(target_family = "wasm"))]
    fn simultaneous_processes_do_not_reuse_a_slot() {
        const PROBE: &str = "SIM_TEST_CPU_LOCK_PROBE";
        if let Some(dir) = std::env::var_os(PROBE) {
            let available = claim(std::path::Path::new(&dir), 2, 2).unwrap();
            assert_eq!(available.len(), 1);
            return;
        }
        let dir = std::env::temp_dir().join(format!("worker-check-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let held = claim(&dir, 2, 1).unwrap();
        assert_eq!(held.len(), 1);
        let child = std::process::Command::new(std::env::current_exe().unwrap())
            .env(PROBE, &dir)
            .arg("simultaneous_processes_do_not_reuse_a_slot")
            .output()
            .unwrap();
        assert!(child.status.success(), "{}", String::from_utf8_lossy(&child.stdout));
        drop(held);
        assert_eq!(claim(&dir, 2, 2).unwrap().len(), 2);
        for i in 0..2 {
            std::fs::remove_file(dir.join(format!("kinematics-worker-{i}.lock"))).unwrap()
        }
        std::fs::remove_dir(dir).unwrap();
    }

    fn job() -> std::sync::Arc<Progress> {
        std::sync::Arc::new(Progress::default())
    }

    /// A job's batch is counted: N planned, N done, the results as without a job.
    #[test]
    fn a_job_counts_its_runs() {
        let progress = job();
        let out = with_progress(&progress, || on_all_cores(40, |i| i * 2));
        assert_eq!(out, Ok((0..40).map(|i| i * 2).collect::<Vec<_>>()));
        assert_eq!((progress.total.load(Relaxed), progress.done.load(Relaxed)), (40, 40));
    }

    /// By hand: 1.5 s simulated of 4 s are 37 per cent, 5 s stay at 99; steps after it are not counted.
    #[test]
    fn a_long_run_is_counted_in_per_cent_of_its_time() {
        let progress = job();
        let done = || progress.done.load(Relaxed);
        with_progress(&progress, || {
            in_per_cent(4.0, || {
                (0..3).for_each(|_| stepped(0.5));
                assert_eq!((done(), progress.total.load(Relaxed)), (37, 100));
                (0..7).for_each(|_| stepped(0.5));
                assert_eq!(done(), 99);
            });
            progress.done.store(0, Relaxed);
            stepped(4.0);
        })
        .unwrap();
        assert_eq!(done(), 0);
    }

    /// Without a job nothing is counted or cancelled, and the job context is gone after `with_progress`.
    #[test]
    fn without_a_job_runs_are_as_before() {
        assert_eq!(on_all_cores(10, |i| i + 1), (1..=10).collect::<Vec<_>>());
        check_cancelled();
        let progress = job();
        with_progress(&progress, || ()).unwrap();
        assert!(current_job().is_none());
        assert_eq!(on_all_cores(3, |i| i), vec![0, 1, 2]);
        assert_eq!(progress.total.load(Relaxed), 0);
    }

    /// The run number 5 cancels: the job ends with `Cancelled`, and far fewer than all 1000 runs were started (each
    /// worker takes at most one more run after the flag is set, so not more than 6 plus the thread count).
    #[test]
    fn a_cancelled_job_stops_taking_runs() {
        let progress = job();
        let started = AtomicUsize::new(0);
        let out = with_progress(&progress, || {
            on_all_cores(1000, |i| {
                started.fetch_add(1, Relaxed);
                if i == 5 {
                    progress.cancel.store(true, Relaxed);
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            })
        });
        assert_eq!(out, Err(Cancelled));
        let started = started.load(Relaxed);
        assert!(started < 6 + threads() + 2, "{started} runs started");
        assert!(progress.done.load(Relaxed) <= started && progress.done.load(Relaxed) < 1000);
    }

    /// A nested batch inside a run belongs to the job: its cancel ends the outer batch with `Cancelled`, too.
    #[test]
    fn a_nested_batch_is_cancelled_too() {
        let progress = job();
        let started = AtomicUsize::new(0);
        let out = with_progress(&progress, || {
            on_all_cores(4, |_| {
                on_all_cores(500, |i| {
                    started.fetch_add(1, Relaxed);
                    if i == 3 {
                        progress.cancel.store(true, Relaxed);
                    }
                    std::thread::sleep(std::time::Duration::from_millis(1));
                })
            })
        });
        assert_eq!(out, Err(Cancelled));
        assert!(started.load(Relaxed) < 4 * 500);
    }

    /// A job cancelled before it starts runs nothing.
    #[test]
    fn a_job_cancelled_before_its_start_runs_nothing() {
        let progress = job();
        progress.cancel.store(true, Relaxed);
        let started = AtomicUsize::new(0);
        let out = with_progress(&progress, || {
            on_all_cores(50, |_| {
                started.fetch_add(1, Relaxed);
            })
        });
        assert_eq!((out, started.load(Relaxed)), (Err(Cancelled), 0));
    }

    /// A real panic in the job stays a panic (not `Cancelled`), whether it is in a run or in the job itself, and the
    /// job context is restored.
    #[test]
    fn a_real_panic_stays_a_panic() {
        let progress = job();
        let in_job = std::panic::catch_unwind(|| with_progress(&progress, || -> u8 { panic!("model failed") }));
        assert!(in_job.is_err_and(|p| !p.is::<Cancelled>()));
        let in_run = std::panic::catch_unwind(|| {
            with_progress(&progress, || {
                on_all_cores(8, |i| {
                    if i == 2 {
                        panic!("run failed")
                    }
                })
            })
        });
        assert!(in_run.is_err_and(|p| !p.is::<Cancelled>()));
        assert!(current_job().is_none());
    }

    /// `check_cancelled` raises inside a cancelled job and is silent in a job that is not, and outside any.
    #[test]
    fn check_cancelled_raises_only_in_a_cancelled_job() {
        check_cancelled();
        let progress = job();
        assert_eq!(with_progress(&progress, check_cancelled), Ok(()));
        progress.cancel.store(true, Relaxed);
        assert_eq!(with_progress(&progress, check_cancelled), Err(Cancelled));
        check_cancelled();
    }

    /// Sequential work plans and counts its steps in the job.
    #[test]
    fn sequential_steps_are_counted_in_the_job() {
        let progress = job();
        with_progress(&progress, || {
            plan_steps(3);
            (0..3).for_each(|_| step_done());
        })
        .unwrap();
        assert_eq!((progress.total.load(Relaxed), progress.done.load(Relaxed)), (3, 3));
    }
}
