//! How the app shares the processor: the window, the renderer and the simulation go first, the analyses take what is
//! left.

use sim_components::analysis;

/// How many processors of `all` the analyses may use: all but three (the window's, the renderer's and the
/// simulation's), and half where there are few.
fn for_analyses(all: usize) -> usize {
    all.saturating_sub(3).max(all / 2).max(1)
}

/// Sets the analyses' share, and that their threads give way. Called once, at the app's start.
pub fn share() {
    analysis::set_max_threads(for_analyses(std::thread::available_parallelism().map_or(1, |n| n.get())));
    analysis::set_worker_start(give_way);
}

/// Puts this thread behind the window's, the renderer's and the simulation's where the processor is short: work nobody
/// sees each frame. It has no effect on a system without a rank per thread, or that refuses.
pub fn give_way() {
    rank::lower();
}

/// Puts this thread a step before other programs' where the processor is short: the window's, the renderer's and the
/// simulation's, for which a frame waits. The card needs 2 to 3 ms of a frame of 14 to 21 ms on a loaded machine: the rest
/// is waiting for a turn. One step only, so that sound and the desktop still go first. Windows allows it to every program,
/// macOS as a class of service; Linux only to one that may lower its nice value, and leaves the thread as it is otherwise.
pub fn go_first() {
    rank::raise();
}

#[cfg(windows)]
mod rank {
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetCurrentThread() -> *mut std::ffi::c_void;
        fn SetThreadPriority(thread: *mut std::ffi::c_void, priority: i32) -> i32;
        #[cfg(test)]
        fn GetThreadPriority(thread: *mut std::ffi::c_void) -> i32;
    }

    pub const LOWER: i32 = -1; // THREAD_PRIORITY_BELOW_NORMAL
    pub const HIGHER: i32 = 1; // THREAD_PRIORITY_ABOVE_NORMAL

    pub fn lower() {
        // SAFETY: the handle is this thread's own, always valid and not to be closed; the call only changes its rank.
        unsafe { SetThreadPriority(GetCurrentThread(), LOWER) };
    }

    pub fn raise() {
        // SAFETY: as above.
        unsafe { SetThreadPriority(GetCurrentThread(), HIGHER) };
    }

    #[cfg(test)]
    pub fn now() -> i32 {
        // SAFETY: as above, and it only reads.
        unsafe { GetThreadPriority(GetCurrentThread()) }
    }
}

#[cfg(target_os = "linux")]
mod rank {
    // From the C library the standard library is linked with. With `who` 0 Linux takes the calling thread alone.
    unsafe extern "C" {
        fn setpriority(which: i32, who: u32, nice: i32) -> i32;
        #[cfg(test)]
        fn getpriority(which: i32, who: u32) -> i32;
    }

    pub const LOWER: i32 = 10;
    pub const HIGHER: i32 = -5;

    pub fn lower() {
        // SAFETY: plain numbers in and out; it only changes this thread's rank.
        unsafe { setpriority(0, 0, LOWER) };
    }

    pub fn raise() {
        // SAFETY: as above.
        unsafe { setpriority(0, 0, HIGHER) };
    }

    #[cfg(test)]
    pub fn now() -> i32 {
        // SAFETY: as above, and it only reads.
        unsafe { getpriority(0, 0) }
    }
}

#[cfg(target_os = "macos")]
mod rank {
    // From libSystem, which every program is linked with.
    unsafe extern "C" {
        fn pthread_set_qos_class_self_np(class: u32, relative: i32) -> i32;
    }

    pub fn lower() {
        // SAFETY: plain numbers in and out; it only changes this thread's class. 0x11 is QOS_CLASS_UTILITY.
        unsafe { pthread_set_qos_class_self_np(0x11, 0) };
    }

    pub fn raise() {
        // SAFETY: as above. 0x21 is QOS_CLASS_USER_INTERACTIVE.
        unsafe { pthread_set_qos_class_self_np(0x21, 0) };
    }
}

#[cfg(not(any(windows, target_os = "linux", target_os = "macos")))]
mod rank {
    pub fn lower() {}
    pub fn raise() {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_window_the_renderer_and_the_simulation_keep_a_processor_each() {
        assert_eq!([1, 2, 4, 8, 16].map(for_analyses), [1, 1, 2, 5, 13]);
    }

    /// Only the thread that gives way does, not the one that started it. (On Linux one started under `nice` stays as
    /// low as it is.)
    #[cfg(any(windows, target_os = "linux"))]
    #[test]
    fn a_thread_that_gives_way_is_ranked_lower() {
        let here = rank::now();
        let there = std::thread::spawn(|| {
            give_way();
            rank::now()
        });
        assert_eq!(there.join().unwrap(), if cfg!(windows) { rank::LOWER } else { rank::LOWER.max(here) });
        assert_eq!(rank::now(), here);
    }

    /// The simulation's own thread is the one raised. Linux may refuse: then it keeps its rank, never a lower one.
    #[cfg(any(windows, target_os = "linux"))]
    #[test]
    fn a_thread_that_goes_first_is_ranked_higher() {
        let here = rank::now();
        let there = std::thread::spawn(|| {
            go_first();
            rank::now()
        });
        let there = there.join().unwrap();
        if cfg!(windows) {
            assert_eq!(there, rank::HIGHER);
        } else {
            assert!([rank::HIGHER, here].contains(&there), "{there}");
        }
        assert_eq!(rank::now(), here);
    }
}
