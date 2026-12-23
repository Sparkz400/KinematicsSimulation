//! The config as edited, with a number that tells one state of it from another, and what the views work out from it
//! without ever holding up the window.

use super::{Job, answer};
use sim_components::analysis::on_window;
use sim_core::Config;
use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::Instant;

/// The config as edited. Its version changes whenever it may have been changed, so that what is kept for a config is
/// kept by a number: comparing whole configs for each view and frame took longer than drawing the view.
#[derive(Debug)]
pub struct Edited {
    config: Config,
    version: u64,
}

pub(super) fn new_version() -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    NEXT.fetch_add(1, Relaxed)
}

impl Edited {
    pub fn new(config: Config) -> Self {
        Self { config, version: new_version() }
    }

    pub fn version(&self) -> u64 {
        self.version
    }

    /// `config` in its place; the one before is given back. The same config again keeps its version.
    pub fn replace(&mut self, config: Config) -> Config {
        if self.config != config {
            self.version = new_version();
        }
        std::mem::replace(&mut self.config, config)
    }
}

impl Deref for Edited {
    type Target = Config;
    fn deref(&self) -> &Config {
        &self.config
    }
}

impl DerefMut for Edited {
    fn deref_mut(&mut self) -> &mut Config {
        self.version = new_version();
        &mut self.config
    }
}

impl PartialEq<Config> for Edited {
    fn eq(&self, other: &Config) -> bool {
        self.config == *other
    }
}

impl PartialEq<Edited> for Config {
    fn eq(&self, other: &Edited) -> bool {
        *self == other.config
    }
}

/// A value worked out for a key. On the window's thread that is done in the background, one at a time and the newest
/// key next, and the value from before is given out meanwhile; a caller elsewhere (a test, a job) waits for it.
pub struct Kept<K, V> {
    of: Option<K>,
    value: Option<V>,
    job: Option<(K, Job<V>, Instant)>,
}

impl<K, V> Default for Kept<K, V> {
    fn default() -> Self {
        Self { of: None, value: None, job: None }
    }
}

impl<K: PartialEq + Clone, V: Send + 'static> Kept<K, V> {
    /// The value for `key`, or the last one there is while `make`'s work for it runs. `None` before the first.
    pub fn get<W>(&mut self, key: K, make: impl FnOnce() -> W) -> Option<&V>
    where
        W: FnOnce() -> V + Send + 'static,
    {
        if self.of.as_ref() == Some(&key) {
            // Work for a key left again meanwhile: nobody asks for it any more.
            self.job = None;
        } else if !on_window() {
            (self.value, self.of, self.job) = (Some(make()()), Some(key), None);
        } else {
            self.settle();
            if self.job.is_none() && self.of.as_ref() != Some(&key) {
                let work = make();
                self.job = Some((key, Job::spawn(move |_| Ok(work())), Instant::now()));
            }
        }
        self.value.as_ref()
    }

    /// Takes in what the background has worked out. Work that panicked leaves what was there, and is not tried again for
    /// the same key.
    pub fn settle(&mut self) {
        let Some(found) = self.job.as_ref().and_then(|(_, job, _)| answer(job)) else { return };
        self.of = self.job.take().map(|(of, ..)| of);
        self.value = found.ok().or(self.value.take());
    }

    /// Since when a value is being worked out.
    pub fn since(&self) -> Option<Instant> {
        self.job.as_ref().map(|(_, _, since)| *since)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_components::analysis::{Window, set_window};
    use std::sync::mpsc::channel;

    /// On the window's thread the value from before stays until the next is there, a key passed over is never worked on,
    /// and one gone back to needs no work.
    #[test]
    fn the_window_sees_the_last_value_until_the_next_is_worked_out() {
        let mut kept = Kept::<u32, u32>::default();
        assert_eq!(kept.get(1, || || 10), Some(&10), "elsewhere the caller waits");
        let before = set_window(Window::Yes);
        let (go, wait) = channel::<()>();
        let mut wait = Some(wait);
        assert_eq!(
            kept.get(2, || {
                let wait = wait.take().unwrap();
                move || wait.recv().map_or(0, |()| 20)
            }),
            Some(&10)
        );
        assert!(kept.since().is_some());
        assert_eq!(kept.get(3, || || panic!("one at a time")), Some(&10));
        go.send(()).unwrap();
        let start = Instant::now();
        while kept.get(4, || || 40) != Some(&40) {
            assert!(start.elapsed().as_secs() < 60);
            std::thread::yield_now();
        }
        assert_eq!(kept.get(5, || || 50), Some(&40));
        assert_eq!(kept.get(4, || || panic!("there already")), Some(&40));
        assert!(kept.since().is_none());
        set_window(before);
    }

    #[test]
    fn the_version_changes_with_the_config_and_only_then() {
        let config = |x: f64| {
            Config::parse(&format!("format_version = {}\nx = {x:?}", sim_core::config::FORMAT_VERSION)).unwrap()
        };
        let mut edited = Edited::new(config(1.0));
        let first = edited.version();
        assert_eq!(edited.replace(config(1.0)), config(1.0));
        assert_eq!(edited.version(), first);
        edited.replace(config(2.0));
        let second = edited.version();
        assert_ne!(second, first);
        edited.set("x", toml::Value::Float(3.0)).unwrap();
        assert_ne!(edited.version(), second);
        assert!(edited == config(3.0) && Edited::new(config(3.0)).version() != edited.version());
    }
}
