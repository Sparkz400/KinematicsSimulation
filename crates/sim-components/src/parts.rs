//! The parts a belt brings (`[conveyor.source]`, a line's belt): when each comes, how it lies, which kind it is and how
//! far off the camera sees it. Everything about part `k` follows from the seed and `k` alone, by arithmetic that is the
//! same on every computer, so the same seed gives the same parts everywhere and to everyone who asks.

use sim_core::{Config, ConfigError};

/// One kind of part: its name, its share of the stream (the shares are weights) and where it is placed (empty: the
/// conveyor's `place`).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Kind {
    pub name: String,
    pub share: f64,
    pub place: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PartSource {
    seed: u64,
    /// Random arrivals: the mean time between two parts, and the least, s. `None`: the conveyor's own pattern.
    random: Option<[f64; 2]>,
    /// How far a part lies from the grip pose at most, either way, per tool axis (m, or rad on a rotation axis), evenly
    /// spread; and how far the camera is off likewise. Empty: not at all.
    spread: Vec<f64>,
    camera: Vec<f64>,
    kinds: Vec<Kind>,
    /// Which numbers of the stream each axis takes: empty, each its own. On a line the axes that do the same on two
    /// machines take the same (0 along the belt, 1 across, 2 up, 3 the turn).
    #[serde(default)]
    channels: Vec<u64>,
    /// Random arrivals: when part `first + i` passes, kept as far ahead as `ahead` was asked.
    first: u64,
    times: std::collections::VecDeque<f64>,
}

/// The `n`th number of a stream of its own per seed and `channel`, even in 0..1 (splitmix64 of the three).
pub fn unit(seed: u64, channel: u64, n: u64) -> f64 {
    let mix = |z: u64| {
        let z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    };
    (mix(mix(mix(seed) ^ channel) ^ n) >> 11) as f64 / (1u64 << 53) as f64
}

/// The natural logarithm of a positive normal number out of its bits and the series of artanh, by `+ - * /` alone: the
/// platform's `ln` may differ in the last digit from one computer to the next.
fn ln(x: f64) -> f64 {
    let bits = x.to_bits();
    let mut exponent = ((bits >> 52) & 0x7ff) as i64 - 1023;
    let mut mantissa = f64::from_bits((bits & 0x000f_ffff_ffff_ffff) | 0x3ff0_0000_0000_0000);
    if mantissa > std::f64::consts::SQRT_2 {
        (mantissa, exponent) = (mantissa / 2.0, exponent + 1);
    }
    // At most 0.1716, whose 23rd power is below 1e-17.
    let z = (mantissa - 1.0) / (mantissa + 1.0);
    let series = (0..12).rev().fold(0.0, |sum, i| sum * z * z + 1.0 / (2 * i + 1) as f64);
    2.0 * z * series + exponent as f64 * std::f64::consts::LN_2
}

/// The `n`th of a stream of random times with this mean, spread as those of things that happen by chance (exponentially):
/// how long a machine runs to its next breakdown, how long its repair takes.
pub fn chance(seed: u64, channel: u64, n: u64, mean: f64) -> f64 {
    -mean * ln(1.0 - unit(seed, channel, n))
}

impl PartSource {
    /// `random`: the mean and the least time between two parts, s.
    pub fn new(seed: u64, random: Option<[f64; 2]>, spread: Vec<f64>, camera: Vec<f64>, kinds: Vec<Kind>) -> Self {
        let mut source =
            Self { seed, random, spread, camera, kinds, channels: vec![], first: 0, times: Default::default() };
        source.ahead(0, 1);
        source
    }

    /// With the axes' own `channels`.
    pub fn on(mut self, channels: Vec<u64>) -> Self {
        self.channels = channels;
        self
    }

    /// `[conveyor.source]` for a tool of `axes` axes on a belt that brings a part every `mean` seconds; `None` without
    /// the table: the conveyor's pattern, every part on the grip pose.
    pub fn from_config(cfg: &Config, axes: usize, mean: f64) -> Result<Option<Self>, ConfigError> {
        if cfg.get("conveyor.source").is_err() {
            return Ok(None);
        }
        let path = |key: &str| format!("conveyor.source.{key}");
        let bad = |key: &str| ConfigError::Invalid(path(key));
        let arrival = cfg.get(&path("arrival"))?.as_str().ok_or_else(|| ConfigError::Type(path("arrival")))?;
        let least = cfg.non_negative(&path("min_gap_s"))?;
        let random = match arrival {
            "pattern" => None,
            "random" if least < mean => Some([mean, least]),
            "random" => return Err(bad("min_gap_s")),
            _ => return Err(bad("arrival")),
        };
        let seed = cfg.get(&path("seed"))?.as_integer().filter(|s| *s >= 0).ok_or_else(|| bad("seed"))?;
        let widths = |key: &str| -> Result<Vec<f64>, ConfigError> {
            let v = cfg.f64s(&path(key))?;
            let fits = v.len() == axes && v.iter().all(|x| x.is_finite() && *x >= 0.0);
            if fits { Ok(v) } else { Err(bad(key)) }
        };
        let kinds = cfg.array(&path("kinds"))?.iter().map(|k| Kind::read(k, axes)).collect::<Option<Vec<_>>>();
        let kinds = kinds.ok_or_else(|| bad("kinds"))?;
        Ok(Some(Self::new(seed as u64, random, widths("spread")?, widths("camera_error")?, kinds)))
    }

    /// Whether the parts come at times of their own and not by the conveyor's pattern.
    pub fn random(&self) -> bool {
        self.random.is_some()
    }

    /// Keeps the times of the parts `from` to `to`, and forgets those before.
    pub fn ahead(&mut self, from: u64, to: u64) {
        let Some([mean, least]) = self.random else { return };
        while self.first + (self.times.len() as u64) <= to {
            let k = self.first + self.times.len() as u64;
            // An exponential time on top of the least gap: with none, a Poisson stream.
            let gap = least - (mean - least) * ln(1.0 - unit(self.seed, 0, k));
            self.times.push_back(self.times.back().copied().unwrap_or(0.0) + gap);
        }
        // The last one stays: the next is counted from it.
        while self.first < from && self.times.len() > 1 {
            self.times.pop_front();
            self.first += 1;
        }
    }

    /// When part `k` passes the belt's start, s: with random arrivals, for one kept (`ahead`); one before is long gone,
    /// one beyond not yet to come.
    pub fn time(&self, k: u64) -> f64 {
        if k < self.first { 0.0 } else { self.times.get((k - self.first) as usize).copied().unwrap_or(f64::INFINITY) }
    }

    fn widths(&self, widths: &[f64], channel: u64, k: u64) -> Vec<f64> {
        let of = |i: usize| self.channels.get(i).copied().unwrap_or(i as u64);
        let one = |(i, w): (usize, &f64)| w * (2.0 * unit(self.seed, channel + of(i), k) - 1.0);
        widths.iter().enumerate().map(one).collect()
    }

    /// How part `k` lies off the grip pose, per tool axis.
    pub fn lies(&self, k: u64) -> Vec<f64> {
        self.widths(&self.spread, 100, k)
    }

    /// On a line: how far part `k` lies beside the belt's middle, in the line's +y, m.
    pub fn beside(&self, k: u64) -> f64 {
        let across = self.channels.iter().position(|c| *c == 1);
        across.map_or(0.0, |i| self.spread[i].abs() * (2.0 * unit(self.seed, 101, k) - 1.0))
    }

    /// Where the camera sees it, off the grip pose.
    pub fn seen(&self, k: u64) -> Vec<f64> {
        let mut seen = self.lies(k);
        seen.iter_mut().zip(self.widths(&self.camera, 200, k)).for_each(|(l, c)| *l += c);
        seen
    }

    /// Which kind part `k` is; `None` where all are alike.
    pub fn kind(&self, k: u64) -> Option<&Kind> {
        self.kinds.get(self.kind_number(k)?)
    }

    /// Its place among the kinds.
    pub fn kind_number(&self, k: u64) -> Option<usize> {
        let mut at = unit(self.seed, 1, k) * self.kinds.iter().map(|k| k.share).sum::<f64>();
        let within = |kind: &Kind| {
            at -= kind.share;
            at < 0.0
        };
        // The last one where the shares' sum rounds below their parts.
        self.kinds.iter().position(within).or(self.kinds.len().checked_sub(1))
    }
}

impl Kind {
    /// `{ name, share, place }`, the place a pose of `axes` axes; `None` where it is not one.
    fn read(item: &toml::Value, axes: usize) -> Option<Self> {
        let table = item.as_table()?;
        let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
        let place: Vec<f64> = table.get("place")?.as_array()?.iter().map(number).collect::<Option<_>>()?;
        let share = number(table.get("share")?).filter(|s| *s > 0.0 && s.is_finite())?;
        let fits = table.len() == 3 && place.len() == axes && place.iter().all(|x| x.is_finite());
        fits.then_some(Self { name: table.get("name")?.as_str()?.into(), share, place })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `ln` is the platform's to a few last digits.
    #[test]
    fn the_logarithm_is_one() {
        for i in 1..2000 {
            let x = i as f64 / 1000.0;
            assert!((ln(x) - x.ln()).abs() < 1e-15 * (1.0 + x.ln().abs()), "ln {x}: {} against {}", ln(x), x.ln());
        }
        assert!((ln(1e-16) - 1e-16f64.ln()).abs() < 1e-13);
    }

    /// 100 000 parts every 0.5 s on average, never two within 0.1 s: the mean is 0.5 s to 4 standard errors of
    /// 0.4 / sqrt(1e5) s, the exponential part's variance its mean squared, 0.16 s². The kinds come by their shares, the
    /// offsets fill their width evenly (variance w² / 3), and forgetting the past changes nothing. The first numbers are
    /// written down: another computer has to give them too.
    #[test]
    fn a_random_stream_has_its_mean_its_least_gap_and_its_shares() {
        let kind = |name: &str, share: f64| Kind { name: name.into(), share, place: vec![] };
        let new =
            || PartSource::new(7, Some([0.5, 0.1]), vec![0.03, 0.0], vec![], vec![kind("a", 3.0), kind("b", 1.0)]);
        let (n, mut all, mut short) = (100_000u64, new(), new());
        all.ahead(0, n);
        for k in 0..2000 {
            short.ahead(k, k + 5);
            assert_eq!(short.time(k + 5), all.time(k + 5));
        }
        let gaps: Vec<f64> = (1..=n).map(|k| all.time(k) - all.time(k - 1)).collect();
        let mean = gaps.iter().sum::<f64>() / n as f64;
        let variance = gaps.iter().map(|g| (g - mean).powi(2)).sum::<f64>() / n as f64;
        assert!((mean - 0.5).abs() < 4.0 * 0.4 / (n as f64).sqrt(), "{mean}");
        assert!((variance - 0.16).abs() < 0.005 && gaps.iter().all(|g| *g >= 0.1 - 1e-9), "{variance}");
        let share = (0..n).filter(|k| all.kind(*k).unwrap().name == "a").count() as f64 / n as f64;
        assert!((share - 0.75).abs() < 4.0 * (0.75f64 * 0.25 / n as f64).sqrt(), "{share}");
        let lies: Vec<f64> = (0..n).map(|k| all.lies(k)[0]).collect();
        let square = lies.iter().map(|x| x * x).sum::<f64>() / n as f64;
        assert!((square - 0.03f64.powi(2) / 3.0).abs() < 5e-6 && lies.iter().all(|x| x.abs() <= 0.03), "{square}");
        assert!(all.lies(3)[1] == 0.0 && all.seen(3) == all.lies(3));
        assert_eq!([unit(1, 0, 0), unit(1, 0, 1), unit(2, 5, 9)].map(f64::to_bits), WRITTEN_DOWN);
    }

    const WRITTEN_DOWN: [u64; 3] = [4_604_421_821_566_923_184, 4_601_295_519_599_480_542, 4_580_826_846_409_076_512];
}
