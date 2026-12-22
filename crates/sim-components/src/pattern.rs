//! What a fault's load on a motor's shaft looks like over the motion (`diagnose`): what the speed and the acceleration do not explain of it,
//! a pattern that comes back with every so much of a revolution, and a stretch of travel where all of it is.

use std::f64::consts::TAU;

/// The bins one period is folded into, and the highest order looked for, per revolution of the motor.
const FOLD: usize = 20;
const HIGHEST_ORDER: f64 = 40.0;
/// The periods the travel has to hold for a pattern to be one, and the orders tried for each revolution of it: below `SLOW`, where a
/// train of knocks has all its harmonics, more closely.
const FEWEST_PERIODS: f64 = 4.0;
const FINE: f64 = 24.0;
const COARSE: f64 = 6.0;
const SLOW: f64 = 5.0;
/// The orders that explain this share of what the best one does are its period too, or a multiple of it.
const SAME: f64 = 0.92;
/// The cells a revolution is cut into before it is folded: no wider than a bin at the highest order.
const CELLS: f64 = 800.0;
/// The stretches the travel is cut into, the share one place has to hold, and how much of the travel it may be.
const BINS: usize = 50;
const PLACE_SHARE: f64 = 0.8;
const PLACE_WIDTH: f64 = 0.16;
/// Below this share of its top speed an axis counts as standing.
pub const MOVING: f64 = 0.02;

/// `values` where `moving`, less the best mix of `columns` (least squares); 0 elsewhere.
pub fn unexplained(values: &[f64], columns: &[Vec<f64>], moving: &[bool]) -> Vec<f64> {
    let size = |c: &Vec<f64>| c.iter().zip(moving).filter(|(_, m)| **m).fold(0.0f64, |s, (v, _)| s.max(v.abs()));
    let columns: Vec<(&Vec<f64>, f64)> = columns.iter().map(|c| (c, size(c))).filter(|(_, s)| *s > 0.0).collect();
    let k = columns.len();
    let mut a = vec![vec![0.0; k + 1]; k];
    let mut row = vec![0.0; k];
    for i in (0..values.len()).filter(|&i| moving[i]) {
        for (r, (c, s)) in row.iter_mut().zip(&columns) {
            *r = c[i] / s;
        }
        for (line, r) in a.iter_mut().zip(&row) {
            line.iter_mut().zip(row.iter().chain(std::iter::once(&values[i]))).for_each(|(l, v)| *l += r * v);
        }
    }
    // Gauss-Jordan; a column the others already make takes no part.
    let whole: Vec<f64> = (0..k).map(|j| a[j][j]).collect();
    let mut used = vec![false; k];
    for j in 0..k {
        if a[j][j] <= 1e-9 * whole[j] {
            continue;
        }
        used[j] = true;
        let pivot: Vec<f64> = a[j].iter().map(|v| v / a[j][j]).collect();
        for (i, line) in a.iter_mut().enumerate() {
            let f = line[j];
            if i == j {
                line.copy_from_slice(&pivot);
            } else {
                line.iter_mut().zip(&pivot).for_each(|(l, p)| *l -= f * p);
            }
        }
    }
    let part = |i: usize| (0..k).filter(|&j| used[j]).map(|j| a[j][k] * columns[j].0[i] / columns[j].1).sum::<f64>();
    (0..values.len()).map(|i| if moving[i] { values[i] - part(i) } else { 0.0 }).collect()
}

/// A pattern that comes back `order` times per revolution.
#[derive(Debug, Clone, PartialEq)]
pub struct Periodic {
    pub order: f64,
    /// Its share of the variance.
    pub share: f64,
    /// What the healthy machine has at the same order: over the pattern found, and as a share of the healthy machine's own variance.
    pub own: f64,
    pub own_share: f64,
    /// How often it comes over the travel.
    pub periods: f64,
}

/// The pattern of `values` over the motor's `angle` that comes back most truly: the travel's even periods laid over each other, its odd
/// ones too, and the two profiles multiplied, so that noise and what is at one place only come to nothing, and a train of knocks counts as
/// a sine does. The highest order of those that explain about as much (every multiple of a period is one too). A pattern that turns round
/// with the motion (a drag's) is read with the speed's sign as well. `healthy` is the same reading of the healthy machine.
pub fn periodic(angle: &[f64], values: &[f64], healthy: &[f64]) -> Option<Periodic> {
    let steps: Vec<f64> = (0..angle.len()).map(|i| if i > 0 { angle[i] - angle[i - 1] } else { 0.0 }).collect();
    let (low, high) = angle.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
    let fastest = steps.iter().fold(0.0f64, |m, d| m.max(d.abs()));
    let revolutions = (high - low) / TAU;
    // (Beyond this order two samples a period are not there at the top speed.)
    let (first, last) = (FEWEST_PERIODS / revolutions, HIGHEST_ORDER.min(0.8 * std::f64::consts::PI / fastest));
    if !(first < last) {
        return None;
    }
    let turned: f64 = steps.iter().map(|d| d.abs()).sum();
    // The reading over the angle, less its mean: the angle turned in each cell and the reading's integral over it, and the whole of its
    // squares. Each step fills the cells it crosses, so that the samples' own beat with a period leaves no pattern.
    let over_angle = |v: &[f64], signed: bool| -> (Vec<(f64, f64)>, f64) {
        let y: Vec<f64> = v.iter().zip(&steps).map(|(v, d)| if signed { v * d.signum() } else { *v }).collect();
        let mean = y.iter().zip(&steps).map(|(y, d)| y * d.abs()).sum::<f64>() / turned;
        let mut cells = vec![(0.0, 0.0); (revolutions * CELLS) as usize + 1];
        for (i, d) in steps.iter().enumerate().skip(1) {
            let parts = (d.abs() / TAU * CELLS).ceil().max(1.0);
            for part in 0..parts as usize {
                let along = (part as f64 + 0.5) / parts;
                let cell = &mut cells[((angle[i - 1] + along * d - low) / TAU * CELLS) as usize];
                let y = y[i - 1] + along * (y[i] - y[i - 1]) - mean;
                *cell = (cell.0 + d.abs() / parts, cell.1 + d.abs() / parts * y);
            }
        }
        (cells, y.iter().zip(&steps).map(|(y, d)| d.abs() * (y - mean).powi(2)).sum())
    };
    let fold = |cells: &[(f64, f64)], order: f64| -> f64 {
        let mut bins = [(0.0, 0.0); 2 * FOLD];
        for (i, cell) in cells.iter().enumerate() {
            let half = (0.5 * order * (i as f64 + 0.5) / CELLS).fract();
            let bin = &mut bins[(half * (2 * FOLD) as f64) as usize];
            *bin = (bin.0 + cell.0, bin.1 + cell.1);
        }
        let (even, odd) = bins.split_at(FOLD);
        even.iter()
            .zip(odd)
            .filter(|(e, o)| e.0 > 0.0 && o.0 > 0.0)
            .map(|(e, o)| 2.0 * e.1 * o.1 / (e.0 * o.0).sqrt())
            .sum()
    };
    let pitch = |order: f64| 1.0 / (revolutions * if order < SLOW { FINE } else { COARSE });
    let orders: Vec<f64> =
        std::iter::successors(Some(first), |o| Some(o + pitch(*o))).take_while(|o| *o < last).collect();
    let mut best: Option<Periodic> = None;
    for signed in [false, true] {
        let (y, whole) = over_angle(values, signed);
        if !(whole > 0.0) {
            continue;
        }
        let spectrum: Vec<f64> = orders.iter().map(|o| fold(&y, *o) / whole).collect();
        let most = spectrum.iter().fold(0.0f64, |m, v| m.max(*v));
        let Some(mut at) = spectrum.iter().rposition(|v| *v >= SAME * most && most > 0.0) else { continue };
        while at > 0 && spectrum[at - 1] > spectrum[at] {
            at -= 1;
        }
        let near = (-10..=10).map(|i| orders[at] + pitch(orders[at]) * 0.1 * f64::from(i));
        let (order, share) = near.map(|o| (o, fold(&y, o) / whole)).max_by(|a, b| a.1.total_cmp(&b.1))?;
        if best.as_ref().is_none_or(|b| share > b.share) {
            let (cells, all) = over_angle(healthy, signed);
            let own = fold(&cells, order);
            best = Some(Periodic {
                order,
                share,
                own: own / (share * whole),
                own_share: own / all,
                periods: order * revolutions,
            });
        }
    }
    best
}

/// A stretch of travel that holds `share` of the squares of a signal, per place and not per time.
#[derive(Debug, Clone, PartialEq)]
pub struct Stretch {
    pub from: f64,
    pub to: f64,
    pub share: f64,
    /// The times the axis goes through it, and the weakest of them over the strongest.
    pub passes: usize,
    pub alike: f64,
    /// Whether it touches an end of the motion, where every reversal shows.
    pub at_an_end: bool,
    /// How much of its whole range the acceleration goes through in there, at most in one pass: a place where the motion itself changes shows it.
    pub turns: f64,
}

/// The narrowest such stretch of the travel `x`, while the axis moves (`speed`). `None` where it is wider than `PLACE_WIDTH` of it.
pub fn stretch(x: &[f64], speed: &[f64], acceleration: &[f64], values: &[f64]) -> Option<Stretch> {
    let (low, high) = x.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
    let top = speed.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    if !(high - low > 0.0 && top > 0.0) {
        return None;
    }
    let bin = |x: f64| (((x - low) / (high - low) * BINS as f64) as usize).min(BINS - 1);
    let moves = |i: usize| speed[i].abs() > MOVING * top;
    let mut bins = vec![(0.0, 0usize); BINS];
    for i in (0..x.len()).filter(|&i| moves(i)) {
        let b = &mut bins[bin(x[i])];
        *b = (b.0 + values[i] * values[i], b.1 + 1);
    }
    let mean: Vec<f64> = bins.iter().map(|(sum, n)| if *n > 0 { sum / *n as f64 } else { 0.0 }).collect();
    let whole: f64 = mean.iter().sum();
    if !(whole > 0.0) {
        return None;
    }
    let (a, width, share) = (1..=(PLACE_WIDTH * BINS as f64) as usize).find_map(|width| {
        let held = |a: usize| mean[a..a + width].iter().sum::<f64>() / whole;
        let a = (0..=BINS - width).max_by(|a, b| held(*a).total_cmp(&held(*b)))?;
        (held(a) >= PLACE_SHARE).then(|| (a, width, held(a)))
    })?;
    // Each time through it: its RMS there.
    let (mut each, mut now, mut range) = (Vec::new(), (0.0, 0usize), 0.0f64);
    let span = |values: &mut dyn Iterator<Item = f64>| {
        let (low, high) = values.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v), h.max(v)));
        high - low
    };
    for i in 0..=x.len() {
        if i < x.len() && moves(i) && (a..a + width).contains(&bin(x[i])) {
            now = (now.0 + values[i] * values[i], now.1 + 1);
        } else if now.1 > 0 {
            each.push((now.0 / now.1 as f64).sqrt());
            range = range.max(span(&mut acceleration[i - now.1..i].iter().copied()));
            now = (0.0, 0);
        }
    }
    let (least, most) = each.iter().fold((f64::INFINITY, 0.0f64), |(l, m), v| (l.min(*v), m.max(*v)));
    let at = |i: usize| low + (high - low) * i as f64 / BINS as f64;
    Some(Stretch {
        from: at(a),
        to: at(a + width),
        share,
        passes: each.len(),
        alike: least / most,
        at_an_end: a == 0 || a + width == BINS,
        turns: range / span(&mut acceleration.iter().copied()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A shaft that speeds up and slows down again over 12 revolutions and turns back, sampled 8000 times.
    fn shaft() -> Vec<f64> {
        (0..8000).map(|i| 6.0 * TAU * (1.0 - (TAU * i as f64 / 8000.0).cos())).collect()
    }

    /// 0.3 sin(3.585 a) is found at 3.585 and is all there is; a drag's ripple, which turns round with the motion, at its 2; a tooth that knocks for a
    /// tenth of each pass, 2.4 times per revolution, at 2.4 and not at a harmonic, each of which is a smaller part of it: the means over 20 bins keep, by
    /// hand, 0.794 of the variance of a half sine over two of them. At
    /// one place only (three revolutions from the start) the same knock is no pattern but a stretch, passed twice.
    #[test]
    fn a_pattern_is_found_at_its_own_order_and_a_place_is_none() {
        let angle = shaft();
        let none = vec![0.0; angle.len()];
        let find = |values: &[f64]| periodic(&angle, values, &none).unwrap();
        let sine = find(&angle.iter().map(|a| 0.3 * (3.585 * a).sin()).collect::<Vec<_>>());
        assert!((sine.order - 3.585).abs() < 0.01 && sine.share > 0.95, "{sine:?}");
        let sign = |i: usize| if i < 4000 { 1.0 } else { -1.0 };
        let drag = find(&angle.iter().enumerate().map(|(i, a)| sign(i) * (1.0 + (2.0 * a).cos())).collect::<Vec<_>>());
        assert!((drag.order - 2.0).abs() < 0.01 && drag.share > 0.95, "{drag:?}");
        let knock = |u: f64| if u < 0.1 { (10.0 * std::f64::consts::PI * u).sin() } else { 0.0 };
        let tooth = find(&angle.iter().map(|a| knock((2.4 * a / TAU).fract())).collect::<Vec<_>>());
        assert!((tooth.order - 2.4).abs() < 0.01 && (tooth.share - 0.794).abs() < 0.01, "{tooth:?}");
        let once: Vec<f64> = angle.iter().map(|a| knock((a / TAU - 3.0).max(0.0))).collect();
        assert!(find(&once).share < 0.1, "{:?}", find(&once));
        let speed: Vec<f64> = (0..8000).map(|i| (TAU * i as f64 / 8000.0).sin()).collect();
        let place = stretch(&angle, &speed, &speed, &once).unwrap();
        assert!(place.from <= 3.05 * TAU && 3.05 * TAU <= place.to && place.passes == 2, "{place:?}");
        assert!(place.alike > 0.9 && !place.at_an_end, "{place:?}");
    }

    /// What goes with the motion leaves nothing, whatever the mix and with a column the others already make; a ripple beside it stays.
    #[test]
    fn what_the_motion_explains_is_taken_out() {
        let n = 1000;
        let speed: Vec<f64> = (0..n).map(|i| (TAU * i as f64 / n as f64).sin()).collect();
        let twice: Vec<f64> = speed.iter().map(|v| 2.0 * v).collect();
        let columns = [vec![1.0; n], speed.clone(), twice];
        let moving: Vec<bool> = speed.iter().map(|v| v.abs() > 0.01).collect();
        let ripple = |i: usize| 0.1 * (40.0 * TAU * i as f64 / n as f64).sin();
        let values: Vec<f64> = (0..n).map(|i| 3.0 - 5.0 * speed[i] + ripple(i)).collect();
        let rest = unexplained(&values, &columns, &moving);
        for i in (0..n).filter(|&i| moving[i]) {
            assert!((rest[i] - ripple(i)).abs() < 2e-3, "{i}: {} for {}", rest[i], ripple(i));
        }
    }
}
