//! What the platforms on legs share (on six struts, on cranks, on three): Newton's forward kinematics on the platform's
//! twist, started from a grid of joint positions, and the masses of the legs' two parts.
//!
//! The platform stands at its centre p, turned by R; its twist is xi = (v, w). Six closing conditions (the legs' lengths,
//! the planes legs are held in) have the rows of a 6 x 6 matrix G over the twist.

use crate::chain::Lu;
use crate::rigid::{M3, V3, add, cross, dot, exp, matmul};

/// A 6 x 6 matrix over the twist, by rows.
pub type M6 = [[f64; 6]; 6];

/// The largest miss of a closing condition, m, from which one more step takes Newton to the rounding.
const SETTLED: f64 = 1e-11;

/// The platform's place where every closing condition is met, by Newton's method on the twist from the centre `p` turned
/// by `r`: `at` gives what belongs to a place (its legs), `miss` how far each condition is from being met there, `rows`
/// their matrix G. `chord` is G^-1 near by, where known (`Anchors`): it serves instead of G's own as long as each step takes
/// the miss to less than a hundredth, which from the grid it does, so that nothing is eliminated; G's own elimination is
/// kept as long. Within `SETTLED` one step more: the rest is the rounding's (a miss asked to be smaller than that stops at
/// some places by their rounding, and stopping before it leaves noise in the pose, which the controller's differences of
/// the forward kinematics amplify). What belongs to the place is then of the one that last step went from, less than
/// `SETTLED` off. `None` where it does not converge within 40 steps or G is singular.
pub fn settle<L>(
    (mut p, mut r): (V3, M3),
    chord: Option<&M6>,
    at: impl Fn(V3, &M3) -> L,
    miss: impl Fn(V3, &L) -> [f64; 6],
    rows: impl Fn(&L) -> M6,
) -> Option<(V3, M3, L)> {
    let (mut here, mut last) = (at(p, &r), f64::INFINITY);
    let (mut chord, mut kept) = (chord, None);
    for _ in 0..40 {
        let off = miss(p, &here);
        let worst = off.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if !worst.is_finite() || off.iter().any(|v| v.is_nan()) {
            return None;
        }
        if !(worst < 1e-2 * last) && last.is_finite() {
            (chord, kept) = (None, None);
        }
        let step = match (chord, &kept) {
            (Some(inverse), _) => times(inverse, &off),
            (None, Some(g)) => Lu::solve(g, off)?,
            (None, None) => kept.insert(Lu::new(&rows(&here))?).solve(off)?,
        };
        (p, r) = moved((p, r), step);
        if worst < SETTLED {
            return Some((p, r, here));
        }
        here = at(p, &r);
        last = worst;
    }
    None
}

/// The place (p, R) moved by a twist: p + v, exp(w) R.
pub fn moved((p, r): (V3, M3), xi: [f64; 6]) -> (V3, M3) {
    (add(p, [xi[0], xi[1], xi[2]]), matmul(&exp([xi[3], xi[4], xi[5]]), &r))
}

/// m x.
pub fn times(m: &M6, x: &[f64; 6]) -> [f64; 6] {
    std::array::from_fn(|r| {
        m[r][0] * x[0] + m[r][1] * x[1] + m[r][2] * x[2] + m[r][3] * x[3] + m[r][4] * x[4] + m[r][5] * x[5]
    })
}

/// x with m x = b for a symmetric positive definite m (its lower half is read), by m = L D L^T; `None` where m is not
/// positive definite.
pub fn solve_mass(m: &M6, mut b: [f64; 6]) -> Option<[f64; 6]> {
    // l below the diagonal; each row's l d kept while the row is worked out.
    let (mut l, mut d) = ([[0.0; 6]; 6], [0.0; 6]);
    for i in 0..6 {
        let mut row = m[i];
        let mut pivot = m[i][i];
        for j in 0..i {
            for k in 0..j {
                row[j] -= row[k] * l[j][k];
            }
            l[i][j] = row[j] / d[j];
            pivot -= row[j] * l[i][j];
        }
        if !(pivot > 0.0) {
            return None;
        }
        d[i] = pivot;
        for j in 0..i {
            b[i] -= l[i][j] * b[j];
        }
    }
    for i in (0..6).rev() {
        b[i] /= d[i];
        for k in i + 1..6 {
            b[i] -= l[k][i] * b[k];
        }
    }
    Some(b)
}

/// The place at a point of a grid of joint positions Newton starts from (`Anchors`): the grid point's index, its joints,
/// the platform's place, the twist per joint and the closing conditions' G^-1 there.
#[derive(Debug, Clone, Copy)]
struct Anchor {
    key: [i64; 6],
    q: [f64; 6],
    place: (V3, M3),
    rates: M6,
    chord: M6,
}

/// Where the dynamics' Newton starts from: the place at the nearest point of a grid of joint positions, moved to the
/// joints by the twist per joint there. It depends on the joints alone, whatever was asked before, so a run, its replay
/// and a perturbed run give the same numbers. The last grid point's place is kept until the joints leave its cell, behind
/// a lock (a mechanism is `Send`, and the integrator calls it through `&self`).
#[derive(Debug, Default)]
pub struct Anchors(std::sync::Mutex<Option<Anchor>>);

impl Clone for Anchors {
    fn clone(&self) -> Self {
        Self(std::sync::Mutex::new(self.0.lock().ok().and_then(|a| *a)))
    }
}

impl Anchors {
    /// The start for the joints `q` (at most 6; the others 0) on a grid of `step`, and G^-1 at its grid point (`settle`);
    /// `find` gives the place, the twist per joint and G^-1 at a grid point's joints. `None` where it finds none.
    pub fn start(
        &self,
        q: &[f64],
        step: f64,
        find: impl FnOnce(&[f64; 6]) -> Option<((V3, M3), M6, M6)>,
    ) -> Option<((V3, M3), M6)> {
        let q: [f64; 6] = std::array::from_fn(|i| q.get(i).copied().unwrap_or(0.0));
        let key = q.map(|v| (v / step).round() as i64);
        let mut kept = self.0.lock().unwrap_or_else(|e| e.into_inner());
        let anchor = match *kept {
            Some(a) if a.key == key => a,
            _ => {
                let grid = key.map(|k| k as f64 * step);
                let (place, rates, chord) = find(&grid)?;
                *kept.insert(Anchor { key, q: grid, place, rates, chord })
            }
        };
        let off = std::array::from_fn(|i| q[i] - anchor.q[i]);
        Some((moved(anchor.place, times(&anchor.rates, &off)), anchor.chord))
    }
}

/// One body of a leg: its mass, its centre's distance from the joint it hangs on, its inertia across the leg about its
/// centre, and whether it hangs on the platform joint (else on the base joint).
#[derive(Debug, Clone, Copy)]
pub struct LegPart {
    pub mass: f64,
    pub centre: f64,
    pub inertia: f64,
    pub on_platform: bool,
}

/// A leg at a platform's place: the unit vector u from its base joint to its platform joint, its length, and the platform
/// joint's offset b from the platform's centre.
#[derive(Debug, Clone, Copy)]
pub struct LegAt {
    pub u: V3,
    pub length: f64,
    pub b: V3,
}

/// A leg part's motion at a pose and twist xi: its centre's velocity, and its direction's rate u'.
pub struct PartMotion {
    pub velocity: V3,
    pub turn: V3,
}

impl LegAt {
    /// The platform joint's velocity d', the direction's rate u' = (d' - u L') / L, and L'.
    fn rates(&self, (v, w): (V3, V3)) -> (V3, V3, f64) {
        let d = add(v, cross(w, self.b));
        let along = dot(self.u, d);
        (d, std::array::from_fn(|k| (d[k] - self.u[k] * along) / self.length), along)
    }

    /// The part's motion at the platform's twist (v, w): X' = c u' on the base joint, d' - c u' on the platform's.
    pub fn motion(&self, part: &LegPart, twist: (V3, V3)) -> PartMotion {
        let (d, turn, _) = self.rates(twist);
        let c = part.centre;
        let velocity = if part.on_platform { std::array::from_fn(|k| d[k] - c * turn[k]) } else { turn.map(|x| c * x) };
        PartMotion { velocity, turn }
    }

    /// Adds the parts' mass matrix over the twist to `mass` and what they take of the wrench at zero twist acceleration
    /// (their speed terms and their weight at `g`) to `held`.
    ///
    /// Only the platform joint's velocity d' = v + w x b moves a leg's parts, along the leg (the rod's part alone) and
    /// across it, both turning: with D = [1, -[b]x] (d' = D xi) and P = 1 - u u^T
    ///
    /// ```text
    /// T = across |P d'|^2 / 2 + along (u . d')^2 / 2,   M = across D^T D + (along - across) j j^T,  j = (u, b x u)
    /// across = m_b (c_b / L)^2 + I_b / L^2 + m_p (1 - c_p / L)^2 + I_p / L^2,   along = m_p
    /// ```
    ///
    /// and the force F at the joint (its wrench F, b x F) that holds them at xi' = 0, where the joint has d'' =
    /// w x (w x b) and the direction u'' = (d'' - 2 u' L' - u L'') / L, by d'Alembert with dX = (c / L) P dP (base), (1 -
    /// (c / L) P) dP (platform):
    ///
    /// ```text
    /// F = m_b (c / L) P (c u'' + g e_z) + m_p (1 - (c / L) P) (d'' - c u'' + g e_z) + (I_b + I_p) / L P u''
    /// ```
    pub fn add_parts(&self, parts: &[LegPart], twist: (V3, V3), g: f64, mass: &mut M6, held: &mut [f64; 6]) {
        let (u, b, l) = (self.u, self.b, self.length);
        let w = twist.1;
        let (d1, turn, rate) = self.rates(twist);
        let d2 = cross(w, cross(w, b));
        let rate2 = dot(turn, d1) + dot(u, d2);
        let u2: V3 = std::array::from_fn(|k| (d2[k] - 2.0 * turn[k] * rate - u[k] * rate2) / l);
        // What acts across the leg only (F's part under P), and what acts at the joint whole.
        let (mut across, mut along, mut turned, mut whole) = (0.0, 0.0, [0.0; 3], [0.0; 3]);
        for part in parts {
            let (m, i, c) = (part.mass, part.inertia, part.centre / l);
            let ahead: V3 = std::array::from_fn(|k| part.centre * u2[k]);
            if part.on_platform {
                let need = [d2[0] - ahead[0], d2[1] - ahead[1], d2[2] - ahead[2] + g];
                across += m * (1.0 - c) * (1.0 - c) + i / (l * l);
                along += m;
                for k in 0..3 {
                    whole[k] += m * need[k];
                    turned[k] += i / l * u2[k] - m * c * need[k];
                }
            } else {
                let need = [ahead[0], ahead[1], ahead[2] + g];
                across += m * c * c + i / (l * l);
                (0..3).for_each(|k| turned[k] += i / l * u2[k] + m * c * need[k]);
            }
        }
        let on_u = dot(u, turned);
        let force: V3 = std::array::from_fn(|k| whole[k] + turned[k] - u[k] * on_u);
        let moment = cross(b, force);
        let arm = cross(b, u);
        let j = [u[0], u[1], u[2], arm[0], arm[1], arm[2]];
        for r in 0..6 {
            held[r] += if r < 3 { force[r] } else { moment[r - 3] };
            for c in 0..6 {
                mass[r][c] += (along - across) * j[r] * j[c];
            }
        }
        let far = dot(b, b);
        // -[b]x beside the diagonal, [b]x below it.
        let skew = [[0.0, -b[2], b[1]], [b[2], 0.0, -b[0]], [-b[1], b[0], 0.0]];
        for r in 0..3 {
            mass[r][r] += across;
            mass[3 + r][3 + r] += across * far;
            for c in 0..3 {
                mass[r][3 + c] -= across * skew[r][c];
                mass[3 + r][c] += across * skew[r][c];
                mass[3 + r][3 + c] -= across * b[r] * b[c];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEG: LegAt = LegAt { u: [0.48, -0.6, 0.64], length: 0.5, b: [0.2, 0.1, -0.05] };
    const PARTS: [LegPart; 2] = [
        LegPart { mass: 3.0, centre: 0.15, inertia: 0.02, on_platform: false },
        LegPart { mass: 1.2, centre: 0.1, inertia: 0.006, on_platform: true },
    ];

    /// The mass matrix gives the parts' kinetic energy, worked out body by body from their velocities: T = xi^T M xi / 2 =
    /// sum m |X'|^2 / 2 + I |u'|^2 / 2, at a twist and, for the matrix' other entries, its halves alone; and it is
    /// symmetric.
    #[test]
    fn the_legs_parts_mass_matrix_gives_their_kinetic_energy() {
        let (mut mass, mut held) = ([[0.0; 6]; 6], [0.0; 6]);
        LEG.add_parts(&PARTS, ([0.0; 3], [0.0; 3]), 9.80665, &mut mass, &mut held);
        for xi in [[0.3, -0.2, 0.5, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.2, -0.7, 0.4], [0.3, -0.2, 0.5, 1.2, -0.7, 0.4]] {
            let twist = ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]);
            let by_body: f64 = PARTS
                .iter()
                .map(|part| {
                    let m = LEG.motion(part, twist);
                    0.5 * (part.mass * dot(m.velocity, m.velocity) + part.inertia * dot(m.turn, m.turn))
                })
                .sum();
            let whole = 0.5 * times(&mass, &xi).iter().zip(&xi).map(|(a, b)| a * b).sum::<f64>();
            assert!((whole - by_body).abs() < 1e-14, "{whole} against {by_body}");
        }
        (0..36).for_each(|k| assert!((mass[k / 6][k % 6] - mass[k % 6][k / 6]).abs() < 1e-15));
    }

    /// What the parts take at rest is their weight: the base part's centre at the share c / L of the platform joint's
    /// height, 3 kg x 0.3, the platform part's at 1 - 0.2: along the vertical, u_z^2 of what acts across the leg missing:
    /// F_z = g (0.9 (1 - 0.64^2) + 1.2 (1 - 0.2 (1 - 0.64^2))) = 9.80665 x (0.53136 + 1.058304) = 15.58928 N.
    /// In motion at xi' = 0 it is the rate of the parts' momentum over the twist: by central differences of D^T-weighted
    /// momenta of the leg carried on by the twist, power for power: xi . held = dT/dt + dV/dt.
    #[test]
    fn the_legs_parts_hold_their_weight_and_their_speed_terms_take_their_power() {
        let g = 9.80665;
        let (mut mass, mut held) = ([[0.0; 6]; 6], [0.0; 6]);
        LEG.add_parts(&PARTS, ([0.0; 3], [0.0; 3]), g, &mut mass, &mut held);
        assert!((held[2] - 15.58928).abs() < 1e-5, "{held:?}");
        let xi = [0.3, -0.2, 0.5, 1.2, -0.7, 0.4];
        let twist = ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]);
        // The energy with the leg carried on by the twist over h: the joint at P + d' h + d'' h^2 / 2 about the base joint.
        let energy = |h: f64| {
            let b = crate::rigid::mul(&exp(twist.1.map(|w| w * h)), LEG.b);
            let d: V3 = std::array::from_fn(|k| LEG.u[k] * LEG.length - LEG.b[k] + twist.0[k] * h + b[k]);
            let length = dot(d, d).sqrt();
            let leg = LegAt { u: d.map(|v| v / length), length, b };
            PARTS
                .iter()
                .map(|part| {
                    let m = leg.motion(part, twist);
                    let height = if part.on_platform { d[2] - part.centre * leg.u[2] } else { part.centre * leg.u[2] };
                    0.5 * (part.mass * dot(m.velocity, m.velocity) + part.inertia * dot(m.turn, m.turn))
                        + part.mass * g * height
                })
                .sum::<f64>()
        };
        let (mut mass, mut held) = ([[0.0; 6]; 6], [0.0; 6]);
        LEG.add_parts(&PARTS, twist, g, &mut mass, &mut held);
        let power: f64 = held.iter().zip(&xi).map(|(a, b)| a * b).sum();
        let rate = (energy(1e-5) - energy(-1e-5)) / 2e-5;
        assert!((power - rate).abs() < 1e-7 * rate.abs(), "{power} against {rate}");
    }

    /// m x = b with m = B^T B + 1 of a full B, back in b to rounding; no solution for a matrix that is not positive
    /// definite.
    #[test]
    fn a_mass_matrix_is_solved_by_its_factors() {
        let b: M6 = std::array::from_fn(|r| std::array::from_fn(|c| ((r * 7 + c * 3) % 11) as f64 - 4.0));
        let m: M6 = std::array::from_fn(|r| {
            std::array::from_fn(|c| (0..6).map(|k| b[k][r] * b[k][c]).sum::<f64>() + if r == c { 1.0 } else { 0.0 })
        });
        let want = [1.0, -2.0, 0.5, 3.0, 0.0, -1.0];
        let got = solve_mass(&m, times(&m, &want)).unwrap();
        got.iter().zip(want).for_each(|(a, b)| assert!((a - b).abs() < 1e-10, "{got:?}"));
        let mut flat = m;
        flat[2][2] = -1.0;
        assert!(solve_mass(&flat, want).is_none());
    }
}
