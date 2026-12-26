//! Impulse of the moving parts about the machine origin. Integrate the
//! external wrench, keep changes of linear and angular momentum separately.
//! No fictitious support measurement is used to certify a force balance.

use sim_core::FrameMomentum;

fn momentum(f: &FrameMomentum) -> [f64; 6] {
    let [x, y, z] = f.linear;
    let [a, b, c] = f.angular;
    [x, y, z, a, b, c]
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Impulse {
    /// Changes in p and H about the same fixed origin. N s, then N m s.
    pub change: [f64; 6],
    /// Integrated gravity and applied process wrench in the same units.
    pub external: [f64; 6],
    /// Integral of linear momentum minus change in first moment, kg m.
    pub first_residual: [f64; 3],
    /// Payload changes require the momentum flux of the exchanged mass.
    pub exchanged: bool,
    start: FrameMomentum,
    previous: FrameMomentum,
}

impl Impulse {
    pub(super) fn new(start: FrameMomentum) -> Self {
        Self { change: [0.; 6], external: [0.; 6], first_residual: [0.; 3], exchanged: false, start, previous: start }
    }

    pub(super) fn advance(&mut self, now: FrameMomentum, dt: f64) {
        let a = crate::base::static_load(&self.previous);
        let b = crate::base::static_load(&now);
        self.exchanged |= now.mass != self.previous.mass;
        for i in 0..6 {
            self.external[i] += 0.5 * dt * (a[i] + b[i]);
            self.change[i] = momentum(&now)[i] - momentum(&self.start)[i];
        }
        for i in 0..3 {
            self.first_residual[i] += 0.5 * dt * (self.previous.linear[i] + now.linear[i])
                - (now.first_moment[i] - self.previous.first_moment[i]);
        }
        self.previous = now;
    }

    /// Impulse transmitted *to* the support. Out of scope in a moving
    /// reference frame or across an unmeasured material transfer.
    pub fn to_support(&self, fixed: bool) -> Option<[f64; 6]> {
        let j = std::array::from_fn(|i| self.external[i] - self.change[i]);
        (fixed && !self.exchanged && j.iter().all(|v| v.is_finite())).then_some(j)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    /// A 2 kg mass at x=1 accelerates vertically from 0 to 2 m/s in
    /// 0.5 s. Δp_z=4 N s and ΔH_y=-4 N m s. Weight is -20 N at
    /// g=10, plus 2 N upward at x=3. External impulse is -9 N s
    /// with moment (20-6)*0.5=7 N m s. ∫p_z dt = 1 kg m.
    #[test]
    fn changing_momentum_at_an_offset_and_open_systems() {
        let mut f = FrameMomentum {
            mass: 2.,
            first_moment: [2., 0., 0.],
            gravity: [0., 0., -10.],
            external: [0., 0., 2.],
            external_at: [3., 0., 0.],
            ..Default::default()
        };
        let mut acc = Impulse::new(f);
        f.linear[2] = 4.;
        f.angular[1] = -4.;
        f.first_moment[2] = 1.;
        acc.advance(f, 0.5);
        // All the factors are integers or halves, exact in binary.
        assert_eq!(acc.change, [0., 0., 4., 0., -4., 0.]);
        assert_eq!(acc.to_support(true), Some([0., 0., -13., 0., 11., 0.]));
        assert_eq!(acc.first_residual, [0.; 3]);
        assert_eq!(acc.to_support(false), None);
        f.mass = 1.;
        acc.advance(f, 0.5);
        assert_eq!(acc.to_support(true), None);
    }
}
