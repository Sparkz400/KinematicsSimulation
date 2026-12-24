//! The linear delta with a rod broken (`Machine::set_fault`: `rod.1` to `rod.6`, `rod_break`, from severity 0.5; 2 n - 1 and 2 n
//! hang on carriage n) or with a rod not as it was built (`Loose::flawed_rod_parts`). From then on the plate is a rigid body on the rods left (`sim_components::loose`), its 13 states after all
//! others. The coordinates are the carriages' travels, the plate's velocity and its spin; what the lumped model puts of the rods at
//! carriage and plate is taken off there. The guides carry what the rods left pull with; that a single rod pulls beside the
//! carriage's middle is left out.

use super::*;
use sim_components::loose::{Loose, Pose, Rod, STATES, Top, followed, reduced};

const N: usize = 9;

impl LinearDelta {
    pub(super) fn breakable(&self, cfg: &Config) -> Result<Option<Loose>, ConfigError> {
        let rods = (0..6).map(|r| Rod { on: self.joints(r).1, length: self.legs.l, mass: 0.5 * self.m_rods }).collect();
        let plate = self.m_plate - 3.0 * (1.0 - self.rod_share) * self.m_rods;
        Loose::from_config(cfg, &["rod_break"], rods, plate, [0.5 * ROD_WIDTH, self.ground()])
    }

    /// Rod r's joint on its carriage at travel 0, and the one on the plate from the plate's centre, as drawn: the two of a pair apart
    /// along the carriage's width.
    fn joints(&self, r: usize) -> (V3, V3) {
        let (c, s) = self.legs.azimuth[r / 2];
        let side = if r.is_multiple_of(2) { -0.5 } else { 0.5 } * self.rod_spacing;
        let at = |radius: f64| [radius * c - side * s, radius * s + side * c, 0.0];
        (at(self.column_radius), at(self.plate_radius))
    }

    /// The states of the machine with all its rods.
    pub(super) fn whole_len(&self) -> usize {
        if self.elastic { N_ELASTIC } else { N_RIGID }
    }

    pub(super) fn loose_pose(&self, s: &[f64]) -> Option<Pose> {
        self.loose.as_ref().and_then(|_| Pose::of(&s[self.whole_len()..]))
    }

    fn broken(&self) -> &Loose {
        self.loose.as_ref().expect("a loose plate is a broken machine's")
    }

    /// The plate's centre, held or loose.
    pub(super) fn plate(&self, s: &[f64]) -> V3 {
        self.loose_pose(s).map_or_else(|| self.pose(self.heights(s).0).0, |pose| pose.at)
    }

    fn tops(&self, h: V3) -> [Top<N>; 6] {
        std::array::from_fn(|r| {
            let (i, foot) = (r / 2, self.joints(r).0);
            let d = self.legs.dir[i];
            let jac = std::array::from_fn(|k| std::array::from_fn(|c| if c == i { d[k] } else { 0.0 }));
            Top { at: std::array::from_fn(|k| foot[k] + h[i] * d[k]), jac, accel: [0.0; 3] }
        })
    }

    fn speeds(&self, v: V3, pose: &Pose) -> [f64; N] {
        std::array::from_fn(|c| [v, pose.velocity, pose.spin][c / 3][c % 3])
    }

    /// A carriage without its share of the rods.
    fn bare_carriage(&self) -> f64 {
        self.m_c - self.rod_share * self.m_rods
    }

    fn carried(&self) -> f64 {
        self.payload_share * self.m_payload
    }

    /// M q'' = f of the carriages (without belts, guides and drives) and the plate.
    pub(super) fn loose_system(&self, s: &[f64], pose: &Pose) -> ([[f64; N]; N], [f64; N]) {
        let ((h, v), m) = (self.heights(s), self.bare_carriage());
        let (mut mass, mut f) = ([[0.0; N]; N], [0.0; N]);
        for k in 0..3 {
            mass[k][k] = m;
            f[k] = -self.g * m * self.legs.dir[k][2];
        }
        self.broken().assemble(
            pose,
            &self.tops(h),
            &self.speeds(v, pose),
            self.carried(),
            self.g,
            self.push,
            &mut mass,
            &mut f,
        );
        (mass, f)
    }

    /// `load` for the state as it is: with the plate loose, its and the rods' part solved for (`loose::reduced`), the carriages' own
    /// weight in the gravity and the rods' pull with the velocity terms.
    pub(super) fn load_now(&self, s: &[f64]) -> (M3, V3, V3) {
        let Some(pose) = self.loose_pose(s) else {
            let (h, v) = self.heights(s);
            return self.load(h, v);
        };
        let (mass, f) = self.loose_system(s, &pose);
        let r = reduced(&mass, &f);
        let gravity: V3 = std::array::from_fn(|k| -self.g * self.bare_carriage() * self.legs.dir[k][2]);
        (r.mass, std::array::from_fn(|k| gravity[k] - r.load[k]), gravity)
    }

    /// The loose plate's rates, `out` having the carriages'; zero while the plate is held.
    pub(super) fn loose_rates(&self, s: &[f64], out: &mut [f64]) {
        let at = self.whole_len();
        let Some(pose) = self.loose_pose(s) else { return out[at..].fill(0.0) };
        let (mass, f) = self.loose_system(s, &pose);
        let first = if self.elastic { 9 } else { 3 };
        let q = followed(mass, f, [out[first], out[first + 1], out[first + 2]]);
        let ((h, v), (platform, rods)) = (self.heights(s), out[at..].split_at_mut(STATES));
        pose.rates(&s[at..], &q[3..], platform);
        self.broken().rod_rates(&pose, &self.tops(h), &self.speeds(v, &pose), self.g, rods);
    }

    /// `guide_loads_at` with the plate loose: under what the rods left pull with.
    pub(super) fn loose_guide_loads(&self, s: &[f64], pose: &Pose) -> [(f64, V3); 3] {
        let (h, v) = self.heights(s);
        let (tops, speeds, mut force) = (self.tops(h), self.speeds(v, pose), [[0.0; 3]; 3]);
        for (r, _) in self.broken().left() {
            let (dir, pull, _) = self.broken().pull(r, pose, &tops[r], &speeds);
            (0..3).for_each(|i| force[r / 2][i] += pull * dir[i]);
        }
        std::array::from_fn(|k| {
            let (d, f) = (self.legs.dir[k], [force[k][0], force[k][1], force[k][2] - self.bare_carriage() * self.g]);
            let along = dot(f, d);
            let (extra, moments) = self.joint_moments(k, force[k], 1.0);
            (norm(std::array::from_fn(|i| f[i] - along * d[i])) + extra, moments)
        })
    }

    /// Kinetic, potential and elastic energy of carriages, plate and rods; what the rods' dampers take, W.
    pub(super) fn loose_energy(&self, s: &[f64], pose: &Pose) -> ([f64; 3], f64) {
        let ((h, v), m) = (self.heights(s), self.bare_carriage());
        let (mut parts, loss) =
            self.broken().energy(pose, &self.tops(h), &self.speeds(v, pose), self.carried(), self.g);
        parts[0] += 0.5 * m * dot(v, v);
        parts[1] += self.g * m * dot(h, self.legs.dir.map(|d| d[2]));
        (parts, loss)
    }

    /// The loose plate and the rods into `frame_momentum`; the mass that is left a carriage's.
    pub(super) fn loose_momentum(&self, s: &[f64], pose: &Pose, f: &mut sim_core::FrameMomentum) -> f64 {
        let (h, v) = self.heights(s);
        for (m, at, v) in self.broken().points(pose, &self.tops(h), &self.speeds(v, pose), self.carried()) {
            sim_components::base::add_point(f, m, at, v);
        }
        let spin = self.broken().spin_momentum(pose);
        (0..3).for_each(|k| f.angular[k] += spin[k]);
        self.bare_carriage()
    }

    /// The six rods as drawn, `None` for one that is gone.
    pub(super) fn rod_lines(&self, s: &[f64]) -> Vec<Option<[V3; 2]>> {
        let tops = self.tops(self.heights(s).0);
        if let Some(pose) = self.loose_pose(s) {
            return self.broken().lines(&pose, &tops);
        }
        let p = self.plate(s);
        (0..6).map(|r| Some([tops[r].at, std::array::from_fn(|k| p[k] + self.joints(r).1[k])])).collect()
    }

    /// The height of the floor that what breaks off falls to: under the plate and its payload at its lowest.
    fn ground(&self) -> f64 {
        sim_core::scene::lowest(&self.on_plate([0.0, 0.0, self.axes[2].min]))
    }

    /// The loose plate as drawn (it tilts), and what has come off.
    pub(super) fn loose_parts(&self, pose: &Pose, parts: &mut Vec<Part>) {
        parts.extend(self.on_plate([0.0; 3]).into_iter().map(|p| p.carried(&pose.rot, pose.at)));
        self.broken().draw(parts);
    }

    /// The plate comes loose where it is, level, and the broken rod falls.
    pub(super) fn come_loose(&mut self, s: &mut [f64]) {
        if !self.loose.as_ref().is_some_and(Loose::any_wrong) {
            return;
        }
        if self.loose_pose(s).is_none() {
            let (mut p, mut v, at) = ([0.0; 3], [0.0; 3], self.whole_len());
            self.tool_state(s, &mut p, &mut v);
            s[at..at + STATES].copy_from_slice(&Pose::level(p, v));
        }
        let Some(pose) = self.loose_pose(s) else { return };
        let ((h, v), at) = (self.heights(s), self.whole_len());
        let (tops, speeds) = (self.tops(h), self.speeds(v, &pose));
        self.loose.iter_mut().for_each(|l| l.drop_rods(&pose, &tops, &speeds, &mut s[at + STATES..]));
    }
}
