//! The machine's sound: what its motors, gearboxes, belts and bearings turn at, made audible. The frequencies are physics:
//! orders of the motor's turns from the config (`sim_components::disturb::order` has the gears' and bearings') and the
//! drive's pulse frequency. The levels follow current and speed, but how loud each part is, is an estimate (`sound.toml`).
//! Nothing here opens a sound device but `play`, and that only once the user has switched the sound on.

use bevy::prelude::*;
use sim_app::model::Model;
use sim_app::session::Switched;
use sim_components::disturb::{Order, order};
use sim_core::Config;
use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock, Mutex};

/// A part of the sound (`sound.toml`).
#[derive(Debug, Clone, Copy, serde::Deserialize)]
struct Law {
    level: f32,
    idle: f32,
    speed_exponent: f32,
}

impl Law {
    /// The level at a share of the rated current and of the top speed.
    fn at(&self, load: f32, speed: f32) -> f32 {
        self.level * (self.idle + (1.0 - self.idle) * load.min(2.0)) * speed.min(1.0).powf(self.speed_exponent)
    }
}

#[derive(Debug, Clone, Copy, serde::Deserialize)]
struct Knock {
    level: f32,
    hz: f32,
    decay_s: f32,
}

#[derive(Debug, serde::Deserialize)]
struct Laws {
    ripple: Law,
    cogging: Law,
    pulse: Law,
    gear: Law,
    belt: Law,
    screw: Law,
    bearing: Law,
    brake: Knock,
    valve: Knock,
    change: Change,
}

#[derive(Debug, serde::Deserialize)]
struct Change {
    time_s: f32,
}

static LAWS: LazyLock<Laws> =
    LazyLock::new(|| toml::from_str(include_str!("../sound.toml")).expect("sound.toml is part of the app"));

/// A tone, or a noise round a frequency.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Tone {
    pub hz: f32,
    pub level: f32,
}

/// What a motor turns: how often each part of its sound comes per radian of it (per metre of a linear motor), in cycles.
#[derive(Debug, Clone, PartialEq)]
pub struct Motor {
    ripple: f64,
    cogging: f64,
    electrical: f64,
    gear: Option<f64>,
    belt: Option<f64>,
    screw: Option<f64>,
    bearing: f64,
    /// Hz, 0 where the drive has no such thing.
    pulse: f64,
    rated_current: f64,
    top_speed: f64,
}

impl Motor {
    /// The motor `id` of the config; `None` where it lacks a value this needs.
    pub fn of(cfg: &Config, id: &str, linear: bool) -> Option<Self> {
        let own = sim_components::catalog::motor_config(cfg, id).ok()?;
        let turn = std::f64::consts::TAU;
        let per_turn = |kind: Order| order(cfg, kind, id, None).ok()?.ok().filter(|n| *n > 0.0).map(|n| n / turn);
        let (electrical, cogging) = match linear {
            // A linear motor's cogging has the period of a pole, its current that of two (`LinearMotor`).
            true => own.positive("linear_motor.pole_pitch_m").ok().map(|pitch| (0.5 / pitch, 1.0 / pitch))?,
            false => (own.positive("motor.pole_pairs").ok()? / turn, own.f64("motor.cogging_order").ok()?.abs() / turn),
        };
        Some(Self {
            ripple: own.f64("motor.ripple_order").ok()?.abs() / turn,
            cogging,
            electrical,
            gear: per_turn(Order::ToothMesh).or(per_turn(Order::WaveGenerator)).filter(|_| !linear),
            belt: per_turn(Order::PulleyTooth).filter(|_| !linear),
            screw: per_turn(Order::ScrewSpot).filter(|_| !linear),
            bearing: per_turn(Order::OuterRace).filter(|_| !linear).unwrap_or(0.0),
            // A drive reads its currents twice in a pulse period, at its middle and its end: a current cycle of 62.5 us at
            // 8 kHz (SINAMICS S210), of 125 us at 4 kHz (S120).
            pulse: cfg.positive("drive.current_cycle_s").map_or(0.0, |cycle| 0.5 / cycle),
            rated_current: own.positive("motor.rated_current_a").ok()?,
            top_speed: sim_components::disturb::top_speed(cfg, id).ok()?,
        })
    }

    /// Its tones and its bearings' noise, always as many and in one order, at a speed (rad/s, m/s) and current (A), slowed down
    /// or sped up with the run's `pace`. `powered`: its drive pulses.
    fn sounds(&self, speed: f64, current: f64, powered: bool, pace: f64) -> ([Tone; 9], Tone) {
        let laws = &*LAWS;
        let (speed, load) = (speed.abs(), (current.abs() / self.rated_current) as f32);
        let share = (speed / self.top_speed) as f32;
        let tone = |law: &Law, times: f64, of: f32| Tone {
            hz: (times * speed * pace) as f32,
            level: if times > 0.0 && speed > 0.0 { of * law.at(load, share) } else { 0.0 },
        };
        let pulse = |hz: f64, of: f32| Tone {
            hz: (hz * pace) as f32,
            level: if powered && self.pulse > 0.0 { of * laws.pulse.at(load, share) } else { 0.0 },
        };
        let (gear, field) = (self.gear.unwrap_or(0.0), self.electrical * speed);
        (
            [
                tone(&laws.ripple, self.ripple, 1.0),
                tone(&laws.cogging, self.cogging, 1.0),
                tone(&laws.gear, gear, 1.0),
                tone(&laws.gear, 2.0 * gear, 0.4),
                tone(&laws.belt, self.belt.unwrap_or(0.0), 1.0),
                tone(&laws.screw, self.screw.unwrap_or(0.0), 1.0),
                pulse(self.pulse - field, 0.5),
                pulse(self.pulse + field, 0.5),
                pulse(2.0 * self.pulse, 0.5),
            ],
            tone(&laws.bearing, self.bearing, 1.0),
        )
    }
}

/// What is to be heard, as the window tells the sound device's thread.
#[derive(Debug, Default)]
pub struct Heard {
    pub tones: Vec<Tone>,
    pub noises: Vec<Tone>,
    /// Struck since the device last took them.
    pub struck: Vec<Switched>,
    pub volume: f32,
}

/// One tone or noise as it sounds now, on its way to what it is to be.
#[derive(Debug, Clone, Copy, Default)]
struct Voice {
    now: Tone,
    /// A tone's phase in turns; a noise's filter.
    phase: f32,
    band: [f32; 2],
}

impl Voice {
    /// A step towards `wanted`. A voice that is not heard takes the new pitch at once and glides only from there.
    fn step(&mut self, wanted: Tone, share: f32) {
        self.now.hz += (wanted.hz - self.now.hz) * if self.now.level < 1e-5 { 1.0 } else { share };
        self.now.level += (wanted.level - self.now.level) * share;
    }
}

/// Makes the samples: a sum of sines and noises that change without a step.
pub struct Synth {
    rate: f32,
    tones: Vec<Voice>,
    noises: Vec<Voice>,
    /// What was struck and still rings: its kind, and the time since, s.
    rings: Vec<(Switched, f32)>,
    volume: f32,
    seed: u32,
}

impl Synth {
    pub fn new(rate: f32) -> Self {
        Self { rate, tones: Vec::new(), noises: Vec::new(), rings: Vec::new(), volume: 0.0, seed: 1 }
    }

    /// The next samples, each the same on all `channels`.
    pub fn fill(&mut self, heard: &mut Heard, out: &mut [f32], channels: usize) {
        let (laws, dt) = (&*LAWS, 1.0 / self.rate);
        let share = 1.0 - (-dt / laws.change.time_s).exp();
        for (voices, wanted) in [(&mut self.tones, &heard.tones), (&mut self.noises, &heard.noises)] {
            voices.resize(voices.len().max(wanted.len()), Voice::default());
        }
        // A few at once are as many as an ear tells apart.
        self.rings.extend(heard.struck.drain(..).map(|what| (what, 0.0)));
        self.rings.drain(..self.rings.len().saturating_sub(8));
        // Not to be heard: below 20 Hz, and near half the sample rate, where a tone would fold back down.
        let audible = |hz: f32| (hz / 20.0).min(1.0) * ((0.45 * self.rate - hz) / (0.05 * self.rate)).clamp(0.0, 1.0);
        for frame in out.chunks_mut(channels.max(1)) {
            let mut sum = 0.0;
            for (i, voice) in self.tones.iter_mut().enumerate() {
                voice.step(heard.tones.get(i).copied().unwrap_or(Tone { level: 0.0, ..voice.now }), share);
                if voice.now.level > 1e-5 {
                    voice.phase = (voice.phase + voice.now.hz * dt).fract();
                    sum += voice.now.level * audible(voice.now.hz) * (voice.phase * TAU).sin();
                }
            }
            self.seed ^= self.seed << 13;
            self.seed ^= self.seed >> 17;
            self.seed ^= self.seed << 5;
            let white = self.seed as f32 / u32::MAX as f32 * 2.0 - 1.0;
            for (i, voice) in self.noises.iter_mut().enumerate() {
                voice.step(heard.noises.get(i).copied().unwrap_or(Tone { level: 0.0, ..voice.now }), share);
                if voice.now.level > 1e-5 {
                    // A band pass an octave wide (a state variable filter), as loud at any frequency.
                    let g = (0.5 * TAU * voice.now.hz.min(0.4 * self.rate) * dt).tan();
                    let [low, band] = voice.band;
                    let through = (g * (white - low) + band) / (1.0 + g * (g + 1.4));
                    voice.band = [low + 2.0 * g * through, 2.0 * through - band];
                    let loud = (0.05 * self.rate / voice.now.hz.max(20.0)).sqrt().min(20.0);
                    sum += voice.now.level * audible(voice.now.hz) * loud * through;
                }
            }
            for (what, t) in &mut self.rings {
                let knock = if let Switched::Brake = what { laws.brake } else { laws.valve };
                let sound = if let Switched::Brake = what { (TAU * knock.hz * *t).sin() } else { white };
                // Risen in a thousandth of a second, as nothing starts at once.
                sum += knock.level * (*t / 1e-3).min(1.0) * (-*t / knock.decay_s).exp() * sound;
                *t += dt;
            }
            self.volume += (heard.volume - self.volume) * share;
            frame.fill((self.volume * sum).tanh());
        }
        self.rings.retain(|(what, t)| {
            *t < 10.0 * if let Switched::Brake = what { laws.brake.decay_s } else { laws.valve.decay_s }
        });
    }
}

/// What the machine shown is to sound like now; nothing while it stands still in time or the timeline shows the past.
pub fn heard(model: &Model, motors: &[Option<Motor>], live: bool) -> (Vec<Tone>, Vec<Tone>) {
    let row = model.history.back().filter(|_| live && !model.paused && !model.session.ended());
    let (mut tones, mut noises) = (Vec::new(), Vec::new());
    for (motor, info) in motors.iter().zip(&model.session.motors) {
        let value = |name: &str| {
            let id = format!("motor.{}.{name}", info.id);
            let at = model.session.signals.iter().position(|s| s.id == id);
            row.zip(at).and_then(|(row, at)| row.get(at).copied()).filter(|v| v.is_finite()).unwrap_or(0.0)
        };
        let Some(motor) = motor else { continue };
        let (current, powered) = (value("current"), value("voltage") != 0.0 || value("current") != 0.0);
        let (own, noise) = motor.sounds(value("speed"), current, powered, model.speed);
        tones.extend(own);
        noises.push(noise);
    }
    (tones, noises)
}

/// Only the app itself has this: the tests and what makes pictures without a window never open a sound device.
#[derive(Default)]
pub struct Device {
    heard: Arc<Mutex<Heard>>,
    stream: Option<cpal::Stream>,
    /// The device failed: not tried again before the sound is switched off and on.
    failed: bool,
    motors: Vec<Option<Motor>>,
    of: Option<Config>,
}

/// Opens the system's own output for what `heard` says.
fn open(heard: Arc<Mutex<Heard>>) -> Result<cpal::Stream, String> {
    use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
    let device = cpal::default_host().default_output_device().ok_or_else(String::new)?;
    let config = device.default_output_config().map_err(|e| e.to_string())?;
    let (channels, mut synth) = (config.channels() as usize, Synth::new(config.sample_rate() as f32));
    // Every system's shared output takes these; what else a device speaks, the system changes them to.
    let stream = device.build_output_stream(
        &config.into(),
        move |out: &mut [f32], _: &cpal::OutputCallbackInfo| {
            let mut heard = heard.lock().unwrap_or_else(|e| e.into_inner());
            synth.fill(&mut heard, out, channels);
        },
        |e| warn!("sound: {e}"),
        None,
    );
    let stream = stream.map_err(|e| e.to_string())?;
    stream.play().map_err(|e| e.to_string())?;
    Ok(stream)
}

/// Keeps the sound with the machine; opens the device when the sound is switched on and lets go of it when off.
pub fn play(mut state: ResMut<crate::State>, device: Option<NonSendMut<Device>>) {
    let struck = std::mem::take(&mut state.bypass_change_detection().model.switched);
    let Some(mut device) = device else { return };
    let device = &mut *device;
    if !state.panels.sound {
        (device.stream, device.failed) = (None, false);
        return;
    }
    if device.stream.is_none() && !device.failed {
        match open(device.heard.clone()) {
            Ok(stream) => device.stream = Some(stream),
            Err(e) => {
                device.failed = true;
                state.model.messages.push(("ui-sound-failed", e));
            }
        }
    }
    let model = &state.model;
    if device.of.as_ref() != Some(&model.config) {
        let session = &model.session;
        let motor = |(k, m): (usize, &sim_core::MotorInfo)| {
            Motor::of(&model.config, m.id, session.motor_linear.get(k).copied().unwrap_or(false))
        };
        device.motors = session.motors.iter().enumerate().map(motor).collect();
        device.of = Some(model.config.clone());
    }
    let live = state.timeline.time.is_none();
    let (tones, noises) = heard(model, &device.motors, live);
    let mut heard = device.heard.lock().unwrap_or_else(|e| e.into_inner());
    (heard.tones, heard.noises, heard.volume) = (tones, noises, state.panels.volume());
    if live && !model.paused {
        heard.struck.extend(struck);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The first motor of the first machine whose is `linear` or not.
    fn motor(linear: bool) -> Motor {
        let mut sims = sim_machines::MACHINES.iter().map(|entry| {
            let cfg = Config::parse(entry.default_config).unwrap();
            (sim_components::Sim::new(entry, &cfg).unwrap(), cfg)
        });
        let (sim, cfg) = sims.find(|(sim, _)| sim.machine.motor_linear(0) == linear).unwrap();
        Motor::of(&cfg, sim.machine.motors()[0].id, linear).expect("every value is there")
    }

    /// By hand, the first machine's motor at 3000 rpm (50 turns a second, 100 pi rad/s): 24 ripples a turn are 1200 Hz; 4 pole pairs
    /// 200 Hz, so the 8 kHz of a 62.5 us current cycle have lines at 7800 and 8200 Hz; the gearbox of 5 with 18 teeth on the sun
    /// meshes 18 (1 - 1 / 5) = 14.4 times a turn, 720 Hz; the pulley of 20 mm radius on it has 2 pi 20 / 5 = 25.133 pitches a turn of
    /// its own, 50 / 5 x 25.133 = 251.3 Hz; 9 balls of 7.94 on 39.04 mm pass 4.5 (1 - 0.20338) = 3.5848 times, 179.2 Hz.
    #[test]
    fn a_motors_tones_are_its_orders_times_its_speed() {
        let motor = motor(false);
        let (tones, noise) = motor.sounds(100.0 * std::f64::consts::PI, 2.822, true, 1.0);
        let by_hand = [1200.0, 1200.0, 720.0, 1440.0, 251.327, 0.0, 7800.0, 8200.0, 16000.0];
        for (tone, hz) in tones.iter().zip(by_hand) {
            assert!((tone.hz - hz).abs() < 1e-3 * hz.max(1.0), "{tones:?}");
            assert_eq!(tone.level > 0.0, hz > 0.0);
        }
        assert!((noise.hz - 179.24).abs() < 0.1, "{noise:?}");
        // At half the pace everything is an octave lower, as in a film run slower; backwards it sounds as forwards.
        let (slow, _) = motor.sounds(-100.0 * std::f64::consts::PI, 2.822, true, 0.5);
        assert!(slow.iter().zip(&tones).all(|(s, t)| (s.hz - 0.5 * t.hz).abs() < 0.1 && s.level == t.level));
        // Twice the current: the ripple is louder, and standing still only the drive's pulses are left.
        assert!(motor.sounds(100.0, 5.6, true, 1.0).0[0].level > motor.sounds(100.0, 1.0, true, 1.0).0[0].level);
        let still = motor.sounds(0.0, 1.0, true, 1.0).0;
        assert!(still[..6].iter().all(|t| t.level == 0.0) && still[6..].iter().all(|t| t.level > 0.0));
        assert!(motor.sounds(0.0, 0.0, false, 1.0).0.iter().all(|t| t.level == 0.0));
    }

    /// By hand, a linear motor of 24 mm pole pitch at 2.4 m/s: its current swings every 48 mm, 50 Hz, and it cogs every
    /// 24 mm, 100 Hz. It has no gearbox, belt or turning bearing.
    #[test]
    fn a_linear_motor_sounds_by_its_pole_pitch() {
        let motor = motor(true);
        let (tones, noise) = motor.sounds(2.4, 1.0, true, 1.0);
        // The pulses' side lines are the current's 50 Hz off on either side.
        assert!((tones[1].hz - 100.0).abs() < 1e-3 && (tones[7].hz - tones[6].hz - 100.0).abs() < 1e-2, "{tones:?}");
        assert!(tones[2..6].iter().chain([&noise]).all(|t| t.level == 0.0));
    }

    fn samples(synth: &mut Synth, heard: &mut Heard, seconds: f32) -> Vec<f32> {
        let mut out = vec![0.0; (seconds * 48000.0) as usize * 2];
        synth.fill(heard, &mut out, 2);
        out.iter().step_by(2).copied().collect()
    }

    /// A tone of 1000 Hz crosses zero upwards 1000 times a second. Switched on, changed in pitch and level and off again, no two
    /// samples are further apart than its steepest slope 2 pi f A / rate allows; and off is silent. The changes come a quarter
    /// of a period (0.25 ms) off a crossing, where a tone is loudest.
    #[test]
    fn a_tone_has_its_frequency_and_never_a_step() {
        let mut synth = Synth::new(48000.0);
        let mut heard = Heard { tones: vec![Tone { hz: 1000.0, level: 0.1 }], volume: 1.0, ..Heard::default() };
        let mut all = samples(&mut synth, &mut heard, 0.20025);
        let steady = samples(&mut synth, &mut heard, 1.0);
        let ups = steady.windows(2).filter(|w| w[0] < 0.0 && w[1] >= 0.0).count();
        assert!((999..=1001).contains(&ups), "{ups}");
        all.extend(steady);
        heard.tones = vec![Tone { hz: 400.0, level: 0.05 }];
        all.extend(samples(&mut synth, &mut heard, 0.2));
        heard.tones.clear();
        let last = samples(&mut synth, &mut heard, 0.5);
        assert!(last[last.len() - 1000..].iter().all(|s| s.abs() < 1e-5));
        all.extend(last);
        let steepest = all.windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0, f32::max);
        assert!(steepest <= 1.02 * TAU * 1000.0 * 0.1 / 48000.0, "{steepest}");
        // Above what the device can play it is silent and does not fold down.
        heard.tones = vec![Tone { hz: 30000.0, level: 0.1 }];
        let high = samples(&mut synth, &mut heard, 0.3);
        assert!(high.iter().all(|s| s.abs() < 1e-5));
    }

    /// A struck brake rings and is gone; many at once stay within the scale.
    #[test]
    fn a_brake_is_heard_once() {
        let mut synth = Synth::new(48000.0);
        let mut heard = Heard { volume: 1.0, ..Heard::default() };
        samples(&mut synth, &mut heard, 0.2);
        heard.struck = vec![Switched::Brake; 20];
        let ring = samples(&mut synth, &mut heard, 0.3);
        assert!(ring.iter().any(|s| s.abs() > 0.2) && ring.iter().all(|s| s.abs() <= 1.0));
        assert!(heard.struck.is_empty() && ring[ring.len() - 1000..].iter().all(|s| s.abs() < 1e-5));
    }
}
