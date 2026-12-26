//! The simple mode's rules, shared with the browser page (`sim_components::simple`). The model runs them
//! (`model/simple.rs`), the window draws them (`ui/simple.rs`). Their tests are here, where the texts and the list of
//! checks are.

pub use sim_components::simple::*;

#[cfg(test)]
mod tests {
    use super::*;
    use sim_components::Sim;
    use sim_components::analysis::Verdict;
    use sim_components::catalog;
    use sim_core::{Config, MachineEntry};
    use sim_machines::{LANGUAGES, MACHINES};
    use toml::Value;

    /// The belt slide, the plainest machine there is: one axis, from 0.1 to 0.9 m and back, 0.1 s at each end, at 1 m/s,
    /// 10 m/s2 and 100 m/s3 (its config). Picked by what it offers, as no machine is named outside its crate.
    fn slide() -> &'static MachineEntry {
        let plain = |m: &&&MachineEntry| {
            let cfg = m.config();
            let list = cfg.array("cycle.segment").map_or(0, Vec::len);
            list == 2 && span(&cfg, 0) == Some((0.1, 0.9)) && cfg.f64("axis.x.max_jerk_m_s3").ok() == Some(100.0)
        };
        MACHINES.iter().find(plain).expect("the belt slide")
    }

    fn dial(offer: &Offer, entry: &MachineEntry, cfg: &Config, kind: &str) -> Dial {
        offer.dials(entry, cfg).into_iter().find(|d| d.kind == kind).unwrap_or_else(|| panic!("no slider {kind}"))
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-6 * b.abs().max(1.0)
    }

    fn row(check: &'static str, value: f64, limit: f64) -> Verdict {
        Verdict { check, motor: None, value, limit, ok: value <= limit }
    }

    /// `cfg` with a fault in it.
    fn faulty(cfg: &Config, (part, kind): &(String, String), severity: f64) -> Config {
        let fault = format!("[[fault]]\npart = {part:?}\nkind = {kind:?}\nseverity = {severity:?}\n");
        Config::parse(&format!("{}\n{fault}", cfg.to_text().unwrap())).unwrap()
    }

    /// Every slider writes what it says, and the figures that follow are those worked out by hand.
    #[test]
    fn the_sliders_set_the_config_to_the_figures_worked_out_by_hand() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let own = entry.config();
        let set = |cfg: &Config, kind: &str, value: f64| {
            offer.set(entry, cfg, dial(&offer, entry, cfg, kind).slider, value).unwrap()
        };
        // The weight in kg goes in as it is.
        assert_eq!(set(&own, "weight", 12.5).f64("mass.payload_kg").unwrap(), 12.5);
        // A move of s at v, a, j that reaches both v and a takes s/v + v/a + a/j: 0.8 + 0.1 + 0.1 = 1 s; there and back
        // with 0.1 s at each end 2.2 s.
        assert!(close(dial(&offer, entry, &own, "time").value, 2.2), "{:?}", dial(&offer, entry, &own, "time"));
        // 0.4 m, about the middle of 0.1 to 0.9: from 0.3 to 0.7; 2 (0.4 + 0.2 + 0.1) = 1.4 s.
        let short = set(&own, "distance", 0.4);
        let (low, high) = span(&short, 0).unwrap();
        assert!(close(low, 0.3) && close(high, 0.7), "{low} to {high}");
        assert!(close(short.f64s("start.pose").unwrap()[0], 0.3), "it starts where the cycle does");
        assert!(close(dial(&offer, entry, &short, "time").value, 1.4));
        // The pauses at 0.5 s: 2 (1 + 0.5) = 3 s.
        let paused = set(&own, "pause", 0.5);
        assert!(close(dial(&offer, entry, &paused, "time").value, 3.0));
        // 4.2 s for the 2.2: the 2 s of moves have to take 4, so half the speed, a quarter of the acceleration, an eighth
        // of the jerk: 0.8/0.5 + 0.5/2.5 + 2.5/12.5 = 2 s a move.
        let slow = set(&own, "time", 4.2);
        for (key, wanted) in [("max_velocity_m_s", 0.5), ("max_acceleration_m_s2", 2.5), ("max_jerk_m_s3", 12.5)] {
            let found = slow.f64(&format!("axis.x.{key}")).unwrap();
            assert!(close(found, wanted), "{key}: {found}");
        }
        // And the machine's own cycle, run, takes what the slider says.
        for (cfg, seconds) in [(&own, 2.2), (&short, 1.4), (&paused, 3.0)] {
            let (load, _) = judge(entry, cfg).unwrap();
            assert!((load.duration - seconds).abs() < 0.01, "{} s for {seconds}", load.duration);
        }
    }

    /// At both ends of every slider, and with all of them at once at their hardest and at their easiest, the machine
    /// builds and takes its cycle's start, and the slider then stands where it was put.
    fn takes_every_slider(entry: &'static MachineEntry) {
        let offer = Offer::of(entry);
        let own = offer.start(entry).unwrap_or_else(|e| panic!("{}: its start: {e:?}", entry.id));
        let dials = offer.dials(entry, &own);
        assert_eq!(dials.len(), offer.sliders.len(), "{}: a slider has no place in its own config", entry.id);
        assert!((2..=5).contains(&dials.len()), "{}: {} sliders", entry.id, dials.len());
        assert!(dials.iter().any(|d| d.kind == "time"), "{}: no time", entry.id);
        let runs = |cfg: &Config, what: &str| {
            let mut sim = Sim::new(entry, cfg).unwrap_or_else(|e| panic!("{}: {what}: {e:?}", entry.id));
            let started = sim.command(sim_components::Command::StartCycle);
            started.unwrap_or_else(|e| panic!("{}: {what}: {}", entry.id, e.key));
        };
        for d in &dials {
            for value in [d.min, d.max] {
                let what = format!("{} at {value} {}", d.kind, d.unit);
                let cfg = offer.set(entry, &own, d.slider, value).unwrap();
                runs(&cfg, &what);
                let now = offer.dials(entry, &cfg).into_iter().find(|n| n.slider == d.slider).unwrap().value;
                assert!((now - value).abs() < 2e-3 * value, "{}: {what} reads {now}", entry.id);
                assert_eq!(offer.hidden(entry, &cfg), Vec::<String>::new(), "{}: {what}", entry.id);
            }
        }
        for hardest in [true, false] {
            let mut cfg = own.clone();
            for d in &dials {
                let now = offer.dials(entry, &cfg).into_iter().find(|n| n.slider == d.slider).unwrap();
                let short = ["time", "pause"].contains(&d.kind.as_str());
                cfg = offer.set(entry, &cfg, d.slider, if short == hardest { now.min } else { now.max }).unwrap();
            }
            runs(&cfg, if hardest { "all at their hardest" } else { "all at their easiest" });
        }
    }

    #[test]
    fn every_machine_takes_every_slider_at_both_ends() {
        let next = std::sync::atomic::AtomicUsize::new(0);
        std::thread::scope(|scope| {
            for _ in 0..4 {
                scope.spawn(|| {
                    while let Some(entry) = MACHINES.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                        takes_every_slider(entry);
                    }
                });
            }
        });
    }

    /// Every fault offered is one the machine takes on its own config, said in words in every language, and put in and
    /// out again leaves nothing hidden.
    #[test]
    fn every_machine_takes_every_fault_it_offers() {
        for entry in MACHINES {
            let offer = Offer::of(entry);
            assert!((3..=6).contains(&offer.faults.len()), "{}: {:?}", entry.id, offer.faults);
            for fault in &offer.faults {
                let cfg = faulty(&offer.start(entry).unwrap(), fault, 1.0);
                Sim::new(entry, &cfg).unwrap_or_else(|e| panic!("{}: {fault:?}: {e:?}", entry.id));
                assert_eq!(offer.broken(&cfg).iter().filter(|b| **b).count(), 1);
                assert_eq!(offer.hidden(entry, &cfg), Vec::<String>::new(), "{}: {fault:?}", entry.id);
                for lang in LANGUAGES {
                    for key in [fault_key(fault), format!("{}-hint", fault_key(fault)), effect_key(fault)] {
                        assert!(crate::model::texts(lang, entry).has(&key), "{lang}: {key}");
                    }
                }
            }
        }
    }

    /// Every check there is has its plain sentence in both languages, and so have the cards, the sliders, the groups,
    /// the advice and the words explained; a technical word explained is one a sentence uses.
    #[test]
    fn every_text_of_the_simple_mode_is_there_in_both_languages() {
        let app: Vec<String> = crate::model::CHECKS
            .iter()
            .map(|check| format!("simple-check-{check}"))
            .chain(ADVICE.iter().map(|class| format!("simple-advice-{class}")))
            .chain(KINDS.iter().flat_map(|k| [format!("simple-slider-{k}"), format!("simple-slider-{k}-hint")]))
            .chain(GROUPS.iter().flat_map(|g| [format!("simple-use-{g}"), format!("simple-use-{g}-hint")]))
            .chain(WORDS.iter().flat_map(|w| [format!("simple-word-{w}"), format!("simple-word-{w}-hint")]))
            .chain((1..=4).flat_map(|i| [format!("simple-hint-{i}"), format!("simple-hint-{i}-title")]))
            .chain(["time", "parts", "cycles", "energy", "cost", "accuracy"].map(|f| format!("simple-figure-{f}-hint")))
            .collect();
        for entry in MACHINES {
            let machine = (entry.build)(&catalog::resolve(entry, &entry.config()).unwrap()).unwrap();
            let checks = machine.rating_checks().into_iter().map(|c| format!("simple-check-{}", c.check));
            let card = ["", "-what", "-for"].map(|part| format!("{}-simple{part}", entry.key));
            let keys: Vec<String> = app.iter().cloned().chain(checks).chain(card).collect();
            for lang in LANGUAGES {
                let tr = crate::model::texts(lang, entry);
                let missing: Vec<&String> = keys.iter().filter(|key| !tr.has(key)).collect();
                assert!(missing.is_empty(), "{}: no \"{lang}\" text for {missing:?}", entry.id);
                // The cards of the others are read from the machine shown.
                for other in MACHINES {
                    assert!(tr.has(&format!("{}-simple", other.key)), "{lang}: the card of {}", other.id);
                }
            }
        }
        for lang in LANGUAGES {
            let tr = crate::model::texts(lang, MACHINES[0]);
            let said: Vec<String> = crate::model::CHECKS
                .iter()
                .chain(&["stop-dc-link"])
                .map(|c| tr.tr(&format!("simple-check-{c}")).into())
                .collect();
            for word in WORDS {
                let hint = tr.tr(&format!("simple-word-{word}-hint")).to_string();
                let used = said.iter().any(|s| explained(&tr, s).contains(&hint));
                assert!(used, "{lang}: no sentence uses the word {word}");
            }
        }
    }

    /// Green only where every check there is was judged and passes: one not judged, one that passes only as long as an
    /// uncertain value is what it is taken for, or no check at all is amber; a failure, a trip or a value that is none
    /// is red, whatever else is not known.
    #[test]
    fn what_was_not_judged_is_never_green() {
        let (good, bad) = (row("motor-peak", 1.0, 2.0), row("motor-thermal", 3.0, 2.0));
        assert_eq!(light(std::slice::from_ref(&good), false, Some(0), 0, false), Light::Green);
        assert_eq!(light(std::slice::from_ref(&good), false, Some(1), 0, false), Light::Amber);
        assert_eq!(light(std::slice::from_ref(&good), false, None, 0, false), Light::Amber);
        assert_eq!(light(std::slice::from_ref(&good), false, Some(0), 1, false), Light::Amber);
        assert_eq!(light(&[], false, Some(0), 0, false), Light::Amber);
        assert_eq!(light(&[good.clone(), bad], false, Some(1), 0, false), Light::Red);
        assert_eq!(light(std::slice::from_ref(&good), true, Some(0), 0, false), Light::Red);
        assert_eq!(light(&[good, row("motor-peak", f64::NAN, 2.0)], false, Some(0), 0, false), Light::Red);
        assert_eq!(
            light(&[row("motor-peak", 1.0, 2.0)], false, Some(0), 0, true),
            Light::Amber,
            "broken, and it still passes"
        );
    }

    /// Green takes every one of: all checks pass with numbers, no trip, no gap, nothing at its bound, no fault. Tried with
    /// each kind of bad row, in every place among good ones, and every mix of the rest.
    #[test]
    fn nothing_but_a_clean_result_is_green() {
        let good = || row("motor-peak", 1.0, 2.0);
        let not_ok = Verdict { ok: false, ..good() };
        let mut bad = vec![not_ok, row("motor-thermal", 3.0, 2.0)];
        for x in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            // Said to pass all the same: a comparison with NaN can fall either way.
            bad.push(Verdict { value: x, ok: true, ..good() });
            bad.push(Verdict { limit: x, ok: true, ..good() });
            if x != f64::INFINITY {
                bad.push(Verdict { check: "gearbox-life", value: x, ok: true, ..good() });
            }
        }
        for (i, row) in bad.iter().enumerate() {
            for place in 0..3 {
                let mut rows = vec![good(), good()];
                rows.insert(place, row.clone());
                assert_eq!(light(&rows, false, Some(0), 0, false), Light::Red, "bad row {i} at {place}");
            }
        }
        for mix in 1..32 {
            let on = |bit: usize| mix >> bit & 1 == 1;
            let rows = if on(0) { Vec::new() } else { vec![good()] };
            let gaps = if on(1) { None } else { Some(usize::from(on(2))) };
            assert_ne!(light(&rows, false, gaps, usize::from(on(3)), on(4)), Light::Green, "mix {mix}");
            assert_eq!(light(&rows, true, gaps, usize::from(on(3)), on(4)), Light::Red, "tripped, mix {mix}");
        }
    }

    /// The sentences: the worst first, never more than three, each once, and the advice fitted to the sliders there are.
    #[test]
    fn a_failing_cycle_is_said_in_three_sentences_with_what_to_try() {
        let tr = crate::model::texts("en", slide());
        let room: &[&str] = &["weight", "time", "pause"];
        let red = |rows: &[Verdict], room: &[&str]| sentences(&tr, Light::Red, rows, Some(0), room, &[], false);
        let hot = [row("motor-peak", 1.0, 2.0), row("motor-thermal", 1.5, 1.0)];
        assert_eq!(red(&hot, room), ["The motor gets too hot.", tr.tr("simple-advice-lighter-slower")]);
        assert_eq!(red(&hot, &["weight", "pause"])[1], tr.tr("simple-advice-lighter"));
        assert_eq!(red(&[row("motor-speed", 1.5, 1.0)], room)[1], tr.tr("simple-advice-slower"));
        assert_eq!(red(&[row("self-collision", 1.5, 1.0)], &["turn", "time"])[1], tr.tr("simple-advice-shorter"));
        let press = &["force", "weight", "time", "pause"];
        assert_eq!(red(&[row("press-capacity", 1.5, 1.0)], press)[1], tr.tr("simple-advice-gentler"));
        assert_eq!(red(&hot, press)[1], tr.tr("simple-advice-gentler-slower"));
        assert_eq!(red(&[row("settling", 1.5, 1.0)], room)[1], tr.tr("simple-advice-lighter-pause"));
        assert_eq!(red(&[row("settling", 1.5, 1.0)], press)[1], tr.tr("simple-advice-pause"));
        assert_eq!(red(&[row("press-capacity", 1.5, 1.0)], &["time"])[1], tr.tr("simple-advice-details"));
        let many = [
            row("motor-thermal", 1.5, 1.0),
            row("belt-tension", 3.0, 1.0),
            row("motor-peak", 1.2, 1.0),
            row("motor-s1", 1.4, 1.0),
        ];
        let said = red(&many, room);
        assert_eq!(said.len(), 3);
        assert_eq!(said[0], tr.tr("simple-check-belt-tension"));
        assert_eq!(said[1], tr.tr_arg("simple-more", "2"), "the motor's heat, judged twice, is one problem");
        assert_eq!(sentences(&tr, Light::Green, &[], Some(0), room, &[], false), [tr.tr("simple-ok")]);
        assert!(sentences(&tr, Light::Amber, &[], Some(3), room, &[], false)[1].contains('3'));
    }

    /// With a fault on, the first sentence is what it does, not what the checks saw of it; a machine that still passes
    /// says so, and one with a fault only the expert's panels show points there.
    #[test]
    fn a_fault_is_named_first() {
        let (tr, belt) = (crate::model::texts("en", slide()), ("belt".to_string(), "cut".to_string()));
        let slack = [row("belt-least-tension", 1.0, 0.0)];
        let (room, broken) = (&[][..], std::slice::from_ref(&belt));
        let said = sentences(&tr, Light::Red, &slack, Some(0), room, broken, true);
        let torn = tr.tr("simple-effect-belt-cut");
        assert_eq!(said, [torn, tr.tr("simple-check-belt-least-tension"), tr.tr("simple-advice-repair")]);
        let said = sentences(&tr, Light::Amber, &[], Some(0), room, broken, true);
        assert_eq!(said, [torn, tr.tr("simple-broken"), tr.tr("simple-advice-unbreak")]);
        let said = sentences(&tr, Light::Amber, &[], Some(0), room, &[], true);
        assert_eq!(said[0], tr.tr("simple-broken-elsewhere"));
    }

    /// By hand on the belt slide: its shaper of 25 Hz with a damping of 0.03 spreads a setpoint over one damped period,
    /// 1 / (25 sqrt(1 - 0.0009)) = 40.02 ms, 41 cycles of 1 ms; both dwells of the round wait for it: 82 ms more.
    #[test]
    fn the_time_of_a_round_has_the_wait_for_the_shaper() {
        let mut cfg = slide().config();
        let plain = planned(slide(), &cfg).unwrap();
        cfg.set_text("effects.input_shaping = true").unwrap();
        let more = planned(slide(), &cfg).unwrap() - plain;
        assert!((more - 0.082).abs() < 1e-9, "{more}");
    }

    /// No lighter part is advised with the lightest set, and no more time at the slowest.
    #[test]
    fn a_slider_at_its_end_is_not_advised() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let room = |kind: &str, end: fn(&Dial) -> f64| {
            let d = dial(&offer, entry, &entry.config(), kind);
            has_room(&Dial { value: end(&d), ..d })
        };
        assert!(!room("weight", |d| d.min) && room("weight", |d| d.max));
        assert!(!room("time", |d| d.max) && room("time", |d| d.min));
        assert!(!room("pause", |d| d.max) && room("pause", |d| d.min));
    }

    /// 36 kJ a cycle of 10 s: 0.01 kWh each, 360 an hour, so 3.6 kWh an hour; 1000 h at 0.25 are 900.
    #[test]
    fn the_yearly_cost_is_energy_times_cycles_times_price() {
        let figures = Figures { cycle_s: 10.0, per_hour: 360.0, energy_j: 36e3, off_target: None };
        assert!((figures.cost_per_year(1000.0, 0.25) - 900.0).abs() < 1e-9);
        let tr = crate::model::texts("de", slide());
        assert_eq!(decimal(&tr, 12345.678, 1), "12\u{a0}345,7");
        assert_eq!(decimal(&tr, -0.25, 2), "-0,25");
    }

    /// A load that still swings 30 mm where the tool stands is that much further off, not where the trolley is.
    #[test]
    fn the_accuracy_has_the_sway_of_a_load_on_a_rope() {
        let cfg = slide().config();
        let (load, mut rows) = judge(slide(), &cfg).unwrap();
        let still = Figures::of(&cfg, &load, &rows, 1.0).off_target;
        assert_eq!(still, Some((load.dwell_error_peak, false)));
        rows.push(row("residual-sway", 0.03, 0.05));
        assert_eq!(Figures::of(&cfg, &load, &rows, 1.0).off_target, Some((0.03 + load.dwell_error_peak, false)));
    }

    /// What the expert set and the sliders do not show is named; what they show is not.
    #[test]
    fn what_the_sliders_do_not_show_is_named() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let mut cfg = offer.set(entry, &entry.config(), 0, 7.0).unwrap();
        assert_eq!(offer.hidden(entry, &cfg), Vec::<String>::new());
        cfg.set("belt.damping_n_s_m", Value::Float(1.0)).unwrap();
        assert_eq!(offer.hidden(entry, &cfg), ["belt.damping_n_s_m"]);
        // One axis slower than the pace says: the sliders cannot tell.
        let mut cfg = entry.config();
        cfg.set("axis.x.max_jerk_m_s3", Value::Float(50.0)).unwrap();
        assert_eq!(offer.hidden(entry, &cfg), ["axis.x.max_jerk_m_s3"]);
        // A fault it offers is shown by its button; one that comes later, or is half as bad, is not.
        let fault = |severity: f64| faulty(&entry.config(), &offer.faults[0], severity);
        assert_eq!(offer.hidden(entry, &fault(1.0)), Vec::<String>::new());
        assert_eq!(offer.hidden(entry, &fault(0.5)), ["fault"]);
    }

    /// "Make it work": a fault is taken out and nothing else touched; a load too much for the motor gets a stronger motor
    /// or more time; what comes back passes every check when judged anew, and the task stays as it was set.
    #[test]
    fn make_it_work_gives_back_a_setting_that_passes_and_keeps_the_task() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let broken = faulty(&entry.config(), &offer.faults[0], 1.0);
        assert!(!passes(&judge(entry, &broken)), "a torn belt does not pass");
        let fix = make_it_work(entry, &broken, &offer, &|| 0.0, &|_| {}).unwrap();
        assert_eq!(fix.steps, [Step::Repaired(vec![offer.faults[0].clone()])]);
        assert_eq!(offer.hidden(entry, &fix.config), Vec::<String>::new(), "only the fault went");

        let own = entry.config();
        let weight = dial(&offer, entry, &own, "weight");
        let heavy = offer.set(entry, &own, weight.slider, weight.max).unwrap();
        let time = dial(&offer, entry, &heavy, "time");
        let heavy = offer.set(entry, &heavy, time.slider, time.min).unwrap();
        assert!(!passes(&judge(entry, &heavy)), "the heaviest part at the fastest is beyond the shipped drives");
        let firsts = std::cell::RefCell::new(Vec::new());
        let fix = make_it_work(entry, &heavy, &offer, &|| 0.0, &|fix| firsts.borrow_mut().push(fix)).unwrap();
        assert!(!fix.steps.is_empty());
        assert!(passes(&judge(entry, &fix.config)), "{:?}", fix.steps);
        assert_eq!(fix.config.f64("mass.payload_kg").unwrap(), weight.max);
        assert_eq!(span(&fix.config, 0), span(&heavy, 0));
        // A setting that works was told before the better one was found: slower, and passing as well.
        let [first] = &firsts.borrow()[..] else { panic!("{firsts:?}") };
        assert!(matches!(first.steps[..], [Step::Time(..)]), "{:?}", first.steps);
        assert!(passes(&judge(entry, &first.config)));
        assert_ne!(first.config, fix.config);
    }

    /// An offer that does not read is refused with what is wrong with it.
    #[test]
    fn an_offer_that_does_not_read_says_why() {
        for (text, why) in [
            ("use = \"fly\"", "use"),
            ("use = \"move\"\nspeed = 1", "speed"),
            ("use = \"move\"\nfaults = [\"belt\"]", "belt"),
            ("use = \"move\"\n[[slider]]\nkind = \"time\"\nunit = \"s\"", "slowest"),
            ("use = \"move\"\n[[slider]]\nkind = \"weight\"\nunit = \"kg\"\nmin = 1.0\nmax = 2.0", "key"),
            ("use = \"move\"\n[[slider]]\nkind = \"pause\"\nunit = \"s\"\nmin = 2.0\nmax = 1.0", "range"),
        ] {
            let error = Offer::parse(text).unwrap_err();
            assert!(error.contains(why), "{text:?}: {error}");
        }
    }
}
