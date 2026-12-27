//! The texts and numbers an OPC UA client writes: the input as a cam table, then each of its lines `name=value` as an
//! input of the slave axis, before both axes run its blocks.
#![no_main]

use libfuzzer_sys::fuzz_target;
use sim_core::AxisInfo;
use sim_opcua::plcopen::{Axis, FBS, advance_all, cam_table, execute_in};

fuzz_target!(|text: &str| {
    let _ = cam_table(text);
    let info =
        |id| AxisInfo { id, key: "", unit: "m", min: 0.0, max: 10.0, max_vel: 1.0, max_acc: 100.0, max_jerk: 1e4 };
    let mut axes = [Axis::new(&info("x"), 1.0), Axis::new(&info("y"), 2.0)];
    axes.iter_mut().for_each(|a| a.power(true));
    axes[1].set_text("CamIn.Table", text.into());
    for (name, value) in text.lines().filter_map(|line| line.split_once('=')) {
        axes[1].set_text(name, value.into());
        if let Ok(value) = value.parse() {
            axes[1].set_param(name, value);
        }
    }
    for block in 0..FBS.len() {
        for on in [true, false] {
            execute_in(&mut axes, 1, block, on, 2.0, false);
            advance_all(&mut axes, 0.01, &[1.0, 2.0]);
        }
    }
});
