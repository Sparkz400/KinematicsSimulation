//! Analysis for motor sizing: peak and RMS torque per cycle, operating points against the
//! torque-speed curve, and the mechanical frequency response.
//!
//! `cycle` runs a pass and `tally` counts it into the `load`, which `judge` holds against the limits (`life` for what wears);
//! `bands` does so over the bounds of the uncertain values, `optimise` for the fastest cycle that passes. `response` and
//! `loops` measure the machine and its velocity loops by sweeps; `jobs` spreads runs over the cores and cancels them.

mod bands;
mod cycle;
mod impulse;
mod jobs;
mod judge;
mod life;
mod load;
mod loops;
mod optimise;
mod response;
mod tally;

pub use bands::*;
pub use cycle::*;
pub use impulse::*;
pub use jobs::*;
pub use judge::*;
pub use life::*;
pub use load::*;
pub use loops::*;
pub use optimise::*;
pub use response::*;
pub use tally::*;
