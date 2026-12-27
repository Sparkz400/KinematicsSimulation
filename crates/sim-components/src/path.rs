//! Paths of straight lines, circular arcs and smooth curves through via points in tool coordinates, and the
//! planning of the timing along them.
//! Both planners give poses at times, one per profile cycle, which `Command::Trajectory` runs.
//!
//! A path file has one piece per line. The path starts where the machine stands.
//!
//! ```text
//! line,0.5,0.35              straight to this point: one position per axis
//! arc,0.6,0.25,0.5,0.25,cw   on a circle to the point (0.6, 0.25) around the centre (0.5, 0.25)
//! spline,0.7,0.2             on a smooth curve through this point
//! ```
//!
//! `cw` and `ccw` are seen with the first axis to the right and the second upwards. An arc that ends on the end
//! of the piece before it is a full turn. As the first piece an arc has to end at least 1 mm from where the
//! machine stands (see `FIRST_ARC`). Spline pieces that follow one another form one curve through all their points (see
//! `spline`); it leaves the line or arc before it in that piece's direction and ends in the direction the
//! line or arc after it starts with. Lines work on any number of axes; arcs and splines on two and on three (see
//! below). Empty lines and lines starting with `#` are skipped.
//!
//! On a machine with three axes (x, y, z) a line has three positions (`line,0.1,0.0,-0.8`), and so does a spline
//! point. An arc gives its end and its centre with three positions each, `arc,x,y,z,cx,cy,cz,cw`: it lies in the
//! plane through where it starts, its end and its centre, and `cw`/`ccw` is seen from the side of that plane its
//! normal points to when the normal is taken upwards (+z); for a vertical plane, towards the viewer (-y), as the
//! scene looks at the machine; for the y-z plane, from +x. So an arc in the x-z plane is seen as on a two-axis
//! machine with x and z. What three axes do not have: a full turn (start and end the same). A half turn (start, centre
//! and end on one line) leaves the plane open: a program states it (`Piece::Arc::plane`, G17, G18, G19, the three points
//! of a MoveC), else it is laid in the first of the x-y, x-z and y-z planes that holds the line; one that no such plane
//! holds, or that the stated plane does not hold, is refused. Transition curves on three axes are laid in the plane of the arc
//! they meet (`blend3`); where two arcs in different planes meet, the path passes as given.
//!
//! Where the axes are x, y, z and an orientation as a rotation vector rx, ry, rz (an arm in tool space), a line moves
//! the place straight and turns the orientation by slerp (`Geo::Slerp`): about one fixed axis at a steady rate, not
//! along the straight line between the two rotation vectors, which is not the same turn where they are not parallel.
//!
//! `pieces` reads the pieces and makes the curves of `curves` of them; `chords` joins what a program cut up; `corners` rounds and eases what lies between two;
//! `within_axes` times the path within the axis limits, `by_motors` as fast as `motors` says the motors allow.

mod by_motors;
mod chords;
mod corners;
mod curves;
mod motors;
mod pieces;
#[cfg(test)]
mod testkit;
mod within_axes;

pub(crate) use by_motors::*;
use chords::*;
use corners::*;
use curves::*;
pub use motors::*;
pub use pieces::*;
#[cfg(test)]
use testkit::*;
pub use within_axes::*;
