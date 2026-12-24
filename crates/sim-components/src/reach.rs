//! All the places a machine can take its tool to, as one body in the scene: for the app's 3D view. No machine is named:
//! where the tool is comes from `Machine::scene_point`, where the machine goes from its axes' ranges and
//! `Machine::unreachable`, and how well it moves the tool there from what the workspace map asks (`shapes`).

use crate::analysis::{check_cancelled, heavy, on_all_cores};
use crate::shapes::worst_acceleration;
use sim_core::{Config, ConfigError, Machine, MachineEntry};
use std::ops::Range;

type V3 = [f64; 3];

/// The body's surface.
#[derive(Debug, Clone, Default)]
pub struct Reach {
    /// The corners, in the scene, m, and the triangles between them, their fronts outside.
    pub points: Vec<V3>,
    pub triangles: Vec<[u32; 3]>,
    /// Per corner the condition number and the largest acceleration in the worst direction, as the workspace map has them
    /// (`shapes::Slice`). Both empty for a machine that tells no condition.
    pub condition: Vec<f64>,
    pub acceleration: Vec<f64>,
    /// The highest condition number the config rates, as the map has it (`shapes::Workspace`).
    pub limit: f64,
    /// How far the surface may be off where the machine's edge truly is, m.
    pub within: f64,
    /// Axes that turn the tool stand at the middle of their range, where the reach may depend on them.
    pub middle: bool,
}

/// How thick the body of a machine is drawn whose tool stays in a plane or on a line, m.
const THIN: f64 = 0.004;
/// Nodes along each axis, and cells along the longest side where the reach is found by trying.
const NODES: usize = 41;
const CELLS: usize = 56;
/// The poses tried then.
const TRIES: usize = 3_000_000;

/// The body of a config. `None` for a machine that does not say where its tool is, or whose axes only turn it.
pub fn reach(entry: &MachineEntry, cfg: &Config) -> Result<Option<Reach>, ConfigError> {
    heavy("reach");
    let sim = crate::Sim::new(entry, cfg)?;
    let machine = sim.machine.as_ref();
    let ranges: Vec<[f64; 2]> = machine.axes().iter().map(|a| [a.min, a.max]).collect();
    let peak: Vec<f64> = (0..machine.motors().len()).map(|k| sim.control.drive_params_of(k).peak_torque).collect();
    let told = machine.condition(&middle(&ranges)).is_some();
    let limit = cfg.f64("ratings.max_condition_number").unwrap_or(10.0);
    // A machine is one thread's: each piece of the work builds its own.
    let new = || crate::Sim::new(entry, cfg).expect("built before").machine;
    let Some(found) =
        body::<Box<dyn Machine>>(&ranges, &new, &|m, p| m.scene_point(p), &|m, p| m.unreachable(p, 0.0).is_none())
    else {
        return Ok(None);
    };
    let mut out = Reach { limit, within: found.within, middle: found.middle, ..Reach::default() };
    if told {
        let values = pieces(found.poses.len(), |range| {
            let machine = new();
            let at = |[pose, inside]: &[Vec<f64>; 2]| {
                // On the edge itself rounding may say out of reach: then as a little further in.
                let on = |p: &Vec<f64>| Some((machine.condition(p).filter(|c| c.is_finite())?, p.clone()));
                let (condition, pose) = on(pose).or_else(|| on(inside)).unwrap_or((f64::INFINITY, inside.clone()));
                (condition, worst_acceleration(machine.as_ref(), &pose, &peak))
            };
            found.poses[range].iter().map(at).collect()
        });
        (out.condition, out.acceleration) = values.into_iter().unzip();
    }
    (out.points, out.triangles) = (found.points, found.triangles);
    Ok(Some(out))
}

fn middle(ranges: &[[f64; 2]]) -> Vec<f64> {
    ranges.iter().map(|r| (r[0] + r[1]) / 2.0).collect()
}

/// `work` on `count` things in pieces on all processors, its results in their order.
fn pieces<T: Send>(count: usize, work: impl Fn(Range<usize>) -> Vec<T> + Sync) -> Vec<T> {
    let size = count.div_ceil(4 * crate::analysis::threads()).max(1);
    on_all_cores(count.div_ceil(size), |k| work(k * size..((k + 1) * size).min(count))).into_iter().flatten().collect()
}

/// A body found: per corner its pose, and one the machine surely goes to beside it.
struct Found {
    points: Vec<V3>,
    triangles: Vec<[u32; 3]>,
    poses: Vec<[Vec<f64>; 2]>,
    within: f64,
    middle: bool,
}

/// Where a pose has the tool, and whether the machine `M` goes there.
type At<'a, M> = &'a (dyn Fn(&M, &[f64]) -> Option<V3> + Sync);
type Goes<'a, M> = &'a (dyn Fn(&M, &[f64]) -> bool + Sync);

fn body<M>(ranges: &[[f64; 2]], new: &(dyn Fn() -> M + Sync), at: At<M>, goes: Goes<M>) -> Option<Found> {
    let machine = new();
    let mid = middle(ranges);
    let centre = at(&machine, &mid)?;
    // Which axes move the tool, and which of them on a straight line. Tried a little off the middle, where an arm
    // stretched out would hide what its wrist does.
    let from: Vec<f64> = ranges.iter().map(|r| r[0] + 0.43 * (r[1] - r[0])).collect();
    let moved = |i: usize, share: f64| {
        let mut pose = from.clone();
        pose[i] = ranges[i][0] + share * (ranges[i][1] - ranges[i][0]);
        at(&machine, &pose)
    };
    let (mut moving, mut straight) = (Vec::new(), Vec::new());
    for i in 0..ranges.len() {
        let [a, b, c] = [moved(i, 0.0)?, moved(i, 0.3)?, moved(i, 1.0)?];
        let size = |v: V3| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        if size(sub(b, a)).max(size(sub(c, a))) > 1e-6 {
            moving.push(i);
            straight.push((size(sub(sub(b, a), sub(c, a).map(|v| 0.3 * v))) < 1e-6).then_some(sub(c, a)));
        }
    }
    let middle = moving.len() < ranges.len();
    let ways: Option<Vec<V3>> = straight.into_iter().collect();
    match (moving.len(), ways) {
        (0, _) => None,
        // One pose to a place: the edge is found along the axes themselves.
        (1..=3, Some(ways)) => Some(along_axes(ranges, &moving, &ways, middle, new, at, goes)),
        (1, None) => {
            let way = sub(moved(moving[0], 1.0)?, moved(moving[0], 0.0)?);
            Some(along_axes(ranges, &moving, &[way], middle, new, at, goes))
        }
        _ => by_trying(ranges, centre, middle, new, at, goes),
    }
}

fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|k| a[k] - b[k])
}

/// The nodes of a grid along one axis, a hair past its ends too: its cells there are as thin as that, so that the body
/// has the range's own sharp edges.
fn nodes([low, high]: [f64; 2], n: usize) -> Vec<f64> {
    let hair = 1e-6 * (high - low);
    let between = (0..n).map(|i| low + (high - low) * i as f64 / (n - 1) as f64);
    std::iter::once(low - hair).chain(between).chain([high + hair]).collect()
}

/// The body of a machine whose axes `moving` move its tool along `ways`, each place by one pose: a grid over the axes,
/// and between a node the machine goes to and one it does not the edge by halving.
fn along_axes<M>(
    ranges: &[[f64; 2]],
    moving: &[usize],
    ways: &[V3],
    middle: bool,
    new: &(dyn Fn() -> M + Sync),
    at: At<M>,
    goes: Goes<M>,
) -> Found {
    // Directions the tool does not move in: there the body is `THIN`.
    let mut frame: Vec<V3> = Vec::new();
    let square = |v: V3, frame: &[V3]| {
        let v = frame.iter().fold(v, |v, f| {
            let along: f64 = (0..3).map(|k| v[k] * f[k]).sum();
            std::array::from_fn(|k| v[k] - along * f[k])
        });
        let size = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        (size > 0.1).then(|| v.map(|x| x / size))
    };
    for way in ways {
        let size = way.iter().map(|x| x * x).sum::<f64>().sqrt();
        frame.extend(square(way.map(|x| x / size), &frame));
    }
    let across = frame.len();
    for way in [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]] {
        if frame.len() < 3 {
            frame.extend(square(way, &frame));
        }
    }
    let thin = &frame[across..];
    let grid: [Vec<f64>; 3] = std::array::from_fn(|k| match moving.get(k) {
        Some(i) => nodes(ranges[*i], NODES),
        None => nodes([-THIN / 2.0, THIN / 2.0], 2),
    });
    let mid = self::middle(ranges);
    let pose = |x: V3| {
        let mut pose = mid.clone();
        moving.iter().zip(x).for_each(|(i, v)| pose[*i] = v);
        pose
    };
    let inside = |machine: &M, x: V3| {
        let within = (0..3).all(|k| x[k] >= grid[k][1] && x[k] <= grid[k][grid[k].len() - 2]);
        within && goes(machine, &pose(x))
    };
    let size = [0, 1, 2].map(|k| grid[k].len());
    let node = |i: [usize; 3]| std::array::from_fn(|k| grid[k][i[k]]);
    let count = size.iter().product();
    let place = |n: usize| [n % size[0], n / size[0] % size[1], n / size[0] / size[1]];
    let full: Vec<bool> = pieces(count, |range| {
        let machine = new();
        range.map(|n| inside(&machine, node(place(n)))).collect()
    });
    let step = [1, size[0], size[0] * size[1]];
    // Per node the crossing towards the next along each axis.
    let crossings: Vec<[f64; 3]> = pieces(count, |range| {
        let machine = new();
        let one = |n: usize| {
            let i = place(n);
            std::array::from_fn(|k| {
                if i[k] + 1 >= size[k] || full[n] == full[n + step[k]] {
                    return f64::NAN;
                }
                let (mut a, mut b) = (node(i), node(i));
                b[k] = grid[k][i[k] + 1];
                if full[n + step[k]] {
                    std::mem::swap(&mut a, &mut b);
                }
                // From where it goes to where it does not; past a range's end there is nothing to look for.
                for _ in 0..if (b[k] - a[k]).abs() < 1e-3 * (grid[k][size[k] - 1] - grid[k][0]) { 0 } else { 12 } {
                    let half = std::array::from_fn(|k| (a[k] + b[k]) / 2.0);
                    if inside(&machine, half) { a = half } else { b = half }
                }
                a[k]
            })
        };
        range.map(one).collect()
    });
    let (cells, triangles) = surface(size, |n| full[n], |n, k| crossings[n][k], |k, i| grid[k][i]);
    let machine = new();
    let mut points = Vec::with_capacity(cells.len());
    let mut poses = Vec::with_capacity(cells.len());
    for (x, corner) in cells {
        let (on, beside) = (pose(x), pose(node(place(corner))));
        let from = at(&machine, &on).or_else(|| at(&machine, &beside)).unwrap_or_default();
        points.push(std::array::from_fn(|k| {
            from[k] + thin.iter().zip(&x[moving.len()..]).map(|(way, off)| way[k] * off).sum::<f64>()
        }));
        poses.push([on, beside]);
    }
    // Between the nodes the surface is flat: off a round one by its bow over a cell's width.
    let widest =
        (0..moving.len()).map(|k| (grid[k][2] - grid[k][1]) * length(ways[k]) / range(&grid[k])).fold(0.0, f64::max);
    let within = if full.iter().filter(|f| **f).count() == size.iter().map(|n| n - 2).product::<usize>() {
        0.0
    } else {
        widest / 4.0
    };
    outwards(Found { points, triangles, poses, within, middle })
}

fn length(v: V3) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn range(nodes: &[f64]) -> f64 {
    nodes[nodes.len() - 1] - nodes[0]
}

/// The body of a machine with several poses to a place, or joints that swing its tool: many poses spread evenly over the
/// joints' ranges, and the cells of space their tools fall into.
fn by_trying<M>(
    ranges: &[[f64; 2]],
    centre: V3,
    middle: bool,
    new: &(dyn Fn() -> M + Sync),
    at: At<M>,
    goes: Goes<M>,
) -> Option<Found> {
    // Martin Roberts' R sequence: the golden ratio's way of never coming near an earlier point, in any number of axes.
    let ratio = (0..40).fold(2.0f64, |x, _| (1.0 + x).powf(1.0 / (ranges.len() + 1) as f64));
    let pose = |n: usize| -> Vec<f64> {
        let share = |i: usize| (0.5 + (n + 1) as f64 * ratio.powi(-(i as i32 + 1)).fract()).fract();
        ranges.iter().enumerate().map(|(i, r)| r[0] + (r[1] - r[0]) * share(i)).collect()
    };
    let tool = |machine: &M, pose: &[f64]| {
        at(machine, pose).filter(|p| p.iter().all(|v| v.is_finite()) && goes(machine, pose))
    };
    // A first look at how far it goes, the ranges' corners among it.
    let bounds = pieces(1 << 17, |range| {
        let machine = new();
        let corner = |n: usize| ranges.iter().enumerate().map(|(i, r)| r[n >> i & 1]).collect::<Vec<_>>();
        let mut out = (centre, centre);
        for n in range {
            let poses = [Some(pose(n)), (n < 1 << ranges.len().min(12)).then(|| corner(n))];
            for p in poses.iter().flatten().filter_map(|p| tool(&machine, p)) {
                out = (std::array::from_fn(|k| p[k].min(out.0[k])), std::array::from_fn(|k| p[k].max(out.1[k])));
            }
        }
        vec![out]
    });
    let (low, high) = bounds.into_iter().fold((centre, centre), |a, b| {
        (std::array::from_fn(|k| a.0[k].min(b.0[k])), std::array::from_fn(|k| a.1[k].max(b.1[k])))
    });
    let cell = (0..3).map(|k| high[k] - low[k]).fold(0.0, f64::max) / CELLS as f64;
    if cell < 1e-9 {
        return None;
    }
    // Cells across, and one beside them all round that stays empty; a side thinner than a few is one cell of its own size.
    let across: [usize; 3] = std::array::from_fn(|k| match ((high[k] - low[k]) / cell).ceil() as usize {
        0..=3 => 1,
        n => n,
    });
    let width: V3 = std::array::from_fn(|k| match across[k] {
        1 => (high[k] - low[k]).max(THIN),
        n => (high[k] - low[k]) / n as f64,
    });
    let start: V3 = std::array::from_fn(|k| (low[k] + high[k]) / 2.0 - width[k] * across[k] as f64 / 2.0);
    let size = across.map(|n| n + 4);
    let step = [1, size[0], size[0] * size[1]];
    let count = size.iter().product::<usize>();
    let tried = pieces(TRIES, |range| {
        let machine = new();
        let mut first = vec![0u32; count];
        for n in range {
            if n % 65536 == 0 {
                check_cancelled();
            }
            let Some(p) = tool(&machine, &pose(n)) else { continue };
            let i: [usize; 3] =
                std::array::from_fn(|k| (((p[k] - start[k]) / width[k]) as usize).min(across[k] - 1) + 2);
            let cell = &mut first[i[0] * step[0] + i[1] * step[1] + i[2] * step[2]];
            if *cell == 0 {
                *cell = n as u32 + 1;
            }
        }
        vec![first]
    });
    let mut first = vec![0u32; count];
    for one in tried {
        first.iter_mut().zip(one).filter(|(a, _)| **a == 0).for_each(|(a, b)| *a = b);
    }
    // Smoothed over the neighbouring cells, so that the body has no steps: a flat side stays where it is.
    let mut share: Vec<f64> = first.iter().map(|f| f64::from(u8::from(*f > 0))).collect();
    for k in (0..3).filter(|k| across[*k] > 1) {
        let of = share.clone();
        let inner = |n: usize| (1..size[k] - 1).contains(&(n / step[k] % size[k]));
        for n in (0..count).filter(|n| inner(*n)) {
            share[n] = (of[n - step[k]] + 2.0 * of[n] + of[n + step[k]]) / 4.0;
        }
    }
    let node = |k: usize, i: usize| start[k] + (i as f64 - 1.5) * width[k];
    let crossing = |n: usize, k: usize| {
        let i = n / step[k] % size[k];
        let (a, b) = (share[n], share[n + step[k]]);
        node(k, i) + (0.5 - a) / (b - a) * width[k]
    };
    let (cells, triangles) = surface(size, |n| share[n] > 0.5, crossing, node);
    let mut poses = Vec::with_capacity(cells.len());
    for (_, corner) in &cells {
        // The cell itself, or where it was only smoothed over, one beside it that a pose fell into.
        let beside = [0, step[0], step[1], step[2]].into_iter().flat_map(|s| [corner + s, corner - s]);
        let n = beside.filter_map(|n| first.get(n)).find(|n| **n > 0).map_or(0, |n| *n as usize - 1);
        poses.push([pose(n), pose(n)]);
    }
    let points = cells.into_iter().map(|(p, _)| p).collect();
    // Aslant through a cell it is off by the cell's own diagonal.
    Some(outwards(Found { points, triangles, poses, within: 1.5 * cell, middle }))
}

/// The surface between a grid's full nodes and its empty ones (naive surface nets): one corner to each cell it passes
/// through, at the middle of where it crosses the cell's edges, with a full node of the cell beside it; and two triangles
/// round each crossed edge. Nodes at the grid's own ends are empty.
#[allow(clippy::type_complexity)]
fn surface(
    size: [usize; 3],
    full: impl Fn(usize) -> bool,
    crossing: impl Fn(usize, usize) -> f64,
    node: impl Fn(usize, usize) -> f64,
) -> (Vec<(V3, usize)>, Vec<[u32; 3]>) {
    let step = [1, size[0], size[0] * size[1]];
    let count: usize = size.iter().product();
    let (mut cells, mut number) = (Vec::new(), vec![u32::MAX; count]);
    for n in 0..count {
        let i = [n % size[0], n / size[0] % size[1], n / size[0] / size[1]];
        if (0..3).any(|k| i[k] + 1 >= size[k]) {
            continue;
        }
        let corner = |c: usize| n + (0..3).filter(|k| c >> k & 1 > 0).map(|k| step[k]).sum::<usize>();
        let (mut sum, mut crossed) = ([0.0; 3], 0.0);
        for c in 0..8usize {
            for k in (0..3).filter(|k| c >> k & 1 == 0) {
                let (a, b) = (corner(c), corner(c | 1 << k));
                if full(a) != full(b) {
                    let mut at: V3 = std::array::from_fn(|m| node(m, i[m] + (c >> m & 1)));
                    at[k] = crossing(a, k);
                    (0..3).for_each(|m| sum[m] += at[m]);
                    crossed += 1.0;
                }
            }
        }
        if crossed > 0.0 {
            number[n] = cells.len() as u32;
            let beside = (0..8).map(corner).find(|c| full(*c)).unwrap_or(n);
            cells.push((sum.map(|v| v / crossed), beside));
        }
    }
    let mut triangles = Vec::new();
    for n in 0..count {
        for k in 0..3 {
            if n / step[k] % size[k] + 1 >= size[k] || full(n) == full(n + step[k]) {
                continue;
            }
            let (u, v) = (step[(k + 1) % 3], step[(k + 2) % 3]);
            let mut round = [n - u - v, n - v, n, n - u].map(|c| number[c]);
            if !full(n) {
                round.reverse();
            }
            let [a, b, c, d] = round;
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    (cells, triangles)
}

/// The volume within a closed surface, m³: negative where its fronts are inside.
fn volume(points: &[V3], triangles: &[[u32; 3]]) -> f64 {
    let of = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| points[i as usize]);
        a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])
    };
    triangles.iter().map(of).sum::<f64>() / 6.0
}

/// The body with its triangles' fronts outside: axes that run against the scene's turn it inside out.
fn outwards(mut found: Found) -> Found {
    if volume(&found.points, &found.triangles) < 0.0 {
        found.triangles.iter_mut().for_each(|t| t.swap(1, 2));
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{PI, TAU};

    fn found(ranges: &[[f64; 2]], at: At<()>, goes: Goes<()>) -> Found {
        body(ranges, &|| (), at, goes).unwrap()
    }

    /// Three straight axes: their ranges' box, with sharp edges. One of them running against the scene's changes nothing.
    #[test]
    fn straight_axes_reach_their_box() {
        for sign in [1.0, -1.0] {
            let found =
                found(&[[0.0, 1.0], [-1.0, 1.0], [0.2, 0.5]], &|(), p| Some([p[1], sign * p[0], p[2]]), &|(), _| true);
            assert!((volume(&found.points, &found.triangles) - 0.6).abs() < 1e-5);
            assert_eq!(found.within, 0.0);
            assert!(found.points.iter().all(|p| p[0].abs() < 1.0 + 1e-5 && p[2] < 0.5 + 1e-5));
        }
    }

    /// Cut by a ball round the origin, it is the ball's piece, as near as it says.
    #[test]
    fn an_envelope_cuts_the_box() {
        let ball: Goes<()> = &|(), p| p.iter().map(|v| v * v).sum::<f64>() < 1.0;
        let found = found(&[[-1.2, 1.2], [-1.2, 1.2], [0.0, 1.2]], &|(), p| Some([p[0], p[1], p[2]]), ball);
        let is = volume(&found.points, &found.triangles);
        assert!((is / (2.0 / 3.0 * PI) - 1.0).abs() < 0.005, "{is}");
        let off = |p: &V3| if p[2] > 1e-3 { (length(*p) - 1.0).abs() } else { 0.0 };
        assert!(found.within < 0.02 && found.points.iter().all(|p| off(p) < found.within));
    }

    /// A tool that stays in a plane has a sheet, and a turning axis that does not move it is left at its middle.
    #[test]
    fn a_plane_is_a_sheet() {
        let found = found(&[[0.0, 1.0], [0.0, 0.5], [-3.0, 3.0]], &|(), p| Some([p[0], 0.7, p[1]]), &|(), _| true);
        assert!((volume(&found.points, &found.triangles) - 0.5 * THIN).abs() < 1e-7 && found.middle);
        assert!(body(&[[-3.0, 3.0]], &|| (), &|(), _| Some([0.0; 3]), &|(), _| true).is_none(), "only turned");
    }

    /// An arm of 0.5 m and 0.3 m that turns all the way round and lifts by 0.4 m: a ring from 0.2 m to 0.8 m.
    #[test]
    fn an_arm_reaches_a_ring() {
        let at: At<()> = &|(), p| {
            let (a, b) = (p[0], p[0] + p[1]);
            Some([0.5 * a.cos() + 0.3 * b.cos(), 0.5 * a.sin() + 0.3 * b.sin(), p[2]])
        };
        let found = found(&[[-PI, PI], [0.0, TAU / 2.0], [0.0, 0.4]], at, &|(), _| true);
        let (is, exact) = (volume(&found.points, &found.triangles), PI * (0.64 - 0.04) * 0.4);
        // Cells of 29 mm that the edge passes through count as reached.
        assert!((is / exact - 1.0).abs() < 0.06, "{is} for {exact}");
        let radius = |p: &V3| p[0].hypot(p[1]);
        assert!(found.points.iter().all(|p| radius(p) < 0.8 + found.within && radius(p) > 0.2 - found.within));
    }
}
