//! What is copied as text: tab-separated, a line per row, so that Excel and every other table program takes it.

use crate::model::Table;
use crate::numbers::with_comma;

/// `table` as text, its numbers with a decimal comma where `comma` asks for it. Of a cell that explains itself
/// (`model::off_cell`) only what it shows.
pub fn table(table: &Table, comma: bool) -> String {
    let cell = |cell: &String| {
        let shown = cell.split('\t').next().unwrap_or("").replace(['\r', '\n'], " ");
        if comma { with_comma(&shown) } else { shown }
    };
    table.iter().map(|row| row.iter().map(cell).collect::<Vec<_>>().join("\t") + "\n").collect()
}

/// The lines of a plot (name, points, drawn as dots).
pub type Series = Vec<(String, Vec<[f64; 2]>, bool)>;

/// Every point of `series` as a table: one column of `x` and one per line where all share it, else two per line.
pub fn series(x: &str, series: &Series) -> Table {
    let Some((_, first, _)) = series.first() else { return Vec::new() };
    let shared = series.iter().all(|(_, points, _)| points.iter().map(|p| p[0]).eq(first.iter().map(|p| p[0])));
    let mut head = if shared { vec![x.to_string()] } else { Vec::new() };
    for (name, ..) in series {
        head.extend(if shared { vec![name.clone()] } else { vec![x.to_string(), name.clone()] });
    }
    let rows = series.iter().map(|(_, points, _)| points.len()).max().unwrap_or(0);
    let cell = |v: f64| if v.is_finite() { v.to_string() } else { String::new() };
    let row = |i: usize| {
        let mut row = if shared { vec![cell(first[i][0])] } else { Vec::new() };
        for (_, points, _) in series {
            let at = points.get(i).map_or([String::new(), String::new()], |p| p.map(cell));
            row.extend_from_slice(if shared { &at[1..] } else { &at });
        }
        row
    };
    std::iter::once(head).chain((0..rows).map(row)).collect()
}

/// Per line its point nearest to `at` across, one row each: what the cursor stands at.
pub fn nearest(x: &str, y: &str, series: &Series, at: f64) -> Table {
    let row = |(name, points, _): &(String, Vec<[f64; 2]>, bool)| {
        let near = points.iter().filter(|p| p[0].is_finite() && p[1].is_finite());
        let [x, y] = near.min_by(|a, b| (a[0] - at).abs().total_cmp(&(b[0] - at).abs()))?;
        Some(vec![name.clone(), x.to_string(), y.to_string()])
    };
    std::iter::once(vec![String::new(), x.into(), y.into()]).chain(series.iter().filter_map(row)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn of(cells: &[&[&str]]) -> Table {
        cells.iter().map(|row| row.iter().map(|c| c.to_string()).collect()).collect()
    }

    #[test]
    fn a_table_is_tabs_and_lines() {
        let shown = of(&[&["Motor", "Peak [N m]"], &["Motor A", "1.25"], &["two\nlines", "\u{2013}\tnot worked out"]]);
        assert_eq!(table(&shown, false), "Motor\tPeak [N m]\nMotor A\t1.25\ntwo lines\t\u{2013}\n");
        assert_eq!(table(&shown, true), "Motor\tPeak [N m]\nMotor A\t1,25\ntwo lines\t\u{2013}\n");
    }

    #[test]
    fn a_gap_is_a_blank_row_in_the_same_column() {
        let plot = vec![("A".into(), vec![[0.0, 1.0], [f64::NAN; 2], [2.0, 3.0]], false)];
        assert_eq!(series("t", &plot), of(&[&["t", "A"], &["0", "1"], &["", ""], &["2", "3"]]));
        assert_eq!(nearest("t", "v", &plot, 1.9), of(&[&["", "t", "v"], &["A", "2", "3"]]));
    }

    #[test]
    fn a_plot_shares_its_first_column_where_it_can() {
        let a = ("A".to_string(), vec![[0.0, 1.0], [0.5, 2.0]], false);
        let same = ("B".to_string(), vec![[0.0, 3.0], [0.5, 4.5]], false);
        let other = ("C".to_string(), vec![[0.25, 7.0]], true);
        let rows = series("t", &vec![a.clone(), same]);
        assert_eq!(rows, of(&[&["t", "A", "B"], &["0", "1", "3"], &["0.5", "2", "4.5"]]));
        let rows = series("t", &vec![a.clone(), other.clone()]);
        assert_eq!(rows, of(&[&["t", "A", "t", "C"], &["0", "1", "0.25", "7"], &["0.5", "2", "", ""]]));
        let at = nearest("t", "v", &vec![a, other], 0.4);
        assert_eq!(at, of(&[&["", "t", "v"], &["A", "0.5", "2"], &["C", "0.25", "7"]]));
        assert!(series("t", &Vec::new()).is_empty());
    }
}
