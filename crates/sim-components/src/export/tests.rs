use super::xlsx::{Cell, Sheet};
use super::*;
use crate::cad::{Body, Form};

fn part(files: &[(String, Vec<u8>)], name: &str) -> String {
    let file = files.iter().find(|(n, _)| n == name).unwrap_or_else(|| panic!("no {name}"));
    String::from_utf8(file.1.clone()).unwrap()
}

/// Numbers are numbers, a part number of digits stays the text it is, and a text a spreadsheet would run stays a text.
#[test]
fn a_workbook_has_numbers_as_numbers_and_no_formulas() {
    let csv =
        "part_number,torque[Nm],note\n0070,1.5e-3,\"=HYPERLINK(\"\"x\"\")\"\n12345,-2,\"a, <b>\"\n1,inf,-x\n8,+5,\n";
    let sheet = Sheet::of_csv("parts", csv);
    let text = |t: &str| Cell::Text(t.into());
    assert_eq!(sheet.rows[0], [text("part_number"), text("torque [Nm]"), text("note")]);
    assert_eq!(sheet.rows[1], [text("0070"), Cell::Number(0.0015), text("=HYPERLINK(\"x\")")]);
    assert_eq!(sheet.rows[2], [text("12345"), Cell::Number(-2.0), text("a, <b>")]);
    assert_eq!(sheet.rows[3], [text("1"), text("inf"), text("-x")]);
    assert_eq!(sheet.rows[4], [text("8"), Cell::Number(5.0), Cell::Empty]);
    let tabs = Sheet::of_csv("t", "part\tcount[]\nbelt, left\t2\n");
    assert_eq!(tabs.rows, [[text("part"), text("count")], [text("belt, left"), Cell::Number(2.0)]]);
    let book = xlsx::write(&[sheet.clone(), Sheet { name: "Parts".into(), ..sheet }]);
    let files = sim_core::zip::unzip(&book).unwrap();
    let first = part(&files, "xl/worksheets/sheet1.xml");
    assert!(!first.contains("<f>") && first.contains("<c r=\"B2\"><v>0.0015</v></c>"), "{first}");
    assert!(first.contains("a, &lt;b&gt;") && first.contains("ySplit=\"1\"") && first.contains("state=\"frozen\""));
    // The quote in front that keeps a text a text, also once it is typed into again.
    assert!(
        first.contains("<c r=\"C2\" s=\"2\" t=\"inlineStr\">")
            && part(&files, "xl/styles.xml").contains("quotePrefix=\"1\"")
    );
    // Excel takes no two sheets whose names differ in their case alone.
    assert!(part(&files, "xl/workbook.xml").contains("name=\"Parts 2\""));
}

/// A box 0.1 x 0.2 x 0.3 m has 100 * 200 * 300 = 6e6 mm3 and a cylinder of radius 50 mm and length 100 mm nearly
/// pi * 50^2 * 100 = 785 398 mm3 (a polygon is a little smaller); every edge is used once in each direction (closed,
/// all faces outwards).
#[test]
fn a_3mf_body_is_a_closed_solid_in_millimetres() {
    let body = |name: &str, form: Form| Body {
        name: name.into(),
        form,
        at: [1.0, 0.0, -0.5],
        axes: [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        color: [1.0, 0.5, 0.0],
    };
    let bodies = [body("a<b", Form::Box([0.1, 0.2, 0.3])), body("c", Form::Cylinder { radius: 0.05, length: 0.1 })];
    let model = part(&sim_core::zip::unzip(&threemf::write("m", &bodies)).unwrap(), "3D/3dmodel.model");
    assert!(model.contains("unit=\"millimeter\"") && model.contains("name=\"a&lt;b\" displaycolor=\"#FF8000\""));
    for (object, volume) in model.split("<object ").skip(1).zip([6e6, 785_398.0]) {
        let rows = |tag: &str, keys: [&str; 3]| -> Vec<[f64; 3]> {
            let value =
                |e: &str, k: &str| e.split(&format!("{k}=\"")).nth(1).unwrap().split('"').next().unwrap().parse();
            object.split(tag).skip(1).map(|e| keys.map(|k| value(e, k).unwrap())).collect()
        };
        let points = rows("<vertex ", ["x", "y", "z"]);
        let faces: Vec<[usize; 3]> =
            rows("<triangle ", ["v1", "v2", "v3"]).into_iter().map(|t| t.map(|v| v as usize)).collect();
        let edges: Vec<_> = faces.iter().flat_map(|[a, b, c]| [(*a, *b), (*b, *c), (*c, *a)]).collect();
        let once: std::collections::HashSet<_> = edges.iter().copied().collect();
        assert!(once.len() == edges.len() && edges.iter().all(|(a, b)| once.contains(&(*b, *a))));
        let six = |[a, b, c]: &[usize; 3]| crate::rigid::dot(points[*a], crate::rigid::cross(points[*b], points[*c]));
        let found = faces.iter().map(six).sum::<f64>() / 6.0;
        assert!(found <= volume * (1.0 + 1e-6) && found > 0.98 * volume, "{found} mm3 of {volume}");
    }
}

/// XML takes no control characters, and a number no exponent.
#[test]
fn texts_and_numbers_are_written_for_every_reader() {
    assert_eq!(xml("a\u{1}<\"&"), "a&lt;&quot;&amp;");
    assert_eq!([num(1e-7), num(250.0), num(-1e-15)], ["0.0000001", "250", "0"]);
}

/// Roll, pitch and yaw of R = Rz(yaw) Ry(pitch) Rx(roll) come back, and at the pole (pitch 90 deg) the rotation does.
#[test]
fn a_rotation_is_told_as_roll_pitch_yaw() {
    use crate::rigid::{about, mul};
    let columns = |[roll, pitch, yaw]: [f64; 3]| {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|v| {
            mul(
                &about([0.0, 0.0, 1.0], yaw),
                mul(&about([0.0, 1.0, 0.0], pitch), mul(&about([1.0, 0.0, 0.0], roll), v)),
            )
        })
    };
    let of = |c: [[f64; 3]; 3]| ros::rpy_of(&std::array::from_fn(|i| std::array::from_fn(|k| c[k][i])));
    let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-7);
    assert!(near(of(columns([0.4, -1.1, 2.5])), [0.4, -1.1, 2.5]));
    let pole = columns([0.4, std::f64::consts::FRAC_PI_2, 1.0]);
    assert!(columns(of(pole)).iter().zip(&pole).all(|(a, b)| near(*a, *b)));
}
