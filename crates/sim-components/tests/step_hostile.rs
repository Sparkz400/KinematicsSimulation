//! STEP files made to hurt: in a program of its own, whose memory is counted.

use sim_components::step::read;
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

/// The system's memory, up to 5 GB of it.
struct Counted;
static NOW: AtomicUsize = AtomicUsize::new(0);
static MOST: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counted {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let now = NOW.fetch_add(layout.size(), Relaxed) + layout.size();
        MOST.fetch_max(now, Relaxed);
        if now > 5_000_000_000 {
            eprintln!("over 5 GB");
            std::process::exit(1);
        }
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, at: *mut u8, layout: Layout) {
        NOW.fetch_sub(layout.size(), Relaxed);
        unsafe { System.dealloc(at, layout) }
    }
}

#[global_allocator]
static COUNTED: Counted = Counted;

fn wrapped(data: &str) -> String {
    format!("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{data}\nENDSEC;\nEND-ISO-10303-21;\n")
}

/// A corner of the unit cube cut off, in mm: 1/6 mm^3, in points alone.
const TETRAHEDRON: &str = "#1=CARTESIAN_POINT('',(0.,0.,0.));#2=CARTESIAN_POINT('',(1.,0.,0.));
    #3=CARTESIAN_POINT('',(0.,1.,0.));#4=CARTESIAN_POINT('',(0.,0.,1.));
    #11=POLY_LOOP('',(#1,#3,#2));#12=POLY_LOOP('',(#1,#2,#4));#13=POLY_LOOP('',(#1,#4,#3));#14=POLY_LOOP('',(#2,#3,#4));
    #21=FACE_OUTER_BOUND('',#11,.T.);#22=FACE_OUTER_BOUND('',#12,.T.);#23=FACE_OUTER_BOUND('',#13,.T.);
    #24=FACE_OUTER_BOUND('',#14,.T.);
    #31=DIRECTION('',(0.,0.,-1.));#32=DIRECTION('',(0.,-1.,0.));#33=DIRECTION('',(-1.,0.,0.));
    #34=DIRECTION('',(1.,1.,1.));
    #41=AXIS2_PLACEMENT_3D('',#1,#31,$);#42=AXIS2_PLACEMENT_3D('',#1,#32,$);#43=AXIS2_PLACEMENT_3D('',#1,#33,$);
    #44=AXIS2_PLACEMENT_3D('',#2,#34,$);
    #51=PLANE('',#41);#52=PLANE('',#42);#53=PLANE('',#43);#54=PLANE('',#44);
    #61=FACE_SURFACE('',(#21),#51,.T.);#62=FACE_SURFACE('',(#22),#52,.T.);#63=FACE_SURFACE('',(#23),#53,.T.);
    #64=FACE_SURFACE('',(#24),#54,.T.);";

/// Files of some hundred kilobytes that ask for far more than they hold. Before their work and memory were counted each
/// of them took over a minute or over 6 GB, or ended the program; now none takes more than some seconds, and all of them at
/// once stay below the limit of `Counted`.
#[test]
fn small_files_that_ask_for_much() {
    let shell = |faces: &str, more: &str| {
        format!(
            "{TETRAHEDRON}{more}#71=CLOSED_SHELL('',({faces}));#72=MANIFOLD_SOLID_BREP('b',#71);
             #81=SHAPE_REPRESENTATION('',(#72),$);"
        )
    };
    let good = "#61,#62,#63,#64";
    let edge = "#88=DIRECTION('',(1.,0.,0.));#89=VECTOR('',#88,1.);#90=VERTEX_POINT('',#1);#91=VERTEX_POINT('',#2);
        #92=LINE('',#1,#89);#93=EDGE_CURVE('',#90,#91,#92,.T.);#94=ORIENTED_EDGE('',*,*,#93,.T.);
        #95=ORIENTED_EDGE('',*,*,#93,.F.);#97=FACE_BOUND('',#96,.T.);#98=ADVANCED_FACE('',(#97),#51,.T.);";
    let long = |what: &str, n: usize| vec![what; n].join(",");
    let sweep = |surface: &str| {
        let n = 20_000;
        let ones = long("1", n - 4);
        let knots: Vec<String> = (0..n - 2).map(|k| k.to_string()).collect();
        format!(
            "{edge}#96=POLY_LOOP('',({}));#200=B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.U.,.F.,.F.,(4,{ones},4),({}),.U.);
             #201={surface};#99=ADVANCED_FACE('',(#97),#201,.T.);",
            long("#1,#2,#3", n / 3),
            long("#1,#2,#3,#4", n / 4),
            knots.join(",")
        )
    };
    // 2^16 times the same solid, in a product within a product.
    let mut nested = String::new();
    for id in (1000..=1160).step_by(10) {
        nested += &format!(
            "#{id}=PRODUCT('p','',$,());#{}=PRODUCT_DEFINITION_FORMATION('','',#{id});#{}=PRODUCT_DEFINITION('','',#{},$);",
            id + 1,
            id + 2,
            id + 1
        );
        for k in [3, 4].iter().filter(|_| id < 1160) {
            let (own, next) = (id + 2, id + 12);
            nested += &format!("#{}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('','','',#{own},#{next},$);", id + k);
        }
    }
    nested += "#74=PRODUCT_DEFINITION_SHAPE('','',#1162);#75=SHAPE_DEFINITION_REPRESENTATION(#74,#81);";
    let name = "N".repeat(200_000);
    let files = [
        ("words after words", format!("#1=X({}(1));", "A ".repeat(400_000))),
        ("one edge often", shell("#98", &format!("{edge}#96=EDGE_LOOP('',({}));", long("#94", 300_000)))),
        ("there and back", shell("#98", &format!("{edge}#96=EDGE_LOOP('',({}));", long("#94,#95", 150_000)))),
        ("a drawn spline", shell("#99", &sweep("SURFACE_OF_LINEAR_EXTRUSION('',#200,#89)"))),
        ("a turned spline", shell("#99", &sweep("SURFACE_OF_REVOLUTION('',#200,#41)"))),
        ("solids in solids", shell(&long(good, 3000), "") + &nested),
        (
            "a long name",
            shell(good, "")
                + &format!("#1000=PRODUCT('p','{name}',$,());#1001=PRODUCT_DEFINITION_FORMATION('','',#1000);")
                + "#1002=PRODUCT_DEFINITION('','',#1001,$);#74=PRODUCT_DEFINITION_SHAPE('','',#1002);
                   #75=SHAPE_DEFINITION_REPRESENTATION(#74,#81);",
        ),
        (
            "a Bezier curve of no points",
            shell(
                &format!("{good},#99"),
                "#200=BEZIER_CURVE('',3,(),.U.,.F.,.F.);#201=SURFACE_OF_REVOLUTION('',#200,#41);
                 #97=FACE_BOUND('',#11,.T.);#99=ADVANCED_FACE('',(#97),#201,.T.);",
            ),
        ),
        ("entities of many kinds", {
            let items: String = (600..2600).map(|id| format!("#{id}=STYLED_ITEM('',(#500),#72);")).collect();
            shell(good, "") + &format!("#500=({});", "A()".repeat(500_000)) + &items
        }),
        ("a round edge named often", {
            // 9e4 m of radius: a thousand pieces, at each of the names.
            let edge = "#5=CARTESIAN_POINT('',(9.E7,0.,0.));#90=VERTEX_POINT('',#5);#40=AXIS2_PLACEMENT_3D('',#1,$,$);
                #92=CIRCLE('',#40,9.E7);#93=EDGE_CURVE('',#90,#90,#92,.T.);#94=ORIENTED_EDGE('',*,*,#93,.T.);";
            let face = format!("#96=EDGE_LOOP('',({}));#97=FACE_BOUND('',#96,.T.);", long("#94", 300_000));
            shell("#98", &format!("{edge}{face}#98=ADVANCED_FACE('',(#97),#51,.T.);"))
        }),
        ("a line of points named often", {
            let face = format!("#96=POLY_LOOP('',({}));#97=FACE_BOUND('',#96,.T.);", long("#1,#2,#3", 30_000));
            shell("#98", &format!("{face}#98=ADVANCED_FACE('',({}),#51,.T.);", long("#97", 30_000)))
        }),
        ("faces that are not there, under many names", {
            let faces: Vec<String> = (0..200_000).map(|i| format!("#{}", 2_000_000 + i)).collect();
            let solids = (0..60).map(|k| {
                let (id, name) = (1000 + 10 * k, "N".repeat(180));
                format!(
                    "#{id}=PRODUCT('p','{k}{name}',$,());#{}=PRODUCT_DEFINITION_FORMATION('','',#{id});
                     #{}=PRODUCT_DEFINITION('','',#{},$);#{}=PRODUCT_DEFINITION_SHAPE('','',#{});
                     #{}=SHAPE_DEFINITION_REPRESENTATION(#{},#{});#{}=SHAPE_REPRESENTATION('',(#{}),$);
                     #{}=MANIFOLD_SOLID_BREP('b',#71);",
                    id + 1,
                    id + 2,
                    id + 1,
                    id + 3,
                    id + 2,
                    id + 4,
                    id + 3,
                    id + 5,
                    id + 5,
                    id + 6,
                    id + 6
                )
            });
            format!("{TETRAHEDRON}#71=CLOSED_SHELL('',(#61,{}));", faces.join(",")) + &solids.collect::<String>()
        }),
        ("a band wound round a closed surface of many knots", {
            // Four corners, each 5000 times; 900 turns there and back.
            let corners = [(1, 0), (0, 1), (-1, 0), (0, -1)].iter().enumerate();
            let points = corners.map(|(k, (x, y))| {
                format!(
                    "#{}=CARTESIAN_POINT('',({x}.,{y}.,0.));#{}=CARTESIAN_POINT('',({x}.,{y}.,1.));",
                    301 + k,
                    311 + k
                )
            });
            let rows: Vec<String> = (0..4).map(|k| long(&format!("(#{},#{})", 301 + k, 311 + k), 5000)).collect();
            let knots: Vec<String> = (0..20_001).map(|k| k.to_string()).collect();
            let surface = format!(
                "#201=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,({},(#301,#311)),.U.,.T.,.F.,.F.,(2,{},2),(2,2),({}),(0.,1.),.U.);",
                rows.join(","),
                long("1", 19_999),
                knots.join(",")
            );
            let ring = [long("#301,#302,#303,#304", 900), long("#314,#313,#312,#311", 900)].join(",");
            let face =
                format!("#96=POLY_LOOP('',({ring}));#97=FACE_BOUND('',#96,.T.);#98=ADVANCED_FACE('',(#97),#201,.T.);");
            shell("#98,#61", &(points.collect::<String>() + &surface + &face))
        }),
    ];
    let look = |what: &str, data: &str| {
        let started = std::time::Instant::now();
        // The notes are part of what a file can ask for.
        let notes = read(wrapped(data).as_bytes(), 1e-4).map_or(0, |model| model.skipped.len());
        assert!(notes < 1100, "{what}: {notes} notes");
        let took = started.elapsed().as_secs_f64();
        println!("{what}: {took:.1} s, {notes} notes, all together so far up to {} MB", MOST.load(Relaxed) >> 20);
        // With cargo-llvm-cov's counters every line costs more (56 s on GitHub, 24 December 2026): there nextest's own limit.
        assert!(took < 40.0 || cfg!(coverage), "{what}: {took:.0} s");
    };
    std::thread::scope(|scope| {
        for (what, data) in &files {
            scope.spawn(move || look(what, data));
        }
    });
}
