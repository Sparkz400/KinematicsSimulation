"""Makes the STEP files the reader's tests load (crates/sim-components/tests/step) and what OpenCascade says of each.

The parts are our own. OpenCascade reads every file back, and what it finds there is written to expected.json in metres:
per solid the volume, the centre of mass, the inertia per unit of density about it, the bounding box, the number of
faces, and the cylinders' axes, all in the frame of the outermost assembly.

    uv venv occt && uv pip install --python occt cadquery==2.8.0
    occt/Scripts/python tools/cad/make_step_fixtures.py [folder] [--random SEED]

`--random SEED` adds a random solid (cuts, unions, fillets) to the folder instead, for a search by hand: the ignored
test `step::tests::a_folder_of_files` reads the folder STEP_FOLDER. OpenCascade never ends some fillets: use a timeout.
"""

import argparse
import json
import math
import random
import re
from pathlib import Path

import cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer

HERE = Path(__file__).resolve().parents[2] / "crates/sim-components/tests/step"


def block():
    """Holes through, blind and countersunk, a slot."""
    return (
        cq.Workplane("XY").box(80, 50, 20)
        .faces(">Z").workplane().rect(60, 30, forConstruction=True).vertices().hole(8)
        .faces(">Z").workplane().cskHole(6, 12, 82, 12)
        .faces(">X").workplane().hole(10, 25)
        .faces(">Z").workplane().center(0, 17).slot2D(30, 5).cutBlind(-4)
    )


def shaft():
    """Hollow, stepped, with a keyway."""
    body = cq.Workplane("XY").circle(20).extrude(60).faces(">Z").workplane().circle(15).extrude(50)
    body = body.faces("<Z").workplane().hole(12)
    return body.cut(cq.Workplane("XY", origin=(0, 12, 75)).box(5, 6, 25)).translate((100, 40, 7))


def flange():
    """A tube with a flange: fillets, chamfers, a ring of holes."""
    body = cq.Workplane("XY").circle(50).extrude(12).faces(">Z").workplane().circle(25).extrude(60)
    body = body.faces("<Z").workplane().hole(36)
    body = body.edges(cq.selectors.BoxSelector((-27, -27, 11), (27, 27, 13))).fillet(6)
    body = body.faces(">Z").edges().chamfer(1.5)
    return body.faces("<Z").workplane().polarArray(40, 0, 360, 6).hole(7)


def ball():
    """A sphere cut flat, bored, and with an eighth taken out."""
    body = cq.Workplane("XY").sphere(30).cut(cq.Workplane("XY").box(100, 100, 40, centered=(True, True, False)).translate((0, 0, 18)))
    body = body.cut(cq.Workplane("XY").circle(6).extrude(100, both=True))
    return body.cut(cq.Workplane("XY").box(40, 40, 40, centered=False).rotate((0, 0, 0), (1, 1, 0), 180))


def torus():
    """Part of a ring."""
    return cq.Workplane("XZ").center(40, 0).circle(9).revolve(130, (-40, 0, 0), (-40, 1, 0))


def ring():
    return cq.Workplane(cq.Solid.makeTorus(30, 6))


def whole_ball():
    return cq.Workplane("XY").sphere(25).translate((5, -3, 60))


def cone():
    """A tip, and a cone cut along by a plane (a hyperbola)."""
    tip = cq.Workplane(cq.Solid.makeCone(25, 0, 50))
    return tip.cut(cq.Workplane("XY").box(100, 20, 100).translate((0, 18, 0)))


def loft():
    """B-spline surfaces: from a square to a circle, with a spline outline on it."""
    body = cq.Workplane("XY").rect(60, 40).workplane(offset=50).circle(15).loft(combine=True)
    outline = cq.Workplane("XY", origin=(0, 0, -15)).spline([(-28, -15), (0, -19), (28, -12), (24, 14), (-5, 18)], periodic=True).close()
    return body.union(outline.extrude(15))


def sweep():
    """A tube along a spline, and a spline's area turned round an axis."""
    path = cq.Workplane("XZ").spline([(0, 0), (10, 30), (40, 40), (60, 70)])
    pipe = cq.Workplane("XY").circle(7).circle(5).sweep(path)
    vase = cq.Workplane("XZ", origin=(90, 0, 0)).moveTo(0, 0).lineTo(20, 0).spline([(28, 20), (12, 45), (16, 60)], includeCurrent=True).lineTo(0, 60).close().revolve(360, (0, 0, 0), (0, 1, 0))
    return pipe.add(vase)


def case():
    """A rounded housing, hollow: a void with a shell of its own."""
    outer = cq.Workplane("XY").box(70, 50, 40).edges().fillet(8)
    return outer.cut(cq.Workplane("XY").box(50, 30, 20).edges("|Z").fillet(5))


def elliptic():
    """An ellipse drawn out aslant, bored across."""
    body = cq.Workplane("XY").ellipse(30, 18).extrude(40, taper=0)
    return body.cut(cq.Workplane("YZ").circle(9).extrude(60, both=True).rotate((0, 0, 0), (0, 1, 0), 25).translate((0, 0, 20)))


def assembly():
    """Two deep: a gripper with two fingers, one turned, twice on a carrier."""
    finger = cq.Workplane("XY").box(10, 20, 60).faces(">X").workplane().center(0, 15).hole(6)
    base = cq.Workplane("XY").box(80, 40, 15).faces(">Z").workplane().hole(20)
    gripper = cq.Assembly(name="gripper")
    gripper.add(base, name="base", color=cq.Color(0.2, 0.4, 0.8))
    gripper.add(finger, name="finger left", color=cq.Color(0.9, 0.1, 0.1), loc=cq.Location((-30, 0, 37.5)))
    gripper.add(finger, name="finger right", color=cq.Color(0.9, 0.1, 0.1), loc=cq.Location((30, 0, 37.5), (0, 0, 1), 180))
    whole = cq.Assembly(name="carrier")
    whole.add(cq.Workplane("XY").box(300, 60, 10), name="beam", color=cq.Color(0.5, 0.5, 0.5))
    whole.add(gripper, name="gripper a", loc=cq.Location((-90, 0, -60), (1, 0, 0), 180))
    whole.add(gripper, name="gripper b", loc=cq.Location((90, 10, 40), (1, 1, 0), 35))
    return whole


def write(path, shape, schema, unit="MM"):
    if isinstance(shape, cq.Assembly):
        Interface_Static.SetCVal_s("write.step.schema", schema)
        shape.export(str(path), "STEP")
    else:
        writer = STEPControl_Writer()
        Interface_Static.SetCVal_s("write.step.schema", schema)
        Interface_Static.SetCVal_s("write.step.unit", unit)
        Interface_Static.SetIVal_s("write.surfacecurve.mode", 0)
        for value in shape.vals():
            writer.Transfer(value.wrapped, STEPControl_AsIs)
        assert writer.Write(str(path)) == IFSelect_RetDone
        Interface_Static.SetCVal_s("write.step.unit", "MM")
    text = path.read_text()
    # The same file each time, and short.
    text = re.sub(r"'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d'", "'2026-01-01T00:00:00'", text)
    text = re.sub(r"LOCAL_TIME\(\d+,\d+,", "LOCAL_TIME(0,0,", text)
    text = re.sub(r"CALENDAR_DATE\(\d+,\d+,\d+\)", "CALENDAR_DATE(2026,1,1)", text)
    path.write_text(text, newline="\n")


def expected(path):
    reader = STEPControl_Reader()
    assert reader.ReadFile(str(path)) == IFSelect_RetDone
    reader.TransferRoots()
    solids = []
    for solid in cq.Shape.cast(reader.OneShape()).Solids():
        props = GProp_GProps()
        # Not the form with a tolerance: it was a hundred times further off on B-spline faces.
        BRepGProp.VolumeProperties_s(solid.wrapped, props)
        com, matrix, box = props.CentreOfMass(), props.MatrixOfInertia(), Bnd_Box()
        BRepBndLib.AddOptimal_s(solid.wrapped, box, False, False)
        corners = box.Get()
        cylinders = []
        for face in solid.Faces():
            surface = BRepAdaptor_Surface(face.wrapped)
            if surface.GetType() == GeomAbs_Cylinder:
                axis = surface.Cylinder().Axis()
                at, along = axis.Location(), axis.Direction()
                cylinders.append({
                    "origin": [at.X() / 1e3, at.Y() / 1e3, at.Z() / 1e3],
                    "axis": [along.X(), along.Y(), along.Z()],
                    "radius": surface.Cylinder().Radius() / 1e3,
                })
        solids.append({
            "volume": props.Mass() / 1e9,
            "com": [com.X() / 1e3, com.Y() / 1e3, com.Z() / 1e3],
            "inertia": [[matrix.Value(r, c) / 1e15 for c in (1, 2, 3)] for r in (1, 2, 3)],
            "min": [v / 1e3 for v in corners[:3]],
            "max": [v / 1e3 for v in corners[3:]],
            "faces": len(solid.Faces()),
            "cylinders": cylinders,
        })
    return solids


def chance(rng):
    """A random solid: bodies cut from and joined to a block, some edges rounded or broken."""
    def body():
        kind, size = rng.randrange(5), [rng.uniform(8, 40) for _ in range(3)]
        if kind == 0:
            one = cq.Workplane("XY").box(*size)
        elif kind == 1:
            one = cq.Workplane("XY").circle(size[0] / 2).extrude(size[1] * 1.5, both=True)
        elif kind == 2:
            one = cq.Workplane("XY").sphere(size[0] * 0.7)
        elif kind == 3:
            one = cq.Workplane(cq.Solid.makeCone(size[0] / 2, size[1] / 6, size[2]))
        else:
            one = cq.Workplane(cq.Solid.makeTorus(size[0], size[0] / 3))
        axis = [rng.uniform(-1, 1) for _ in range(3)]
        angle = rng.choice([0, 90, rng.uniform(0, 360)])
        return one.rotate((0, 0, 0), axis if angle % 90 else (1, 0, 0), angle).translate([rng.uniform(-30, 30) for _ in range(3)])

    shape = cq.Workplane("XY").box(70, 60, 50)
    for _ in range(rng.randrange(2, 6)):
        shape = shape.cut(body()) if rng.random() < 0.6 else shape.union(body())
    for _ in range(4):
        edges = shape.edges().vals()
        some = rng.sample(edges, min(len(edges), rng.randrange(1, 5)))
        try:
            new = shape.newObject(some)
            new = new.fillet(rng.uniform(0.5, 4)) if rng.random() < 0.7 else new.chamfer(rng.uniform(0.5, 3))
            if new.val().isValid():
                shape = new
        except Exception:  # OpenCascade cannot round every edge
            pass
    return shape


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", nargs="?", type=Path, default=HERE)
    parser.add_argument("--random", type=int, metavar="SEED")
    args = parser.parse_args()
    args.folder.mkdir(parents=True, exist_ok=True)
    found = {}
    if args.random is not None:
        known = args.folder / "expected.json"
        found = json.loads(known.read_text()) if known.exists() else {}
        path = args.folder / f"random{args.random}.step"
        shape = chance(random.Random(args.random))
        assert shape.val().isValid() and shape.solids().size() > 0
        write(path, shape, "AP214IS")
        found[path.name] = expected(path)
    else:
        for make, schema, unit in [
            (block, "AP203", "MM"), (shaft, "AP214IS", "MM"), (flange, "AP242DIS", "MM"), (ball, "AP214IS", "MM"),
            (torus, "AP214IS", "MM"), (ring, "AP214IS", "MM"), (whole_ball, "AP214IS", "MM"), (cone, "AP214IS", "MM"),
            (loft, "AP214IS", "MM"), (sweep, "AP214IS", "MM"), (case, "AP242DIS", "MM"), (elliptic, "AP214IS", "INCH"),
            (assembly, "AP214IS", "MM"),
        ]:
            path = args.folder / f"{make.__name__}.step"
            write(path, make(), schema, unit)
            found[path.name] = expected(path)
    (args.folder / "expected.json").write_text(json.dumps(found, indent=1) + "\n", newline="\n")
    assert all(math.isfinite(s["volume"]) and s["volume"] > 0 for solids in found.values() for s in solids)
    for name, solids in found.items():
        print(name, len(solids), "solids", (args.folder / name).stat().st_size, "bytes")


if __name__ == "__main__":
    main()
