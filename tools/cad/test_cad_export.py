"""`sim-cli cad` read back with OpenCascade: every solid of the STEP file is valid, has the volume its kind has by formula,
and stands where the GLB written from the same scene has it. Needs sim-cli (SIM_CLI, or target/release) and cadquery-ocp."""

import json
import math
import os
import shutil
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SIM_CLI = next((str(p) for p in [os.environ.get("SIM_CLI"), *(ROOT / "target/release").glob("sim-cli*")]
                if p and Path(p).suffix in ("", ".exe") and Path(p).is_file()), None)
try:
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
    HAVE_OCP = True
except ImportError:
    HAVE_OCP = False


def glb_nodes(path):
    """Each body of a GLB: name, centre, the volume its triangles enclose; in the scene's axes (z up), m."""
    data = path.read_bytes()
    magic, version, total, length, kind = struct.unpack_from("<4sIII4s", data)
    assert (magic, version, total, kind) == (b"glTF", 2, len(data), b"JSON"), path
    gltf, blob = json.loads(data[20:20 + length]), data[28 + length:]

    def values(index, fmt):
        a = gltf["accessors"][index]
        at = gltf["bufferViews"][a["bufferView"]]["byteOffset"]
        return struct.unpack_from(f"<{a['count'] * (3 if a['type'] == 'VEC3' else 1)}{fmt}", blob, at)

    out = []
    for node in gltf["nodes"][:-1]:
        prim = gltf["meshes"][node["mesh"]]["primitives"][0]
        flat, corners = values(prim["attributes"]["POSITION"], "f"), values(prim["indices"], "I")
        points = [flat[i:i + 3] for i in range(0, len(flat), 3)]
        volume = 0.0
        for i in range(0, len(corners), 3):
            (a, b, c), (d, e, f), (g, h, k) = (points[j] for j in corners[i:i + 3])
            volume += (a * (e * k - f * h) - b * (d * k - f * g) + c * (d * h - e * g)) / 6
        out.append((node["name"], node["matrix"][12:15], volume))
    return out, gltf["nodes"][-1]


def step_solids(path):
    """Each part of a STEP assembly: name, centre of mass, volume (m), and whether OpenCascade finds it valid."""
    doc = TDocStd_Document(TCollection_ExtendedString("x"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    assert reader.ReadFile(str(path)) == IFSelect_RetDone and reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    free = TDF_LabelSequence()
    tool.GetFreeShapes(free)
    assert free.Length() == 1, "one assembly"
    parts = TDF_LabelSequence()
    XCAFDoc_ShapeTool.GetComponents_s(free.Value(1), parts)
    out = []
    for i in range(1, parts.Length() + 1):
        label, name = parts.Value(i), TDataStd_Name()
        assert label.FindAttribute(TDataStd_Name.GetID_s(), name)
        shape, props = XCAFDoc_ShapeTool.GetShape_s(label), GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props)
        c = props.CentreOfMass()
        out.append((name.Get().ToExtString(), [v / 1e3 for v in (c.X(), c.Y(), c.Z())], props.Mass() / 1e9,
                    BRepCheck_Analyzer(shape).IsValid()))
    return out


@unittest.skipUnless(HAVE_OCP and SIM_CLI, "needs cadquery-ocp and sim-cli")
class CadExport(unittest.TestCase):
    def test_step_and_glb_hold_the_same_bodies(self):
        folder = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, folder, True)
        # Of 32 sides: how much of its cylinder a prism fills.
        prism = 32 / (2 * math.pi) * math.sin(2 * math.pi / 32)
        for machine in ("single-axis", "t-gantry", "delta-d3", "scara-4"):
            step, glb = folder / f"{machine}.step", folder / f"{machine}.glb"
            for path in (step, glb):
                subprocess.run([SIM_CLI, "cad", machine, "--out", str(path)], check=True, capture_output=True)
            solids, (nodes, root) = step_solids(step), glb_nodes(glb)
            self.assertIn("not a manufacturing drawing", root["extras"]["note"])
            self.assertIn("not a manufacturing drawing", step.read_text(encoding="ascii"))
            self.assertEqual([s[0] for s in solids], [n[0] for n in nodes])
            self.assertGreater(len(solids), 3)
            for (name, at, volume, valid), (_, centre, mesh) in zip(solids, nodes):
                self.assertTrue(valid, f"{machine} {name}")
                for a, b in zip(at, centre):
                    self.assertAlmostEqual(a, b, delta=2e-6, msg=f"{machine} {name}")
                self.assertTrue(any(abs(mesh / volume / k - 1) < 1e-4 for k in (1.0, prism)), f"{machine} {name}")


if __name__ == "__main__":
    unittest.main()
