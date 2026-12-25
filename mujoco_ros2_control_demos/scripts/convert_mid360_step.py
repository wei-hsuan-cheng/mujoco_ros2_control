#!/usr/bin/env python3
"""Tessellate Livox's Mid-360 CAD into the visual meshes in meshes/mid360/.

usage: convert_mid360_step.py <mid-360-asm.stp> [out_dir]

The STEP is Livox's "Mid-360 3D Model" (mid-360-asm.stp, 2023-01-10) from https://www.livoxtech.com/mid-360/downloads.
It needs OCP (pip install cadquery); the meshes are committed, so only a new CAD release needs this script.

The CAD is in millimetres, y up, the M12 connector toward +x, the bottom mounting face at its lowest y. The meshes are
in the point cloud frame O-XYZ of the Livox Mid-360 User Manual (v1.2, "Coordinates" and "Dimensions"): the origin O
47 mm above the bottom face on the dome's axis, z up through the dome, +x away from the connector. Binary STL, metres,
one file per finish: housing (the finned body, its bottom plate and the four small inserts), ring (the band under the
dome), window (the optical dome) and connector (the M12 receptacle).
"""
import pathlib
import struct
import sys

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorSurf, XCAFDoc_ColorTool, XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

ORIGIN_ABOVE_BOTTOM = 47.0   # [mm], the manual's dimension drawing
LINEAR_DEFLECTION = 0.5     # [mm]: fins and knurls stay crisp at the size the sensor is seen
ANGULAR_DEFLECTION = 0.8    # [rad]
WINDOW_COLOR = (0.006, 0.0, 0.31)   # the CAD's color of the optical dome


def part_of(name, rgb):
    """The mesh a face goes to, by CAD part (MID-360_4_<n>; the finned body is the unnamed top compound)."""
    if name == "MID-360_4_3":
        return "connector"
    if name == "MID-360_4_1":
        return "window" if rgb == WINDOW_COLOR else "ring"
    return "housing"


def main():
    step = sys.argv[1]
    out_dir = pathlib.Path(sys.argv[2] if len(sys.argv) > 2 else pathlib.Path(__file__).parents[1] / "meshes/mid360")
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    if reader.ReadFile(step) != IFSelect_RetDone or not reader.Transfer(doc):
        sys.exit(f"cannot read {step}")
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def color_of(item):
        c = Quantity_Color()
        found = (XCAFDoc_ColorTool.GetColor_s(item, XCAFDoc_ColorSurf, c) if isinstance(item, TDF_Label)
                 else colors.GetColor(item, XCAFDoc_ColorSurf, c))
        return (round(c.Red(), 3), round(c.Green(), 3), round(c.Blue(), 3)) if found else None

    def name_of(label):
        attr = TDataStd_Name()
        return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else ""

    groups = {}

    def mesh_part(label, loc):
        shape = XCAFDoc_ShapeTool.GetShape_s(label)
        name = name_of(label)
        BRepMesh_IncrementalMesh(shape, LINEAR_DEFLECTION, False, ANGULAR_DEFLECTION, True)
        trsf = loc.Transformation()
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        while exp.More():
            face = TopoDS.Face_s(exp.Current())
            floc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, floc)
            if tri is not None:
                ftrsf = floc.Transformation()
                nodes = (tri.Node(i).Transformed(ftrsf).Transformed(trsf) for i in range(1, tri.NbNodes() + 1))
                pts = np.array([(p.X(), p.Y(), p.Z()) for p in nodes])
                idx = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
                if face.Orientation() == TopAbs_REVERSED:
                    idx = idx[:, [0, 2, 1]]
                groups.setdefault(part_of(name, color_of(face) or color_of(label)), []).append(pts[idx])
            exp.Next()

    def walk(label, loc):
        if XCAFDoc_ShapeTool.IsAssembly_s(label):
            comps = TDF_LabelSequence()
            XCAFDoc_ShapeTool.GetComponents_s(label, comps, False)
            for i in range(1, comps.Length() + 1):
                ref = TDF_Label()
                XCAFDoc_ShapeTool.GetReferredShape_s(comps.Value(i), ref)
                walk(ref, loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(comps.Value(i))))
        else:
            mesh_part(label, loc)

    free = TDF_LabelSequence()
    shapes.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())

    tris = {k: np.concatenate(v) for k, v in groups.items()}
    bottom = min(t[..., 1].min() for t in tris.values())
    out_dir.mkdir(parents=True, exist_ok=True)
    for name, t in sorted(tris.items()):
        # CAD (x, y, z) -> Livox (-x, z, y - origin height): a proper rotation, so the winding is kept.
        t = np.stack([-t[..., 0], t[..., 2], t[..., 1] - (bottom + ORIGIN_ABOVE_BOTTOM)], axis=-1) / 1000.0
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        with open(out_dir / f"{name}.stl", "wb") as f:
            f.write(f"Livox Mid-360 {name}, from mid-360-asm.stp".encode().ljust(80, b" "))
            f.write(struct.pack("<I", len(t)))
            for normal, tri in zip(n.astype("<f4"), t.astype("<f4")):
                f.write(normal.tobytes() + tri.tobytes() + b"\0\0")
        lo, hi = t.reshape(-1, 3).min(0) * 1000, t.reshape(-1, 3).max(0) * 1000
        print(f"{name}: {len(t)} triangles, x {lo[0]:.1f}..{hi[0]:.1f} y {lo[1]:.1f}..{hi[1]:.1f} "
              f"z {lo[2]:.1f}..{hi[2]:.1f} mm")


if __name__ == "__main__":
    main()
