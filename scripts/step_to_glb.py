#!/usr/bin/env python3
"""Tessellate the RMUC2027 STEP assembly into a metre-scale, Y-up GLB."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.Message import Message_ProgressRange
from OCP.RWGltf import RWGltf_CafWriter
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TColStd import TColStd_IndexedDataMapOfStringString
from OCP.TDF import TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool


def export_raw(source, output, deflection):
    reader = STEPCAFControl_Reader()
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    print(f"Reading {source.name}...", flush=True)
    if reader.ReadFile(str(source)) != IFSelect_RetDone:
        raise RuntimeError("Open CASCADE could not read the STEP assembly")
    print("Transferring STEP entities into the CAD document...", flush=True)
    if not reader.Transfer(doc):
        raise RuntimeError("Open CASCADE could not transfer the STEP assembly")
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    if not roots.Length():
        raise RuntimeError("STEP assembly contains no root shapes")
    for i in range(1, roots.Length() + 1):
        print(f"Tessellating root {i}/{roots.Length()}...", flush=True)
        shape = XCAFDoc_ShapeTool.GetShape_s(roots.Value(i))
        BRepMesh_IncrementalMesh(shape, deflection, False, 0.5, True)
    print(f"Writing {output}...", flush=True)
    writer = RWGltf_CafWriter(TCollection_AsciiString(str(output)), True)
    writer.SetMergeFaces(True)
    if not writer.Perform(doc, TColStd_IndexedDataMapOfStringString(), Message_ProgressRange()):
        raise RuntimeError("Open CASCADE could not write the GLB")


def normalize_export(raw, output):
    scene = trimesh.load_scene(raw, process=False)
    if scene.extents[1] > scene.extents[2]:
        z_up_to_y_up = np.eye(4)
        z_up_to_y_up[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
        scene.apply_transform(z_up_to_y_up)
    if not np.allclose(scene.extents[[0, 2]], [28., 16.], rtol=.04):
        raise ValueError(f"Unexpected RM27 GLB extent: {scene.extents}")
    mid = scene.bounds.mean(axis=0)
    scene.apply_translation([-mid[0], -.18 - scene.bounds[0, 1], -mid[2]])
    scene.export(output)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("source", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--deflection-mm", type=float, default=4.)
    a = p.parse_args()
    a.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix="rm27-step-", dir=a.output.parent) as tmp:
        raw = Path(tmp) / "raw.glb"
        export_raw(a.source, raw, a.deflection_mm)
        normalize_export(raw, a.output)
