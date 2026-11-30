#!/usr/bin/env python3
"""Regenerate the navigation model from the bundled or a replacement CAD export."""
import argparse
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1] / "assets"
KEEP_TYPES = {"mesh", "cylinder", "box"}


def generate(source, output=ROOT):
    source = source.resolve()
    if source.is_dir():
        source /= "passage.xml"
    doc = ET.parse(source).getroot()
    meshes = {el.get("name"): el for el in doc.find("asset")}
    assets = ET.Element("mujocoinclude")
    bodies = ET.Element("mujocoinclude")
    asset = ET.SubElement(assets, "asset")
    robot = ET.SubElement(bodies, "body", name="guibu", mocap="true", pos="0 0 .5")

    def walk(old, new):
        for el in old:
            attrib = el.attrib.copy()
            name = attrib.get("name")
            if el.tag == "body":
                child = ET.SubElement(new, "body", attrib)
                if name == "large_yaw":
                    ET.SubElement(child, "joint", name=name, axis="0 0 1", limited="false",
                                  damping=".10", armature=".026")
                    ET.SubElement(child, "inertial", pos="0 0 .045", mass="1.4",
                                  diaginertia=".014 .014 .021")
                if name == "roll_carrier":
                    ET.SubElement(child, "joint", name="fold_roll", axis="1 0 0", range="0 92",
                                  damping=".12", armature=".012")
                    ET.SubElement(child, "inertial", pos="0 0 .10", mass=".48",
                                  diaginertia=".008 .008 .003")
                if name == "small_yaw":
                    ET.SubElement(child, "joint", name="small_yaw", axis="0 0 1", range="-75 75",
                                  damping=".07", armature=".006")
                    ET.SubElement(child, "inertial", pos="0 0 .015", mass=".24",
                                  diaginertia=".001 .001 .001")
                walk(el, child)
            elif el.tag == "geom":
                typ = attrib.get("type", "cylinder" if attrib.get("class") == "wheel" else "box")
                if typ not in KEEP_TYPES or attrib.get("rgba", "").split()[-1:] == ["0"]:
                    continue
                if attrib.get("class") == "wheel":
                    attrib.setdefault("euler", "90 0 0")
                    attrib.setdefault("rgba", ".12 .15 .18 1")
                attrib.pop("class", None)
                attrib.update(type=typ, mass="0", contype="0", conaffinity="0", group="2")
                if typ == "mesh":
                    key = attrib["mesh"]
                    mesh = meshes[key]
                    filepath = Path(mesh.get("file"))
                    dest = output / "guibu_meshes" / filepath.name
                    if asset.find(f"mesh[@name='{key}']") is None:
                        origin = source.parent / filepath
                        if not origin.is_file():
                            raise FileNotFoundError(f"Missing CAD mesh: {origin}")
                        if origin.resolve() != dest.resolve():
                            shutil.copyfile(origin, dest)
                        attrs = mesh.attrib | {"file": f"guibu_meshes/{dest.name}",
                                               "inertia": "shell", "maxhullvert": "24"}
                        ET.SubElement(asset, "mesh", attrs)
                ET.SubElement(new, "geom", attrib)

    (output / "guibu_meshes").mkdir(parents=True, exist_ok=True)
    walk(doc.find("./worldbody/body[@name='vehicle']"), robot)
    platform = robot.find("./body[@name='large_yaw']")
    for old in doc.findall(".//site"):
        if old.get("name") in ("mid360_left", "mid360_right"):
            platform.append(old)
    ET.SubElement(robot, "site", name="imu", pos=".00489506146 .171710151 .1823674096",
                  size=".004", rgba="0 0 0 0")
    for name, data in (("guibu_assets.xml", assets), ("guibu_body.xml", bodies)):
        ET.indent(data)
        (output / name).write_text(ET.tostring(data, encoding="unicode") + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("cad_export", default=ROOT / "guibu_source.xml", nargs="?", type=Path,
                   help="MJCF file or directory containing passage.xml (default: bundled export)")
    p.add_argument("--output", default=ROOT, type=Path, help="asset directory to write")
    args = p.parse_args()
    generate(args.cad_export, args.output)
