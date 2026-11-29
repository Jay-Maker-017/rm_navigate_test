#!/usr/bin/env python3
"""Copy the existing WSL CAD export into a project-local MuJoCo include."""
import argparse
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1] / "assets"
KEEP_TYPES = {"mesh", "cylinder", "box"}


def generate(source):
    doc = ET.parse(source / "passage.xml").getroot()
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
                    dest = ROOT / "guibu_meshes" / filepath.name
                    if asset.find(f"mesh[@name='{key}']") is None:
                        shutil.copyfile(source / filepath, dest)
                        attrs = mesh.attrib | {"file": f"guibu_meshes/{dest.name}",
                                               "inertia": "shell", "maxhullvert": "24"}
                        ET.SubElement(asset, "mesh", attrs)
                ET.SubElement(new, "geom", attrib)

    (ROOT / "guibu_meshes").mkdir(exist_ok=True)
    walk(doc.find("./worldbody/body[@name='vehicle']"), robot)
    platform = robot.find("./body[@name='large_yaw']")
    for old in doc.findall(".//site"):
        if old.get("name") in ("mid360_left", "mid360_right"):
            platform.append(old)
    ET.SubElement(robot, "site", name="imu", pos=".00489506146 .171710151 .1823674096",
                  size=".004", rgba="0 0 0 0")
    for name, data in (("guibu_assets.xml", assets), ("guibu_body.xml", bodies)):
        ET.indent(data)
        ET.ElementTree(data).write(ROOT / name, encoding="unicode")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("cad_export", default=Path.home() / "robot_passage_sim", nargs="?", type=Path)
    generate(p.parse_args().cad_export)
