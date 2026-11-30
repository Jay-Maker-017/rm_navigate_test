"""Shared MuJoCo scene and optional asymmetric fixtures for the recovery demo."""
import hashlib
from pathlib import Path
import tempfile

import mujoco
import numpy as np

from .common import ASSETS, ROOT
from .obstacle_robots import add_models

# (center, half size); all fixtures sit above the driving envelope.
MARKERS = (
    ((-11.2, -6.70, 1.33), (.96, .07, .34)),
    ((-10.2,  5.73, 1.52), (.08, 1.02, .42)),
    (( -2.1,  7.43, 1.39), (.81, .07, .28)),
    ((  5.8,  7.40, 1.77), (1.12, .07, .37)),
    (( 11.7,  5.20, 1.37), (.08, .87, .31)),
    (( 12.7, -4.30, 1.63), (.07, 1.11, .42)),
    ((  6.2, -7.45, 1.68), (.68, .07, .38)),
    ((  0.9, -7.48, 1.29), (1.17, .08, .26)),
    (( -4.0, -3.50, 1.44), (.07, 1.06, .34)),
    ((  3.2,  2.60, 1.63), (1.21, .08, .47)),
)


def model_for_scene(markers=False, obstacles=False):
    path = ASSETS / "nav_scene.xml"
    if not markers and not obstacles:
        return mujoco.MjModel.from_xml_path(str(path))
    spec = mujoco.MjSpec.from_file(str(path))
    for i, (center, half) in enumerate(MARKERS if markers else ()):
        spec.worldbody.add_geom(name=f"recovery_marker_{i}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                pos=center, size=half, rgba=[.93, .52, .17, 1.],
                                group=0, contype=0, conaffinity=0)
    if obstacles:
        add_models(spec)
    return spec.compile()


def marker_points():
    for center, half in MARKERS:
        axes = [np.linspace(-h, h, max(2, int(np.ceil(2*h/.04))+1)) for h in half]
        for axis, extent in enumerate(half):
            face = np.meshgrid(*[v if j != axis else [-extent, extent]
                                 for j, v in enumerate(axes)], indexing="ij")
            yield np.stack(face, axis=-1).reshape(-1, 3) + center


def prior_for_scene(markers=False):
    base = ASSETS / "prior.pcd"
    if not markers:
        return base
    raw = base.read_bytes().split(b"DATA binary\n", 1)[1]
    extra = np.ascontiguousarray(np.vstack(list(marker_points())), dtype="<f4").tobytes()
    digest = hashlib.sha256(raw+extra).hexdigest()[:12]
    cache = ROOT / "artifacts" / "runs"
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / f"recovery_prior_{digest}.pcd"
    if not path.exists():
        count = (len(raw)+len(extra))//12
        with tempfile.NamedTemporaryFile(dir=cache, delete=False) as out:
            out.write(f"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                      f"COUNT 1 1 1\nWIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                      f"POINTS {count}\nDATA binary\n".encode("ascii"))
            out.write(raw)
            out.write(extra)
        Path(out.name).replace(path)
    return path
