"""Draw every printed part from the print plates into one labelled sheet, to find parts by sight.
    .venv/bin/python tools/render_parts.py [out.png]      ->  docs/media/printed_parts.png
Each part is shown as it lies on the print bed, with its size in mm. Needs only numpy and opencv."""
import sys, zipfile, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np, cv2

ROOT = Path(__file__).resolve().parent.parent
NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
CELL = 420                               # one part's picture, px
COLOUR = np.array([235, 170, 90])        # BGR
LIGHT = np.array([-0.35, 0.55, 0.75])    # towards the lamp, in view space

# (plate under print/, object name in the plate, label)
PARTS = [
    ("stage1/plate2_base.3mf", "base", "Stage 1: base"),
    ("stage1/plate3_lid_and_pointer.3mf", "bay_lid", "Stage 1: bay lid"),
    ("stage1/plate3_lid_and_pointer.3mf", "pan_pointer", "Stage 1: pan pointer"),
    ("stage2/plate1_shoulder_and_spacers.3mf", "shoulder", "Stage 2: shoulder"),
    ("stage2/plate2_upper_arm.3mf", "upper_arm", "Stage 2: upper arm"),
    ("stage2/plate1_shoulder_and_spacers.3mf", "pivot_spacer_1", "Pivot spacer (several)"),
    ("stage3/plate2_forearm.3mf", "forearm", "Stage 3: forearm"),
    ("stage4/plate1_hand_and_twist.3mf", "twist_bracket", "Stage 4: twist bracket"),
    ("stage4/plate1_hand_and_twist.3mf", "hand_mount", "Stage 4: hand mount"),
    ("stage4/plate1_hand_and_twist.3mf", "hand", "Stage 4: hand"),
]


def load(plate):
    """A .3mf is a zip holding one XML model: {object name: (vertices N x 3, triangles M x 3)}."""
    root = ET.fromstring(zipfile.ZipFile(plate).read("3D/3dmodel.model"))
    meshes = {}
    for obj in root.iterfind(".//m:object", NS):
        mesh = obj.find("m:mesh", NS)
        if mesh is None:
            continue
        v = np.array([[float(p.get(k)) for k in "xyz"] for p in mesh.iterfind("m:vertices/m:vertex", NS)])
        t = np.array([[int(p.get(k)) for k in ("v1", "v2", "v3")] for p in mesh.iterfind("m:triangles/m:triangle", NS)])
        meshes[obj.get("name")] = (v, t)
    return meshes


def render(v, t, az=35, el=28):
    """Flat-shaded picture of a mesh: turn it, drop back-facing triangles, paint the rest far to near."""
    v = v - (v.max(0) + v.min(0)) / 2
    a, e = np.radians(az), np.radians(el)
    turn = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    tilt = np.array([[1, 0, 0], [0, np.sin(e), np.cos(e)], [0, -np.cos(e), np.sin(e)]])
    p = v @ turn.T @ tilt.T              # x right, y up, z towards the viewer
    scale = (CELL - 50) / max(np.ptp(p[:, 0]), np.ptp(p[:, 1]))
    xy = np.stack([CELL / 2 + p[:, 0] * scale, CELL / 2 - p[:, 1] * scale], 1)
    tri = p[t]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    length = np.linalg.norm(normal, axis=1)
    real = length > 1e-9                 # skip zero-area triangles
    normal[real] /= length[real, None]
    shade = 0.35 + 0.65 * np.clip(normal @ (LIGHT / np.linalg.norm(LIGHT)), 0, 1)
    img = np.full((CELL, CELL, 3), 255, np.uint8)
    for i in np.argsort(tri[:, :, 2].mean(1)):
        if real[i] and normal[i, 2] > 0:
            pts = np.round(xy[t[i]] * 8).astype(np.int32)
            cv2.fillConvexPoly(img, pts, tuple(int(c) for c in COLOUR * shade[i]), cv2.LINE_AA, shift=3)
    return img


def sheet(columns=5):
    cells = []
    for plate, name, label in PARTS:
        v, t = load(ROOT / "print" / plate)[name]
        size = v.max(0) - v.min(0)
        img = render(v, t)
        cv2.putText(img, label, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (30, 30, 30), 2, cv2.LINE_AA)
        cv2.putText(img, f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm", (12, CELL - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (CELL - 1, CELL - 1), (200, 200, 200), 1)
        cells.append(img)
    return np.vstack([np.hstack(cells[i:i + columns]) for i in range(0, len(cells), columns)])


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "docs" / "media" / "printed_parts.png"
    cv2.imwrite(str(out), sheet())
    print(out)
