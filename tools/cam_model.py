"""Camera <-> arm model from the robot-hand calibration (tools/cam_calib.py --v5 --red --all, 2026-10-26): wide-angle
OV2640 on the 30 deg wedge (looks 60 deg up), a red label on the underside of the hand lit from below, fairy lights off.
Upright 480 x 640 frames (VGA), correct (unmirrored) orientation: see cam_snap.cam_setup(). Wrist 1580, twist 1500.
Units: p = (pan - 1500) / 100, s = (shoulder - 1900) / 100, e = (elbow - 1450) / 100.
    x, y = sum of A[n] * p^i s^j e^k over TERMS[n] = (i, j, k): a full cubic, at most linear in e (tools/cam_fit.py)
One run of 268 poses: pan 1100..1900, shoulder 1600..2100 at elbow 1450, plus elbow 1600 at shoulder 1800/1950/2100.
225 of 261 points kept (the rest: label cut off at the picture edge); leave-one-out rms 5.4 px across, 3.1 px down, worst 19
Higher pan -> hand further LEFT; higher shoulder/elbow -> lower.
REACH: the measured pan range per shoulder (elbow 1450): the model is only trusted inside it (the high-shoulder rows
lose the label at the sides). Points: calibration/calib_points.json.
REFIT 2026-12-25 for a second build of the arm (denser prints, shoulder horn one tooth further forward, so straight up
is shoulder 1305 and every shoulder number is 160 lower than above): tools/cam_calib.py --v5 --red --all
--shoulder-offset -160 --lock-on-hand --bright --down-only, dim room with one lamp on the hand, the point is the
bottom edge of the bright hand. Shoulder 1440..1940 at elbow 1450 only (no elbow layer: its terms are 0).
Extended the same day to shoulder 2140 (deeper leans, room lights on, the point is the pink label's centre shifted onto
the bottom-edge points by the offset measured on the rows both passes cover); the deepest rows are narrower in pan.
294 of 305 points kept; leave-one-out rms 5.8 px across, 8.4 px down, worst 40"""
import sys

TERMS = [(0, 0, 0), (0, 0, 1), (0, 1, 0), (0, 1, 1), (0, 2, 0), (0, 2, 1), (0, 3, 0), (1, 0, 0), (1, 0, 1), (1, 1, 0), (1, 1, 1), (1, 2, 0), (2, 0, 0), (2, 0, 1), (2, 1, 0), (3, 0, 0)]
AX = (184.31633, 0.0, -3.54353, -0.0, 0.13268, 0.0, -0.04185, -31.65891, -0.0, -6.354, 0.0, 0.08517, -0.58401, 0.0, -0.04919, -0.02968)
AY = (343.72803, 0.0, 42.65936, -0.0, 1.89398, 0.0, 0.49706, -4.01713, -0.0, 2.8597, 0.0, 0.72426, -1.4565, 0.0, -0.3008, 0.22835)
REACH = {1440: (1100, 1900), 1490: (1100, 1900), 1540: (1100, 1900), 1590: (1100, 1900), 1640: (1100, 1900), 1690: (1100, 1900), 1740: (1100, 1900), 1790: (1100, 1900), 1840: (1100, 1900), 1890: (1100, 1900), 1940: (1150, 1725), 1990: (1150, 1700), 2040: (1150, 1700), 2090: (1250, 1650), 2140: (1150, 1650)}
LIMITS = {"pan": (1100, 1900), "shoulder": (1440, 2140), "elbow": (1450, 1600)}


def pixel(pan, shoulder, elbow=1450):
    p, s, e = (pan - 1500) / 100, (shoulder - 1900) / 100, (elbow - 1450) / 100
    t = [p ** i * s ** j * e ** k for i, j, k in TERMS]
    return sum(a * v for a, v in zip(AX, t)), sum(a * v for a, v in zip(AY, t))


def pan_range(shoulder):
    """The measured pan range at this shoulder (interpolated between rows), or None outside the shoulder range."""
    ss = sorted(REACH)
    if not ss[0] <= shoulder <= ss[-1]:
        return None
    for a, b in zip(ss, ss[1:]):
        if a <= shoulder <= b:
            f = (shoulder - a) / (b - a)
            return (REACH[a][0] + f * (REACH[b][0] - REACH[a][0]), REACH[a][1] + f * (REACH[b][1] - REACH[a][1]))
    return REACH[ss[-1]]


def in_reach(pan, shoulder):
    r = pan_range(shoulder)
    return r is not None and r[0] <= pan <= r[1]


def reach_edge(step=25):
    """(pan, shoulder) points around the edge of the measured area, for drawing it."""
    ss = sorted(REACH)
    return [(REACH[ss[0]][0] + k * step, ss[0]) for k in range(int((REACH[ss[0]][1] - REACH[ss[0]][0]) / step) + 1)] + \
        [(REACH[s][1], s) for s in ss] + [(REACH[s][0], s) for s in reversed(ss)]


def pose_for(x, y, elbow=1450):
    """(pan, shoulder, elbow) that puts the hand at picture pixel (x, y), elbow fixed (Newton on the model).
    None when that needs a pose outside the measured area (REACH)."""
    pan, sh = 1500.0, 1790.0
    for _ in range(20):
        x0, y0 = pixel(pan, sh, elbow)
        dx = [(pixel(pan + 1, sh, elbow)[i] - (x0, y0)[i]) for i in (0, 1)]
        ds = [(pixel(pan, sh + 1, elbow)[i] - (x0, y0)[i]) for i in (0, 1)]
        det = dx[0] * ds[1] - ds[0] * dx[1]
        if abs(det) < 1e-9:
            return None
        rx, ry = x - x0, y - y0
        pan += (rx * ds[1] - ry * ds[0]) / det
        sh += (dx[0] * ry - dx[1] * rx) / det
        if abs(rx) < 0.2 and abs(ry) < 0.2:
            break
    pan, sh = round(pan), round(sh)
    if not in_reach(pan, sh):
        return None
    return pan, sh, elbow


if __name__ == "__main__":
    print(pose_for(float(sys.argv[1]), float(sys.argv[2])))
