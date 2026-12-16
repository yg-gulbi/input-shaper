"""Independent STL checks for the three pendulum v2 parts. Units are mm."""
import hashlib
import logging
from math import sqrt
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
TOL = 0.03  # Geometry sampling tolerance, not a printer tolerance.
PARTS = {
    "rg2_handle": ((28, 22, 38), [(14.3, 2.2), (35.3, 8)], [0, 32]),
    "ball_38": ((38, 38, 18+sqrt(19**2-1.6**2)), [(2.3, 7), (18, 2.2)],
                [5, 18+sqrt(19**2-2.5**2)]),
    "goal_cup": ((56, 56, 29), [(5.3, 40), (21, 40), (28.8, 40)], [0, 3]),
}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read_stl(path):
    raw = path.read_bytes()
    logging.info("READ %s sha256=%s", path.name, hashlib.sha256(raw).hexdigest())
    count = int.from_bytes(raw[80:84], "little")
    require(len(raw) == 84 + 50 * count, "invalid binary STL length")
    records = np.frombuffer(raw, dtype=[("data", "<f4", (4, 3)), ("attr", "<u2")], offset=84)
    data = records["data"].astype(float)
    require(len(data) and np.isfinite(data).all(), "empty or nonfinite mesh")
    return data[:, 1:], data[:, 0]


def check_shell(mesh, normals):
    a, b, c = mesh.transpose(1, 0, 2)
    cross = np.cross(b - a, c - a)
    area2 = np.linalg.norm(cross, axis=1)
    require(area2.min() > 1e-12, "degenerate triangles")
    unit = cross / area2[:, None]
    require(np.allclose(unit, normals, atol=1e-3), "inconsistent STL facet normals")
    volume = (a * cross).sum() / 6
    require(volume > 0, f"nonpositive volume {volume}")

    # Match every directed edge to exactly one reversed edge using stored coordinates.
    _, ids = np.unique(mesh.reshape(-1, 3), axis=0, return_inverse=True)
    faces = ids.reshape(-1, 3).tolist()
    edges = {(v[j-1], v[j]): i for i, v in enumerate(faces) for j in range(3)}
    require(len(edges) == 3 * len(mesh), "repeated directed edge")
    missing = sum((b, a) not in edges for a, b in edges)
    require(not missing, f"{missing} unpaired edges")
    visited, stack = set(), [0]
    while stack:
        i = stack.pop()
        if i not in visited:
            visited.add(i)
            v = faces[i]
            stack.extend(edges[v[j], v[j-1]] for j in range(3))
    require(len(visited) == len(faces), "multiple shells")
    logging.info("faces=%d closed=1 shells=1 winding=OK normals=OK min_area=%.8g mm2 volume=%.3f mm3",
                 len(mesh), area2.min()/2, volume)


def hits(mesh, origin, direction):
    """Signed distances to triangle intersections along a unit vector."""
    a, b, c = mesh.transpose(1, 0, 2)
    e, f, p = b-a, c-a, origin-a
    def dot(x, y):
        return (x*y).sum(axis=1)
    h = np.cross(direction, f)
    det = dot(e, h)
    live = np.abs(det) > 1e-12
    det[~live] = 1
    q = np.cross(p, e)
    u, v = dot(p, h)/det, dot(q, direction)/det
    inside = live & (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9)
    return np.unique(np.round((dot(f, q)/det)[inside], 6))


def check_part(name, size, sections, levels):
    mesh, normals = read_stl(ROOT / "print" / (name + ".stl"))
    check_shell(mesh, normals)
    lo, hi = mesh.min(axis=(0, 1)), mesh.max(axis=(0, 1))
    logging.info("bounds_mm=%s .. %s dimensions_mm=%s", lo, hi, hi-lo)
    np.testing.assert_allclose(hi-lo, size, atol=TOL)
    np.testing.assert_allclose(lo, [-size[0]/2, -size[1]/2, 0], atol=TOL)
    fit_radii = {}
    for z, expected in sections:
        radii, outer = [], []
        for angle in np.arange(8)*np.pi/8 + 0.017:
            x = hits(mesh, [0, 0, z], [np.cos(angle), np.sin(angle), 0])
            for s in (1, -1):
                side = s*x[s*x > 0]
                require(len(side) >= 2 and not len(side) % 2, f"invalid bore at z={z}: {x}")
                radii.append(side.min())
                outer.append(side.max())
        logging.info("z=%.2f bore 2r=%.4f..%.4f mm", z, 2*min(radii), 2*max(radii))
        np.testing.assert_allclose(2*np.array(radii), expected, atol=TOL)
        if name == "goal_cup":
            fit_radii[z] = np.array(radii)
            if z < 28:  # Outer rim is rounded above z=28.
                np.testing.assert_allclose(2*np.array(outer), 46, atol=TOL)
        elif name == "ball_38" and z == 18:
            fit_radii[z] = np.array(outer)
            np.testing.assert_allclose(2*fit_radii[z], 38, atol=TOL)
    axis = hits(mesh, [0, 0, 0], [0, 0, 1])
    shoulder = hits(mesh, [2.4, 0.7, 0], [0, 0, 1])  # radius 2.5 mm
    logging.info("axial hits_mm=%s shoulder/floor hits_mm=%s", axis, shoulder)
    np.testing.assert_allclose(axis, [0, 3] if name == "goal_cup" else [], atol=TOL)
    np.testing.assert_allclose(shoulder, levels, atol=TOL)
    return fit_radii


if __name__ == "__main__":
    (ROOT / "logs").mkdir(exist_ok=True)
    logging.basicConfig(filename=ROOT / "logs/mesh_check.log", level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    logging.info("START v2 python=%s tolerance_mm=%s sections=16 rays specs=%s", sys.executable, TOL, PARTS)
    failed, fit = [], {}
    try:
        import numpy as np
        logging.info("numpy=%s", np.__version__)
        for part, spec in PARTS.items():
            try:
                fit[part] = check_part(part, *spec)
                logging.info("PASS %s", part)
            except Exception:
                failed.append(part)
                logging.exception("FAIL %s", part)
        require(not failed, f"failed parts: {failed}")
        # Check sampled radial gaps at the ball equator for two centered static poses.
        for z in (21, 28.8):
            gap = fit["goal_cup"][z] - fit["ball_38"][18]
            logging.info("centered static equator z=%g radial_gap_mm=%.5f..%.5f", z, gap.min(), gap.max())
            np.testing.assert_allclose(gap, 1, atol=TOL)
    except BaseException:
        logging.exception("END status=FAIL")
        raise
    logging.info("END status=PASS")
