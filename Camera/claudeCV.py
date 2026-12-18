# """Colour + shape detection of an orange cube (Testudo) and a white ring.

# Headless-friendly (works over SSH): reads saved images, writes annotated
# copies and the raw masks to an output folder so you can inspect them.
# This script only READS images; it does no capturing, so it never crops
# or zooms anything.

# Usage:
#   python detect.py images/                 # process every image in a folder
#   python detect.py images/img_001.jpg      # process one image
#   python detect.py img.jpg --probe 320 240 # print HSV around a pixel (for tuning)
#   python detect.py images/ --no-balance    # skip the white-balance step
#   python detect.py images/ --debug         # print why each candidate was rejected
# """
# import argparse
# import glob
# import os

# import cv2
# import numpy as np

# # ---- Tunable thresholds (OpenCV HSV: H 0-179, S 0-255, V 0-255) ----------
# ORANGE_LO = np.array([5, 140, 110])   # raised saturation floor vs. v1
# ORANGE_HI = np.array([20, 255, 255])
# WHITE_LO = np.array([0, 0, 190])      # white = low saturation, high brightness
# WHITE_HI = np.array([179, 60, 255])
# MIN_AREA = 400                        # ignore blobs smaller than this (pixels)

# # Cube shape filters (reject orange-ish junk that isn't a solid compact block)
# CUBE_MIN_SOLIDITY = 0.85    # blob area / convex hull area
# CUBE_MIN_FILL = 0.55        # blob area / bounding box area
# CUBE_ASPECT = (0.4, 2.5)    # bounding box w/h range

# # Ring (arc) filters
# RING_MAX_RADIUS_FRAC = 1.0  # fitted radius must be < this * image width
# RING_MAX_RADIAL_STD = 0.15  # spread of point distances from fitted centre / radius
# RING_MIN_ARC_DEG = 60       # blob must wrap at least this far around the centre


# def gray_world(img):
#     """Crude white balance: scale channels so their means match.
#     Helps a bit with the blue/green cast you get underwater."""
#     b, g, r = cv2.split(img.astype(np.float32))
#     m = (b.mean() + g.mean() + r.mean()) / 3
#     out = cv2.merge([b * m / b.mean(), g * m / g.mean(), r * m / r.mean()])
#     return np.clip(out, 0, 255).astype(np.uint8)


# def clean(mask, k_size=5):
#     """Remove speckle (open), then fill small gaps (close)."""
#     k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_size, k_size))
#     mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
#     return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)


# def find_orange_cube(hsv, debug=False):
#     mask = clean(cv2.inRange(hsv, ORANGE_LO, ORANGE_HI), k_size=7)
#     cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

#     best, best_area = None, 0
#     for c in cnts:
#         area = cv2.contourArea(c)
#         if area < MIN_AREA:
#             continue
#         x, y, w, h = cv2.boundingRect(c)
#         hull_area = cv2.contourArea(cv2.convexHull(c))
#         solidity = area / (hull_area + 1e-6)
#         fill = area / (w * h + 1e-6)
#         aspect = w / (h + 1e-6)

#         reason = None
#         if solidity < CUBE_MIN_SOLIDITY:
#             reason = f"solidity {solidity:.2f}"
#         elif fill < CUBE_MIN_FILL:
#             reason = f"fill {fill:.2f}"
#         elif not (CUBE_ASPECT[0] <= aspect <= CUBE_ASPECT[1]):
#             reason = f"aspect {aspect:.2f}"
#         if reason:
#             if debug:
#                 print(f"   orange blob at {(x, y, w, h)} rejected: {reason}")
#             continue
#         if area > best_area:
#             best, best_area = (x, y, w, h), area
#     return best, mask


# def fit_circle(pts):
#     """Least-squares circle fit (works on partial arcs). Returns cx, cy, r."""
#     x, y = pts[:, 0].astype(np.float64), pts[:, 1].astype(np.float64)
#     A = np.column_stack([x, y, np.ones_like(x)])
#     b = -(x ** 2 + y ** 2)
#     (D, E, F), *_ = np.linalg.lstsq(A, b, rcond=None)
#     cx, cy = -D / 2, -E / 2
#     r2 = cx ** 2 + cy ** 2 - F
#     if r2 <= 0:
#         return None
#     return cx, cy, float(np.sqrt(r2))


# def arc_coverage_deg(pts, cx, cy):
#     """How many degrees around the centre the points span (largest gap removed)."""
#     ang = np.sort(np.degrees(np.arctan2(pts[:, 1] - cy, pts[:, 0] - cx)) % 360)
#     gaps = np.diff(np.concatenate([ang, [ang[0] + 360]]))
#     return 360 - gaps.max()


# def find_white_ring(hsv, img_w, debug=False):
#     """The ring is usually only partly visible, so instead of looking for a
#     closed hole we fit a circle to each white blob and ask: do its points sit
#     on a circle, and do they wrap far enough around to be an arc (not a line)?"""
#     mask = clean(cv2.inRange(hsv, WHITE_LO, WHITE_HI))
#     cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

#     best, best_score = None, 0
#     for c in cnts:
#         area = cv2.contourArea(c)
#         if len(c) < 30 or cv2.arcLength(c, True) < 60:
#             continue
#         pts = c.reshape(-1, 2)
#         fit = fit_circle(pts)
#         if fit is None:
#             continue
#         cx, cy, r = fit
#         x, y, w, h = cv2.boundingRect(c)

#         if r > RING_MAX_RADIUS_FRAC * img_w or r < 10:
#             if debug:
#                 print(f"   white blob at {(x, y, w, h)} rejected: radius {r:.0f}")
#             continue
#         d = np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)
#         radial_std = d.std() / r
#         arc = arc_coverage_deg(pts, cx, cy)
#         if radial_std > RING_MAX_RADIAL_STD or arc < RING_MIN_ARC_DEG:
#             if debug:
#                 print(f"   white blob at {(x, y, w, h)} rejected: "
#                       f"radial_std {radial_std:.2f}, arc {arc:.0f} deg")
#             continue
#         score = arc * (1 - radial_std)  # prefer long, clean arcs
#         if score > best_score:
#             best, best_score = (cx, cy, r, arc), score
#     return best, mask


# def process(path, out_dir, balance, debug):
#     img = cv2.imread(path)
#     if img is None:
#         print(f"could not read {path}")
#         return
#     work = gray_world(img) if balance else img
#     hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)

#     name = os.path.splitext(os.path.basename(path))[0]
#     if debug:
#         print(name)
#     cube, cube_mask = find_orange_cube(hsv, debug)
#     ring, ring_mask = find_white_ring(hsv, img.shape[1], debug)

#     annotated = img.copy()
#     if cube:
#         x, y, w, h = cube
#         cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 140, 255), 2)
#         cv2.putText(annotated, "cube", (x, max(15, y - 6)),
#                     cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 140, 255), 2)
#     if ring:
#         cx, cy, r, arc = ring
#         cv2.circle(annotated, (int(cx), int(cy)), int(r), (255, 255, 0), 2)
#         cv2.putText(annotated, f"ring ({arc:.0f} deg seen)",
#                     (int(cx - r), int(max(15, cy - r - 6))),
#                     cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)

#     cv2.imwrite(os.path.join(out_dir, f"{name}_annotated.jpg"), annotated)
#     cv2.imwrite(os.path.join(out_dir, f"{name}_mask_orange.png"), cube_mask)
#     cv2.imwrite(os.path.join(out_dir, f"{name}_mask_white.png"), ring_mask)

#     ring_txt = None if ring is None else \
#         f"(cx={ring[0]:.0f}, cy={ring[1]:.0f}, r={ring[2]:.0f}, arc={ring[3]:.0f}deg)"
#     print(f"{name}: cube={cube} ring={ring_txt}")


# def probe(path, x, y, balance):
#     """Print the HSV values around a pixel so you can pick thresholds."""
#     img = cv2.imread(path)
#     if balance:
#         img = gray_world(img)
#     hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
#     patch = hsv[max(0, y - 5):y + 6, max(0, x - 5):x + 6].reshape(-1, 3)
#     print("median HSV:", np.median(patch, axis=0))
#     print("min HSV:   ", patch.min(axis=0))
#     print("max HSV:   ", patch.max(axis=0))


# if __name__ == "__main__":
#     ap = argparse.ArgumentParser()
#     ap.add_argument("path", help="image file or folder of images")
#     ap.add_argument("--out", default="out", help="output folder")
#     ap.add_argument("--no-balance", action="store_true")
#     ap.add_argument("--debug", action="store_true",
#                     help="print why candidates were rejected")
#     ap.add_argument("--probe", nargs=2, type=int, metavar=("X", "Y"))
#     args = ap.parse_args()
#     balance = not args.no_balance

#     if args.probe:
#         probe(args.path, args.probe[0], args.probe[1], balance)
#     else:
#         os.makedirs(args.out, exist_ok=True)
#         if os.path.isdir(args.path):
#             files = sorted(glob.glob(os.path.join(args.path, "*.jpg")) +
#                            glob.glob(os.path.join(args.path, "*.png")))
#         else:
#             files = [args.path]
#         for f in files:
#             process(f, args.out, balance, args.debug)

"""Colour + shape detection of an orange cube (Testudo) and multiple white rings.

Headless-friendly (works over SSH): reads saved images, writes annotated
copies and the raw masks to an output folder so you can inspect them.
"""
import argparse
import glob
import os

import cv2
import numpy as np

# ---- Tunable thresholds (OpenCV HSV: H 0-179, S 0-255, V 0-255) ----------
ORANGE_LO = np.array([5, 140, 110])   
ORANGE_HI = np.array([20, 255, 255])
WHITE_LO = np.array([0, 0, 170])      # Lowered V slightly to capture dimmer parts of rings
WHITE_HI = np.array([179, 65, 255])
MIN_AREA = 400                        

# Bright Light Fixture Filter
LIGHT_FIXTURE_MAX_V = 250             # Anything with a median V higher than this is treated as a light
LIGHT_FIXTURE_MIN_S = 10              # Lights are completely desaturated

# Cube shape filters
CUBE_MIN_SOLIDITY = 0.85    
CUBE_MIN_FILL = 0.55        
CUBE_ASPECT = (0.4, 2.5)    

# Ring (ellipse/arc) filters
RING_MAX_RADIUS_FRAC = 1.0  
# RING_MAX_RADIAL_STD = 0.22            # Loosened to tolerate perspective warping / ellipses
# RING_MIN_ARC_DEG = 50                 # Lowered slightly to catch partial angled cuts
# RING_MAX_AXIS_RATIO = 3.5             # Reject ultra-flat lines / extreme angle artifacts

#Luke added parameters
MIN_RING_WIDTH = 80
MIN_RING_HEIGHT = 80
# Edge detection parameters - chat
CANNY_LOW = 40
CANNY_HIGH = 120
EDGE_BLUR = 5
EDGE_CLOSE_SIZE = 7
# Ellipse filters - chat
MIN_RING_WIDTH = 80
MIN_RING_HEIGHT = 80
RING_MAX_AXIS_RATIO = 3.5
RING_MIN_ARC_DEG = 35
RING_MAX_RADIAL_STD = 0.25
# -------------From TERP AI - Luke---------------------------------------------
# Improved white ring detector for underwater images.
# Drop this into claudeCV.py and replace find_rings_edges(...) usage with
# find_white_rings_robust(...).
#
# Design goals:
#   1. Do not fit ellipses to every random edge in the scene.
#   2. Prefer white / low-saturation ring material, but still use edges for shape.
#   3. Reject solid white blobs, glare, lights, bubbles, and long straight edges.
#   4. Merge duplicate detections from inner/outer ring edges.
# -----------------------------------------------------------------------------

# White material thresholds. Tune these first if needed.
WHITE_S_MAX = 85
WHITE_V_MIN = 135
LAB_L_MIN = 145
LAB_CHROMA_MAX = 42

# Ring size limits as fraction of image size. These are safer than fixed pixels.
RING_MIN_DIAM_FRAC = 0.035      # about 67 px at 1920 wide
RING_MAX_DIAM_FRAC = 0.55       # reject giant pool/wall curves
RING_MAX_AXIS_RATIO = 3.0

# Shape/support thresholds.
RING_MIN_ARC_DEG = 80           # lower to 45-60 if only tiny ring arcs are visible
RING_MAX_RADIAL_STD = 0.20
RING_MIN_EDGE_SUPPORT = 0.18    # fraction of ellipse perimeter bins with edge support
RING_MIN_WHITE_SUPPORT = 0.10   # fraction of annulus mask that is white
RING_MAX_CENTER_WHITE_FRAC = 0.45
RING_MIN_SCORE = 0.32

# Image cleanup.
EDGE_BLUR = 5
CANNY_LOW = 35
CANNY_HIGH = 110
MASK_CLOSE_FRAC = 0.010         # close gaps in white PVC mask; fraction of image width
MASK_OPEN_FRAC = 0.003


def _odd(n):
    n = int(round(n))
    return max(3, n | 1)


def _ellipse_annulus_mask(shape, ellipse, thickness_frac=0.16):
    """Return a binary mask for a band around an ellipse."""
    h, w = shape[:2]
    mask_outer = np.zeros((h, w), np.uint8)
    mask_inner = np.zeros((h, w), np.uint8)

    (cx, cy), (a, b), angle = ellipse
    major = max(a, b)
    thickness = max(6, int(thickness_frac * major))

    outer_axes = (max(1, int(a / 2 + thickness)), max(1, int(b / 2 + thickness)))
    inner_axes = (max(1, int(a / 2 - thickness)), max(1, int(b / 2 - thickness)))

    center = (int(round(cx)), int(round(cy)))
    cv2.ellipse(mask_outer, center, outer_axes, angle, 0, 360, 255, -1)
    cv2.ellipse(mask_inner, center, inner_axes, angle, 0, 360, 255, -1)
    return cv2.subtract(mask_outer, mask_inner)


def _ellipse_fill_mask(shape, ellipse, scale=0.55):
    """Return a binary mask for the inside/hole region of an ellipse."""
    h, w = shape[:2]
    mask = np.zeros((h, w), np.uint8)
    (cx, cy), (a, b), angle = ellipse
    axes = (max(1, int(a * scale / 2)), max(1, int(b * scale / 2)))
    cv2.ellipse(mask, (int(round(cx)), int(round(cy))), axes, angle, 0, 360, 255, -1)
    return mask


def _angular_coverage_deg(pts, cx, cy):
    if len(pts) < 2:
        return 0.0
    ang = np.sort(np.degrees(np.arctan2(pts[:, 1] - cy, pts[:, 0] - cx)) % 360)
    gaps = np.diff(np.concatenate([ang, [ang[0] + 360]]))
    return float(360 - gaps.max())


def _ellipse_radial_std(pts, ellipse):
    (cx, cy), (a, b), angle = ellipse
    if min(a, b) <= 1:
        return 999.0

    theta = np.radians(angle)
    dx = pts[:, 0].astype(np.float32) - cx
    dy = pts[:, 1].astype(np.float32) - cy

    # Rotate points into ellipse frame.
    x = dx * np.cos(theta) + dy * np.sin(theta)
    y = -dx * np.sin(theta) + dy * np.cos(theta)

    rx = max(a, b) / 2.0
    ry = min(a, b) / 2.0

    # This is intentionally tolerant. Values near 1 mean points lie on ellipse.
    r = np.sqrt((x / rx) ** 2 + (y / ry) ** 2)
    return float(np.std(r))


def _perimeter_edge_support(edges, ellipse, samples=180, band_px=3):
    """Fraction of sampled ellipse perimeter locations that have nearby edge pixels."""
    h, w = edges.shape[:2]
    (cx, cy), (a, b), angle = ellipse
    theta = np.radians(angle)
    rx = a / 2.0
    ry = b / 2.0

    hits = 0
    valid = 0
    ys, xs = np.nonzero(edges)
    if len(xs) == 0:
        return 0.0

    # Fast local lookup with dilation.
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * band_px + 1, 2 * band_px + 1))
    dil = cv2.dilate(edges, k)

    for t in np.linspace(0, 2 * np.pi, samples, endpoint=False):
        ex = rx * np.cos(t)
        ey = ry * np.sin(t)
        x = int(round(cx + ex * np.cos(theta) - ey * np.sin(theta)))
        y = int(round(cy + ex * np.sin(theta) + ey * np.cos(theta)))
        if 0 <= x < w and 0 <= y < h:
            valid += 1
            if dil[y, x] > 0:
                hits += 1

    return 0.0 if valid == 0 else hits / float(valid)


def _build_white_mask(img_bgr, balance_func=None):
    """Combine HSV and Lab whiteness tests; works better underwater than HSV alone."""
    work = balance_func(img_bgr) if balance_func is not None else img_bgr

    hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    hsv_white = ((s <= WHITE_S_MAX) & (v >= WHITE_V_MIN)).astype(np.uint8) * 255

    lab = cv2.cvtColor(work, cv2.COLOR_BGR2LAB)
    L, A, B = cv2.split(lab)
    chroma = np.sqrt((A.astype(np.float32) - 128) ** 2 + (B.astype(np.float32) - 128) ** 2)
    lab_white = ((L >= LAB_L_MIN) & (chroma <= LAB_CHROMA_MAX)).astype(np.uint8) * 255

    mask = cv2.bitwise_or(hsv_white, lab_white)

    img_w = img_bgr.shape[1]
    open_k = _odd(img_w * MASK_OPEN_FRAC)
    close_k = _odd(img_w * MASK_CLOSE_FRAC)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_k, open_k)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_k, close_k)))

    return mask


def _candidate_score(arc, radial_std, edge_support, white_support, center_white_frac):
    arc_score = min(1.0, arc / 220.0)
    radial_score = max(0.0, 1.0 - radial_std / RING_MAX_RADIAL_STD)
    edge_score = min(1.0, edge_support / 0.55)
    white_score = min(1.0, white_support / 0.35)
    hole_score = max(0.0, 1.0 - center_white_frac / RING_MAX_CENTER_WHITE_FRAC)
    return 0.28 * arc_score + 0.22 * radial_score + 0.22 * edge_score + 0.20 * white_score + 0.08 * hole_score


def _dedupe_candidates(candidates):
    """Remove duplicate detections from inner/outer edges of the same ring."""
    kept = []
    for cand in sorted(candidates, key=lambda c: c["score"], reverse=True):
        (cx, cy), (a, b), _ = cand["ellipse"]
        major = max(a, b)
        duplicate = False
        for old in kept:
            (ocx, ocy), (oa, ob), _ = old["ellipse"]
            omajor = max(oa, ob)
            center_dist = np.hypot(cx - ocx, cy - ocy)
            size_diff = abs(major - omajor) / max(major, omajor)
            if center_dist < 0.18 * max(major, omajor) and size_diff < 0.35:
                duplicate = True
                break
        if not duplicate:
            kept.append(cand)
    return kept


def find_white_rings_robust(img_bgr, debug=False, balance_func=None):
    """
    Return (candidates, debug_mask).

    Each candidate is a dict with:
        ellipse, score, arc, radial_std, edge_support, white_support,
        center_white_frac, bbox

    debug_mask is the white mask restricted to likely ring material. Save it as
    your *_mask_white.png output. For edge debugging, save candidate["edges"] if desired.
    """
    h, w = img_bgr.shape[:2]
    min_diam = RING_MIN_DIAM_FRAC * w
    max_diam = RING_MAX_DIAM_FRAC * w

    white_mask = _build_white_mask(img_bgr, balance_func=balance_func)

    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (_odd(EDGE_BLUR), _odd(EDGE_BLUR)), 1.2)
    edges = cv2.Canny(gray, CANNY_LOW, CANNY_HIGH)

    # Only keep edges near white material. This is the biggest improvement over
    # fitting ellipses to every edge in the image.
    near_white = cv2.dilate(white_mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_odd(w * 0.012), _odd(w * 0.012))))
    ring_edges = cv2.bitwise_and(edges, near_white)

    # Connect broken PVC arcs without turning the whole image into one contour.
    close_k = _odd(w * 0.006)
    ring_edges_closed = cv2.morphologyEx(
        ring_edges,
        cv2.MORPH_CLOSE,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_k, close_k)),
    )

    contours, _ = cv2.findContours(ring_edges_closed, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    raw_candidates = []

    for c in contours:
        if len(c) < 35:
            continue

        x, y, bw, bh = cv2.boundingRect(c)
        if bw < min_diam or bh < min_diam:
            continue
        if max(bw, bh) > max_diam:
            continue

        perimeter = cv2.arcLength(c, False)
        if perimeter < 0.35 * np.pi * min(bw, bh):
            continue

        try:
            ellipse = cv2.fitEllipse(c)
        except cv2.error:
            continue

        (cx, cy), (a, b), angle = ellipse
        major = max(a, b)
        minor = min(a, b)
        if minor <= 1 or major / minor > RING_MAX_AXIS_RATIO:
            continue
        if major < min_diam or major > max_diam:
            continue

        pts = c.reshape(-1, 2)
        arc = _angular_coverage_deg(pts, cx, cy)
        if arc < RING_MIN_ARC_DEG:
            continue

        radial_std = _ellipse_radial_std(pts, ellipse)
        if radial_std > RING_MAX_RADIAL_STD:
            continue

        annulus = _ellipse_annulus_mask(img_bgr.shape, ellipse)
        annulus_area = max(1, cv2.countNonZero(annulus))
        white_support = cv2.countNonZero(cv2.bitwise_and(white_mask, annulus)) / float(annulus_area)
        if white_support < RING_MIN_WHITE_SUPPORT:
            continue

        center_mask = _ellipse_fill_mask(img_bgr.shape, ellipse, scale=0.48)
        center_area = max(1, cv2.countNonZero(center_mask))
        center_white_frac = cv2.countNonZero(cv2.bitwise_and(white_mask, center_mask)) / float(center_area)
        if center_white_frac > RING_MAX_CENTER_WHITE_FRAC:
            continue

        edge_support = _perimeter_edge_support(ring_edges, ellipse)
        if edge_support < RING_MIN_EDGE_SUPPORT:
            continue

        score = _candidate_score(arc, radial_std, edge_support, white_support, center_white_frac)
        if score < RING_MIN_SCORE:
            continue

        cand = {
            "ellipse": ellipse,
            "score": float(score),
            "arc": float(arc),
            "radial_std": float(radial_std),
            "edge_support": float(edge_support),
            "white_support": float(white_support),
            "center_white_frac": float(center_white_frac),
            "bbox": (x, y, bw, bh),
        }
        raw_candidates.append(cand)

        if debug:
            print(
                f"ring cand bbox={(x, y, bw, bh)} score={score:.2f} "
                f"arc={arc:.0f} radial={radial_std:.3f} edge={edge_support:.2f} "
                f"white={white_support:.2f} center={center_white_frac:.2f}"
            )

    candidates = _dedupe_candidates(raw_candidates)
    candidates.sort(key=lambda c: c["score"], reverse=True)

    debug_mask = cv2.bitwise_or(white_mask, ring_edges_closed)
    return candidates, debug_mask


# -----------------------------------------------------------------------------
# Permissive candidate-first detector.
#
# Use this when strict ellipse detection returns nothing. It intentionally returns
# many possible ring-like objects, including partial arcs and skinny rectangular
# silhouettes, then ranks them. Save/draw the top 20-50 and tune from there.
# -----------------------------------------------------------------------------

# Candidate limits. These are intentionally loose.
RING_CANDIDATE_TOP_N = 40
RING_RECT_MIN_LEN_FRAC = 0.025       # ~48 px at 1920 wide
RING_RECT_MAX_LEN_FRAC = 0.40
RING_RECT_MIN_THICKNESS_FRAC = 0.004 # ~8 px at 1920 wide
RING_RECT_MAX_THICKNESS_FRAC = 0.070
RING_RECT_MIN_ASPECT = 1.6
RING_RECT_MAX_ASPECT = 18.0
RING_MAX_BORDER_TOUCH_FRAC = 0.015



# Optional but strongly recommended for pool scenes: only trust candidates in/near
# blue water. This removes most wall/equipment/cube false positives like the
# screenshot where candidates cluster on the background instead of the pool.
WATER_ROI_ENABLED = True
WATER_H_LO = 82
WATER_H_HI = 132
WATER_S_MIN = 35
WATER_V_MIN = 35
WATER_DILATE_FRAC = 0.040
RING_MIN_WATER_CONTEXT = 0.06
RING_CENTER_PRIOR_WEIGHT = 0.18
def _touches_border(x, y, bw, bh, img_w, img_h, frac=RING_MAX_BORDER_TOUCH_FRAC):
    margin = int(round(frac * min(img_w, img_h)))
    return x <= margin or y <= margin or (x + bw) >= img_w - margin or (y + bh) >= img_h - margin


def _rect_from_contour(c):
    rect = cv2.minAreaRect(c)
    (cx, cy), (rw, rh), angle = rect
    length = max(rw, rh)
    thickness = min(rw, rh)
    aspect = length / max(1.0, thickness)
    box = cv2.boxPoints(rect).astype(int)
    return rect, box, float(length), float(thickness), float(aspect)


def _build_water_mask(img_bgr, balance_func=None):
    """Approximate blue-water region. Used as a soft ROI, not final segmentation."""
    work = balance_func(img_bgr) if balance_func is not None else img_bgr
    hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    mask = ((h >= WATER_H_LO) & (h <= WATER_H_HI) & (s >= WATER_S_MIN) & (v >= WATER_V_MIN)).astype(np.uint8) * 255

    img_w = img_bgr.shape[1]
    k_close = _odd(img_w * 0.018)
    k_open = _odd(img_w * 0.004)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_open, k_open)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_close, k_close)))

    dilate_k = _odd(img_w * WATER_DILATE_FRAC)
    mask_dilated = cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (dilate_k, dilate_k)))
    return mask, mask_dilated


def _mask_context_fraction(mask, rect=None, ellipse=None, pad_scale=1.4):
    """Fraction of a candidate's padded local region covered by mask."""
    h, w = mask.shape[:2]
    roi = np.zeros((h, w), np.uint8)
    if rect is not None:
        (cx, cy), (rw, rh), angle = rect
        axes = (max(3, int(max(rw, rh) * pad_scale / 2)), max(3, int(min(rw, rh) * pad_scale / 2)))
        cv2.ellipse(roi, (int(round(cx)), int(round(cy))), axes, angle, 0, 360, 255, -1)
    elif ellipse is not None:
        (cx, cy), (a, b), angle = ellipse
        axes = (max(3, int(a * pad_scale / 2)), max(3, int(b * pad_scale / 2)))
        cv2.ellipse(roi, (int(round(cx)), int(round(cy))), axes, angle, 0, 360, 255, -1)
    else:
        return 0.0
    area = max(1, cv2.countNonZero(roi))
    return cv2.countNonZero(cv2.bitwise_and(mask, roi)) / float(area)


def _center_prior_score(cx, cy, img_w, img_h):
    """Soft preference for the visible pool area in the right/center of this camera view."""
    x_norm = cx / float(max(1, img_w))
    y_norm = cy / float(max(1, img_h))
    # Strongly downweight far-left wall/cube/background; mild preference for mid/lower image.
    right_score = np.clip((x_norm - 0.38) / 0.35, 0.0, 1.0)
    vertical_score = 1.0 - min(1.0, abs(y_norm - 0.55) / 0.55)
    return float(0.75 * right_score + 0.25 * vertical_score)


def _context_adjusted_score(base_score, cx, cy, img_w, img_h, water_context):
    """Reject/boost candidates using water ROI and a weak center/right prior."""
    if not WATER_ROI_ENABLED:
        return float(base_score)
    if water_context < RING_MIN_WATER_CONTEXT:
        return None

    water_score = min(1.0, water_context / 0.35)
    prior = _center_prior_score(cx, cy, img_w, img_h)
    return float(base_score * (0.55 + 0.45 * water_score) + RING_CENTER_PRIOR_WEIGHT * prior)


def _local_white_context(mask, rect, pad_scale=1.8):
    """How much white exists around a skinny dark/edge candidate."""
    (cx, cy), (rw, rh), angle = rect
    h, w = mask.shape[:2]
    axes = (max(3, int(max(rw, rh) * pad_scale / 2)), max(3, int(min(rw, rh) * pad_scale / 2)))
    roi = np.zeros((h, w), np.uint8)
    cv2.ellipse(roi, (int(round(cx)), int(round(cy))), axes, angle, 0, 360, 255, -1)
    area = max(1, cv2.countNonZero(roi))
    return cv2.countNonZero(cv2.bitwise_and(mask, roi)) / float(area)


def _add_candidate(candidates, kind, score, rect=None, ellipse=None, contour=None, extra=None):
    extra = extra or {}
    item = {
        "kind": kind,
        "score": float(score),
        "rect": rect,
        "ellipse": ellipse,
        "contour": contour,
    }
    item.update(extra)
    candidates.append(item)


def _dedupe_candidate_first(candidates):
    kept = []
    for cand in sorted(candidates, key=lambda c: c["score"], reverse=True):
        if cand.get("rect") is not None:
            (cx, cy), (rw, rh), _ = cand["rect"]
            size = max(rw, rh)
        elif cand.get("ellipse") is not None:
            (cx, cy), (a, b), _ = cand["ellipse"]
            size = max(a, b)
        else:
            continue

        duplicate = False
        for old in kept:
            if old.get("rect") is not None:
                (ox, oy), (ow, oh), _ = old["rect"]
                osize = max(ow, oh)
            elif old.get("ellipse") is not None:
                (ox, oy), (oa, ob), _ = old["ellipse"]
                osize = max(oa, ob)
            else:
                continue
            dist = np.hypot(cx - ox, cy - oy)
            if dist < 0.25 * max(size, osize):
                duplicate = True
                break
        if not duplicate:
            kept.append(cand)
    return kept


def find_ring_candidates_permissive(img_bgr, debug=False, balance_func=None, top_n=RING_CANDIDATE_TOP_N):
    """
    Candidate-first ring detector.

    Returns (candidates, debug_mask). Unlike find_white_rings_robust(), this does
    NOT try to be sure. It proposes lots of plausible partial rings/slender ring
    silhouettes and ranks them so you can inspect the top candidates.

    Candidate kinds:
      - ellipse_edge: loose ellipse/arc from Canny edges near white material
      - white_sliver: skinny white connected component from the white mask
      - dark_sliver_in_white: skinny dark hole/island inside white mask; useful
        when the ring itself is visible as a dark narrow cutout in the white mask
    """
    h, w = img_bgr.shape[:2]
    min_len = RING_RECT_MIN_LEN_FRAC * w
    max_len = RING_RECT_MAX_LEN_FRAC * w
    min_thick = RING_RECT_MIN_THICKNESS_FRAC * w
    max_thick = RING_RECT_MAX_THICKNESS_FRAC * w

    white_mask = _build_white_mask(img_bgr, balance_func=balance_func)
    water_mask, water_roi = _build_water_mask(img_bgr, balance_func=balance_func)

    candidates = []

    # ------------------------------------------------------------------
    # 1) Loose ellipse/arc proposals from edges near white material.
    # ------------------------------------------------------------------
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (_odd(EDGE_BLUR), _odd(EDGE_BLUR)), 1.2)
    edges = cv2.Canny(gray, max(10, CANNY_LOW - 15), max(40, CANNY_HIGH - 25))
    near_white = cv2.dilate(white_mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_odd(w * 0.018), _odd(w * 0.018))))
    ring_edges = cv2.bitwise_and(edges, near_white)
    ring_edges = cv2.morphologyEx(
        ring_edges,
        cv2.MORPH_CLOSE,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_odd(w * 0.004), _odd(w * 0.004))),
    )

    contours, _ = cv2.findContours(ring_edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    for c in contours:
        if len(c) < 18:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if _touches_border(x, y, bw, bh, w, h):
            continue
        if max(bw, bh) < min_len or max(bw, bh) > max_len:
            continue
        if min(bw, bh) < min_thick:
            continue
        try:
            ellipse = cv2.fitEllipse(c)
        except cv2.error:
            continue
        (cx, cy), (a, b), angle = ellipse
        major = max(a, b)
        minor = min(a, b)
        if minor < min_thick or major > max_len or major / max(1.0, minor) > RING_RECT_MAX_ASPECT:
            continue
        pts = c.reshape(-1, 2)
        arc = _angular_coverage_deg(pts, cx, cy)
        radial_std = _ellipse_radial_std(pts, ellipse)
        edge_support = _perimeter_edge_support(ring_edges, ellipse, samples=120, band_px=4)
        annulus = _ellipse_annulus_mask(img_bgr.shape, ellipse, thickness_frac=0.22)
        white_support = cv2.countNonZero(cv2.bitwise_and(white_mask, annulus)) / float(max(1, cv2.countNonZero(annulus)))

        # Soft score; no hard arc/radial cut because this mode is for finding misses.
        score = (
            0.28 * min(1.0, arc / 160.0)
            + 0.24 * min(1.0, edge_support / 0.35)
            + 0.22 * min(1.0, white_support / 0.30)
            + 0.16 * max(0.0, 1.0 - radial_std / 0.45)
            + 0.10 * min(1.0, major / (0.18 * w))
        )
        water_context = _mask_context_fraction(water_roi, ellipse=ellipse, pad_scale=1.6)
        adjusted_score = _context_adjusted_score(score, cx, cy, w, h, water_context)
        if adjusted_score is None:
            continue
        score = adjusted_score
        _add_candidate(
            candidates,
            "ellipse_edge",
            score,
            ellipse=ellipse,
            contour=c,
            extra={
                "bbox": (x, y, bw, bh),
                "arc": float(arc),
                "radial_std": float(radial_std),
                "edge_support": float(edge_support),
                "white_support": float(white_support),
                "water_context": float(water_context),
            },
        )

    # ------------------------------------------------------------------
    # 2) Skinny white mask blobs/slivers.
    # ------------------------------------------------------------------
    wm = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_odd(w * 0.002), _odd(w * 0.002))))
    contours, _ = cv2.findContours(wm, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        area = cv2.contourArea(c)
        if area < 0.00003 * w * h:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if _touches_border(x, y, bw, bh, w, h):
            continue
        rect, box, length, thickness, aspect = _rect_from_contour(c)
        if not (min_len <= length <= max_len and min_thick <= thickness <= max_thick):
            continue
        if not (RING_RECT_MIN_ASPECT <= aspect <= RING_RECT_MAX_ASPECT):
            continue
        rect_area = max(1.0, length * thickness)
        fill = area / rect_area
        score = 0.45 * min(1.0, aspect / 6.0) + 0.25 * min(1.0, fill / 0.75) + 0.30 * min(1.0, length / (0.15 * w))
        (cx, cy), _, _ = rect
        water_context = _mask_context_fraction(water_roi, rect=rect, pad_scale=1.8)
        adjusted_score = _context_adjusted_score(score, cx, cy, w, h, water_context)
        if adjusted_score is None:
            continue
        score = adjusted_score
        _add_candidate(
            candidates,
            "white_sliver",
            score,
            rect=rect,
            contour=c,
            extra={"bbox": (x, y, bw, bh), "box": box, "aspect": float(aspect), "fill": float(fill), "water_context": float(water_context)},
        )

    # ------------------------------------------------------------------
    # 3) Skinny dark islands/holes inside the white mask.
    #    This is specifically for masks like the attached image where the ring
    #    may appear as a black narrow shape surrounded by white water/glare.
    # ------------------------------------------------------------------
    dark = cv2.bitwise_not(white_mask)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_odd(w * 0.002), _odd(w * 0.002))))
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        area = cv2.contourArea(c)
        if area < 0.00002 * w * h:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if _touches_border(x, y, bw, bh, w, h):
            continue
        rect, box, length, thickness, aspect = _rect_from_contour(c)
        if not (min_len <= length <= max_len and min_thick <= thickness <= max_thick):
            continue
        if not (RING_RECT_MIN_ASPECT <= aspect <= RING_RECT_MAX_ASPECT):
            continue
        rect_area = max(1.0, length * thickness)
        fill = area / rect_area
        white_context = _local_white_context(white_mask, rect, pad_scale=2.2)
        # Prefer skinny dark marks embedded in white context, not huge equipment silhouettes.
        score = (
            0.36 * min(1.0, aspect / 7.0)
            + 0.28 * min(1.0, white_context / 0.65)
            + 0.20 * min(1.0, length / (0.14 * w))
            + 0.16 * min(1.0, fill / 0.80)
        )
        (cx, cy), _, _ = rect
        water_context = _mask_context_fraction(water_roi, rect=rect, pad_scale=1.8)
        adjusted_score = _context_adjusted_score(score, cx, cy, w, h, water_context)
        if adjusted_score is None:
            continue
        score = adjusted_score
        _add_candidate(
            candidates,
            "dark_sliver_in_white",
            score,
            rect=rect,
            contour=c,
            extra={
                "bbox": (x, y, bw, bh),
                "box": box,
                "aspect": float(aspect),
                "fill": float(fill),
                "white_context": float(white_context),
                "water_context": float(water_context),
            },
        )

    candidates = _dedupe_candidate_first(candidates)
    candidates.sort(key=lambda c: c["score"], reverse=True)
    candidates = candidates[:top_n]

    if debug:
        for i, c in enumerate(candidates, start=1):
            print(f"candidate {i:02d}: kind={c['kind']} score={c['score']:.2f} bbox={c.get('bbox')}")

    debug_mask = cv2.bitwise_or(cv2.bitwise_or(white_mask, ring_edges), water_roi)
    return candidates, debug_mask


def draw_ring_candidates_permissive(img_bgr, candidates):
    """Draw both ellipse and skinny-rectangle candidates."""
    out = img_bgr.copy()
    colors = {
        "ellipse_edge": (255, 255, 0),
        "white_sliver": (0, 255, 255),
        "dark_sliver_in_white": (255, 0, 255),
    }
    for i, cand in enumerate(candidates, start=1):
        color = colors.get(cand.get("kind"), (255, 255, 255))
        if cand.get("ellipse") is not None:
            cv2.ellipse(out, cand["ellipse"], color, 2)
            (cx, cy), _, _ = cand["ellipse"]
            label_xy = (int(cx), int(cy))
        elif cand.get("rect") is not None:
            box = cv2.boxPoints(cand["rect"]).astype(int)
            cv2.drawContours(out, [box], 0, color, 2)
            (cx, cy), _, _ = cand["rect"]
            label_xy = (int(cx), int(cy))
        else:
            continue
        cv2.putText(
            out,
            f"{i}:{cand['kind']} {cand['score']:.2f}",
            label_xy,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            color,
            2,
        )
    return out


def draw_ring_candidates(img_bgr, candidates):
    """Optional helper to draw cleaner annotations for mixed ellipse/rectangle candidates."""
    return draw_ring_candidates_permissive(img_bgr, candidates)
def gray_world(img):
    """Crude white balance: scale channels so their means match."""
    b, g, r = cv2.split(img.astype(np.float32))
    m = (b.mean() + g.mean() + r.mean()) / 3
    out = cv2.merge([b * m / b.mean(), g * m / g.mean(), r * m / r.mean()])
    return np.clip(out, 0, 255).astype(np.uint8)


def clean(mask, k_size=5):
    """Remove speckle (open), then fill small gaps (close)."""
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_size, k_size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)


# Red-orange cube; no hue wrap (it would pick up the pink plant)
ORANGE_LO = np.array([0, 100, 60])
ORANGE_HI = np.array([22, 255, 255])
MIN_AREA_FRAC = 0.02   # fraction of image area (~1000 px at 1920x1080)


def find_orange_cube(hsv, debug=False):
    h_img, w_img = hsv.shape[:2]
    mask = cv2.inRange(hsv, ORANGE_LO, ORANGE_HI)
    mask = clean(mask, k_size=5)

    # Close gaps (seams, shadow lines) with a kernel scaled to the image
    k_size = max(15, (w_img // 40) | 1)          # ~49 px at 1920 wide
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_size, k_size))
    closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

    cnts, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = MIN_AREA_FRAC * h_img * w_img

    best, best_area = None, 0
    for c in cnts:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        # Only reject extremely thin slivers (not angle-sensitive)
        if min(w, h) / max(w, h) < 0.15:
            if debug:
                print(f"   orange blob {(x, y, w, h)} rejected: sliver")
            continue
        if area > best_area:
            best, best_area = c, area

    if best is None:
        return None, closed
    # Rotated box handles the angled view; return as (x, y, w, h) + box points
    box = cv2.boxPoints(cv2.minAreaRect(best)).astype(int)
    x, y, w, h = cv2.boundingRect(best)
    return (x, y, w, h, box), closed

def arc_coverage_deg(pts, cx, cy):
    """How many degrees around the centre the points span (largest gap removed)."""
    ang = np.sort(np.degrees(np.arctan2(pts[:, 1] - cy, pts[:, 0] - cx)) % 360)
    gaps = np.diff(np.concatenate([ang, [ang[0] + 360]]))
    return 360 - gaps.max()


def find_rings_edges(img, debug=False):
    """
    Detect ring-shaped objects using edges and ellipse fitting.

    Does not depend on the ring being white.
    Returns ellipse candidates and the Canny edge image.
    """

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    # 1. Reduce image noise
    blurred = cv2.GaussianBlur(
        gray, (EDGE_BLUR, EDGE_BLUR), 1.2
    )

    # 2. Detect edges
    edges = cv2.Canny(
        blurred, CANNY_LOW, CANNY_HIGH
    )

    # 3. Connect small gaps in edge segments
    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE,
        (EDGE_CLOSE_SIZE, EDGE_CLOSE_SIZE)
    )

    closed = cv2.morphologyEx(
        edges, cv2.MORPH_CLOSE, kernel
    )

    # 4. Extract contours
    contours, _ = cv2.findContours(
        closed,
        cv2.RETR_LIST,
        cv2.CHAIN_APPROX_NONE
    )

    candidates = []

    for c in contours:

        if len(c) < 25:
            continue

        perimeter = cv2.arcLength(c, False)

        if perimeter < 80:
            continue

        x, y, w, h = cv2.boundingRect(c)

        if w < MIN_RING_WIDTH or h < MIN_RING_HEIGHT:
            continue

        # 5. Fit an ellipse to the contour
        try:
            ellipse = cv2.fitEllipse(c)
        except cv2.error:
            continue

        (cx, cy), (a, b), angle = ellipse

        if min(a, b) < 1:
            continue

        major = max(a, b)
        minor = min(a, b)

        # Reject excessively elongated objects
        if major / minor > RING_MAX_AXIS_RATIO:
            continue

        # 6. Measure angular coverage
        pts = c.reshape(-1, 2).astype(np.float32)

        angles = np.sort(
            np.arctan2(
                pts[:, 1] - cy,
                pts[:, 0] - cx
            ) % (2 * np.pi)
        )

        gaps = np.diff(
            np.concatenate([angles, [angles[0] + 2*np.pi]])
        )

        arc = 360 - np.degrees(np.max(gaps))

        if arc < RING_MIN_ARC_DEG:
            continue

        # 7. Check how closely points follow the fitted ellipse
        theta = np.radians(angle)

        dx = pts[:, 0] - cx
        dy = pts[:, 1] - cy

        rx = dx * np.cos(theta) + dy * np.sin(theta)
        ry = -dx * np.sin(theta) + dy * np.cos(theta)

        # OpenCV ellipse axes: account for their ordering
        if a >= b:
            radius_x, radius_y = a / 2, b / 2
        else:
            radius_x, radius_y = b / 2, a / 2

        normalized = np.sqrt(
            (rx / radius_x)**2 +
            (ry / radius_y)**2
        )

        radial_std = np.std(normalized)

        if radial_std > RING_MAX_RADIAL_STD:
            continue

        # Candidate accepted
        candidates.append({
            "ellipse": ellipse,
            "arc": arc,
            "radial_std": radial_std,
            "perimeter": perimeter,
            "center": (cx, cy)
        })

        if debug:
            print(
                f"Candidate at ({cx:.0f}, {cy:.0f}): "
                f"arc={arc:.0f}, "
                f"radial_std={radial_std:.3f}"
            )

    # 8. Sort candidates by arc coverage
    candidates.sort(
        key=lambda r: r["arc"],
        reverse=True
    )

    return candidates, edges


def process(path, out_dir, balance, debug):
    img = cv2.imread(path)
    if img is None:
        print(f"could not read {path}")
        return
    work = gray_world(img) if balance else img
    hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)

    name = os.path.splitext(os.path.basename(path))[0]
    if debug:
        print(name)
        
    cube, cube_mask = find_orange_cube(hsv, debug)
    rings, ring_mask = find_ring_candidates_permissive(
        img,
        debug=debug,
        balance_func=gray_world if balance else None,
        top_n=40,
    )

    annotated = img.copy()

    if cube:
        x, y, w, h, box = cube
        cv2.drawContours(annotated, [box], 0, (0, 140, 255), 3)
        cv2.putText(
            annotated,
            "cube",
            (x, max(15, y - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 140, 255),
            2,
        )

    annotated = draw_ring_candidates_permissive(annotated, rings)
                        
    # for i, ring in enumerate(rings):
    #     (cx, cy), (ma, MA), angle, arc = ring
    #     # Draw the precisely adapted ellipse overlay
    #     cv2.ellipse(annotated, (int(cx), int(cy)), (int(ma/2), int(MA/2)), angle, 0, 360, (255, 255, 0), 2)
    #     cv2.putText(annotated, f"ring {i+1} ({arc:.0f} deg)",
    #                 (int(cx - ma/2), int(max(15, cy - MA/2 - 6))),
    #                 cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
    for i, candidate in enumerate(rings):
        kind = candidate.get("kind", "candidate")
        score = candidate.get("score", 0.0)

        if candidate.get("ellipse") is not None:
            ellipse = candidate["ellipse"]
            (cx, cy), (a, b), angle = ellipse

            cv2.ellipse(
                annotated,
                ellipse,
                (255, 255, 0),
                2,
            )

            label_xy = (int(cx), int(cy))

        elif candidate.get("rect") is not None:
            rect = candidate["rect"]
            box = cv2.boxPoints(rect).astype(int)
            (cx, cy), (rw, rh), angle = rect

            cv2.drawContours(
                annotated,
                [box],
                0,
                (255, 0, 255),
                2,
            )

            label_xy = (int(cx), int(cy))

        else:
            continue

        cv2.putText(
            annotated,
            f"{i+1}:{kind} s={score:.2f}",
            label_xy,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 0),
            2,
    )

    cv2.imwrite(os.path.join(out_dir, f"{name}_annotated.jpg"), annotated)
    cv2.imwrite(os.path.join(out_dir, f"{name}_mask_orange.png"), cube_mask)
    cv2.imwrite(os.path.join(out_dir, f"{name}_mask_white.png"), ring_mask)

    print(f"{name}: cube={cube} rings_found={len(rings)}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("path", help="image file or folder of images")
    ap.add_argument("--out", default="out", help="output folder")
    ap.add_argument("--no-balance", action="store_true")
    ap.add_argument("--debug", action="store_true", help="print why candidates were rejected")
    args = ap.parse_args()

    if not os.path.exists(args.out):
        os.makedirs(args.out)

    if os.path.isdir(args.path):
        patterns = ["*.jpg", "*.jpeg", "*.png"]
        files = []
        for p in patterns:
            files.extend(glob.glob(os.path.join(args.path, p)))
            files.extend(glob.glob(os.path.join(args.path, p.upper())))
        for f in sorted(files):
            process(f, args.out, not args.no_balance, args.debug)
    else:
        process(args.path, args.out, not args.no_balance, args.debug)
