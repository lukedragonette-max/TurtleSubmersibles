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
RING_MAX_RADIAL_STD = 0.22            # Loosened to tolerate perspective warping / ellipses
RING_MIN_ARC_DEG = 50                 # Lowered slightly to catch partial angled cuts
RING_MAX_AXIS_RATIO = 3.5             # Reject ultra-flat lines / extreme angle artifacts

#Luke added parameters
MIN_RING_WIDTH = 80
MIN_RING_HEIGHT = 80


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


def find_white_rings(hsv, img_w, debug=False):
    """Detects multiple white rings adapting to elliptical warping and filtering out light fixtures."""
    mask = clean(cv2.inRange(hsv, WHITE_LO, WHITE_HI))
    # Using RETR_LIST to catch nested, reflection, or internal edges of rings
    cnts, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

    detected_rings = []
    
    for c in cnts:
        area = cv2.contourArea(c)
        if len(c) < 25 or cv2.arcLength(c, True) < 50:
            continue
            
        pts = c.reshape(-1, 2)
        x, y, w, h = cv2.boundingRect(c)

        if w < MIN_RING_WIDTH or h < MIN_RING_HEIGHT:
            if debug:
                print(f"   white blob at {(x, y, w, h)} rejected: too small")
            continue

        
        # 1. Filter out bright overhead light fixtures
        roi_hsv = hsv[y:y+h, x:x+w]
        if roi_hsv.size > 0:
            median_v = np.median(roi_hsv[:, :, 2])
            median_s = np.median(roi_hsv[:, :, 1])
            if median_v >= LIGHT_FIXTURE_MAX_V and median_s <= LIGHT_FIXTURE_MIN_S:
                if debug:
                    print(f"   white blob at {(x, y, w, h)} rejected: identified as light fixture (V={median_v:.0f})")
                continue

        # 2. Fit Ellipse to manage angled views / perspective
        if len(pts) < 5:
            continue
        ellipse = cv2.fitEllipse(pts)
        (cx, cy), (ma, MA), angle = ellipse  # minor axis, major axis
        r_estimate = MA / 2.0                # Use semi-major axis as real dimension metric
        
        if r_estimate > RING_MAX_RADIUS_FRAC * img_w or r_estimate < 8:
            if debug:
                print(f"   white blob at {(x, y, w, h)} rejected: radius estimate {r_estimate:.0f}")
            continue
            
        # Avoid extreme flat lines/glare strips
        if ma == 0 or (MA / ma) > RING_MAX_AXIS_RATIO:
            continue

        # 3. Radial Standard Deviation Check (Elliptical Adjusted)
        # Transform points to un-warped space to evaluate how clean the ring shape is
        cos_a = np.cos(np.radians(-angle))
        sin_a = np.sin(np.radians(-angle))
        dx = pts[:, 0] - cx
        dy = pts[:, 1] - cy
        rx = dx * cos_a - dy * sin_a
        ry = dx * sin_a + dy * cos_a
        
        # Norm distance on an algebraic ellipse should be close to 1.0
        norm_dist = (rx**2 / (ma/2)**2) + (ry**2 / (MA/2)**2)
        radial_std = np.std(np.sqrt(norm_dist))

        arc = arc_coverage_deg(pts, cx, cy)
        
        if radial_std > RING_MAX_RADIAL_STD or arc < RING_MIN_ARC_DEG:
            if debug:
                print(f"   white blob at {(x, y, w, h)} rejected: radial_std {radial_std:.2f}, arc {arc:.0f} deg")
            continue

        # Valid candidate ring found
        detected_rings.append(((cx, cy), (ma, MA), angle, arc))

    # Deduplicate overlapping circles/ellipses (common with reflections or multi-contour parsing)
    final_rings = []
    for ring in sorted(detected_rings, key=lambda x: x[3], reverse=True): # Prioritize high arc coverage
        (cx, cy), (ma, MA), _, _ = ring
        duplicate = False
        for f_ring in final_rings:
            (fcx, fcy), (_, fMA), _, _ = f_ring
            # If centers are remarkably close and sizes match closely, it's a mirror/double edge
            if np.hypot(cx - fcx, cy - fcy) < (fMA * 0.25):
                duplicate = True
                break
        if not duplicate:
            final_rings.append(ring)
            
    return final_rings, mask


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
    rings, ring_mask = find_white_rings(hsv, img.shape[1], debug)

    annotated = img.copy()
    if cube:
        x, y, w, h, box = cube
        cv2.drawContours(annotated, [box], 0, (0, 140, 255), 3)
        cv2.putText(annotated, "cube", (x, max(15, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 140, 255), 2)
                        
    for i, ring in enumerate(rings):
        (cx, cy), (ma, MA), angle, arc = ring
        # Draw the precisely adapted ellipse overlay
        cv2.ellipse(annotated, (int(cx), int(cy)), (int(ma/2), int(MA/2)), angle, 0, 360, (255, 255, 0), 2)
        cv2.putText(annotated, f"ring {i+1} ({arc:.0f} deg)",
                    (int(cx - ma/2), int(max(15, cy - MA/2 - 6))),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)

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
