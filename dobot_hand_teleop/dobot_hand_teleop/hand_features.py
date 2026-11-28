"""Features of a hand from MediaPipe landmarks (pure numpy: no camera, no MediaPipe, no ROS).

MediaPipe Hands gives 21 landmarks per hand with x, y normalised to the image (origin top-left) and z a relative depth
on roughly the same scale as x. Landmark indices used here:

    0 wrist, 4 thumb tip, 5 index MCP, 8 index tip, 9 middle MCP, 13 ring MCP, 17 pinky MCP

The frame handed to MediaPipe is the mirrored ("selfie") view, so that moving the hand to the operator's right moves it
to the right in the image.
"""
import math
from dataclasses import dataclass

import numpy as np

WRIST, THUMB_TIP, INDEX_MCP, INDEX_TIP, MIDDLE_MCP, RING_MCP, PINKY_MCP = 0, 4, 5, 8, 9, 13, 17
PALM_POINTS = (WRIST, INDEX_MCP, MIDDLE_MCP, RING_MCP, PINKY_MCP)


@dataclass(frozen=True)
class HandFeatures:
    u: float        # palm centre, 0..1 across the image (right = +)
    v: float        # palm centre, 0..1 down the image
    size: float     # palm length (wrist -> middle MCP) as a fraction of the image height; grows as the hand nears the camera
    roll: float     # rad; 0 = fingers pointing up, > 0 = rotated clockwise on screen
    pinch: float    # thumb tip - index tip distance in palm lengths: ~0.1-0.3 pinched, ~1 open


@dataclass(frozen=True)
class BoxCalibration:
    """The 'control box': the part of the image / the range of hand sizes that maps onto the robot workspace."""
    u_c: float = 0.5
    v_c: float = 0.5
    size_c: float = 0.20
    half_u: float = 0.22          # half width of the box, fraction of the image width
    half_v: float = 0.22          # half height of the box, fraction of the image height
    size_range: float = 0.45      # +-45 % change of the palm size = full forward / backward travel


def features(landmarks, width, height):
    """HandFeatures from a (21, 3) array of normalised landmarks and the image size in pixels."""
    lm = np.asarray(landmarks, dtype=float).reshape(21, 3)
    pixels = np.stack([lm[:, 0] * width, lm[:, 1] * height, lm[:, 2] * width], axis=1)    # z uses the x scale
    palm = float(np.linalg.norm(pixels[MIDDLE_MCP] - pixels[WRIST]))
    if palm < 1e-6:
        raise ValueError('degenerate hand: wrist and middle MCP coincide')
    d = pixels[MIDDLE_MCP, :2] - pixels[WRIST, :2]
    centre = lm[list(PALM_POINTS), :2].mean(axis=0)
    return HandFeatures(
        u=float(centre[0]), v=float(centre[1]),
        size=palm / height,
        roll=math.atan2(d[0], -d[1]),
        pinch=float(np.linalg.norm(pixels[THUMB_TIP] - pixels[INDEX_TIP])) / palm,
    )


def _clip(value):
    return max(-1.0, min(1.0, value))


def to_box(feat, calibration=BoxCalibration()):
    """Hand position in the control box: (nx, ny, nz), each in [-1, 1].

    nx: + = to the operator's right, ny: + = up, nz: + = towards the camera (bigger hand).
    """
    c = calibration
    return (_clip((feat.u - c.u_c) / c.half_u),
            _clip((c.v_c - feat.v) / c.half_v),
            _clip(math.log(feat.size / c.size_c) / math.log(1.0 + c.size_range)))


def recentred(feat, calibration=BoxCalibration()):
    """The calibration whose centre is the current hand (box size and range are kept)."""
    return BoxCalibration(u_c=feat.u, v_c=feat.v, size_c=feat.size, half_u=calibration.half_u,
                          half_v=calibration.half_v, size_range=calibration.size_range)
