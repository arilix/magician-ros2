"""Hand features from landmarks, on a synthetic hand with known geometry."""
import math

import numpy as np
import pytest

from dobot_hand_teleop.hand_features import BoxCalibration, features, recentred, to_box

W, H = 640, 480


def make_hand(centre=(320, 300), palm=100.0, roll=0.0, pinch_px=None, depth=0.0):
    """21 normalised landmarks: wrist at the bottom of the palm, the MCPs a palm length away, rotated by `roll`
    (clockwise on screen, 0 = fingers up). Thumb tip and index tip are `pinch_px` apart."""
    c, s = math.cos(roll), math.sin(roll)

    def place(dx, dy):            # (dx, dy) in the hand frame (x right, y down) -> pixels
        return centre[0] + c * dx - s * dy, centre[1] + s * dx + c * dy

    px = np.zeros((21, 2))
    px[0] = place(0, palm / 2)                # wrist
    px[5] = place(-30, -palm / 2)             # index MCP
    px[9] = place(0, -palm / 2)               # middle MCP
    px[13] = place(25, -palm / 2)             # ring MCP
    px[17] = place(48, -palm / 2 + 8)         # pinky MCP
    pinch_px = palm if pinch_px is None else pinch_px
    px[8] = place(-30, -palm * 1.7)           # index tip
    px[4] = (px[8][0] - pinch_px * c, px[8][1] - pinch_px * s)   # thumb tip, `pinch_px` to the left of the index tip
    shift = np.array(centre) - px[[0, 5, 9, 13, 17]].mean(axis=0)     # `centre` is the centre of the palm points
    px = px + shift
    lm = np.zeros((21, 3))
    lm[:, 0] = px[:, 0] / W
    lm[:, 1] = px[:, 1] / H
    lm[:, 2] = depth
    return lm


def test_size_is_the_palm_length_in_image_heights_and_ignores_roll():
    f0 = features(make_hand(palm=96.0), W, H)
    f1 = features(make_hand(palm=96.0, roll=0.7), W, H)
    assert f0.size == pytest.approx(96.0 / H)
    assert f1.size == pytest.approx(f0.size)


def test_roll_is_zero_for_fingers_up_and_positive_clockwise():
    assert features(make_hand(), W, H).roll == pytest.approx(0.0)
    assert features(make_hand(roll=math.radians(30)), W, H).roll == pytest.approx(math.radians(30))
    assert features(make_hand(roll=math.radians(-45)), W, H).roll == pytest.approx(math.radians(-45))


def test_pinch_is_the_thumb_index_distance_in_palm_lengths():
    assert features(make_hand(palm=100, pinch_px=100), W, H).pinch == pytest.approx(1.0)
    assert features(make_hand(palm=100, pinch_px=20), W, H).pinch == pytest.approx(0.2)
    assert features(make_hand(palm=50, pinch_px=10), W, H).pinch == pytest.approx(0.2)     # scale free


def test_pinch_uses_depth_too():
    flat = features(make_hand(pinch_px=0.0), W, H).pinch
    lm = make_hand(pinch_px=0.0)
    lm[4, 2] = 60.0 / W                          # the thumb tip is 60 px nearer to the camera
    assert features(lm, W, H).pinch > flat + 0.4


def test_palm_centre_is_the_mean_of_the_palm_points():
    f = features(make_hand(centre=(200, 150)), W, H)
    assert f.u == pytest.approx(200 / W) and f.v == pytest.approx(150 / H)


def test_degenerate_hand_is_rejected():
    with pytest.raises(ValueError):
        features(np.zeros((21, 3)), W, H)


def test_box_axes_directions_and_clipping():
    calib = BoxCalibration()
    centre = to_box(features(make_hand(centre=(320, 240), palm=96), W, H), calib)
    assert centre == pytest.approx((0.0, 0.0, 0.0), abs=0.1)
    right = to_box(features(make_hand(centre=(420, 240), palm=96), W, H), calib)
    assert right[0] > 0.3                                       # to the right (u grows) -> nx > 0
    up = to_box(features(make_hand(centre=(320, 160), palm=96), W, H), calib)
    assert up[1] > 0.3                                          # up the image (v shrinks) -> ny > 0
    near = to_box(features(make_hand(centre=(320, 240), palm=140), W, H), calib)
    far = to_box(features(make_hand(centre=(320, 240), palm=60), W, H), calib)
    assert near[2] > 0.3 > -0.3 > far[2]                        # bigger hand = towards the camera = nz > 0
    edge = to_box(features(make_hand(centre=(620, 20), palm=300), W, H), calib)
    assert all(abs(v) <= 1.0 for v in edge) and edge[0] == 1.0 and edge[1] == 1.0 and edge[2] == 1.0


def test_recentring_puts_the_current_hand_in_the_middle():
    f = features(make_hand(centre=(450, 120), palm=130), W, H)
    assert to_box(f, recentred(f)) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
