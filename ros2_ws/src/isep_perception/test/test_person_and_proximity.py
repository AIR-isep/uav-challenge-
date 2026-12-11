import math

import numpy as np
import pytest

from isep_perception.proximity import N_SECTORS, to_cw_sectors

cv2 = pytest.importorskip("cv2")
from isep_perception.detector import detect_person  # noqa: E402

ORANGE = (0, 115, 255)       # BGR du gilet (1.0, 0.45, 0.0)


def scene(h=240, w=320):
    img = np.zeros((h, w, 3), np.uint8)
    img[:] = (40, 120, 40)                  # herbe
    img[50:120, 100:116] = (66, 82, 102)    # tronc brun peu saturé
    img[150:170, 20:40] = (20, 20, 220)     # cible rouge
    return img


def test_no_person():
    assert not detect_person(scene()).detected


def test_vest_found_and_located():
    img = scene()
    img[100:116, 250:260] = ORANGE          # gilet 10 x 16 px, plus haut que large
    d = detect_person(img)
    assert d.detected and d.confidence == pytest.approx(1.0)
    assert d.u == pytest.approx(2 * 255 / 320 - 1, abs=0.01)
    assert d.v == pytest.approx(2 * 108 / 240 - 1, abs=0.01)


def test_flat_orange_strip_rejected():
    img = scene()
    img[200:204, 50:150] = ORANGE           # bande plate : pas une personne debout
    assert not detect_person(img).detected


def test_sectors_clockwise_from_front():
    # balayage ROS : -180° .. +180°, gauche positive
    n = 360
    inc = 2 * math.pi / n
    ranges = [math.inf] * n
    ranges[n // 2] = 3.0                    # 0° : devant
    ranges[n // 2 + 90] = 4.0               # +90° ROS : à GAUCHE
    ranges[n // 2 - 90] = 5.0               # -90° ROS : à DROITE
    s = to_cw_sectors(ranges, -math.pi, inc, 0.2, 10.0)
    assert len(s) == N_SECTORS
    assert s[0] == 3.0                      # devant
    assert s[18] == 5.0                     # 90° horaire = droite
    assert s[54] == 4.0                     # 270° horaire = gauche


def test_sectors_ignore_out_of_range_and_keep_min():
    s = to_cw_sectors([0.1, 2.0, 1.5, 50.0], 0.0, math.radians(1.0), 0.2, 10.0)
    assert s[0] == 1.5
    assert all(math.isinf(v) for v in s[1:])


def test_grass_brown_patch_is_not_a_person():
    import cv2
    import numpy as np
    from isep_perception.detector import detect_person
    hsv = np.zeros((240, 320, 3), np.uint8)
    hsv[:] = (40, 150, 90)                      # herbe
    hsv[200:206, 40:44] = (21, 170, 125)        # tache brun-orangé de la texture (simulation)
    assert not detect_person(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)).detected
    hsv[85:88, 40:42] = (19, 250, 170)          # gilet à ~35 m : 2 x 3 pixels
    assert detect_person(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)).detected
