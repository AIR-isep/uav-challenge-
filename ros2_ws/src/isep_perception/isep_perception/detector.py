"""Détection de la cible rouge et de la personne au gilet orange, sans dépendance ROS
(testable avec numpy + OpenCV).

Méthode volontairement simple pour démarrer : seuillage HSV du rouge, plus grande
tache, confiance = taux de remplissage du rectangle englobant (une cible carrée
vue de dessus remplit ~100 % de son rectangle). À remplacer par YOLO quand le jeu
de données synthétiques sera prêt.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    detected: bool
    confidence: float = 0.0
    u: float = 0.0          # -1 (gauche) .. 1 (droite)
    v: float = 0.0          # -1 (haut) .. 1 (bas)
    area_ratio: float = 0.0


def detect_red(bgr: np.ndarray, min_area_ratio: float = 2e-4) -> Detection:
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    low = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255))
    high = cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
    mask = cv2.morphologyEx(low | high, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return Detection(False)
    c = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(c)
    ratio = area / float(w * h)
    if ratio < min_area_ratio:
        return Detection(False)
    x, y, bw, bh = cv2.boundingRect(c)
    fill = area / float(max(bw * bh, 1))
    m = cv2.moments(c)
    cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
    return Detection(True, float(np.clip(fill, 0.0, 1.0)), float(2 * cx / w - 1), float(2 * cy / h - 1), float(ratio))


# Gilet orange fluo (teinte OpenCV ~13). Saturation et luminosité hautes : écarte le rouge de la
# cible (teinte 0), le tronc des arbres (brun peu saturé) et le feuillage (teinte ~60).
# Gilet orange vif. Mesuré dans la simulation : gilet S jusqu'à 255, V 140 à 185 ; taches
# brun-orangé de la texture d'herbe S <= 208, V <= 140 (fausses détections avec S >= 150).
PERSON_HSV_LOW = (8, 215, 140)
PERSON_HSV_HIGH = (24, 255, 255)


def detect_person(bgr: np.ndarray, min_area_ratio: float = 5e-5) -> Detection:
    """Personne au gilet orange vue par la caméra avant du petit drone.

    Seuillage HSV du gilet, plus grande tache. Le gilet d'une personne debout, vu de face ou
    de biais, est plus haut que large : confiance = 1 si hauteur/largeur >= 1, décroissante en
    dessous (une tache plate et large n'est pas un gilet). Méthode de départ, comme detect_red :
    à remplacer par un détecteur de personnes appris (YOLO) pour le vrai terrain.
    Surface minimale 5e-5 : 4 pixels en 320x240, la taille du gilet à ~35 m.
    """
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, PERSON_HSV_LOW, PERSON_HSV_HIGH)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return Detection(False)
    c = max(contours, key=cv2.contourArea)
    x, y, bw, bh = cv2.boundingRect(c)
    ratio = bw * bh / float(w * h)
    if ratio < min_area_ratio:
        return Detection(False)
    conf = float(np.clip(bh / float(max(bw, 1)), 0.0, 1.0))
    cx, cy = x + bw / 2.0, y + bh / 2.0
    return Detection(conf >= 0.5, conf, float(2 * cx / w - 1), float(2 * cy / h - 1), float(ratio))
