"""Shelf label images: one ArUco marker per shelf station, for the camera check (Stage 8).

    python3 design/build_markers.py        (needs OpenCV with the aruco module)

Writes src/amr_gazebo/media/markers/aruco_<id>.png: a 4x4 ArUco marker from the
DICT_4X4_50 set, with a white border so the detector can find its edge.
"""
from pathlib import Path

import cv2
import numpy as np

OUT = Path(__file__).resolve().parent.parent / 'src/amr_gazebo/media/markers'
COUNT = 40          # more than the number of shelf stations
SIDE = 240          # marker pixels; plus a 40 px white border each side

OUT.mkdir(parents=True, exist_ok=True)
aruco = cv2.aruco
dictionary = (aruco.getPredefinedDictionary(aruco.DICT_4X4_50) if hasattr(aruco, 'getPredefinedDictionary')
              else aruco.Dictionary_get(aruco.DICT_4X4_50))
for i in range(COUNT):
    img = (aruco.generateImageMarker(dictionary, i, SIDE) if hasattr(aruco, 'generateImageMarker')
           else aruco.drawMarker(dictionary, i, SIDE))
    img = cv2.copyMakeBorder(img, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(str(OUT / f'aruco_{i}.png'), img)
print(f'{COUNT} markers in {OUT}')
