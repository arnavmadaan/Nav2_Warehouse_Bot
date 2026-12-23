"""Find the shelf label the mast camera is reading, in every frame of the reading shot.
Writes media/footage/promo/data/label_track.json: {time: [id, 4 corners]}, real detections only."""
import json
import cv2
from engine import Clip, FOOT
c = Clip('film/L_labels/pov')
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50) if hasattr(cv2.aruco, 'getPredefinedDictionary') else cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
out = {}
for i, t in enumerate(c.t):
    if 35 < t < 54:
        k, ids, _ = cv2.aruco.detectMarkers(cv2.imread(str(c.files[i]), 0), d)
        if ids is not None:
            j = max(range(len(ids)), key=lambda n: cv2.contourArea(k[n]))
            out[round(float(t), 3)] = [int(ids[j][0]), k[j][0].round(1).tolist(), round(float(cv2.contourArea(k[j])))]
(FOOT / 'promo/data/label_track.json').write_text(json.dumps(out))
last = None
for t, v in out.items():
    if v[0] != last:
        print(t, v)
        last = v[0]
print(len(out), t)
