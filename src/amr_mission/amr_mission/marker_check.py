"""Read the ArUco shelf label in front of the mast camera and compare it with the
shelf the robot was sent to.

The camera is only subscribed to during a check, so (with the lazy bridge) Gazebo only
renders it then. Works with OpenCV 4.6 (Ubuntu 24.04) and the newer 4.7+ ArUco API.
"""
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image


def _detector():
    aruco = cv2.aruco
    if hasattr(aruco, 'ArucoDetector'):                        # OpenCV 4.7 and later
        d = aruco.ArucoDetector(aruco.getPredefinedDictionary(aruco.DICT_4X4_50),
                                aruco.DetectorParameters())
        return lambda gray: d.detectMarkers(gray)[1]
    dictionary = aruco.Dictionary_get(aruco.DICT_4X4_50)       # OpenCV 4.6
    params = aruco.DetectorParameters_create()
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)[1]


def image_to_bgr(msg):
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    if msg.encoding == 'mono8':
        return cv2.cvtColor(img[:, :msg.width], cv2.COLOR_GRAY2BGR)
    img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()


def image_to_gray(msg):
    channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding, 3)
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
    img = img.reshape(msg.height, msg.width, channels)
    if channels == 1:
        return img[:, :, 0]
    code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
    return cv2.cvtColor(img, code)


class MarkerCheck:
    def __init__(self, node, topic='camera/image', frames=3, timeout=8.0, save_dir=None):
        self.node, self.topic, self.frames, self.timeout = node, topic, frames, timeout
        self.save_dir = save_dir          # if set, keep an annotated picture of every check
        self.count = 0
        self.detect = _detector()
        self.last_image = None

    def seen(self):
        """Marker IDs in view (union over a few frames)."""
        images = []
        sub = self.node.create_subscription(Image, self.topic, images.append, 5)
        end = time.time() + self.timeout
        while len(images) < self.frames and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_subscription(sub)
        ids = set()
        for msg in images:
            found = self.detect(image_to_gray(msg))
            if found is not None:
                ids.update(int(i) for i in np.asarray(found).flatten())
        self.last_image = images[-1] if images else None
        return ids, len(images)

    def check(self, expected, name=''):
        ids, n = self.seen()
        if n == 0:
            ok, note = False, 'camera: no image'
        elif expected in ids:
            ok, note = True, f'label {expected} confirmed'
        else:
            ok, note = False, f'expected label {expected}, saw {sorted(ids) or "none"}'
        if self.save_dir and self.last_image is not None:
            self.save(name, note, ok)
        return ok, note

    def save(self, name, note, ok):
        import os
        os.makedirs(self.save_dir, exist_ok=True)
        img = image_to_bgr(self.last_image)
        colour = (60, 190, 60) if ok else (40, 40, 230)
        cv2.rectangle(img, (0, 0), (img.shape[1], 44), (25, 25, 25), -1)
        cv2.putText(img, f'{name}  {note}', (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        self.count += 1
        cv2.imwrite(os.path.join(self.save_dir, f'{self.count:03d}_{name}.jpg'), img)
