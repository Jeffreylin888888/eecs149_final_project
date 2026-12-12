"""ArUco tags: id, center and corners in pixels.

Uses the same dictionary as the printed targets on `main` (`perception/targets/`,
DICT_4X4_50). Distances and robot-frame positions need the camera calibration and mount
measurements, which do not exist yet; this detector reports pixels only.
"""

import cv2
import numpy as np

from vision import Detector, register


@register
class Aruco(Detector):
    name = "aruco"
    order = 10  # early, so other detectors can read frame.results["aruco"]

    def setup(self, config):
        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(
            getattr(aruco, config.get("dictionary", "DICT_4X4_50"))
        )
        if hasattr(aruco, "ArucoDetector"):  # OpenCV 4.7+
            params = aruco.DetectorParameters()
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self._detect = aruco.ArucoDetector(dictionary, params).detectMarkers
        else:  # OpenCV 4.6, as shipped with Raspberry Pi OS Bookworm
            params = aruco.DetectorParameters_create()
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self._detect = lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)

    def process(self, frame):
        corners, ids, _rejected = self._detect(frame.gray)
        if ids is None:
            return None
        tags = []
        for tag_id, quad in zip(ids.ravel(), corners):
            points = quad.reshape(4, 2)
            sides = np.linalg.norm(points - np.roll(points, -1, axis=0), axis=1)
            tags.append({
                "id": int(tag_id),
                "u_px": round(float(points[:, 0].mean()), 1),
                "v_px": round(float(points[:, 1].mean()), 1),
                "side_px": round(float(sides.mean()), 1),
                "corners_px": [[round(float(u), 1), round(float(v), 1)] for u, v in points],
            })
        tags.sort(key=lambda tag: tag["id"])
        return {"tags": tags}

    def annotate(self, image, result):
        for tag in result["tags"]:
            quad = np.array(tag["corners_px"], np.int32).reshape(-1, 1, 2)
            cv2.polylines(image, [quad], True, (0, 255, 0), 2)
            cv2.putText(image, f"id {tag['id']}", (int(tag["u_px"]) + 6, int(tag["v_px"])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
