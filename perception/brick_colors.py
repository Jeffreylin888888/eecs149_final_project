"""Conservative RGB brick candidates, with validated optional color teaching.

Color and silhouette cannot prove object identity: a similarly colored rectangular
object can still pass. These filters deliberately reject partial/tiny/dull bricks.
"""
import cv2
import numpy as np
from perception import ColorModel


def rgb_masks(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    vivid = (s >= 110) & (v >= 55)
    return {'red': vivid & ((h <= 8) | (h >= 172)),
            'green': vivid & (h >= 38) & (h <= 85),
            'blue': vivid & (h >= 95) & (h <= 132)}


def teaching_pixels(bgr, color):
    good = rgb_masks(bgr)[color]
    if good.mean() < .90:
        raise ValueError(f'Teaching rejected: fill at least 90% of the center box with only the {color} brick face. Background, pale colors, and other colors are not accepted.')
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    hues = hsv[..., 0][good].astype(float)
    if color == 'red':
        hues = (hues + 90) % 180 - 90
    if np.percentile(hues, 95) - np.percentile(hues, 5) > 12:
        raise ValueError('Teaching rejected: the sample contains mixed colors. Move the brick closer to fill the box.')
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[good]


class BrickColorModel(ColorModel):
    strict_bricks = True

    def __init__(self, path):
        super().__init__(path)
        # Preserve ColorModel's interface; all three colors work without teaching.
        self.names = ['blue', 'green', 'red']
        self.lut = np.zeros(1, np.uint8)
        self.draw = {'red': (40, 40, 240), 'green': (50, 220, 50), 'blue': (240, 100, 30)}

    def label_image(self, bgr):
        masks = rgb_masks(bgr)
        labels = np.zeros(bgr.shape[:2], np.uint8)
        # Valid teaching narrows the hue window, never expands it to background.
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        for k, name in enumerate(self.names):
            valid = masks[name]
            if name in self.colors:
                lab = np.uint8(np.clip(self.colors[name]['samples'], 0, 255)).reshape(-1, 1, 3)
                samples = cv2.cvtColor(cv2.cvtColor(lab, cv2.COLOR_LAB2BGR), cv2.COLOR_BGR2HSV)
                hues = samples[:, 0, 0].astype(float)
                if name == 'red':
                    hues = (hues + 90) % 180 - 90
                center = np.median(hues)
                distance = np.abs((hsv[..., 0].astype(float) - center + 90) % 180 - 90)
                valid = valid & (distance <= 10)
            labels[valid] = k + 1
        return labels

    def build(self):
        self.names = ['blue', 'green', 'red']
        self.lut = np.zeros(1, np.uint8)
        self.draw = {'red': (40, 40, 240), 'green': (50, 220, 50), 'blue': (240, 100, 30)}
