"""Find a coloured cube in an image and work out where it is on the floor."""
import cv2
import numpy as np

# OpenCV HSV: hue goes from 0 to 179. Red wraps around, so it needs two ranges.
HSV_RANGES = {
    'red':   [((0, 120, 50), (10, 255, 255)), ((170, 120, 50), (179, 255, 255))],
    'blue':  [((100, 120, 50), (135, 255, 255))],
    'green': [((45, 80, 50), (85, 255, 255))],
}


def find_cube(bgr, colour, min_area=40):
    """Return the box (x, y, w, h) of the biggest blob of this colour, or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in HSV_RANGES[colour]:
        mask |= cv2.inRange(hsv, low, high)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    best = max(contours, key=cv2.contourArea)
    return cv2.boundingRect(best) if cv2.contourArea(best) >= min_area else None


def pixel_to_floor(u, v, k, rotation, position, plane_z):
    """Follow the ray of pixel (u, v) down to the horizontal plane z = plane_z.

    k is the 3x3 camera matrix. rotation and position place the camera's optical
    frame (z forward, x right, y down) in the robot frame. Returns (x, y) in the
    robot frame, or None when the pixel is at or above the horizon.
    """
    ray = rotation @ np.array([(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], 1.0])
    if ray[2] > -1e-3:
        return None
    point = position + ray * (plane_z - position[2]) / ray[2]
    return float(point[0]), float(point[1])


def is_in_hand(box, k, rotation, cube_size, max_distance=0.30):
    """True if the blob is above the horizon and big enough to be a cube in the hand.

    The size matters: the official robot model has a 1 cm red marker between its
    fingers, which is also red and also above the horizon.
    """
    x, y, w, h = box
    ray = rotation @ np.array([(x + w / 2 - k[0, 2]) / k[0, 0], (y + h / 2 - k[1, 2]) / k[1, 1], 1.0])
    return bool(ray[2] > 0 and w > k[0, 0] * cube_size / max_distance)
