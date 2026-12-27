import cv2
import time
from pydobot import Dobot
import serial.tools.list_ports

ports = list(serial.tools.list_ports.comports())
port = ports[0].device
device = Dobot(port=port, verbose=False)

device.move_to(202.61878967285156, 14.247864723205566, 87.48323822021484, 4.022085666656494, wait=True)

cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print("Camera didn't open")
    exit()

time.sleep(1)

ret, frame = cap.read()
cap.release()

if not ret or frame is None:
    print("Failed to capture image")
    exit()

gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
h, w = gray.shape
gray = gray[17:h-97, 70:w-70]

_, bw_inv = cv2.threshold(
    gray, 0, 255,
    cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
)

cv2.imshow("Inverted Image", bw_inv)
cv2.waitKey(0)
cv2.destroyAllWindows()

import numpy as np
from collections import deque

h, w = bw_inv.shape
start = (0, 0)
end = (h - 1, w - 1)

def bfs(img, start, end):
    queue = deque([start])
    visited = {start: None}

    while queue:
        y, x = queue.popleft()
        if (y, x) == end:
            break
        for dy, dx in [(-1,0),(1,0),(0,-1),(0,1)]:
            ny, nx = y+dy, x+dx
            if 0 <= ny < img.shape[0] and 0 <= nx < img.shape[1]:
                if img[ny, nx] == 0 and (ny, nx) not in visited:
                    visited[(ny, nx)] = (y, x)
                    queue.append((ny, nx))

    path = []
    node = end
    while node is not None:
        path.append(node)
        node = visited.get(node)
    path.reverse()
    return path

path = bfs(bw_inv, start, end)

print("Path length:", len(path))

result = cv2.cvtColor(bw_inv, cv2.COLOR_GRAY2BGR)
for (y, x) in path:
    result[y, x] = (0, 0, 255)

cv2.imshow("Solved Maze", result)
cv2.waitKey(0)
cv2.destroyAllWindows()

print("Connected:", device.pose())
(x0, y0, z0, r0, *_) = device.pose()
print("Pose:", x0, y0, z0, r0)

MAZE_REAL_W = 130
MAZE_REAL_H = 130

img_h, img_w = bw_inv.shape

def pixel_to_robot(py, px):
    rx = x0 + (px / img_w) * MAZE_REAL_W
    ry = y0 + (py / img_h) * MAZE_REAL_H
    return rx, ry

PEN_DOWN = -50
PEN_UP = -20

device.move_to(x0, y0, PEN_UP, r0, wait=True)

from itertools import islice
path_thinned = path[::10]

for i, (py, px) in enumerate(path_thinned):
    rx, ry = pixel_to_robot(py, px)
    if i == 0:
        device.move_to(rx, ry, PEN_UP, r0, wait=True)
        device.move_to(rx, ry, PEN_DOWN, r0, wait=True)
    else:
        device.move_to(rx, ry, PEN_DOWN, r0, wait=True)

print("Starting to draw, points:", len(path_thinned))

device.move_to(device.pose()[0], device.pose()[1], PEN_UP, r0, wait=True)

device.move_to(x0, y0, PEN_UP, r0, wait=True)
device.move_to(x0, y0, z0, r0, wait=True)

device.close()
