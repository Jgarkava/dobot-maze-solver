# Dobot Maze Solver

An end-to-end computer vision and robotics project that uses a **Dobot robotic arm** and a camera to capture a printed maze, compute the shortest path using **Breadth-First Search (BFS)**, and physically draw the solution on paper.

## How It Works
1. **Image Capture:** Connects to the Dobot arm via serial port (`pydobot`), moves it to a fixed overhead capture pose, and takes a photo of the maze with OpenCV.
2. **Image Preprocessing:** Converts the frame to grayscale, crops the region of interest, and applies Otsu's inverse binary thresholding (`cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU`) to isolate the maze walls and paths.
3. **Pathfinding (BFS):** Runs a Breadth-First Search algorithm across the binary image matrix to find the shortest valid path from start to end and previews the solved path in OpenCV.
4. **Coordinate Mapping & Drawing:** Converts 2D pixel coordinates to real-world robot coordinates (`130 × 130 mm`), downsamples the path waypoints (`path[::10]`), and drives the Dobot arm with a pen attachment to trace the solution.

## Tech Stack
- **Python 3**
- **OpenCV (`cv2`)** – image capture, preprocessing, and visualization
- **NumPy** – image array handling
- **pydobot & pyserial** – serial communication and motion control for the Dobot arm

## Setup & Usage
```bash
pip install opencv-python numpy pydobot pyserial
python dobot_maze_solver.py

