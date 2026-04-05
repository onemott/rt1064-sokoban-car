# Smart Car Vision System

This project implements a computer vision system to recognize map elements from the game window, specifically focusing on the 2D map in the left half of the screen.

## Features

- **Left Half Cropping**: Automatically focuses on the 2D map area.
- **Robust Preprocessing**: Uses CLAHE (Contrast Limited Adaptive Histogram Equalization) to handle lighting variations, inspired by the "Anti-environmental light interference" scheme.
- **Object Detection**:
  - **Walls**: Detected via subtraction (Non-floor, non-object areas).
  - **Boxes**: Yellow blocks.
  - **Car**: Identified by the proximity of Cyan and Purple markers.
  - **Bombs**: Cyan/Green markers not associated with a car.

## Requirements

- Python 3.x
- OpenCV (`opencv-python`)
- NumPy

Install dependencies:
```bash
pip install -r requirements.txt
```

## Usage

Run the script with an image file:

```bash
python main.py path/to/your/image.png
```

## Calibration

The HSV color ranges in `main.py` are set to standard values. If detection is poor:
1.  Open `main.py`.
2.  Adjust the `self.colors` dictionary values.
3.  The `find_walls` function uses a logic of "everything that is not floor/object is a wall", which is robust for this map style.
