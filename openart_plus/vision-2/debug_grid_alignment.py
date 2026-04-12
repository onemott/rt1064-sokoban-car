
import cv2
import numpy as np
from openart分类识别端 import MapRecognizer

def debug_alignment():
    recognizer = MapRecognizer()
    img = cv2.imread("map2.png")
    if img is None:
        print("Failed to load map2.png")
        return

    h, w = img.shape[:2]
    print(f"Image Size: {w}x{h}")
    
    blurred = cv2.GaussianBlur(img, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    
    # 1. Blue Mask
    mask_blue = recognizer.get_color_mask(hsv, 'blue')
    k_size = 3 if w < 640 else 7
    kernel = np.ones((k_size, k_size), np.uint8)
    mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_CLOSE, kernel)
    mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_OPEN, kernel)
    
    cv2.imwrite("debug_align_mask.png", mask_blue)
    
    # 2. Contours
    contours, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid_contours = [c for c in contours if cv2.contourArea(c) > (h * w * 0.005)]
    
    if not valid_contours:
        print("No valid contours")
        return
        
    debug_img = img.copy()
    cv2.drawContours(debug_img, valid_contours, -1, (255, 0, 0), 1) # Blue contours
    
    # 3. Hull & Poly
    all_points = np.vstack(valid_contours)
    hull = cv2.convexHull(all_points)
    cv2.drawContours(debug_img, [hull], -1, (0, 255, 0), 2) # Green Hull
    
    epsilon = 0.02 * cv2.arcLength(hull, True)
    approx = cv2.approxPolyDP(hull, epsilon, True)
    cv2.drawContours(debug_img, [approx], -1, (0, 0, 255), 2) # Red Poly
    
    print(f"Poly Corners: {len(approx)}")
    
    if len(approx) == 4:
        pts = approx.reshape(4, 2)
        
        # Sort corners
        s = pts.sum(axis=1)
        tl = pts[np.argmin(s)]
        br = pts[np.argmax(s)]
        diff = np.diff(pts, axis=1)
        tr = pts[np.argmin(diff)]
        bl = pts[np.argmax(diff)]
        
        rect_src = np.array([tl, tr, br, bl], dtype="float32")
        
        # Visualize the 4 corners
        for pt in rect_src:
            cv2.circle(debug_img, tuple(pt.astype(int)), 5, (0, 255, 255), -1)
            
        # --- Inverse Project Grid ---
        # Hypothesis: The detected blue rect is the INNER 10x14 area of a 12x16 grid
        # We want to see where the full 12x16 grid lands on the original image
        
        cell_w_pixels = 45
        target_inner_w = 10 * cell_w_pixels
        target_inner_h = 14 * cell_w_pixels
        
        # The dst points for getPerspectiveTransform (Inner Area)
        rect_dst = np.array([
            [0, 0],
            [target_inner_w, 0],
            [target_inner_w, target_inner_h],
            [0, target_inner_h]
        ], dtype="float32")
        
        # Matrix to map Image -> Flat Inner Area
        M = cv2.getPerspectiveTransform(rect_src, rect_dst)
        # Inverse Matrix: Flat Inner Area -> Image
        M_inv = np.linalg.inv(M)
        
        # Calculate the 4 corners of the FULL 12x16 grid in the Flat Space
        # Inner is offset by (1, 1) cells relative to Full
        # So Full starts at (-1, -1) cells and ends at (11, 15) cells relative to Inner's (0,0)
        
        full_grid_corners_flat = np.array([
            [-1 * cell_w_pixels, -1 * cell_w_pixels], # Top-Left of full grid
            [11 * cell_w_pixels, -1 * cell_w_pixels], # Top-Right
            [11 * cell_w_pixels, 15 * cell_w_pixels], # Bottom-Right
            [-1 * cell_w_pixels, 15 * cell_w_pixels]  # Bottom-Left
        ], dtype="float32").reshape(-1, 1, 2)
        
        # Project these back to Image Space
        full_grid_corners_img = cv2.perspectiveTransform(full_grid_corners_flat, M_inv)
        
        # Draw the projected full grid boundary
        cv2.polylines(debug_img, [full_grid_corners_img.astype(int)], True, (255, 255, 0), 3) # Cyan Full Grid
        
    cv2.imwrite("debug_align_viz.png", debug_img)
    print("Saved debug_align_viz.png")

if __name__ == "__main__":
    debug_alignment()
