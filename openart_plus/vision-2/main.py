import cv2
import numpy as np
import time
import mss
import pygetwindow as gw
import os
import sys

# Suppress C-level stderr (libpng warnings)
# try:
#     # Open null file
#     devnull = open(os.devnull, 'w')
#     # Redirect stderr (fd 2) to null
#     os.dup2(devnull.fileno(), 2)
# except Exception:
#     pass

class MapRecognizer:
    def __init__(self):
        # 网格行数（高度方向）-> 旋转后变为12行
        self.grid_rows = 12
        # 网格列数（宽度方向）-> 旋转后变为16列
        self.grid_cols = 16
        
        # 颜色HSV范围，已针对一般场景进行鲁棒性调整
        self.colors = {
            'yellow':   (np.array([15, 80, 80]), np.array([45, 255, 255])),   # 可移动箱子
            'purple':   (np.array([135, 90, 90]), np.array([165, 255, 255])), # 目标箱子
            'cyan':     (np.array([80, 100, 100]), np.array([100, 255, 255])),  # 汽车顶部
            'green':    (np.array([40, 100, 100]), np.array([80, 255, 255])),   # 汽车底部
            'blue':     (np.array([100, 100, 100]), np.array([130, 255, 255])), # 地板
            # 红色在HSV中跨越0/180，需要两个区间
            'red1':     (np.array([0, 110, 80]), np.array([12, 255, 255])),    # 炸弹
            'red2':     (np.array([165, 110, 80]), np.array([180, 255, 255]))  # 炸弹
        }

    def _estimate_grid_offset_from_anchors(self, masks, cell_w, cell_h):
        offsets_x = []# 用来记录所有物体在 X 轴上偏了多少
        offsets_y = []# 用来记录所有物体在 Y 轴上偏了多少

        for name in ("yellow", "purple", "red", "cyan", "green"):
            # 从字典 masks 中取出键为 name 的掩码；若 name 不存在则返回 None
            mask = masks.get(name)
            if mask is None:
                continue
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                if cv2.contourArea(c) < 40:
                    continue 
                m = cv2.moments(c)
                if m["m00"] == 0:
                    continue
                cx = m["m10"] / m["m00"]
                cy = m["m01"] / m["m00"]

                gx = cx / float(cell_w)
                gy = cy / float(cell_h)
                col = int(np.floor(gx))
                row = int(np.floor(gy))
                if not (0 < col < self.grid_cols - 1 and 0 < row < self.grid_rows - 1):
                    continue

                target_x = (col + 0.5) - gx
                target_y = (row + 0.5) - gy
                offsets_x.append(float(target_x))
                offsets_y.append(float(target_y))          

        if len(offsets_x) < 2:
            return 0.0, 0.0

        off_x = float(np.median(np.array(offsets_x, dtype=np.float32)))
        off_y = float(np.median(np.array(offsets_y, dtype=np.float32)))
        off_x = float(np.clip(off_x, -0.45, 0.45))
        off_y = float(np.clip(off_y, -0.45, 0.45))
        return off_x, off_y

    def _normalize_rectified_map_by_blue_floor(self, map_roi_rectified, wall_mask_rectified, cell_size):
        hsv_roi = cv2.cvtColor(map_roi_rectified, cv2.COLOR_BGR2HSV)
        mask_blue = self.get_color_mask(hsv_roi, "blue")
        mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

        contours, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return map_roi_rectified, wall_mask_rectified

        c = max(contours, key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(c)
        if w < 10 or h < 10:
            return map_roi_rectified, wall_mask_rectified

        target_x = int(1 * cell_size)
        target_y = int(1 * cell_size)
        target_w = int((self.grid_cols - 2) * cell_size)
        target_h = int((self.grid_rows - 2) * cell_size)

        sx = target_w / float(w)
        sy = target_h / float(h)
        sx = float(np.clip(sx, 0.85, 1.20))
        sy = float(np.clip(sy, 0.85, 1.20))

        tx = float(target_x - (x * sx))
        ty = float(target_y - (y * sy))
        M = np.array([[sx, 0.0, tx], [0.0, sy, ty]], dtype=np.float32)

        out_w = map_roi_rectified.shape[1]
        out_h = map_roi_rectified.shape[0]
        map_norm = cv2.warpAffine(map_roi_rectified, M, (out_w, out_h), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0))
        if wall_mask_rectified is None:
            return map_norm, None
        wall_norm = cv2.warpAffine(wall_mask_rectified, M, (out_w, out_h), flags=cv2.INTER_NEAREST, borderValue=0)
        return map_norm, wall_norm

    def _order_quad_points(self, pts):
        pts = np.asarray(pts, dtype="float32").reshape(4, 2)
        s = pts.sum(axis=1)
        diff = np.diff(pts, axis=1).reshape(-1)
        tl = pts[np.argmin(s)]
        br = pts[np.argmax(s)]
        tr = pts[np.argmin(diff)]
        bl = pts[np.argmax(diff)]
        return np.array([tl, tr, br, bl], dtype="float32")

    def _compute_wall_mask_for_alignment(self, hsv_image, mask_blue):
        wall_mask = cv2.inRange(hsv_image, np.array([0, 0, 20]), np.array([179, 90, 240]))
        wall_mask = cv2.bitwise_and(wall_mask, cv2.bitwise_not(mask_blue))
        wall_mask = cv2.morphologyEx(wall_mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        wall_mask = cv2.morphologyEx(wall_mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        return wall_mask

    def _contour_to_quad(self, contour):
        if contour is None or len(contour) < 4:
            return None

        hull = cv2.convexHull(contour)
        epsilon = 0.02 * cv2.arcLength(hull, True)
        approx = cv2.approxPolyDP(hull, epsilon, True)
        if len(approx) == 4:
            return self._order_quad_points(approx.reshape(4, 2))

        rect_box = cv2.minAreaRect(contour)
        box = cv2.boxPoints(rect_box)
        return self._order_quad_points(box)

    def _scale_quad_about_center(self, quad, scale, img_shape_hw):
        quad = np.asarray(quad, dtype="float32").reshape(4, 2)
        center = quad.mean(axis=0)
        scaled = (quad - center) * float(scale) + center
        h, w = img_shape_hw
        scaled[:, 0] = np.clip(scaled[:, 0], 0, w - 1)
        scaled[:, 1] = np.clip(scaled[:, 1], 0, h - 1)
        return scaled.astype("float32")

    def _warp_from_inner_floor_quad(self, left_half, inner_floor_quad, wall_mask, cell_size):
        target_w = int(12 * cell_size)
        target_h = int(16 * cell_size)

        pad = 1 * cell_size
        inner_w = 10 * cell_size
        inner_h = 14 * cell_size
        dst_pts = np.array(
            [
                [pad, pad],
                [pad + inner_w, pad],
                [pad + inner_w, pad + inner_h],
                [pad, pad + inner_h],
            ],
            dtype="float32",
        )

        M = cv2.getPerspectiveTransform(inner_floor_quad, dst_pts)
        warped = cv2.warpPerspective(left_half, M, (target_w, target_h), borderValue=(0, 0, 0))
        map_roi_rectified = cv2.rotate(warped, cv2.ROTATE_90_COUNTERCLOCKWISE)

        wall_warped = cv2.warpPerspective(wall_mask, M, (target_w, target_h), flags=cv2.INTER_NEAREST, borderValue=0)
        wall_mask_rectified = cv2.rotate(wall_warped, cv2.ROTATE_90_COUNTERCLOCKWISE)
        return map_roi_rectified, wall_mask_rectified

    def _refine_inner_floor_quad_scale(self, left_half, inner_floor_quad, wall_mask, cell_size):
        map_roi_rectified, _ = self._warp_from_inner_floor_quad(left_half, inner_floor_quad, wall_mask, cell_size)
        hsv_roi = cv2.cvtColor(map_roi_rectified, cv2.COLOR_BGR2HSV)

        mask_blue = self.get_color_mask(hsv_roi, "blue")
        contours, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        scale_from_blue = 1.0
        if contours:
            c = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(c)
            target_w_px = (self.grid_cols - 2) * cell_size
            target_h_px = (self.grid_rows - 2) * cell_size
            if w > 10 and h > 10:
                scale_w = target_w_px / float(w)
                scale_h = target_h_px / float(h)
                scale_from_blue = max(scale_w, scale_h)

        elem_sizes = []
        for name in ("yellow", "purple"):
            mask = self.get_color_mask(hsv_roi, name)
            cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cs:
                if cv2.contourArea(c) < 40:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                elem_sizes.append(float(max(w, h)))

        scale_from_elems = 1.0
        if elem_sizes:
            med = float(np.median(np.array(elem_sizes, dtype=np.float32)))
            ratio = med / float(cell_size)
            target_ratio = 1.0
            if ratio > 1e-6:
                scale_from_elems = target_ratio / ratio

        if elem_sizes:
            scale = (0.45 * scale_from_blue) + (0.55 * scale_from_elems)
        else:
            scale = scale_from_blue

        scale = float(np.clip(scale, 0.90, 1.18))
        if abs(scale - 1.0) < 0.03:
            return inner_floor_quad

        return self._scale_quad_about_center(inner_floor_quad, scale, left_half.shape[:2])

    def _find_inner_floor_quad_by_wall_ring(self, mask_blue, hsv_image, min_area):
        wall_mask = self._compute_wall_mask_for_alignment(hsv_image, mask_blue)
        contours, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, wall_mask, None

        best_contour = None
        best_score = 0.0

        ring_outer_kernel = np.ones((9, 9), np.uint8)
        ring_inner_kernel = np.ones((13, 13), np.uint8)

        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area:
                continue

            contour_mask = np.zeros(mask_blue.shape[:2], dtype=np.uint8)
            cv2.drawContours(contour_mask, [c], -1, 255, thickness=-1)

            ring_outer = cv2.dilate(contour_mask, ring_outer_kernel, iterations=1)
            ring_inner = cv2.erode(contour_mask, ring_inner_kernel, iterations=1)
            ring = cv2.bitwise_and(ring_outer, cv2.bitwise_not(ring_inner))

            ring_area = cv2.countNonZero(ring)
            if ring_area < 200:
                continue

            ring_wall = cv2.countNonZero(cv2.bitwise_and(wall_mask, ring))
            ring_wall_ratio = ring_wall / float(ring_area)

            score = area * (ring_wall_ratio ** 2)
            if score > best_score:
                best_score = score
                best_contour = c

        if best_contour is None:
            best_contour = max(contours, key=cv2.contourArea)

        contour_mask = np.zeros(mask_blue.shape[:2], dtype=np.uint8)
        cv2.drawContours(contour_mask, [best_contour], -1, 255, thickness=-1)

        original_area = cv2.countNonZero(contour_mask)
        shrink_candidates = [11, 7, 5] if mask_blue.shape[1] >= 640 else [7, 5, 3]

        inner_contour = best_contour
        for shrink_k in shrink_candidates:
            shrink_kernel = np.ones((shrink_k, shrink_k), np.uint8)
            inner_mask = cv2.erode(contour_mask, shrink_kernel, iterations=1)
            inner_area = cv2.countNonZero(inner_mask)
            if original_area > 0 and inner_area < original_area * 0.70:
                continue

            inner_contours, _ = cv2.findContours(inner_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if inner_contours:
                inner_contour = max(inner_contours, key=cv2.contourArea)
                break

        quad = self._contour_to_quad(inner_contour)
        debug_rect = cv2.boundingRect(best_contour)
        return quad, wall_mask, debug_rect
        
    def preprocess(self, image, aggressive_wall=False):
        """
        Dynamically find the map area.
        The screen is split: Left is 2D Map, Right is First-Person View.
        Both have blue floors, but we ONLY want the Left Map.
        Strategy:
        1. Split image in half vertically.
        2. Only analyze the LEFT half for the Map Floor.
        3. Once the map floor is found in the left half, we expand/transform it.
        """
        h, w = image.shape[:2]
        
        # --- CRITICAL FIX: Only look at the LEFT half for map detection ---
        # The map is always on the left side of the split screen.
        # Increase split width slightly to ensure we capture the full wall separating the views
        w_split = int(w * 0.60) 
        left_half = image[:, :w_split]
        
        # 1. Blur to reduce noise
        blurred = cv2.GaussianBlur(left_half, (5, 5), 0)
        
        # 2. Convert to HSV
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        
        # 3. Detect Blue Floor (High Saturation Blue)
        # Using the class's predefined blue range
        mask_blue = self.get_color_mask(hsv, 'blue')
        
        # Clean up mask (close holes)
        # Dynamic kernel size based on image width
        k_size = 3 if w < 640 else 7
        kernel = np.ones((k_size, k_size), np.uint8)
        mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_CLOSE, kernel)
        mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_OPEN, kernel)

        wall_rect, wall_mask = self.find_map_quad_by_walls(hsv, mask_blue, aggressive_wall)
        if wall_rect is not None:
            cell_size = 45
            target_w = int(12 * cell_size)
            target_h = int(16 * cell_size)
            dst_pts = np.array([[0, 0], [target_w, 0], [target_w, target_h], [0, target_h]], dtype="float32")
            M = cv2.getPerspectiveTransform(wall_rect, dst_pts)
            warped = cv2.warpPerspective(left_half, M, (target_w, target_h), borderValue=(0, 0, 0))
            map_roi_rectified = cv2.rotate(warped, cv2.ROTATE_90_COUNTERCLOCKWISE)
            wall_warped = cv2.warpPerspective(wall_mask, M, (target_w, target_h), flags=cv2.INTER_NEAREST, borderValue=0)
            wall_mask_rectified = cv2.rotate(wall_warped, cv2.ROTATE_90_COUNTERCLOCKWISE)

            map_roi_rectified, wall_mask_rectified = self._normalize_rectified_map_by_blue_floor(
                map_roi_rectified, wall_mask_rectified, cell_size
            )

            hsv_roi = cv2.cvtColor(map_roi_rectified, cv2.COLOR_BGR2HSV)
            h_c, s_c, v_c = cv2.split(hsv_roi)
            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
            v_clahe = clahe.apply(v_c)
            hsv_clahe = cv2.merge((h_c, s_c, v_clahe))
            processed_roi = cv2.cvtColor(hsv_clahe, cv2.COLOR_HSV2BGR)

            debug_rect = cv2.boundingRect(np.int32(wall_rect))
            return map_roi_rectified, processed_roi, {'mask': wall_mask, 'rect': debug_rect, 'wall_mask_rectified': wall_mask_rectified}
        
        min_blue_area = h * w_split * 0.005
        inner_floor_quad, wall_mask, debug_rect = self._find_inner_floor_quad_by_wall_ring(
            mask_blue=mask_blue,
            hsv_image=hsv,
            min_area=min_blue_area
        )

        if inner_floor_quad is not None:
            cell_size = 45
            inner_floor_quad = self._refine_inner_floor_quad_scale(left_half, inner_floor_quad, wall_mask, cell_size)
            map_roi_rectified, wall_mask_rectified = self._warp_from_inner_floor_quad(left_half, inner_floor_quad, wall_mask, cell_size)

            map_roi_rectified, wall_mask_rectified = self._normalize_rectified_map_by_blue_floor(
                map_roi_rectified, wall_mask_rectified, cell_size
            )

            hsv_roi = cv2.cvtColor(map_roi_rectified, cv2.COLOR_BGR2HSV)
            h_c, s_c, v_c = cv2.split(hsv_roi)
            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
            v_clahe = clahe.apply(v_c)
            hsv_clahe = cv2.merge((h_c, s_c, v_clahe))
            processed_roi = cv2.cvtColor(hsv_clahe, cv2.COLOR_HSV2BGR)

            return map_roi_rectified, processed_roi, {'mask': wall_mask, 'rect': debug_rect, 'wall_mask_rectified': wall_mask_rectified}

        # Fallback
        print("Warning: Auto-map detection failed (No Blue Floor). Using fallback.")
        return image, image, {'mask': mask_blue, 'rect': None}

    def find_map_quad_by_walls(self, hsv_image, mask_blue, aggressive=False):
        wall_mask = self._compute_wall_mask_for_alignment(hsv_image, mask_blue)

        contours, _ = cv2.findContours(wall_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, wall_mask

        img_h, img_w = hsv_image.shape[:2]
        min_area = img_h * img_w * (0.01 if aggressive else 0.02)

        best_rect = None
        best_score = 0.0

        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area:
                continue

            hull = cv2.convexHull(c)
            epsilon = 0.02 * cv2.arcLength(hull, True)
            approx = cv2.approxPolyDP(hull, epsilon, True)
            if len(approx) != 4:
                continue

            rect_box = cv2.minAreaRect(c)
            (rw, rh) = rect_box[1]
            if rw <= 1 or rh <= 1:
                continue

            rect_area = rw * rh
            rectangularity = area / rect_area if rect_area > 0 else 0.0
            if rectangularity < (0.28 if aggressive else 0.35):
                continue

            ratio = min(rw, rh) / max(rw, rh)
            if ratio < (0.33 if aggressive else 0.4):
                continue

            box = cv2.boxPoints(rect_box)
            box_i = np.int32(box)
            bx, by, bw, bh = cv2.boundingRect(box_i)
            x1 = max(0, bx)
            y1 = max(0, by)
            x2 = min(img_w, bx + bw)
            y2 = min(img_h, by + bh)
            if x2 <= x1 or y2 <= y1:
                continue

            blue_ratio = cv2.countNonZero(mask_blue[y1:y2, x1:x2]) / float((x2 - x1) * (y2 - y1))
            if blue_ratio < 0.05:
                continue

            box_mask = np.zeros((img_h, img_w), dtype=np.uint8)
            cv2.fillPoly(box_mask, [box_i], 255)
            ring = cv2.dilate(box_mask, np.ones((9, 9), np.uint8), iterations=1)
            inner = cv2.erode(box_mask, np.ones((13, 13), np.uint8), iterations=1)
            ring = cv2.bitwise_and(ring, cv2.bitwise_not(inner))

            ring_area = cv2.countNonZero(ring)
            if ring_area < 100:
                continue

            ring_wall = cv2.countNonZero(cv2.bitwise_and(wall_mask, ring))
            ring_wall_ratio = ring_wall / float(ring_area)
            if ring_wall_ratio < (0.12 if aggressive else 0.18):
                continue

            score = area * rectangularity
            if score > best_score:
                best_score = score
                best_rect = np.float32(box)

        if best_rect is None:
            return None, wall_mask

        pts = best_rect.reshape(4, 2)
        ordered = np.zeros((4, 2), dtype="float32")
        s = pts.sum(axis=1)
        ordered[0] = pts[np.argmin(s)]
        ordered[2] = pts[np.argmax(s)]
        diff = np.diff(pts, axis=1)
        ordered[1] = pts[np.argmin(diff)]
        ordered[3] = pts[np.argmax(diff)]
        return ordered, wall_mask

    def auto_crop_map_content(self, warped_img, cell_size):
        """
        Automatically finds the map content (non-black pixels) and crops/resizes it to the standard grid size.
        This removes the need for manual 'adj', 'offset_x', 'offset_y' tuning.
        """
        # 1. Create mask of non-black pixels
        # Use a low threshold to catch dark grey walls but exclude pure black background
        gray = cv2.cvtColor(warped_img, cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(gray, 10, 255, cv2.THRESH_BINARY)
        
        # 2. Find the largest contour (The Map)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            return warped_img # Failed to find map, return original
            
        c = max(contours, key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(c)
        
        # 3. Crop to the bounding box
        # Ensure we have a valid crop
        if w < 50 or h < 50:
            return warped_img
            
        # --- TIGHTEN CROP ---
        # The bounding box might include some 'glow' or 'shadow' or 'blue padding' around the walls.
        # We want to peel off this outer layer to hit the walls exactly.
        # Shrink the box by a small percentage (e.g. 3% on each side)
        margin_w = int(w * 0.03)
        margin_h = int(h * 0.03)
        
        x += margin_w
        y += margin_h
        w -= 2 * margin_w
        h -= 2 * margin_h
        
        # --- ASPECT RATIO ENFORCEMENT ---
        # The map is 12 units wide x 16 units high (before 90 deg rotation).
        # Target Aspect Ratio = 12 / 16 = 0.75
        # If the detected blob is too wide (ratio > 0.75), it likely includes the separator wall on the Right.
        # We should crop the excess width from the Right side.
        
        target_ratio = 12.0 / 16.0
        current_ratio = w / h
        
        if current_ratio > target_ratio:
            # Too wide. Reduce width.
            new_w = int(h * target_ratio)
            # Crop from the Left (keep Left, discard Right)
            w = new_w
        
        # Note: If current_ratio < target_ratio (Too Tall), we DO NOT crop Height.
        # Cropping Height risks removing Top/Bottom walls (which map to Left/Right in grid).
        # We accept the 'Too Tall' bounding box and let cv2.resize squash it to the correct aspect ratio.
        # This ensures we keep all vertical content (Original Top/Bottom walls).
            
        cropped = warped_img[y:y+h, x:x+w]
        
        # 4. Resize to standard grid size
        # Target: 12 cols x 16 rows (before rotation) -> 12*cell x 16*cell
        # Wait, the blue floor is 10x14. Walls add 1 cell on each side.
        # So total map is 12x16.
        # But 'warped_img' is oriented such that width corresponds to 'inner_w_cells' (10) direction
        # and height corresponds to 'inner_h_cells' (14) direction.
        # So we want to resize to 12*cell width, 16*cell height.
        
        target_w = int(12 * cell_size)
        target_h = int(16 * cell_size)
        
        resized = cv2.resize(cropped, (target_w, target_h), interpolation=cv2.INTER_LINEAR)
        
        return resized

    def get_color_mask(self, hsv_image, color_name):
        if color_name == 'red':
            mask1 = cv2.inRange(hsv_image, self.colors['red1'][0], self.colors['red1'][1])
            mask2 = cv2.inRange(hsv_image, self.colors['red2'][0], self.colors['red2'][1])
            mask = cv2.bitwise_or(mask1, mask2)
        else:
            lower, upper = self.colors[color_name]
            mask = cv2.inRange(hsv_image, lower, upper)
        
        # Morphological operations to clean up mask
        kernel = np.ones((3,3), np.uint8)
        if color_name == 'red':
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        else:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask

    def find_walls(self, hsv_image, known_masks):
        """
        Identify walls. 
        Strategy: Pixels that are NOT Floor, NOT Box, NOT Car/Bomb, but have sufficient brightness.
        """
        # 1. Create a mask of everything we've already identified
        combined_known = np.zeros(hsv_image.shape[:2], dtype=np.uint8)
        for mask in known_masks:
            combined_known = cv2.bitwise_or(combined_known, mask)
            
        # 2. Invert to get "Unknown"
        unknown = cv2.bitwise_not(combined_known)
        
        # 3. Filter out background (Black)
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([179, 255, 25])
        black_mask = cv2.inRange(hsv_image, lower_black, upper_black)
        
        # Wall candidate = Unknown AND NOT Black
        wall_candidate = cv2.bitwise_and(unknown, cv2.bitwise_not(black_mask))
        
        return wall_candidate

    def _snap_static_objects_to_cells(self, grid_map, masks, cell_w, cell_h, grid_off_x, grid_off_y):
        if not grid_map:
            return grid_map

        rows = len(grid_map)
        cols = len(grid_map[0])
        snap_types = ("yellow", "purple", "red")

        for r in range(rows):
            for c in range(cols):
                t, o = grid_map[r][c]
                if t in snap_types:
                    grid_map[r][c] = ("Floor", None)

        for t in snap_types:
            mask = masks.get(t)
            if mask is None:
                continue
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = float(cv2.contourArea(contour))
                min_area = float(cell_w * cell_h) * (0.06 if t == "red" else 0.12)
                if area < max(40.0, min_area):
                    continue
                x, y, w, h = cv2.boundingRect(contour)
                gx1 = (x / float(cell_w)) + float(grid_off_x)
                gy1 = (y / float(cell_h)) + float(grid_off_y)
                gx2 = ((x + w) / float(cell_w)) + float(grid_off_x)
                gy2 = ((y + h) / float(cell_h)) + float(grid_off_y)

                col0 = int(np.floor(gx1))
                row0 = int(np.floor(gy1))
                col1 = int(np.ceil(gx2)) - 1
                row1 = int(np.ceil(gy2)) - 1

                col0 = max(1, min(cols - 2, col0))
                col1 = max(1, min(cols - 2, col1))
                row0 = max(1, min(rows - 2, row0))
                row1 = max(1, min(rows - 2, row1))
                if col1 < col0 or row1 < row0:
                    continue

                contour_mask = np.zeros_like(mask)
                cv2.drawContours(contour_mask, [contour], -1, 255, thickness=-1)

                candidates = []
                ratios = []
                for rr in range(row0, row1 + 1):
                    for cc in range(col0, col1 + 1):
                        y1 = int((rr - grid_off_y) * cell_h)
                        y2 = int(((rr + 1) - grid_off_y) * cell_h)
                        x1 = int((cc - grid_off_x) * cell_w)
                        x2 = int(((cc + 1) - grid_off_x) * cell_w)
                        y1 = max(0, min(mask.shape[0], y1))
                        y2 = max(0, min(mask.shape[0], y2))
                        x1 = max(0, min(mask.shape[1], x1))
                        x2 = max(0, min(mask.shape[1], x2))
                        if y2 <= y1 or x2 <= x1:
                            continue

                        inter = int(cv2.countNonZero(contour_mask[y1:y2, x1:x2]))
                        if inter <= 0:
                            continue
                        ratio = inter / float((y2 - y1) * (x2 - x1))
                        candidates.append((rr, cc, ratio))
                        ratios.append(ratio)

                if not candidates:
                    continue

                max_ratio = float(max(ratios))
                thr = float(max(0.08, 0.40 * max_ratio))

                candidates.sort(key=lambda x: x[2], reverse=True)
                for rr, cc, ratio in candidates:
                    if ratio < thr:
                        continue
                    cell_type, _ = grid_map[rr][cc]
                    if cell_type != "Floor":
                        continue
                    grid_map[rr][cc] = (t, None)

        return grid_map

    def _draw_grid_overlay(self, display_img, grid_map, cell_w, cell_h, grid_off_x, grid_off_y):
        if not grid_map:
            return

        h, w = display_img.shape[:2]
        color_map = {
            'yellow': (0, 255, 255),
            'purple': (255, 0, 255),
            'red': (0, 0, 255),
            'Car': (0, 255, 0),
            'wall': (128, 128, 128),
            'Floor': (255, 0, 0)
        }
        symbol_map = {
            'wall': '#',
            'yellow': '$',
            'purple': '.',
            'red': '*',
            'Car': 'C',
            'cyan': '?',
            'green': '?'
        }

        for r in range(self.grid_rows):
            for c in range(self.grid_cols):
                cell_type, car_orientation = grid_map[r][c]

                y1 = int((r - grid_off_y) * cell_h)
                y2 = int(((r + 1) - grid_off_y) * cell_h)
                x1 = int((c - grid_off_x) * cell_w)
                x2 = int(((c + 1) - grid_off_x) * cell_w)
                y1 = max(0, min(h, y1))
                y2 = max(0, min(h, y2))
                x1 = max(0, min(w, x1))
                x2 = max(0, min(w, x2))
                if y2 <= y1:
                    y2 = min(h, y1 + 1)
                if x2 <= x1:
                    x2 = min(w, x1 + 1)

                draw_color = color_map.get(cell_type, (255, 255, 255))
                cv2.rectangle(display_img, (x1, y1), (x2, y2), draw_color, 1)

                if cell_type == "Floor":
                    continue

                label = symbol_map.get(cell_type, '?')
                if cell_type == "Car" and car_orientation:
                    label = f"C{car_orientation[0]}"

                text_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)[0]
                text_x = x1 + (x2 - x1 - text_size[0]) // 2
                text_y = y1 + (y2 - y1 + text_size[1]) // 2
                cv2.putText(display_img, label, (text_x, text_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
                cv2.putText(display_img, label, (text_x, text_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, draw_color, 2)

    def process_frame(self, original_img, save_map=False, _retry_aggressive=False):
        """
        Process a single frame (numpy array) and return the annotated image and map data.
        """
        self.last_car_state = None
        if original_img is None:
            return None, None

        map_roi, processed_img, debug_info = self.preprocess(original_img, aggressive_wall=_retry_aggressive)
        
        # --- Visualization Mode: Only Show Cropped Map ---
        if map_roi is None or map_roi.size == 0:
            return original_img, []

        display_img = map_roi.copy()
        
        # Use the PROCESSED ROI (CLAHE applied) for recognition
        # But we draw on the map_roi (Original Colors)
        
        hsv = cv2.cvtColor(processed_img, cv2.COLOR_BGR2HSV)
        
        h, w = processed_img.shape[:2]
        cell_h = h / self.grid_rows
        cell_w = w / self.grid_cols

        # 1. Get masks for all colors

        cell_w = w / self.grid_cols

        # 1. Get masks for all colors
        masks = {
            'blue': self.get_color_mask(hsv, 'blue'),
            'yellow': self.get_color_mask(hsv, 'yellow'),
            'purple': self.get_color_mask(hsv, 'purple'),
            'cyan': self.get_color_mask(hsv, 'cyan'),
            'green': self.get_color_mask(hsv, 'green'),
            'red': self.get_color_mask(hsv, 'red')
        }

        b, g, r = cv2.split(processed_img)
        h_ch, s_ch, v_ch = cv2.split(hsv)

        rg_diff = cv2.absdiff(r, g)
        yellow_rgb = cv2.inRange(r, 150, 255)
        yellow_rgb = cv2.bitwise_and(yellow_rgb, cv2.inRange(g, 150, 255))
        yellow_rgb = cv2.bitwise_and(yellow_rgb, cv2.inRange(b, 0, 180))
        yellow_rgb = cv2.bitwise_and(yellow_rgb, cv2.inRange(rg_diff, 0, 90))
        yellow_rgb = cv2.bitwise_and(yellow_rgb, cv2.inRange(s_ch, 80, 255))
        yellow_rgb = cv2.bitwise_and(yellow_rgb, cv2.inRange(v_ch, 90, 255))
        masks["yellow"] = cv2.bitwise_or(masks["yellow"], yellow_rgb)
        masks["yellow"] = cv2.morphologyEx(masks["yellow"], cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

        red_rgb = cv2.inRange(r, 175, 255)
        red_rgb = cv2.bitwise_and(red_rgb, cv2.inRange(g, 0, 125))
        red_rgb = cv2.bitwise_and(red_rgb, cv2.inRange(b, 0, 125))
        red_rgb = cv2.bitwise_and(red_rgb, cv2.inRange(s_ch, 130, 255))
        red_rgb = cv2.bitwise_and(red_rgb, cv2.inRange(v_ch, 80, 255))
        masks["red"] = cv2.bitwise_or(masks["red"], red_rgb)

        rb_diff = cv2.absdiff(r, b)
        purple_rgb = cv2.inRange(r, 120, 255)
        purple_rgb = cv2.bitwise_and(purple_rgb, cv2.inRange(b, 120, 255))
        purple_rgb = cv2.bitwise_and(purple_rgb, cv2.inRange(g, 0, 190))
        purple_rgb = cv2.bitwise_and(purple_rgb, cv2.inRange(rb_diff, 0, 90))
        masks["purple"] = cv2.bitwise_and(masks["purple"], purple_rgb)
        masks["purple"] = cv2.bitwise_and(masks["purple"], cv2.bitwise_not(masks["red"]))
        
        # Detect Walls
        known_masks_list = [masks['blue'], masks['yellow'], masks['purple'], masks['cyan'], masks['green'], masks['red']]
        wall_candidate = self.find_walls(hsv, known_masks_list)
        wall_from_align = None
        if isinstance(debug_info, dict):
            wall_from_align = debug_info.get('wall_mask_rectified')
        if wall_from_align is not None and wall_from_align.shape[:2] == wall_candidate.shape[:2]:
            masks['wall'] = cv2.bitwise_or(wall_candidate, wall_from_align)
        else:
            masks['wall'] = wall_candidate

        k = int(max(3, round(min(cell_w, cell_h) * 0.12)))
        blue_dilate = cv2.dilate(masks["blue"], np.ones((k, k), np.uint8), iterations=1)
        masks["wall"] = cv2.bitwise_and(masks["wall"], cv2.bitwise_not(blue_dilate))

        grid_off_x, grid_off_y = self._estimate_grid_offset_from_anchors(masks, cell_w, cell_h)

        # --- Global Car Detection for Precise Coordinates ---
        car_state = None
        mask_car = cv2.bitwise_or(masks['cyan'], masks['green'])
        M_car = cv2.moments(mask_car)
        
        if M_car["m00"] > 50: # Threshold to ensure car is present
            # Global Centroid
            cx_global = M_car["m10"] / M_car["m00"]
            cy_global = M_car["m01"] / M_car["m00"]
            
            # Convert to Continuous Grid Coordinates
            # Note: grid_rows=12, grid_cols=16 after rotation
            # x maps to cols, y maps to rows
            grid_x = (cx_global / cell_w) + grid_off_x
            grid_y = (cy_global / cell_h) + grid_off_y
            
            # Determine Orientation globally
            M_c = cv2.moments(masks['cyan'])
            M_g = cv2.moments(masks['green'])
            
            orientation = "Unknown"
            if M_c["m00"] > 10 and M_g["m00"] > 10:
                cx_head = M_c["m10"] / M_c["m00"]
                cy_head = M_c["m01"] / M_c["m00"]
                cx_body = M_g["m10"] / M_g["m00"]
                cy_body = M_g["m01"] / M_g["m00"]
                
                dx = cx_head - cx_body
                dy = cy_head - cy_body
                
                if abs(dx) > abs(dy):
                    orientation = "Right" if dx > 0 else "Left"
                else:
                    orientation = "Down" if dy > 0 else "Up"
            
            car_state = {
                'x': grid_x,
                'y': grid_y,
                'orientation': orientation,
                'pixel_center': (int(cx_global), int(cy_global))
            }

        grid_map = []

        for r in range(self.grid_rows):
            row_data = []
            for c in range(self.grid_cols):
                y1 = int((r - grid_off_y) * cell_h)
                y2 = int(((r + 1) - grid_off_y) * cell_h)
                x1 = int((c - grid_off_x) * cell_w)
                x2 = int(((c + 1) - grid_off_x) * cell_w)
                y1 = max(0, min(h, y1))
                y2 = max(0, min(h, y2))
                x1 = max(0, min(w, x1))
                x2 = max(0, min(w, x2))
                if y2 <= y1:
                    y2 = min(h, y1 + max(1, int(round(cell_h))))
                if x2 <= x1:
                    x2 = min(w, x1 + max(1, int(round(cell_w))))
                
                cell_roi_hsv = hsv[y1:y2, x1:x2]
                is_border = r == 0 or r == self.grid_rows - 1 or c == 0 or c == self.grid_cols - 1
                
                # Classification logic based on pixel count in cell
                max_pixels = 0
                cell_type = "Floor"
                
                # Check each color
                for name, mask in masks.items():
                    # Check only the CENTER of the cell to avoid overlap from tall objects in adjacent cells
                    # or perspective bleed.
                    # Crop inner 50% of the cell
                    if is_border and name == "wall":
                        cell_mask = mask[y1:y2, x1:x2]
                    else:
                        margin_x = int(cell_w * 0.25)
                        margin_y = int(cell_h * 0.25)
                        yy1 = max(y1, min(y2, y1 + margin_y))
                        yy2 = max(y1, min(y2, y2 - margin_y))
                        xx1 = max(x1, min(x2, x1 + margin_x))
                        xx2 = max(x1, min(x2, x2 - margin_x))
                        if yy2 <= yy1 or xx2 <= xx1:
                            cell_mask = mask[y1:y2, x1:x2]
                        else:
                            cell_mask = mask[yy1:yy2, xx1:xx2]
                    
                    pixel_count = cv2.countNonZero(cell_mask)
                    if pixel_count > max_pixels:
                        max_pixels = pixel_count
                        cell_type = name
                
                # Refine Car detection (Cyan + Green in same or adjacent cells)
                car_orientation = None
                if cell_type == 'cyan' or cell_type == 'green' or cell_type == 'Car':
                    cyan_mask_cell = masks['cyan'][y1:y2, x1:x2]
                    green_mask_cell = masks['green'][y1:y2, x1:x2]
                    
                    cyan_count = cv2.countNonZero(cyan_mask_cell)
                    green_count = cv2.countNonZero(green_mask_cell)
                    
                    if cyan_count > 20 and green_count > 20:
                        cell_type = "Car"
                        
                        # Calculate orientation
                        M_c = cv2.moments(cyan_mask_cell)
                        M_g = cv2.moments(green_mask_cell)
                        
                        if M_c["m00"] != 0 and M_g["m00"] != 0:
                            cx = int(M_c["m10"] / M_c["m00"])
                            cy = int(M_c["m01"] / M_c["m00"])
                            gx = int(M_g["m10"] / M_g["m00"])
                            gy = int(M_g["m01"] / M_g["m00"])
                            
                            # Vector from Green to Cyan (assuming Cyan is Front/Top)
                            dx = cx - gx
                            dy = cy - gy
                            
                            if abs(dx) > abs(dy):
                                car_orientation = "Right" if dx > 0 else "Left"
                            else:
                                car_orientation = "Down" if dy > 0 else "Up" # Image Y grows downwards
                    elif cyan_count > 50 or green_count > 50:
                          # If split across cells, we might see only one color strongly.
                          # But for grid map generation, we mark the dominant cell as Car
                          cell_type = "Car"

                if max_pixels < (cell_h * cell_w * 0.1): # Threshold for empty/floor
                    cell_type = "Floor"
                elif cell_type == "blue":
                    cell_type = "Floor"
                if _retry_aggressive and is_border:
                    cell_type = "wall"
                elif is_border:
                    wall_full = cv2.countNonZero(masks["wall"][y1:y2, x1:x2])
                    if wall_full > (cell_h * cell_w * 0.02):
                        cell_type = "wall"

                row_data.append((cell_type, car_orientation))

            grid_map.append(row_data)

        grid_map = self._snap_static_objects_to_cells(grid_map, masks, cell_w, cell_h, grid_off_x, grid_off_y)

        if not self.border_is_all_walls(grid_map) and not _retry_aggressive:
            return self.process_frame(original_img, save_map=save_map, _retry_aggressive=True)

        self._draw_grid_overlay(display_img, grid_map, cell_w, cell_h, grid_off_x, grid_off_y)

        # Draw grid lines for debugging
        for r in range(self.grid_rows + 1):
            y = int((r - grid_off_y) * cell_h)
            cv2.line(display_img, (0, y), (w, y), (50, 50, 50), 1)
        for c in range(self.grid_cols + 1):
            x = int((c - grid_off_x) * cell_w)
            cv2.line(display_img, (x, 0), (x, h), (50, 50, 50), 1)

        # Draw precise car position if detected
        if car_state:
            cx, cy = car_state['pixel_center']
            # Draw crosshair
            cv2.line(display_img, (cx - 10, cy), (cx + 10, cy), (0, 0, 255), 2)
            cv2.line(display_img, (cx, cy - 10), (cx, cy + 10), (0, 0, 255), 2)
            # Draw text
            coord_text = f"Pos: {car_state['x']:.2f}, {car_state['y']:.2f}"
            cv2.putText(display_img, coord_text, (cx + 15, cy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        if save_map:
             self.save_map_to_file(grid_map, car_state)

        self.last_car_state = car_state
        return display_img, grid_map

    def border_is_all_walls(self, grid_map):
        if not grid_map:
            return False
        rows = len(grid_map)
        cols = len(grid_map[0]) if rows > 0 else 0
        if rows != self.grid_rows or cols != self.grid_cols:
            return False

        for c in range(cols):
            if grid_map[0][c][0] != 'wall':
                return False
            if grid_map[rows - 1][c][0] != 'wall':
                return False

        for r in range(rows):
            if grid_map[r][0][0] != 'wall':
                return False
            if grid_map[r][cols - 1][0] != 'wall':
                return False

        return True

    def save_map_to_file(self, grid_map, car_state=None):
        # Character mapping based on user rules
        # Wall: #, Box: $, Dest: ., Bomb: *, Floor: -
        char_map = {
            'Floor': '-', 
            'wall': '#', 
            'yellow': '$', 
            'purple': '.', 
            'red': '*', 
            'Car': 'C' 
        }
        
        # print("\nRecognized Map (16x12):")
        map_str_lines = []
        car_info = []
        
        for r, row in enumerate(grid_map):
            line_chars = []
            for c, (cell, orientation) in enumerate(row):
                char = char_map.get(cell, '?')
                line_chars.append(char)
                if cell == 'Car':
                    car_info.append(f"Car at Row {r}, Col {c}, Facing: {orientation}")
            
            line_str = " ".join(line_chars)
            # print(line_str)
            map_str_lines.append("".join(line_chars).replace('C', '-')) # Assume Car is on Floor for map file
            
        if car_info:
             pass
            # print("\n" + "\n".join(car_info))
            
        # Save map.txt
        try:
            with open("map.txt", "w") as f:
                if car_state:
                    f.write(f"Car: {car_state['x']:.4f} {car_state['y']:.4f} {car_state['orientation']}\n")
                for line in map_str_lines:
                    f.write(line + "\n")
            # print("\nMap saved to map.txt (Car position replaced with '-')")
        except Exception:
            pass

    def detect_objects(self, image_path):
        original_img = cv2.imread(image_path)
        if original_img is None:
            print(f"Error: Could not load image from {image_path}")
            return

        display_img, grid_map = self.process_frame(original_img, save_map=True)
        
        # Print map to console for static analysis
        self.print_map_to_console(grid_map)
        
        # Save result
        output_path = "grid_result.png"
        cv2.imwrite(output_path, display_img)
        print(f"Grid result saved to {output_path}")

    def run_realtime(self, window_title="Game Window"):
        try:
            # Get the window using pygetwindow
            windows = gw.getWindowsWithTitle(window_title)
            if not windows:
                print(f"Error: Window '{window_title}' not found.")
                return
            
            # Pick the largest window to avoid tiny hidden/dummy windows
            game_window = max(windows, key=lambda w: w.width * w.height)
            # print(f"Found window: {game_window.title} at ({game_window.left}, {game_window.top}) size ({game_window.width}x{game_window.height})")
            
            # Ensure window is a reasonable size
            if game_window.width < 800 or game_window.height < 600:
                # print("Window is too small. Attempting to resize to 1024x768...")
                try:
                    game_window.resizeTo(1024, 768)
                    game_window.moveTo(100, 100)
                    time.sleep(0.5)
                except Exception as e:
                    # print(f"Warning: Could not resize/move window. Permission denied or window not responsive.")
                    # print(f"Details: {e}")
                    # print("Please manually resize the game window if needed.")
                    pass

            if game_window.isMinimized:
                # print("Window is minimized. Attempting to restore...")
                game_window.restore()
                time.sleep(1) # Wait for animation
            
            # Re-fetch window to get correct coordinates after restore
            # Note: pygetwindow object attributes might update automatically, but good to check.
            # If coordinates are still negative, it might be an issue.
            if game_window.left < -10000:
                print("Window seems to be hidden or minimized even after restore.")
                print("Please manually open and maximize/restore the Game Window.")
                return

            cv2.namedWindow("Real-time Vision", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("Real-time Vision", 720, 540)
            
            with mss.mss() as sct:
                # print("Starting real-time recognition. Press 'q' to quit.")
                last_print_time = time.time()
                while True:
                    # Update window geometry in case it moves
                    # Note: game_window.left/top might not auto-update if window moves, depends on pygetwindow backend
                    # Re-fetching might be safer but slower. Let's assume static or occasional re-fetch.
                    # For performance, we trust the object unless user reports issues.
                    
                    if not game_window.isActive:
                        try:
                            game_window.activate()
                        except:
                            pass

                    # Check if minimized again
                    if game_window.isMinimized:
                         # print("Window minimized. Pausing...")
                         time.sleep(1)
                         continue

                    # Define capture region
                    # Ensure width/height are positive
                    if game_window.width <= 0 or game_window.height <= 0:
                        continue
                        
                    region = {
                        "top": game_window.top, 
                        "left": game_window.left, 
                        "width": game_window.width, 
                        "height": game_window.height
                    }
                    
                    try:
                        # Capture screen
                        img_sct = sct.grab(region)
                        img = np.array(img_sct)
                        # Convert BGRA to BGR
                        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
                        
                        # Process frame
                        display_img, grid_map = self.process_frame(img, save_map=False)
                        car_state = self.last_car_state
                        
                        if display_img is not None:
                            cv2.imshow("Real-time Vision", display_img)
                            
                            # Periodically print the map (e.g., every 1 second)
                            if time.time() - last_print_time > 1.0:
                                self.print_map_to_console(grid_map, car_state)
                                self.save_map_to_file(grid_map, car_state) # Save to file as well
                                last_print_time = time.time()
                        
                        if cv2.waitKey(1) & 0xFF == ord('q'):
                            break
                    except Exception as capture_err:
                        # print(f"Capture error: {capture_err}")
                        time.sleep(1)
                        
            cv2.destroyAllWindows()
            
        except Exception as e:
            # print(f"An error occurred: {e}")
            pass

    def print_map_to_console(self, grid_map, car_state=None):
        if not grid_map: return
        
        # Clear screen (optional, but might flicker)
        # print("\033[H\033[J", end="") 
        
        print("\n--- Current Map ---")
        if car_state:
            print(f"Car Exact Position: ({car_state['x']:.2f}, {car_state['y']:.2f}) Facing: {car_state['orientation']}")
            
        char_map = {
            'Floor': '-', 
            'wall': '#', 
            'yellow': '$', 
            'purple': '.', 
            'red': '*', 
            'Car': 'C' 
        }
        for row in grid_map:
            line_chars = []
            for (cell, orientation) in row:
                char = char_map.get(cell, '?')
                if cell == 'Car': 
                    if orientation == 'Up': char = '^'
                    elif orientation == 'Down': char = 'v'
                    elif orientation == 'Left': char = '<'
                    elif orientation == 'Right': char = '>'
                    else: char = 'C'
                line_chars.append(char)
            print(" ".join(line_chars))
        print("-------------------")

    def draw_contours(self, img, mask, label, color):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            if cv2.contourArea(c) > 50: # Filter small noise
                x, y, w, h = cv2.boundingRect(c)
                cv2.rectangle(img, (x, y), (x+w, y+h), color, 2)
                cv2.putText(img, label, (x, y-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

if __name__ == "__main__":
    # argparse 是 Python 标准库，用于解析命令行参数。
    # 它允许脚本在运行时接收外部输入（如文件路径、开关选项），
    # 并自动生成帮助信息（--help）和错误提示，常用于构建可配置、可交互的命令行工具。
    # 导入命令行参数解析库
    import argparse
    # 创建解析器，设置程序描述
    parser = argparse.ArgumentParser(description="Smart Car Map Recognition")
    # 添加可选的位置参数：图片路径；nargs='?' 表示可传可不传
    parser.add_argument("image", nargs='?', help="Path to the image file")
    # 解析命令行参数
    args = parser.parse_args()

    # 实例化地图识别器
    recognizer = MapRecognizer()
    
    # 如果提供了图片路径，则进入单张图片检测模式
    if args.image:
        recognizer.detect_objects(args.image)
    else:
        # 否则默认进入实时识别模式，持续抓取窗口画面
        recognizer.run_realtime(window_title="Game Window")
        # print("Usage: python main.py <path_to_image>")
        # print("Example: python main.py game_screenshot.png")
