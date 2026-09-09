"""
Camera calibration for the Logitech C270, standalone, no ROS required.
Run this on Windows (or anywhere) with just OpenCV installed.

Setup:
    pip install opencv-python numpy pyyaml

Usage:
    python calibrate_c270.py

Controls (in the live window):
    c  - capture the current frame (only works if corners are detected)
    q  - quit and run calibration on whatever's been captured

Before running: measure your checkerboard's actual square size on
the screen you're displaying it on, with calipers, and set SQUARE_SIZE_M
below. Different monitors render the same PNG at different physical sizes,
so don't reuse a number from a different screen.
"""

import cv2
import numpy as np
import yaml
import os
import sys

# ---- EDIT THESE TWO BEFORE RUNNING ----
BOARD_COLS = 9          # internal corners, horizontal (matches the 10x7-square pattern)
BOARD_ROWS = 6          # internal corners, vertical
SQUARE_SIZE_M = 0.04    # PLACEHOLDER. Replace with your calipered value, in meters.
# ----------------------------------------

CAMERA_INDEX = 1        # change if the C270 isn't the first camera Windows sees
MIN_CAPTURES = 15
OUTPUT_YAML = "c270_calibration.yaml"
CAPTURE_DIR = "calibration_captures"

def main():
    if SQUARE_SIZE_M == 0.04:
        print("WARNING: SQUARE_SIZE_M is still the placeholder 0.025. "
              "Caliper your actual on-screen square size and edit the script before trusting the result.\n")

    os.makedirs(CAPTURE_DIR, exist_ok=True)

    # 3D object points for one checkerboard view, Z=0 plane, in real-world units (meters)
    objp = np.zeros((BOARD_ROWS * BOARD_COLS, 3), np.float32)
    objp[:, :2] = np.mgrid[0:BOARD_COLS, 0:BOARD_ROWS].T.reshape(-1, 2) * SQUARE_SIZE_M

    objpoints = []  # 3D points, real world
    imgpoints = []  # 2D points, image plane

    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)  # CAP_DSHOW avoids slow default backend on Windows
    if not cap.isOpened():
        print(f"ERROR: could not open camera index {CAMERA_INDEX}. "
              f"Try a different index, or check the C270 shows up in Windows Camera app first.")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    gray_shape = None
    capture_count = 0

    print(f"Live view open. Move the board/camera to cover corners, edges, and center.")
    print(f"Press 'c' to capture when corners are detected (shown in color), 'q' to finish.\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Frame grab failed, check the camera connection.")
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray_shape = gray.shape[::-1]  # (width, height)

        found, corners = cv2.findChessboardCorners(
            gray, (BOARD_COLS, BOARD_ROWS),
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
        )

        display = frame.copy()
        if found:
            corners_refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            cv2.drawChessboardCorners(display, (BOARD_COLS, BOARD_ROWS), corners_refined, found)
        else:
            corners_refined = None

        cv2.putText(display, f"Captures: {capture_count}  (need {MIN_CAPTURES}+)",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 255, 0) if capture_count >= MIN_CAPTURES else (0, 165, 255), 2)
        cv2.putText(display, "Corners FOUND - press c to capture" if found else "No corners detected",
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 0) if found else (0, 0, 255), 2)

        cv2.imshow("C270 Calibration", display)
        key = cv2.waitKey(1) & 0xFF

        if key == ord('c') and found:
            objpoints.append(objp)
            imgpoints.append(corners_refined)
            capture_count += 1
            cv2.imwrite(os.path.join(CAPTURE_DIR, f"capture_{capture_count:02d}.png"), frame)
            print(f"Captured {capture_count}")
        elif key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

    if capture_count < MIN_CAPTURES:
        print(f"\nOnly {capture_count} captures, wanted at least {MIN_CAPTURES}. "
              f"Results below may be unreliable, consider re-running and capturing more varied angles.")

    if capture_count < 4:
        print("Not enough captures to calibrate at all. Exiting.")
        sys.exit(1)

    print("\nRunning calibration...")
    ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, gray_shape, None, None
    )

    print(f"\nReprojection error: {ret:.4f} pixels (want well under 1.0)")
    print(f"Camera matrix:\n{camera_matrix}")
    print(f"Distortion coefficients:\n{dist_coeffs}")

    # Write out in ROS camera_info YAML format, drop-in for your /calibration folder
    calib_data = {
        "image_width": gray_shape[0],
        "image_height": gray_shape[1],
        "camera_name": "c270",
        "camera_matrix": {
            "rows": 3, "cols": 3,
            "data": camera_matrix.flatten().tolist()
        },
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {
            "rows": 1, "cols": 5,
            "data": dist_coeffs.flatten().tolist()
        },
        "rectification_matrix": {
            "rows": 3, "cols": 3,
            "data": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        },
        "projection_matrix": {
            "rows": 3, "cols": 4,
            "data": camera_matrix.flatten().tolist()[:3] + [0.0] +
                    camera_matrix.flatten().tolist()[3:6] + [0.0] +
                    camera_matrix.flatten().tolist()[6:9] + [0.0]
        }
    }

    with open(OUTPUT_YAML, "w") as f:
        yaml.dump(calib_data, f, default_flow_style=False)

    print(f"\nSaved {OUTPUT_YAML}. Reprojection error {ret:.4f}px, "
          f"{'looks reasonable' if ret < 1.0 else 'is high, recapture with more angle/distance variety before trusting this'}.")
    print(f"Raw captures saved in ./{CAPTURE_DIR}/ if you want to re-run calibration later without re-shooting.")


if __name__ == "__main__":
    main()
