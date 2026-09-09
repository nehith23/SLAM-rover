import cv2
import numpy as np
import yaml

with open("c270_calibration.yaml") as f:
    calib = yaml.safe_load(f)

K = np.array(calib["camera_matrix"]["data"]).reshape(3, 3)
D = np.array(calib["distortion_coefficients"]["data"])

img = cv2.imread("calibration_captures/capture_01.png")  # pick one with the board near a frame edge
undistorted = cv2.undistort(img, K, D)

cv2.imwrite("undistort_check.png", undistorted)
cv2.imshow("Original", img)
cv2.imshow("Undistorted", undistorted)
cv2.waitKey(0)