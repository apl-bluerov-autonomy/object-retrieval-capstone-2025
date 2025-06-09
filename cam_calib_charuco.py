""" BlueROV2 camera calibration using a ChArUco board and ArUco markers
    Calibration parameters are used in the vision_full_function_classed.py

"""

import cv2
import numpy as np
import pickle
import glob
import os

ARUCO_DICT = cv2.aruco.DICT_4X4_1000  # Dictionary ID
SQUARES_VERTICALLY = 8               # Number of squares vertically (rows)
SQUARES_HORIZONTALLY = 11             # Number of squares horizontally (cols)
SQUARE_LENGTH = 0.045               # Square side length  (45.0 in mm)
MARKER_LENGTH =  0.03375          # ArUco marker side length  (0.75 * 45 = 33.75 in mm) 
# MARGIN_PX = 20                       # Margins size (in pixels)

def get_calibration_parameters():
    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    board = cv2.aruco.CharucoBoard((SQUARES_HORIZONTALLY, SQUARES_VERTICALLY), SQUARE_LENGTH, MARKER_LENGTH, dictionary)
    board.setLegacyPattern(True)
    params = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(dictionary, params)
    print(f"Board size: {board.getChessboardSize()} | Square length: {board.getSquareLength()} | Marker length: {board.getMarkerLength()}")

    image_files = glob.glob('/home/bella_99/opencv_projects/p/*.png')
    # if image_files:
    #     print("images found in the specified directory")
    #     return None
    all_charuco_ids = []
    all_charuco_corners = []
    imgSize = None
    
    directory_marked_board = '/home/bella_99/opencv_projects/board_marked'
    os.makedirs(directory_marked_board, exist_ok=True)

    # Loop over images and extraction of corners
    for image_file in image_files:
        image = cv2.imread(image_file)
        if imgSize is None:
            imgSize = image.shape[:2][::-1] # (width, height)
            # print("image size: {imgSize}")
            print(f"Image shape: {image.shape}")
        
        marker_corners, marker_ids, rejectedCandidates = detector.detectMarkers(image)
        
        if len(marker_ids) > 0 and len(marker_corners) > 0: # if at least one marker is detected
            ret, charucoCorners, charucoIds = cv2.aruco.interpolateCornersCharuco(marker_corners, marker_ids, image, board)

            if ret and charucoIds is not None and charucoCorners is not None:
                if len(charucoCorners) > 3:
                    if (len(charucoIds) == len(charucoCorners)): # Has to be equal
                        all_charuco_corners.append(charucoCorners)
                        all_charuco_ids.append(charucoIds)
                        print(f"Detected {len(charucoCorners)} corners in {image_file}")
                else:
                    print(f"skipped frame with: {len(charucoCorners)} corners, {len(charucoIds)} ids")
        else:
            print(f"No markers detected in {image_file}")

    # Calibrate the camera
    result, mtx, dist, rvecs, tvecs = cv2.aruco.calibrateCameraCharuco(all_charuco_corners, all_charuco_ids, board, imgSize, None, None)
    return mtx, dist


mtx, dist = get_calibration_parameters()

# Save the camera parameter in a pickle file
with open('/home/bella_99/opencv_projects/ROVcamera_params_4_26.pkl', 'wb') as f:
    pickle.dump((mtx, dist), f)





""" Below are different k matrices obtained from different calibration runs"""

# resolution: 1920x1080 

# k matrix getting from using a wrong frame resolution
# [[1.58330169e+03 0.00000000e+00 1.46465826e+03]
#  [0.00000000e+00 1.59320490e+03 6.04904241e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]

# newly calibrated k matrix (with less angles covered) # This gives a better test result
# [[1.37288730e+03 0.00000000e+00 9.86457746e+02]
#  [0.00000000e+00 1.41256258e+03 5.02148281e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]
# distortion coeff: [[-0.03403548  0.00099986  0.00067225 -0.01853324  0.40228982]]

# k matrix from the mvk --> frames (less frames used)
# [[1.05497870e+03 0.00000000e+00 9.78581923e+02]
#  [0.00000000e+00 1.06071597e+03 4.01090627e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]

# more frames fed in, more angles covered
# [[1.19686066e+03 0.00000000e+00 9.71754401e+02]
#  [0.00000000e+00 1.19244595e+03 4.37398843e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]
# [[ 0.05704548  0.08353141  0.00254533 -0.00572304 -0.07890288]]