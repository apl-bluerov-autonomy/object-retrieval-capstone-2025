import cv2
import numpy as np
# import json
import pickle
import glob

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

    image_files = glob.glob('/home/bella_99/opencv_projects/mkv_pic/*.png')
    # if image_files:
    #     print("images found in the specified directory")
    #     return None
    all_charuco_ids = []
    all_charuco_corners = []
    imgSize = None
    
    # loop over images and extraction of corners
    for image_file in image_files:
        image = cv2.imread(image_file)
        # print(f"Image shape: {image.shape}")
        # image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if imgSize is None:
            imgSize = image.shape[:2][::-1] # (width, height)
            # print("image size: {imgSize}")
            print(f"Image shape: {image.shape}")
        image_copy = image.copy()
        
        marker_corners, marker_ids, rejectedCandidates = detector.detectMarkers(image)
        if marker_corners is None:
            print(f"No markers detected in {image_file}")
            continue
        if marker_ids is not None:
            print(f"Detected {len(marker_ids)} markers in {image_file}")
        else:
            print(f"No markers detected in {image_file}")
            continue
    
        # if len(marker_corners) > 0:
        #     print("marker corners detected " + str(len(marker_corners)))
        #     print("marker ids detected " + str(len(marker_ids)))
        #     cv2.aruco.drawDetectedMarkers(image_copy, marker_corners, marker_ids)
        #     # verified that the marker corners were detected correctly, a copy of the image with the markers drawn on it is saved
        #     cv2.imwrite(f'/home/bella_99/opencv_projects/corners_image.jpg', image_copy)
        if len(marker_ids) > 0: # if at least one marker is detected
            # print(f"Image shape: {image.shape} | Min: {image.min()} | Max: {image.max()}") # confirmed the image shape is correct.
            ret, charucoCorners, charucoIds = cv2.aruco.interpolateCornersCharuco(marker_corners, marker_ids, image, board)
            print(f"Interpolation return value: {ret}")
            # print(f"Charuco corners: {charucoCorners}")
            # print(f"Charuco IDs: {charucoIds}")

            # if charucoIds is not None and len(charucoCorners) > 3:
            #     all_charuco_corners.append(charucoCorners)
            #     all_charuco_ids.append(charucoIds)

            if ret and charucoIds is not None and charucoCorners is not None:
                if len(charucoCorners) > 3:
                    if (len(charucoIds) == len(charucoCorners)):
                        all_charuco_corners.append(charucoCorners)
                        all_charuco_ids.append(charucoIds)
                else:
                    print(f"skipped frame: {len(charucoCorners)} corners, {len(charucoIds)} ids")

            # print(f"Charuco corners: {len(charucoCorners)} | Charuco IDs: {len(charucoIds)}")
            
    # calibrate the camera
    result, mtx, dist, rvecs, tvecs = cv2.aruco.calibrateCameraCharuco(all_charuco_corners, all_charuco_ids, board, imgSize, None, None)
    return mtx, dist


mtx, dist = get_calibration_parameters()
print(mtx)



# save the camera parameter
with open('/home/bella_99/opencv_projects/ROVcamera_params_new.pkl', 'wb') as f:
    pickle.dump((mtx, dist), f)




# image_filess = glob.glob('/home/bella_99/opencv_projects/charuco_calibration_images/*.png')
# try to undistort all images
# for image_file in image_filess:
#     img = cv2.imread(image_file)
#     undistorted_img = cv2.undistort(img, mtx, dist)
#     cv2.imshow("Original", img)
#     cv2.imshow("Undistorted", undistorted_img)
#     cv2.waitKey(0)

# cv2.destroyAllWindows()



# k matrix from the wrong calibration
# [[1.58330169e+03 0.00000000e+00 1.46465826e+03]
#  [0.00000000e+00 1.59320490e+03 6.04904241e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]

# newly calibrated k matrix (from folder pic)
# [[1.37288730e+03 0.00000000e+00 9.86457746e+02]
#  [0.00000000e+00 1.41256258e+03 5.02148281e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]

# frame.shape = 1920x1080
# [[1372.89     0     986.46] --> Cx, Cy almost half of the w and h
#  [   0     1412.56  502.15]
#  [   0        0       1  ]]


# k matrix from the mvk --> frames (from folder p pics)
# [[1.05497870e+03 0.00000000e+00 9.78581923e+02]
#  [0.00000000e+00 1.06071597e+03 4.01090627e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]