#!/usr/bin/env python

'''

lab7pkg_pick_place/lab7_img.py

@brief: image processing for lab6, including template matching, image filtering, edge detection, contour detection, etc.
@author: Songjie Xiao
@date: Monday 2023/3/20

'''

#########################################################################
#
#  Lab 6-Image Processing
#  Main task is to pick and place all the blocks to your destination.
#  Camera is used to detect blocks. With image processing methods, 
#  robot is able to know the position, shape and orientation of the blocks.
#  Since block's position is based on image coordinate, what we should do
#  is to transform it into robot coordinate.
# 
#  In this lab, you only need to complete the image processing part.
#
#########################################################################

import cv2
import numpy as np
import math

class ImageProcess():
    def __init__(self):

        self.contours_elip = []
        self.contours_rect = []

    def template_process(self, img_path):

        # read image from img_path
        img_temp = cv2.imread(img_path)

        if img_temp is None:
            print('Template Image is None, Please check image path!')
            return
        
        img_copy = img_temp.copy()

        # Bilateral Filter smooths images while preserving edges,
        # by means of a nonlinear combination of nearby image values.
        # cv2.bilateralFilter(src, d, sigmaColor, sigmaSpace)
        # d - Diameter of each pixel neighborhood that is used during filtering.
        img_blur = cv2.bilateralFilter(img_copy, 19, 130, 30)

        # cv2.medianBlur() is used to reduce noise in the image
        img_blur = cv2.medianBlur(img_blur, 9)

        # cv2.cvtColor() is used to convert the image to grayscale
        img_gray = cv2.cvtColor(img_blur, cv2.COLOR_BGR2GRAY)

        # cv2.Sobel() is used to find the gradient of the image
        x_grid = cv2.Sobel(img_gray, cv2.CV_16SC1, 1, 0)
        y_grid = cv2.Sobel(img_gray, cv2.CV_16SC1, 0, 1)
        # cv2.Canny() is used to find the edges of the image
        img_canny = cv2.Canny(x_grid, y_grid, 30, 220)

        # split image into two parts, rectangle and ellipse
        weight, height = img_canny.shape
        img_rect = img_canny[:, :weight]
        img_elip = img_canny[:, weight:]

        # cv2.findContours to find contour
        # variable contours_1 stores all contours, each of which is composed of a series of pixel point 
        # For example: len(contours) contours[0] 
        # rectangle
        self.contours_rect, hierarchy = cv2.findContours(img_rect, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        # elipse
        self.contours_elip, hierarchy = cv2.findContours(img_elip, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        # Test code
        # cv2.imshow('canny image', img_canny)
        # cv2.waitKey()
        # cv2.destroyAllWindows()
        # print('contours_rect: ', self.contours_rect)
        # print('length of rectangle: ', len(self.contours_rect))
        # print('example of rectangle: ', self.contours_rect[0])
        # print('contours_elip: ', self.contours_elip)
        # print('length of ellipse: ', len(self.contours_elip))
        # print('example of ellipse: ', self.contours_elip[0])

    def image_process(self, img_path):

        # read image from img_path
        img_src = cv2.imread(img_path)

        if img_src is None:
            print('Source Image is None, Please check image path!')
            return
        
        img_copy = img_src.copy()

        ############## Your Code Start Here ##############
        # TODO: image process including filtering, edge detection, contour detection and so on.
        
        # Important: check contours and make sure the contour is available.
        # For one block, there will be 4 contours, 2 for rectangle or ellipse outside and 2 for arrow inside.
        # For one rectangle edge, there will be 2 contours in image resolution.
        # Tips: use cv2.contourArea(contour) as threshold to filter out the contour.

        # Apply bilateral filtering to reduce noise while preserving edges
        filtered_image = cv2.bilateralFilter(img_copy, 29, 70, 200)
        # Apply median blur for additional noise reduction
        filtered_image = cv2.medianBlur(filtered_image, 9)
        # Convert color image to grayscale
        gray_scale = cv2.cvtColor(filtered_image, cv2.COLOR_BGR2GRAY)
        # Compute horizontal gradient using Sobel operator
        sobel_x = cv2.Sobel(gray_scale, cv2.CV_16SC1, 1, 0)
        # Compute vertical gradient using Sobel operator
        sobel_y = cv2.Sobel(gray_scale, cv2.CV_16SC1, 0, 1)
        # Apply Canny edge detection with thresholds
        canny_edges = cv2.Canny(sobel_x, sobel_y, 30, 220)
        # Detect all contours in the edge image
        detected_contours, _ = cv2.findContours(canny_edges, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        # Identify indices of small contours to remove
        removal_indices = []
        area_threshold = 100
        for idx in range(len(detected_contours)):
            area = cv2.contourArea(detected_contours[idx])
            print(area)
            if area <= area_threshold:
                removal_indices.append(idx)
        # Convert tuple to list for modification
        contours = list(detected_contours)
        # Remove small contours in reverse order to maintain indices
        for idx in range(len(removal_indices)-1, -1, -1):
            del contours[removal_indices[idx]]
        # Convert back to tuple
        contours = tuple(contours)
        # Print filtered contour areas
        print("===================\n")
        for cnt in contours:
            print(cv2.contourArea(cnt))

        ############### Your Code End Here ###############

        # length of contours equals to 4 times the number of blocks
        print("length of contours: ", len(contours))

        ############## Your Code Start Here ##############
        # TODO: compute the center of contour and the angle of arrow,
        # as well as match shapes of your block
        center_value = []
        shape = [] # 0 represents rectangle while 1 represents ellipse
        theta = []
        for i in range(len(contours) // 2):
            if i % 2 == 0:
                ############## Your Code Start Here ##############
                # TODO: compute the center of external contour (rectangle/ellipse) and match shapes of your block
                # Tips: ret = cv2.matchShapes(contour1, contour2, 1, 0.0) 

                # cv2.circle(draw_img, (int(center_x), int(center_y)), 7, [0,0,255], -1)

                # Calculate image moments for centroid computation
                moment_data = cv2.moments(contours[i * 2])
                centroid_x = int(moment_data["m10"] / moment_data["m00"])
                centroid_y = int(moment_data["m01"] / moment_data["m00"])
                center_value.append([centroid_x, centroid_y])
                # Mark centroid with a red circle
                cv2.circle(img_copy, (centroid_x, centroid_y), 7, [0,0,255], -1)
                # Compare shape similarity with ellipse and rectangle templates
                ellipse_similarity = cv2.matchShapes(self.contours_elip[0], contours[2*i], 1, 0.0)
                rectangle_similarity = cv2.matchShapes(self.contours_rect[0], contours[2*i], 1, 0.0)
                # Determine shape: 1 for ellipse, 0 for rectangle
                if ellipse_similarity <= rectangle_similarity:
                    shape.append(1)
                else:
                    shape.append(0)

                ############### Your Code End Here ###############

            else:
                # compute the center of internal contour (arrow) and compute the angle of arrow
                N = cv2.moments(contours[i * 2])
                _center_x = int(N["m10"] / N["m00"])
                _center_y = int(N["m01"] / N["m00"])
                # draw a circle on the center point
                cv2.circle(img_copy, (int(_center_x), int(_center_y)), 7, [0,255,0], -1)

                ############## Your Code Start Here ##############
                # TODO: compute the angle of arrow
                # Tips: compute the distance between center point of external contour and every point of internal contour,
                # find the furthest point, then you can compute the angle.

                # cv2.line(draw_img, (_center_x, _center_y), (x, y), (128, 0, 0), 2)
                max_distance = 0
                furthest_x = 0
                furthest_y = 0

                # Helper function to calculate Euclidean distance
                def euclidean_dist(pt1, pt2):
                    dx = pt1[0] - pt2[0]
                    dy = pt1[1] - pt2[1]
                    return math.sqrt(dx*dx + dy*dy)

                # Find the point with maximum distance from external contour center
                external_center = center_value[i//2]
                for pt in contours[i*2]:
                    current_point = pt[0]
                    dist = euclidean_dist(current_point, external_center)
                    if dist > max_distance:
                        furthest_x = current_point[0]
                        furthest_y = current_point[1]
                        max_distance = dist
                # Draw line from arrow center to furthest point
                cv2.line(img_copy, (_center_x, _center_y), (furthest_x, furthest_y), (128, 0, 0), 2)
                # Calculate orientation angle using arctan2
                orientation = np.arctan2((furthest_y - _center_y) * 1.0, (furthest_x - _center_x) * 1.0)
                theta.append(orientation)

                ############### Your Code End Here ###############

        cv2.imshow('image with center and orientation', img_copy)
        cv2.waitKey()
        cv2.destroyAllWindows()

        return center_value, shape, theta

def coordinate_transform(center_cam, center_robot, center_snap):

    ############## Your Code Start Here ##############
    # TODO: transform camera coordinate to robot coordinate
    # a simple linear transformation is implemented refer to manual
    # Tip: center_value: [[Object1],[Object2],...]

    transformed_coords = []
    scale_factor = 1000.0

    # Calculate scaling ratios for coordinate transformation
    robot_x_diff = center_robot[1][0] - center_robot[0][0]
    robot_y_diff = center_robot[1][1] - center_robot[0][1]
    cam_x_diff = float(center_cam[1][1]) / scale_factor - float(center_cam[0][1]) / scale_factor
    cam_y_diff = float(center_cam[1][0]) / scale_factor - float(center_cam[0][0]) / scale_factor
    
    scale_x = robot_x_diff / cam_x_diff
    scale_y = robot_y_diff / cam_y_diff

    # Transform each point from camera to robot coordinates
    base_x = center_robot[0][0]
    base_y = center_robot[0][1]
    ref_cam_x = float(center_cam[0][1]) / scale_factor
    ref_cam_y = float(center_cam[0][0]) / scale_factor
    
    for cam_point in center_snap:
        cam_x_norm = float(cam_point[1]) / scale_factor - ref_cam_x
        cam_y_norm = float(cam_point[0]) / scale_factor - ref_cam_y
        robot_x = base_x + scale_x * cam_x_norm
        robot_y = base_y + scale_y * cam_y_norm
        transformed_coords.append((robot_x, robot_y))

    return transformed_coords

    ############### Your Code End Here ###############

def lab_imgproc(center_robot1, center_robot2):

    # init image path
    # template image for template matching of rectangle and ellipse
    path_template = r'../img/template.jpg'
    # two calibration images to calculate the image coordinate
    # with corresponding image coordinate and robot coordinate, 
    # a linear transformation between image coordinate and robot coordinate can be computed
    path_img_cali1 = r'../img/img_cali_1.bmp'
    path_img_cali2 = r'../img/img_cali_2.bmp'
    # snapshot image saved by your camera
    path_img_snap = r'../img/Lab7-image.bmp'

    # init ImageProcess class
    img_process = ImageProcess()

    # template process to get the contour of rectangle and ellipse
    img_process.template_process(path_template)

    # image process for calibration images to get the position of blocks
    center_cali1, shape_cali1, theta_cali1 = img_process.image_process(path_img_cali1)
    center_cali2, shape_cali2, theta_cali2 = img_process.image_process(path_img_cali2)

    # image process to get the shape, position and orientation of blocks
    center_snap, shape_snap, theta_snap = img_process.image_process(path_img_snap)

    # compute the coordinate of your blocks in robot coordinate system
    center_cam = []
    center_cam.append(center_cali1[0])
    center_cam.append(center_cali2[0])

    center_robot = []
    center_robot.append(center_robot1)
    center_robot.append(center_robot2)

    center_snap_robot = coordinate_transform(center_cam, center_robot, center_snap)

    return center_snap_robot, shape_snap, theta_snap

def main():

    path_template = "../img/template.jpg"
    # two calibration images to calculate the image coordinate
    # with corresponding image coordinate and robot coordinate, 
    # a linear transformation between image coordinate and robot coordinate can be computed
    path_img_cali1 = '../img/img_cali_1.bmp'
    path_img_cali2 = '../img/img_cali_2.bmp'
    # snapshot image saved by your camera
    path_img_snap = '../img/img_snap.bmp'

    # init ImageProcess class
    img_process = ImageProcess()

    # template process to get the contour of rectangle and ellipse
    img_process.template_process(path_template)

    # image process for calibration images to get the position of blocks
    center_cali1, shape_cali1, theta_cali1 = img_process.image_process(path_img_cali1)
    center_cali2, shape_cali2, theta_cali2 = img_process.image_process(path_img_cali2)

    # image process to get the shape, position and orientation of blocks
    center_snap, shape_snap, theta_snap = img_process.image_process(path_img_snap)


if __name__ == '__main__':
    main()
