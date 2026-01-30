# -*- coding: utf-8 -*-
import pyrealsense2 as rs
import numpy as np
import cv2
import json
from PIL import Image
import torch 
import cv2
import time
import open3d as o3d
import datetime
import os

np.set_printoptions(threshold=np.inf)

# Initialize two pipelines for two cameras
pipeline1 = rs.pipeline()  #定义流程pipeline1
pipeline2 = rs.pipeline()  #定义流程pipeline2
config1 = rs.config()   #定义配置config1
config2 = rs.config()   #定义配置config2

# Configure first camera
config1.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)  #配置depth流
config1.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)   #配置color流

# Configure second camera  
config2.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)  #配置depth流
config2.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)   #配置color流

# Get connected devices and assign specific devices to pipelines
ctx = rs.context()
devices = ctx.query_devices()
print(f"Found {len(devices)} RealSense device(s)")

if len(devices) < 2:
    print(f"Only {len(devices)} RealSense device(s) found. Need at least 2 cameras.")
    print("Available devices:")
    for i, device in enumerate(devices):
        print(f"  Device {i}: {device.get_info(rs.camera_info.name)} (Serial: {device.get_info(rs.camera_info.serial_number)})")
    exit(1)

# Print available devices
for i, device in enumerate(devices):
    print(f"Device {i}: {device.get_info(rs.camera_info.name)} (Serial: {device.get_info(rs.camera_info.serial_number)})")

# Enable specific devices for each pipeline
serial1 = devices[0].get_info(rs.camera_info.serial_number)
serial2 = devices[1].get_info(rs.camera_info.serial_number)

print(f"Configuring camera 1 with serial: {serial1}")
print(f"Configuring camera 2 with serial: {serial2}")

config1.enable_device(serial1)
config2.enable_device(serial2)

try:
    profile1 = pipeline1.start(config1)  #流程开始
    print("Camera 1 started successfully")
except Exception as e:
    print(f"Failed to start camera 1: {e}")
    print("Trying alternative approach without explicit device assignment...")
    
    # Alternative approach: start pipelines without device assignment
    config1_alt = rs.config()
    config2_alt = rs.config()
    
    config1_alt.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    config1_alt.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    
    config2_alt.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    config2_alt.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    
    try:
        profile1 = pipeline1.start(config1_alt)
        profile2 = pipeline2.start(config2_alt)
        print("Both cameras started successfully with alternative method")
    except Exception as e2:
        print(f"Alternative method also failed: {e2}")
        exit(1)
else:
    try:
        profile2 = pipeline2.start(config2)  #流程开始
        print("Camera 2 started successfully")
    except Exception as e:
        print(f"Failed to start camera 2: {e}")
        pipeline1.stop()
        exit(1)

align_to = rs.stream.color  #与color流对齐
align1 = rs.align(align_to)
align2 = rs.align(align_to)

def get_aligned_images_once_camera1():
    frames = pipeline1.wait_for_frames()  #等待获取图像帧
    aligned_frames = align1.process(frames)  #获取对齐帧
    aligned_depth_frame = aligned_frames.get_depth_frame()  #获取对齐帧中的depth帧
    color_frame = aligned_frames.get_color_frame()   #获取对齐帧中的color帧

    ############### 相机参数的获取 #######################
    intr = color_frame.profile.as_video_stream_profile().intrinsics   #获取相机内参
    depth_intrin = aligned_depth_frame.profile.as_video_stream_profile().intrinsics  #获取深度参数（像素坐标系转相机坐标系会用到）
    camera_parameters = {'fx': intr.fx, 'fy': intr.fy,
                         'ppx': intr.ppx, 'ppy': intr.ppy,
                         'height': intr.height, 'width': intr.width,
                         'depth_scale': profile1.get_device().first_depth_sensor().get_depth_scale()
                         }
    # 保存内参到本地
    with open('./intrinsics_camera1.json', 'w') as fp:
        json.dump(camera_parameters, fp)
    #######################################################
    
    print(aligned_depth_frame.get_data())
    np.savetxt('depth_get_data_array_camera1.txt', np.array(aligned_depth_frame.get_data()), delimiter=',', fmt='%d')
    depth_image = np.asanyarray(aligned_depth_frame.get_data())  #深度图（默认16位）
    depth_image_8bit = cv2.convertScaleAbs(depth_image, alpha=0.03)  #深度图（8位）
    depth_image_3d = np.dstack((depth_image_8bit,depth_image_8bit,depth_image_8bit))  #3通道深度图
    color_image = np.asanyarray(color_frame.get_data())  # RGB图
    
    #返回相机内参、深度参数、彩色图、深度图、齐帧中的depth帧
    return intr, depth_intrin, color_image, depth_image, aligned_depth_frame

def get_aligned_images_once_camera2():
    frames = pipeline2.wait_for_frames()  #等待获取图像帧
    aligned_frames = align2.process(frames)  #获取对齐帧
    aligned_depth_frame = aligned_frames.get_depth_frame()  #获取对齐帧中的depth帧
    color_frame = aligned_frames.get_color_frame()   #获取对齐帧中的color帧

    ############### 相机参数的获取 #######################
    intr = color_frame.profile.as_video_stream_profile().intrinsics   #获取相机内参
    depth_intrin = aligned_depth_frame.profile.as_video_stream_profile().intrinsics  #获取深度参数（像素坐标系转相机坐标系会用到）
    camera_parameters = {'fx': intr.fx, 'fy': intr.fy,
                         'ppx': intr.ppx, 'ppy': intr.ppy,
                         'height': intr.height, 'width': intr.width,
                         'depth_scale': profile2.get_device().first_depth_sensor().get_depth_scale()
                         }
    # 保存内参到本地
    with open('./intrinsics_camera2.json', 'w') as fp:
        json.dump(camera_parameters, fp)
    #######################################################
    
    print(aligned_depth_frame.get_data())
    np.savetxt('depth_get_data_array_camera2.txt', np.array(aligned_depth_frame.get_data()), delimiter=',', fmt='%d')
    depth_image = np.asanyarray(aligned_depth_frame.get_data())  #深度图（默认16位）
    depth_image_8bit = cv2.convertScaleAbs(depth_image, alpha=0.03)  #深度图（8位）
    depth_image_3d = np.dstack((depth_image_8bit,depth_image_8bit,depth_image_8bit))  #3通道深度图
    color_image = np.asanyarray(color_frame.get_data())  # RGB图
    
    #返回相机内参、深度参数、彩色图、深度图、齐帧中的depth帧
    return intr, depth_intrin, color_image, depth_image, aligned_depth_frame

def get_aligned_images_camera1():
    for i in range(5):
        intr, depth_intrin, color_image, depth_image, aligned_depth_frame = get_aligned_images_once_camera1()
        time.sleep(0.1)
    return get_aligned_images_once_camera1()

def get_aligned_images_camera2():
    for i in range(5):
        intr, depth_intrin, color_image, depth_image, aligned_depth_frame = get_aligned_images_once_camera2()
        time.sleep(0.1)
    return get_aligned_images_once_camera2()

if __name__ == "__main__":
    now = datetime.datetime.now()
    root_data_dir = f"/mnt/home/Documents/synthesize_dataset/realsense_{now}"
    frame = 0
    while 1:
        # Get images from both cameras
        intr1, depth_intrin1, rgb1, depth1, aligned_depth_frame1 = get_aligned_images_camera1() #获取对齐的图像与相机内参
        intr2, depth_intrin2, rgb2, depth2, aligned_depth_frame2 = get_aligned_images_camera2() #获取对齐的图像与相机内参
        
        # Display images from both cameras
        # cv2.imshow('RGB Image Camera 1', rgb1)
        # cv2.imshow('RGB Image Camera 2', rgb2)
        
        
        os.makedirs(root_data_dir, exist_ok=True)
        os.makedirs(f"{root_data_dir}/camera1", exist_ok=True)
        os.makedirs(f"{root_data_dir}/camera2", exist_ok=True)
        cv2.imshow('RGB Image1', rgb1)
        cv2.imshow('RGB Image2', rgb2)
        cv2.imwrite(f'{root_data_dir}/camera1/{frame}.jpg', rgb1)
        cv2.imwrite(f'{root_data_dir}/camera2/{frame}.jpg', rgb2)

        key = cv2.waitKey(1)
        if key & 0xFF == ord('q') or key == 27:
            pipeline1.stop()
            pipeline2.stop()
            break
            
        # Process and save depth images from camera 1
        
        max_depth1 = depth1.max()
        if max_depth1 > 0:
            depth1_normalized = (depth1.astype(float) / max_depth1 * 255.0).astype(np.uint8)
            depth_image1 = Image.fromarray(depth1_normalized)
            depth_image1.save(f'real/depth_images/camera1_{now}.png')
            np.savetxt(f'depth_images/depth_camera1_{now}.txt', depth1_normalized, delimiter=',', fmt='%d')
        
        # Process and save depth images from camera 2
        max_depth2 = depth2.max()
        if max_depth2 > 0:
            depth2_normalized = (depth2.astype(float) / max_depth2 * 255.0).astype(np.uint8)
            depth_image2 = Image.fromarray(depth2_normalized)
            depth_image2.save(f'real/depth_images/camera2_{now}.png')
            np.savetxt(f'depth_images/depth_camera2_{now}.txt', depth2_normalized, delimiter=',', fmt='%d')
        
        frame += 1
        time.sleep(0.1)
    # while 1:
    #     intr, depth_intrin, rgb, depth, aligned_depth_frame = get_aligned_images() #获取对齐的图像与相机内参
    #     # 定义需要得到真实三维信息的像素点（x, y)，本例程以中心点为例
    #     print("============")
    #     print(aligned_depth_frame)
    #     # x = 640  
    #     # y = 380
    #     x=821
    #     y=569
    #     dis = aligned_depth_frame.get_distance(x, y)  #（x, y)点的真实深度值
    #     print("dis: ", dis)
    #     camera_coordinate = rs.rs2_deproject_pixel_to_point(depth_intrin, [x, y], dis)  #（x, y)点在相机坐标系下的真实值，为一个三维向量。其中camera_coordinate[2]仍为dis，camera_coordinate[0]和camera_coordinate[1]为相机坐标系下的xy真实距离。
    #     print(camera_coordinate)
        
    #     cv2.imshow('RGB image',rgb)  #显示彩色图像

    #     key = cv2.waitKey(1)
    #     # Press esc or 'q' to close the image window
    #     if key & 0xFF == ord('q') or key == 27:
    #         pipeline.stop()
    #         break
    # cv2.destroyAllWindows()
