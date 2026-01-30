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

# Create required directories
os.makedirs('real/depth_images', exist_ok=True)
os.makedirs('depth_images', exist_ok=True)

np.set_printoptions(threshold=np.inf)

# Check if RealSense device is available
ctx = rs.context()
devices = ctx.query_devices()
if len(devices) == 0:
    print("No RealSense device detected!")
    exit(1)

pipeline = rs.pipeline()  #定义流程pipeline
config = rs.config()   #定义配置config

# Try to get available streams first
try:
    config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)  #配置depth流
    config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)   #配置color流
    profile = pipeline.start(config)  #流程开始
    print("Camera initialized successfully!")
except Exception as e:
    print(f"Failed to start camera with 1280x720, trying 640x480: {e}")
    try:
        config = rs.config()
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        profile = pipeline.start(config)
        print("Camera initialized with 640x480!")
    except Exception as e2:
        print(f"Failed to initialize camera: {e2}")
        exit(1)
align_to = rs.stream.color  #与color流对齐
align = rs.align(align_to)

def get_aligned_images_once():
    # Wait for frames with timeout handling
    try:
        frames = pipeline.wait_for_frames(timeout_ms=10000)  #等待获取图像帧，增加超时时间
    except RuntimeError as e:
        print(f"Frame timeout: {e}")
        return None
    
    aligned_frames = align.process(frames)  #获取对齐帧
    aligned_depth_frame = aligned_frames.get_depth_frame()  #获取对齐帧中的depth帧
    color_frame = aligned_frames.get_color_frame()   #获取对齐帧中的color帧

    if not aligned_depth_frame or not color_frame:
        print("Failed to get valid frames")
        return None

    ############### 相机参数的获取 #######################
    intr = color_frame.profile.as_video_stream_profile().intrinsics   #获取相机内参
    depth_intrin = aligned_depth_frame.profile.as_video_stream_profile().intrinsics  #获取深度参数（像素坐标系转相机坐标系会用到）
    camera_parameters = {'fx': intr.fx, 'fy': intr.fy,
                         'ppx': intr.ppx, 'ppy': intr.ppy,
                         'height': intr.height, 'width': intr.width,
                         'depth_scale': profile.get_device().first_depth_sensor().get_depth_scale()
                         }
    # 保存内参到本地
    with open('./intrinsics.json', 'w') as fp:
        json.dump(camera_parameters, fp)
    #######################################################
    
    print(aligned_depth_frame.get_data())
    np.savetxt('depth_get_data_array.txt', np.array(aligned_depth_frame.get_data()), delimiter=',', fmt='%d')
    depth_image = np.asanyarray(aligned_depth_frame.get_data())  #深度图（默认16位）
    depth_image_8bit = cv2.convertScaleAbs(depth_image, alpha=0.03)  #深度图（8位）
    color_image = np.asanyarray(color_frame.get_data())  # RGB图
    
    #返回相机内参、深度参数、彩色图、深度图、齐帧中的depth帧
    return intr, depth_intrin, color_image, depth_image, aligned_depth_frame

def get_aligned_images():
    # Warm up the camera by taking several frames
    for _ in range(5):
        result = get_aligned_images_once()
        if result is None:
            print("Failed to get frames during warmup, continuing...")
            continue
        time.sleep(0.1)
    
    # Get the final frame
    return get_aligned_images_once()

if __name__ == "__main__":
    while True:
        result = get_aligned_images() #获取对齐的图像与相机内参
        if result is None:
            print("Failed to get frames, retrying...")
            time.sleep(1)
            continue
            
        intr, depth_intrin, rgb, depth, aligned_depth_frame = result
        cv2.imshow('RGB Image', rgb)
        cv2.waitKey(1)
        
        now = datetime.datetime.now()
        max_depth = np.max(depth)
        if max_depth > 0:
            # Normalize depth to 0-255 range
            depth_normalized = (depth.astype(float) / max_depth * 255.0).astype(np.uint8)
        else:
            depth_normalized = depth.astype(np.uint8)

        depth_image = Image.fromarray(depth_normalized)
        depth_image.save(f'real/depth_images/{now}.png')
        np.savetxt(f'depth_images/depth_{now}.txt', depth_normalized, delimiter=',', fmt='%d')
        
        print(f"Max depth: {max_depth}")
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
