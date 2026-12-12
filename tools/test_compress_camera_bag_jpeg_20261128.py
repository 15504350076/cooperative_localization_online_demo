#!/usr/bin/env python3
"""核对压缩后的帧数、Header、包记录时间、解码尺寸及非图像原始字节。"""
from pathlib import Path
import subprocess
import sys
import tempfile

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, Image, Imu

with tempfile.TemporaryDirectory() as folder:
    root = Path(folder)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(root/'source'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    writer.create_topic(rosbag2_py.TopicMetadata('/camera/image', 'sensor_msgs/msg/Image', 'cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata('/imu/raw', 'sensor_msgs/msg/Imu', 'cdr'))
    # A padded NV12 frame tests that row padding is removed before JPEG encoding.
    image = Image(width=4, height=2, step=6, encoding='nv12',
                  data=[90, 90, 90, 90, 0, 0]*2+[128, 128, 128, 128, 0, 0])
    image.header.stamp.sec = 42
    image.header.stamp.nanosec = 123
    image.header.frame_id = 'camera_optical'
    writer.write('/camera/image', serialize_message(image), 1001)
    writer.write('/camera/image', serialize_message(image), 1002)
    imu_bytes = serialize_message(Imu())
    writer.write('/imu/raw', imu_bytes, 1003)
    del writer
    subprocess.run([sys.executable, str(Path(__file__).with_name('compress_camera_bag_jpeg_20261128.py')),
                    '-i', str(root/'source'), '-o', str(root/'jpeg'), '-q', '80'], check=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root/'jpeg'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    rows = []
    while reader.has_next():
        rows.append(reader.read_next())
    assert [row[2] for row in rows] == [1001, 1002, 1003]
    for name, data, _ in rows[:2]:
        assert name == '/camera/image/compressed'
        message = deserialize_message(data, CompressedImage)
        assert message.header == image.header
        decoded = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        assert decoded.shape == (2, 4, 3)
    assert rows[2][0] == '/imu/raw' and rows[2][1] == imu_bytes
    assert (root/'source/metadata.yaml').is_file()
print('通过：帧数、Header、包记录时间、解码尺寸及非图像字节均保留。')
