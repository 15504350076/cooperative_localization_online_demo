#!/usr/bin/env python3
"""将SQLite ROS 2包中的NV12图像另存为JPEG消息，其余消息原样复制。

在安装ROS 2 Humble、NumPy和OpenCV的电脑运行，先source ROS环境。
输出图像话题为原话题+/compressed，类型为sensor_msgs/msg/CompressedImage。
保留图像Header和包内记录时间；JPEG为有损压缩，质量由-q指定。
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-i', '--input', type=Path, required=True, help='原始bag目录')
    parser.add_argument('-o', '--output', type=Path, required=True, help='新的bag目录，不能已存在')
    parser.add_argument('-q', '--quality', type=int, default=90, help='JPEG质量1～100，默认90')
    args = parser.parse_args()
    if not (args.input/'metadata.yaml').is_file():
        parser.error('输入应为包含metadata.yaml的bag目录')
    if args.output.exists():
        parser.error('输出目录已经存在，请换一个新目录')
    if not 1 <= args.quality <= 100:
        parser.error('JPEG质量应为1～100')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.input), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    topics = reader.get_all_topics_and_types()
    image_topics = {t.name for t in topics if t.type == 'sensor_msgs/msg/Image'}
    if not image_topics:
        parser.error('输入包中没有sensor_msgs/msg/Image图像话题')
    if any(name+'/compressed' in {t.name for t in topics} for name in image_topics):
        parser.error('原包已含同名/compressed话题，请先选取需要处理的原始图像包')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(args.output), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for topic in topics:
        image = topic.name in image_topics
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic.name+'/compressed' if image else topic.name,
            type='sensor_msgs/msg/CompressedImage' if image else topic.type,
            serialization_format=topic.serialization_format,
            offered_qos_profiles=topic.offered_qos_profiles))

    counts = Counter()
    raw_bytes = jpeg_bytes = 0
    while reader.has_next():
        name, data, recorded_time = reader.read_next()
        if name in image_topics:
            image = deserialize_message(data, Image)
            width, height, step = image.width, image.height, image.step
            if (image.encoding.lower() != 'nv12' or width <= 0 or height <= 0 or
                    width % 2 or height % 2 or step < width or
                    len(image.data) != height*step*3//2):
                raise ValueError(f'{name}不是尺寸与行跨度有效的NV12图像')
            pixels = np.ascontiguousarray(np.frombuffer(image.data, np.uint8)
                                         .reshape(height*3//2, step)[:, :width])
            color = cv2.cvtColor(pixels, cv2.COLOR_YUV2BGR_NV12)
            ok, encoded = cv2.imencode('.jpg', color, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
            if not ok:
                raise RuntimeError(f'{name} JPEG编码失败')
            compressed = CompressedImage(header=image.header,
                                         format='bgr8; jpeg compressed bgr8',
                                         data=encoded.tobytes())
            raw_bytes += len(image.data)
            jpeg_bytes += len(compressed.data)
            name += '/compressed'
            data = serialize_message(compressed)
        writer.write(name, data, recorded_time)
        counts[name] += 1
    del writer
    result = {'input': str(args.input), 'output': str(args.output), 'jpeg_quality': args.quality,
              'messages': dict(counts), 'raw_image_bytes': raw_bytes,
              'jpeg_image_bytes': jpeg_bytes, 'original_preserved': True}
    (args.output/'JPEG压缩说明.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
