# 概要
本模块是采集V4L2设备，将采集的NV12图像发布为ROS2消息。  
# 开发和编译环境
本项目使用windows vscode加remote development扩展插件，cmake编译脚本。  
项目运行在RK3588 Ubuntu22.04主机

# 编译全部
`cmake -B build`  
`cmake --build build`  
# 运行
使用root用户执行
cd Install/Bin
./v4l2_to_yuv_ros2 /dev/video11 /camera/image_raw 3840 2160 30
其中/dev/video11应该是安装的mipi摄像头的设备节点
/camera/image_raws 是ROS2话题名称

# ROS2 NV12图像发布与接收
`V4L2ToYuvRos2`在同一进程和SysMsg ROS2节点中发布、订阅NV12图像，并启用ROS2
intra-process communication。发布和接收速率每秒输出一次。运行前先source ROS2环境：

```bash
source /opt/ros/humble/setup.bash
cd Install/Bin
./v4l2_to_yuv_ros2 /dev/video11 /camera/image_raw 3840 2160 30
```