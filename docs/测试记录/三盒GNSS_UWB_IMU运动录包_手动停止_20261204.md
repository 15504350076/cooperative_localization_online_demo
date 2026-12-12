# 三盒运动测试：只录 GNSS、UWB、车载 IMU

所有命令在 **201 盒 SSH 终端**执行。201 通过自组网登录 202、203；每盒原包保存在各自盒子的 `/home/firefly/sensor_test/`。本流程不录雷达或相机，也不启动融合节点。

## 1. 上电后启动节点并短测

`prepare` 会在缺少进程时启动 `gnss_uwb` 与 `navcore`，随后录 10 秒短包。每盒输出 `【录制已结束】`，并查看是否有本机 UWB、GNSS、IMU 数据。**本次三盒已完成这一短测且三种数据均收到，若尚未重新上电，可直接执行第 2 节。** 今后上电后执行：

```bash
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
python3 "$P" prepare -s uwb,imu,gnss -n -d 10
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P prepare -s uwb,imu,gnss -n -d 10"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P prepare -s uwb,imu,gnss -n -d 10"
```

202、203 登录时按提示输入各盒 SSH 密码。短包遇到系统时间刚校正造成的异常，待时间稳定后，在对应盒将 `prepare` 改为 `check` 再录一次 10 秒；`check` 不重复启动节点。

## 2. 三盒开始正式录制

车还未运动时，在 **201 盒 SSH 终端**依次执行。`-d 7200` 是两小时的最长保护时间，正常由第 3 节手动停止，并非定时录 30 分钟。每行应显示 `【后台任务运行中，尚未结束】`；返回命令提示符表示已在后台录制。

```bash
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
python3 "$P" start -s uwb,imu,gnss -n -d 7200
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P start -s uwb,imu,gnss -n -d 7200"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P start -s uwb,imu,gnss -n -d 7200"
```

三盒均显示已提交后台录制后，检查一次是否仍在录制：

```bash
python3 "$P" status
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P status"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P status"
```

三盒均显示 `【尚未结束】` 后开始三车运动，并从**最后一盒开始录制**时计时。三车运动满 30 分钟后再停止；为给启动顺序和每秒一条的 GNSS 留余量，建议最后一盒开始录制后至少经过 **31 分钟**再执行停止。不要以单盒各录满 30 分钟代替三盒公共时间。若某盒未启动成功，先解决该盒出数问题，三盒齐备后再开始运动。

录制过程中可进入最后启动的 **203 盒**，用一条命令每秒刷新本盒已运行时长：

```bash
ssh firefly@192.168.2.203
watch -n 1 'python3 /home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py status'
```

显示 `本轮已运行：分:秒`。按 `Ctrl+C` 仅退出显示，再输入 `exit` 返回201；后台录包继续。此计时方便现场掌握进度，**30分钟共同时间仍以第4节的三盒消息头交集为准**。查看某一盒的时长，也可在该盒执行一次 `python3 "$P" status`。

## 3. 手动停止并等待保存

三车运动结束后，在 **201 盒 SSH 终端**依次执行。每条 `stop` 会通知相应盒子的后台录包、等待写盘并输出 `【录制已结束】` 和保存结论；**无需对 SSH 终端按 Ctrl+C**。不会关闭传感器节点。

```bash
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
python3 "$P" stop
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P stop"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P stop"
```

## 4. 核对三盒公共时间

三盒都完成保存后，仍在 **201 盒 SSH 终端**运行：

```bash
python3 /home/firefly/sensor_test/startup_check_20261130/check_three_box_common_recording_20261204.py
```

程序读取各盒最近一轮原包报告，分别列出**本机**到其他两盒的 UWB 测距、本机 GNSS 和车载 IMU 数量与最大消息头间隔，计算这些流的消息头时间交集。最后应显示 `【达到30分钟共同消息头范围】`，且共同范围不少于 **1800 秒**。这一结果表示各流首末消息覆盖的公共时间范围；若中间有较长缺段，按列出的最大间隔和原包报告另行检查，不能将其视为完整连续的 30 分钟。程序不使用录包接收时间计算同步。

原包仍在各自盒子；核对成功不等于已回收到电脑。后续按 [34 号手册第 6 节](../34_正式采集前短包检查.html)下载及校验。录制期间无需操作 PTP/chrony，也不应重启盒子。
