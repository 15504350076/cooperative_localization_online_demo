# 三盒 GNSS、UWB、车载 IMU 独立采集步骤

本页可单独保存、离线查看。**只录三盒各自的 `/gnss/fix`、`/uwb/range`、`/imu/raw`，不录相机、雷达和融合位置。** 采集程序部署在盒端；每盒原包保存在该盒的 `/home/firefly/sensor_test/`，下载到电脑是录完后的单独一步。命令中的 `-s uwb,imu,gnss` 选择这三类数据，`-n` 关闭图像录制，`-d` 是秒数。

| 阶段                     | 在哪里做                        | 完成标志                                         |
| ------------------------ | ------------------------------- | ------------------------------------------------ |
| 连接、启动节点、10秒短测 | 201盒SSH终端；由201调用202、203 | 三盒短包均显示【录制已结束】，本机三类数据均收到 |
| 正式录制、查看时长       | 201盒SSH终端                    | 三盒均显示【尚未结束】和本轮已运行时长           |
| 手动停止、核对公共时间   | 201盒SSH终端                    | 三盒均显示【录制已结束】及保存结论               |
| 下载并校验               | Win11调试电脑PowerShell         | 显示【本组下载已结束】及三盒逐文件校验通过       |

## 1. 连接三盒并检查采集程序

电脑连接**201盒热点**时，在MobaXterm中SSH登录 `firefly@192.168.150.1`；电脑用**网线直连201**时，登录 `firefly@192.168.1.201`。下面直到第5节的命令，均从这个**201盒SSH终端**输入。201经自组网访问202、203的地址分别为`192.168.2.202`、`192.168.2.203`；电脑不用再连接两个热点。先检查三盒采集入口及201公共时间核对程序：

```bash
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
test -f "$P" && test -f /home/firefly/sensor_test/startup_check_20261130/check_three_box_common_recording_20261204.py && echo '【正常】201程序齐全'
ssh firefly@192.168.2.202 "test -f $P && echo '【正常】202程序齐全'"
ssh firefly@192.168.2.203 "test -f $P && echo '【正常】203程序齐全'"
```

**三盒都显示程序齐全时，直接做第2节。** 新盒或程序缺失时，用MobaXterm左侧SFTP把工程中的`deploy/startup_check_20261130.tar.gz`上传到201的`/home/firefly/`，在201执行下面整块；它安装的是浙江大学采集工具，不改传感器驱动、话题和厂商授时配置：

```bash
mkdir -p /home/firefly/sensor_test
tar -xzf /home/firefly/startup_check_20261130.tar.gz -C /home/firefly/sensor_test
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
cp /home/firefly/sensor_test/startup_check_20261130/profiles/box201_uwb_transport.json /home/firefly/sensor_test/startup_check_20261130/uwb_transport.json
cp /home/firefly/sensor_test/startup_check_20261130/profiles/box201_uwb_fastdds_mesh.xml /home/firefly/sensor_test/startup_check_20261130/uwb_fastdds_mesh.xml
python3 "$P" -h
```

只有202或203缺程序时，在201执行对应盒的上传与解压；已有程序的盒跳过，不用重复安装：

```bash
. "$HOME/.ssh/load_agent.sh"
for BOX in 202 203; do
  if ! ssh firefly@192.168.2.$BOX 'test -f /home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py'; then
    scp /home/firefly/startup_check_20261130.tar.gz firefly@192.168.2.$BOX:/home/firefly/ || break
    ssh firefly@192.168.2.$BOX "mkdir -p /home/firefly/sensor_test && tar -xzf /home/firefly/startup_check_20261130.tar.gz -C /home/firefly/sensor_test && if [ '$BOX' = '202' ]; then cp /home/firefly/sensor_test/startup_check_20261130/profiles/box202_uwb_transport.json /home/firefly/sensor_test/startup_check_20261130/uwb_transport.json && cp /home/firefly/sensor_test/startup_check_20261130/profiles/box202_uwb_fastdds_mesh.xml /home/firefly/sensor_test/startup_check_20261130/uwb_fastdds_mesh.xml; fi"
  fi
done
```

如SSH显示`No route to host`或超时，先核对201自组网地址是否出现及202/203是否上电；显示`Permission denied`时先解决201到该盒的SSH认证。此时不要开始三盒正式录制。MobaXterm左侧SFTP始终显示201，不会随201终端里的SSH跳到202或203。

## 2. 启动所需节点并录10秒短包

**每次三盒上电后做一次。** 在201整块输入。`prepare`只补起缺失的UWB/GNSS和车载IMU节点，按本盒GNSS状态执行现行选源步骤，并录10秒短包；已运行的节点不会再启动第二份。此步骤不录相机、雷达，不手动重启PTP或chrony。

```bash
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
python3 "$P" prepare -s uwb,imu,gnss -n -d 10
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P prepare -s uwb,imu,gnss -n -d 10"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P prepare -s uwb,imu,gnss -n -d 10"
```

逐盒看末尾：`【录制已结束】`说明短包完成；再看本盒UWB、GNSS、车载IMU的条数及`【正常】`、`【有问题】`或`【需人工确认】`。**GNSS有消息和GNSS位置有效是两回事**；若本轮要用GNSS位置作参考，三盒还需看到有效定位结果。某盒长期缺流或时间不在共同区间时，先保留短包及显示的`检查结果.txt`路径，再查该盒。三盒本次上电已完成短测且节点持续运行时，可跳过本节，直接做第3节。

只重新检查当前出数、不启动节点或切换时间源时，把相应盒命令中的`prepare`改为`check`；不必把两种命令都执行一遍。

## 3. 开始正式录制并看时长

三盒短测符合本轮采集需要后，在**车辆开始运动之前**从201整块输入。`-d 7200`是最长保护时长2小时，正常按第4节手动停止；需要更长时，三条命令的`-d`设为同一个更大秒数。启动顺序为201、202、203，原始数据仍分别写在各自盒子上。

```bash
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
python3 "$P" start -s uwb,imu,gnss -n -d 7200
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P start -s uwb,imu,gnss -n -d 7200"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P start -s uwb,imu,gnss -n -d 7200"
```

每条应显示`【后台任务运行中，尚未结束】`；**命令提示符重新出现只表示后台录包已提交，不表示录完**。随后在201整块查三盒状态：

```bash
python3 "$P" status
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P status"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P status"
```

三盒都显示`【尚未结束】`后，记下最后一盒启动时刻，再开始本轮静止或机动。要取得三盒**公共30分钟**，从最后一盒开始录制后预留至少31分钟再手动停止，并以第5节消息头时间交集核对。想实时看203已录时长，在201输入`ssh firefly@192.168.2.203`，进入203后运行：

```bash
watch -n 1 'python3 /home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py status'
```

按`Ctrl+C`只退出计时画面；输入`exit`回201。后台录包继续。也可直接运行一次上面的`status`，不用一直开着计时画面。

## 4. 手动停止并等待保存

本轮静止或机动结束后，**回到201盒SSH终端**，整块输入：

```bash
P=/home/firefly/sensor_test/startup_check_20261130/collect_box_20261130.py
python3 "$P" stop
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.202 "python3 $P stop"
ssh -T -o PreferredAuthentications=password -o PubkeyAuthentication=no firefly@192.168.2.203 "python3 $P stop"
```

每条`stop`等待本盒写盘结束，末尾应有`【录制已结束】`及“保存：已完成”或具体异常。录包结束后传感器节点仍运行，可继续下一组；**不要靠关闭SSH或断电停止录包**。如果达到`-d`上限后已自动停止，用同样的`stop`或`status`查看保存结论，不会重新录一轮。某盒显示`【尚未结束】`时继续等待，不要把未写完的bag下载为完整包。

## 5. 核对三盒共同数据时间

三盒都保存结束后，仍在201执行：

```bash
python3 /home/firefly/sensor_test/startup_check_20261130/check_three_box_common_recording_20261204.py
```

程序读取三盒**最近一轮**报告，列出每盒本机到其他两盒的UWB测距、本机GNSS、车载IMU的数量及最大消息头间隔，再给出所有流的消息头时间交集。目标是公共30分钟时，应显示`【达到30分钟共同消息头范围】`，范围不少于1800秒；仍要看中间是否有长时间缺段。这个程序的30分钟判据固定；录其他时长时，看它打印的实际公共范围和各路间隔，不能把“未达到30分钟”直接解释成录包失败。**只有GNSS位置有效时，它才适合做本轮位置参考。**

## 6. 下载三盒原包到调试电脑并校验

**执行位置：Win11调试电脑的PowerShell，不能在201、202、203的SSH终端运行。** 电脑用网线连201时，`$gateway`保持`firefly@192.168.1.201`；连接201热点时，改为`firefly@192.168.150.1`。此法从各盒直接下载原始目录和启动记录，201只作为202/203的SSH跳板，不保存另两盒的中转副本。电脑需有Windows自带的`ssh`、`scp`命令。第一次连接可能要求确认主机指纹、输入密码。

**先确认三盒第4节都显示录制结束。** 在电脑打开PowerShell，进入打算存数据的磁盘目录，整块粘贴。`$out`自动生成新目录，`$oldSessions`留空即取三盒最近一轮，不用输入包名。

```powershell
chcp 65001 > $null
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new()
$gateway = 'firefly@192.168.1.201'
$out = '三盒数据_' + (Get-Date -Format 'yyyyMMdd_HHmmss')
$oldSessions = @{}
New-Item -ItemType Directory -Path $out | Out-Null
foreach ($box in 201,202,203) {
  $via = if ($box -eq 201) { @() } else { @('-J', $gateway) }
  $remote = if ($box -eq 201) { $gateway } else { "firefly@192.168.2.$box" }
  if ($oldSessions.ContainsKey($box)) {
    $session = $oldSessions[$box]
  } else {
    $session = (& ssh @via $remote "cat /home/firefly/sensor_test/formal_box${box}_最近.txt" | Out-String).Trim()
    if ($LASTEXITCODE -ne 0) { throw "盒${box}最近一轮记录未读到" }
  }
  if ($session -notlike "/home/firefly/sensor_test/formal_start_box${box}_*") { throw "盒${box}启动记录路径不对：$session" }
  $line = (& ssh @via $remote "head -n 1 '$session/record.log'" | Out-String).Trim()
  if ($LASTEXITCODE -ne 0 -or $line -notmatch "^盒${box}检查目录：(.+)$") { throw "盒${box}原始目录未找到" }
  $data = $Matches[1].Trim()
  if ($data -notlike "/home/firefly/sensor_test/preflight_box${box}_*") { throw "盒${box}原始路径异常：$data" }
  $dest = Join-Path $out "盒$box"
  New-Item -ItemType Directory -Path $dest | Out-Null
  & scp @via -r "${remote}:$session" "${remote}:$data" $dest
  if ($LASTEXITCODE -ne 0) { throw "盒${box}下载中断；盒端数据保留" }
  $s = [IO.Path]::GetFileName($session)
  $d = [IO.Path]::GetFileName($data)
  $checks = @(& ssh @via $remote "cd /home/firefly/sensor_test && find '$s' '$d' -type f -exec sha256sum {} +")
  if ($LASTEXITCODE -ne 0 -or $checks.Count -eq 0) { throw "盒${box}未取得源文件校验值" }
  foreach ($check in $checks) {
    if ($check -notmatch '^([0-9a-f]{64})  (.+)$') { throw "盒${box}校验清单无法识别：$check" }
    $expected = $Matches[1]
    $localFile = Join-Path $dest $Matches[2]
    if (-not (Test-Path -LiteralPath $localFile)) { throw "盒${box}漏文件：$localFile" }
    if ((Get-FileHash -LiteralPath $localFile -Algorithm SHA256).Hash -ne $expected) { throw "盒${box}文件不一致：$localFile" }
  }
  Write-Host "【下载校验通过】盒${box}：$($checks.Count)个文件，源目录$data" -ForegroundColor Green
}
Write-Host "【本组下载已结束】三盒逐文件校验通过；电脑目录$out" -ForegroundColor Green
```

**只有最后显示`【本组下载已结束】`，才算三盒文件收齐且一致。** 下载中断或校验失败时保留盒端原包，核对网络后再试。202/203经自组网下载大包可能较慢；空间紧张时可在确保无录包后，改用网线直连目标盒单独下载，不必先在201额外压缩或收包。本PowerShell整块命令是从34号手册整理，**尚未在Win11现场完整跑通**；若现场出现SSH跳板、下载或校验错误，保留源包，记录报错后处理。

## 7. 连续录多组时

一组结束后依次完成第4、5、6节，再开始下一组；**传感器节点持续运行，不用每组重新上电或重新执行`prepare`**。下一组从第3节的`start`开始；新组开始会更新各盒“最近一轮”指针，所以旧组若未下载，先记下三个`formal_start_box...`完整路径。下载旧组时，在第6节把`$oldSessions = @{}`改为三盒对应路径，例如`@{201='/home/firefly/sensor_test/formal_start_box201_...';202='...';203='...'}`；不要重新`prepare`来寻找旧包。

下载并逐文件校验完成后，再按具体盒号、具体目录决定是否清理盒端副本；**本步骤不自动删除任何原包、程序或配置**。历史异常包若尚未备份，也先保留。需要完整故障排查时再查[34号手册](34_正式采集前短包检查.html)第7节。
