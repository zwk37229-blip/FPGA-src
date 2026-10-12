# ACG138 上板 / 下板 Tips（依据《零基础使用教材》第 1~5 章）

> 环境：Windows 上用 `05_开发工具\PuTTY-0.85\putty.exe`，Serial，COM6 或 COM8（J2 的 CH340，**按回车看谁回 `root@acg138:/#` 才是 RK3588**），Speed `1500000`、8N1、无流控。
> 约定：除明确注明 Windows PowerShell / WSL 的命令外，以下命令都在**板端 root 终端**输入，一行一回车，等提示符 `root@acg138:/#` 回来再输下一条。

> 当前电脑已确认：**COM6 是 RK3588 终端，COM8 是 FPGA 串口**。本文件中的 Linux 命令在 COM6 或 SSH 登录后的终端执行；程序运行后占用终端属于正常现象，需要另一个终端时可新开 SSH 连接。

---

### 1. SSH 连接（电脑或板子重启后重新连接）

电脑与板子接入同一局域网；板子外接网线使用 `eth1`。

| 在哪里执行 | 命令 | 作用 |
|---|---|---|
| PuTTY，COM6 板端终端 | `ip -4 addr show dev eth1` | 查看板子当前 IP |
| Windows PowerShell | `ssh root@10.19.104.94` | 登录板子；IP 变化时替换为上一条查到的地址 |
| 已登录的 SSH 板端终端 | `exit` | 只退出 SSH，不关闭板子；重启后重新登录 |

输入之前设置的板子 root 密码（输入时不显示字符）。看到 `root@acg138` 就已进入板端终端。

需要通过 WSL 连接时，用下面两步代替直接在 PowerShell 登录：

| 在哪里执行 | 命令 | 作用 |
|---|---|---|
| Windows PowerShell | `wsl -d Ubuntu-22.04` | 进入电脑上的 WSL Ubuntu |
| WSL 终端 | `ssh root@10.19.104.94` | 登录板子；地址同样使用当前 IP |

### 2. 定位与看文件（只读，第 2.2 节）

| 命令 | 作用 |
|---|---|
| `pwd` | 我现在在哪个目录 |
| `ls /userdata` | 列出用户数据目录里的文件 |
| `cd /tmp` / `cd /` | 切到临时目录 / 回到最上层；文件名区分大小写 |
| `test -d /userdata; 然后 echo $?` | 检查目录是否存在；`0`=存在，`1`=不存在（`$?` 必须紧接上一条命令看） |
>`echo $?`输出上一步的返回值（因为很多时候上一步不显示输出了什么，类似`test -d /userdata`）

### 3. 有线网络（第 4 章）

| 命令 | 作用 |
|---|---|
| `ip link show eth1` | 看外部网口状态 |
| `udhcpc -i eth1 -n -q` | 向路由器申请地址（`-n` 失败退出、`-q` 成功退出） |

> 只在没地址时申请 DHCP；已有 `inet` 就记下地址，不要重复启动。SSH 使用外部 `eth1`，远程操作中**不要关闭 eth1**；`eth0` 留给板内 FPGA 通信。

### 4. U 盘 / SD 卡 / SATA（第 5 章，先认盘再只读挂载）

| 命令 | 作用 |
|---|---|
| `mkdir -p /mnt/udisk` | 建挂载入口目录（已存在也可继续） |
|`mount /dev/sda1 /mnt/udisk`|手动挂载|


**退出的时候**

   | 命令 | 作用 |
   |---|---|
   | `cd /` | 先离开挂载目录，否则会 busy |
   | `umount /mnt/udisk` | 解除挂载；**成功无输出** |
   | `echo $?` | 紧接检查，看到 `0` 再拔盘；提示 busy 就找占用程序，**不强制拔** |

> 认不准是哪块盘就**停止挂载**。不要用 `mkfs` / 分区 / `fsck` 去"修"，也不要把系统 eMMC 当练习盘。

### 5. 上板发现不对劲时（第 1.5 节）

| 现象 | 先查什么 |
|---|---|
| COM 口打不开 | 是否被别的客户端占用 / 选错口；关掉重复窗口 |
| 全部乱码 | 波特率与 8N1；先核对 1500000 |
| 完全无启动文字 | 供电、线序、端口、系统启动；拍接线与指示灯，**不猜针脚** |
| 一直停在启动错误 | 保存完整日志，不要反复刷不同文件 |
| 板型不是 ACG138 | 停止后续外设操作，核对镜像来源 |

---

### 6. 单独打开摄像头（可选 YOLO）（新烧录了摄像头+IMU的flash文件之后不知道还能不能用？--10/12）

以下是原来已验证可用的摄像头脚本。切换启动方式前，先在旧程序的终端按 `Ctrl+C`，等待程序退出；不要与第 7 节的联合脚本同时运行。

末尾 `600` 表示采集 600 帧，需要单批运行更久可改为 `100000`，运行时间取决于实际帧率。

实时识别预览

```sh
/opt/fpga-camera-isp-1080/run_isp_camera.sh dual-1080 600
```
原始画面

```sh
ISP_YOLO=0 /opt/fpga-camera-isp-1080/run_isp_camera.sh dual-1080 600
```                 

长久运行(有yolo)
```sh
(
    trap 'exit 0' INT TERM
    while /opt/fpga-camera-isp-1080/run_isp_camera.sh dual-1080 100000
    do
        :
    done
)
```
实时预览异常时，先 Ctrl+C ，再查看：

```sh
tail -n 30 /tmp/fpga-yolo.log
tail -n 30 /tmp/fpga-isp-display.log
tail -n 20 /tmp/fpga-isp.log
```

出现 `YOLO LIVE` 或 GStreamer `PLAYING` 只说明启动到相应阶段，启动失败时保留日志，不要重复启动。

模型加载异常时，单独检查 NPU

```sh
sh /root/rk3588-yolo/run_probe.sh
```

### 7. 同时打开摄像头和 IMU（两个独立窗口）--10/12

**默认带 YOLO，采集一批 100000 帧：**

```sh
cd /root/camera-imu-project6
./run-camera-imu
```

**不使用 YOLO：**

```sh
cd /root/camera-imu-project6
ISP_YOLO=0 ./run-camera-imu
```

**长时间循环，带 YOLO：**

```sh
cd /root/camera-imu-project6
CAMERA_IMU_LOOP=1 ./run-camera-imu
```

**长时间循环，不使用 YOLO：**

```sh
cd /root/camera-imu-project6
ISP_YOLO=0 CAMERA_IMU_LOOP=1 ./run-camera-imu
```

启动后先出现摄像头窗口。保持 IMU **水平静止**，等终端提示确认，并观察传感器校准指示灯结束闪烁后，输入 **`y` 并回车**，随后打开 Roll / Pitch / Yaw 姿态角窗口。不要提前输入 `y`。
每次重新运行联合脚本会新建一次 IMU 校准会话。循环模式每批 100000 帧，仅在摄像头正常完成一批后重启摄像头，**不会重复启动或校准 IMU**；批次切换时摄像头窗口会重新打开，姿态数据可能短暂提示过期。

v1.1.2 只接受可选帧数参数，例如 `./run-camera-imu 100000`，不再接受旧的宽、高参数。初次校准建议使用默认 100000 帧，避免 600 帧在校准确认前就结束。

### 8. 单独打开 IMU 姿态角窗口(没事别乱弄怕把网络地址这些搞乱了因为不知道yolo的驱动和这个有没有关系)

先退出其他摄像头 / IMU 会话。保持合并版 FPGA 配置，在板端终端执行：

```sh
ip link set eth0 mtu 4000
ip addr replace 192.168.0.3/32 dev eth0
ip link set eth0 up
ip route replace 192.168.0.2/32 dev eth0
cd /root/camera-imu-project6
./imu-angle --interface eth0
```

保持 IMU 水平静止，等待校准结束和终端确认提示后，输入 `y` 回车。按 `Ctrl+C` 或关闭窗口退出。

这里 `eth0` 是板内 FPGA 通信接口，外部网线与 SSH 使用 `eth1`。只打开姿态角窗口时，不需要启动摄像头应用。

### 9. 联合窗口异常时查看日志

保持联合程序运行，在另一个板端终端（例如新开的 SSH）执行：

```sh
imu_cam_log=$(ls -td /tmp/camera-imu-session.* 2>/dev/null | head -n 1)
echo "$imu_cam_log"
tail -n 60 "$imu_cam_log"/camera-*-launcher.log
tail -n 80 "$imu_cam_log"/camera-*/isp.log
tail -n 40 "$imu_cam_log"/camera-*/yolo.log
tail -n 40 "$imu_cam_log"/camera-*/display.log
ip -s link show dev eth0
```

未启用 YOLO 时可能没有 `yolo.log`，属于正常情况。保留完整输出；不要在会话运行时删除锁目录。

2026-10-12 排查记录：合并版的 IMU 正常，ISP 与 YOLO 持续处理图像；保持同一个 FPGA 配置，改用原摄像头脚本后画面恢复。v1.1.2 因此恢复原显示管线，脚本离线回归通过；更新后双窗口同时显示的实物结果仍待确认。

--

## 三、通用注意

- 一个 COM 口同时只开一个客户端；要开第二个终端可新建 SSH 连接，或使用已登录的桌面终端。
- `Ctrl+C` 停前台程序；后台服务不一定跟着停。
- `/tmp` 的内容可能随重启消失，长期数据放 `/userdata`。
- `>` 覆盖文件、`>>` 追加、`2>/dev/null` 隐藏错误——排错时**不要盲目隐藏错误**。
- 命令里的中文占位（"实际数据分区""实际网关IP"）必须替换成真实值再执行。
- 报错含义：`No such file or directory`=路径不存在；`Permission denied`=权限不足；`command not found`=工具未安装或不在搜索路径。
