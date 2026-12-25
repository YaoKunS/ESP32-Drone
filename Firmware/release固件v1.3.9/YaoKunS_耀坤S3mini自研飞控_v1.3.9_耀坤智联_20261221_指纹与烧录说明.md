# 耀坤 S3mini_1.0C 自研飞控 v1.3.9 —— 指纹与烧录说明

> 固件：**YaoKunS_耀坤S3mini自研飞控_v1.3.9_耀坤智联_20261221_merged.bin**（1,190,768 字节，单文件从 `0x0` 刷完）
> 版本：**v1.3.9**　编译：**Dec 25 2026 14:07:37**（同步 S3mini_1.0C 代号与横幅重编并脱敏）
> SHA-256（merged）：`bfab325618053f0c401bc1078a62d636051160c0741b542353cfd5d8d4664440`
> SHA-256（app 分片）：`7d38d1fec5d6bf322b4f3c5eae3cda89d9d573e00cde5777b2a19be321fbde72`

---

## 一、这是什么

耀坤自研飞控（YaoKunDrone）**为 S3mini_1.0C 版 PCB 适配的固件**（板型宏 `PCB_YaoKun_S3mini`）。
同一份源码靠编译期板型宏切换三套引脚，**三版固件不能互刷**：

| | S3mini_1.0C（本固件） | S3 版 | 火龙果 2.0 版 |
| --- | --- | --- | --- |
| 芯片 | ESP32-S3 Supermini | ESP32-S3 R8N8 | ESP32 经典片 |
| Flash | **4 MB（2 MB quad PSRAM，固件关闭 PSRAM）** | 8 MB + 8 MB PSRAM | 4 MB |
| 电机脚 M0/M1/M2/M3 | 8 / 4 / 2 / 9 | 16 / 6 / 5 / 15 | 32 / 33 / 27 / 26 |
| 电池 ADC | GPIO3 | GPIO2 | GPIO35 |
| 横幅 Board | `YaoKun S3mini_1.0C (S3 Supermini)` | `YaoKun S3 (LCKFB R8N8)` | `HLG 2.0 (ESP32 classic, single LED)` |

🔴 **认板看开机 IDENTITY 横幅的 Board 行**，刷错板型会电机不转或四轴乱序起转。

## 二、v1.3.9 本版改动（S3mini 专属）

用户实测 S3mini_1.0C PCB 核对后修正两脚（v1.3.8 及以前写反）：

- **M2 右后电机：GPIO3 → GPIO2**
- **电池 ADC：GPIO2 → GPIO3**（ADC1_CH3）

用旧固件刷 S3mini_1.0C 会导致电池电压读数错、右后电机不转。S3 版与 HLG2 版引脚未变，仅同步版本号。

**编译参数修正（同版本替换发布件）**：首版 S3mini 固件误沿用 S3 版的 `FlashSize=8M, PSRAM=opi`，
而 Supermini 实机为 4 MB Flash + 2 MB quad PSRAM，开机报
`spi_flash: Detected size(4096k) smaller than the size in the binary image header(8192k)` 与
`octal_psram: PSRAM chip is not connected`，随后 `assert failed` 无限重启、无 WiFi 热点。
本发布件已改为 `FlashSize=4M, PartitionScheme=no_ota, PSRAM=disabled`，实机烧录验证
IDENTITY 横幅正常、MPU6050 识别成功、`AP IP: 192.168.4.1` 热点正常。
若曾刷过首版坏件，直接整片重刷本 merged.bin 即可恢复。

**板型代号统一**：原 PCB 硬件版本代号 `YaoKun_S1.0C` 已统一改名为 `YaoKun_S3mini_1.0C`，
开机 IDENTITY 横幅同步为 `Board   : YaoKun S3mini_1.0C (S3 Supermini)`；引脚与功能不变，版本号仍为 v1.3.9。

大版本（1.3→1.4）未动——按用户约定，升大版本须经确认；本版为 bug 修复，走小版本第三位。

## 三、包内文件

| 文件 | 用途 |
| --- | --- |
| `YaoKunS_耀坤S3mini自研飞控_v1.3.9_耀坤智联_20261221_merged.bin` | **单文件整片固件**，地址 `0x0`，适合新板 / 想重置 |
| `YaoKunS_耀坤S3mini自研飞控_v1.3.9_耀坤智联_20261221_app_0x10000.bin` | 仅应用分片，地址 `0x10000`，**NVS 参数（标定/PID/热点名）全保留**，日常升级用 |

## 四、怎么烧

### 方式 A：esptool（命令行）

整片（新板 / 想重置）：

```bash
esptool.exe --chip esp32s3 --port COMx --baud 921600 write-flash 0x0 YaoKunS_耀坤S3mini自研飞控_v1.3.9_耀坤智联_20261221_merged.bin
```

只升 app（保留 NVS，日常用）：

```bash
esptool.exe --chip esp32s3 --port COMx --baud 921600 write-flash 0x10000 YaoKunS_耀坤S3mini自研飞控_v1.3.9_耀坤智联_20261221_app_0x10000.bin
```

### 方式 B：Flash Download Tool

芯片选 **ESP32-S3**，Develop 模式；整片只加 merged.bin 填 `0x0`，或只加 app 分片填 `0x10000`。

## 五、热点

SSID = `YaoKun_Drone`，密码 = 逐位一、二、三、四、五、六、七、八（8 位升序数字，按用户约定本文不写数字串）。
刷 app 分片时 NVS 保留、热点配置不变；整片刷会清空 NVS，需重新配网。

## 六、起飞前必做

1. 装桨前先用 Web 测试页逐路确认四电机转向（M0 左前 / M1 右前 / M2 右后 / M3 左后）。
2. 水平放稳 → 解锁（瞬间自动标定 acc 零偏 + 采样摇杆中心）→ 小油门离地 20~30cm → 手不要碰杆，看姿态能否原地稳住。
3. IMU 若换 MPU6500 模块，需把 `kImuFlipX/FlipY` 改 true/true 重编并验证姿态球。

## 七、校验与脱敏

- 发布前已脱敏：3 处本机安装路径等长替换并重算 app 的 XOR 校验字节 + SHA-256；
  反证扫描原始编译镜像命中 15 处、发布件 0 处，merged 内无本机账号/路径。
- 逐段回验：bootloader@0x0、分区表@0x8000、boot_app0@0xE000、app@0x10000 全部逐字节一致。
- 校验版本以开机 IDENTITY 横幅（`Version : v1.3.9` + `Board : YaoKun S3mini_1.0C (S3 Supermini)`）+ 上表 SHA-256 为准。

---

*耀坤智联 · 2026-12-21（2026-12-25 统一 S3mini_1.0C 代号并重发）*
