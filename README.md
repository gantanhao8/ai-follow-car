<div align="center">

# AICar — AI Follow Car

**把美嘉欣 H12Y+ RC 攀爬车改装成会跟随、会找人的中文语音 AI 车**

基于 XIAO ESP32S3 Sense · 本地行人检测 · 无遥控中文语音控制 · 中文语音回应

简体中文 | [English below](#english)

</div>

---

## English (brief)

Turn a hobby-grade 1/12 RC crawler into an AI follow-me car on a **Seeed XIAO ESP32S3 Sense**. One ESP32-S3 board runs everything locally — no cloud, no companion PC:

- **Pedestrian following** with an on-device detection model (auto-roam → spot a person → lock on → follow, with lost-target search and too-close back-off)
- **Offline Chinese voice control** (ESP-SR wakeNet + MultiNet): say *"Hi ESP"*, the car answers *"我在"* (I'm here), then *"GO FORWARD"*, *"TURN LEFT"*, *"FOLLOW ME"*, *"DANCE"*… and replies *"好的"* (okay)
- **Idle companion mode**: after 8 s of silence it roams in sweeping arcs looking for people
- Hardware PWM (LEDC) for ESC/servo so inference never disturbs driving; RMT hardware capture for glitch-free RC pulse reading

Full docs are in Chinese (`README` below + `docs/`). Pull requests welcome.

---

## 这是什么

一台 1/12 有刷无感/无刷 RC 攀爬车，改造成完全离线的 AI 跟随车。单块 **XIAO ESP32S3 Sense**（ESP32-S3 + OV3660 摄像头 + PDM 麦克风）本地跑完所有智能：

- 🚶 **行人跟随**：本地量化行人检测模型（pico s8 v1，425KB），闲逛扇形扫描找人 → 检出自动切入跟随 → 持续跟随 → 丢失目标朝最后方位转头寻回 → 贴脸自动倒退拉开
- 🎙️ **无遥控中文语音控制**：喊 "Hi ESP" 唤醒，车回答 **"我在"** 并停下听命令；GO FORWARD / TURN LEFT / TURN AROUND / DANCE / FOLLOW ME / STOP，每条命令回应 **"好的"**
- 🛰️ **无人值守模式**：8 秒无人互动自动进入闲逛找人参模式（左右弧线游走+短停环顾）
- 📡 **RC 遥控共存**：遥控器随时开机夺回手动控制（打杆即夺回）
- 🔊 **中文语音回应**：Windows TTS 合成语音内嵌固件，喇叭播报（详见 [语音生成](#语音生成可选)）

> 📹 演示视频：[哔哩哔哩 · BV16RCMzSEHy](https://www.bilibili.com/video/BV16RCMzSEHy/)
>
> 🇨🇳 **国内访问提示**：GitHub 在国内网络下打开可能较慢或间歇失败——多试几次、换个网络（如手机热点）通常可以打开。打不开时可搜索本项目的 B 站演示视频简介获取帮助。

## 硬件清单

| 件 | 用途 |
|---|---|
| Seeed XIAO ESP32S3 Sense（OV3660 摄像头版） | 主控：视觉+语音+车控单板全包 |
| 美嘉欣 H12Y+ RC 攀爬车（1/12 四驱 + 舵机 + 电调） | 底盘 |
| TXB0104 四路电平转换 | 接收机 5V → XIAO 3.3V |
| MAX98357A I2S 功放 + 小喇叭 | 中文语音回应 |
| HC-SR04 超声波（3.3V 兼容） | 车尾倒车防撞 |
| UBEC 5V + 470~1000µF 电解电容 | 供电（**电容必装**，见 [调参指南](docs/TUNING.md) 舵机卡死一节） |
| RC 2.4G 遥控器 + 接收机 | 手动驾驶/夺回（可选，无遥控也能全功能使用） |

完整接线表见 [docs/WIRING.md](docs/WIRING.md)。

## 快速开始

### 1. 环境

- Arduino IDE 2.x + **esp32 core 3.3.12**（Boards Manager 安装）
- 板型：**XIAO_ESP32S3** 或 ESP32S3 Dev Module；Flash 8MB / PSRAM **OPI** / 分区表 Custom（仓库已含 `partitions.csv`，放 sketch 同目录自动生效）
- 语音合成（可选）：Windows 10/11 + 中文语言包（生成脚本用系统自带 TTS）

### 2. 编译烧录

```bash
# Arduino CLI 方式（也可用 Arduino IDE 打开 firmware/follow_car_v1 直接编译）
arduino-cli --config-file <你的arduino-cli.yaml> \
  compile --fqbn "esp32:esp32:esp32s3:FlashSize=8M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc" \
  --build-path <build目录> firmware/follow_car_v1

# 烧录（app 分区 0x10000）
esptool --chip esp32s3 --port COMx --baud 921600 \
  --before default-reset --after hard-reset write-flash 0x10000 <build目录>/follow_car_v1.ino.bin
```

### 3. 语音生成（可选）

`voice_data.h` 已入库（克隆即可编译）。想换短语/声音时：

```powershell
powershell -ExecutionPolicy Bypass -File tools/make_voice.ps1
```

脚本用 Windows 自带中文 TTS（Microsoft Huihui）重新合成并生成 `voice_data.h`，然后重新编译即可。

### 4. 上车

1. 车放空地，前轮离地先试一轮；拨电池 → 总开关
2. 上电后 1 秒电调自检（ARM），随后进入**手动待机**（灯灭）
3. **不碰遥控器**：8 秒后自动进入闲逛找人 → 你站到车前 1.5m → 自动切入跟随
4. 语音：喊 **"Hi ESP"** → 车回答"我在"并停下 → 喊命令（10 秒内连发免唤醒）

## 语音命令表

| 命令 | 动作 | 回应 |
|---|---|---|
| Hi ESP | 唤醒，车停下听命令 | "我在" |
| GO FORWARD / GO BACKWARD | 前/倒约 1 米（4 秒） | "好的" |
| TURN LEFT / TURN RIGHT | 左/右弧线走 1.2 秒 | "好的" |
| TURN AROUND | 左转大弧约 140°（5 秒） | "好的" |
| DANCE | S 形舞（3.5 秒） | "好的" |
| FOLLOW ME | 进入行人跟随 | "好的" |
| STOP | 立即停止 | "好的，我停" |

> 命令词为英文（ESP-SR MultiNet 限制，中文命令词需迁移 IDF 原生框架），回应为中文。

## 行为速查（灯语）

| 灯 | 状态 |
|---|---|
| 灭 | 手动待机 |
| 慢单闪 | 闲逛找人 |
| 常亮 | 声控模式 |
| 双连闪 | 跟随中 |
| 快闪 | 语音确认 |

## 参数速查

| 类 | 参数 | 值 |
|---|---|---|
| 闲逛 | 速度/弧线/停顿/起步 | 1620 / 1.8s / 0.6~1.0s 随机 / 左右交替 |
| 跟随 | 检测阈值/容忍/节流 | 0.60 / 10s / 100ms |
| 跟随 | 速度分档（框宽>320/160/其余） | 1540 / 1680 / 1720 |
| 舵机 | 自主输出限幅 | ±200µs（1300~1700） |
| 声控 | 命令窗口 | 10s 连发免唤醒 |

调参思路、踩坑实录（舵机卡死真相、HFLIP 冤案、I2S 干扰识别案等 20+ 个实战判决）见 [docs/TUNING.md](docs/TUNING.md)。

## 📖 完整 DIY 教程

想从一台原车 + 一堆零件从零复刻？完整分阶段施工教程在这里：

| 文档 | 内容 |
|---|---|
| **[docs/ASSEMBLY.md](docs/ASSEMBLY.md)** | **组装实操手册**（核心教程）：7 个阶段逐步施工——桌面点亮 → 电源系统 → 读入链 → 输出链 → 跟随 → 集成；每阶段含接线表、上电前检查、验收标准、故障排查 |
| [docs/WIRING-DETAILED.md](docs/WIRING-DETAILED.md) | 24 根线接线总表（逐线明细） |
| [docs/WIRING.md](docs/WIRING.md) | 接线速查（引脚映射+分组） |
| [docs/BOM.md](docs/BOM.md) | 硬件清单与采购避坑 |
| [docs/SHOPPING.md](docs/SHOPPING.md) | 购物清单与方案背景 |
| [docs/TUNING.md](docs/TUNING.md) | 调参指南与实战坑集 |

> 施工铁律：**不要跳阶段**。每个阶段验收通过再进下一阶段，故障排查在每阶段末尾。

## 已知限制

- 语音命令词为英文（ESP-SR Arduino 库限制）；中文命令需迁移 ESP-IDF 原生框架
- 摄像头水平 FoV ~65°，跟随最佳距离 1.5~2m；跟随模式无前向避障（超声在车尾）
- 唤醒/识别在电机运行时灵敏度下降（固件已做"唤醒即停车听命令"降噪）
- 语音回应有轻微电流声（共轨供电，根治需功放独立供电）

## License

[MIT](LICENSE)

---

<div align="center">

用 ❤️ 和一大堆杜邦线制作

</div>
