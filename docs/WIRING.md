# 接线总表

全车约 24 根线，6 组。所有"丝印 D"x 对应 XIAO ESP32S3 的丝印引脚。

## 引脚映射（XIAO ESP32S3 丝印 → GPIO）

```
D0=GPIO1  D1=GPIO2  D2=GPIO3  D3=GPIO4  D4=GPIO5  D5=GPIO6
D6=GPIO43 D7=GPIO44 D8=GPIO7  D9=GPIO8  D10=GPIO9
板载黄灯 = GPIO21（低电平点亮！写 LOW 亮）
PDM 麦克风：CLK=GPIO42 / DATA=GPIO41（板内固定）
摄像头（Sense 扩展板板内固定）：
  XCLK=10  SIOD=40  SIOC=39  VSYNC=38  HREF=47  PCLK=13  DE=47
  D0=15 D1=17 D2=18 D3=16 D4=14 D5=12 D6=11 D7=48
```

## 固件引脚分配

| 功能 | 丝印 | GPIO | 方向 |
|---|---|---|---|
| CH1 转向遥控读入 | D0 | 1 | 输入（RMT 捕获） |
| CH2 油门遥控读入 | D1 | 2 | 输入（RMT 捕获） |
| CH4 模式键遥控读入 | D2 | 3 | 输入（RMT 捕获） |
| 电调信号输出 | D3 | 4 | LEDC PWM 50Hz |
| 舵机信号输出 | D4 | 5 | LEDC PWM 50Hz |
| 超声波 ECHO | D5 | 6 | 输入 |
| 功放 LRC (WS) | D7 | 44 | I2S1 |
| 功放 BCLK | D8 | 7 | I2S1（与 GND 双绞） |
| 功放 DIN | D9 | 8 | I2S1 |
| 超声波 TRIG | D10 | 9 | 输出 |
| 板载黄灯 | — | 21 | 输出（低有效） |

> ⚠️ 剩余可用引脚仅 D6(GPIO43)。TF 卡槽（SPI: D7/D8/D9/D10）与功放/超声波互斥，本方案未启用。

## 接线分组

### A. 动力
- 电池 T 插 → 车总开关 → 电调（电源）
- 电调信号线 → D3（电调红线/BEC 不接 XIAO）

### B. 接收机
- CH1/CH2/CH4 的 S 针 → TXB0104 HV1/HV2/HV3
- 接收机供电：VCC/FAN 口 → 5V 轨

### C. 电平转换 TXB0104
- HV = 5V 轨，LV = XIAO 3V3，GND = 负轨
- LV1/LV2/LV3 → XIAO D0/D1/D2

### D. 执行器
- 电调信号 → D3；舵机信号 → D4
- 舵机红 → +轨，舵机黑 → −轨

### E. 功放（MAX98357A）
- BCLK → D8（与 GND 双绞，抗振铃）
- LRC → D7、DIN → D9
- VIN → 5V 轨、GND → −轨
- GAIN 悬空 = 15dB（嫌吵接 VIN = 3dB）

### F. 供电
- UBEC 5V → +轨/−轨
- XIAO VUSB → +轨，XIAO GND → −轨
- **电解电容 470~1000µF 跨接 +轨/−轨（长脚+）——必装**：缓冲舵机+电机瞬态电流，防"大舵角+前进时 5V 轨塌陷导致舵机扭矩崩"
- 安装前用万用表电阻档预检电容：充电爬升=好，直通=击穿报废

### G. 超声波（车尾朝后）
- VCC/GND → ±轨、TRIG → D10、ECHO → D5（3.3V 兼容版直连）

## 上电/收工流程

- 上电：插电池 → 开总开关 → 听电调"滴"（ARM 自检 1 秒）→ 开遥控器（可选）
- 收工：关总开关 → 拔电池
- 接电脑调试：仅数据线（推荐把 USB 线的 VCC 红线剪断——电池供电+串口共存，避免双电源并联）
