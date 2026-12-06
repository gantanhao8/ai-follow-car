// follow_car_v1 —— 声控 + 行人跟随 + 闲逛找人 合体固件（RMT 硬件捕获 + ESP_Video 行人检测）
//
// 三模式：手动透传（开机默认）/ 声控 / 跟随（FOLLOW）
//   - CH4 按"上"：单键循环 手动→声控→跟随→手动（每按进一档）
//   - 闲置 8 秒（手动+杆子静止）：自动进入找人模式（扇形扫描）→ 发现画面中部的人自动切入跟随
//   - 声控命令（唤醒后 10 秒窗口连发免唤醒）：前进/后退/左转/右转/停止/**跟随我**/转圈/跳舞
//   - 任何模式打杆 = 回手动（抢权/急停）；遥控关机 = 双路 1500 + 回手动
// 跟随逻辑（行人检测 bbox 驱动）：
//   - bbox 水平中心偏差 → 转向（增益 1µs/px）；bbox 宽度 = 距离分档
//   - 框宽 >480 近停 / 160~480 中速 / ≤160 全速追；单帧漏检不停（目标存在性按 bboxMs 新鲜度判定）
//   - 丢失目标 >3 秒 → 停车等待；恢复即继续
// 安全继承：时间制去抖/锁存超时/掉帧保持/300ms失联宽限/命令窗口/倒车防撞/LEDC 输出
// 检测在 core0 独立任务跑（LEDC 硬件 PWM 推理期间也持续输出，车不失控）
#include <ESP_Video.h>
#include <esp_task_wdt.h>
#include "driver/rmt_rx.h"
#include "dl_detect_base.hpp"
#include "dl_detect_pico_postprocessor.hpp"
#include "dl_image_define.hpp"
#include "model_data.h"
#include "ESP_I2S.h"
#include "ESP_SR.h"
#include "voice_data.h"                    // Huihui 中文语音 PCM（gen_voice_header.ps1 生成）

// ---------- 引脚（§3.4 + §3.3 实测映射） ----------
#define PIN_CH1_STEER_IN  1
#define PIN_CH2_THRO_IN   2
#define PIN_CH4_MODE_IN   3
#define PIN_ESC_OUT       4
#define PIN_STEER_OUT     5
#define PIN_LED          21
#define PIN_SONIC_TRIG    9
#define PIN_SONIC_ECHO    6
#define CAM_SDA          40
#define CAM_SCL          39
#define CAM_XCLK         10
#define CAM_PCLK         13
#define CAM_VSYNC        38
#define CAM_DE           47
#define CAM_D0           15
#define CAM_D1           17
#define CAM_D2           18
#define CAM_D3           16
#define CAM_D4           14
#define CAM_D5           12
#define CAM_D6           11
#define CAM_D7           48

// ---------- PDM 麦克风 ----------
#define PDM_PIN_CLK  42
#define PDM_PIN_DATA 41
#define I2S_SAMPLE_RATE 16000
#define I2S_DATA_WIDTH  I2S_DATA_BIT_WIDTH_16BIT
#define SR_INPUT_FORMAT     "M"
#define SR_INPUT_CHANNELS   SR_CHANNELS_MONO
#define I2S_OUTPUT_CHANNELS I2S_SLOT_MODE_MONO

// ---------- 车控参数 ----------
#define PULSE_NEUTRAL      1500
#define ESC_FORWARD        1680     // 2026-12-03 从 1600 提速：1600 带载移动量小（实测"就动 10cm"），1680=跟随中距档实测速度
#define ESC_BACKWARD       1400
#define TURN_US            200      // 2026-12-03 从 400 收进舵机安全限幅（±200/1300~1700，原 400 输出 1100/1900 在
                                     // 卡死历史区），时长 TURN_MS 800→1200ms 配合前进=弧线走（用户要求"边转边走"）
#define TURN_MS            1200     // 转向弧线时长（2026-12-03 配合"边转边走"从 800ms 延长）
#define MOTION_TIMEOUT_MS  3000
#define CH4_UP_TH          1700
#define CH4_DOWN_TH        1300
#define STICK_OVERRIDE_US  100
#define STICK_FRAMES       3
#define ARM_MS             1000
#define SONIC_GUARD_CM      30
#define SONIC_TIMEOUT_US 20000
#define SONIC_PERIOD_MS    60

// ---------- 跟随参数（FOLLOW） ----------
#define FOLLOW_STEER_GAIN_MILLI 1000 // 偏差像素→舵机µs：1µs/px（2026-10-18 按体验调大）
#define FOLLOW_NEAR_W       480      // 框宽≥480 = 太近（<1.2m）：先停，持续 2 秒倒退拉开
#define FOLLOW_FAR_W        160      // 框宽≤160 = 远，全速追
#define FOLLOW_ESC_MID      1680     // 中距跟随速度（2026-12-03 从 1600 提速：正前 1.5~2m 常用距离落在中距档，
                                     // 与闲逛 1600 同速被感知"跟随太慢"；提速后跟随>闲逛）
#define FOLLOW_ESC_FAR      1720     // 远距追击速度
#define FOLLOW_BACK_ESC     1420     // 贴脸倒退速度
#define FOLLOW_BACK_AFTER   2000     // 贴脸持续 2 秒 → 倒退拉开距离
#define FOLLOW_LOST_MS      10000    // 丢目标容忍 10 秒（2026-12-03 从 6 秒再放宽：检测周期≈2 秒（推理~1.7s+节流），
                                     // 检出率 25~37% → 期望检出间隔 3~8 秒，旧 6 秒窗频繁跌破 → "走停走停"。
                                     // 10 秒覆盖 5~9 帧期望检出，停车概率 <10%。距离兜底=贴脸停，不撞人）
#define FOLLOW_SCORE_THR    0.60f    // 检测置信度门槛（2026-12-03 实测定值：0.75 检出率仅 12% 导致跟随间歇；
                                     // 0.40 诊断实测真人帧 0.60~0.93、画面左缘杂物幻影 0.41~0.60——0.60 滤幻影保真人，
                                     // 预期检出率 20~25%。旧 0.60 教训重新评估：当年幻影实为贴边截断框，光轴修正后复发风险低，
                                     // 若复现幻影优先补边缘截断框过滤而非回调阈值）
#define CMD_WINDOW_MS       10000    // 唤醒后命令窗口（2026-12-03 从 5 秒放宽：台架实测 5 秒过紧——用户观察车动作后
                                     // 想下一句时窗口已过期（日志实锤"需先喊 Hi ESP 唤醒"）。历史 10 秒曾出噪声幻影连发，
                                     // 但现命令门槛+看门狗已完善，恢复 10 秒试跑；每条命令续窗 10 秒）
#define FOLLOW_ENTRY_QUIET  500      // 进入跟随后的舵机静默期 ms（防首帧碎片 bbox 乱打舵）
#define IDLE_ENTER_MS       8000     // 手动+杆子静止 8 秒 → 进入找人巡游
#define ROAM_SPEED          1620     // 找人巡游速度（2026-12-03 四点收敛：1680 多→1600 少→1640 快→1620=实测两端中点）
#define ROAM_ARC_MS         1800     // 弧线段时长（2026-12-03 从 2.5s 再缩短：整周期压到 ~5s，换向更频繁）
#define ROAM_PAUSE_MS       600      // 停顿观望段基准（实际 0.6~1.0s 随机）——移动为主、偶尔短停
#define CH3_PIN             43       // D6 = CH3 灯键信号分线（语音窗口钥匙）
#define CH3_BASE_LOW        1300     // CH3 静止基线下限（偏离=按键触发）
#define CH3_BASE_HIGH       1700     // CH3 静止基线上限
// 2026-12-03 卡死真因平反（扫描标定+原车 45° 佐证）：舵机行程完好（±45°），限幅非机械极限——
// 历史卡死全发生在"大舵角+前进"组合 = **5V 轨被舵机+电机瞬态拉垮 → 扭矩崩**（轨压谷值 4.5V 实测）。
// 已装 470~1000µF 电解电容（轨压 4.8~4.9V 正常），限幅放宽至 ±200（1300~1700），离历史卡死线留裕度。
// 若再卡死 → 下一刀是换大电流 UBEC，不是收限幅。手动透传不受限（usToDuty 仍 1000~2000）
#define FOLLOW_STEER_MIN    1300
#define FOLLOW_STEER_MAX    1700

I2SClass i2s;

// ---------- 喇叭提示音（MAX98357A，I2S1 标准TX；铁律 3.2：32kHz/静音写零/BCLK 双绞） ----------
// 接线（§六 E 组）：BCLK→D8(GPIO7)、LRC→D7(GPIO44)、DIN→D9(GPIO8)、VIN→VUSB、GND
// 音调语言：每个操作独立音效（听声辨事）。初始化失败自动禁音，不影响任何功能。
I2SClass i2sAmp;
bool ampOk = false;
enum SndId : uint8_t { SND_NONE, SND_WAKE, SND_WINEND };
volatile uint8_t pendingSnd = SND_NONE;      // SR 回调上下文产生的音效请求（主循环播放）
uint8_t pendingVoiceRsp = 0;                 // 2026-12-03 命令语音回应标志（0无 1="好的" 2="好的，我停"）
                                             // 先动后说：applyVoiceCmd 只设标志，loop 末尾车已动/停后集中播

// 2026-12-03 语速修复：TTS 音频 16kHz，I2S 输出同步 16kHz（旧 32kHz 播 16k 数据=语速音调翻倍"青蛙叫"）
// 杂音修复：stereo 交错写（两槽同数据）——MAX98357A（SD 悬空）输出 (L+R)/2，mono 单槽另一槽垃圾=杂音
void ampBeep(uint16_t freq, uint16_t ms) {
  if (!ampOk) return;
  static int16_t buf[320 * 2];               // 20ms @16kHz ×2 槽
  const int n = 320;
  for (int i = 0; i < n; i++) {
    int16_t v = (int16_t)(4000.0f * sinf(2 * PI * freq * i / 16000.0f));
    buf[2 * i] = v; buf[2 * i + 1] = v;
  }
  uint32_t total = (uint32_t)ms * 16, sent = 0;
  while (sent < total) {
    uint32_t chunk = (total - sent < (uint32_t)n) ? (total - sent) : (uint32_t)n;
    i2sAmp.write(buf, chunk * 4);
    sent += chunk;
  }
}
void ampSilence(uint16_t ms) {
  if (!ampOk) return;
  static int16_t zbuf[320 * 2] = {0};        // 静音期写零（铁律 3.2：绝不能停时钟）
  const int n = 320;
  uint32_t total = (uint32_t)ms * 16, sent = 0;
  while (sent < total) {
    uint32_t chunk = (total - sent < (uint32_t)n) ? (total - sent) : (uint32_t)n;
    i2sAmp.write(zbuf, chunk * 4);
    sent += chunk;
  }
}
// 中文语音播放：PCM 流式 stereo 交错写，音量 /5（GAIN 15dB；/6 实测"在"字尾音被轨噪声掩盖，提电平改善信噪比）。
// 2026-12-03 供数块 320→3200 样本：小块高频 write 疏于供数会 DMA 欠载（实测"在"字吃字），大块由库内部分灌
// ESP32 flash 内存映射，int16 数组直接下标访问（pgm_read_word 在 ESP32 兼容层是 4 字节读取，勿用）
void ampPlayPCM(const int16_t *pcm, uint32_t samples) {
  if (!ampOk) return;
  static int16_t buf[3200 * 2];
  const int per = 3200;
  uint32_t sent = 0;
  while (sent < samples) {
    int chunk = (samples - sent < (uint32_t)per) ? (int)(samples - sent) : per;
    for (int i = 0; i < chunk; i++) {
      int16_t v = (int16_t)(((int32_t)pcm[sent + i]) / 5);
      buf[2 * i] = v; buf[2 * i + 1] = v;
    }
    i2sAmp.write(buf, chunk * 4);
    sent += chunk;
  }
}
void sndWake()    { ampPlayPCM(snd_zai, sizeof(snd_zai) / 2); }    // "我在"
void sndCmdOk()   { ampPlayPCM(snd_hao, sizeof(snd_hao) / 2); }    // "好的"
void sndStopOk()  { ampPlayPCM(snd_ting, sizeof(snd_ting) / 2); }  // "好的，我停"
void sndWinEnd()  { ampBeep(500, 200); }                                 // 低音：命令窗过期，需重新唤醒
void sndFwd()     { ampBeep(800, 90); ampBeep(1200, 90); ampBeep(1600, 120); }
void sndBack()    { ampBeep(1600, 90); ampBeep(1200, 90); ampBeep(800, 120); }
void sndLeft()    { ampBeep(600, 250); }
void sndRight()   { ampBeep(1400, 250); }
void sndStop()    { for (int i = 0; i < 3; i++) { ampBeep(2000, 70); ampSilence(60); } }
void sndFollow()  { ampBeep(800, 80); ampBeep(1000, 80); ampBeep(1200, 80); ampBeep(1600, 120); }
void sndSpin()    { for (int i = 0; i < 4; i++) { ampBeep(1000, 90); ampBeep(600, 90); } }
void sndDance()   { for (int i = 0; i < 3; i++) { ampBeep(1000, 80); ampBeep(1400, 80); } }
void sndReverse() { ampBeep(400, 400); }                                 // 贴脸倒退警示
void sndOverride(){ ampBeep(600, 100); ampSilence(60); ampBeep(600, 100); }  // 打杆夺回

enum { SR_CMD_FORWARD, SR_CMD_BACKWARD, SR_CMD_LEFT, SR_CMD_RIGHT, SR_CMD_STOP, SR_CMD_FOLLOW, SR_CMD_SPIN, SR_CMD_DANCE };
// 中文语音版命令表（拼音）保留在 git 注释：Arduino ESP_SR 库硬编码英语（flite_g2p + EN 模型过滤），
// mn7_cn 中文模型必崩 LoadProhibited（2026-10-18 源码实锤）。中文语音需迁移 IDF 原生框架（专项）。
static const sr_cmd_t sr_commands[] = {
  {SR_CMD_FORWARD,  "GO FORWARD"},
  {SR_CMD_FORWARD,  "MOVE AHEAD"},
  {SR_CMD_BACKWARD, "GO BACKWARD"},
  {SR_CMD_BACKWARD, "BACK UP"},
  {SR_CMD_LEFT,     "TURN LEFT"},
  {SR_CMD_RIGHT,    "TURN RIGHT"},
  {SR_CMD_STOP,     "STOP"},
  {SR_CMD_STOP,     "BRAKE"},
  {SR_CMD_FOLLOW,   "FOLLOW ME"},
  {SR_CMD_SPIN,     "TURN AROUND"},
  {SR_CMD_SPIN,     "SPIN"},
  {SR_CMD_DANCE,    "DANCE"},
};

// ---------- 状态 ----------
enum CarMode { MODE_MANUAL, MODE_VOICE, MODE_FOLLOW };
volatile CarMode carMode = MODE_MANUAL;
volatile int8_t  pendingCmd = -1;
uint16_t voiceThrottle = PULSE_NEUTRAL;
uint32_t motionDeadline = 0;
uint32_t steerPulseUntil = 0;
uint16_t steerPulseWidth = PULSE_NEUTRAL;
bool     upLatched = false;                // CH4"上"键锁存（2026-10-18 双键位版）
bool     downLatched = false;              // CH4"下"键锁存
uint32_t upLatchMs = 0, downLatchMs = 0;   // 锁存时刻（500ms 自动超时防卡死）
uint32_t ch4HighSince = 0;                 // 上键超阈值起始时刻（时间制去抖）
uint32_t ch4LowSince = 0;                  // 下键低阈值起始时刻
uint8_t  stickHitCnt = 0;
uint32_t lastPrint = 0;
uint32_t ledPulseUntil = 0;
uint32_t lastSonic = 0;
uint16_t sonicCm = 999;
bool     revGuardLatch = false;
uint32_t trickUntil = 0;                   // 彩蛋动作结束时刻（0=无）
uint8_t  trickKind = 0;                    // 1=转圈 2=跳舞
volatile uint32_t cmdWindowUntil = 0;      // 命令窗口截止时刻
volatile uint32_t wakePauseUntil = 0;      // 2026-12-03 唤醒静默期：唤醒/语音动作后车停降噪（电机噪声实测淹没命令词识别
                                           // ——电池跑车命令全失效、台架静止全成功），窗口期与动作后 2 秒内闲逛挂起、
                                           // detectTask 推理暂停（跨任务读取，volatile）
volatile uint8_t wakeStopNow = 0;          // 2026-12-03 唤醒直停一次性标志：SR 回调直停 1500 后，主循环当圈末尾的
                                           // 闲逛弧线帧（writeServo）会覆盖直停 = 实测"唤醒瞬间右打满一下再回正"；
                                           // 本标志强制本圈输出中位，下一圈起静默期逻辑自然接管
volatile bool     srmInCmd = false;        // SR 引擎当前处于命令监听模式
volatile int8_t   pendingSRMode = -1;      // SR 模式切换请求（-1=无；回调只记标记，主循环执行 setMode——防 SR 内部锁死锁，2026-10-18）
// ---------- 遥控输入：RMT 硬件捕获（2026-10-17 终极修复 v2） ----------
// GPIO 中断会被 esp-dl 推理的中断延迟拖出 ±1.2ms 误差（实测 CH4=2751µs），
// RMT 是独立硬件外设计数脉宽，完全免疫 CPU 负载。
#include "driver/rmt_rx.h"
volatile uint32_t pwCh[3] = {0, 0, 0};
volatile uint32_t pwMs[3] = {0, 0, 0};
static rmt_channel_handle_t rmtChan[3] = {nullptr, nullptr, nullptr};
static rmt_symbol_word_t rmtBuf[3][8];
static volatile bool rmtArmed[3] = {false, false, false};
static const int rmtPins[3] = {PIN_CH1_STEER_IN, PIN_CH2_THRO_IN, PIN_CH4_MODE_IN};

struct RmtDbg { uint32_t ms; uint16_t d0, l0, d1, l1; uint8_t n; };
volatile RmtDbg dbg[3] = {};

bool IRAM_ATTR rmtDoneCb(rmt_channel_handle_t chan, const rmt_rx_done_event_data_t *e, void *u) {
  int idx = (int)(intptr_t)u;
  rmtArmed[idx] = false;                     // 缓冲收满，等主循环重新武装
  if (e->num_symbols >= 1) {
    const rmt_symbol_word_t *s0 = &e->received_symbols[0];
    dbg[idx].ms = millis();
    dbg[idx].d0 = s0->duration0; dbg[idx].l0 = s0->level0;
    dbg[idx].d1 = s0->duration1; dbg[idx].l1 = s0->level1;
    dbg[idx].n = (e->num_symbols > 255) ? 255 : e->num_symbols;
  }
  if (e->num_symbols >= 1) {
    for (int k = e->num_symbols - 1; k >= 0; k--) {
      const rmt_symbol_word_t *s = &e->received_symbols[k];
      if (s->level0 == 1) {                  // 高电平段 = 脉宽
        uint32_t w = s->duration0;           // 1 tick = 1µs
      // 2026-10-18 过滤收紧 800~2200：链路建立期的超宽稳定脉冲（曾致舵机机械超程卡死）拒收
      if (w > 800 && w < 2200) { pwCh[idx] = w; pwMs[idx] = millis(); break; }
      }
    }
  }
  return false;
}

void rmtInit() {
  for (int i = 0; i < 3; i++) {
    rmt_rx_channel_config_t cfg = {};
    cfg.gpio_num = (gpio_num_t)rmtPins[i];
    cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    cfg.resolution_hz = 1000000;             // 1 tick = 1µs
    cfg.mem_block_symbols = 48;              // S3 每通道 48 words（SOC_RMT_MEM_WORDS_PER_CHANNEL）
    esp_err_t err = rmt_new_rx_channel(&cfg, &rmtChan[i]);
    if (err != ESP_OK) {
      Serial.printf("× RMT[%d] 创建失败 err=0x%x\n", i, err);
      continue;
    }
    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = rmtDoneCb;
    rmt_rx_register_event_callbacks(rmtChan[i], &cbs, (void *)(intptr_t)i);
    rmt_enable(rmtChan[i]);
  }
}

void rmtArm(int i) {
  if (!rmtChan[i] || rmtArmed[i]) return;
  rmt_receive_config_t rc = {};
  rc.signal_range_min_ns = 1000;             // 1µs
  rc.signal_range_max_ns = 3000000;          // 3ms 空闲切帧：每条脉宽独立成一段
  rmt_receive(rmtChan[i], rmtBuf[i], sizeof(rmtBuf[i]), &rc);
  rmtArmed[i] = true;
}

unsigned lastCh[3] = {0, 0, 0};
uint8_t  dropCnt[3] = {0, 0, 0};
uint32_t txLostSince = 0;
uint32_t idleSince = 0;                    // 杆子静止起始时刻
bool     seekActive = false;               // 找人模式进行中（闲置自动找人）
uint32_t seekCooldownUntil = 0;            // 打杆夺回后的冷却期（期内不再自动找人）
uint32_t seekPhaseUntil = 0;               // 当前扫描段截止
uint8_t  seekPhase = 0;                    // 0=左停 1=回中 2=右停 3=回中
uint8_t  seekBreakCnt = 0;                 // 闲逛打断计数（2026-12-02 毛刺防护：连续3帧偏离才判定夺回）
bool     roamFlip = false;                 // 闲逛起步左右交替标志（2026-12-03：random 未播种序列固定致恒右起步）
uint32_t followEntryMs = 0;                // 进入跟随的时刻（静默期用）
int      followSteerSm = PULSE_NEUTRAL;    // 跟随转向平滑值（2026-12-02 变化率限幅用）
uint32_t inferBusyEndMs = 0;               // 推理结束时刻（读数冷却窗用）
uint32_t clampedSince = 0;                 // 贴脸起始时刻（倒退判定用）
bool     txOk = false;                     // 遥控信号有效（全局：声控命令需判断）
bool     sticksIdle = false;               // 杆子回中静止（全局：声控自主动作需判断）
int      lastSeenX1 = 320, lastSeenX2 = 320;  // 最后一次检出人的 bbox（丢失寻回用）
bool     ch3InBand = true;                 // CH3 在基线带内（按键触发用）
uint32_t ch3TrigMs = 0;                    // CH3 最近触发时刻（打印节流）

// 读通道：RMT 硬件持续捕获；120ms 无新脉宽=通道消失
// CH4（idx=2）为键控通道：不做丢帧回放（回放旧脉宽会把按键状态机毒死，2026-10-18 卡死案）
unsigned readCh(uint8_t idx) {
  rmtArm(idx);
  uint32_t w, m;
  noInterrupts(); w = pwCh[idx]; m = pwMs[idx]; interrupts();
  if (m && millis() - m < 120) { lastCh[idx] = w; dropCnt[idx] = 0; return w; }
  if (idx != 2 && lastCh[idx] && dropCnt[idx] < 3) { dropCnt[idx]++; return lastCh[idx]; }
  lastCh[idx] = 0; dropCnt[idx] = 0;
  return 0;
}

// ---------- 视觉共享快照（检测任务写 / loop 读） ----------
portMUX_TYPE bboxMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool     bboxValid = false;
volatile bool     bboxClipped = false;     // 框贴画面边缘（身体出画）：中心可信/宽度虚高（2026-12-03 从"整框丢弃"改为"打标记"）
volatile uint32_t bboxMs = 0;
volatile int      bboxX1 = 0, bboxY1 = 0, bboxX2 = 0, bboxY2 = 0;
volatile bool     camStreamOk = false;
volatile bool     inferBusy = false;         // 推理占用灯：true 期间 ISR 读数有抖动，抢权/急停暂停采样

// ---------- LEDC 输出 ----------
uint32_t usToDuty(uint16_t us) { return (uint32_t)constrain(us, 1000, 2000) * 16384UL / 20000UL; }
void writeServo(uint8_t pin, uint16_t us) { ledcWrite(pin, usToDuty(us)); }

void onSrEvent(sr_event_t event, int command_id, int phrase_id) {
  // 2026-10-18 防死锁：回调运行在 esp-sr 任务里，setMode 会拿 SR 内部锁——
  // 改为只记录请求，主循环统一执行（修复启动后 ~43s 静默挂死：SR 内部状态转换与回调抢锁）
  switch (event) {
    case SR_EVENT_WAKEWORD:
      Serial.println(">>> [语音] 唤醒！(Hi ESP) — 窗口内连发免唤醒");
      ledPulseUntil = millis() + 300;
      cmdWindowUntil = millis() + CMD_WINDOW_MS;
      wakePauseUntil = millis() + CMD_WINDOW_MS;   // 唤醒即静默：闲逛挂起，车停降噪听命令
      // 2026-12-03 立即直停：静默期下一圈 loop 才生效，闲逛弧线帧（如右满 1700）会多输出一帧
      // = 实测"唤醒瞬间右打满一下再回正"的过渡帧。ledcWrite 为寄存器级原子写，SR 任务上下文安全
      writeServo(PIN_ESC_OUT, PULSE_NEUTRAL);
      writeServo(PIN_STEER_OUT, PULSE_NEUTRAL);
      wakeStopNow = 1;                     // 本圈末尾输出强制中位（防闲逛弧线帧覆盖直停）
      srmInCmd = true;
      pendingSRMode = SR_MODE_COMMAND;
      pendingSnd = SND_WAKE;               // 唤醒音（标志转交主循环播，回调上下文不碰 I2S）
      break;
    case SR_EVENT_TIMEOUT:
      // 引擎自带超时：窗口未过期则保持命令监听，过期才回唤醒待命
      if (millis() < cmdWindowUntil) { pendingSRMode = SR_MODE_COMMAND; srmInCmd = true; }
      else { pendingSRMode = SR_MODE_WAKEWORD; srmInCmd = false; }
      break;
    case SR_EVENT_COMMAND:
      if (millis() < cmdWindowUntil) {
        pendingCmd = command_id;
        cmdWindowUntil = millis() + CMD_WINDOW_MS;   // 每条命令续窗
        ledPulseUntil = millis() + 300;
      } else {
        Serial.println(">>> [语音] 需先喊 Hi ESP 唤醒");
      }
      srmInCmd = true;
      pendingSRMode = SR_MODE_COMMAND;     // 窗口期内保持命令监听
      break;
  }
}

// ---------- 声控命令落地 ----------
// 2026-12-03 方案A放开：手动模式语音自主命令不再要求 txOk（原为毛刺防护，实为误伤——
// 无遥控纯语音开车是核心场景；毛刺的 sticksIdle 瞬断反而天然挡毛刺帧）。2.5s 看门狗兜底不变。
void applyVoiceCmd(uint32_t now) {
  if (pendingCmd < 0) return;
  const char *name = "?";
  switch (pendingCmd) {
    case SR_CMD_FORWARD:
      if (carMode == MODE_VOICE) { voiceThrottle = ESC_FORWARD; name = "FORWARD"; pendingVoiceRsp = 1; }
      else if (carMode == MODE_MANUAL && sticksIdle) { voiceThrottle = ESC_FORWARD; motionDeadline = now + 4000; name = "FORWARD(自主4s)"; pendingVoiceRsp = 1; }
      else name = "FORWARD(仅声控模式)";
      break;
    case SR_CMD_BACKWARD:
      if (carMode == MODE_VOICE) { voiceThrottle = ESC_BACKWARD; name = "BACKWARD"; pendingVoiceRsp = 1; }
      else if (carMode == MODE_MANUAL && sticksIdle) { voiceThrottle = ESC_BACKWARD; motionDeadline = now + 4000; name = "BACKWARD(自主4s)"; pendingVoiceRsp = 1; }
      else name = "BACKWARD(仅声控模式)";
      break;
    case SR_CMD_LEFT:
      // 2026-12-03 边转边走：转向 + 同步前进 1600（用户要求弧线走，不打死舵原地不动）
      if (carMode == MODE_VOICE) { steerPulseWidth = PULSE_NEUTRAL - TURN_US; steerPulseUntil = now + TURN_MS; voiceThrottle = 1600; name = "LEFT"; pendingVoiceRsp = 1; }
      else if (carMode == MODE_MANUAL && sticksIdle) { steerPulseWidth = PULSE_NEUTRAL - TURN_US; steerPulseUntil = now + TURN_MS; voiceThrottle = 1600; motionDeadline = now + 1500; name = "LEFT(自主)"; pendingVoiceRsp = 1; }
      else name = "LEFT(仅声控模式)";
      break;
    case SR_CMD_RIGHT:
      if (carMode == MODE_VOICE) { steerPulseWidth = PULSE_NEUTRAL + TURN_US; steerPulseUntil = now + TURN_MS; voiceThrottle = 1600; name = "RIGHT"; pendingVoiceRsp = 1; }
      else if (carMode == MODE_MANUAL && sticksIdle) { steerPulseWidth = PULSE_NEUTRAL + TURN_US; steerPulseUntil = now + TURN_MS; voiceThrottle = 1600; motionDeadline = now + 1500; name = "RIGHT(自主)"; pendingVoiceRsp = 1; }
      else name = "RIGHT(仅声控模式)";
      break;
    case SR_CMD_STOP:
      voiceThrottle = PULSE_NEUTRAL; motionDeadline = 0; trickUntil = 0;
      // 立即停车（语音回应在 loop 末尾集中播——先动后说，语音不阻塞控制）
      writeServo(PIN_ESC_OUT, PULSE_NEUTRAL);
      writeServo(PIN_STEER_OUT, PULSE_NEUTRAL);
      pendingVoiceRsp = 2;
      if (carMode == MODE_FOLLOW) { carMode = MODE_VOICE; name = "STOP(退出跟随)"; }
      else name = "STOP";
      break;
    case SR_CMD_SPIN:
      // 2026-12-03 动作包升级：左满舵（左舵角20°>右10°，半径小）转 5 秒≈140° 大弧，观感"转了个身"；手动模式放开
      if (carMode == MODE_VOICE || carMode == MODE_MANUAL) { trickKind = 1; trickUntil = millis() + 5000; name = "TURN AROUND(左转大弧5s)"; pendingVoiceRsp = 1;
        if (trickUntil + 2000 > wakePauseUntil) wakePauseUntil = trickUntil + 2000; }   // 动作后安静 2 秒
      else name = "TURN AROUND(仅声控模式)";
      break;
    case SR_CMD_DANCE:
      // 2026-12-03 动作包升级：S形舞——前进中左右满舵交替 3.5 秒；手动模式放开
      if (carMode == MODE_VOICE || carMode == MODE_MANUAL) { trickKind = 2; trickUntil = millis() + 3500; name = "DANCE(S形舞3.5s)"; pendingVoiceRsp = 1;
        if (trickUntil + 2000 > wakePauseUntil) wakePauseUntil = trickUntil + 2000; }
      else name = "DANCE(仅声控模式)";
      break;
    case SR_CMD_FOLLOW:
      // 2026-12-03 方案A：MANUAL 也放行（无遥控语音直达跟随），顺带清闲逛态
      if (carMode == MODE_VOICE || carMode == MODE_MANUAL) {
        carMode = MODE_FOLLOW; voiceThrottle = PULSE_NEUTRAL;
        followEntryMs = millis(); seekActive = false;
        name = "FOLLOW ME(进入跟随)"; pendingVoiceRsp = 1;
      }
      else name = "FOLLOW ME(跟随中无需重复)";
      break;
  }
  if ((pendingCmd == SR_CMD_FORWARD || pendingCmd == SR_CMD_BACKWARD) && carMode == MODE_VOICE)
    motionDeadline = now + MOTION_TIMEOUT_MS;
  Serial.printf(">>> [语音] 执行命令: %s (模式:%s)\n", name,
                carMode == MODE_FOLLOW ? "跟随" : carMode == MODE_VOICE ? "声控" : "手动");
  pendingCmd = -1;
}

// ---------- 视觉：检测任务（core1） ----------
ESPVideoClass video;
ESPVideoCaptureDevClass capture_dev;

class PedPico : public dl::detect::DetectImpl {
public:
    PedPico() {
        m_model = new dl::Model((const char *)ped_model_espdl, "pedestrian_detect_pico_s8_v1.espdl",
                                fbs::MODEL_LOCATION_IN_FLASH_RODATA);
        m_model->minimize();
        m_image_preprocessor = new dl::image::ImagePreprocessor(m_model, {0, 0, 0}, {1, 1, 1});
        m_postprocessor = new dl::detect::PicoPostprocessor(m_model, m_image_preprocessor, FOLLOW_SCORE_THR, 0.5f, 10,
                                                            {{8, 8, 4, 4}, {16, 16, 8, 8}, {32, 32, 16, 16}});
    }
};
PedPico *detector = nullptr;

void camStart() {
    ESPVideoCamConfigClass cam_config;
    cam_config.begin(0, CAM_SCL, CAM_SDA);
    ESPVideoDVPPinsConfigClass dvp_pins;
    dvp_pins.begin(CAM_VSYNC, CAM_DE, CAM_PCLK, CAM_XCLK, CAM_D0, CAM_D1, CAM_D2, CAM_D3, CAM_D4, CAM_D5, CAM_D6,
                   CAM_D7);
    ESPVideoDVPConfigClass dvp_config;
    dvp_config.begin(cam_config, dvp_pins, 10000000);
    if (!video.begin(dvp_config)) { Serial.println("× DVP 初始化失败"); return; }
    if (!capture_dev.begin(ESP_VIDEO_DVP_DEVICE_NAME, 2)) { Serial.println("× capture 打开失败"); return; }
    // 2026-12-03 HFLIP 冤案平反：本调用已删除。历史误判链——墙在车右、框在画面左缘被误读为"镜像"，
    // 实为光轴右偏 15° 把墙压进视野左深处（无需镜像即可解释）；加 HFLIP 反把正常画面翻成镜像，
    // 光轴居中后转向反向暴露（台架判别实锤：站车左、框心 595 画面右缘）。sensor 原始画面 = 正常态。
    // 判据备忘：验证画面几何必须先归正光轴，否则偏移会掩盖/伪造镜像证据。
    if (!capture_dev.startCapture()) { Serial.println("× 流启动失败"); return; }
    camStreamOk = true;
    Serial.println("摄像头出流 OK");
}

void detectTask(void *arg) {
    esp_task_wdt_add(NULL);                // 检测任务挂看门狗（挂死 → panic + 调用栈回溯）
    Serial.println("[视觉] 检测任务启动 (core0)");
    while (true) {
        esp_task_wdt_reset();
        // 2026-10-17 乱动根因修复：推理只在 FOLLOW 模式跑（手动/声控零干扰），
        // 且任务钉在 core0——此前与主循环同在 core1，pulseIn 被推理切片撕碎，遥控读数全垃圾
        // 2026-12-03 唤醒静默期暂停推理：闲逛听命令的窗口期不需要视觉，而推理的 PSRAM 缓存风暴是
        // 5V 轨持续噪声源——停掉它让"我在"播报和命令识别落在最干净的供电窗口。
        // 仅限闲逛静默（跟随模式唤醒不暂停推理，否则跟随瞎 10 秒）
        bool roamSilent = seekActive && (millis() < wakePauseUntil);
        if (!camStreamOk || (carMode != MODE_FOLLOW && !seekActive) || roamSilent) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        ESPVideoBufferClass buf = capture_dev.captureBuffer();
        if (!buf.valid()) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }

        dl::image::img_t img;
        img.data = buf.data();
        img.width = buf.getWidth();
        img.height = buf.getHeight();
        img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_YUYV;

        inferBusy = true;
        auto &res = detector->run(img);
        inferBusy = false;
        inferBusyEndMs = millis();
        portENTER_CRITICAL(&bboxMux);
        if (!res.empty()) {
            auto &r = *res.begin();              // 取最高分第一条
            int bx1 = (int)r.box[0], bx2 = (int)r.box[2];
            // 2026-12-03 重构：贴边框不再整框丢弃（旧做法误杀"人站车侧面"的正当跟随——人在画面边缘
            // 是必然几何）。改打标记 bboxClipped：中心位置（转向信号）照用，宽度（距离信号）在
            // 贴脸/认领处分别处理。窄碎片仍丢弃。
            bool fragment = ((bx2 - bx1) < 40) && (bx1 < 30 || bx2 > 610);
            if (!fragment) {
                bboxX1 = bx1; bboxY1 = (int)r.box[1];
                bboxX2 = bx2; bboxY2 = (int)r.box[3];
                // 单侧贴边=身体出画（宽度虚高）→ 标记豁免距离判定；
                // 双侧贴边=框比画面宽=人真贴脸（<0.8m）→ 不标记，保留贴脸停/倒退
                bboxClipped = ((bx1 <= 8) != (bx2 >= 632));
                bboxValid = true;
                bboxMs = millis();
            }
        }
        // 空帧不清 bboxValid（2026-10-18 修复）：目标存在性由 bboxMs 新鲜度判定，
        // 否则远距稀疏检测（成簇出现）会被单帧漏检打成"丢失"→ 跟一下停一下
        portEXIT_CRITICAL(&bboxMux);
        // 推理节流 100ms（2026-12-03 从 300ms 缩短）：RMT 硬件捕获已免疫推理干扰，
        // 打杆夺回另有 inferBusy 门控+200ms 余震窗——节流只影响检测帧率（周期≈2s→≈1.8s），
        // 检出更密 → 断流更短 → 跟随更连续
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// ---------- 模式名 ----------
const char *modeName() {
    return carMode == MODE_FOLLOW ? "跟随" : carMode == MODE_VOICE ? "声控" : "手动";
}

void setup() {
    Serial.begin(115200);
    // 2026-10-18 挂死诊断：任务看门狗（15 秒无喂狗 = panic + 完整调用栈回溯打印）
    esp_task_wdt_config_t twdt_cfg = {};
    twdt_cfg.timeout_ms = 15000;
    twdt_cfg.idle_core_mask = 0;
    twdt_cfg.trigger_panic = true;
    if (esp_task_wdt_init(&twdt_cfg) == ESP_ERR_INVALID_STATE) esp_task_wdt_reconfigure(&twdt_cfg);
    esp_task_wdt_add(NULL);                // 主循环任务挂看门狗
    pinMode(PIN_LED, OUTPUT);
    pinMode(PIN_SONIC_TRIG, OUTPUT);
    digitalWrite(PIN_SONIC_TRIG, LOW);
    pinMode(PIN_SONIC_ECHO, INPUT);
    pinMode(PIN_CH1_STEER_IN, INPUT_PULLDOWN);
    pinMode(PIN_CH2_THRO_IN, INPUT_PULLDOWN);
    pinMode(PIN_CH4_MODE_IN, INPUT_PULLDOWN);
    pinMode(CH3_PIN, INPUT_PULLDOWN);      // CH3 灯键信号分线（语音窗口钥匙）
    // RMT 硬件捕获遥控脉宽（推理零干扰，2026-10-17 终极修复 v2）
    rmtInit();

    bool oe = ledcAttach(PIN_ESC_OUT, 50, 14);
    bool os = ledcAttach(PIN_STEER_OUT, 50, 14);
    if (!oe || !os) {
        Serial.println("!! LEDC 挂载失败 !!");
        while (1) { digitalWrite(PIN_LED, (millis() / 100) & 1); delay(40); }
    }
    writeServo(PIN_ESC_OUT, PULSE_NEUTRAL);
    writeServo(PIN_STEER_OUT, PULSE_NEUTRAL);
    uint32_t t0 = millis();
    while (millis() - t0 < ARM_MS) {
        digitalWrite(PIN_LED, (millis() / 100) & 1);
        delay(30);
    }
    digitalWrite(PIN_LED, HIGH);       // 板载灯低电平点亮（铁律 3.4）：待机熄灯 = 写高

    i2s.setTimeout(1000);
    i2s.setPinsPdmRx(PDM_PIN_CLK, PDM_PIN_DATA);
    i2s.begin(I2S_MODE_PDM_RX, I2S_SAMPLE_RATE, I2S_DATA_WIDTH, I2S_OUTPUT_CHANNELS, I2S_STD_SLOT_RIGHT);
    bool ok = ESP_SR.begin(i2s, sr_commands, sizeof(sr_commands) / sizeof(sr_cmd_t),
                           SR_INPUT_CHANNELS, SR_MODE_WAKEWORD, SR_INPUT_FORMAT);
    Serial.println(ok ? "ESP_SR started OK" : "ESP_SR FAILED to start!");
    if (!ok) {
        writeServo(PIN_ESC_OUT, PULSE_NEUTRAL);
        writeServo(PIN_STEER_OUT, PULSE_NEUTRAL);
        while (1) delay(1000);
    }
    ESP_SR.onEvent(onSrEvent);

    // 喇叭提示音（2026-12-03 重构：I2S1 播放实测干扰 SR 命令识别（提示音版命令全失效、禁音版恢复），
    // 降频保命——只保留唤醒嘀（150ms/次唤醒），命令反馈走灯语快闪。观察干扰是否复现，复现则彻底弃用 I2S1）
    i2sAmp.setPins(7, 44, 8);
    ampOk = i2sAmp.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
    Serial.println(ampOk ? "功放 OK（仅唤醒嘀模式）" : "功放初始化失败，提示音禁用");

    Serial.println("加载行人模型（425KB）...");
    detector = new PedPico();
    camStart();
    xTaskCreatePinnedToCore(detectTask, "detect", 8192, NULL, 1, NULL, 0);

    Serial.println("follow_car_v1 就绪：默认手动 | CH4上=切声控 | FOLLOW ME=跟随 | 打杆/急停随时夺回");
}

void loop() {
  esp_task_wdt_reset();                  // 喂狗（挂死 15 秒 → panic + 调用栈回溯）
  uint32_t now = millis();

  // ---- 0. 语音模式切换与窗口过期（2026-10-18 防死锁：setMode 移出回调，主循环统一执行）----
  if (pendingSRMode >= 0) { ESP_SR.setMode((sr_mode_t)pendingSRMode); pendingSRMode = -1; }
  if (srmInCmd && millis() > cmdWindowUntil) {
    ESP_SR.setMode(SR_MODE_WAKEWORD);
    srmInCmd = false;
  }
  // ---- 0.5 SR 回调产生的语音回应（必须在 setMode 之后播放：播放阻塞 ~1.3s，
  //      若先行会延迟引擎切 COMMAND 模式 → 用户抢在"我在"期间喊的命令被引擎丢弃）----
  if (pendingSnd != SND_NONE) {
    if (pendingSnd == SND_WAKE) sndWake();
    pendingSnd = SND_NONE;
  }

  // ---- 1. 读遥控（RMT 硬件捕获，全模式统一，掉帧 3 次内沿用旧值） ----
  unsigned ch1 = readCh(0);
  unsigned ch2 = readCh(1);
  unsigned ch4 = readCh(2);
  // 2026-12-02 收紧：CH1+CH2 双通道同帧新鲜才认在线——真实遥控三通道持续帧流，
  // 孤立噪声毛刺几乎不可能同时骗过两个主通道（CH4 是点动键不参与在线判定）。
  // 副作用（已知可接受）：单通道断芯会触发失联退档；无遥控时 CH4 无法切入声控（按键状态机需 txOk）。
  txOk = (ch1 != 0 && ch2 != 0);
  uint16_t inSteer = (ch1 == 0) ? PULSE_NEUTRAL : ch1;
  uint16_t inThro  = (ch2 == 0) ? PULSE_NEUTRAL : ch2;

  // ---- 1.5 闲置自动找人（2026-10-18 冷却版）：手动+杆子静止 8 秒 → 扫视找主人；找到自动跟随。
  //      打杆夺回后 60 秒冷却——不再出现"夺回后 8 秒又接管"的抢夺循环 ----
  sticksIdle = (abs((int)inSteer - PULSE_NEUTRAL) <= 60) && (abs((int)inThro - PULSE_NEUTRAL) <= 60);
  if (carMode == MODE_MANUAL && sticksIdle && now > seekCooldownUntil) {
    if (idleSince == 0) idleSince = now;
    seekBreakCnt = 0;                      // 杆子回中：毛刺打断计数清零
    if (!seekActive && now - idleSince > IDLE_ENTER_MS) {
      seekActive = true;
      // 2026-12-03 起步左右交替（替代 random）：random() 未播种时序列固定，实测十几轮恒右弧起步。
      // 静态标志交替：这次左弧起步、下次右弧起步，确定性均等
      roamFlip = !roamFlip;
      seekPhase = roamFlip ? 0 : 2;
      seekPhaseUntil = now + ROAM_ARC_MS;
      Serial.println(">>> [闲逛] 闲置超时，启动找人扫描…");
    }
  } else {
    idleSince = 0;
    // 2026-12-02 修复：原此处无条件清零 motionDeadline，导致声控模式 3 秒看门狗失效
    //（FORWARD/BACKWARD 永不停）+ 闲逛冷却期内语音自主命令被秒清（打印执行但车不动）。
    // 2026-12-03 补 txOk 门槛：单通道毛刺帧 sticksIdle=false 会秒杀刚设的 motionDeadline
    //（实车症状：语音应答"好的"播了、车输出一帧即停——电调对 20ms 单帧无响应 = "说好的但不走"）。
    // 真打杆是双通道持续帧流 txOk=true 照样秒断。
    if (!sticksIdle && txOk) motionDeadline = 0;
    if (seekActive) {
      // 2026-12-02 毛刺防护：孤立毛刺单帧偏离中位带不再打断闲逛（打断=60 秒冷却重罚）。
      // 连续 3 帧（真实打杆是 20ms 周期持续帧流）或切出手动模式才判定夺回。
      // 2026-12-03 补 txOk 门槛：RMT 的 120ms 新鲜度保持会把单通道毛刺放大成 2~4 帧"连续偏离"
      //（实车台架：CH1=810/CH2=0 一帧毛刺 → 3 帧计数凑满 → 60 秒冷却误罚）。真打杆时 CH1/CH2
      // 同时有帧流 → txOk=true；单通道毛刺 → txOk=false → 不计数。
      if (carMode != MODE_MANUAL || (txOk && ++seekBreakCnt >= 3)) {
        seekActive = false;
        seekCooldownUntil = now + 60000;   // 打杆/切模式退出后：60 秒冷却，绝不抢回来
        Serial.println(">>> [闲逛] 结束（60 秒内不再自动找人）");
      }
    }
  }

  // ---- 2. 模式与安全 ----
  if (!txOk) {
    if (txLostSince == 0) txLostSince = now;
    // 2026-10-17：FOLLOW 模式豁免——推理的 PSRAM 缓存风暴会让 pulseIn 读数暂死，
    // 属常态而非真失联；此时掉档会把跟随打回手动。真失联退档仅在非跟随模式生效。
    if (now - txLostSince > 300 && carMode != MODE_FOLLOW) {
      carMode = MODE_MANUAL;
      voiceThrottle = PULSE_NEUTRAL;
      stickHitCnt = 0; upLatched = false; downLatched = false; ch4HighSince = 0; ch4LowSince = 0;
    }
  } else {
    txLostSince = 0;
    // ---- 锁存器 500ms 自动超时（2026-10-18 卡死案修复：无论读数如何抽风，按下 0.5s 后必然解锁）----
    if (upLatched && now - upLatchMs > 500) upLatched = false;
    if (downLatched && now - downLatchMs > 500) downLatched = false;
    // ---- CH4 单键循环（2026-10-18 终版）：遥控器"下"键硬件失灵（RMT 实测按下时输出中位），
    //      "上"键可靠 → 单键循环：手动→声控→跟随→手动，每按进一档 ----
    if (ch4 == 0) {
      // 新鲜度空窗：冻结按键状态机（模式切换瞬间 ISR 未捕获首脉冲曾被误判松手）
    } else if (ch4 > CH4_UP_TH) {
      if (carMode == MODE_FOLLOW) {
        // 2026-10-18：跟随中免疫一切 CH4 按键——遥控器 CH4 编码器故障输出幽灵脉宽
        // （实测 >1700 持续 150ms+）会把跟随误打回手动。退出跟随=打杆夺回/总开关。
        ch4HighSince = 0;
      } else {
        if (ch4HighSince == 0) ch4HighSince = now;
        if (!upLatched && now - ch4HighSince >= 600) {   // 持续 600ms = 真按键（CH4 幽灵脉冲阵撑不了 600ms，2026-10-18）
          upLatched = true; upLatchMs = now;
          if (carMode == MODE_MANUAL) {
            carMode = MODE_VOICE; voiceThrottle = PULSE_NEUTRAL;
            Serial.println(">>> [模式] 切入声控");
          } else {                               // VOICE → FOLLOW
            carMode = MODE_FOLLOW; voiceThrottle = PULSE_NEUTRAL;
            Serial.println(">>> [模式] 切入跟随");
            followEntryMs = now;
          }
        }
      }
    } else {                                   // 回中区：松手复位锁存
      ch4HighSince = 0;
      if (ch4 < CH4_UP_TH - 100) upLatched = false;
    }
    if (carMode != MODE_MANUAL) {           // 声控/跟随中打杆抢权
      int thr = (carMode == MODE_FOLLOW) ? 350 : STICK_OVERRIDE_US;  // 跟随中放宽（推理期 ISR 读数抖动 ±300µs）
      bool stick = !inferBusy && (millis() - inferBusyEndMs > 200) &&   // 推理结束后 200ms 读数冷却（余震期不采样）
                   ((abs((int)inSteer - PULSE_NEUTRAL) > thr) ||
                   (abs((int)inThro  - PULSE_NEUTRAL) > thr));
      if (stick) {
        if (++stickHitCnt >= STICK_FRAMES) {
          carMode = MODE_MANUAL; voiceThrottle = PULSE_NEUTRAL;
          Serial.println(">>> [安全] 打杆夺回，回手动透传");
        }
      } else stickHitCnt = 0;
    } else stickHitCnt = 0;
  }

  // ---- 3. 声控命令 ----
  applyVoiceCmd(now);

  // ---- 3.5 超声波测距 ----
  if (now - lastSonic >= SONIC_PERIOD_MS) {
    lastSonic = now;
    digitalWrite(PIN_SONIC_TRIG, LOW);  delayMicroseconds(4);
    digitalWrite(PIN_SONIC_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_SONIC_TRIG, LOW);
    unsigned us = pulseIn(PIN_SONIC_ECHO, HIGH, SONIC_TIMEOUT_US);
    sonicCm = (us == 0) ? 999 : (uint16_t)(us / 58);
  }

  // ---- 3.6 CH3 灯键 = 语音窗口钥匙（2026-10-18）：宽度偏离基线带 → 开 5 秒命令窗 ----
  {
    unsigned w3 = pulseIn(CH3_PIN, HIGH, 12000);
    if (w3 != 0) {
      bool inBand = (w3 > CH3_BASE_LOW && w3 < CH3_BASE_HIGH);
      if (!inBand && ch3InBand && millis() - ch3TrigMs > 1500) {
        cmdWindowUntil = millis() + CMD_WINDOW_MS;
        srmInCmd = true;
        ESP_SR.setMode(SR_MODE_COMMAND);
        ch3TrigMs = millis();
        Serial.printf(">>> [CH3] 语音窗口开启（脉宽 %uµs）— 5 秒内可发命令\n", w3);
      }
      ch3InBand = inBand;
    }
  }

  // ---- 4. 看门狗与输出合成 ----
  if (motionDeadline && now > motionDeadline) {
    voiceThrottle = PULSE_NEUTRAL; motionDeadline = 0;
    Serial.println(">>> [安全] 看门狗到时自动停");
  }
  uint16_t outEsc, outSteer;
  bool txReallyOff = (txLostSince != 0 && now - txLostSince > 300);
  bool estop = (carMode != MODE_FOLLOW) && !inferBusy && txOk && (ch4 != 0) && (ch4 < CH4_DOWN_TH);   // 跟随中 CH4 幽灵免疫：急停=打杆夺回
  if (estop || carMode == MODE_MANUAL || (txReallyOff && carMode != MODE_FOLLOW)) {
    if (estop) { carMode = MODE_MANUAL; voiceThrottle = PULSE_NEUTRAL; }
    // 2026-10-18 输出钳位 1000~2000：链路建立期怪脉冲即使漏网，舵机/电调机械上永不超程
    outEsc = constrain((txOk && !estop) ? inThro : PULSE_NEUTRAL, 1000, 2000);
    outSteer = constrain((txOk && !estop) ? inSteer : PULSE_NEUTRAL, 1000, 2000);
    // 怠速找人 v3：开车缓慢弧线游走（移动中检测），发现画面中部的人 → 自动切入跟随
    // 2026-12-03 唤醒静默期：唤醒/语音动作后（wakePauseUntil 内）闲逛输出挂起——车停电机降噪，保命令识别环境
    if (seekActive && !estop && now > wakePauseUntil) {
      if (now > seekPhaseUntil) {
        seekPhase = (seekPhase + 1) % 4;
        switch (seekPhase) {
          case 0: seekPhaseUntil = now + ROAM_ARC_MS; break;      // 左弧游走
          case 1: seekPhaseUntil = now + ROAM_PAUSE_MS + random(0, 800); break; // 停顿环顾
          case 2: seekPhaseUntil = now + ROAM_ARC_MS; break;      // 右弧游走
          case 3: seekPhaseUntil = now + ROAM_PAUSE_MS + random(0, 800); break; // 停顿环顾
        }
      }
      switch (seekPhase) {
        case 0: outEsc = ROAM_SPEED; outSteer = PULSE_NEUTRAL - 200; break;   // 慢速左弧（电容护航后 ±200）
        case 1: outEsc = PULSE_NEUTRAL;                                       // 停：原地环顾（走走停停找人节奏）
               outSteer = ((now / 500) & 1) ? PULSE_NEUTRAL + 80 : PULSE_NEUTRAL - 80; break; // 500ms 换向小幅扫视（±80 安全区内）
        case 2: outEsc = ROAM_SPEED; outSteer = PULSE_NEUTRAL + 200; break;   // 慢速右弧
        case 3: outEsc = PULSE_NEUTRAL;
               outSteer = ((now / 500) & 1) ? PULSE_NEUTRAL + 80 : PULSE_NEUTRAL - 80; break;
      }
      // 人被检出（1.5 秒内，不限位置）→ 认领，自动进入跟随
      // （2026-10-18 放宽：近距半身像行人模型本就不认，只要检出过就算找到人）
      // 2026-12-02 补边缘碎片过滤（与跟随模式同款）：贴边窄框幻影不认领，防闲逛追家具
      bool personNow;
      portENTER_CRITICAL(&bboxMux);
      int bw = bboxX2 - bboxX1;
      personNow = bboxValid && (now - bboxMs < 1500) && !bboxClipped
                  && !((bw < 40) && (bboxX1 < 30 || bboxX2 > 610));
      portEXIT_CRITICAL(&bboxMux);
      if (personNow) {
        carMode = MODE_FOLLOW; followEntryMs = now; seekActive = false;
        Serial.println(">>> [闲逛] 找到人！切入跟随");
      }
    }
    // 伙伴模式：闲置中语音驱动的自主动作（前进/后退/转向，打杆即断，看门狗兜底）
    // 2026-12-03 方案A配套：去掉 && txOk（applyVoiceCmd 门槛已放开，此处不放开则无遥控声控形同虚设；
    // 毛刺防护由 sticksIdle 瞬断天然承担）
    if (motionDeadline && sticksIdle && !estop) {
      outEsc = constrain(voiceThrottle, 1000, 2000);
      outSteer = (now < steerPulseUntil) ? steerPulseWidth : PULSE_NEUTRAL;
      // 动作结束后再安静 2 秒（车动噪声会污染下一句识别），静默期覆盖动作全程+2s
      if (motionDeadline + 2000 > wakePauseUntil) wakePauseUntil = motionDeadline + 2000;
    }
  } else if (carMode == MODE_VOICE) {
    outEsc = voiceThrottle;
    outSteer = (now < steerPulseUntil) ? steerPulseWidth : PULSE_NEUTRAL;
  } else {  // MODE_FOLLOW：bbox 驱动
    // 进入跟随后的静默期（500ms）：等检测器稳定，防首帧碎片 bbox 乱打舵
    if (now - followEntryMs < FOLLOW_ENTRY_QUIET) {
      followSteerSm = PULSE_NEUTRAL;       // 静默期：转向平滑值复位
      clampedSince = 0;                    // 2026-12-03 复查修复：贴脸计时跨会话残留——上会话贴脸中途退出，
                                           // 再次进入跟随遇 w≥480 首帧会因旧时间戳立即触发倒退。三条进入路径必经静默期
      writeServo(PIN_ESC_OUT, PULSE_NEUTRAL);
      writeServo(PIN_STEER_OUT, PULSE_NEUTRAL);
      return;
    }
    bool have, clippedNow;
    int x1, x2;
    portENTER_CRITICAL(&bboxMux);
    have = (bboxMs != 0) && (now - bboxMs < FOLLOW_LOST_MS);
    x1 = bboxX1; x2 = bboxX2;
    clippedNow = bboxClipped;
    portEXIT_CRITICAL(&bboxMux);
    // （旧贴边碎片过滤已删：贴边框 2026-12-03 起合法——人站车侧面的正常跟随场景）
    if (have) lastSeenX1 = x1, lastSeenX2 = x2;          // 记录最后方位（丢失寻回用）
    if (!have) {
      followSteerSm = PULSE_NEUTRAL;       // 脱离跟随路径：转向平滑值复位
      // 丢失寻回（2026-12-02 修活死代码）：旧窗口 2500 < have 失效线 FOLLOW_LOST_MS，
      // 此分支从未执行过——丢目标一律干停。现语义：丢 6~9 秒朝最后方位满舵转头缓行寻找，
      // 人重新入镜自动接回跟随；>9 秒才停车干等。
      if (bboxMs != 0 && now - bboxMs < FOLLOW_LOST_MS + 3000) {
        // 2026-12-02 重设计：原版瞬间二值满舵（1900 超程堵转、方向判定致"只右不左"，实车两次卡死）。
        // 现改三档目标（左/直微调/右，±40px 死区）+ followSteerSm 渐变（每圈 ≤150µs），舵机绝不瞬移满舵
        int lastCx = (lastSeenX1 + lastSeenX2) / 2;
        int seekTarget = (lastCx < 300) ? FOLLOW_STEER_MIN
                         : (lastCx > 340) ? FOLLOW_STEER_MAX : PULSE_NEUTRAL + 60;
        followSteerSm = constrain(seekTarget, followSteerSm - 150, followSteerSm + 150);
        outSteer = followSteerSm;
        outEsc = 1540;                                 // 寻回缓行（转头应力小，防堵转）
      } else {
        outEsc = PULSE_NEUTRAL; outSteer = PULSE_NEUTRAL;
        if (bboxValid) { /* 丢目标但从未检出：静默等待 */ }
      }
    } else {
      int cx = (x1 + x2) / 2;
      int w = x2 - x1;
      int offset = cx - 320;                 // 画面中心 320
      if (abs(offset) < 40) offset = 0;      // 2026-12-02 死区：检出簇内 bbox 抖动 <40px 不打舵（防小幅左右挪）
      // 2026-12-02 变化率限幅：检出稀疏时相邻簇 cx 可跳 ±100px+，一次打满舵会让车猛拐；
      // 限制单次转向变化 ≤150µs，观感为平滑修正而非抽动
      int target = constrain(PULSE_NEUTRAL + (int)((long)offset * FOLLOW_STEER_GAIN_MILLI / 1000),
                             FOLLOW_STEER_MIN, FOLLOW_STEER_MAX);
      followSteerSm = constrain(target, followSteerSm - 150, followSteerSm + 150);
      outSteer = followSteerSm;
      // 2026-10-18 v3 修正：贴脸判定=框宽≥480（人占满画面 = 真·太近 <1.2m）。
      // 2026-12-03 补贴边豁免：贴边框宽度被画面边界截断虚高（如 w=638 但实距 2m），
      // 不可作距离信号——转向照常跟踪中心，油门保守缓行，不触发贴脸停/倒退
      if (clippedNow) {
        clampedSince = 0;
        outEsc = 1680;                             // 2026-12-03 从 1540 提到 1680：侧面跟随实测转向正确但速度被压，
                                                   // 提至跟随中速。宽度依旧不参与距离判定；真贴脸走双侧贴路径不受影响
      } else if (w >= FOLLOW_NEAR_W) {
        // 太近：油门停（2026-10-18 修正：转向保持 bbox 跟踪，不再强制回中——"打回"bug 根除）
        if (clampedSince == 0) clampedSince = now;
        outEsc = (now - clampedSince > FOLLOW_BACK_AFTER) ? FOLLOW_BACK_ESC : PULSE_NEUTRAL;
      } else {
        clampedSince = 0;
        if (w > 320)      outEsc = 1540;            // 渐近：缓速
        else if (w > FOLLOW_FAR_W)  outEsc = FOLLOW_ESC_MID;  // 中距
        else                        outEsc = FOLLOW_ESC_FAR;  // 远：追
      }
    }
  }

  // ---- 4.6 彩蛋动作覆盖（VOICE/MANUAL 均执行；MANUAL 中用户打杆（sticksIdle 破）立即让位手动透传，
  //      VOICE 中打杆走原有夺回链（3 帧回 MANUAL → 同规则让位）。STOP 命令清 trickUntil ----
  bool trickCancelled = (carMode == MODE_MANUAL && !sticksIdle);
  if (trickUntil > now && !trickCancelled) {
    if (trickKind == 1) { outSteer = FOLLOW_STEER_MIN; outEsc = 1580; }              // 左满舵转大弧（半径~60cm）
    else { outSteer = ((now / 800) & 1) ? FOLLOW_STEER_MAX : FOLLOW_STEER_MIN; outEsc = 1600; }  // S形舞：前进+左右满舵交替
  }

  // ---- 4.7 倒车防撞（手动/声控；跟随只前进不受影响） ----
  if (outEsc < PULSE_NEUTRAL - 50 && sonicCm <= SONIC_GUARD_CM) {
    outEsc = PULSE_NEUTRAL;
    if (!revGuardLatch) {
      Serial.printf(">>> [安全] 倒车防撞：障碍 %ucm，停止倒车\n", sonicCm);
      revGuardLatch = true;
    }
  } else revGuardLatch = false;

  // ---- 5. 灯语 v2（每种状态独立灯型）：灭=手动驾驶 慢单闪=找人 常亮=声控 双连闪=跟随 ----
  // （上方 4.7 为倒车防撞块）
  bool led = false;
  if (carMode == MODE_FOLLOW) {              // 跟随：双连闪（周期 1.2s）
    uint32_t ph = now % 1200;
    led = (ph < 120) || (ph >= 200 && ph < 320);
  } else if (carMode == MODE_VOICE) {
    led = true;                              // 声控：常亮
  } else if (seekActive) {
    led = ((now % 800) < 200);               // 找人：0.4s 周期单闪
  }
  if (millis() < ledPulseUntil) led = (millis() / 60) & 1;   // 命令/唤醒确认快闪覆盖
  digitalWrite(PIN_LED, !led);           // 板载灯低电平点亮（铁律 3.4）：led=true 想亮 → 写低。
                                         // 2026-12-02 修复极性反相（原直写 led，四态灯语全部颠倒）

  // ---- 6. 输出 + 状态 ----
  if (wakeStopNow) { outEsc = PULSE_NEUTRAL; outSteer = PULSE_NEUTRAL; wakeStopNow = 0; }  // 唤醒直停当圈：闲逛弧线帧让位
  writeServo(PIN_ESC_OUT, outEsc);
  writeServo(PIN_STEER_OUT, outSteer);
  // ---- 6.5 命令语音回应（车已动/停，先动后说；播放阻塞 ~1.3-2.2s 期间 LEDC/RMT 硬件保持，车不失控） ----
  if (pendingVoiceRsp != 0) {
    if (pendingVoiceRsp == 1) sndCmdOk();
    else if (pendingVoiceRsp == 2) sndStopOk();
    pendingVoiceRsp = 0;
  }
  if (now - lastPrint >= 300) {
    for (int i = 0; i < 3; i++) {
      if (dbg[i].ms && now - dbg[i].ms < 3000 && i == 2) {
        Serial.printf("[RMT探针] ch%d 帧=%u 高=%uµs 低=%uµs\n", i, dbg[i].n, dbg[i].d0, dbg[i].d1);
      }
    }
    lastPrint = now;
    bool have;
    int x1, x2;
    portENTER_CRITICAL(&bboxMux);
    have = (bboxMs != 0) && (now - bboxMs < FOLLOW_LOST_MS);
    x1 = bboxX1; x2 = bboxX2;
    portEXIT_CRITICAL(&bboxMux);
    Serial.printf("[状态] %s | CH1=%u CH2=%u CH4=%u | 输出 舵%u 电%u | 超%ucm | 框[%d~%d 心%d %s] | 门[tx%d 静%d 冷%lu 找%d]\n",
                  modeName(), ch1, ch2, ch4, outSteer, outEsc, sonicCm,
                  x1, x2, (x1 + x2) / 2, have ? "鲜" : bboxValid ? "旧" : "无",
                  txOk ? 1 : 0, sticksIdle ? 1 : 0,
                  (unsigned long)seekCooldownUntil, seekActive ? 1 : 0);
  }
}
