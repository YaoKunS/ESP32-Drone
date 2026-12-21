/**
 * @file YaoKun_Drone.ino
 * @brief 耀坤飞控主程序 -主入口
 * @version 1.0 (20260613)
 * @brief 淘宝店: 耀坤智联 https://shop35432590.taobao.com/
 * @brief 提供本项目所需电子元器件套件，基础元件仅需9.9元 ； 
 * @brief 哔哩哔哩B站：耀坤智联 ； 
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 *        开源工程页：https://oshwhub.com/lindahe/project_sulkgarf
 *
 * 本文件包含：系统初始化、主循环、WiFi/Web服务器启动、姿态控制循环(controlStep)、
 * 电压监测与告警、校准辅助函数（状态管理）、电池电压读取等。
 * 其他功能（遥控指令、WebSocket命令、PID参数存储、故障保护、遥测发送等）已拆分至独立模块。
 * 
 * 编译前请确保以下文件存在且正确：
 *   - drone_types.h     (类型、枚举、跨模块声明)
 *   - config.h          (硬件引脚和系统常量)
 *   - drone_led.h       (LED 驱动头文件)
 *   - drone_buzzer.h    (蜂鸣器驱动头文件)
 *   - drone_imu.h       (IMU 驱动类声明)
 *   - drone_pid.h       (PID 类)
 *   - hardware.ino      (硬件实现)
 *   - storage.ino       (参数存储模块)
 *   - control.ino       (飞控控制算法)
 *   - failsafe.ino      (故障保护与解锁状态机)
 *   - telemetry.ino     (遥测数据发送模块)
 *   - rc.ino            (遥控指令存储与WebSocket 命令处理)  
 *   - drone_web_ui.h    (网页界面)
 */

#include <Arduino.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// 【欠压复位(brownout)禁用】—— 参考耀坤整理版 flix 的 power.ino 同款机制：
//   1S 锂电 + LDO 的压差余量很小，"即将离地"时四颗电机同时满载，浪涌电流会把
//   3.3V 轨拉塌；ESP32-S3 内部欠压检测（阈值约 2.43V，寄存器硬件层）一旦触发
//   就强制芯片复位 = 飞机在空中重启 = 必炸机。固件软件层拦不住它，只能在上电
//   早期把 RTC 控制器里的 brownout 使能位清掉。
//   ⚠️ 副作用：真欠压时芯片不再复位，可能跑到电压低于电池安全线——
//   三级蜂鸣告警（updateVoltageAlert）仍在，落不落地由飞手判断。
//   踩坑记录（2026-10-23）：地面推油即将离地必重启、手上推大油门不重启，
//   即此 brownout 触发的典型症状；关掉后复测通过。
#include <soc/soc.h>             // ESP32-S3 寄存器底层定义
#include <soc/rtc_cntl_reg.h>    // RTC 控制器寄存器（brownout 使能位在这里）
#include <esp32-hal-ledc.h>
#include "drone_types.h"
#include "config.h"

// ============================================================================
// 包含其他模块头文件
// ============================================================================
#include "drone_led.h"       // LED 驱动（红绿蓝）
#include "drone_buzzer.h"    // 蜂鸣器驱动
#include "drone_pid.h"       // PID 控制器类
#include "drone_imu.h"       // IMU 驱动类声明
#include "drone_web_ui.h"    // 静态网页

// ============================================================================
// RC 遥控指令存储（临界区保护）
// ============================================================================
bool g_websocket_connected = false;   // WebSocket 连接标志（控制蓝色LED）

// ============================================================================
// 全局变量（飞控状态、PID 对象、传感器数据等）
// ============================================================================
static AsyncWebServer g_server(80);            // HTTP 服务器
AsyncWebSocket g_ws("/ws");             // WebSocket 对象
static ImuDriver g_imu;                        // IMU 驱动（自动检测 MPU6050/6500）
static MadgwickImu g_ahrs_madgwick;            // Madgwick 姿态解算器
static MahonyImu g_ahrs_mahony;                // Mahony 姿态解算器
static uint32_t g_stationary_start_ms = 0;     // 静止开始时间（用于自动水平校准）
// 【v1.3.3 新增】解锁瞬间重做陀螺校准会阻塞控制循环数百毫秒，紧随其后的那一帧
// dt 必然远超 kDtMaxSec（20ms），若按故障处理会立刻 disarm——刚解锁就上锁。
// 用这个计数豁免校准后的头两帧：这两帧不跑控制、只发遥测，等 dt 恢复正常再继续。
static uint8_t g_dt_skip_frames = 0;

// ============================================================================
// 【v1.3.6 新增】摇杆中心偏置（自动回中校准）+ 中心死区
// ----------------------------------------------------------------------------
// 踩坑实录（2026-12-05 v1.3.5 试飞遥测实锤）：
//   遥控输入走网页虚拟摇杆（WebSocket "C" 命令直写 setRcCommand），全链路对
//   roll/pitch/yaw 没有任何中心处理——摇杆中心漂多少就原样进姿态环。
//   试飞数据反解：贴地推油阶段（机体被地面压住、yaw 纹丝不动）yaw 扭矩却恒为
//   +0.108，四电机推力严重不均（m1/m3 持续 0.3~0.38、m0/m2 长期为 0）。按
//   max_yaw_rate=180dps、yaw Kp=0.03、torque_scale 反推，摇杆 yaw 通道偏了
//   约 5%~9%。推力接近重力的瞬间地面约束消失，这份持续差动立刻把机体掀翻
//   （roll 率瞬间 -38.9dps）+ 甩出 yaw 打转 —— 即"一起飞就侧翻"。
//   它同时解释了 v1.3.3 的"前飘/右下飘"：同一根源（摇杆中心偏移），贴地时
//   表现为飘，离地时表现为翻。
// 修法（与 acc 零偏校准同一哲学）：
//   解锁瞬间是唯一能保证"杆已回中、机已放稳"的可靠时机（解锁前置条件强制
//   油门 ≤ kArmThrottleMax），此刻采样 roll/pitch/yaw 三轴值作为中心偏置，
//   之后每帧减掉偏置再过死区。死区 0.04 抹掉 ±4% 以内的残余抖动，死区外
//   线性重展（/(1-d)）保证满杆行程不缩水、手感无突变。
// 安全护栏：
//   采样时若某轴 |值| ≥ 0.30（用户可能正按着杆/摇杆硬件故障），该轴跳过采样
//   保留上一次偏置，避免把"按杆"误当"中心"。
// ============================================================================
static float g_rc_bias_roll = 0.0f;    // roll 轴解锁时采样到的中心偏置
static float g_rc_bias_pitch = 0.0f;   // pitch 轴同上
static float g_rc_bias_yaw = 0.0f;     // yaw 轴同上
// 摇杆中心死区：|v-bias| 小于此值视为 0。取 0.04（4% 行程）：实测偏置可达 9%，
// 死区只兜残余抖动，主要靠偏置扣除；取太大手感会"钝"。
static const float kRcCenterDeadband = 0.04f;
// 解锁采样偏置的合法性门槛：|轴值| 低于它才相信"此刻杆在中心"。
// 0.30 = 30% 行程，正常回中遥杆的硬件漂移远小于此，按杆必超。
static const float kRcCenterSampleMax = 0.30f;

/**
 * @brief 摇杆单轴中心修正：扣除解锁时采样的偏置，再过中心死区
 *
 * @param v     本帧原始摇杆值（-1.0 ~ +1.0）
 * @param bias  解锁瞬间采样的该轴中心偏置
 * @return float 修正后的摇杆值（-1.0 ~ +1.0）
 *
 * 死区采用"线性重展"而不是简单清零：|v'|>d 时输出 sign(v')*(|v'|-d)/(1-d)，
 * 这样死区边缘输出连续（不会跳变）、满杆时仍到 ±1.0（行程不缩水）。
 * 若直接 sign(v')*(|v'|-d)，死区边缘会从 0 突跳，手感发"涩"且小杆量放大噪声。
 */
static float applyRcCenterTrim(float v, float bias) {
  float x = v - bias;                                   // 扣除解锁时采样的中心偏置
  if (x > kRcCenterDeadband) {                          // 正向超出死区
    return (x - kRcCenterDeadband) / (1.0f - kRcCenterDeadband);
  }
  if (x < -kRcCenterDeadband) {                         // 反向超出死区
    return (x + kRcCenterDeadband) / (1.0f - kRcCenterDeadband);
  }
  return 0.0f;                                          // 死区内：视为回中
}

float g_roll_deg = 0.0f, g_pitch_deg = 0.0f, g_yaw_deg = 0.0f;  // 当前姿态（度）
static bool g_comp_init = false;       // 互补滤波是否已初始化
static float g_comp_roll_deg=0, g_comp_pitch_deg=0, g_comp_yaw_deg=0; // 互补滤波姿态
bool g_takeoff_sounded = false;  // 是否已播放起飞音效
// 电压告警相关
static uint8_t g_voltage_alert_level = 0;   // 0=正常,1=低,2=严重,3=危急
static uint32_t g_last_voltage_check_ms = 0;

static volatile uint8_t g_cal_request = CAL_REQ_NONE;       // 校准请求
static portMUX_TYPE g_calMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t g_cal_state = CAL_STATE_IDLE;               // 校准状态
static uint32_t g_cal_state_until_ms = 0;                  // 校准状态结束时间
char g_status_msg[96] = "";                         // 状态消息
void setStatusMsg(const char *msg);
void setStatusMsgFs(uint8_t reason);

// ============================================================================
// 辅助函数声明（实现见本文件末尾）
// ============================================================================
static void wifiStartAp();
static void webServerStart();
static void updateVoltageAlert();
static void applyVoltageLed();
static void controlStep(float dt);


// ============================================================================
// 电池电压读取
// ============================================================================
float readVbatt() {
  if (kVbattAdcPin < 0) return NAN;
#if defined(ARDUINO_ARCH_ESP32)
  const uint32_t mv = analogReadMilliVolts(kVbattAdcPin);
  return ((float)mv / 1000.0f) * kVbattDividerRatio;
#else
  return NAN;
#endif
}

// ============================================================================
// 校准相关函数
// ============================================================================
void requestCalibration(uint8_t req) {
  portENTER_CRITICAL(&g_calMux);
  if (g_cal_request == CAL_REQ_NONE) g_cal_request = req;
  portEXIT_CRITICAL(&g_calMux);
}

static uint8_t takeCalibrationRequest() {
  uint8_t req = CAL_REQ_NONE;
  portENTER_CRITICAL(&g_calMux);
  req = g_cal_request;
  g_cal_request = CAL_REQ_NONE;
  portEXIT_CRITICAL(&g_calMux);
  return req;
}

static void setCalState(uint8_t state, uint32_t hold_ms) {
  g_cal_state = state;
  if (hold_ms > 0) g_cal_state_until_ms = millis() + hold_ms;
  else g_cal_state_until_ms = 0;
}

static void updateCalState(uint32_t now_ms) {
  if (g_cal_state_until_ms == 0) return;
  if ((int32_t)(now_ms - g_cal_state_until_ms) >= 0) {
    g_cal_state = CAL_STATE_IDLE;
    g_cal_state_until_ms = 0;
  }
}

void setStatusMsg(const char *msg) {
  if (msg == nullptr) g_status_msg[0] = '\0';
  else { strncpy(g_status_msg, msg, sizeof(g_status_msg)-1); g_status_msg[sizeof(g_status_msg)-1] = '\0'; }
}

void setStatusMsgFs(uint8_t reason) {
  if (reason == FS_NONE) setStatusMsg("DISARMED");
  else { char buf[64]; snprintf(buf, sizeof(buf), "FAILSAFE: %s", failSafeLabel(reason)); setStatusMsg(buf); }
}

// ============================================================================
// WiFi 与 Web 服务器
// ============================================================================
static void wifiStartAp() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(kApSsid, kApPass);
  delay(100);
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());
}

static void webServerStart() {
  g_ws.onEvent(onWsEvent);
  g_server.addHandler(&g_ws);
  g_server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send_P(200, "text/html", kIndexHtml);
  });
  g_server.on("/health", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "text/plain", "OK");
  });
  g_server.begin();
}

// ============================================================================
// 电压告警更新函数（根据电压等级控制蜂鸣器）
// ============================================================================
static void updateVoltageAlert() {
  float vbatt = readVbatt();
  if (!isFinitef(vbatt)) {
    if (g_voltage_alert_level != 0) {
      g_voltage_alert_level = 0;
      buzzerStopLoop();
    }
    return;
  }
  uint8_t new_level = 0;
  // 1S 电池阈值（满电4.2V）
  if (vbatt < 3.3f) new_level = 3;
  else if (vbatt < 3.5f) new_level = 2;
  else if (vbatt < 3.7f) new_level = 1;
  else new_level = 0;
  if (new_level != g_voltage_alert_level) {
    g_voltage_alert_level = new_level;
    buzzerStopLoop();
    if (new_level > 0) {
      switch (new_level) {
        case 1: buzzerPlay(BUZ_VOLT_ALERT_SLOW); break;
        case 2: buzzerPlay(BUZ_VOLT_ALERT_MED); break;
        case 3: buzzerPlay(BUZ_VOLT_ALERT_FAST); break;
      }
    }
  }
}

// ============================================================================
// 电压告警 LED 覆盖函数（覆盖原有红绿蓝LED显示）
// ============================================================================
static void applyVoltageLed() {
  if (g_voltage_alert_level == 0) return;
  uint32_t now_ms = millis();
  bool red_on = false, green_on = false, blue_on = false;
#if kLedSingle
  // ---------- 单灯板型（火龙果 2.0）----------
  // 只有一颗灯，颜色语义已经丢失（红/绿/蓝都合成同一种亮度），所以三级告警
  // 改用"闪频"区分：1 级最慢、2 级中等、3 级最快。现场配合蜂鸣器音调
  // （慢/中/急三档，见 drone_buzzer.h）双通道判断电量等级。
  switch (g_voltage_alert_level) {
    case 1: red_on = (now_ms % 1600) < 800; break;   // 1 级：慢闪 0.8s 亮 / 0.8s 灭
    case 2: red_on = (now_ms % 800)  < 400; break;   // 2 级：中闪 0.4s 亮 / 0.4s 灭
    case 3: red_on = (now_ms % 300)  < 150; break;   // 3 级：快闪 0.15s 亮 / 0.15s 灭
  }
#else
  // ---------- 三灯板型（S3 / mini 系列）：保留原有颜色语义 ----------
  switch (g_voltage_alert_level) {
    case 1:  // 蓝色慢闪
      blue_on = (now_ms % 1000) < 500;
      break;
    case 2:  // 绿色慢闪
      green_on = (now_ms % 1000) < 500;
      break;
    case 3:  // 红绿蓝快闪
      red_on = green_on = blue_on = (now_ms % 500) < 250;
      break;
  }
#endif
  // 统一走 ledOutput()：三灯 / 单灯的全部差异收敛在 drone_led.h 里，
  // 这里只表达"哪一路要亮"，不再直接 ledcWrite 引脚（-1 负引脚保护由下层负责）。
  ledOutput(red_on ? 1.0f : 0.0f, green_on ? 1.0f : 0.0f, blue_on);
}

// ============================================================================
// 核心控制循环（姿态解算、PID、混控）
// ============================================================================

/**
 * @brief 【v1.3.5 新增】IMU 零偏校准后，用"干净"加速度计立即重对齐姿态解算器
 * @param s          最新一帧 IMU 样本（必须在校准完成后重新 g_imu.read() 获得，
 *                   这样 ax/ay/az 已经扣除了新零偏）
 * @param out_roll   输出：干净重力倾角 roll（度）
 * @param out_pitch  输出：干净重力倾角 pitch（度）
 *
 * 🔴 为什么必须存在（2026-12-05 takeoff_log4 实证的因果链）：
 *   解锁瞬间校准加速度计零偏后，"重力方向"的估计立刻变了（原来歪 3.5°）。
 *   但姿态解算器（Madgwick/Mahony）内部四元数还停留在旧基准上——若不重对齐，
 *   姿态环这一帧仍会看到 3.5° 的假倾角并猛纠，等于白校准。此函数把三个姿态
 *   滤波器全部对齐到新基准下的重力倾角，姿态环从"真水平"出发，不再猛纠。
 *
 * 为什么用 accelToRollPitchDeg 而不是信 AHRS：
 *   校准后的第一帧，acc 直接给出真实重力投影，atan2 算倾角最可靠、无过渡过程；
 *   AHRS 四元数需要若干帧才能收敛到新基准，直接对齐可跳过收敛期。
 *
 * 调用时机：①解锁上升沿（重校陀螺+acc 之后）；②手动「水平校准」按钮。
 * 两个场景的共同前提：飞机静止（解锁前提保证 / 用户主动校准时要求放稳）。
 */
static void realignAhrsFromAccel(ImuSample &s, float *out_roll, float *out_pitch) {
  float ar = 0.0f, ap = 0.0f;
  accelToRollPitchDeg(s, &ar, &ap);            // 干净 acc → 真实重力倾角
  // 保留当前航向（yaw 由陀螺积分而来，不受 acc 校准影响，不能跳变）
  float r0 = 0, p0 = 0, y0 = 0;
  g_ahrs_madgwick.getEulerDeg(&r0, &p0, &y0);
  // 三个姿态源全部对齐到新基准（与上电静止分支的做法保持一致）
  g_ahrs_madgwick.setEulerDeg(ar, ap, y0);
  g_ahrs_mahony.reset();
  g_ahrs_mahony.setEulerDeg(ar, ap, y0);
  g_comp_init = true; g_comp_roll_deg = ar; g_comp_pitch_deg = ap; g_comp_yaw_deg = y0;
  // 姿态输出同步刷新（水平偏置恒为 0，g_*_deg 即相对重力的真实倾角）
  g_roll_deg  = ar - g_level_roll_offset_deg;
  g_pitch_deg = ap - g_level_pitch_offset_deg;
  g_yaw_deg   = y0 - g_level_yaw_offset_deg;
  if (out_roll)  *out_roll  = ar;
  if (out_pitch) *out_pitch = ap;
}

static void controlStep(float dt) {
  applyTuningsIfDirty();
  RuntimeConfig cfg;
  FilterMode imu_mode = kFilterMode;
  portENTER_CRITICAL(&g_cfgMux);
  cfg = g_config;
  imu_mode = g_filter_mode;
  portEXIT_CRITICAL(&g_cfgMux);
  RcCommand rc = getRcCommand();
  const uint32_t now_ms = millis();
  updateCalState(now_ms);
  const uint32_t cmd_age_ms = (rc.last_ms == 0) ? 0xFFFFFFFFUL : (now_ms - rc.last_ms);

  // 处理紧急停止请求
  bool kill = false; uint8_t kill_reason = FS_KILL;
  portENTER_CRITICAL(&g_killMux);
  if (g_kill_pending) { kill = true; kill_reason = g_kill_reason; g_kill_pending = false; }
  portEXIT_CRITICAL(&g_killMux);
  if (kill) {
    buzzerPlay(BUZ_KILL);   //蜂鸣器报警：紧急停止 (KILL)	收到 kill 请求，BUZ_KILL（专用）
    disarmNow(kill_reason);
    g_led_mode = LED_FAILSAFE;
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 电机测试模式优先
  MotorTestState mt;
  if (getMotorTestState(&mt)) {
    if (mt.until_ms != 0 && (int32_t)(now_ms - mt.until_ms) >= 0) { stopMotorTest(); motorsWriteAll(0,0,0,0); }
    else {
      float m0=0,m1=0,m2=0,m3=0;
      switch(mt.index) {
        case 0: m0=mt.throttle; break;
        case 1: m1=mt.throttle; break;
        case 2: m2=mt.throttle; break;
        case 3: m3=mt.throttle; break;
      }
      motorsWriteAll(m0,m1,m2,m3);
      g_led_mode = LED_DISARMED;
      char msg[48]; snprintf(msg, sizeof(msg), "MOTOR TEST: %s", motorIndexLabel(mt.index));
      setStatusMsg(msg);
      sendTelemetry(dt, rc, cmd_age_ms, cfg);
    }
    return;
  }

  // 时间有效性检查
  // 【v1.3.3】解锁瞬间陀螺校准会阻塞控制循环约 1 秒（500 采样×2ms），
  // 校准结束后 loop() 恢复，第一帧算出的 dt 会远超 kDtMaxSec。
  // 这不是调度异常，而是校准造成的正常停顿——必须先跳过这一帧的 dt 判定，
  // 否则会在解锁后立即误触发 DT_LIMIT 故障保护、把刚解锁的飞机又锁上。
  // 每豁免一帧计数减一，g_dt_skip_frames 在解锁块里设为 1。
  if (g_dt_skip_frames > 0) {
    g_dt_skip_frames--;
    sendTelemetry(dt, rc, cmd_age_ms, cfg);   // 仍发遥测，便于日志观察
    return;
  }

  if (dt <= 0.0f || dt > kDtMaxSec) {
    disarmNow(FS_DT_LIMIT);  
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);    //故障报警① dt 超限 
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 读取 IMU 数据
  ImuSample s;
  if (!g_imu.read(&s)) {
    disarmNow(FS_IMU_FAIL);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警② IMU 读取失败
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  const float gx_rads = s.gx_dps * (float)M_PI / 180.0f;
  const float gy_rads = s.gy_dps * (float)M_PI / 180.0f;
  const float gz_rads = s.gz_dps * (float)M_PI / 180.0f;

  // 计算加速度计信任度（用于自适应滤波器）
  float acc_trust = 0.0f;
  const float acc_norm = sqrtf(s.ax_g*s.ax_g + s.ay_g*s.ay_g + s.az_g*s.az_g);
  if (isFinitef(acc_norm)) {
    const float dev = fabsf(acc_norm - 1.0f);
    if (kAccTrustLo > kAccTrustHi) acc_trust = (kAccTrustLo - dev) / (kAccTrustLo - kAccTrustHi);
    else acc_trust = (dev <= kAccTrustHi) ? 1.0f : 0.0f;
    acc_trust = clampf(acc_trust, 0.0f, 1.0f);
  }

  // 滤波器模式切换（保持姿态连续）
  static FilterMode active_mode = kFilterMode;
  if (imu_mode != active_mode) {
    float r0=0,p0=0,y0=0;
    if (active_mode == FILTER_MADGWICK) g_ahrs_madgwick.getEulerDeg(&r0,&p0,&y0);
    else if (active_mode == FILTER_MAHONY) g_ahrs_mahony.getEulerDeg(&r0,&p0,&y0);
    else { r0=g_comp_roll_deg; p0=g_comp_pitch_deg; y0=g_comp_yaw_deg; }
    g_ahrs_madgwick.setEulerDeg(r0,p0,y0);
    g_ahrs_mahony.reset(); g_ahrs_mahony.setEulerDeg(r0,p0,y0);
    g_comp_init=true; g_comp_roll_deg=r0; g_comp_pitch_deg=p0; g_comp_yaw_deg=y0;
    active_mode = imu_mode;
  }

  // 姿态解算
  float roll_raw=0, pitch_raw=0, yaw_raw=0;
  if (active_mode == FILTER_MADGWICK) {
    float beta_use = kMadgwickBetaMin + acc_trust * (kMadgwickBetaMax - kMadgwickBetaMin);
    beta_use = clampf(beta_use, kMadgwickBetaMin, kMadgwickBetaMax);
    g_ahrs_madgwick.setBeta(beta_use);
    g_ahrs_madgwick.update(gx_rads, gy_rads, gz_rads, s.ax_g, s.ay_g, s.az_g, dt);
    g_ahrs_madgwick.getEulerDeg(&roll_raw, &pitch_raw, &yaw_raw);
  } else if (active_mode == FILTER_MAHONY) {
    g_ahrs_mahony.update(gx_rads, gy_rads, gz_rads, s.ax_g, s.ay_g, s.az_g, dt, acc_trust);
    g_ahrs_mahony.getEulerDeg(&roll_raw, &pitch_raw, &yaw_raw);
  } else {
    float acc_roll=0, acc_pitch=0;
    accelToRollPitchDeg(s, &acc_roll, &acc_pitch);
    if (!g_comp_init || !isFinitef(g_comp_roll_deg)) {
      g_comp_roll_deg=acc_roll; g_comp_pitch_deg=acc_pitch; g_comp_yaw_deg=0; g_comp_init=true;
    } else {
      g_comp_roll_deg += s.gx_dps * dt;
      g_comp_pitch_deg += s.gy_dps * dt;
      g_comp_yaw_deg += s.gz_dps * dt;
      const float alpha_use = clampf(1.0f - (1.0f - kCompAlpha) * acc_trust, kCompAlpha, 1.0f);
      g_comp_roll_deg = alpha_use * g_comp_roll_deg + (1.0f - alpha_use) * acc_roll;
      g_comp_pitch_deg = alpha_use * g_comp_pitch_deg + (1.0f - alpha_use) * acc_pitch;
    }
    roll_raw = g_comp_roll_deg; pitch_raw = g_comp_pitch_deg; yaw_raw = g_comp_yaw_deg;
  }

  if (!isFinitef(roll_raw) || !isFinitef(pitch_raw) || !isFinitef(yaw_raw)) {
    disarmNow(FS_IMU_FAIL);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警③	姿态解算无效	roll_raw/pitch_raw/yaw_raw 非有限值
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 静态状态检测（用于自动水平校准）
  const bool stationary_now = isImuStationary(s);
  if (!g_armed && stationary_now) { if (g_stationary_start_ms == 0) g_stationary_start_ms = now_ms; } else g_stationary_start_ms = 0;
  float use_roll = roll_raw, use_pitch = pitch_raw;
  if (!g_armed && g_stationary_start_ms != 0 && (now_ms - g_stationary_start_ms) >= kRelevelHoldMs) {
    float acc_roll=0, acc_pitch=0; accelToRollPitchDeg(s, &acc_roll, &acc_pitch);
    if (isFinitef(acc_roll) && isFinitef(acc_pitch)) {
      use_roll = acc_roll; use_pitch = acc_pitch;
      g_ahrs_madgwick.setEulerDeg(use_roll, use_pitch, yaw_raw);
      g_ahrs_mahony.reset(); g_ahrs_mahony.setEulerDeg(use_roll, use_pitch, yaw_raw);
      g_comp_init=true; g_comp_roll_deg=use_roll; g_comp_pitch_deg=use_pitch; g_comp_yaw_deg=yaw_raw;

      // ====================================================================
      // 【静止时把姿态解算器对齐到重力方向 —— 注意：不是写水平偏置！】
      // --------------------------------------------------------------------
      // 🔴🔴 v1.3.4 关键更正（根治"起飞后持续飘移"）：
      //   v1.3.1~v1.3.3 在这里把"当前摆放姿态 use_roll/use_pitch"写进了水平
      //   偏置 g_level_*_offset_deg —— 这是错的！
      //   飞机实际常摆在斜面上（2026-12-05 WiFi 遥测实测 pitch≈6.3°、
      //   roll≈2.3°，用户肉眼以为水平）。把这个斜姿态锁成偏置后：
      //     g_pitch = use_pitch - offset = 0  →  飞控认为"已水平"
      //     角度环目标就是维持 use_pitch≈6.3° 这个斜姿态
      //     → 升力有水平分量 → 飞机持续朝一个方向加速 = "起飞后往前/右下飘"。
      //   而 v1.1/v1.2 时代偏置来自 NVS 手动校准（在真正水平面上点对应用户
      //   确认的平面），所以不飘。可见"锁摆放姿态"正是 v1.3.x 引入的新问题。
      //
      //   正确做法：水平基准恒为【真实重力方向】，即偏置恒为 0（见 storage.ino
      //   loadTunings 中强制清零）。上面 setEulerDeg 已把姿态解算器初始化到
      //   加速度计测出的重力倾角，从此 use_roll/use_pitch 就是相对重力的真实
      //   倾角；角度环目标 0 会让飞机自动纠平到真正水平，不依赖摆放面是否水平。
      //   因此这里【不再写任何 g_level_*_offset】，杜绝把斜面锁成"水平"。
      // ====================================================================
    }
  }

  // 处理校准请求
  const uint8_t cal_req = takeCalibrationRequest();
  if (cal_req != CAL_REQ_NONE) {
    if (g_armed) {
      setCalState(CAL_STATE_FAIL, 1500);
    }
    else if (cal_req == CAL_REQ_LEVEL) {
      // ==================================================================
      // 🔴 v1.3.5 按钮语义再更正：「水平校准」= 在当前摆放面上重标 IMU 零偏
      // ------------------------------------------------------------------
      // 演变史（都写在注释里留痕）：
      //   v1.3.3 及以前：把当前姿态写成水平偏置（offset=use_roll）。在真水平
      //     面上点它 = 把 acc 零偏吸收进偏置，飞起来又平又稳——这就是 v1.2
      //     能飞的机理；但用户不知道面平不平，斜面上点它就锁死斜姿态 → 飘。
      //   v1.3.4：偏置一律清零（纯重力基准）。可 acc 零偏没人管，假倾角 3.5°
      //     直接暴露 → 解锁猛纠 → 侧翻。
      //   v1.3.5：零偏本身被校准（calibrateGyro 内顺带完成），偏置恒为 0。
      //     本按钮改为重新执行一次完整的 IMU 零偏标定（陀螺+加速度计）——
      //     在确认水平的面上点它，可修掉"解锁自动校准时摆放面略斜"的残余；
      //     这正是 v1.2 手动校准能飞、且不飘的真正机理，只是现在校的是
      //     零偏本身而不是往偏置里塞姿态角。
      //   阻塞约 1 秒（500 采样×2ms），配套动作与解锁自动校准完全一致：
      //   清 PID 积分、刷新遥控时间戳、豁免 dt 帧、重对齐姿态解算器。
      //   校准后 use_roll/use_pitch 同步更新为干净重力倾角，下方 499 行的
      //   g_roll_deg = use_roll - offset(0) 即为真实姿态，不会再被旧值覆盖。
      // ==================================================================
      motorsWriteAll(0, 0, 0, 0);
      g_imu.calibrateGyro(500, 2);
      resetAllPid();
      g_rc.last_ms = millis();
      g_dt_skip_frames = 1;
      float ar = 0.0f, ap = 0.0f;
      if (g_imu.read(&s)) {
        realignAhrsFromAccel(s, &ar, &ap);
        use_roll  = ar;   // 同步本帧姿态来源变量：499 行据此计算 g_roll_deg
        use_pitch = ap;
      }
      setCalState(CAL_STATE_LEVEL, 1500);
      buzzerPlay(BUZ_TRIPLE_BEEP);
    }
    else if (cal_req == CAL_REQ_GYRO) {
      motorsWriteAll(0, 0, 0, 0);
      g_imu.calibrateGyro(500, 2);
      setCalState(CAL_STATE_GYRO, 1500);
      buzzerPlay(BUZ_DOUBLE_BEEP);
    }
  }

  // 应用水平校准偏置
  g_roll_deg = use_roll - g_level_roll_offset_deg;
  g_pitch_deg = use_pitch - g_level_pitch_offset_deg;
  g_yaw_deg = yaw_raw - g_level_yaw_offset_deg;

  // 调试输出（每秒 100 次姿态）
  if (kEnableSerialAttDebug) {
    static uint32_t last_serial_ms=0;
    if ((now_ms - last_serial_ms) >= 10) { last_serial_ms=now_ms; Serial.printf("ATT,%.2f,%.2f,%.2f\n", g_roll_deg, g_pitch_deg, g_yaw_deg); }
  }

  // 倾斜保护
  if (fabsf(g_roll_deg) > cfg.tilt_disarm_deg || fabsf(g_pitch_deg) > cfg.tilt_disarm_deg) {
    disarmNow(FS_TILT_LIMIT);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警④ 倾斜保护：横滚/俯仰超过 tilt_disarm_deg
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 遥控超时保护
  if (rc.last_ms != 0 && cmd_age_ms > cfg.cmd_timeout_ms) {
    disarmNow(FS_CMD_TIMEOUT);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警⑤ 遥控超时：cmd_age_ms > cfg.cmd_timeout_ms 成立
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 更新解锁状态
  // 【v1.3.2 新增】记录解锁前的状态，用于识别"解锁上升沿"（false→true 那一次）
  const bool was_armed = g_armed;
  updateArmingState(rc, now_ms);

  // ====================================================================
  // 【v1.3.4：解锁上升沿只重校陀螺，不再锁摆放姿态为水平】
  // --------------------------------------------------------------------
  // 🔴🔴 这里删掉了 v1.3.2 加的"把解锁瞬间摆放姿态写入水平偏置 + 强制
  //   把 g_roll/g_pitch/g_yaw 归零"逻辑——它是"起飞后持续飘移"的元凶：
  //   飞机摆在斜面上（遥测实测 pitch≈6.3°/roll≈2.3°），把斜姿态锁成偏置后，
  //   飞控就以"斜 6.3°"为目标保持，升力的水平分量让飞机一直往前/右下飘。
  //   强制归零本帧姿态只是掩盖问题一帧，下一帧 g_roll 仍由 use_roll-offset
  //   = 6.3°-6.3°=0 算出，姿态环看到的永远是"已水平"，自然不会纠平斜面。
  //
  //   v1.3.4 起：水平偏置恒为 0（重力基准，见 storage.ino），本帧姿态也不再
  //   强行归零，g_roll/g_pitch 如实反映相对重力的倾角；角度环目标 0 会把飞机
  //   自动纠平到真正水平 —— 无论摆在哪、无论 NVS 是否被擦除。
  //
  //   保留下面的"解锁瞬间重校陀螺零偏"（治侧翻），它与水平基准是两件事，
  //   v1.3.3 实测有效，用户已确认"可以起飞"，故原样保留。
  // ====================================================================
  if (g_armed && !was_armed) {
    // ====================================================================
    // 【v1.3.5 核心修复】解锁瞬间重校 IMU 零偏（陀螺 + 加速度计一起）
    // --------------------------------------------------------------------
    // 🔴 加速度计零偏是 2026-12-05 侧翻的真正根源（takeoff_log4 实证）：
    //   这块 MPU6050 的 roll 轴零偏 ~3.5°，飞机摆平、姿态读数却恒为
    //   roll=+3.5°。v1.3.4 以"重力方向"为水平基准后，这个假倾角直接喂给
    //   姿态环：解锁瞬间飞控以为飞机斜 3.5°，猛纠 → 纠过头到 -4.9° →
    //   振荡发散 → 一离地侧翻（遥测 roll: +3.6 → -4.9 全程在案）。
    //   v1.3.2/3 用"锁摆放姿态"回避了它（不翻但飘）；v1.3.4 换成真重力
    //   基准又把它暴露出来（不飘但翻）——只有把零偏本身修掉，才能既不翻
    //   也不飘。校准在 calibrateGyro() 内部顺带完成（见 hardware.ino）：
    //   静止采集 acc 平均，bias = avg - (0,0,1g)，水平面单点法。
    //
    //   v1.3.3 的陀螺重校原样保留（根治 yaw 零偏导致的对角电机交替顶满），
    //   现在同一个阻塞(约1s)里陀螺和加速度计的零偏一起校好。
    //
    // 为什么校准后必须立即重对齐姿态（realignAhrsFromAccel）：
    //   校准改变了"重力方向"的估计，姿态解算器的四元数还停在旧基准上，
    //   若不对齐，姿态环仍按 3.5° 假倾角猛纠。重对齐后 g_roll≈0，姿态环
    //   从真水平出发。摆放面若略斜 φ(<1°)，校准把"当前面"当作水平——
    //   与 v1.2 手动校准同语义，解锁不猛纠；桌面平放时 φ≈0 完全无残差。
    //
    // 为什么清 PID 积分：
    //   解锁前 yaw 环可能已因残留零偏累积了积分项，校准后零偏没了但积分还在，
    //   会继续输出纠偏力矩。resetAllPid() 把三个环的积分/历史全部清零。
    //
    // 为什么刷新 g_rc.last_ms：
    //   本次校准阻塞控制循环约 1 秒（500 采样×2ms），期间 WebSocket 回调不执行，
    //   遥控时间戳不更新。若不刷新，下一帧 cmd_age≈1000ms 会超过默认超时
    //   300ms，误触发 CMD_TIMEOUT 故障保护。校准结束立刻刷新为当前时间。
    // ====================================================================
    g_imu.calibrateGyro(500, 2);
    resetAllPid();
    g_rc.last_ms = millis();
    // 校准阻塞会让恢复后的第一帧 dt 异常巨大，标记豁免一帧，防止误判 DT_LIMIT
    g_dt_skip_frames = 1;
    // v1.3.5：重新读一帧干净 acc（已扣新零偏），立即把姿态解算器对齐到真重力
    if (g_imu.read(&s)) {
      realignAhrsFromAccel(s, nullptr, nullptr);
    }
    // ====================================================================
    // 【v1.3.6 核心修复②】解锁瞬间采样摇杆中心偏置（自动回中校准）
    // --------------------------------------------------------------------
    // 网页虚拟摇杆的中心会漂移（实测 yaw 偏 5%~9%），这份偏置进姿态环就是
    // 常驻差动指令：贴地时电机推力不均，离地瞬间直接掀翻机体（v1.3.5 试飞
    // 遥测实锤，见全局变量处的完整踩坑记录）。
    // 解锁前置条件强制油门 ≤ kArmThrottleMax，飞手此时必然松杆回中——
    // 与 acc 零偏校准同一哲学：解锁时机 = 全系统最可靠的"零输入"时刻。
    // 护栏：某轴 |值| ≥ 0.30 说明飞手正按着杆（或摇杆硬件故障），该轴跳过，
    // 保留上一次的偏置，绝不把"按杆"误当"中心"。
    // ====================================================================
    if (fabsf(rc.roll) < kRcCenterSampleMax)  g_rc_bias_roll  = rc.roll;
    if (fabsf(rc.pitch) < kRcCenterSampleMax) g_rc_bias_pitch = rc.pitch;
    if (fabsf(rc.yaw) < kRcCenterSampleMax)   g_rc_bias_yaw   = rc.yaw;
  }

  if (!g_armed) { g_led_mode = (rc.arm_request && !g_arm_inhibit) ? LED_ARMING : LED_DISARMED; sendTelemetry(dt, rc, cmd_age_ms, cfg); return; }
  g_led_mode = LED_ARMED;

  // 油门极低时强制停转
  const float throttle = clampf(rc.throttle, 0.0f, 1.0f);
  if (throttle <= kArmThrottleMax) {
    motorsWriteAll(0.0f, 0.0f, 0.0f, 0.0f);
    resetAllPid();
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // 起飞音效触发（首次推油门）
  if (!g_takeoff_sounded && throttle > kArmThrottleMax) {
    g_takeoff_sounded = true;
    buzzerPlay(BUZ_TAKEOFF);
  }

  // 计算控制量
  // 【v1.3.6】三轴先过摇杆中心修正（扣解锁采样偏置 + 死区），再乘满量程：
  //   虚拟摇杆中心漂移若不修，会变成常驻姿态/偏航指令 —— 贴地时电机推力
  //   严重不均，离地瞬间掀翻机体（v1.3.5 试飞遥测实锤的侧翻根源②）。
  //   油门不修：油门是单向行程，没有"中心"概念，且解锁停在低油门。
  const float roll_sp_deg  = applyRcCenterTrim(rc.roll,  g_rc_bias_roll)  * cfg.max_angle_deg;
  const float pitch_sp_deg = applyRcCenterTrim(rc.pitch, g_rc_bias_pitch) * cfg.max_angle_deg;
  const float yaw_rate_sp_dps = applyRcCenterTrim(rc.yaw, g_rc_bias_yaw)  * cfg.max_yaw_rate_dps;

  // 角度环（外环）输出期望角速度
  const float roll_rate_sp_dps = g_roll_angle_pid.update(roll_sp_deg - g_roll_deg, dt);
  const float pitch_rate_sp_dps = g_pitch_angle_pid.update(pitch_sp_deg - g_pitch_deg, dt);

  // 扭矩缩放（低油门时保持操控性）
  const float torque_scale = clampf(cfg.torque_scale_min + throttle * cfg.torque_scale_slope, 0.0f, 1.0f);

  // 角速度环（内环）输出归一化扭矩
  float roll_torque = g_roll_rate_pid.update(roll_rate_sp_dps - s.gx_dps, dt) * torque_scale;
  float pitch_torque = g_pitch_rate_pid.update(pitch_rate_sp_dps - s.gy_dps, dt) * torque_scale;
  float yaw_torque = g_yaw_rate_pid.update(yaw_rate_sp_dps - s.gz_dps, dt) * torque_scale;

  if (!isFinitef(roll_torque) || !isFinitef(pitch_torque) || !isFinitef(yaw_torque)) {
    disarmNow(FS_IMU_FAIL);
    g_led_mode = LED_FAILSAFE;
    buzzerPlay(BUZ_FAST_ALARM);   //故障报警⑥ PID 计算异常：roll_torque/pitch_torque/yaw_torque 非有限值
    sendTelemetry(dt, rc, cmd_age_ms, cfg);
    return;
  }

  // X 型混控（油门 + 横滚 + 俯仰 + 偏航）
  // ⚠️ 偏航项必须先乘 kYawTorqueSign 再进混控（详见 config.h 该常量处的说明）：
  //    本机电机实测布局（左前CW/右前CCW/左后CCW/右后CW）与混控默认约定
  //    （左前CCW/右前CW/右后CCW/左后CW）整体相反，不翻转符号 yaw 环即正反馈，
  //    表现为"起飞后加速自旋 → 螺旋升天"（2026-10-23 实测踩坑）。
  //    翻转点选在 PID 输出之后：杆向语义不变，网页摇杆/SBUS/gz 反馈零改动。
  float yaw_t = yaw_torque * kYawTorqueSign;
  float m0 = throttle + roll_torque + pitch_torque - yaw_t;   // 左前
  float m1 = throttle - roll_torque + pitch_torque + yaw_t;   // 右前
  float m2 = throttle - roll_torque - pitch_torque - yaw_t;   // 右后
  float m3 = throttle + roll_torque - pitch_torque + yaw_t;   // 左后

  // ========================================================================
  // 【v1.3.7 核心修复①】混控差动压缩（替代旧的逐电机 clamp）
  // ------------------------------------------------------------------------
  // 旧写法是 mN = clampf(mN, 0, 1) 逐个削顶，实测代价极大（2026-12-05 逐帧
  // 遥测：1880 个解锁帧里 1777 帧有电机被压到 0）：
  //   ① 四电机指令的算术平均恰好等于油门（差动项 roll/pitch/yaw 各自正负抵消），
  //      单边削顶会把这个平均值**拉低** —— 飞手推 0.37 实际只得到 0.30 的推力，
  //      于是"推不上去、越推越贴地、姿态环越要差动、削得越狠"的死循环；
  //   ② 差动被单边削掉后，等效控制增益塌陷且非线性，姿态环在低油门段变成
  //      bang-bang（遥测里四个电机在 0 和 1 之间来回蹦），这就是"起飞后机体
  //      自己越摆越大"的来源；
  //   ③ 削顶不对称还会甩出**净偏航力矩**（对角两个电机一个被削到 0、另一个
  //      没被削），yaw 环被迫用差动去补，实测出现过机体打转 110° 的甩尾。
  // 新做法：以油门为轴心、按比例压缩差动幅值，使其刚好装进 [0,1]：
  //   - 不单边削顶（保住差动的方向与两两比例，姿态环极性/相位不变）；
  //   - 基本不抬高总推力（轴心≈油门，最多上抬 0.10 换低油门段姿态权限，
  //     见下面 kMixerUpShift 的取舍说明），避免"混控自己加油门"让飞机窜起来；
  //   - 代价是低油门时可用差动幅值物理受限（油门 0.3 时最多 ±0.3），
  //     这是电机转速下限决定的客观限制，比"削一半"好得多。
  // ========================================================================
  {
    // 求四电机指令的极值（手工比较，避免引入额外函数/宏依赖）
    float mn = m0, mx = m0;
    if (m1 < mn) mn = m1;  if (m1 > mx) mx = m1;
    if (m2 < mn) mn = m2;  if (m2 > mx) mx = m2;
    if (m3 < mn) mn = m3;  if (m3 > mx) mx = m3;

    // 轴心 = 油门（数学上等于 (m0+m1+m2+m3)/4，见上面推导）。
    // 允许把轴心往上抬一点点（最多 kMixerUpShift），用来换低油门段的部分姿态权限：
    //   纯"零抬升"在油门 5%~15% 时可用差动只剩 ±(油门)，一推杆就翻，等于逼飞手
    //   瞬间把油门拉起来；纯"抬满"（Betaflight airmode 那种）又会在低油门时把
    //   平均推力从 0.15 直接抬到 0.5，新手会看到飞机"自己窜起来"。
    //   折中：只抬 kMixerUpShift，抬升带来的推力变化 ≤10%，可控；
    //   剩下仍越界的那部分再等比压缩。
    const float kMixerUpShift = 0.10f;
    float up_shift = 0.0f;
    if (mn < 0.0f) {
      up_shift = -mn;
      if (up_shift > kMixerUpShift) up_shift = kMixerUpShift;
    }
    // 【v1.3.8 修正】上抬量必须真的加到四个电机指令上，不能只拿去算 center。
    // 踩坑经过：初版只把 up_shift 用在 center 上，一旦"需要上抬、但总跨度又没超过
    //   max_span"（低油门小差动的常见小信号帧），代码走不进压缩分支，mn 仍是负数，
    //   最后被那句兜底 clampf 单边削到 0 —— 又回到"对角不对称削顶甩净偏航力矩"
    //   的老毛病（本文件上面第③条）。现在先整体上抬、同步抬高 mn/mx，再判断压缩，
    //   这样只要 up_shift 够（未触 kMixerUpShift 上限），mn 必然 ≥ 0，不再有任何削顶。
    if (up_shift > 0.0f) {
      m0 += up_shift; m1 += up_shift; m2 += up_shift; m3 += up_shift;
      mn += up_shift; mx += up_shift;
    }
    float center = throttle + up_shift;
    if (center > 1.0f) center = 1.0f;
    // 以 center 为轴心、上下都不越界所能容纳的**最大总跨度**：
    //   上边界到 1 的余量 (1-center) 与下边界到 0 的余量 center 取小者，再乘 2。
    float max_span = 2.0f * ((center < (1.0f - center)) ? center : (1.0f - center));
    if (max_span < 0.0f) max_span = 0.0f;

    const float span = mx - mn;                 // 本帧实际需要的差动总跨度
    if (span > max_span && span > 1e-6f) {
      // 差动幅值超出可用行程：围绕油门轴心等比压缩（保持符号与相对比例）
      const float k = max_span / span;
      m0 = center + (m0 - center) * k;
      m1 = center + (m1 - center) * k;
      m2 = center + (m2 - center) * k;
      m3 = center + (m3 - center) * k;
    }
  }

  // 最后仍做一次 clamp：上面已保证不越界，这里只兜浮点误差与极端参数
  // （例如 torque_scale 被调大到 >1 的病态配置）的底，绝不该再削掉有意义的差动。
  m0 = clampf(m0,0,1); m1 = clampf(m1,0,1); m2 = clampf(m2,0,1); m3 = clampf(m3,0,1);
  motorsWriteAll(m0,m1,m2,m3);

  // 发送遥测
  sendTelemetry(dt, rc, cmd_age_ms, cfg);
}

// ============================================================================
// 系统初始化与主循环
// ============================================================================

/**
 * @brief 打印固件身份横幅（开机 IDENTITY）
 *
 * 用途：
 *   1) 用户接上串口（115200，原生 USB-CDC）一眼确认烧的是哪个版本；
 *   2) 作为发布固件的"指纹"之一 —— 版本/编译时间都打印在串口里，
 *      配合发布包《指纹与烧录说明》可唯一确定固件来源。
 *
 * 参数：无。返回：无。
 * 调用时机：setup() 最开头（Serial.begin 之后），保证横幅是开机第一屏，
 *           不会被后续校准日志冲掉。
 *
 * 为什么用 FK_ID_* 宏而不是把字符串写死在这里：
 *   版本号等数据源统一收敛在 config.h 第零部分，发新版只改那一处，
 *   横幅和文档自动同步，避免"代码是 v1.1、横幅还打 v1.0"的漂移。
 */
static void printIdentity() {
  // 拼接写在 F() 括号里面：相邻字符串字面量在预处理期合并成一条，
  // 整条仍放进 flash（PROGMEM），不占 RAM。F() 展开后是指针，不能与字面量相加，
  // 所以绝不能写成 F("...") FK_ID_NAME 的形式。
  Serial.println(F("IDENTITY: ============================================"));
  Serial.println(F("IDENTITY:   " FK_ID_NAME));
  Serial.println(F("IDENTITY:   Version : " FK_ID_VERSION));
  // 板型行（v1.3 新增）：同一版本号可能同时存在 S3 版与火龙果版两套固件，
  // 现场接串口时靠这一行区分，避免"以为烧的是 A 板固件"。
  Serial.println(F("IDENTITY:   " FK_ID_BOARD));
  Serial.println(F("IDENTITY:   " FK_ID_SOURCE));
  Serial.println(F("IDENTITY:   Built   : " __DATE__ " " __TIME__));
  Serial.println(F("IDENTITY:   " FK_ID_AUTHOR));
  Serial.println(F("IDENTITY:   " FK_ID_BILI));
  Serial.println(F("IDENTITY:   " FK_ID_OSH));
  Serial.println(F("IDENTITY:   " FK_ID_TAOBAO));
  Serial.println(F("IDENTITY:   " FK_ID_GITHUB));
  Serial.println(F("IDENTITY: ============================================"));
}

void setup() {
  // 第一件事先关 brownout（参考 flix power.ino）：必须在 WiFi/电机等大电流
  // 外设启动之前生效，晚了就可能错过浪涌窗口。寄存器写不依赖串口，放最前面。
  REG_CLR_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_ENA);

  Serial.begin(115200);
  delay(200);
  Serial.println("Boot...");
  printIdentity();   // 开机第一屏：版本与品牌横幅（指纹校验用）

  // LED 初始化（三灯板型：红绿蓝；单灯板型：合成到唯一板载灯）
  // ledInit() 内部已按板型完成引脚模式配置，这里不再重复 pinMode。
  g_led_mode = LED_BOOT;
  ledInit();

  // 蜂鸣器初始化并播放上电提示音
  buzzerInit();
  buzzerPlay(BUZ_POWER_ON);

  // 电机初始化（硬件层）
  const bool motor_ok = motorInit();
  motorsWriteAll(0,0,0,0);
  if (!motor_ok) {
    Serial.println("LEDC motor init FAILED");
    g_motor_fault = true;
    disarmNow(FS_MOTOR_FAIL);
    g_led_mode = LED_FAILSAFE;
    setStatusMsg("FAILSAFE: MOTOR_FAIL (LEDC init)");
  }

  // IMU 自动检测与初始化
  if (!g_imu.begin()) {
    Serial.println("IMU init FAILED (no sensor detected)");
    while (true) delay(1000);
  }
  Serial.println("Calibrating gyro... keep still");
  g_imu.calibrateGyro(500, 2);
  Serial.println("Gyro calibration done");

  // 姿态滤波器初始化
  g_ahrs_madgwick.begin(kMadgwickBeta);
  g_ahrs_mahony.begin(kMahonyKp, kMahonyKi);
  g_ahrs_mahony.setIntegralLimitRads(kMahonyIntegralLimitRads);
  g_ahrs_mahony.setSpinRateLimitDps(kMahonySpinLimitDps);

  // 加载并应用 PID 参数
  loadTunings();
  applyTunings(g_tunings);
  resetAllPid();

  // 配置电池电压 ADC
  if (kVbattAdcPin >= 0) {
#if defined(ARDUINO_ARCH_ESP32)
    analogReadResolution(12);
    analogSetPinAttenuation(kVbattAdcPin, ADC_11db);
#endif
  }

  // 初始状态为上锁（无故障）
  disarmNow(FS_NONE);

  // 启动 WiFi 热点和 Web 服务器
  wifiStartAp();
  webServerStart();

  // 系统就绪提示音
  buzzerPlay(BUZ_READY);
  g_led_mode = LED_DISARMED;
  Serial.println("Ready. Open http://192.168.4.1/");
}

void loop() {
  static uint32_t last_us = 0, next_us = 0;

  // 更新 LED 状态（红绿灯）
  ledUpdate();

  // 更新蜂鸣器状态机
  buzzerUpdate();

  const uint32_t now_us = micros();
  if (last_us == 0) { last_us = now_us; next_us = now_us + kLoopPeriodUs; return; }
  if ((int32_t)(now_us - next_us) >= 0) {
    while ((int32_t)(now_us - next_us) >= 0) next_us += kLoopPeriodUs;
    const float dt = (now_us - last_us) * 1e-6f;
    last_us = now_us;

    // 核心控制循环
    controlStep(dt);

    // 电压告警检查（每200ms）
    static uint32_t last_voltage_check_ms = 0;
    uint32_t now_ms = millis();
    if (now_ms - last_voltage_check_ms >= 200) {
      last_voltage_check_ms = now_ms;
      updateVoltageAlert();
    }

    // 蓝色 LED 状态更新（慢闪/常亮/快闪）
    static uint32_t last_blue_update = 0;
    if (now_ms - last_blue_update >= 50) {
      last_blue_update = now_ms;
      RcCommand rc = getRcCommand();
      bool flying = g_armed && (rc.throttle > 0.05f);
      bool led_on = false;
      if (flying) {
        led_on = (now_ms % 200) < 100;          // 快闪（周期200ms）
      } else if (g_websocket_connected) {
        led_on = true;                          // 常亮（网页连接）
      } else {
        led_on = (now_ms % 1000) < 500;         // 慢闪（待机）
      }
      // 统一走 setBlueLed()：三灯板型直接写 led3；单灯板型则把"蓝灯状态"
      // 叠加到唯一那颗灯上（蓝灯亮 = 最亮，灭后自动回落红绿亮度）。
      // 🔴 不要在这里直接 digitalWrite(led3, ...) —— 火龙果板 led3 = -1，
      //    直接写会拿 -1 去操作 GPIO（未定义行为）。
      setBlueLed(led_on);
    }

    // 电压告警 LED 覆盖（优先级高于飞控状态）
    applyVoltageLed();

  } else {
    delayMicroseconds(50);
  }
}