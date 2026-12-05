/**
 * @file storage.ino
 * @brief 参数存储模块（NVS 非易失性存储）,20260612
 * @brief 淘宝店: 耀坤智联（提供本项目所需电子元器件套件，基础元件仅需9.9元） ； 
 * @brief 哔哩哔哩B站：耀坤智联 ； 
 * @brief 嘉立创开源硬件平台：耀坤无人机（星火计划2026开源项目）
 *        开源工程页：https://oshwhub.com/lindahe/project_sulkgarf
 * 
 * 本文件包含飞控所有可调节参数的 NVS 存储实现。
 * 包括 PID 参数、运行时配置（最大角度、超时等）、水平校准偏置、滤波器模式等。
 * 这些参数在 setup() 中加载，在 Web 调参时保存。
 */

#include "drone_types.h"
#include "config.h"
#include <Preferences.h>

// ============================================================
// 参数存储全局变量（定义）
// ============================================================

// 运行时配置（从网页可调节的参数）
RuntimeConfig g_config = {
  kDefaultMaxAngleDeg, kDefaultMaxYawRateDps, kDefaultTiltDisarmDeg,
  kDefaultCmdTimeoutMs, kDefaultTelemPeriodMs,
  kDefaultTorqueScaleMin, kDefaultTorqueScaleSlope,
};

// PID 调参组
Tunings g_tunings = {
  {2.0f, 0.001f, 0.0f},     // 角度环 PID
  // 角速率环 PID（横滚/俯仰）：Kp 0.025→0.010、Ki 0、Kd 0.0002→0.00008
  // （2026-11-10 折中值：网友用 v1.1+MPU6050 实飞过的 0.003/0/0.00004 与
  //   本机 10-23 实飞过的 0.025/0/0.0002 之间的中间档，增益约为原值的 40%）。
  // 【背景】0.003 那组在本机 6500 上试飞侧翻——但侧翻嫌疑主要是 6500 动态
  //   链路（yaw 环符号从未实飞验证），不一定是增益问题；折中 0.010 用于
  //   再飞验证：若仍侧翻，问题指向动态链路而非增益。
  // 【Kd 同步】保持与 Kp 相同的 1/2.5 缩放比例（P/D 比例不变）。
  // 【注意】这是"出厂默认值"：网页保存过参数的板子 NVS 里有 r_kp/r_ki/r_kd，
  //   会优先于这里的默认值，改默认不影响已保存参数——想统一新默认需在网页
  //   重设并保存，或重置参数存储。
  {0.010f, 0.0f, 0.00008f},
  // 偏航角速率 PID：Ki 从 0 改为 0.005（2026-10-23 实测修复"匀速自旋"）。
  // 【为什么必须有 Ki】yaw 是单层角速率环（横滚/俯仰有外层角度环兜底，yaw 没有），
  // Ki=0 时电机/桨的扭矩不对称没有手段消除——P 控制器只能"靠残余转速换反扭矩"，
  // 表现就是飞机匀速自旋（地效下不对称被放大，近地面更明显）。
  // 【量级依据】yaw 输出限幅 ±0.3（归一化扭矩）；取 Ki=0.005，在 20°/s 残余误差下
  // 约 1 秒即可积出 0.1 量级的反扭矩吃掉不对称；Pid 类自带抗饱和（限幅时积分×0.99），不会积爆。
  {0.030f, 0.005f, 0.0f},
};

// 水平校准偏置
float g_level_roll_offset_deg = 0.0f;
float g_level_pitch_offset_deg = 0.0f;
float g_level_yaw_offset_deg = 0.0f;

// PID 参数脏标志及互斥锁
volatile bool g_tunings_dirty = false;
portMUX_TYPE g_cfgMux = portMUX_INITIALIZER_UNLOCKED;

// 当前姿态滤波器模式（0: Madgwick, 1: Mahony, 2: 互补滤波）
FilterMode g_filter_mode = kFilterMode;

// NVS 偏好设置对象
Preferences g_prefs;

// ============================================================
// 辅助函数：对运行时配置进行限幅（内部使用，static）
// ============================================================
static void clampConfig(RuntimeConfig *cfg) {
  cfg->max_angle_deg = clampf(cfg->max_angle_deg, kMinMaxAngleDeg, kMaxMaxAngleDeg);
  cfg->max_yaw_rate_dps = clampf(cfg->max_yaw_rate_dps, kMinMaxYawRateDps, kMaxMaxYawRateDps);
  cfg->tilt_disarm_deg = clampf(cfg->tilt_disarm_deg, kMinTiltDisarmDeg, kMaxTiltDisarmDeg);
  cfg->cmd_timeout_ms = clampu32(cfg->cmd_timeout_ms, kMinCmdTimeoutMs, kMaxCmdTimeoutMs);
  cfg->telem_period_ms = clampu32(cfg->telem_period_ms, kMinTelemPeriodMs, kMaxTelemPeriodMs);
  cfg->torque_scale_min = clampf(cfg->torque_scale_min, kMinTorqueScaleMin, kMaxTorqueScaleMin);
  cfg->torque_scale_slope = clampf(cfg->torque_scale_slope, kMinTorqueScaleSlope, kMaxTorqueScaleSlope);
}

// ============================================================
// 从 NVS 加载所有参数
// ============================================================
void loadTunings() {
  g_prefs.begin("drone", true);   // 只读模式打开命名空间 "drone"

  // PID 参数
  g_tunings.angle.kp = g_prefs.getFloat("a_kp", g_tunings.angle.kp);
  g_tunings.angle.ki = g_prefs.getFloat("a_ki", g_tunings.angle.ki);
  g_tunings.angle.kd = g_prefs.getFloat("a_kd", g_tunings.angle.kd);
  g_tunings.rate.kp = g_prefs.getFloat("r_kp", g_tunings.rate.kp);
  g_tunings.rate.ki = g_prefs.getFloat("r_ki", g_tunings.rate.ki);
  g_tunings.rate.kd = g_prefs.getFloat("r_kd", g_tunings.rate.kd);
  g_tunings.yaw.kp = g_prefs.getFloat("y_kp", g_tunings.yaw.kp);
  g_tunings.yaw.ki = g_prefs.getFloat("y_ki", g_tunings.yaw.ki);
  g_tunings.yaw.kd = g_prefs.getFloat("y_kd", g_tunings.yaw.kd);

  // 运行时配置
  g_config.max_angle_deg = g_prefs.getFloat("max_ang", g_config.max_angle_deg);
  g_config.max_yaw_rate_dps = g_prefs.getFloat("max_yaw", g_config.max_yaw_rate_dps);
  g_config.tilt_disarm_deg = g_prefs.getFloat("tilt_dis", g_config.tilt_disarm_deg);
  g_config.cmd_timeout_ms = g_prefs.getUInt("cmd_to", g_config.cmd_timeout_ms);
  g_config.telem_period_ms = g_prefs.getUInt("telem_ms", g_config.telem_period_ms);
  g_config.torque_scale_min = g_prefs.getFloat("tq_min", g_config.torque_scale_min);
  g_config.torque_scale_slope = g_prefs.getFloat("tq_slope", g_config.torque_scale_slope);
  clampConfig(&g_config);

  // ------------------------------------------------------------------------
  // 水平校准偏置：🔴 v1.3.1 起不再读取 NVS 里的旧值（刷机放稳即可飞）
  // ------------------------------------------------------------------------
  // 为什么弃用旧值：
  //   旧逻辑把"人工水平校准时的倾角"存进 NVS，下次上电再读回来。但这有个致命
  //   前提——每次起飞的摆放平面必须和校准时一样平。一旦：
  //     ① 整片擦除刷机后 NVS 被清（偏置=0，飞机却摆在略斜的桌面/地面）；或
  //     ② 在校准后换了摆放平面（地毯/斜坡/不平地面）；
  //   读回的偏置就是错的，飞控从带误差的姿态起飞 → 起飞侧翻。这正是 11-12 与
  //   本次侧翻的同一个根因。
  //
  // 新逻辑（与主文件 loop 内"静止自动水平校准"配合）：
  //   上电一律从 0 起，飞机放稳 400ms 后由重力方向自动重建零偏（等价于每次
  //   上电在当前摆放平面上自动做一次水平校准）。因此不依赖 NVS、不怕擦除、
  //   不怕换平面 —— 刷完固件、放稳、起飞即可，无需任何手动校准操作。
  //
  // 兼容说明：saveTunings() 仍会把 lvl_* 写进 NVS（保留字段结构不破坏旧数据），
  //   但 loadTunings() 不再使用它。人工「水平校准」按钮依然有效（它直接改内存
  //   里的零偏变量并立即生效），只是不再需要。
  g_level_roll_offset_deg  = 0.0f;
  g_level_pitch_offset_deg = 0.0f;
  g_level_yaw_offset_deg   = 0.0f;

  // 滤波器模式
  const uint32_t imu_filt = g_prefs.getUInt("imu_filt", (uint32_t)g_filter_mode);
  if (imu_filt <= (uint32_t)FILTER_COMP) {
    g_filter_mode = (FilterMode)imu_filt;
  }

  // 蜂鸣器设置（注意：这些函数在 hardware.ino 中实现）
  bool mute = g_prefs.getBool("buz_mute", false);
  setBuzzerMute(mute);
  uint8_t repeat = g_prefs.getUChar("to_repeat", 3);
  setTakeoffRepeat(repeat);

  g_prefs.end();
}

// ============================================================
// 保存所有参数到 NVS
// ============================================================
void saveTunings() {
  g_prefs.begin("drone", false);  // 读写模式打开命名空间 "drone"

  // PID 参数
  g_prefs.putFloat("a_kp", g_tunings.angle.kp);
  g_prefs.putFloat("a_ki", g_tunings.angle.ki);
  g_prefs.putFloat("a_kd", g_tunings.angle.kd);
  g_prefs.putFloat("r_kp", g_tunings.rate.kp);
  g_prefs.putFloat("r_ki", g_tunings.rate.ki);
  g_prefs.putFloat("r_kd", g_tunings.rate.kd);
  g_prefs.putFloat("y_kp", g_tunings.yaw.kp);
  g_prefs.putFloat("y_ki", g_tunings.yaw.ki);
  g_prefs.putFloat("y_kd", g_tunings.yaw.kd);

  // 运行时配置
  g_prefs.putFloat("max_ang", g_config.max_angle_deg);
  g_prefs.putFloat("max_yaw", g_config.max_yaw_rate_dps);
  g_prefs.putFloat("tilt_dis", g_config.tilt_disarm_deg);
  g_prefs.putUInt("cmd_to", g_config.cmd_timeout_ms);
  g_prefs.putUInt("telem_ms", g_config.telem_period_ms);
  g_prefs.putFloat("tq_min", g_config.torque_scale_min);
  g_prefs.putFloat("tq_slope", g_config.torque_scale_slope);

  // 水平校准偏置
  g_prefs.putFloat("lvl_roll", g_level_roll_offset_deg);
  g_prefs.putFloat("lvl_pitch", g_level_pitch_offset_deg);
  g_prefs.putFloat("lvl_yaw", g_level_yaw_offset_deg);

  // 滤波器模式
  g_prefs.putUInt("imu_filt", (uint32_t)g_filter_mode);

  // 蜂鸣器设置
  g_prefs.putBool("buz_mute", isBuzzerMuted());
  g_prefs.putUChar("to_repeat", getTakeoffRepeat());

  g_prefs.end();
}