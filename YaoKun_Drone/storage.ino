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
  // 角速率环 PID（横滚/俯仰）
  // ------------------------------------------------------------------------
  // 🔴 v1.3.7：恢复 0.025/0/0.0002 —— 这是 2026-10-23 在本机实飞验证过的唯一一组值。
  //   为什么推翻 11-10 的"折中值 0.010/0/0.00008"：
  //     11-10 那组是为排查"6500 侧翻"临时砍到 40% 的**未实飞验证**值，注释里也写明
  //     "用于再飞验证"。12-05 v1.3.6 试飞遥测给出了它的直接后果：
  //     悬停段姿态长期卡在 roll -5.7° / pitch -1.5° 收敛不回来（setpoint 是 0）。
  //     按串级关系算：外环 2.0×5.7°≈11dps 速率指令，内环 Kp=0.010 只能给出约
  //     0.11 的归一化扭矩，压不住这一点扰动 → 稳不住 0° → 机体带着 5.7° 倾斜
  //     持续水平加速 → 飞手视角"起飞就向右前方飘走"。
  //     粗算：0.010 下要有 0.5 满扭矩得 50dps 误差，等于把整机姿态"放软"到没法飞；
  //     0.025 下 1° 姿态误差≈0.05 扭矩，才是正常四轴的刚度。
  //   Ki 保持 0：横滚/俯仰有外层角度环兜底，积分交给角度环的 Ki 去积，
  //     内环再加 Ki 容易在低油门（推力非线性最强处）积爆。
  //   Kd 保持 Kp 的 0.008 倍比例（0.0002/0.025 = 0.00008/0.010），只放大不加比例。
  // 【注意】这是"出厂默认值"：网页保存过参数的板子 NVS 里有 r_kp/r_ki/r_kd，
  //   会优先于这里的默认值。为此 v1.3.7 在 loadTunings() 里加了 tune_v 版本闸门，
  //   旧板首次刷入本版会强制刷新一次（见该函数内说明）。
  {0.025f, 0.0f, 0.0002f},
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

  // ------------------------------------------------------------------------
  // 🔴 v1.3.7 调参版本闸门：一次性强制刷新角速率环增益
  // ------------------------------------------------------------------------
  // 为什么必须有这道闸门：
  //   NVS 里只要存过 r_kp/r_ki/r_kd，上面的 getFloat 就会用旧值，改默认值对
  //   旧板**完全无效** —— 会出现"刷了新固件、飞机行为一点没变"的假象，
  //   白白浪费一轮试飞（本机历史上在网页保存过参数，必须防这一手）。
  // 做法：
  //   NVS 记一个 tune_v 版本号。低于本版要求（140）时，把速率环三参数强制
  //   写成 10-23 实飞验证值，并在本函数末尾（关闭只读句柄之后）落盘一次，
  //   同时写入 tune_v=140。之后飞手在网页上调的参数会被正常尊重，不再被刷。
  //   一次性，不是每次开机都强制。
  // 数值依据见 g_tunings 定义处的长注释（0.025/0/0.0002）。
  static const uint16_t kTuneSchema = 140;
  bool force_rate_defaults = false;
  if (g_prefs.getUShort("tune_v", 0) < kTuneSchema) {
    g_tunings.rate.kp = 0.025f;
    g_tunings.rate.ki = 0.0f;
    g_tunings.rate.kd = 0.0002f;
    force_rate_defaults = true;
  }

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

  // v1.3.7 调参闸门：把强制刷新的速率环增益落盘一次（只读句柄已关闭，重开写模式）
  // 为什么不在读阶段就写：Preferences 同一命名空间不允许同时开两个句柄（第二个
  //   begin 会失败，写入静默丢失），所以必须先 end() 再 begin(..., false)。
  if (force_rate_defaults) {
    g_prefs.begin("drone", false);
    g_prefs.putFloat("r_kp", g_tunings.rate.kp);
    g_prefs.putFloat("r_ki", g_tunings.rate.ki);
    g_prefs.putFloat("r_kd", g_tunings.rate.kd);
    g_prefs.putUShort("tune_v", kTuneSchema);
    g_prefs.end();
    Serial.printf("TUNE: v1.3.7 强制刷新速率环 Kp=%.3f Kd=%.5f（旧 NVS 值作废）\n",
                  g_tunings.rate.kp, g_tunings.rate.kd);
  }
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