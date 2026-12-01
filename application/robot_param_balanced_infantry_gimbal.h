/**
  * @file       robot_param_balanced_infantry_gimbal.h
  * @brief      这里是平衡步兵机器人云台部分参数配置文件，包括物理参数、PID参数等
  */

#ifndef INCLUDED_ROBOT_PARAM_H
#define INCLUDED_ROBOT_PARAM_H
#include "robot_typedef.h"

#define GIMBAL_TYPE GIMBAL_YAW_PITCH_DIRECT  // 选择云台类型
#define SHOOT_TYPE SHOOT_FRIC_TRIGGER        // 选择发射机构类型

// clang-format off
#define __SELF_BOARD_ID C_BOARD_BALANCE_GIMBAL  // 本板ID
#define __GYRO_BIAS_YAW  -0.00017f           // 陀螺仪零飘，单位rad/s0.003096855f

#define __CONTROL_LINK_RC  CL_RC_DIRECT   // 控制链路选择：RC直连
#define __CONTROL_LINK_KM  CL_KM_RC      // 控制链路选择：键鼠数据

/*******************************************************************************/
/* Gimbal                                                                      */
/*******************************************************************************/
//gimbal_init-------------------------------
#define GIMBAL_INIT_TIME (uint32_t)1000

// gimbal can
#define GIMBAL_CAN 1
#define GIMBAL_STDID 0x1FE

//mouse sensitivity ---------------------
/* 鼠标云台映射参数（2026-11-24 修复“动一下就乱晃”，仅在云台 IMU 档生效）
 * 实现：reference += MOUSE_*_SIGN * 原始增量 / 灵敏度
 * 乱晃的两个成因（均已在代码里修掉）：
 *   1) 重复累加（主因）：官方手册写明接收机“每隔 14 ms 发一帧”，而控制环 1 ms，
 *      直接读 rc_ctrl.mouse.x/y 会让同一份位移被重复使用十几次。现改由
 *      GetDt7MouseDelta() 在中断里累加、控制环每周期取走一次，与帧率无关。
 *   2) 量级错：原 0.5 是“乘”的量级，配代码里的除法等于放大 2 倍。
 * 灵敏度含义：每单位原始增量的角步长 = 1 / MOUSE_SENSITIVITY。
 * 手册给出鼠标 x/y 为 int16（满量程 ±32767，静止值 0），正常甩动量级几百~几千，
 * 故默认 2000：一次约 10 cm 的甩动（≈4~6k 计数）对应约 2~3 rad（120°~180°）。
 * 标定方法（台架，不需要重新下载）：
 *   1) Keil Watch 看 gimbal_debug_mouse_dx/dy，记下正常推鼠标时的原始增量峰值 P；
 *   2) 直接改 RAM 变量 gimbal_mouse_sensitivity 试手感，直到合适；
 *   3) 把定好的数写回本宏，否则重新上电又回到默认值。
 * 方向反了只改 MOUSE_YAW_SIGN / MOUSE_PITCH_SIGN（±1），不要动 gimbal 逻辑。 */
#define MOUSE_SENSITIVITY (2000.0f)   //默认灵敏度：原始增量 → rad 的分母，越大越慢
#define MOUSE_DEADLINE    (5)         //原始增量死区：|Δ| ≤ 该值视为接收机抖动
#define MOUSE_MAX_STEP    (1.50f)     //单次最大转角(rad≈86°)：正常快甩约 1rad 不受限，
                                      //只拦 ±32767 级异常帧（3.5≈200° 等于不限幅，已收回）
#define MOUSE_YAW_SIGN    (-1.0f)     //yaw 方向（右移鼠标=右转）；实测反了取反
#define MOUSE_PITCH_SIGN  (-1.0f)     //pitch 方向（上移鼠标=抬头）；实测反了取反

/* 鼠标位移「摊平」窗口（2026-11-25，方案 A1，治"移动时一顿一顿"）
 * = DBUS 帧周期(约 14ms) ÷ 控制周期(1ms) = 14。
 * 滑动平均在 71.4·k Hz 处有零点，正好吃掉 DBUS 的台阶基频；
 * 一阶低通（原 MOUSE_STEP_ALPHA）只有衰减（71Hz 处约 22%）没有零点，所以治不好——
 * 实测确认后已删除，改用本方案。
 * 调大：更平滑、滞后增加（群延迟≈N/2 ms）；调小：更跟手、台阶会回来。
 * 若实测帧率不是 ~71Hz，把 N 改成 "帧周期(ms) ÷ 控制周期(ms)"。 */
#define MOUSE_SPREAD_N   (14)

/* 鼠标云台映射总开关：0 = 不生效（默认，安全）；1 = 中档(IMU)用鼠标转云台。
 * 打开步骤（台架）：
 *   1) 先保持 0 上板，中档推鼠标，Watch 看 gimbal_debug_mouse_dx/dy 的真实量级；
 *   2) 按上面的公式估一个 MOUSE_SENSITIVITY；
 *   3) 把本宏改 1，Rebuild All + 重新下载，再确认方向和手感。
 * 关闭时云台行为与“没有鼠标映射”完全一致。 */
#define GIMBAL_MOUSE_ENABLE (1)

//remote controller sensitivity ---------------------
#define REMOTE_CONTROLLER_SENSITIVITY  ( 100000.0f)
#define REMOTE_CONTROLLER_MAX_DEADLINE ( 20.0f)
#define REMOTE_CONTROLLER_MIN_DEADLINE (-20.0f)
//motor parameters ---------------------
//电机id
#define GIMBAL_DIRECT_YAW_ID   ((uint8_t)3)
#define GIMBAL_DIRECT_PITCH_ID ((uint8_t)2)

//电机can口
#define GIMBAL_DIRECT_YAW_CAN   ((uint8_t)2)
#define GIMBAL_DIRECT_PITCH_CAN ((uint8_t)1)

//电机种类
#define GIMBAL_DIRECT_YAW_MOTOR_TYPE   ((MotorType_e)DJI_M6020)
#define GIMBAL_DIRECT_PITCH_MOTOR_TYPE ((MotorType_e)DJI_M6020)

//旋转方向
#define GIMBAL_DIRECT_YAW_DIRECTION   ( -1)
#define GIMBAL_DIRECT_PITCH_DIRECTION ( -1)

//减速比
#define GIMBAL_DIRECT_YAW_REDUCTION_RATIO   (1)
#define GIMBAL_DIRECT_PITCH_REDUCTION_RATIO (1)

//电机运行模式
#define GIMBAL_DIRECT_YAW_MODE   (DJI_CURRENT_MODE)
#define GIMBAL_DIRECT_PITCH_MODE (DJI_CURRENT_MODE)

//physical parameters ---------------------
// 抬头行程先按 0.70（同 MID=-2.08 机构的上游参数）放宽；实测机械行程后按 P_up - z - margin 修正
#define GIMBAL_UPPER_LIMIT_PITCH ( 0.60f)
#define GIMBAL_LOWER_LIMIT_PITCH (-0.40f)

//yaw轴相对底盘的活动范围限位(rad)，仅在GIMBAL_IMU手动模式下生效，自瞄模式不限制
#define GIMBAL_UPPER_LIMIT_YAW ( 1.5707964f)   // +π/2
#define GIMBAL_LOWER_LIMIT_YAW (-1.5707964f)   // -π/2

//电机角度中值设置
#define GIMBAL_DIRECT_PITCH_MID (-2.08f)  //云台初始化正对齐的时候使用的pitch轴正中心量
#define GIMBAL_DIRECT_YAW_MID   (-1.089f)     //云台初始化正对齐的时候使用的yaw轴正中心量

//PID parameters ---------------------
//YAW ANGLE
#define KP_GIMBAL_YAW_ANGLE       (20.0f)//28
#define KI_GIMBAL_YAW_ANGLE       (5.0f)
#define KD_GIMBAL_YAW_ANGLE       (10.0f)
#define MAX_IOUT_GIMBAL_YAW_ANGLE (0.0f)
#define MAX_OUT_GIMBAL_YAW_ANGLE  (20.0f)
//VELOCITY:角速度
#define KP_GIMBAL_YAW_VELOCITY       (5000.0f)//5000
#define KI_GIMBAL_YAW_VELOCITY       (15.0f)
#define KD_GIMBAL_YAW_VELOCITY       (1.0f)
#define MAX_IOUT_GIMBAL_YAW_VELOCITY (2000.0f)
#define MAX_OUT_GIMBAL_YAW_VELOCITY  (25000.0f)

//PITCH ANGLE
#define KP_GIMBAL_PITCH_ANGLE       (20.0f)//27
#define KI_GIMBAL_PITCH_ANGLE       (1.0f)
#define KD_GIMBAL_PITCH_ANGLE       (1.0f)//10
#define MAX_IOUT_GIMBAL_PITCH_ANGLE (0.0f)
#define MAX_OUT_GIMBAL_PITCH_ANGLE  (20.0f)
//VELOCITY:角速度
#define KP_GIMBAL_PITCH_VELOCITY       (3500.0f)
#define KI_GIMBAL_PITCH_VELOCITY       (17.0f)
#define KD_GIMBAL_PITCH_VELOCITY       (0.0f)
#define MAX_IOUT_GIMBAL_PITCH_VELOCITY (3000.0f)
#define MAX_OUT_GIMBAL_PITCH_VELOCITY  (25000.0f)

/*******************************************************************************/
/* Vision USB CDC SP                                                           */
/*******************************************************************************/
// 1: USB 只跑 SP（视觉联调）；0: 保持原 0x5A 调试协议
#ifndef VISION_SP_ENABLE
#define VISION_SP_ENABLE 1
#endif

// 没接裁判系统时先固定弹速，单位 m/s
#ifndef VISION_BULLET_SPEED
#define VISION_BULLET_SPEED (15.0f)
#endif

// 视觉命令超时，ms（协议 8.2：100 ms 无合法下行帧进入保护）
#ifndef VISION_CMD_TIMEOUT_MS
#define VISION_CMD_TIMEOUT_MS 100u
#endif

// 视觉 pitch 与云台内部 pitch 的符号关系：+1 同号，-1 反号；先 -1，实测再翻
#ifndef VISION_PITCH_SIGN
#define VISION_PITCH_SIGN (-1.0f)
#endif

// 视觉下行命令符号：只影响 reference，不影响 43B 遥测
// 右手系：yaw 正 = 左转，目标从左到右 yaw 应该是减小的
#ifndef VISION_CMD_YAW_SIGN
#define VISION_CMD_YAW_SIGN (1.0f)
#endif
// pitch 命令单独一个符号；实测反了改这里，不要动上面的遥测符号
#ifndef VISION_CMD_PITCH_SIGN
#define VISION_CMD_PITCH_SIGN (-1.0f)
#endif

/* ===== 方案 A：视觉 pitch 线性校准层（2026-11-19） =====
 * 目的：上位机下发的 cmd.pitch 原样保留（协议/日志/视觉端都不改），只在固件内部把
 *       “视觉角 → 云台参考角”做一次线性标定，使同样的输入产生更大的实际转角。
 * 公式：reference = K * (VISION_CMD_PITCH_SIGN * cmd.pitch) + B
 *   K = VISION_PITCH_CAL_GAIN ：1.0f = 不放大（原行为）；>1 = 转得更多（会同时放大视觉抖动）
 *   B = VISION_PITCH_CAL_BIAS ：单位 rad，抬头为正；用于整体抬高/压低
 * 注意：
 *   1) 只影响 AUTO_AIM 的 pitch 参考值；yaw、反馈、43B 遥测都不变；
 *   2) 视觉下发的 6.5° pitch_offset 包含在 cmd.pitch 里，K 会把它一起放大
 *      （K=1.5 → 9.75°）；若只想放大仰角、不放大该偏置，可设 B = (1-K) * 0.1135；
 *   3) 标定在限位夹取之前，放大后更容易顶到 [z-0.40, z+2.00]；同时会放大 set.curr 的摆动；
 *   4) 标定完成后记录 K/B 的值；不想要就改回 K=1.0f、B=0.0f。 */
#ifndef VISION_PITCH_CAL_GAIN
#define VISION_PITCH_CAL_GAIN (1.00f)
#endif
#ifndef VISION_PITCH_CAL_BIAS
#define VISION_PITCH_CAL_BIAS (0.0f)
#endif

// 视觉 yaw 常值偏置，rad
#ifndef VISION_YAW_OFFSET
#define VISION_YAW_OFFSET (0.0f)
#endif

// 自瞄调试：1 只收 29B、云台保持世界角不动；0 正常跟视觉目标
#ifndef VISION_AIM_DEBUG
#define VISION_AIM_DEBUG 0
#endif

// 视觉参考值调理（只作用于 AUTO_AIM 的参考值，不滤反馈）：
// 一阶低通 + 每控制周期最大变化量，把 100 Hz 台阶/丢包跳变磨成斜坡，抑制抖动。
// 抖动大：VISION_REF_MAX_STEP 调小、VISION_REF_TAU_S 调大；跟得慢就反过来。
#ifndef VISION_REF_TAU_S
#define VISION_REF_TAU_S (0.01f)      // (s) 一阶低通时间常数，8 ms ≈ 20 Hz
#endif
#ifndef VISION_REF_MAX_STEP
#define VISION_REF_MAX_STEP (0.013f)   // (rad / 1 ms 控制周期) = 3 rad/s
#endif
#define VISION_REF_ALPHA (0.001f / (VISION_REF_TAU_S + 0.001f))  // 控制周期按 1 ms 计

/* yaw 视觉参考值调理（2026-11-19，与 pitch 同结构）：
 * 只作用于 AUTO_AIM 的 yaw 参考值，不滤反馈；一阶低通 + 每周期限速。
 * 默认值与 pitch 相同；想单独调 yaw 就改这两个，不影响 pitch。
 * 注意 yaw 是 ±π 环绕角，滤波误差必须先做 ±π 环绕（代码里已处理），否则跨 ±π 会跳 2π。 */
#ifndef VISION_YAW_REF_TAU_S
#define VISION_YAW_REF_TAU_S (VISION_REF_TAU_S)        // (s) 默认同 pitch
#endif
#ifndef VISION_YAW_REF_MAX_STEP
#define VISION_YAW_REF_MAX_STEP (VISION_REF_MAX_STEP)  // (rad / 1 ms) 默认同 pitch
#endif
#define VISION_YAW_REF_ALPHA (0.001f / (VISION_YAW_REF_TAU_S + 0.001f))


/*******************************************************************************/
/* Shoot                                                                       */
/*******************************************************************************/
//physical parameters ---------------------
#define FRIC_RADIUS 0.03f  // (m)摩擦轮半径
#define BULLET_NUM 10       // 定义拨弹盘容纳弹丸个数
#define GUN_NUM 1          // 定义枪管个数（一个枪管2个摩擦轮）
#define TRIGGER_REDUCTION_RATIO 1.0f   // 拨弹盘额外齿轮减速比(不含电机内部减速比)
  
/*MOTOR paramters --------------------*/

//电机种类
// MG_4005 = 瓴控 MG4005-i10（10:1 行星减速，CAN 0x140+ID 单电机命令族）
// 若换回大疆 M2006，需同时恢复文件末尾注释中的 M2006 参数
#define TRIGGER_MOTOR_TYPE ((MotorType_e)MG_4005)
#define FRIC_MOTOR_TYPE ((MotorType_e)DJI_M3508)

//拨弹盘电机内部减速比(瓴控 MG4005-i10 为 10:1，电机轴:输出轴)
#define TRIGGER_MOTOR_REDUCTION_RATIO (10.0f)

//拨弹盘电机安装方向(1/-1，取使拨弹盘正转方向对应角度增加)
#define TRIGGER_MOTOR_DIRECTION (1)

//电机ID
#define TRIGGER_MOTOR_ID 2
#define FRIC_MOTOR_R_ID 3
#define FRIC_MOTOR_L_ID 4

//电机can口
#define TRIGGER_MOTOR_CAN 2
#define FRIC_MOTOR_R_CAN 1
#define FRIC_MOTOR_L_CAN 1

//电机std_id(已废弃：发射机构 DJI 电机控制帧现由电机 id 自动决定 0x200/0x1FF)
#define STD_ID 0x200

//单环拨弹速度(rad/s，电机轴；MG4005-i10 电机侧最高约 335rad/s)
#define TRIGGER_SPEED               (30.0f)
//摩擦轮速度
#define FRIC_R_SPEED                  (-500.0f) //-666
#define FRIC_L_SPEED                  (500.0f) //666
#define FRIC_SPEED_LIMIT            (450.0f) //600

//电机反馈码盘值范围
#define HALF_ECD_RANGE              4096
#define ECD_RANGE                   8191

//电机rpm 变化成 旋转速度的比例
#define MOTOR_RPM_TO_SPEED          0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE          0.000021305288720633905968306772076277f
#define FULL_COUNT                  18

/*BLOCK&REVERSE parameters------------*/

//初版   看门狗防堵转(速度单位: rad/s，电机轴)
#define BLOCK_TRIGGER_SPEED         20.0f
#define BLOCK_TIME                  1000
#define REVERSE_TIME                1250
#define REVERSE_SPEED               (-100.0f)  

/*MIT parameters ---------------------*/

#define TRIGGER_SPEED_MIT_KD (0.0f)  //  (none)

/*PID parameters ---------------------*/
// 注意: 以下拨弹轮 PID 按当前 TRIGGER_MOTOR_TYPE = MG_4005 整定
// (速度环输出为转矩电流 A，角度环输出为电机轴转速 rad/s)，需实车继续整定。
// 若切回 DJI_M2006，恢复其原始参数:
//   TRIGGER_SPEED = 350, BLOCK_TRIGGER_SPEED = 5, REVERSE_SPEED = -20
//   SPEED_PID: KP=100  KI=0.5 KD=0.1 MAX_OUT=10000 MAX_IOUT=1000
//   ANGEL_PID: KP=20   KI=0.5 KD=0.0 MAX_OUT=10000 MAX_IOUT=1000

//拨弹轮电机PID速度环：输入电机轴转速(rad/s)，输出转矩电流(A)
#define TRIGGER_SPEED_PID_KP (0.35f)
#define TRIGGER_SPEED_PID_KI (0.0007f)
#define TRIGGER_SPEED_PID_KD (0.0003f)

#define TRIGGER_SPEED_PID_MAX_OUT (15.0f)   // (A)软件限流，MG4005-i10 满量程 ±33A
#define TRIGGER_SPEED_PID_MAX_IOUT (1.0f)  // (A)

// 单发模式 拨弹轮电机PID角度环：输入电机轴角度误差(rad)，输出电机轴转速期望(rad/s)
#define TRIGGER_ANGEL_PID_KP (20.0f)
#define TRIGGER_ANGEL_PID_KI (0.5f)
#define TRIGGER_ANGEL_PID_KD (0.0f)

#define TRIGGER_ANGEL_PID_MAX_OUT (350.0f)  // (rad/s)电机轴转速上限
#define TRIGGER_ANGEL_PID_MAX_IOUT (50.0f)  // (rad/s)

//摩擦轮电机PID
#define FRIC_SPEED_PID_KP (200.0f)
#define FIRC_SPEED_PID_KI (1.0f)
#define FRIC_SPEED_PID_KD (1.0f)

#define FRIC_PID_MAX_OUT (16000.0f)
#define FRIC_PID_MAX_IOUT (1000.0f)

#define SHOOT_HEAT_REMAIN_VALUE     80//89

// 1 = 台架打弹调试：裁判系统未接（heat_limit == 0）时给一个假的热量上限，让拨弹能跑。
// 只影响射击的热量门，不动裁判数据；比赛必须为 0（为 1 时编译会打 #warning 提醒）。
#ifndef SHOOT_DEBUG_IGNORE_HEAT
#define SHOOT_DEBUG_IGNORE_HEAT 1
#endif

/* ===== 2026-11-24：自瞄自动发射（2026-11-25 改为运行时三档）=====
 * 1 = 开启：云台在 AUTO_AIM（右拨杆上档）且视觉检测到目标时自动发射。
 *     打弹方式由【左拨杆三档】实时选择：上=连续打弹、中=单发打弹、下=不打弹（摩擦轮立即断电）。
 *     右拨杆下档/DBUS 断/热量/摩擦轮到速/堵转等保护仍然生效。
 * 0 = 关闭：射击完全按左拨杆三档的手动逻辑执行。 */
#ifndef SHOOT_VISION_AUTO_FIRE
#define SHOOT_VISION_AUTO_FIRE 1
#endif
/* 2026-11-25：原 SHOOT_VISION_AUTO_FIRE_BURST（编译期二选一）已删除，
 * 连发 / 单发 / 不打弹 改由左拨杆三档在运行时切换（见 ShootSetMode 的自瞄分支）。 */

/* 自瞄「单发打弹」两发之间的间隔(ms)：
 * LAOD_BULLET 在角度环到位后会立刻重设下一发（实测约 20 发/秒），不设间隔就和连发没区别；
 * 300 ms ≈ 3.3 发/秒。嫌慢调小，嫌快调大。 */
#ifndef SHOOT_VISION_SINGLE_INTERVAL_MS
#define SHOOT_VISION_SINGLE_INTERVAL_MS 300
#endif

/* ===== 2026-11-25：键鼠单发按键 =====
 * 仅左拨杆中档（键鼠等待档）生效：按一下打一发，长按不会连发。
 * 流程：按下沿 → 摩擦轮按发起转（不常转） → 到速后角度环走一发 36° → 摩擦轮随即停 → 冷却。
 * 左拨杆下档（无力/停放）与右拨杆下档（安全档）都不允许单发。 */
#ifndef SHOOT_SINGLE_KEY
#define SHOOT_SINGLE_KEY          KEY_PRESSED_OFFSET_B  // 单发键：B
#endif
#define SHOOT_SINGLE_COOLDOWN_MS  200    // 一发走完后的冷却(ms)
#define SHOOT_SINGLE_TIMEOUT_MS   2000   // 单发执行超时(ms)：等摩擦轮起转/被热量拦住时防卡死

// clang-format on
#endif /* INCLUDED_ROBOT_PARAM_H */
/*------------------------------ End of File ------------------------------*/
