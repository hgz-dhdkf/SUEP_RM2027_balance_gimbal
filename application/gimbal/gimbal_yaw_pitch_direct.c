/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       gimbal_yaw_pitch.c/h
  * @brief      yaw_pitch云台控制器。
  * @note       包括初始化，目标量更新、状态量更新、控制量计算与直接控制量的发送
  * @history
  *  Version    Date            Author          Modification
  *   V1.1.0    2024-11-3     Harry_Wong        1. 完成云台所有基本控制
  *   V1.1.1    2024-11-11    Harry_Wong        1.为云台随动添加了yaw轴偏转角度的API
  *   V1.1.2    2024-11-25    Harry_Wong        1.云台模式设置逻辑重构，准备函数给底盘表明是否处于初始化模式
  *   V1.1.3    2024-12-16    Harry_Wong        1.云台的imu获取方式被更改为函数传递，防止Subcribe（）函数停用造成影响 
                                                2.云台在遥控器断联情况下直接发送0电流，防止赛场上出现意外情况影响稳定性
  *   V1.2.0    2025-2-25     Harry_Wong        1.向上位机发送数据进行了优化，采用了电机角度差值控制：（电机实际角度 - 电机中值角度）* 电机旋转方向 （距离中间的偏移角度）
                                                2.添加了Gimbal_direct_ecd_to_imu（）函数 接受上位机返回的目标角度，并且跟发送角度做差得到角度期望偏移值并映射成为云台imu的期望角度值
                                                3. Reference（） AUTO_AIM 模式下的reference计算方法进行了更改：将返回值进行Gimbal_direct_ecd_to_imu（）运算得到结果作为云台的目标角度
                                                4. 删除了 imu_base 变量 ，现在云台已经不需要在第一次校准的时候记录imu初始值了
                                                5.Console() INIT 模式下的PID计算优化：所有云台的旋转计算参考值已经更改为imu相关数据，尽可能的减轻调教负担
  @verbatim
  ==============================================================================
  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
**/

#include "gimbal_yaw_pitch_direct.h"
#include "sp_vision.h"
/* 2026-11-25：云台需要知道“左拨杆=射击档位”的通道号（下档时禁止键鼠跟随）。
 * 只为 SHOOT_MODE_CHANNEL 这一个宏，不调用射击模块的任何函数。 */
#include "shoot.h"
#ifndef SHOOT_MODE_CHANNEL
#define SHOOT_MODE_CHANNEL 1
#endif
#if (GIMBAL_TYPE == GIMBAL_YAW_PITCH_DIRECT)
Gimbal_s gimbal_direct;

/* ===== 鼠标云台映射的运行时参数与调试镜像（2026-11-24） =====
 * 灵敏度做成 RAM 变量：台架上用 Keil Watch 直接改（不必 Rebuild/重新下载），
 * 试到合适再写回参数头的 MOUSE_SENSITIVITY。<=1 视为关闭鼠标映射。
 * gimbal_debug_mouse_dx/dy = 最近一个控制周期消费掉的原始增量，用来反推合适的灵敏度。 */
volatile fp32    gimbal_mouse_sensitivity = MOUSE_SENSITIVITY;
volatile int32_t gimbal_debug_mouse_dx = 0;
volatile int32_t gimbal_debug_mouse_dy = 0;
volatile fp32    gimbal_debug_mouse_emit_yaw = 0.0f;   /* 摊平后每周期实际加到 reference 的 yaw 量 */
volatile fp32    gimbal_debug_mouse_emit_pitch = 0.0f; /* 同上，pitch */

#if GIMBAL_MOUSE_ENABLE
/* ===== 鼠标位移「摊平」缓冲（方案 A1，2026-11-25）=====
 * 一阶低通在 71Hz（DBUS 14ms 一帧）处没有零点，只能把台阶压到 ~22%，
 * 所以“还是顿”。这里改成 MOUSE_SPREAD_N 点滑动平均（boxcar）：
 *   - 零点正好在 71.4·k Hz，台阶基频被真正消掉；
 *   - 等价于“把这一帧的整批位移均分成 N 份，逐周期放出”，位置环看到恒定速度；
 *   - 稳态总位移不丢（Σ输出 = Σ输入），群延迟约 N/2 = 7ms。 */
static fp32    gimbal_mouse_yaw_buf[MOUSE_SPREAD_N];
static fp32    gimbal_mouse_pitch_buf[MOUSE_SPREAD_N];
static fp32    gimbal_mouse_yaw_acc = 0.0f;   /* 窗口内 yaw 步长之和 */
static fp32    gimbal_mouse_pitch_acc = 0.0f; /* 窗口内 pitch 步长之和 */
static uint8_t gimbal_mouse_buf_idx = 0;      /* 环形缓冲写指针 */

/* 清空摊平缓冲（离开 IMU 档 / 灵敏度被关掉时调用，避免切档后补放旧位移） */
static void GimbalMouseBufferReset(void)
{
  gimbal_mouse_yaw_acc = 0.0f;
  gimbal_mouse_pitch_acc = 0.0f;
  for (uint8_t i = 0; i < MOUSE_SPREAD_N; i++)
  {
    gimbal_mouse_yaw_buf[i] = 0.0f;
    gimbal_mouse_pitch_buf[i] = 0.0f;
  }
  gimbal_mouse_buf_idx = 0;
}
#endif

/* 2026-11-20：原全局 `PID_t gimbal_direct_pid;` 已删除，PID 实例统一改用结构体成员
 * `gimbal_direct.pid`（Gimbal_s.pid）。这样调试器展开 `gimbal_direct.pid` 看到的就是
 * 真正在跑的 PID，不会再出现一个全 0 的副本；PID 逻辑、参数、调用顺序均未改变。 */


/*--------------------------------Internal functions---------------------------------------*/
/**以下函数均不会被外部调用，请注意！**/

/*----------------angle_solution--------------------*/

/**
 * @brief          解算imu和电机角度的差值（用于更新云台的限位范围）,确认新的电机中值对应的imu值
 * @param[in]      none
 * @retval         none
 */

void Angle_solution(void)
{
  float motor_feedback=gimbal_direct.pitch.fdb.pos,imu_feedback=gimbal_direct.feedback_pos.pitch,motor_mid=GIMBAL_DIRECT_PITCH_MID,imu_mid=0.0;
  float motor_delta=GIMBAL_DIRECT_PITCH_DIRECTION*(motor_feedback-motor_mid),imu_delta=imu_feedback-imu_mid;
  gimbal_direct.angle_zero_for_imu=imu_delta-motor_delta;
}

/*----------------Gimbal_direct_init_judge--------------------*/
/**
 * @brief          判断是否需要继续初始化云台校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */

bool Gimbal_direct_init_judge (void)
{
  if ( ((gimbal_direct.reference.yaw-gimbal_direct.yaw.fdb.pos<0.003f && (-0.003f)<gimbal_direct.reference.yaw-gimbal_direct.yaw.fdb.pos) && (gimbal_direct.reference.pitch-gimbal_direct.pitch.fdb.pos<0.003f && (-0.003f)<gimbal_direct.reference.pitch-gimbal_direct.pitch.fdb.pos) ) || gimbal_direct.init_timer>=GIMBAL_INIT_TIME )
  {
    return true;
  }
  else
  {
    return false;
  }
}


/*----------------Gimbal_direct_ecd_to_imu--------------------*/
/**
 * @brief          ecd角度值转换成imu角度值
 * @param[in]      axis 用于知道读取哪一个轴的角度转换
 * @param[in]      value 用于准换的值
 * @retval         float imu映射角度值
 */

 float Gimbal_direct_ecd_to_imu(uint8_t axis,float value)
 {
  if (axis == AX_PITCH)
  {
    return value - CmdGimbalJointState(AX_PITCH) + gimbal_direct.feedback_pos.pitch;
  }

  else if (axis == AX_YAW)
  {
    return value - CmdGimbalJointState(AX_YAW) + gimbal_direct.feedback_pos.yaw;
  }

  else 
  {
    return 0.0f;
  }
 }


/*-------------------------The end of internal functions--------------------------------------*/

/* ---------------- GetGimbalDeltaYawMid -------------------- */

/**
 * @brief          (rad) 获取yaw轴和中值的差值
 * @param[in]      none
 * @retval         float
 */
inline float GetGimbalDeltaYawMid(void)
{
  return loop_fp32_constrain(
      gimbal_direct.yaw.direction * (gimbal_direct.yaw.fdb.pos - GIMBAL_DIRECT_YAW_MID),
      -M_PI, M_PI);
}

/* ---------------- GetGimbalInitJudgeReturn -------------------- */

/**
 * @brief          对外宣称自己是否继续校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */
inline bool GetGimbalInitJudgeReturn(void)
{
  return gimbal_direct.init_continue;
}

/* --------------------- CmdGimbalJointState ------------------- */

/**
 * @brief          返回云台的imu基准值
 * @param[in]      uint8_t 轴id
 * @retval         云台的基准值返回 （float)
 */
inline float CmdGimbalJointState(uint8_t axis)
{
  if ( axis == AX_PITCH )
  {
    return loop_fp32_constrain(gimbal_direct.pitch.direction * (gimbal_direct.pitch.fdb.pos - GIMBAL_DIRECT_PITCH_MID),-M_PI,M_PI);
  }
  else if ( axis == AX_YAW )
  {
    return loop_fp32_constrain(gimbal_direct.yaw.direction * (gimbal_direct.yaw.fdb.pos - GIMBAL_DIRECT_YAW_MID),-M_PI,M_PI); 
  }
  else 
  {
    return 0.0;
  }
}


/*-------------------- Init --------------------*/

/**
 * @brief          初始化
 * @param[in]      none
 * @retval         none
 */
void GimbalInit(void) 
{
  //step1 获取所有所需变量指针
   gimbal_direct.rc = get_remote_control_point(); 
   //step2 置零所有值
   gimbal_direct.reference.pitch=0;
   gimbal_direct.reference.yaw=0;

   gimbal_direct.feedback_pos.pitch=0;
   gimbal_direct.feedback_pos.yaw=0;

   gimbal_direct.feedback_vel.pitch=0;
   gimbal_direct.feedback_vel.yaw=0;

   gimbal_direct.upper_limit.pitch=GIMBAL_UPPER_LIMIT_PITCH;

   gimbal_direct.lower_limit.pitch=GIMBAL_LOWER_LIMIT_PITCH;

   gimbal_direct.upper_limit.yaw=GIMBAL_UPPER_LIMIT_YAW;

   gimbal_direct.lower_limit.yaw=GIMBAL_LOWER_LIMIT_YAW;
   //step3 PID数据清零，设置PID参数
   // 2026-11-20：PID 实例统一用 gimbal_direct.pid（原 gimbal_direct_pid 全局已删除，调试器看 gimbal_direct.pid 即可）
   const static fp32 gimbal_yaw_angle[3]={KP_GIMBAL_YAW_ANGLE,KI_GIMBAL_YAW_ANGLE,KD_GIMBAL_YAW_ANGLE};
   const static fp32 gimbal_yaw_velocity[3]={KP_GIMBAL_YAW_VELOCITY,KI_GIMBAL_YAW_VELOCITY,KD_GIMBAL_YAW_VELOCITY};
   
	 const static fp32 gimbal_pitch_angle[3]={KP_GIMBAL_PITCH_ANGLE,KI_GIMBAL_PITCH_ANGLE,KD_GIMBAL_PITCH_ANGLE};
   const static fp32 gimbal_pitch_velocity[3]={KP_GIMBAL_PITCH_VELOCITY,KI_GIMBAL_PITCH_VELOCITY,KD_GIMBAL_PITCH_VELOCITY};

   PID_init(&gimbal_direct.pid.yaw_angle,PID_POSITION,gimbal_yaw_angle,MAX_OUT_GIMBAL_YAW_ANGLE,MAX_IOUT_GIMBAL_YAW_ANGLE);
   PID_init(&gimbal_direct.pid.yaw_velocity,PID_POSITION,gimbal_yaw_velocity,MAX_OUT_GIMBAL_YAW_VELOCITY,MAX_IOUT_GIMBAL_YAW_VELOCITY);

   PID_init(&gimbal_direct.pid.pitch_angle,PID_POSITION,gimbal_pitch_angle,MAX_OUT_GIMBAL_PITCH_ANGLE,MAX_IOUT_GIMBAL_PITCH_ANGLE);
   PID_init(&gimbal_direct.pid.pitch_velocity,PID_POSITION,gimbal_pitch_velocity,MAX_OUT_GIMBAL_PITCH_VELOCITY,MAX_IOUT_GIMBAL_PITCH_VELOCITY);

   //step4 初始化电机
   MotorInit(&gimbal_direct.yaw,GIMBAL_DIRECT_YAW_ID,GIMBAL_DIRECT_YAW_CAN,GIMBAL_DIRECT_YAW_MOTOR_TYPE,GIMBAL_DIRECT_YAW_DIRECTION,GIMBAL_DIRECT_YAW_REDUCTION_RATIO,GIMBAL_DIRECT_YAW_MODE);
   MotorInit(&gimbal_direct.pitch,GIMBAL_DIRECT_PITCH_ID,GIMBAL_DIRECT_PITCH_CAN,GIMBAL_DIRECT_PITCH_MOTOR_TYPE,GIMBAL_DIRECT_PITCH_DIRECTION,GIMBAL_DIRECT_PITCH_REDUCTION_RATIO,GIMBAL_DIRECT_PITCH_MODE);

   //step5 初始化云台初始化校准相关变量
   gimbal_direct.init_start_time=0;
   gimbal_direct.init_timer=0;
   gimbal_direct.init_continue=false;

   //step6 模式设置初始化
   gimbal_direct.mode=GIMBAL_ZERO_FORCE;
   gimbal_direct.last_mode = GIMBAL_ZERO_FORCE;
   gimbal_direct.mode_before_rc_err = GIMBAL_ZERO_FORCE;
}
/*-------------------- Set mode --------------------*/

/**
 * @brief          设置模式
 * @param[in]      none
 * @retval         none
 */
void GimbalSetMode(void)
{
  if ( toe_is_error(DBUS_TOE) )
  {
    gimbal_direct.mode=GIMBAL_DBUS_ERR;
  }

  else if (gimbal_direct.last_mode == GIMBAL_DBUS_ERR)
  {
    gimbal_direct.mode = gimbal_direct.mode_before_rc_err;
  }

  //下档无力
  else if ((switch_is_down(gimbal_direct.rc->rc.s[0]))) //安全档优先级最高
  {
    gimbal_direct.mode=GIMBAL_ZERO_FORCE;
    gimbal_direct.init_continue=false;
  }
  //初始校准模式
  else if (gimbal_direct.mode==GIMBAL_ZERO_FORCE || gimbal_direct.mode==GIMBAL_INIT)  
  {

    gimbal_direct.mode=GIMBAL_INIT;
 
    gimbal_direct.init_continue=Gimbal_direct_init_judge();
    if (gimbal_direct.init_continue==true)//判断是否需要跳出循环
    {
      gimbal_direct.mode=GIMBAL_GAP;
    }
  }
  //上，中档陀螺仪控制
  else if (switch_is_mid(gimbal_direct.rc->rc.s[0]))
  {
    gimbal_direct.mode=GIMBAL_IMU;
  }

  else if (switch_is_up(gimbal_direct.rc->rc.s[0]))
  {
    gimbal_direct.mode=GIMBAL_AUTO_AIM;
  }
}
/*-------------------- Observe --------------------*/
 
/**
 * @brief          更新状态量
 * @param[in]      none
 * @retval         none
 */
void GimbalObserver(void) 
{
  //电机相关数据更新
  GetMotorMeasure(&gimbal_direct.yaw);
  GetMotorMeasure(&gimbal_direct.pitch);

  //IMU相关数据更新
  gimbal_direct.feedback_pos.pitch=-GetImuAngle(AX_ROLL);
  gimbal_direct.feedback_pos.yaw=GetImuAngle(AX_YAW);

  gimbal_direct.feedback_vel.pitch=-GetImuVelocity(AX_ROLL);
  gimbal_direct.feedback_vel.yaw=GetImuVelocity(AX_YAW);

  Angle_solution();


  if (gimbal_direct.mode == GIMBAL_INIT) //初始化校准模式时钟更新
  {
    if (gimbal_direct.last_mode != GIMBAL_INIT)
    {
      gimbal_direct.init_start_time=xTaskGetTickCount();
    }

    gimbal_direct.init_timer=xTaskGetTickCount()-gimbal_direct.init_start_time;
  }
  else
  {
      gimbal_direct.init_timer=0;
  }

  if (gimbal_direct.mode == GIMBAL_DBUS_ERR && gimbal_direct.last_mode != GIMBAL_DBUS_ERR )
  {
    gimbal_direct.mode_before_rc_err=gimbal_direct.last_mode;
  }

  gimbal_direct.last_mode=gimbal_direct.mode; //上一运行模式更新


}

/*-------------------- Yaw joint limit --------------------*/

/**
 * @brief          限制yaw期望值，使yaw关节相对底盘的偏角不超出±GIMBAL_*_LIMIT_YAW
 * @param[in]      none
 * @retval         none
 * @note           仅GIMBAL_IMU手动模式调用，自瞄模式不限制。
 *                 reference.yaw是世界系角度，这里用“当前关节角 + 待转角度”预测转到位
 *                 后的关节角，只在超出限位时把期望拉回边界；未超限时不动期望值，
 *                 避免底盘跟随旋转时把云台期望一起拖走。
 */
void GimbalYawJointLimit(void)
{
  fp32 joint_now=CmdGimbalJointState(AX_YAW);
  fp32 delta=loop_fp32_constrain(gimbal_direct.reference.yaw-gimbal_direct.feedback_pos.yaw,-M_PI,M_PI);
  fp32 delta_upper=gimbal_direct.upper_limit.yaw-joint_now;
  fp32 delta_lower=gimbal_direct.lower_limit.yaw-joint_now;

  if (delta>delta_upper)
  {
    delta=delta_upper;
  }
  else if (delta<delta_lower)
  {
    delta=delta_lower;
  }
  else
  {
    return;
  }

  gimbal_direct.reference.yaw=loop_fp32_constrain(gimbal_direct.feedback_pos.yaw+delta,-M_PI,M_PI);
}

/*-------------------- Reference --------------------*/

/**
 * @brief          更新目标量
 * @param[in]      none
 * @retval         none
 */
void GimbalReference(void) 
{
  if (gimbal_direct.mode == GIMBAL_INIT)
  {
    gimbal_direct.reference.pitch=  loop_fp32_constrain(gimbal_direct.pitch.direction * (GIMBAL_DIRECT_PITCH_MID - gimbal_direct.pitch.fdb.pos) + gimbal_direct.feedback_pos.pitch , -M_PI , M_PI);
    gimbal_direct.reference.yaw=    loop_fp32_constrain(gimbal_direct.yaw.direction   * (GIMBAL_DIRECT_YAW_MID   - gimbal_direct.yaw.fdb.pos  ) + gimbal_direct.feedback_pos.yaw   , -M_PI , M_PI); 
  }

  else if (gimbal_direct.mode == GIMBAL_GAP)
  {
    gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
    gimbal_direct.reference.yaw=gimbal_direct.feedback_pos.yaw;
  }

  else if (gimbal_direct.mode==GIMBAL_IMU)
  {
    if (gimbal_direct.last_mode != GIMBAL_IMU)
    {
      gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
      gimbal_direct.reference.yaw=gimbal_direct.feedback_pos.yaw;

      /* 刚切进 IMU 档：丢掉在其它档位期间累加的鼠标位移，避免切档瞬间
       * 一次性补偿一大坨（例如自瞄档全程推着鼠标，切回来会“甩一下”）。 */
      int32_t stale_dx = 0;
      int32_t stale_dy = 0;
      GetDt7MouseDelta(&stale_dx, &stale_dy);
    }

    else 
    {
      // warning :不建议键鼠跟遥控器同时使用！
      /* ===== 键鼠云台映射（2026-11-24 修复） =====
       * “鼠标动一下就乱晃”的两个原因，逐条对上：
       *  1) 重复累加（主因）：官方手册写明接收机每隔 14ms 发一帧 DBUS，而控制环 1ms，
       *     直接读 rc_ctrl.mouse.x/y 会让同一份位移被重复用十几次。
       *     现由 GetDt7MouseDelta() 在中断里累加、这里每周期一次取走清零 → 每份位移只作用一次，
       *     且与帧率无关（无论 14ms 还是更快的帧率都正确）。
       *  2) 量级错：原 `mouse / MOUSE_SENSITIVITY` 配 SENSITIVITY = 0.5 → 等于放大 2 倍。
       *     现在按“除灵敏度”使用（见 robot_param_balanced_infantry_gimbal.h）。
       * 另加单周期死区（挡空载抖动）与步长限幅（挡 ±32767 级异常帧）。
       * 灵敏度可在 Keil Watch 里直接改 gimbal_mouse_sensitivity 现场标定，原始增量看
       * gimbal_debug_mouse_dx/dy；定好后写回参数头的 MOUSE_SENSITIVITY。
       * 方向：右移鼠标应右转、上移应抬头；实测反了只改 MOUSE_YAW_SIGN / MOUSE_PITCH_SIGN。
       * 开关：GIMBAL_MOUSE_ENABLE（默认 0）。关闭时下面 #if 段整段不编译，
       *       reference 不受鼠标影响，与“没有鼠标映射”完全一致；但增量仍会被取走丢弃，
       *       所以 gimbal_debug_mouse_dx/dy 照常可看，可先上板量量真实量级。 */
      int32_t mouse_dx = 0;
      int32_t mouse_dy = 0;
      GetDt7MouseDelta(&mouse_dx, &mouse_dy);

      /* 调试镜像：最近一个控制周期消费掉的原始增量（Keil Watch 用，开关关闭时也可看） */
      gimbal_debug_mouse_dx = mouse_dx;
      gimbal_debug_mouse_dy = mouse_dy;

#if GIMBAL_MOUSE_ENABLE
      /* 2026-11-25：左拨杆（射击档位）下档 = 停放/安全档 → 云台不跟鼠标。
       * 摇杆不受影响（在下面单独解析）。这里把灵敏度按 0 处理，会走下面的
       * “清空摊平缓冲”分支，所以切回中档时不会补放旧位移。 */
      fp32 mouse_sens = 0.0f;
      if (!switch_is_down(gimbal_direct.rc->rc.s[SHOOT_MODE_CHANNEL]))
      {
        /* 防 0/防负：灵敏度被误改时不做除法，直接当鼠标映射关闭 */
        mouse_sens = (gimbal_mouse_sensitivity > 1.0f) ? gimbal_mouse_sensitivity : 0.0f;
      }

      fp32 mouse_yaw_step = 0.0f;
      fp32 mouse_pitch_step = 0.0f;
      fp32 mouse_emit_yaw = 0.0f;
      fp32 mouse_emit_pitch = 0.0f;

      if (mouse_sens > 0.0f)
      {
        if (mouse_dx > MOUSE_DEADLINE || mouse_dx < -MOUSE_DEADLINE)
        {
          mouse_yaw_step = MOUSE_YAW_SIGN * (fp32)mouse_dx / mouse_sens;
        }
        if (mouse_dy > MOUSE_DEADLINE || mouse_dy < -MOUSE_DEADLINE)
        {
          mouse_pitch_step = MOUSE_PITCH_SIGN * (fp32)mouse_dy / mouse_sens;
        }

        mouse_yaw_step = fp32_constrain(mouse_yaw_step, -MOUSE_MAX_STEP, MOUSE_MAX_STEP);
        mouse_pitch_step = fp32_constrain(mouse_pitch_step, -MOUSE_MAX_STEP, MOUSE_MAX_STEP);

        /* ===== 位移摊平（方案 A1，2026-11-25）=====
         * 每个控制周期：移出最老一份 → 放入本周期输入 → 按 N 平均后输出。
         * 单帧那整批位移会被均摊到 MOUSE_SPREAD_N 个周期，71Hz 台阶被消掉；
         * 无输入时窗口排空后输出自动回 0，无需额外清零。
         * 数学：稳态总位移不丢（Σ输出 = Σ输入），群延迟 ≈ N/2 = 7ms。
         * 与一阶低通的差别：boxcar 在 71.4·k Hz 有零点，低通只有衰减（~22%），
         * 这就是 MOUSE_STEP_ALPHA 那个方案“没用”的原因。 */
        gimbal_mouse_yaw_acc -= gimbal_mouse_yaw_buf[gimbal_mouse_buf_idx];
        gimbal_mouse_pitch_acc -= gimbal_mouse_pitch_buf[gimbal_mouse_buf_idx];

        gimbal_mouse_yaw_buf[gimbal_mouse_buf_idx] = mouse_yaw_step;
        gimbal_mouse_pitch_buf[gimbal_mouse_buf_idx] = mouse_pitch_step;

        gimbal_mouse_yaw_acc += mouse_yaw_step;
        gimbal_mouse_pitch_acc += mouse_pitch_step;

        gimbal_mouse_buf_idx = (uint8_t)((gimbal_mouse_buf_idx + 1u) % MOUSE_SPREAD_N);

        mouse_emit_yaw = gimbal_mouse_yaw_acc / (fp32)MOUSE_SPREAD_N;
        mouse_emit_pitch = gimbal_mouse_pitch_acc / (fp32)MOUSE_SPREAD_N;
      }
      else
      {
        /* 灵敏度被改成 <=1（等效关闭映射）：清空摊平缓冲 */
        GimbalMouseBufferReset();
      }

      /* 调试镜像：摊平后每周期实际加到 reference 的量（正常应是连续小斜坡，不是方波） */
      gimbal_debug_mouse_emit_yaw = mouse_emit_yaw;
      gimbal_debug_mouse_emit_pitch = mouse_emit_pitch;

      gimbal_direct.reference.pitch = fp32_constrain(
          gimbal_direct.reference.pitch + mouse_emit_pitch,
          GIMBAL_LOWER_LIMIT_PITCH + gimbal_direct.angle_zero_for_imu,
          GIMBAL_UPPER_LIMIT_PITCH + gimbal_direct.angle_zero_for_imu);
      gimbal_direct.reference.yaw = loop_fp32_constrain(
          gimbal_direct.reference.yaw + mouse_emit_yaw, -M_PI, M_PI);
#else
      /* 开关关闭：只把增量丢掉（上面已取走并写进调试镜像），不碰 reference。
       * 这样累加器不会长期不消费而溢出，打开开关时也不会补上一大坨旧位移。 */
      (void)mouse_dx;
      (void)mouse_dy;
#endif
      //读取摇杆的数据
      gimbal_direct.reference.pitch= fp32_constrain(gimbal_direct.reference.pitch-fp32_deadline(gimbal_direct.rc->rc.ch[3], REMOTE_CONTROLLER_MIN_DEADLINE,REMOTE_CONTROLLER_MAX_DEADLINE)/REMOTE_CONTROLLER_SENSITIVITY,GIMBAL_LOWER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu,GIMBAL_UPPER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu);
      gimbal_direct.reference.yaw = loop_fp32_constrain(gimbal_direct.reference.yaw-fp32_deadline(gimbal_direct.rc->rc.ch[2], REMOTE_CONTROLLER_MIN_DEADLINE,REMOTE_CONTROLLER_MAX_DEADLINE)/REMOTE_CONTROLLER_SENSITIVITY,-M_PI,M_PI);
    }

    //手动IMU模式下限制yaw相对底盘的活动范围，自瞄模式不限制
    //GimbalYawJointLimit();
  }

  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
#if VISION_AIM_DEBUG
    /* 自瞄调试：只收 29 B 不动云台，保持最后 reference（世界角）。
     * 上档进 AUTO_AIM 时，reference 来自 IMU/GAP；PID 继续保持。 */
#else
    SpVisionCommand_t cmd;
    if (SpVisionGetCommand(&cmd) && SpVisionOnline() && cmd.mode >= 1 && cmd.mode <= 2)
    {
      /* ===== yaw 视觉参考值调理（2026-11-19，与 pitch 同结构） =====
       * 只作用于 AUTO_AIM 的 yaw 参考值，不滤反馈；一阶低通 + 每周期限速。
       * yaw 是 ±π 环绕角，误差必须先做 loop_fp32_constrain(..., -π, π) 再滤波，
       * 否则目标跨 ±π 时会出现 2π 跳变。刚进 AUTO_AIM 时从当前 reference 起步。 */
      fp32 yaw_target = loop_fp32_constrain(
          VISION_CMD_YAW_SIGN * (cmd.yaw - VISION_YAW_OFFSET), -M_PI, M_PI);

      static fp32 yaw_ref_filtered = 0.0f;
      static bool yaw_ref_filter_init = false;
      if (!yaw_ref_filter_init || gimbal_direct.last_mode != GIMBAL_AUTO_AIM)
      {
        yaw_ref_filtered = gimbal_direct.reference.yaw;
        yaw_ref_filter_init = true;
      }

      fp32 yaw_delta = loop_fp32_constrain(yaw_target - yaw_ref_filtered, -M_PI, M_PI);
      yaw_ref_filtered += fp32_constrain(
          VISION_YAW_REF_ALPHA * yaw_delta,
          -VISION_YAW_REF_MAX_STEP,
          VISION_YAW_REF_MAX_STEP);
      gimbal_direct.reference.yaw = loop_fp32_constrain(yaw_ref_filtered, -M_PI, M_PI);

      /* ===== 方案 A：pitch 线性校准层（2026-11-19） =====
       * 原始 cmd.pitch 不动（协议/日志/视觉端保留），这里只做“视觉角 → 参考角”的线性标定：
       *   pitch_cal = VISION_PITCH_CAL_GAIN * (VISION_CMD_PITCH_SIGN * cmd.pitch)
       *             + VISION_PITCH_CAL_BIAS
       * K=1.0f / B=0.0f = 原行为；K>1 = 同样的视觉角转得更多（会放大视觉抖动）；
       * B>0 = 整体抬高。标定后的值仍会被下面 [z-0.40, z+2.00] 限位夹取，再进低通+限速。 */
      fp32 pitch_cal = VISION_PITCH_CAL_GAIN * (VISION_CMD_PITCH_SIGN * cmd.pitch) +
                       VISION_PITCH_CAL_BIAS;
      fp32 pitch_target = fp32_constrain(
          pitch_cal,
          GIMBAL_LOWER_LIMIT_PITCH + gimbal_direct.angle_zero_for_imu,
          GIMBAL_UPPER_LIMIT_PITCH + gimbal_direct.angle_zero_for_imu);

      /* 视觉参考值调理：一阶低通 + 每周期限速，把 100 Hz 台阶/丢包跳变磨成斜坡。
       * 只作用于参考值，反馈不滤波；刚进 AUTO_AIM 时从当前 reference 起步，避免跳变。 */
      static fp32 pitch_ref_filtered = 0.0f;
      static bool pitch_ref_filter_init = false;
      if (!pitch_ref_filter_init || gimbal_direct.last_mode != GIMBAL_AUTO_AIM)
      {
        pitch_ref_filtered = gimbal_direct.reference.pitch;
        pitch_ref_filter_init = true;
      }

      pitch_ref_filtered += fp32_constrain(
          VISION_REF_ALPHA * (pitch_target - pitch_ref_filtered),
          -VISION_REF_MAX_STEP,
          VISION_REF_MAX_STEP);

      gimbal_direct.reference.pitch = pitch_ref_filtered;
    }
    /* 无有效命令或超时：保持最后 reference，不回 IMU */
#endif
  }

#if GIMBAL_MOUSE_ENABLE
  /* 不在 IMU 档时清空摊平缓冲：避免切回 IMU 时还带着一段没放完的旧位移 */
  if (gimbal_direct.mode != GIMBAL_IMU)
  {
    GimbalMouseBufferReset();
  }
#endif
}

/*-------------------- Console --------------------*/

/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalConsole(void) 
{
  if (gimbal_direct.mode == GIMBAL_ZERO_FORCE || gimbal_direct.mode == GIMBAL_DBUS_ERR)
  {
    gimbal_direct.pitch.set.curr=0;
    gimbal_direct.yaw.set.curr=0;
  }
  else if (gimbal_direct.mode == GIMBAL_IMU || gimbal_direct.mode== GIMBAL_GAP || gimbal_direct.mode == GIMBAL_AUTO_AIM || GIMBAL_INIT)
  {
    // 2026-11-20：统一使用 gimbal_direct.pid（原 gimbal_direct_pid 已并入结构体成员，逻辑不变）
    gimbal_direct.pitch.set.vel=PID_calc(&gimbal_direct.pid.pitch_angle,gimbal_direct.feedback_pos.pitch,gimbal_direct.reference.pitch);
    gimbal_direct.pitch.set.curr=gimbal_direct.pitch.direction * PID_calc(&gimbal_direct.pid.pitch_velocity,gimbal_direct.feedback_vel.pitch,gimbal_direct.pitch.set.vel);

    fp32 delta_yaw=loop_fp32_constrain(gimbal_direct.reference.yaw-gimbal_direct.feedback_pos.yaw,-M_PI,M_PI);
    gimbal_direct.yaw.set.vel=PID_calc(&gimbal_direct.pid.yaw_angle,0,delta_yaw);
    gimbal_direct.yaw.set.curr=gimbal_direct.yaw.direction * PID_calc(&gimbal_direct.pid.yaw_velocity,gimbal_direct.feedback_vel.yaw,gimbal_direct.yaw.set.vel);
  }
}
  

/*-------------------- Cmd --------------------*/

/**
 * @brief          发送控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalSendCmd(void) 
{
    CanCmdDjiMotor(GIMBAL_DIRECT_PITCH_CAN,GIMBAL_STDID,0,gimbal_direct.pitch.set.curr,0,0);
    CanCmdDjiMotor(GIMBAL_DIRECT_YAW_CAN,GIMBAL_STDID,0,0,gimbal_direct.yaw.set.curr,0);
}

/**
 * @brief          Vision telemetry mode: 1 when in AUTO_AIM, else 0.
 */
uint8_t GetGimbalVisionMode(void)
{
    return (gimbal_direct.mode == GIMBAL_AUTO_AIM) ? 1u : 0u;
}

#endif  // GIMBAL_YAW_PITCH
