/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       shoot_fric.c/h
  * @brief      使用摩擦轮的发射机构控制器。
  * @note       包括初始化，目标量更新、状态量更新、控制量计算与直接控制量的发送
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Apr-1-2024      Penguin         1. done
  *  V1.0.1     Apr-16-2024     Penguin         1. 完成基本框架
  *  V1.1.0     2025-1-15       CJH             1. 实现基本功能
  *  V2.0.0     2025-3-3        CJH             1. 兼容了达妙4310拨弹盘和大疆2006拨弹盘
  *                                             2. 完善了单发功能，上位机火控功能
  *                                             3. 增加了热量限制
  *  V2.1.0     2026-10-26      -               1. 兼容瓴控 MG4005-i10 拨弹盘(0xA1 转矩电流闭环)
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
*/

#include "shoot_fric_trigger.h"
/* 2026-11-24：自瞄自动发射需要读取云台模式与视觉目标状态（只读，不改被调方）。 */
#include "gimbal.h"
#include "sp_vision.h"


#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)

#if SHOOT_DEBUG_IGNORE_HEAT
#warning "SHOOT_DEBUG_IGNORE_HEAT=1: 台架调试开启，无裁判数据时不限制热量，比赛前必须改回 0"
#endif

static Shoot_s SHOOT = {
  .mode = LOAD_STOP,
  .state = FRIC_NOT_READY,
  .fric_flag = 0,
  .move_flag = 0,
  .ecd_count = 0,
  .shoot_flag = 0,
  .heat = 0,
  .heat_limit = 0,
};


uint8_t fric_ui;
fp32 delta;

/*-------------------- Init --------------------*/

/**
 * @brief          初始化
 * @param[in]      none
 * @retval         none
 */
void ShootInit(void) 
{ 
    //获取遥控器指针
    SHOOT.rc = get_remote_control_point(); 

    //摩擦轮相关
    MotorInit(&SHOOT.fric_motor[0],FRIC_MOTOR_R_ID, FRIC_MOTOR_R_CAN, FRIC_MOTOR_TYPE, 1, 1.0f, 0);//初始化R摩擦轮电机结构体
    MotorInit(&SHOOT.fric_motor[1],FRIC_MOTOR_L_ID, FRIC_MOTOR_L_CAN, FRIC_MOTOR_TYPE, 1, 1.0f, 0);//初始化L摩擦轮电机结构体

    const fp32 pid_fric[3] = {FRIC_SPEED_PID_KP, FIRC_SPEED_PID_KI, FRIC_SPEED_PID_KD};//摩擦轮速度环

    PID_init(&SHOOT.fric_pid[0], PID_POSITION, pid_fric, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);
    PID_init(&SHOOT.fric_pid[1], PID_POSITION, pid_fric, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);//摩擦轮初始化pid

    //拨弹盘相关
    MotorInit(&SHOOT.trigger_motor,TRIGGER_MOTOR_ID, TRIGGER_MOTOR_CAN, TRIGGER_MOTOR_TYPE, TRIGGER_MOTOR_DIRECTION, 1.0f, 0);//初始化拨弹盘电机结构体
    if (TRIGGER_MOTOR_TYPE == DJI_M2006)
    {
        const fp32 pid_angel_trigger[3] = {TRIGGER_ANGEL_PID_KP, TRIGGER_ANGEL_PID_KI, TRIGGER_ANGEL_PID_KD};//拨弹盘角度环
        const fp32 pid_speed_trigger[3] = {TRIGGER_SPEED_PID_KP, TRIGGER_SPEED_PID_KI, TRIGGER_SPEED_PID_KD};//拨弹盘速度环

        PID_init(&SHOOT.trigger_angel_pid, PID_POSITION, pid_angel_trigger, TRIGGER_ANGEL_PID_MAX_OUT, TRIGGER_ANGEL_PID_MAX_IOUT);
        PID_init(&SHOOT.trigger_speed_pid, PID_POSITION, pid_speed_trigger, TRIGGER_SPEED_PID_MAX_OUT, TRIGGER_SPEED_PID_MAX_IOUT);  //拨弹盘初始化pid
    }
    else if (TRIGGER_MOTOR_TYPE == DM_4310)
    {
        const fp32 pid_angel_trigger[3] = {TRIGGER_ANGEL_PID_KP, TRIGGER_ANGEL_PID_KI, TRIGGER_ANGEL_PID_KD};//拨弹盘角度环

        PID_init(&SHOOT.trigger_angel_pid, PID_POSITION, pid_angel_trigger, TRIGGER_ANGEL_PID_MAX_OUT, TRIGGER_ANGEL_PID_MAX_IOUT); //拨弹盘初始化pid
    }
    else if (TRIGGER_MOTOR_TYPE == MG_4005)
    {
        const fp32 pid_angel_trigger[3] = {TRIGGER_ANGEL_PID_KP, TRIGGER_ANGEL_PID_KI, TRIGGER_ANGEL_PID_KD};//拨弹盘角度环(输出轴角度误差->电机转速期望)
        const fp32 pid_speed_trigger[3] = {TRIGGER_SPEED_PID_KP, TRIGGER_SPEED_PID_KI, TRIGGER_SPEED_PID_KD};//拨弹盘速度环(电机转速->转矩电流A)

        PID_init(&SHOOT.trigger_angel_pid, PID_POSITION, pid_angel_trigger, TRIGGER_ANGEL_PID_MAX_OUT, TRIGGER_ANGEL_PID_MAX_IOUT);
        PID_init(&SHOOT.trigger_speed_pid, PID_POSITION, pid_speed_trigger, TRIGGER_SPEED_PID_MAX_OUT, TRIGGER_SPEED_PID_MAX_IOUT);  //拨弹盘初始化pid
    }
 
}

/*-------------------- Set mode --------------------*/

/**
 * @brief          设置模式
 * @param[in]      none
 * @retval         none
 */
void ShootSetMode(void)
{
  /* 2026-11-24：离开键鼠中档时清掉 R 点按锁存，避免下次进中档自动又开始“只拨弹” */
  if (!switch_is_mid(SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL]))
  {
      SHOOT.r_toggle = 0;
      SHOOT.r_last   = 0;
      /* 2026-11-25：单发状态一并清掉（中档以外——含下档安全档——不允许单发） */
      SHOOT.single_req     = 0;
      SHOOT.single_busy    = 0;
      SHOOT.single_seen    = 0;
      SHOOT.single_last    = 0;
      SHOOT.single_cool    = 0;
      SHOOT.single_timeout = 0;
  }

#if SHOOT_VISION_AUTO_FIRE
  /* ===== 2026-11-25 修正：自瞄打弹模式（运行时三档，自瞄档下不回落到手动逻辑）=====
   * 台架反馈的两个问题：
   *  ① “中档是连发”——LAOD_BULLET 在角度环到位后会立刻重设下一发（约 20 发/秒），
   *     所以中档必须加“单发间隔”才像单发；
   *  ② “上档没检测到目标也打”——原实现只在有目标时进自瞄分支，没目标就回落到下面的
   *     手动三档（手动上档=连发）→ 盲打。现在改为：**只要云台在 AUTO_AIM（右拨杆上档），
   *     射击就只由左拨杆三档决定打弹方式，绝不回落到手动逻辑**；没目标一律不发射。
   * 三档含义（仅云台 AUTO_AIM 时）：
   *   上档 → 连续打弹：有目标 LOAD_BURSTFIRE；无目标只保持摩擦轮、不发射
   *   中档 → 单发打弹：有目标时一发 → 间隔 SHOOT_VISION_SINGLE_INTERVAL_MS → 再一发
   *   下档 → 不打弹：摩擦轮速度环给 0 主动刹停（LOAD_STOP），不是 0 电流滑行
   * 安全档（右拨杆下档）/DBUS 离线/热量/到速/堵转等保护仍在后面生效。 */
  if (GetGimbalVisionMode() == 1)
  {
      SpVisionCommand_t vision_cmd;
      uint8_t has_target =
          (SpVisionGetCommand(&vision_cmd) && SpVisionOnline() && vision_cmd.mode >= 1) ? 1u : 0u;

      if (switch_is_up(SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL]))
      {
          /* 连续打弹：无目标时不发射（原来回落手动连发 → 盲打，已修） */
          SHOOT.state       = FRIC_READY;
          SHOOT.mode        = has_target ? LOAD_BURSTFIRE : LOAD_STOP;
          SHOOT.vision_cool = 0;
          SHOOT.vision_seen = 0;
          SHOOT.move_flag   = 0;
      }
      else if (switch_is_mid(SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL]))
      {
          /* 单发打弹：一发 → 间隔 → 再一发；间隔期间拨弹轮抱位（LOAD_STOP） */
          SHOOT.state = FRIC_READY;

          if (!has_target)
          {
              SHOOT.mode        = LOAD_STOP;
              SHOOT.vision_cool = 0;
              SHOOT.vision_seen = 0;
              SHOOT.move_flag   = 0;
          }
          else if (SHOOT.vision_cool > 0)
          {
              SHOOT.vision_cool--;
              SHOOT.mode = LOAD_STOP;
          }
          else if (SHOOT.vision_seen && !SHOOT.move_flag)
          {
              /* 上一发已走完（move_flag 由 1 回 0）→ 进单发间隔，本周期不再拨弹 */
              SHOOT.vision_seen = 0;
              SHOOT.vision_cool = SHOOT_VISION_SINGLE_INTERVAL_MS;
              SHOOT.mode        = LOAD_STOP;
          }
          else
          {
              SHOOT.mode = LAOD_BULLET;      /* 走一发 36° */
              if (SHOOT.move_flag) { SHOOT.vision_seen = 1; }
          }
      }
      else
      {
          /* 下档 / 非法值：不打弹，摩擦轮速度环 0 主动刹停 */
          SHOOT.state       = FRIC_NOT_READY;
          SHOOT.mode        = LOAD_STOP;
          SHOOT.vision_cool = 0;
          SHOOT.vision_seen = 0;
          SHOOT.move_flag   = 0;
      }
  }
  else
#endif
  {
  /*键鼠遥控器控制方式初版----------------------------*/
   /* 2026-11-24：射击拨杆三档重定义（左拨杆 s[1]，SHOOT_MODE_CHANNEL）：
    *   上档（退弹/连发）：摩擦轮 FRIC_READY + 拨弹轮 LOAD_BURSTFIRE
    *   中档（等待     ）：摩擦轮 FRIC_NOT_READY + 拨弹轮单步预置（鼠标左键点一下走一发）
    *   下档（无力     ）：两轮电流都 0（完全松开，LOAD_FREE）
    * 原“上档=防误触停 / 中档=Q开摩擦轮+键鼠 / 下档=连发”已按新三档替换。 */
   if (switch_is_up(SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL]))
   {
        // 上档：退弹/连发（= 改造前下档的行为）
        SHOOT.state = FRIC_READY;
        SHOOT.mode = LOAD_BURSTFIRE;
   } 

   else if (switch_is_mid(SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL]))
   {
        /* 2026-11-24（键鼠单发）：
         *   - Q/E 恢复为手动开/关摩擦轮（fric_flag）；
         *   - 左键按下沿 = 单发：摩擦轮按发起转 + 拨弹轮走 36°，走位中忽略再次点击；
         *   - 单发结束/左键松开后：摩擦轮回到 fric_flag 决定（默认停），拨弹轮抱位等待。 */
        /* 2026-11-24：R 点按（按下沿）切换“只拨弹”：
         *   开 = 摩擦轮 0 + 拨弹轮按连发速度持续走；再点一下关闭，回到 Q/E/左键逻辑。
         *   只在键鼠中档生效；离开中档会自动清零。 */
        {
            uint8_t r_now = (SHOOT.rc->key.v & KEY_PRESSED_OFFSET_R) ? 1u : 0u;
            if (r_now && !SHOOT.r_last)
            {
                SHOOT.r_toggle = !SHOOT.r_toggle;
            }
            SHOOT.r_last = r_now;
        }

        if (SHOOT.r_toggle)
        {
            SHOOT.state = FRIC_NOT_READY;   // 摩擦轮不转
            SHOOT.mode  = LOAD_BURSTFIRE;   // 拨弹轮连发速度持续走
        }
        else
        {
        if (SHOOT.rc->key.v & KEY_PRESSED_OFFSET_Q)      { SHOOT.fric_flag = 1; }
        else if (SHOOT.rc->key.v & KEY_PRESSED_OFFSET_E) { SHOOT.fric_flag = 0; }

        SHOOT.state = SHOOT.fric_flag ? FRIC_READY : FRIC_NOT_READY;
        SHOOT.mode  = LOAD_STOP;

        // 2026-11-24：暂时只保留连发——左键按住 = 连发（摩擦轮按发起转 + 拨弹轮连发速度）
        if (SHOOT.rc->mouse.press_l)
        {
            SHOOT.state = FRIC_READY;
            SHOOT.mode  = LOAD_BURSTFIRE;
        }
        SHOOT.shoot_flag = SHOOT.rc->mouse.press_l;

        /* ===== 2026-11-25：B 键单发（仅左拨杆中档生效）=====
         * 需求：按一下打一发；长按不连发、连点受冷却限制、下档不允许单发。
         * 调用顺序 Observer→SetMode→Reference→Console，move_flag 由 ShootReference 更新。
         * 时序：
         *   1) 按键按下沿 → single_req；摩擦轮不常转，只在本发执行期间给 FRIC_READY；
         *   2) 有请求且冷却结束 → 进 LAOD_BULLET，清 move_flag 让角度环按“当前位置 +36°”重对齐；
         *   3) 到速门（摩擦轮 < FRIC_SPEED_LIMIT）会先把 mode 压回 LOAD_STOP，等于自动等起转；
         *   4) move_flag 由 1 回 0 的那一拍 = 这一发走完 → 回 LOAD_STOP + 冷却；
         *   5) 超时（热量不足/断线/一直没到速）也退出，避免状态卡死。
         * 左键连发优先：按住左键时无条件取消单发，避免两种模式抢拨弹轮。 */
        if (SHOOT.single_cool > 0) { SHOOT.single_cool--; }

        if (SHOOT.rc->mouse.press_l)
        {
            SHOOT.single_req     = 0;
            SHOOT.single_busy    = 0;
            SHOOT.single_seen    = 0;
            SHOOT.single_timeout = 0;
            SHOOT.single_last    = 1;   /* 松手后不产生残留按下沿 */
        }
        else
        {
            uint8_t b_now = (SHOOT.rc->key.v & SHOOT_SINGLE_KEY) ? 1u : 0u;
            if (b_now && !SHOOT.single_last &&
                SHOOT.single_cool == 0 && !SHOOT.single_busy)
            {
                SHOOT.single_req = 1;
            }
            SHOOT.single_last = b_now;

            if (SHOOT.single_busy)
            {
                SHOOT.single_timeout++;
                if (SHOOT.move_flag) { SHOOT.single_seen = 1; }

                if (SHOOT.single_seen && !SHOOT.move_flag)
                {
                    /* 这一发走完：退出 LAOD_BULLET，下一次 SetMode 不会再重新设目标 */
                    SHOOT.single_busy    = 0;
                    SHOOT.single_seen    = 0;
                    SHOOT.single_timeout = 0;
                    SHOOT.single_cool    = SHOOT_SINGLE_COOLDOWN_MS;
                    SHOOT.mode           = LOAD_STOP;
                }
                else if (SHOOT.single_timeout > SHOOT_SINGLE_TIMEOUT_MS)
                {
                    /* 超时放弃（热量不足/断线/一直被到速门拦住） */
                    SHOOT.single_busy    = 0;
                    SHOOT.single_seen    = 0;
                    SHOOT.single_timeout = 0;
                    SHOOT.single_cool    = SHOOT_SINGLE_COOLDOWN_MS;
                    SHOOT.move_flag      = 0;
                    SHOOT.mode           = LOAD_STOP;
                }
                else
                {
                    SHOOT.state = FRIC_READY;
                    SHOOT.mode  = LAOD_BULLET;
                }
            }
            else if (SHOOT.single_req && SHOOT.single_cool == 0)
            {
                SHOOT.single_req     = 0;
                SHOOT.single_busy    = 1;
                SHOOT.single_seen    = 0;
                SHOOT.single_timeout = 0;
                SHOOT.move_flag      = 0;   /* 目标角重对齐：当前位置 + 一发 */
                SHOOT.state          = FRIC_READY;
                SHOOT.mode           = LAOD_BULLET;
            }
        }
        }
    } 
    else if (switch_is_down(SHOOT.rc->rc.s[SHOOT_MODE_CHANNEL]))
    {
        /* 下档：不打弹。
         * 2026-11-25：自瞄档（右拨杆上档）下摩擦轮改为速度环 0 **主动刹停**——
         * 0 电流会让 M3508 自由滑行很久（实测“慢慢停下来”）；
         * 手动档仍保持 LOAD_FREE“无力”（下档=完全松开，是既有约定）。
         * 自瞄但当前没目标时也会走到这里，所以这条同样要刹停，保证“扳下档就停”。 */
        SHOOT.state = FRIC_NOT_READY;
        SHOOT.mode  = (GetGimbalVisionMode() == 1) ? LOAD_STOP : LOAD_FREE;
    }
    else
    {
        // 拨杆数据异常：按无力保护
        SHOOT.state = FRIC_NOT_READY;
        SHOOT.mode = LOAD_FREE;
    }
    }   // 2026-11-24：三档块结束（自瞄自动发射 if 的 else 块）

    /* 2026-11-24：摩擦轮到速保护只在上档（FRIC_READY，摩擦轮开启）时检查。
     * 中档（等待）/下档（无力）摩擦轮本来就不转，不能再因此把拨弹轮压回 LOAD_STOP。 */
    if (SHOOT.state == FRIC_READY)
    {
        if (fabs(SHOOT.last_fric_vel) < FRIC_SPEED_LIMIT)
        {
            SHOOT.mode = LOAD_STOP;
            fric_ui = 0;
        }
        else
        {
            fric_ui = 1;
        }
    }
    else
    {
        fric_ui = 1;
    }
    
    //热量限制
    if (TRIGGER_MOTOR_TYPE == DJI_M2006)
    {
        get_shoot_heat0_limit_and_heat0(&SHOOT.heat_limit, &SHOOT.heat);
    }
    else if (TRIGGER_MOTOR_TYPE == MG_4005)
    {
        // MG4005 拨弹盘用于 17mm 发射机构，与 M2006 相同使用热量0
        get_shoot_heat0_limit_and_heat0(&SHOOT.heat_limit, &SHOOT.heat);
    }
    else if (TRIGGER_MOTOR_TYPE == DM_4310)
    {
        get_shoot_heat42_limit_and_heat42(&SHOOT.heat_limit, &SHOOT.heat);
    }

#if SHOOT_DEBUG_IGNORE_HEAT
    /* 台架调试：没接裁判系统时 heat_limit = 0，热量判断会恒成立。
     * 这里只给射击模块一个假上限，不动裁判数据；有真实数据（limit > 0）时仍用真实值。
     * 比赛前必须把 SHOOT_DEBUG_IGNORE_HEAT 改回 0。 */
    if (SHOOT.heat_limit == 0)
    {
        SHOOT.heat_limit = 10000;
        SHOOT.heat = 0;
    }
#endif

    /* 2026-11-24：热量限制只在上档（要发射）生效；中档只拨弹不发射、下档无力，均不受热量限制。 */
    if (SHOOT.state == FRIC_READY && (SHOOT.heat + SHOOT_HEAT_REMAIN_VALUE) > SHOOT.heat_limit)
    {
        SHOOT.mode = LOAD_STOP;
    }

    //安全档（右拨杆下档）：三档都强制回无力
    if ((switch_is_down(SHOOT.rc->rc.s[0])))
    {
        SHOOT.mode = LOAD_FREE;
        SHOOT.state = FRIC_NOT_READY;
    }
    
    //遥控器离线保护
    if ( toe_is_error(DBUS_TOE) )
    {        
        SHOOT.state = FRIC_NOT_READY;
        SHOOT.mode = LOAD_FREE;
    }

    //防堵转
      // 2026-11-24：防堵转只在“发射档”（中档单步/上档连发/堵转退弹）参与；下档无力、中档等待不触发
      if ((SHOOT.mode == LOAD_BURSTFIRE || SHOOT.mode == LAOD_BULLET || SHOOT.mode == LOAD_BLOCK) &&
          SHOOT.block_time >= BLOCK_TIME)
      {
        SHOOT.mode = LOAD_BLOCK;                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           
      }

      if(SHOOT.mode == LOAD_BURSTFIRE||SHOOT.mode == LAOD_BULLET)
      {
        if(fabs(SHOOT.last_trigger_vel) < BLOCK_TRIGGER_SPEED)
        {
            if(SHOOT.block_time < BLOCK_TIME)
            {
                SHOOT.block_time += 1; 
                if(SHOOT.block_time > BLOCK_TIME) 
                {
                    SHOOT.block_time = BLOCK_TIME; 
                }
                SHOOT.reverse_time = 0;
            }
        }
        else
        {
            SHOOT.block_time = 0;
        }
      }
      else if(SHOOT.block_time >= BLOCK_TIME)
      {
        if(SHOOT.reverse_time < REVERSE_TIME)
        {
          SHOOT.reverse_time++;  
        }
        else
        {
          SHOOT.block_time = 0;
          SHOOT.reverse_time = 0;
        }
      }
      else
      {
        if(SHOOT.block_time > 0)
        {
            SHOOT.block_time--;
        }
      }
}

/*-------------------- Observe --------------------*/

/**
 * @brief          更新状态量
 * @param[in]      none
 * @retval         none
 */
void ShootObserver(void) 
{
    GetMotorMeasure(&SHOOT.trigger_motor);
    GetMotorMeasure(&SHOOT.fric_motor[0]);
    GetMotorMeasure(&SHOOT.fric_motor[1]);

    SHOOT.FDB.fric_speed_fdb_R = SHOOT.fric_motor[0].fdb.vel;
    SHOOT.FDB.fric_speed_fdb_L = SHOOT.fric_motor[1].fdb.vel;

    SHOOT.FDB.trigger_speed_fdb = SHOOT.trigger_motor.fdb.vel;

    if (TRIGGER_MOTOR_TYPE == DJI_M2006)
    {
        if (SHOOT.trigger_motor.fdb.ecd - SHOOT.last_ecd > HALF_ECD_RANGE)
        {
            SHOOT.ecd_count--;
        }
        else if (SHOOT.trigger_motor.fdb.ecd - SHOOT.last_ecd < -HALF_ECD_RANGE)
        {
            SHOOT.ecd_count++;
        }

        if (SHOOT.ecd_count == FULL_COUNT)
        {
            SHOOT.ecd_count = -(FULL_COUNT - 1);
        }
        else if (SHOOT.ecd_count == -FULL_COUNT)
        {
            SHOOT.ecd_count = FULL_COUNT-1;
        }
        //计算输出轴角度
        SHOOT.FDB.trigger_angel_fdb = (SHOOT.ecd_count * ECD_RANGE + SHOOT.trigger_motor.fdb.ecd )* MOTOR_ECD_TO_ANGLE;

        //记录上一个ecd值
        SHOOT.last_ecd = SHOOT.trigger_motor.fdb.ecd;
    }
  //电机圈数重置， 因为输出轴旋转一圈， 电机轴旋转 36圈，将电机轴数据处理成输出轴数据，用于控制输出轴角度
  //if(FULL_COUNT%2 == 0)
  //{
    // if (SHOOT.trigger_motor.fdb.ecd - SHOOT.last_ecd > HALF_ECD_RANGE)
    // {
    //     SHOOT.ecd_count--;
    // }
    // else if (SHOOT.trigger_motor.fdb.ecd - SHOOT.last_ecd < -HALF_ECD_RANGE)
    // {
        
    //     SHOOT.ecd_count++;
    // }

    // if (SHOOT.ecd_count == FULL_COUNT)
    // {
    //     SHOOT.ecd_count = -(FULL_COUNT - 1);
    // }
    // else if (SHOOT.ecd_count == -FULL_COUNT)
    // {
    //     SHOOT.ecd_count = FULL_COUNT-1;
    // }
  //}
  // //电机圈数重置， 因为输出轴旋转一圈， 电机轴旋转 51圈，将电机轴数据处理成输出轴数据，用于控制输出轴角度
  // else
  // {
  //   if (SHOOT.trigger_motor.fdb.ecd - SHOOT.last_ecd > HALF_ECD_RANGE)
  //   {
  //       SHOOT.ecd_count--;
  //   }
  //   else if (SHOOT.trigger_motor.fdb.ecd - SHOOT.last_ecd < -HALF_ECD_RANGE)
  //   {
        
  //       SHOOT.ecd_count++;
  //   }

  //   if (SHOOT.ecd_count == FULL_COUNT)
  //   {
  //       SHOOT.ecd_count = -FULL_COUNT;
  //   }
  //   else if (SHOOT.ecd_count == -FULL_COUNT)
  //   {
  //       SHOOT.ecd_count = FULL_COUNT;
  //   }
  //}

  
    else if (TRIGGER_MOTOR_TYPE == DM_4310)
    {
        SHOOT.FDB.trigger_angel_fdb = theta_format(SHOOT.trigger_motor.fdb.pos);
    }
    else if (TRIGGER_MOTOR_TYPE == MG_4005)
    {
        // 瓴控反馈为电机轴单圈角度(rad)和电机轴转速(rad/s)
        // 1) 先按安装方向归一，使拨弹盘正转方向对应角度/速度为正
        // 2) 跨零累圈得到电机轴多圈角度，再除以电机内部减速比得到拨弹盘输出轴角度
        const fp32 direction = (fp32)SHOOT.trigger_motor.direction;
        fp32 motor_pos = SHOOT.trigger_motor.fdb.pos * direction;

        if (motor_pos - SHOOT.last_motor_pos > M_PI)
        {
            SHOOT.ecd_count--;
        }
        else if (motor_pos - SHOOT.last_motor_pos < -M_PI)
        {
            SHOOT.ecd_count++;
        }
        SHOOT.last_motor_pos = motor_pos;

        // 圈数限幅：1000电机圈 = 100输出圈 = 2π整数倍，不影响角度模值，仅防止长时间累积
        if (SHOOT.ecd_count > 1000)
        {
            SHOOT.ecd_count -= 1000;
        }
        else if (SHOOT.ecd_count < -1000)
        {
            SHOOT.ecd_count += 1000;
        }

        // 拨弹盘输出轴角度(rad，格式化为 -PI~PI)
        SHOOT.FDB.trigger_angel_fdb = theta_format((SHOOT.ecd_count * 2.0f * PI + motor_pos) / TRIGGER_MOTOR_REDUCTION_RATIO);
        SHOOT.FDB.trigger_speed_fdb = SHOOT.trigger_motor.fdb.vel * direction;
    }
  
    //记录上一个拨弹盘vel,用于堵转模式判断
    SHOOT.last_trigger_vel = SHOOT.trigger_motor.fdb.vel;

    //记录上一个摩擦轮vel,用于过热保护
    SHOOT.last_fric_vel = SHOOT.fric_motor[0].fdb.vel;
}

/*-------------------- Reference --------------------*/

/**
 * @brief          更新目标量
 * @param[in]      none
 * @retval         none
 */
void ShootReference(void) 
{
  switch (SHOOT.state)
  {
  case FRIC_NOT_READY:
  SHOOT.REF.fric_speed_ref_R=0.0f;
  SHOOT.REF.fric_speed_ref_L=0.0f;
  break;

  case FRIC_READY:
  SHOOT.REF.fric_speed_ref_R=FRIC_R_SPEED;
  SHOOT.REF.fric_speed_ref_L=FRIC_L_SPEED;
  break;
  
  default:
  break;
  }

  switch (SHOOT.mode)
  {
  case LOAD_STOP:
  SHOOT.REF.trigger_speed_ref=0.0f;
  break;
  
  case LAOD_BULLET:
  if (TRIGGER_MOTOR_TYPE == DJI_M2006 || TRIGGER_MOTOR_TYPE == MG_4005)
  {
    if (SHOOT.move_flag == 0)
    {
      SHOOT.REF.trigger_angel_ref = theta_format(SHOOT.FDB.trigger_angel_fdb + 2*PI/BULLET_NUM/TRIGGER_REDUCTION_RATIO);
    }

    if (theta_format(SHOOT.REF.trigger_angel_ref - SHOOT.FDB.trigger_angel_fdb) > 0.01f)
    {
      SHOOT.move_flag = 1;
    }
    else
    {
      SHOOT.move_flag = 0;
    }
  }
  else if (TRIGGER_MOTOR_TYPE == DM_4310)
  {
    if (SHOOT.move_flag == 0)
    {
      SHOOT.REF.trigger_angel_ref = theta_format(SHOOT.FDB.trigger_angel_fdb - 2*PI/BULLET_NUM/TRIGGER_REDUCTION_RATIO);
    }

    if (theta_format(SHOOT.FDB.trigger_angel_fdb - SHOOT.REF.trigger_angel_ref) > 0.01f)
    {
      SHOOT.move_flag = 1;
    }
    else
    {
      SHOOT.move_flag = 0;
    }
  }
  break;

  case LOAD_BURSTFIRE:
  SHOOT.REF.trigger_speed_ref = TRIGGER_SPEED;
  break;

  case LOAD_BLOCK:
  SHOOT.REF.trigger_speed_ref = REVERSE_SPEED;
  break;

  case LOAD_FREE:
  // 2026-11-24：无力档——速度给定 0；ShootConsole 里直接把电流置 0，不走速度环
  SHOOT.REF.trigger_speed_ref = 0.0f;
  break;

  default:
    break;
  }
  

  
}

/*-------------------- Console --------------------*/

/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
void ShootConsole(void) 
{
  /* 2026-11-24（修正）：摩擦轮输出按档位区分：
   *   LOAD_FREE（下档无力 / 右拨杆安全档 / DBUS 断）→ 电流 0，完全松开，靠摩擦自然停；
   *   中档等待（FRIC_NOT_READY，但 mode 不是 LOAD_FREE）→ 目标速度 0，速度环主动刹车，快速停住；
   *   上档（FRIC_READY）→ 正常 ±666 速度环。
   * 之前中档也直接给 0 电流，M3508 会“断电滑行”很久才停，看起来像还在持续转。 */
  if (SHOOT.mode == LOAD_FREE)
  {
      SHOOT.fric_motor[0].set.curr = 0.0f;
      SHOOT.fric_motor[1].set.curr = 0.0f;
  }
  else
  {
      SHOOT.fric_motor[0].set.curr= PID_calc(&SHOOT.fric_pid[0], SHOOT.FDB.fric_speed_fdb_R,SHOOT.REF.fric_speed_ref_R);
      SHOOT.fric_motor[1].set.curr= PID_calc(&SHOOT.fric_pid[1], SHOOT.FDB.fric_speed_fdb_L,SHOOT.REF.fric_speed_ref_L);
  }

  if (TRIGGER_MOTOR_TYPE == DJI_M2006)
  {
    if (SHOOT.mode == LOAD_STOP)
    {
        SHOOT.trigger_motor.set.curr = PID_calc(&SHOOT.trigger_speed_pid, SHOOT.FDB.trigger_speed_fdb, SHOOT.REF.trigger_speed_ref);
    }
    else if (SHOOT.mode == LOAD_BURSTFIRE)
    {
        SHOOT.trigger_motor.set.curr = PID_calc(&SHOOT.trigger_speed_pid, SHOOT.FDB.trigger_speed_fdb, SHOOT.REF.trigger_speed_ref);
    }
    else if (SHOOT.mode == LAOD_BULLET)
    {
        delta = theta_format(SHOOT.REF.trigger_angel_ref - SHOOT.FDB.trigger_angel_fdb);

        SHOOT.REF.trigger_speed_ref = PID_calc(&SHOOT.trigger_angel_pid,0,delta);
        SHOOT.trigger_motor.set.curr = PID_calc(&SHOOT.trigger_speed_pid,SHOOT.FDB.trigger_speed_fdb, SHOOT.REF.trigger_speed_ref);
    }
    else if (SHOOT.mode == LOAD_BLOCK) 
    {
        SHOOT.trigger_motor.set.curr = PID_calc(&SHOOT.trigger_speed_pid, SHOOT.FDB.trigger_speed_fdb, SHOOT.REF.trigger_speed_ref);
    }
    else if (SHOOT.mode == LOAD_FREE)
    {
        // 2026-11-24：无力档——拨弹轮电流 0
        SHOOT.trigger_motor.set.curr = 0.0f;
    }
  }
  else if (TRIGGER_MOTOR_TYPE == DM_4310)
  {
    if (SHOOT.mode == LOAD_STOP)
    {
        SHOOT.trigger_motor.set.vel = SHOOT.REF.trigger_speed_ref;
    }
    else if (SHOOT.mode == LOAD_BURSTFIRE)
    {
        SHOOT.trigger_motor.set.vel = SHOOT.REF.trigger_speed_ref;
    }
    else if (SHOOT.mode == LAOD_BULLET)
    {
        delta = theta_format(SHOOT.REF.trigger_angel_ref - SHOOT.FDB.trigger_angel_fdb);
        SHOOT.trigger_motor.set.vel = PID_calc(&SHOOT.trigger_angel_pid,0,delta);
    }
    else if (SHOOT.mode == LOAD_BLOCK) 
    {
        SHOOT.trigger_motor.set.vel = SHOOT.REF.trigger_speed_ref;
    }
    else if (SHOOT.mode == LOAD_FREE)
    {
        // 2026-11-24：无力档——目标速度 0（DM 为速度 MIT，无法真正断电，先给 0）
        SHOOT.trigger_motor.set.vel = 0.0f;
        SHOOT.trigger_motor.set.curr = 0.0f;
    }
  }
  else if (TRIGGER_MOTOR_TYPE == MG_4005)
  {
    if (SHOOT.mode == LOAD_FREE)
    {
        // 2026-11-24：无力档——拨弹轮电流直接 0，完全松开，不走速度环
        SHOOT.trigger_motor.set.vel = 0.0f;
        SHOOT.trigger_motor.set.curr = 0.0f;
    }
    else
    {
        // 与 M2006 相同的双环结构：角度环(输出轴) -> 速度环(电机轴) -> 转矩电流(A)
        if (SHOOT.mode == LAOD_BULLET)
        {
            // 输出轴角度误差换算到电机轴，角度环输出电机转速期望(rad/s)
            delta = theta_format(SHOOT.REF.trigger_angel_ref - SHOOT.FDB.trigger_angel_fdb) * TRIGGER_MOTOR_REDUCTION_RATIO;
            SHOOT.REF.trigger_speed_ref = PID_calc(&SHOOT.trigger_angel_pid,0,delta);
        }

        // 速度环输出电流(A)，按安装方向取正后由 LkSingleCurrentControl 转成 iq 发送
        SHOOT.trigger_motor.set.curr = PID_calc(&SHOOT.trigger_speed_pid, SHOOT.FDB.trigger_speed_fdb, SHOOT.REF.trigger_speed_ref) * SHOOT.trigger_motor.direction;
    }
  }
  
}

/*-------------------- Cmd --------------------*/

/**
 * @brief          发送控制量
 * @param[in]      none
 * @retval         none
 */
void ShootSendCmd(void) 
{
  if (TRIGGER_MOTOR_TYPE == DJI_M2006)
  {
    CanCmdDjiMotor(FRIC_MOTOR_R_CAN, STD_ID , SHOOT.fric_motor[1].set.curr,SHOOT.fric_motor[0].set.curr,0, SHOOT.trigger_motor.set.curr);
  }
  else if (TRIGGER_MOTOR_TYPE == DM_4310)
  {
    if (SHOOT.trigger_motor.fdb.state == DM_STATE_DISABLE) 
    {
      DmEnable(&SHOOT.trigger_motor);
    }
    DmMitCtrlVelocity(&SHOOT.trigger_motor, TRIGGER_SPEED_MIT_KD);
  
    CanCmdDjiMotor(FRIC_MOTOR_R_CAN, STD_ID ,0 ,SHOOT.fric_motor[1].set.curr,SHOOT.fric_motor[0].set.curr, 0);
  }
  else if (TRIGGER_MOTOR_TYPE == MG_4005)
  {
    static bool lk_enable_flag = false;

    // 瓴控电机上电默认即为使能状态；仅在首次运行或掉线恢复后补发一次使能命令
    if (SHOOT.trigger_motor.offline)
    {
      lk_enable_flag = false;
    }
    if (!lk_enable_flag)
    {
      LkEnable(&SHOOT.trigger_motor);
      lk_enable_flag = true;
    }

    // 瓴控 0xA1 转矩电流闭环发送 set.curr(A)
    LkSingleCurrentControl(&SHOOT.trigger_motor);

    /* 2026-11-22：修正摩擦轮 CAN 槽位（原代码写错，导致摩擦轮不转、打不出弹）。
     * 参数：FRIC_MOTOR_R_ID = 3、FRIC_MOTOR_L_ID = 4，CAN1 的 0x200 组帧，
     *       槽位顺序 = 电机 ID - 1（第1槽=id1、第2槽=id2、第3槽=id3、第4槽=id4）。
     * 原代码：CanCmdDjiMotor(..., fric[1], fric[0], 0, 0) → 电流写进了 id1/id2 的槽，
     *         而实际摩擦轮在 id3/id4（第3/4槽全是 0）→ 收不到电流 → 不转
     *         → last_fric_vel < FRIC_SPEED_LIMIT → ShootSetMode 压回 LOAD_STOP
     *         → 拨弹轮永远不转（和热量调试无关）。
     * 现改为：第3槽 = id3 = 右摩擦轮(fric[0])，第4槽 = id4 = 左摩擦轮(fric[1])。
     * 注意：若实际 C620 的 ID 不是 3/4，请改 FRIC_MOTOR_R_ID / FRIC_MOTOR_L_ID，
     *       不要改这里的槽位顺序；第1/2槽保持 0（不属于摩擦轮）。 */
    CanCmdDjiMotor(FRIC_MOTOR_R_CAN, STD_ID, 0, 0,
                   SHOOT.fric_motor[0].set.curr, SHOOT.fric_motor[1].set.curr);
  }
}

#endif  // SHOOT_TYPE == SHOOT_FRIC
