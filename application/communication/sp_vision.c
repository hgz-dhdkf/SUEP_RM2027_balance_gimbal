#include "sp_vision.h"

#include <math.h>
#include <string.h>

#include "CRC8_CRC16.h"
#include "IMU.h"
#include "cmsis_os.h"
#include "comm_test.h"
#include "gimbal.h"
#include "main.h"
#include "robot_param.h"
#include "usbd_cdc_if.h"

#ifndef VISION_BULLET_SPEED
#define VISION_BULLET_SPEED 15.0f
#endif
#ifndef VISION_CMD_TIMEOUT_MS
#define VISION_CMD_TIMEOUT_MS 100u
#endif
#ifndef VISION_PITCH_SIGN
#define VISION_PITCH_SIGN (-1.0f)
#endif

static uint8_t s_parse_buf[SP_VISION_CMD_SIZE];
static uint16_t s_parse_used;
static SpVisionCommand_t s_cmd;
static volatile uint32_t s_last_rx_tick;
static volatile uint8_t s_valid;

#if COMM_TEST_ENABLE
/* TEST ONLY: valid 29 B vision frame counter, see application/assist/comm_test.h */
volatile uint32_t vision_rx_count = 0;
#endif

void SpVisionInit(void)
{
    memset(s_parse_buf, 0, sizeof(s_parse_buf));
    s_parse_used = 0;
    memset(&s_cmd, 0, sizeof(s_cmd));
    s_last_rx_tick = 0;
    s_valid = 0;
}

static void sp_parse_byte(uint8_t byte)
{
    if (s_parse_used < SP_VISION_CMD_SIZE) {
        s_parse_buf[s_parse_used++] = byte;
    } else {
        memmove(s_parse_buf, s_parse_buf + 1, SP_VISION_CMD_SIZE - 1);
        s_parse_buf[SP_VISION_CMD_SIZE - 1] = byte;
    }

    /* Resync: keep the buffer starting at the next possible 'S','P'. */
    while (s_parse_used >= 2 && !(s_parse_buf[0] == 'S' && s_parse_buf[1] == 'P')) {
        memmove(s_parse_buf, s_parse_buf + 1, --s_parse_used);
    }
    if (s_parse_used == 1 && s_parse_buf[0] != 'S') {
        s_parse_used = 0;
    }
    if (s_parse_used < SP_VISION_CMD_SIZE) {
        return;
    }

    if (!verify_CRC16_check_sum(s_parse_buf, SP_VISION_CMD_SIZE)) {
        memmove(s_parse_buf, s_parse_buf + 1, --s_parse_used);
        return;
    }

    SpVisionToGimbal frame;
    memcpy(&frame, s_parse_buf, sizeof(frame));

    /* 协议 6.3 合法性检查：mode、浮点有限性、角度范围。非法帧丢弃并重同步。 */
    if (frame.mode > 2 ||
        !isfinite(frame.yaw) || !isfinite(frame.yaw_vel) || !isfinite(frame.yaw_acc) ||
        !isfinite(frame.pitch) || !isfinite(frame.pitch_vel) || !isfinite(frame.pitch_acc) ||
        fabsf(frame.yaw) > 3.2f || fabsf(frame.pitch) > 1.6f) {
        memmove(s_parse_buf, s_parse_buf + 1, --s_parse_used);
        return;
    }

#if COMM_TEST_ENABLE
    /* TEST ONLY: a valid 29 B frame was received. */
    vision_rx_count++;
#endif

    taskENTER_CRITICAL();
    s_cmd.mode = frame.mode;
    s_cmd.yaw = frame.yaw;
    s_cmd.yaw_vel = frame.yaw_vel;
    s_cmd.yaw_acc = frame.yaw_acc;
    s_cmd.pitch = frame.pitch;
    s_cmd.pitch_vel = frame.pitch_vel;
    s_cmd.pitch_acc = frame.pitch_acc;
    s_cmd.last_rx_tick = HAL_GetTick();
    s_cmd.valid = true;
    s_last_rx_tick = s_cmd.last_rx_tick;
    s_valid = 1;
    taskEXIT_CRITICAL();

    s_parse_used = 0;
}

void SpVisionParse(const uint8_t *data, uint16_t len)
{
    if (data == NULL) {
        return;
    }
    for (uint16_t i = 0; i < len; i++) {
        sp_parse_byte(data[i]);
    }
}

void SpVisionSend(void)
{
    /* Do not overwrite the buffer while the previous USB transfer still holds it. */
    if (!USB_TxReady()) {
        return;
    }

    /* Must be static: CDC_Transmit_FS keeps this pointer until the transfer ends. */
    static SpGimbalToVision frame;

    frame.head[0] = 'S';
    frame.head[1] = 'P';
    frame.mode = GetGimbalVisionMode();

    float q[4];
    GetImuQuat(q);
    frame.q[0] = q[0];
    frame.q[1] = q[1];
    frame.q[2] = q[2];
    frame.q[3] = q[3];

    frame.yaw = GetImuAngle(AX_YAW);
    frame.yaw_vel = GetImuVelocity(AX_YAW);
    frame.pitch = VISION_PITCH_SIGN * (-GetImuAngle(AX_ROLL));
    frame.pitch_vel = VISION_PITCH_SIGN * (-GetImuVelocity(AX_ROLL));
    frame.bullet_speed = VISION_BULLET_SPEED;
    frame.bullet_count = 0;

    append_CRC16_check_sum((uint8_t *)&frame, sizeof(frame));
    /* Non-blocking: drop the frame if the previous USB transfer is still busy. */
    CDC_Transmit_FS((uint8_t *)&frame, sizeof(frame));
}

bool SpVisionGetCommand(SpVisionCommand_t *out)
{
    if (out == NULL) {
        return false;
    }

    taskENTER_CRITICAL();
    *out = s_cmd;
    bool valid = s_cmd.valid;
    taskEXIT_CRITICAL();

    return valid;
}

bool SpVisionOnline(void)
{
    taskENTER_CRITICAL();
    uint32_t last = s_last_rx_tick;
    uint8_t valid = s_valid;
    taskEXIT_CRITICAL();

    return valid && ((HAL_GetTick() - last) <= VISION_CMD_TIMEOUT_MS);
}
