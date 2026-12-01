#ifndef SP_VISION_H
#define SP_VISION_H

#include <stdbool.h>
#include <stdint.h>

/* SP USB CDC protocol: 29 B command down, 43 B telemetry up. */

#define SP_VISION_CMD_SIZE 29u
#define SP_VISION_TLM_SIZE 43u

typedef struct __attribute__((packed)) {
    uint8_t head[2];  /* 'S','P' */
    uint8_t mode;     /* 0: no control, 1: control, 2: control + fire */
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint16_t crc16;
} SpVisionToGimbal;

typedef struct __attribute__((packed)) {
    uint8_t head[2];  /* 'S','P' */
    uint8_t mode;     /* 0: idle, 1: auto aim, 2: small buff, 3: big buff */
    float q[4];       /* wxyz */
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint16_t crc16;
} SpGimbalToVision;

typedef struct {
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint32_t last_rx_tick;
    bool valid;
} SpVisionCommand_t;

typedef char SpVisionCmdSizeCheck[(sizeof(SpVisionToGimbal) == SP_VISION_CMD_SIZE) ? 1 : -1];
typedef char SpVisionTlmSizeCheck[(sizeof(SpGimbalToVision) == SP_VISION_TLM_SIZE) ? 1 : -1];

void SpVisionInit(void);

/* Send one 43 B telemetry frame. Call at 1 kHz. */
void SpVisionSend(void);

/* Feed received USB bytes into the 29 B frame parser. */
void SpVisionParse(const uint8_t *data, uint16_t len);

/* Copy the latest command. Returns false before the first valid frame. */
bool SpVisionGetCommand(SpVisionCommand_t *out);

/* True when a valid frame arrived within VISION_CMD_TIMEOUT_MS. */
bool SpVisionOnline(void);

#endif /* SP_VISION_H */
