#ifndef COMM_TEST_H
#define COMM_TEST_H

#include "struct_typedef.h"

/*
 * TEST ONLY - communication receive indicator.
 *
 * COMM_TEST_ENABLE = 1:
 *   - CAN_receive.c counts DJI / 6020 feedback frames.
 *   - sp_vision.c counts valid 29 B vision frames.
 *   - led_flow_task.c replaces the RGB flow with:
 *       green = any frame arrived recently, red = no data.
 *
 * COMM_TEST_ENABLE = 0 (default):
 *   - No counters are updated.
 *   - The normal RGB flow animation runs.
 *
 * Set back to 0 before shipping the robot.
 */
#ifndef COMM_TEST_ENABLE
#define COMM_TEST_ENABLE 0
#endif

#if COMM_TEST_ENABLE
extern volatile uint32_t dji_rx_count;
extern volatile uint32_t gimbal_6020_rx_count;
extern volatile uint32_t vision_rx_count;
#endif

#endif /* COMM_TEST_H */
