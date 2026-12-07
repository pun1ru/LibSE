#ifndef STATION_RC_H
#define STATION_RC_H

#include <stdbool.h>
#include <stdint.h>

#include "dt7_remote_driver.h"
#include "station.h"

typedef struct {
    StationState_t requested_state;
    uint8_t switch_left;
    uint8_t switch_right;
    uint8_t online;
    uint8_t valid;
} StationRc_t;

void Station_RcInit(StationRc_t *rc);

/*
 * DT7:
 *   双上       -> 保护
 *   左上 + 右中 -> 仅重力补偿
 *   左上 + 右下 -> 重力补偿 + PD 位置闭环
 *   其他组合 / 离线 / 无有效帧 -> 保护
 */
bool Station_RcSync(Station_t *station, StationRc_t *rc,
                    bool online, const DT7CmdData *command);

#endif
