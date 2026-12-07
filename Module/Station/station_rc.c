#include "station_rc.h"

#include <stddef.h>
#include <string.h>

static StationState_t Station_RcMap(uint8_t switch_left, uint8_t switch_right)
{
    if (switch_left == DT7_RC_SW_UP && switch_right == DT7_RC_SW_UP)
    {
        return STATION_PROTECTED;
    }
    if (switch_left == DT7_RC_SW_UP && switch_right == DT7_RC_SW_MID)
    {
        return STATION_GRAVITY;
    }
    if (switch_left == DT7_RC_SW_UP && switch_right == DT7_RC_SW_DOWN)
    {
        return STATION_PD;
    }
    return STATION_PROTECTED;
}

void Station_RcInit(StationRc_t *rc)
{
    if (rc == NULL)
    {
        return;
    }
    memset(rc, 0, sizeof(*rc));
    rc->requested_state = STATION_PROTECTED;
}

bool Station_RcSync(Station_t *station, StationRc_t *rc,
                    bool online, const DT7CmdData *command)
{
    if (station == NULL || rc == NULL)
    {
        return false;
    }

    rc->online = online ? 1U : 0U;
    rc->valid = (online && command != NULL) ? 1U : 0U;
    if (rc->valid == 0U)
    {
        rc->switch_left = DT7_RC_SW_UP;
        rc->switch_right = DT7_RC_SW_UP;
        rc->requested_state = STATION_PROTECTED;
        return Station_SetState(station, STATION_PROTECTED);
    }

    rc->switch_left = command->switch_left;
    rc->switch_right = command->switch_right;
    rc->requested_state = Station_RcMap(rc->switch_left, rc->switch_right);
    return Station_SetState(station, rc->requested_state);
}
