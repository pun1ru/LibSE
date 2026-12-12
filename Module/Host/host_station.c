#include "host.h"
#include "bsp_critical.h"

static bool Host_Fresh(const HostStationLink_t *link, TickType_t now)
{
    return link->alive && now - link->heartbeat_tick < pdMS_TO_TICKS(HOST_LINK_TIMEOUT_MS);
}

void Host_StationSync(HostStationControl_t *control, Station_t *station,
                      Host_t *uart, Host_t *ble, bool remote)
{
    Host_t *links[] = {uart, ble};
    HostStationLink_t requests[2] = {0};
    bool lost = control->remote && !remote;
    bool protect = false;
    BSP_CRITICAL_ENTER();
    const TickType_t now = xTaskGetTickCount();
    for (unsigned index = 0; index < 2; ++index)
    {
        if (!links[index]) continue;
        HostStationLink_t *link = &links[index]->control;
        link->remote = remote;
        if (!Host_Fresh(link, now)) link->alive = 0U;
        requests[index] = *link;
        if (link->pending && link->requested == STATION_PROTECTED) protect = true;
        if (control->owner == links[index] && (!link->alive || control->epoch != link->epoch ||
            station->state == STATION_PROTECTED || station->observer.feedback_valid_mask != STATION_ALL_JOINTS_MASK))
            lost = true;
    }
    BSP_CRITICAL_EXIT();
    if (remote || lost || protect)
    {
        if (!remote || control->owner) Station_SetState(station, STATION_PROTECTED);
        control->owner = NULL;
    }
    control->remote = remote;
    for (unsigned index = 0; index < 2; ++index)
    {
        Host_t *host = links[index];
        if (!host) continue;
        const HostStationLink_t *request = &requests[index];
        if (!request->pending) continue;
        uint8_t detail = 0U;
        if (remote) detail = 1U;
        else if (request->requested != STATION_PROTECTED)
        {
            if (lost || protect || !request->eligible || !request->alive || now - request->command_tick >= pdMS_TO_TICKS(HOST_LINK_TIMEOUT_MS)) detail = 2U;
            else if (control->owner && control->owner != host) detail = 3U;
            else if (!Station_SetState(station, (StationState_t)request->requested)) detail = 4U;
            else
            {
                control->owner = host;
                control->epoch = request->epoch;
            }
        }
        BSP_CRITICAL_ENTER();
        HostStationLink_t *link = &host->control;
        const bool current = link->pending && link->epoch == request->epoch &&
                             link->seq == request->seq && link->requested == request->requested;
        if (current)
        {
            link->pending = 0U;
            link->reply = 1U;
            link->result = detail ? HOST_ACK_RESULT_BUSY : HOST_ACK_RESULT_OK;
            link->detail = detail;
        }
        BSP_CRITICAL_EXIT();
        if (!current && control->owner == host)
        {
            control->owner = NULL;
            Station_SetState(station, STATION_PROTECTED);
        }
    }
    BSP_CRITICAL_ENTER();
    uart->control.owner = control->owner == uart;
    if (ble) ble->control.owner = control->owner == ble;
    BSP_CRITICAL_EXIT();
}
