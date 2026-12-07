#include "station_dynamics.h"

#include <string.h>

void Station_GravityClear(Station_t *station)
{
    memset(station->gravity.torque_model, 0, sizeof(station->gravity.torque_model));
    memset(station->gravity.torque_cmd, 0, sizeof(station->gravity.torque_cmd));
    station->gravity.model_valid = 0U;
    station->gravity.output_active = 0U;
}

void Station_GravityUpdate(Station_t *station)
{
    StationGravityState_t *gravity = &station->gravity;

#if STATION_GRAVITY_OUTPUT
    if (!Station_GravityEnabled(station))
    {
        Station_GravityClear(station);
        return;
    }
    gravity->model_valid =
        ArmDynamics_GravityModel(&station->config.param.gravity,
                                 station->config.param.dh,
                                 STATION_JOINT_COUNT,
                                 station->observer.joint_deg,
                                 gravity->torque_model) ? 1U : 0U;
    ArmDynamics_GravityCommand(gravity->torque_model, STATION_JOINT_COUNT,
                               gravity->model_valid != 0U,
                               station->config.param.gravity.sign, NULL,
                               station->config.param.gravity.joint_mask,
                               gravity->torque_cmd);
    gravity->output_active =
        gravity->model_valid != 0U &&
        station->config.param.gravity.enable != 0U &&
        station->config.param.gravity.joint_mask != 0U;
#else
    Station_GravityClear(station);
#endif
}
