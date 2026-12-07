#ifndef STATION_JOINTCTRL_H
#define STATION_JOINTCTRL_H

#include "station.h"

void Station_PositionControl(Station_t *station);
void Station_RequestFeedback(Station_t *station);
void Station_StopOutput(Station_t *station);

#endif
