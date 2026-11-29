#ifndef IK_ANALYTIC_H
#define IK_ANALYTIC_H

#include <stdbool.h>
#include <stdint.h>

#include "dh.h"
#include "ik_analytic6.h"
#include "ik_srs7.h"
#include "kin_config.h"

#ifdef __cplusplus
extern "C" {
#endif

//NONE:一般构型，只用数值解；SRS7:七轴 SRS7 构型；ANALYTIC6:PUMA构型
typedef enum {
    IK_TOPO_NONE = 0,
    IK_TOPO_SRS7,
    IK_TOPO_ANALYTIC6
} IkTopology_t;

IkTopology_t IkAnalytic_Detect(const DH_Param_t *table, uint8_t n);
bool IkAnalytic_IsAvailable(IkTopology_t topology);

#ifdef __cplusplus
}
#endif

#endif
