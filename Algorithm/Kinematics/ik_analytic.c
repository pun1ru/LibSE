#include "ik_analytic.h"
#include <stddef.h>
IkTopology_t IkAnalytic_Detect(const DH_Param_t *table, uint8_t n)
{
    if (table == NULL)
    {
        return IK_TOPO_NONE;
    }
    if (n == IK_SRS7_JOINTS)
    {
        IkSrs7Param_t srs;
        //判断是否符合srs构型
        if (IkSrs7_MakeSrsParam(table, &srs))
        {
            return IK_TOPO_SRS7;
        }
    }
    else if (n == IK_ANALYTIC6_JOINTS)
    {   //判断是否puma构型
        if (IkAnalytic6_IsSupported(table))
        {
            return IK_TOPO_ANALYTIC6;
        }
    }
    return IK_TOPO_NONE;
}
//检查是否有解析解
bool IkAnalytic_IsAvailable(IkTopology_t topology)
{
    return topology == IK_TOPO_SRS7 || topology == IK_TOPO_ANALYTIC6;
}
