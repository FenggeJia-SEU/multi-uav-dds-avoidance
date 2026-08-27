#ifndef AvoidanceCommandDataWriter_h__
#define AvoidanceCommandDataWriter_h__
/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/

#include "AvoidanceCommand.h"
#include "ZRDDSDataWriter.h"


typedef DDS::ZRDDSDataWriter<AvoidanceVelocity3D> AvoidanceVelocity3DDataWriter;


typedef DDS::ZRDDSDataWriter<AvoidanceCommand> AvoidanceCommandDataWriter;

#endif

