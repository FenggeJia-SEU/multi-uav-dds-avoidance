#ifndef AvoidanceCommandDataReader_h__
#define AvoidanceCommandDataReader_h__
/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/

#include "AvoidanceCommand.h"
#include "ZRDDSDataReader.h"

typedef struct AvoidanceVelocity3DSeq AvoidanceVelocity3DSeq;

typedef DDS::ZRDDSDataReader<AvoidanceVelocity3D, AvoidanceVelocity3DSeq> AvoidanceVelocity3DDataReader;

typedef struct AvoidanceCommandSeq AvoidanceCommandSeq;

typedef DDS::ZRDDSDataReader<AvoidanceCommand, AvoidanceCommandSeq> AvoidanceCommandDataReader;

#endif

