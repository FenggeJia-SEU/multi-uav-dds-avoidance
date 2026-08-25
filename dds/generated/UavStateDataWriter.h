#ifndef UavStateDataWriter_h__
#define UavStateDataWriter_h__
/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/

#include "UavState.h"
#include "ZRDDSDataWriter.h"


typedef DDS::ZRDDSDataWriter<Position3D> Position3DDataWriter;


typedef DDS::ZRDDSDataWriter<Velocity3D> Velocity3DDataWriter;


typedef DDS::ZRDDSDataWriter<UavState> UavStateDataWriter;

#endif

