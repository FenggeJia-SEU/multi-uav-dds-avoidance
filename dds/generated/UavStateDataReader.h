#ifndef UavStateDataReader_h__
#define UavStateDataReader_h__
/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/

#include "UavState.h"
#include "ZRDDSDataReader.h"

typedef struct Position3DSeq Position3DSeq;

typedef DDS::ZRDDSDataReader<Position3D, Position3DSeq> Position3DDataReader;

typedef struct Velocity3DSeq Velocity3DSeq;

typedef DDS::ZRDDSDataReader<Velocity3D, Velocity3DSeq> Velocity3DDataReader;

typedef struct UavStateSeq UavStateSeq;

typedef DDS::ZRDDSDataReader<UavState, UavStateSeq> UavStateDataReader;

#endif

