#ifndef MissionCommandDataReader_h__
#define MissionCommandDataReader_h__
/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/

#include "MissionCommand.h"
#include "ZRDDSDataReader.h"

typedef struct MissionCommandSeq MissionCommandSeq;

typedef DDS::ZRDDSDataReader<MissionCommand, MissionCommandSeq> MissionCommandDataReader;

#endif

