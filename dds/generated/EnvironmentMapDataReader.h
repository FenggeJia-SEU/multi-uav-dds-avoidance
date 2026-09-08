#ifndef EnvironmentMapDataReader_h__
#define EnvironmentMapDataReader_h__

#include "EnvironmentMap.h"
#include "ZRDDSDataReader.h"

typedef struct EnvironmentMapSeq EnvironmentMapSeq;
typedef DDS::ZRDDSDataReader<EnvironmentMap, EnvironmentMapSeq> EnvironmentMapDataReader;

#endif
