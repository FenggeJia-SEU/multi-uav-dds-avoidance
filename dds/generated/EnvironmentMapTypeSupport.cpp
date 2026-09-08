#include <stdlib.h>
#include "ZRDDSTypePlugin.h"
#include "EnvironmentMap.h"
#include "EnvironmentMapTypeSupport.h"
#include "EnvironmentMapDataReader.h"
#include "EnvironmentMapDataWriter.h"
#include "ZRDDSTypeSupport.cpp"

const DDS_Char* EnvironmentMap_TYPENAME = "EnvironmentMap";
DDSTypeSupportImpl(EnvironmentMapTypeSupport, EnvironmentMap, EnvironmentMap_TYPENAME);
