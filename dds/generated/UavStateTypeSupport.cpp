/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/
#include <stdlib.h>
#include "ZRDDSTypePlugin.h"
#include "UavState.h"
#include "UavStateTypeSupport.h"
#include "UavStateDataReader.h"
#include "UavStateDataWriter.h"
#include "ZRDDSTypeSupport.cpp"


const DDS_Char* Position3D_TYPENAME = "Position3D";
DDSTypeSupportImpl(Position3DTypeSupport, Position3D, Position3D_TYPENAME);


const DDS_Char* Velocity3D_TYPENAME = "Velocity3D";
DDSTypeSupportImpl(Velocity3DTypeSupport, Velocity3D, Velocity3D_TYPENAME);


const DDS_Char* UavState_TYPENAME = "UavState";
DDSTypeSupportImpl(UavStateTypeSupport, UavState, UavState_TYPENAME);

