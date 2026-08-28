#ifndef CollisionAlertDataReader_h__
#define CollisionAlertDataReader_h__
/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/

#include "CollisionAlert.h"
#include "ZRDDSDataReader.h"

typedef struct CollisionAlertSeq CollisionAlertSeq;

typedef DDS::ZRDDSDataReader<CollisionAlert, CollisionAlertSeq> CollisionAlertDataReader;

#endif

