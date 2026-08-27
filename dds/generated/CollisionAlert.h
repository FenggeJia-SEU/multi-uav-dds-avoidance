#ifndef CollisionAlert_H_
#define CollisionAlert_H_

/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/
#include "OsResource.h"
#include "ZRSequence.h"
#include "TypeCode.h"
#include "CDRStream.h"
#include "ZRDDSCppWrapper.h"
#include "ZRBuiltinTypes.h"

typedef struct ZRMemPool ZRMemPool;


typedef enum CollisionRiskLevel
{
    COLLISION_RISK_NONE = 0,
    COLLISION_RISK_WARNING = 1,
    COLLISION_RISK_CRITICAL = 2
} CollisionRiskLevel;// @BitBound(32)

DDS_USER_SEQUENCE_CPP(CollisionRiskLevelSeq, CollisionRiskLevel);

DDS::TypeCode* CollisionRiskLevelGetTypeCode();

TypeCodeHeader* CollisionRiskLevelGetInnerTypeCode();

typedef struct CollisionAlert
{
    DDS_ULong self_id; // @ID(0) @Key
    DDS_ULong peer_id; // @ID(1) @Key
    DDS_ULongLong sequence_number; // @ID(2)
    DDS_ULongLong alert_timestamp_ms; // @ID(3)
    DDS_ULongLong self_state_timestamp_ms; // @ID(4)
    DDS_ULongLong peer_state_timestamp_ms; // @ID(5)
    DDS_Boolean active; // @ID(6)
    CollisionRiskLevel risk_level; // @ID(7)
    DDS_Double tcpa_s; // @ID(8)
    DDS_Double dcpa_3d_m; // @ID(9)
    DDS_Double horizontal_separation_m; // @ID(10)
    DDS_Double vertical_separation_m; // @ID(11)
} CollisionAlert; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(CollisionAlertSeq, CollisionAlert);

// 用户使用接口
DDS_Boolean CollisionAlertInitialize(
    CollisionAlert* self);

DDS_Boolean CollisionAlertInitializeEx(
    CollisionAlert* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void CollisionAlertFinalize(
    CollisionAlert* self);

void CollisionAlertFinalizeEx(
    CollisionAlert* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean CollisionAlertCopy(
    CollisionAlert* dst,
    const CollisionAlert* src);

DDS_Boolean CollisionAlertCopyEx(
    CollisionAlert* dst,
    const CollisionAlert* src,
    ZRMemPool* pool);

void CollisionAlertPrintData(
    const CollisionAlert* sample);

DDS::TypeCode* CollisionAlertGetTypeCode();

// 底层使用函数
CollisionAlert* CollisionAlertCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void CollisionAlertDestroySample(
    ZRMemPool* pool,
    CollisionAlert* sample);

DDS_ULong CollisionAlertGetSerializedSampleMaxSize();

DDS_ULong CollisionAlertGetSerializedSampleSize(
    const CollisionAlert* sample,
    DDS_ULong currentAlignment);

DDS_Long CollisionAlertSerialize(
    const CollisionAlert* sample,
    CDRSerializer* cdr);

DDS_Long CollisionAlertDeserialize(
    CollisionAlert* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong CollisionAlertGetSerializedKeyMaxSize();

DDS_ULong CollisionAlertGetSerializedKeySize(
    const CollisionAlert* sample,
    DDS_ULong currentAlignment);

DDS_Long CollisionAlertSerializeKey(
    const CollisionAlert* sample,
    CDRSerializer* cdr);

DDS_Long CollisionAlertDeserializeKey(
    CollisionAlert* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long CollisionAlertGetKeyHash(
    const CollisionAlert* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean CollisionAlertHasKey();

TypeCodeHeader* CollisionAlertGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean CollisionAlertNoSerializingSupported();

DDS_ULong CollisionAlertFixedHeaderLength();

DDS_Long CollisionAlertOnSiteDeserialize(CDRDeserializer* cdr,
    CollisionAlert* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* CollisionAlertLoanSampleBuf(CollisionAlert* sample, DDS_Boolean takeBuffer);

void CollisionAlertReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long CollisionAlertLoanDeserialize(CollisionAlert* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
#endif
