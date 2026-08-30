#ifndef SystemStatus_H_
#define SystemStatus_H_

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


typedef enum SystemHealthLevel
{
    SYSTEM_HEALTH_UNKNOWN = 0,
    SYSTEM_HEALTH_HEALTHY = 1,
    SYSTEM_HEALTH_DEGRADED = 2,
    SYSTEM_HEALTH_CRITICAL = 3
} SystemHealthLevel;// @BitBound(32)

DDS_USER_SEQUENCE_CPP(SystemHealthLevelSeq, SystemHealthLevel);

DDS::TypeCode* SystemHealthLevelGetTypeCode();

TypeCodeHeader* SystemHealthLevelGetInnerTypeCode();

typedef struct SystemStatus
{
    DDS_ULong reporter_id; // @ID(0) @Key
    DDS_ULongLong sequence_number; // @ID(1)
    DDS_ULongLong timestamp_ms; // @ID(2)
    SystemHealthLevel health_level; // @ID(3)
    DDS_Boolean experiment_running; // @ID(4)
    DDS_Boolean communication_healthy; // @ID(5)
    DDS_ULong active_uav_count; // @ID(6)
    DDS_ULong stale_uav_count; // @ID(7)
    DDS_ULongLong dropped_state_count; // @ID(8)
    DDS_ULongLong max_state_age_ms; // @ID(9)
    DDS_Double max_compute_time_ms; // @ID(10)
} SystemStatus; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(SystemStatusSeq, SystemStatus);

// 用户使用接口
DDS_Boolean SystemStatusInitialize(
    SystemStatus* self);

DDS_Boolean SystemStatusInitializeEx(
    SystemStatus* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void SystemStatusFinalize(
    SystemStatus* self);

void SystemStatusFinalizeEx(
    SystemStatus* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean SystemStatusCopy(
    SystemStatus* dst,
    const SystemStatus* src);

DDS_Boolean SystemStatusCopyEx(
    SystemStatus* dst,
    const SystemStatus* src,
    ZRMemPool* pool);

void SystemStatusPrintData(
    const SystemStatus* sample);

DDS::TypeCode* SystemStatusGetTypeCode();

// 底层使用函数
SystemStatus* SystemStatusCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void SystemStatusDestroySample(
    ZRMemPool* pool,
    SystemStatus* sample);

DDS_ULong SystemStatusGetSerializedSampleMaxSize();

DDS_ULong SystemStatusGetSerializedSampleSize(
    const SystemStatus* sample,
    DDS_ULong currentAlignment);

DDS_Long SystemStatusSerialize(
    const SystemStatus* sample,
    CDRSerializer* cdr);

DDS_Long SystemStatusDeserialize(
    SystemStatus* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong SystemStatusGetSerializedKeyMaxSize();

DDS_ULong SystemStatusGetSerializedKeySize(
    const SystemStatus* sample,
    DDS_ULong currentAlignment);

DDS_Long SystemStatusSerializeKey(
    const SystemStatus* sample,
    CDRSerializer* cdr);

DDS_Long SystemStatusDeserializeKey(
    SystemStatus* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long SystemStatusGetKeyHash(
    const SystemStatus* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean SystemStatusHasKey();

TypeCodeHeader* SystemStatusGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean SystemStatusNoSerializingSupported();

DDS_ULong SystemStatusFixedHeaderLength();

DDS_Long SystemStatusOnSiteDeserialize(CDRDeserializer* cdr,
    SystemStatus* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* SystemStatusLoanSampleBuf(SystemStatus* sample, DDS_Boolean takeBuffer);

void SystemStatusReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long SystemStatusLoanDeserialize(SystemStatus* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
#endif
