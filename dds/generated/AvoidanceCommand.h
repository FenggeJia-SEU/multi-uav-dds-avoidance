#ifndef AvoidanceCommand_H_
#define AvoidanceCommand_H_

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


typedef struct AvoidanceVelocity3D
{
    DDS_Double east_mps; // @ID(0)
    DDS_Double north_mps; // @ID(1)
    DDS_Double up_mps; // @ID(2)
} AvoidanceVelocity3D; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(AvoidanceVelocity3DSeq, AvoidanceVelocity3D);

// 用户使用接口
DDS_Boolean AvoidanceVelocity3DInitialize(
    AvoidanceVelocity3D* self);

DDS_Boolean AvoidanceVelocity3DInitializeEx(
    AvoidanceVelocity3D* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void AvoidanceVelocity3DFinalize(
    AvoidanceVelocity3D* self);

void AvoidanceVelocity3DFinalizeEx(
    AvoidanceVelocity3D* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean AvoidanceVelocity3DCopy(
    AvoidanceVelocity3D* dst,
    const AvoidanceVelocity3D* src);

DDS_Boolean AvoidanceVelocity3DCopyEx(
    AvoidanceVelocity3D* dst,
    const AvoidanceVelocity3D* src,
    ZRMemPool* pool);

void AvoidanceVelocity3DPrintData(
    const AvoidanceVelocity3D* sample);

DDS::TypeCode* AvoidanceVelocity3DGetTypeCode();

// 底层使用函数
AvoidanceVelocity3D* AvoidanceVelocity3DCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void AvoidanceVelocity3DDestroySample(
    ZRMemPool* pool,
    AvoidanceVelocity3D* sample);

DDS_ULong AvoidanceVelocity3DGetSerializedSampleMaxSize();

DDS_ULong AvoidanceVelocity3DGetSerializedSampleSize(
    const AvoidanceVelocity3D* sample,
    DDS_ULong currentAlignment);

DDS_Long AvoidanceVelocity3DSerialize(
    const AvoidanceVelocity3D* sample,
    CDRSerializer* cdr);

DDS_Long AvoidanceVelocity3DDeserialize(
    AvoidanceVelocity3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong AvoidanceVelocity3DGetSerializedKeyMaxSize();

DDS_ULong AvoidanceVelocity3DGetSerializedKeySize(
    const AvoidanceVelocity3D* sample,
    DDS_ULong currentAlignment);

DDS_Long AvoidanceVelocity3DSerializeKey(
    const AvoidanceVelocity3D* sample,
    CDRSerializer* cdr);

DDS_Long AvoidanceVelocity3DDeserializeKey(
    AvoidanceVelocity3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long AvoidanceVelocity3DGetKeyHash(
    const AvoidanceVelocity3D* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean AvoidanceVelocity3DHasKey();

TypeCodeHeader* AvoidanceVelocity3DGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean AvoidanceVelocity3DNoSerializingSupported();

DDS_ULong AvoidanceVelocity3DFixedHeaderLength();

DDS_Long AvoidanceVelocity3DOnSiteDeserialize(CDRDeserializer* cdr,
    AvoidanceVelocity3D* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* AvoidanceVelocity3DLoanSampleBuf(AvoidanceVelocity3D* sample, DDS_Boolean takeBuffer);

void AvoidanceVelocity3DReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long AvoidanceVelocity3DLoanDeserialize(AvoidanceVelocity3D* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
typedef struct AvoidanceCommand
{
    DDS_ULong uav_id; // @ID(0) @Key
    DDS_ULongLong timestamp_ms; // @ID(1)
    DDS_Boolean active; // @ID(2)
    AvoidanceVelocity3D desired_velocity; // @ID(3)
} AvoidanceCommand; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(AvoidanceCommandSeq, AvoidanceCommand);

// 用户使用接口
DDS_Boolean AvoidanceCommandInitialize(
    AvoidanceCommand* self);

DDS_Boolean AvoidanceCommandInitializeEx(
    AvoidanceCommand* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void AvoidanceCommandFinalize(
    AvoidanceCommand* self);

void AvoidanceCommandFinalizeEx(
    AvoidanceCommand* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean AvoidanceCommandCopy(
    AvoidanceCommand* dst,
    const AvoidanceCommand* src);

DDS_Boolean AvoidanceCommandCopyEx(
    AvoidanceCommand* dst,
    const AvoidanceCommand* src,
    ZRMemPool* pool);

void AvoidanceCommandPrintData(
    const AvoidanceCommand* sample);

DDS::TypeCode* AvoidanceCommandGetTypeCode();

// 底层使用函数
AvoidanceCommand* AvoidanceCommandCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void AvoidanceCommandDestroySample(
    ZRMemPool* pool,
    AvoidanceCommand* sample);

DDS_ULong AvoidanceCommandGetSerializedSampleMaxSize();

DDS_ULong AvoidanceCommandGetSerializedSampleSize(
    const AvoidanceCommand* sample,
    DDS_ULong currentAlignment);

DDS_Long AvoidanceCommandSerialize(
    const AvoidanceCommand* sample,
    CDRSerializer* cdr);

DDS_Long AvoidanceCommandDeserialize(
    AvoidanceCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong AvoidanceCommandGetSerializedKeyMaxSize();

DDS_ULong AvoidanceCommandGetSerializedKeySize(
    const AvoidanceCommand* sample,
    DDS_ULong currentAlignment);

DDS_Long AvoidanceCommandSerializeKey(
    const AvoidanceCommand* sample,
    CDRSerializer* cdr);

DDS_Long AvoidanceCommandDeserializeKey(
    AvoidanceCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long AvoidanceCommandGetKeyHash(
    const AvoidanceCommand* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean AvoidanceCommandHasKey();

TypeCodeHeader* AvoidanceCommandGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean AvoidanceCommandNoSerializingSupported();

DDS_ULong AvoidanceCommandFixedHeaderLength();

DDS_Long AvoidanceCommandOnSiteDeserialize(CDRDeserializer* cdr,
    AvoidanceCommand* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* AvoidanceCommandLoanSampleBuf(AvoidanceCommand* sample, DDS_Boolean takeBuffer);

void AvoidanceCommandReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long AvoidanceCommandLoanDeserialize(AvoidanceCommand* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
#endif
