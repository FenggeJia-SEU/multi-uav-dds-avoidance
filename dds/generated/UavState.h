#ifndef UavState_H_
#define UavState_H_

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


typedef struct Position3D
{
    DDS_Double east_m; // @ID(0)
    DDS_Double north_m; // @ID(1)
    DDS_Double up_m; // @ID(2)
} Position3D; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(Position3DSeq, Position3D);

// 用户使用接口
DDS_Boolean Position3DInitialize(
    Position3D* self);

DDS_Boolean Position3DInitializeEx(
    Position3D* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void Position3DFinalize(
    Position3D* self);

void Position3DFinalizeEx(
    Position3D* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean Position3DCopy(
    Position3D* dst,
    const Position3D* src);

DDS_Boolean Position3DCopyEx(
    Position3D* dst,
    const Position3D* src,
    ZRMemPool* pool);

void Position3DPrintData(
    const Position3D* sample);

DDS::TypeCode* Position3DGetTypeCode();

// 底层使用函数
Position3D* Position3DCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void Position3DDestroySample(
    ZRMemPool* pool,
    Position3D* sample);

DDS_ULong Position3DGetSerializedSampleMaxSize();

DDS_ULong Position3DGetSerializedSampleSize(
    const Position3D* sample,
    DDS_ULong currentAlignment);

DDS_Long Position3DSerialize(
    const Position3D* sample,
    CDRSerializer* cdr);

DDS_Long Position3DDeserialize(
    Position3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong Position3DGetSerializedKeyMaxSize();

DDS_ULong Position3DGetSerializedKeySize(
    const Position3D* sample,
    DDS_ULong currentAlignment);

DDS_Long Position3DSerializeKey(
    const Position3D* sample,
    CDRSerializer* cdr);

DDS_Long Position3DDeserializeKey(
    Position3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long Position3DGetKeyHash(
    const Position3D* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean Position3DHasKey();

TypeCodeHeader* Position3DGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean Position3DNoSerializingSupported();

DDS_ULong Position3DFixedHeaderLength();

DDS_Long Position3DOnSiteDeserialize(CDRDeserializer* cdr,
    Position3D* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* Position3DLoanSampleBuf(Position3D* sample, DDS_Boolean takeBuffer);

void Position3DReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long Position3DLoanDeserialize(Position3D* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
typedef struct Velocity3D
{
    DDS_Double east_mps; // @ID(0)
    DDS_Double north_mps; // @ID(1)
    DDS_Double up_mps; // @ID(2)
} Velocity3D; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(Velocity3DSeq, Velocity3D);

// 用户使用接口
DDS_Boolean Velocity3DInitialize(
    Velocity3D* self);

DDS_Boolean Velocity3DInitializeEx(
    Velocity3D* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void Velocity3DFinalize(
    Velocity3D* self);

void Velocity3DFinalizeEx(
    Velocity3D* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean Velocity3DCopy(
    Velocity3D* dst,
    const Velocity3D* src);

DDS_Boolean Velocity3DCopyEx(
    Velocity3D* dst,
    const Velocity3D* src,
    ZRMemPool* pool);

void Velocity3DPrintData(
    const Velocity3D* sample);

DDS::TypeCode* Velocity3DGetTypeCode();

// 底层使用函数
Velocity3D* Velocity3DCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void Velocity3DDestroySample(
    ZRMemPool* pool,
    Velocity3D* sample);

DDS_ULong Velocity3DGetSerializedSampleMaxSize();

DDS_ULong Velocity3DGetSerializedSampleSize(
    const Velocity3D* sample,
    DDS_ULong currentAlignment);

DDS_Long Velocity3DSerialize(
    const Velocity3D* sample,
    CDRSerializer* cdr);

DDS_Long Velocity3DDeserialize(
    Velocity3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong Velocity3DGetSerializedKeyMaxSize();

DDS_ULong Velocity3DGetSerializedKeySize(
    const Velocity3D* sample,
    DDS_ULong currentAlignment);

DDS_Long Velocity3DSerializeKey(
    const Velocity3D* sample,
    CDRSerializer* cdr);

DDS_Long Velocity3DDeserializeKey(
    Velocity3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long Velocity3DGetKeyHash(
    const Velocity3D* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean Velocity3DHasKey();

TypeCodeHeader* Velocity3DGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean Velocity3DNoSerializingSupported();

DDS_ULong Velocity3DFixedHeaderLength();

DDS_Long Velocity3DOnSiteDeserialize(CDRDeserializer* cdr,
    Velocity3D* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* Velocity3DLoanSampleBuf(Velocity3D* sample, DDS_Boolean takeBuffer);

void Velocity3DReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long Velocity3DLoanDeserialize(Velocity3D* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
typedef struct UavState
{
    DDS_ULong uav_id; // @ID(0) @Key
    DDS_ULongLong timestamp_ms; // @ID(1)
    Position3D position; // @ID(2)
    Velocity3D velocity; // @ID(3)
} UavState; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(UavStateSeq, UavState);

// 用户使用接口
DDS_Boolean UavStateInitialize(
    UavState* self);

DDS_Boolean UavStateInitializeEx(
    UavState* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void UavStateFinalize(
    UavState* self);

void UavStateFinalizeEx(
    UavState* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean UavStateCopy(
    UavState* dst,
    const UavState* src);

DDS_Boolean UavStateCopyEx(
    UavState* dst,
    const UavState* src,
    ZRMemPool* pool);

void UavStatePrintData(
    const UavState* sample);

DDS::TypeCode* UavStateGetTypeCode();

// 底层使用函数
UavState* UavStateCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void UavStateDestroySample(
    ZRMemPool* pool,
    UavState* sample);

DDS_ULong UavStateGetSerializedSampleMaxSize();

DDS_ULong UavStateGetSerializedSampleSize(
    const UavState* sample,
    DDS_ULong currentAlignment);

DDS_Long UavStateSerialize(
    const UavState* sample,
    CDRSerializer* cdr);

DDS_Long UavStateDeserialize(
    UavState* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong UavStateGetSerializedKeyMaxSize();

DDS_ULong UavStateGetSerializedKeySize(
    const UavState* sample,
    DDS_ULong currentAlignment);

DDS_Long UavStateSerializeKey(
    const UavState* sample,
    CDRSerializer* cdr);

DDS_Long UavStateDeserializeKey(
    UavState* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long UavStateGetKeyHash(
    const UavState* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean UavStateHasKey();

TypeCodeHeader* UavStateGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean UavStateNoSerializingSupported();

DDS_ULong UavStateFixedHeaderLength();

DDS_Long UavStateOnSiteDeserialize(CDRDeserializer* cdr,
    UavState* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* UavStateLoanSampleBuf(UavState* sample, DDS_Boolean takeBuffer);

void UavStateReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long UavStateLoanDeserialize(UavState* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
#endif
