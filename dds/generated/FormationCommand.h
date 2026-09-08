#ifndef FormationCommand_H_
#define FormationCommand_H_

// ZRDDS 2.5 scalar binding adapted from the checked-in MissionCommand binding.
// Wire contract: dds/idl/FormationCommand.idl.
#include "OsResource.h"
#include "ZRSequence.h"
#include "TypeCode.h"
#include "CDRStream.h"
#include "ZRDDSCppWrapper.h"
#include "ZRBuiltinTypes.h"

typedef struct ZRMemPool ZRMemPool;


typedef struct FormationCommand
{
    DDS_ULong target_uav_id; // @ID(0) @Key
    DDS_ULong leader_uav_id; // @ID(1)
    DDS_ULongLong sequence_number; // @ID(2)
    DDS_ULongLong timestamp_ms; // @ID(3)
    DDS_ULongLong valid_until_ms; // @ID(4)
    DDS_Boolean active; // @ID(5)
    DDS_Double offset_east_m; // @ID(6)
    DDS_Double offset_north_m; // @ID(7)
    DDS_Double offset_up_m; // @ID(8)
    DDS_Double max_speed_mps; // @ID(9)
} FormationCommand; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(FormationCommandSeq, FormationCommand);

// 用户使用接口
DDS_Boolean FormationCommandInitialize(
    FormationCommand* self);

DDS_Boolean FormationCommandInitializeEx(
    FormationCommand* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void FormationCommandFinalize(
    FormationCommand* self);

void FormationCommandFinalizeEx(
    FormationCommand* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean FormationCommandCopy(
    FormationCommand* dst,
    const FormationCommand* src);

DDS_Boolean FormationCommandCopyEx(
    FormationCommand* dst,
    const FormationCommand* src,
    ZRMemPool* pool);

void FormationCommandPrintData(
    const FormationCommand* sample);

DDS::TypeCode* FormationCommandGetTypeCode();

// 底层使用函数
FormationCommand* FormationCommandCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void FormationCommandDestroySample(
    ZRMemPool* pool,
    FormationCommand* sample);

DDS_ULong FormationCommandGetSerializedSampleMaxSize();

DDS_ULong FormationCommandGetSerializedSampleSize(
    const FormationCommand* sample,
    DDS_ULong currentAlignment);

DDS_Long FormationCommandSerialize(
    const FormationCommand* sample,
    CDRSerializer* cdr);

DDS_Long FormationCommandDeserialize(
    FormationCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong FormationCommandGetSerializedKeyMaxSize();

DDS_ULong FormationCommandGetSerializedKeySize(
    const FormationCommand* sample,
    DDS_ULong currentAlignment);

DDS_Long FormationCommandSerializeKey(
    const FormationCommand* sample,
    CDRSerializer* cdr);

DDS_Long FormationCommandDeserializeKey(
    FormationCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long FormationCommandGetKeyHash(
    const FormationCommand* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean FormationCommandHasKey();

TypeCodeHeader* FormationCommandGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean FormationCommandNoSerializingSupported();

DDS_ULong FormationCommandFixedHeaderLength();

DDS_Long FormationCommandOnSiteDeserialize(CDRDeserializer* cdr,
    FormationCommand* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* FormationCommandLoanSampleBuf(FormationCommand* sample, DDS_Boolean takeBuffer);

void FormationCommandReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long FormationCommandLoanDeserialize(FormationCommand* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
#endif
