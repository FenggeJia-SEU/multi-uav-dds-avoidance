#ifndef MissionCommand_H_
#define MissionCommand_H_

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


typedef enum MissionCommandType
{
    MISSION_COMMAND_NONE = 0,
    MISSION_COMMAND_START = 1,
    MISSION_COMMAND_PAUSE = 2,
    MISSION_COMMAND_RESUME = 3,
    MISSION_COMMAND_ABORT = 4,
    MISSION_COMMAND_RETURN_HOME = 5
} MissionCommandType;// @BitBound(32)

DDS_USER_SEQUENCE_CPP(MissionCommandTypeSeq, MissionCommandType);

DDS::TypeCode* MissionCommandTypeGetTypeCode();

TypeCodeHeader* MissionCommandTypeGetInnerTypeCode();

typedef struct MissionCommand
{
    DDS_ULong target_uav_id; // @ID(0) @Key
    DDS_ULongLong mission_id; // @ID(1)
    DDS_ULongLong sequence_number; // @ID(2)
    DDS_ULongLong timestamp_ms; // @ID(3)
    DDS_ULongLong valid_until_ms; // @ID(4)
    MissionCommandType command_type; // @ID(5)
} MissionCommand; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(MissionCommandSeq, MissionCommand);

// 用户使用接口
DDS_Boolean MissionCommandInitialize(
    MissionCommand* self);

DDS_Boolean MissionCommandInitializeEx(
    MissionCommand* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory);

void MissionCommandFinalize(
    MissionCommand* self);

void MissionCommandFinalizeEx(
    MissionCommand* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers);

DDS_Boolean MissionCommandCopy(
    MissionCommand* dst,
    const MissionCommand* src);

DDS_Boolean MissionCommandCopyEx(
    MissionCommand* dst,
    const MissionCommand* src,
    ZRMemPool* pool);

void MissionCommandPrintData(
    const MissionCommand* sample);

DDS::TypeCode* MissionCommandGetTypeCode();

// 底层使用函数
MissionCommand* MissionCommandCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable);

void MissionCommandDestroySample(
    ZRMemPool* pool,
    MissionCommand* sample);

DDS_ULong MissionCommandGetSerializedSampleMaxSize();

DDS_ULong MissionCommandGetSerializedSampleSize(
    const MissionCommand* sample,
    DDS_ULong currentAlignment);

DDS_Long MissionCommandSerialize(
    const MissionCommand* sample,
    CDRSerializer* cdr);

DDS_Long MissionCommandDeserialize(
    MissionCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_ULong MissionCommandGetSerializedKeyMaxSize();

DDS_ULong MissionCommandGetSerializedKeySize(
    const MissionCommand* sample,
    DDS_ULong currentAlignment);

DDS_Long MissionCommandSerializeKey(
    const MissionCommand* sample,
    CDRSerializer* cdr);

DDS_Long MissionCommandDeserializeKey(
    MissionCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool);

DDS_Long MissionCommandGetKeyHash(
    const MissionCommand* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result);

DDS_Boolean MissionCommandHasKey();

TypeCodeHeader* MissionCommandGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean MissionCommandNoSerializingSupported();

DDS_ULong MissionCommandFixedHeaderLength();

DDS_Long MissionCommandOnSiteDeserialize(CDRDeserializer* cdr,
    MissionCommand* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* MissionCommandLoanSampleBuf(MissionCommand* sample, DDS_Boolean takeBuffer);

void MissionCommandReturnSampleBuf(DDS_Char* sampleBuf);

DDS_Long MissionCommandLoanDeserialize(MissionCommand* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen);

#endif/*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/
#endif
