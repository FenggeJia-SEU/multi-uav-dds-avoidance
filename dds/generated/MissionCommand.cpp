/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/
#include "ZRMemPool.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "MissionCommand.h"

#define T MissionCommandType
#define TSeq MissionCommandTypeSeq

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TSeq
#undef T

DDS::TypeCode* MissionCommandTypeGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }

    s_typeCode = DDS::TypeCodeFactory::getInstance().createEnumTC(
        "MissionCommandType",
        32,
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create enum MissionCommandType typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret;
    ret = s_typeCode->addMemberToEnum(0, "MISSION_COMMAND_NONE", 0);
    if (ret < 0)
    {
        printf("add enum member MISSION_COMMAND_NONE failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(1, "MISSION_COMMAND_START", 1);
    if (ret < 0)
    {
        printf("add enum member MISSION_COMMAND_START failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(2, "MISSION_COMMAND_PAUSE", 2);
    if (ret < 0)
    {
        printf("add enum member MISSION_COMMAND_PAUSE failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(3, "MISSION_COMMAND_RESUME", 3);
    if (ret < 0)
    {
        printf("add enum member MISSION_COMMAND_RESUME failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(4, "MISSION_COMMAND_ABORT", 4);
    if (ret < 0)
    {
        printf("add enum member MISSION_COMMAND_ABORT failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(5, "MISSION_COMMAND_RETURN_HOME", 5);
    if (ret < 0)
    {
        printf("add enum member MISSION_COMMAND_RETURN_HOME failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    return s_typeCode;
}

TypeCodeHeader* MissionCommandTypeGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = MissionCommandTypeGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

#define T MissionCommand
#define TSeq MissionCommandSeq
#define TINITIALIZE MissionCommandInitializeEx
#define TFINALIZE MissionCommandFinalizeEx
#define TCOPY MissionCommandCopyEx

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean MissionCommandInitialize(MissionCommand* self)
{
    return MissionCommandInitializeEx(self, NULL, true);
}

void MissionCommandFinalize(MissionCommand* self)
{
    MissionCommandFinalizeEx(self, NULL, true);
}

DDS_Boolean MissionCommandCopy(
    MissionCommand* dst,
    const MissionCommand* src)
{
    return MissionCommandCopyEx(dst, src, NULL);
}

MissionCommand* MissionCommandCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable)
{
    MissionCommand* newSample = (MissionCommand*)ZRMalloc(pool, sizeof(MissionCommand));
    if (newSample == NULL)
    {
        printf("malloc for MissionCommand failed.");
        return NULL;
    }
    if (!MissionCommandInitializeEx(newSample, pool, allocMutable))
    {
        printf("initial Sample failed.");
        MissionCommandDestroySample(pool, newSample);
        return NULL;
    }
    return newSample;
}

void MissionCommandDestroySample(ZRMemPool* pool, MissionCommand* sample)
{
    if (sample == NULL) { return; }
    MissionCommandFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong MissionCommandGetSerializedSampleMaxSize()
{
    return 44;
}

DDS_ULong MissionCommandGetSerializedKeyMaxSize()
{
    return 4;
}

DDS_Long MissionCommandGetKeyHash(
    const MissionCommand* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result)
{
    DDS_Long ret = MissionCommandSerializeKey(sample, cdr);
    if (ret < 0)
    {
        printf("serialize key failed.");
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    ret = CDRSerializeGetKeyHash(cdr, result->value, false);
    if (ret < 0)
    {
        printf("get keyhash failed.");
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    result->valid = true;
    return 0;
}

DDS_Boolean MissionCommandHasKey()
{
    return true;
}

TypeCodeHeader* MissionCommandGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = MissionCommandGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean MissionCommandInitializeEx(
    MissionCommand* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory)
{
    self->target_uav_id = 0;

    self->mission_id = 0;

    self->sequence_number = 0;

    self->timestamp_ms = 0;

    self->valid_until_ms = 0;

    self->command_type = ::MISSION_COMMAND_NONE;

    return true;
}

void MissionCommandFinalizeEx(
    MissionCommand* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers)
{
}

DDS_Boolean MissionCommandCopyEx(
    MissionCommand* dst,
    const MissionCommand* src,
    ZRMemPool* pool)
{
    dst->target_uav_id = src->target_uav_id;
    dst->mission_id = src->mission_id;
    dst->sequence_number = src->sequence_number;
    dst->timestamp_ms = src->timestamp_ms;
    dst->valid_until_ms = src->valid_until_ms;
    dst->command_type = src->command_type;
    return true;
}

void MissionCommandPrintData(const MissionCommand *sample)
{
    if (sample == NULL)
    {
        printf("NULL\n");
        return;
    }
    printf("sample->target_uav_id: %u\n", sample->target_uav_id);
    printf("\n");

    printf("sample->mission_id: %llu\n", sample->mission_id);
    printf("\n");

    printf("sample->sequence_number: %llu\n", sample->sequence_number);
    printf("\n");

    printf("sample->timestamp_ms: %llu\n", sample->timestamp_ms);
    printf("\n");

    printf("sample->valid_until_ms: %llu\n", sample->valid_until_ms);
    printf("\n");

    printf("sample->command_type: %d\n", sample->command_type);
    printf("\n");

}

DDS::TypeCode* MissionCommandGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }
    DDS::TypeCodeFactory &factory = DDS::TypeCodeFactory::getInstance();

    s_typeCode = factory.createStructTC(
        "MissionCommand",
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create struct MissionCommand typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret = 0;
    DDS::TypeCode* memberTc = NULL;
    DDS::TypeCode* eleTc = NULL;

    memberTc = factory.getPrimitiveTC(DDS_TK_UINT);
    if (memberTc == NULL)
    {
        printf("Get Member target_uav_id TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        0,
        0,
        "target_uav_id",
        memberTc,
        true,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_ULONGLONG);
    if (memberTc == NULL)
    {
        printf("Get Member mission_id TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        1,
        1,
        "mission_id",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_ULONGLONG);
    if (memberTc == NULL)
    {
        printf("Get Member sequence_number TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        2,
        2,
        "sequence_number",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_ULONGLONG);
    if (memberTc == NULL)
    {
        printf("Get Member timestamp_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        3,
        3,
        "timestamp_ms",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_ULONGLONG);
    if (memberTc == NULL)
    {
        printf("Get Member valid_until_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        4,
        4,
        "valid_until_ms",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = MissionCommandTypeGetTypeCode();
    if (memberTc == NULL)
    {
        printf("Get Member command_type TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        5,
        5,
        "command_type",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    return s_typeCode;
}

DDS_Long MissionCommandSerialize(const MissionCommand* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->target_uav_id, 4))
    {
        printf("serialize sample->target_uav_id failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->mission_id, 8))
    {
        printf("serialize sample->mission_id failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->sequence_number, 8))
    {
        printf("serialize sample->sequence_number failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->timestamp_ms, 8))
    {
        printf("serialize sample->timestamp_ms failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->valid_until_ms, 8))
    {
        printf("serialize sample->valid_until_ms failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->command_type, 4))
    {
        printf("serialize sample->command_type failed.");
        return -2;
    }

    return 0;
}

DDS_Long MissionCommandDeserialize(
    MissionCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    //has key :last key name:target_uav_id
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->target_uav_id, 4))
    {
        printf("deserialize sample->target_uav_id failed.");
        return -2;
    }
    //last key :target_uav_id has been deserialized
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->mission_id, 8))
    {
        sample->mission_id = 0;
        sample->sequence_number = 0;
        sample->timestamp_ms = 0;
        sample->valid_until_ms = 0;
        sample->command_type = ::MISSION_COMMAND_NONE;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->sequence_number, 8))
    {
        sample->sequence_number = 0;
        sample->timestamp_ms = 0;
        sample->valid_until_ms = 0;
        sample->command_type = ::MISSION_COMMAND_NONE;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->timestamp_ms, 8))
    {
        sample->timestamp_ms = 0;
        sample->valid_until_ms = 0;
        sample->command_type = ::MISSION_COMMAND_NONE;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->valid_until_ms, 8))
    {
        sample->valid_until_ms = 0;
        sample->command_type = ::MISSION_COMMAND_NONE;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->command_type, 4))
    {
        sample->command_type = ::MISSION_COMMAND_NONE;
        return 0;
    }
    return 0;
}

DDS_ULong MissionCommandGetSerializedSampleSize(const MissionCommand* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    return currentAlignment - initialAlignment;
}

DDS_Long MissionCommandSerializeKey(const MissionCommand* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->target_uav_id, 4))
    {
        printf("serialize sample->target_uav_id failed.");
        return -2;
    }

    return 0;
}

DDS_Long MissionCommandDeserializeKey(
    MissionCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->target_uav_id, 4))
    {
        printf("deserialize sample->target_uav_id failed.");
        return -2;
    }

    return 0;
}

DDS_ULong MissionCommandGetSerializedKeySize(const MissionCommand* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    return currentAlignment - initialAlignment;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* MissionCommandLoanSampleBuf(MissionCommand* sample, DDS_Boolean takeBuffer)
{
    return NULL;
}

void MissionCommandReturnSampleBuf(DDS_Char* sampleBuf)
{
    ;
}

DDS_Long MissionCommandLoanDeserialize(MissionCommand* sampleBuf,
    CDRDeserializer* cdr,
    DDS_ULong curIndex,
    DDS_ULong totalNum,
    DDS_Char* base,
    DDS_ULong offset,
    DDS_ULong space,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

#endif /*_ZRDDS_INCLUDE_NO_SERIALIZE_MODE*/

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Long MissionCommandOnSiteDeserialize(CDRDeserializer* cdr,
    MissionCommand* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

DDS_Boolean MissionCommandNoSerializingSupported()
{
    return false;
}

DDS_ULong MissionCommandFixedHeaderLength()
{
    return 0;
}

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/
