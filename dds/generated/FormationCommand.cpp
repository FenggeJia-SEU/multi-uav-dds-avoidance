// ZRDDS 2.5 scalar binding adapted from the checked-in MissionCommand binding.
// Wire contract: dds/idl/FormationCommand.idl.
#include "ZRMemPool.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "FormationCommand.h"

#define T FormationCommand
#define TSeq FormationCommandSeq
#define TINITIALIZE FormationCommandInitializeEx
#define TFINALIZE FormationCommandFinalizeEx
#define TCOPY FormationCommandCopyEx

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean FormationCommandInitialize(FormationCommand* self)
{
    return FormationCommandInitializeEx(self, NULL, true);
}

void FormationCommandFinalize(FormationCommand* self)
{
    FormationCommandFinalizeEx(self, NULL, true);
}

DDS_Boolean FormationCommandCopy(
    FormationCommand* dst,
    const FormationCommand* src)
{
    return FormationCommandCopyEx(dst, src, NULL);
}

FormationCommand* FormationCommandCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable)
{
    FormationCommand* newSample = (FormationCommand*)ZRMalloc(pool, sizeof(FormationCommand));
    if (newSample == NULL)
    {
        printf("malloc for FormationCommand failed.");
        return NULL;
    }
    if (!FormationCommandInitializeEx(newSample, pool, allocMutable))
    {
        printf("initial Sample failed.");
        FormationCommandDestroySample(pool, newSample);
        return NULL;
    }
    return newSample;
}

void FormationCommandDestroySample(ZRMemPool* pool, FormationCommand* sample)
{
    if (sample == NULL) { return; }
    FormationCommandFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong FormationCommandGetSerializedSampleMaxSize()
{
    return 72;
}

DDS_ULong FormationCommandGetSerializedKeyMaxSize()
{
    return 4;
}

DDS_Long FormationCommandGetKeyHash(
    const FormationCommand* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result)
{
    DDS_Long ret = FormationCommandSerializeKey(sample, cdr);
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

DDS_Boolean FormationCommandHasKey()
{
    return true;
}

TypeCodeHeader* FormationCommandGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = FormationCommandGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean FormationCommandInitializeEx(
    FormationCommand* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory)
{
    self->target_uav_id = 0;
    self->leader_uav_id = 0;
    self->sequence_number = 0;
    self->timestamp_ms = 0;
    self->valid_until_ms = 0;
    self->active = 0;
    self->offset_east_m = 0;
    self->offset_north_m = 0;
    self->offset_up_m = 0;
    self->max_speed_mps = 0;
    return true;
}

void FormationCommandFinalizeEx(
    FormationCommand* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers)
{
}

DDS_Boolean FormationCommandCopyEx(
    FormationCommand* dst,
    const FormationCommand* src,
    ZRMemPool* pool)
{
    dst->target_uav_id = src->target_uav_id;
    dst->leader_uav_id = src->leader_uav_id;
    dst->sequence_number = src->sequence_number;
    dst->timestamp_ms = src->timestamp_ms;
    dst->valid_until_ms = src->valid_until_ms;
    dst->active = src->active;
    dst->offset_east_m = src->offset_east_m;
    dst->offset_north_m = src->offset_north_m;
    dst->offset_up_m = src->offset_up_m;
    dst->max_speed_mps = src->max_speed_mps;
    return true;
}

void FormationCommandPrintData(const FormationCommand *sample)
{
    if (sample != NULL) printf("FormationCommand target=%u leader=%u\n",
        static_cast<unsigned>(sample->target_uav_id), static_cast<unsigned>(sample->leader_uav_id));
}

DDS::TypeCode* FormationCommandGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) return s_typeCode;
    DDS::TypeCodeFactory& factory = DDS::TypeCodeFactory::getInstance();
    s_typeCode = factory.createStructTC("FormationCommand", DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL) return NULL;
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_UINT);
        if (member == NULL || s_typeCode->addMemberToStruct(0, 0, "target_uav_id", member, true, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_UINT);
        if (member == NULL || s_typeCode->addMemberToStruct(1, 1, "leader_uav_id", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_ULONGLONG);
        if (member == NULL || s_typeCode->addMemberToStruct(2, 2, "sequence_number", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_ULONGLONG);
        if (member == NULL || s_typeCode->addMemberToStruct(3, 3, "timestamp_ms", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_ULONGLONG);
        if (member == NULL || s_typeCode->addMemberToStruct(4, 4, "valid_until_ms", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_BOOLEAN);
        if (member == NULL || s_typeCode->addMemberToStruct(5, 5, "active", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_DOUBLE);
        if (member == NULL || s_typeCode->addMemberToStruct(6, 6, "offset_east_m", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_DOUBLE);
        if (member == NULL || s_typeCode->addMemberToStruct(7, 7, "offset_north_m", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_DOUBLE);
        if (member == NULL || s_typeCode->addMemberToStruct(8, 8, "offset_up_m", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    {
        DDS::TypeCode* member = factory.getPrimitiveTC(DDS_TK_DOUBLE);
        if (member == NULL || s_typeCode->addMemberToStruct(9, 9, "max_speed_mps", member, false, false) < 0) {
            factory.deleteTC(s_typeCode); s_typeCode = NULL; return NULL;
        }
    }
    return s_typeCode;
}

DDS_Long FormationCommandSerialize(const FormationCommand* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->target_uav_id, 4)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->leader_uav_id, 4)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->sequence_number, 8)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->timestamp_ms, 8)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->valid_until_ms, 8)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->active, 1)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->offset_east_m, 8)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->offset_north_m, 8)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->offset_up_m, 8)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->max_speed_mps, 8)) return -2;
    return 0;
}

DDS_Long FormationCommandDeserialize(
    FormationCommand* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    // Match the checked-in ZRDDS generator contract (see MissionCommand):
    // the key is required; an absent non-key tail is defaulted successfully.
    // Missing payload fields must not make a key-only lifecycle sample fail.
    // max_speed_mps remains zero for every incomplete payload, so the business
    // validator still rejects it as an executable formation lease.
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->target_uav_id, 4))
    {
        return -2;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->leader_uav_id, 4))
    {
        sample->leader_uav_id = 0;
        sample->sequence_number = 0;
        sample->timestamp_ms = 0;
        sample->valid_until_ms = 0;
        sample->active = 0;
        sample->offset_east_m = 0;
        sample->offset_north_m = 0;
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->sequence_number, 8))
    {
        sample->sequence_number = 0;
        sample->timestamp_ms = 0;
        sample->valid_until_ms = 0;
        sample->active = 0;
        sample->offset_east_m = 0;
        sample->offset_north_m = 0;
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->timestamp_ms, 8))
    {
        sample->timestamp_ms = 0;
        sample->valid_until_ms = 0;
        sample->active = 0;
        sample->offset_east_m = 0;
        sample->offset_north_m = 0;
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->valid_until_ms, 8))
    {
        sample->valid_until_ms = 0;
        sample->active = 0;
        sample->offset_east_m = 0;
        sample->offset_north_m = 0;
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->active, 1))
    {
        sample->active = 0;
        sample->offset_east_m = 0;
        sample->offset_north_m = 0;
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->offset_east_m, 8))
    {
        sample->offset_east_m = 0;
        sample->offset_north_m = 0;
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->offset_north_m, 8))
    {
        sample->offset_north_m = 0;
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->offset_up_m, 8))
    {
        sample->offset_up_m = 0;
        sample->max_speed_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->max_speed_mps, 8))
    {
        sample->max_speed_mps = 0;
        return 0;
    }
    return 0;
}

DDS_ULong FormationCommandGetSerializedSampleSize(const FormationCommand* sample, DDS_ULong currentAlignment)
{
    const DDS_ULong initial = currentAlignment;
    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(1, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);
    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);
    return currentAlignment - initial;
}

DDS_Long FormationCommandSerializeKey(const FormationCommand* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->target_uav_id, 4))
    {
        printf("serialize sample->target_uav_id failed.");
        return -2;
    }

    return 0;
}

DDS_Long FormationCommandDeserializeKey(
    FormationCommand* sample,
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

DDS_ULong FormationCommandGetSerializedKeySize(const FormationCommand* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    return currentAlignment - initialAlignment;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* FormationCommandLoanSampleBuf(FormationCommand* sample, DDS_Boolean takeBuffer)
{
    return NULL;
}

void FormationCommandReturnSampleBuf(DDS_Char* sampleBuf)
{
    ;
}

DDS_Long FormationCommandLoanDeserialize(FormationCommand* sampleBuf,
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
DDS_Long FormationCommandOnSiteDeserialize(CDRDeserializer* cdr,
    FormationCommand* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

DDS_Boolean FormationCommandNoSerializingSupported()
{
    return false;
}

DDS_ULong FormationCommandFixedHeaderLength()
{
    return 0;
}

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/
