/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/
#include "ZRMemPool.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "SystemStatus.h"

#define T SystemHealthLevel
#define TSeq SystemHealthLevelSeq

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TSeq
#undef T

DDS::TypeCode* SystemHealthLevelGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }

    s_typeCode = DDS::TypeCodeFactory::getInstance().createEnumTC(
        "SystemHealthLevel",
        32,
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create enum SystemHealthLevel typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret;
    ret = s_typeCode->addMemberToEnum(0, "SYSTEM_HEALTH_UNKNOWN", 0);
    if (ret < 0)
    {
        printf("add enum member SYSTEM_HEALTH_UNKNOWN failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(1, "SYSTEM_HEALTH_HEALTHY", 1);
    if (ret < 0)
    {
        printf("add enum member SYSTEM_HEALTH_HEALTHY failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(2, "SYSTEM_HEALTH_DEGRADED", 2);
    if (ret < 0)
    {
        printf("add enum member SYSTEM_HEALTH_DEGRADED failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(3, "SYSTEM_HEALTH_CRITICAL", 3);
    if (ret < 0)
    {
        printf("add enum member SYSTEM_HEALTH_CRITICAL failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    return s_typeCode;
}

TypeCodeHeader* SystemHealthLevelGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = SystemHealthLevelGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

#define T SystemStatus
#define TSeq SystemStatusSeq
#define TINITIALIZE SystemStatusInitializeEx
#define TFINALIZE SystemStatusFinalizeEx
#define TCOPY SystemStatusCopyEx

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean SystemStatusInitialize(SystemStatus* self)
{
    return SystemStatusInitializeEx(self, NULL, true);
}

void SystemStatusFinalize(SystemStatus* self)
{
    SystemStatusFinalizeEx(self, NULL, true);
}

DDS_Boolean SystemStatusCopy(
    SystemStatus* dst,
    const SystemStatus* src)
{
    return SystemStatusCopyEx(dst, src, NULL);
}

SystemStatus* SystemStatusCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable)
{
    SystemStatus* newSample = (SystemStatus*)ZRMalloc(pool, sizeof(SystemStatus));
    if (newSample == NULL)
    {
        printf("malloc for SystemStatus failed.");
        return NULL;
    }
    if (!SystemStatusInitializeEx(newSample, pool, allocMutable))
    {
        printf("initial Sample failed.");
        SystemStatusDestroySample(pool, newSample);
        return NULL;
    }
    return newSample;
}

void SystemStatusDestroySample(ZRMemPool* pool, SystemStatus* sample)
{
    if (sample == NULL) { return; }
    SystemStatusFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong SystemStatusGetSerializedSampleMaxSize()
{
    return 64;
}

DDS_ULong SystemStatusGetSerializedKeyMaxSize()
{
    return 4;
}

DDS_Long SystemStatusGetKeyHash(
    const SystemStatus* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result)
{
    DDS_Long ret = SystemStatusSerializeKey(sample, cdr);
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

DDS_Boolean SystemStatusHasKey()
{
    return true;
}

TypeCodeHeader* SystemStatusGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = SystemStatusGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean SystemStatusInitializeEx(
    SystemStatus* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory)
{
    self->reporter_id = 0;

    self->sequence_number = 0;

    self->timestamp_ms = 0;

    self->health_level = ::SYSTEM_HEALTH_UNKNOWN;

    self->experiment_running = 0;

    self->communication_healthy = 0;

    self->active_uav_count = 0;

    self->stale_uav_count = 0;

    self->dropped_state_count = 0;

    self->max_state_age_ms = 0;

    self->max_compute_time_ms = 0;

    return true;
}

void SystemStatusFinalizeEx(
    SystemStatus* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers)
{
}

DDS_Boolean SystemStatusCopyEx(
    SystemStatus* dst,
    const SystemStatus* src,
    ZRMemPool* pool)
{
    dst->reporter_id = src->reporter_id;
    dst->sequence_number = src->sequence_number;
    dst->timestamp_ms = src->timestamp_ms;
    dst->health_level = src->health_level;
    dst->experiment_running = src->experiment_running;
    dst->communication_healthy = src->communication_healthy;
    dst->active_uav_count = src->active_uav_count;
    dst->stale_uav_count = src->stale_uav_count;
    dst->dropped_state_count = src->dropped_state_count;
    dst->max_state_age_ms = src->max_state_age_ms;
    dst->max_compute_time_ms = src->max_compute_time_ms;
    return true;
}

void SystemStatusPrintData(const SystemStatus *sample)
{
    if (sample == NULL)
    {
        printf("NULL\n");
        return;
    }
    printf("sample->reporter_id: %u\n", sample->reporter_id);
    printf("\n");

    printf("sample->sequence_number: %llu\n", sample->sequence_number);
    printf("\n");

    printf("sample->timestamp_ms: %llu\n", sample->timestamp_ms);
    printf("\n");

    printf("sample->health_level: %d\n", sample->health_level);
    printf("\n");

    printf("sample->experiment_running: %d\n", sample->experiment_running);
    printf("\n");

    printf("sample->communication_healthy: %d\n", sample->communication_healthy);
    printf("\n");

    printf("sample->active_uav_count: %u\n", sample->active_uav_count);
    printf("\n");

    printf("sample->stale_uav_count: %u\n", sample->stale_uav_count);
    printf("\n");

    printf("sample->dropped_state_count: %llu\n", sample->dropped_state_count);
    printf("\n");

    printf("sample->max_state_age_ms: %llu\n", sample->max_state_age_ms);
    printf("\n");

    printf("sample->max_compute_time_ms: %lf\n", sample->max_compute_time_ms);
    printf("\n");

}

DDS::TypeCode* SystemStatusGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }
    DDS::TypeCodeFactory &factory = DDS::TypeCodeFactory::getInstance();

    s_typeCode = factory.createStructTC(
        "SystemStatus",
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create struct SystemStatus typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret = 0;
    DDS::TypeCode* memberTc = NULL;
    DDS::TypeCode* eleTc = NULL;

    memberTc = factory.getPrimitiveTC(DDS_TK_UINT);
    if (memberTc == NULL)
    {
        printf("Get Member reporter_id TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        0,
        0,
        "reporter_id",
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
        printf("Get Member sequence_number TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        1,
        1,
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
        2,
        2,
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

    memberTc = SystemHealthLevelGetTypeCode();
    if (memberTc == NULL)
    {
        printf("Get Member health_level TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        3,
        3,
        "health_level",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_BOOLEAN);
    if (memberTc == NULL)
    {
        printf("Get Member experiment_running TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        4,
        4,
        "experiment_running",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_BOOLEAN);
    if (memberTc == NULL)
    {
        printf("Get Member communication_healthy TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        5,
        5,
        "communication_healthy",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_UINT);
    if (memberTc == NULL)
    {
        printf("Get Member active_uav_count TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        6,
        6,
        "active_uav_count",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_UINT);
    if (memberTc == NULL)
    {
        printf("Get Member stale_uav_count TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        7,
        7,
        "stale_uav_count",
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
        printf("Get Member dropped_state_count TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        8,
        8,
        "dropped_state_count",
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
        printf("Get Member max_state_age_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        9,
        9,
        "max_state_age_ms",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = factory.getPrimitiveTC(DDS_TK_DOUBLE);
    if (memberTc == NULL)
    {
        printf("Get Member max_compute_time_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        10,
        10,
        "max_compute_time_ms",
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

DDS_Long SystemStatusSerialize(const SystemStatus* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->reporter_id, 4))
    {
        printf("serialize sample->reporter_id failed.");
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

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->health_level, 4))
    {
        printf("serialize sample->health_level failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->experiment_running, 1))
    {
        printf("serialize sample->experiment_running failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->communication_healthy, 1))
    {
        printf("serialize sample->communication_healthy failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->active_uav_count, 4))
    {
        printf("serialize sample->active_uav_count failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->stale_uav_count, 4))
    {
        printf("serialize sample->stale_uav_count failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->dropped_state_count, 8))
    {
        printf("serialize sample->dropped_state_count failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->max_state_age_ms, 8))
    {
        printf("serialize sample->max_state_age_ms failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->max_compute_time_ms, 8))
    {
        printf("serialize sample->max_compute_time_ms failed.");
        return -2;
    }

    return 0;
}

DDS_Long SystemStatusDeserialize(
    SystemStatus* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    //has key :last key name:reporter_id
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->reporter_id, 4))
    {
        printf("deserialize sample->reporter_id failed.");
        return -2;
    }
    //last key :reporter_id has been deserialized
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->sequence_number, 8))
    {
        sample->sequence_number = 0;
        sample->timestamp_ms = 0;
        sample->health_level = ::SYSTEM_HEALTH_UNKNOWN;
        sample->experiment_running = 0;
        sample->communication_healthy = 0;
        sample->active_uav_count = 0;
        sample->stale_uav_count = 0;
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->timestamp_ms, 8))
    {
        sample->timestamp_ms = 0;
        sample->health_level = ::SYSTEM_HEALTH_UNKNOWN;
        sample->experiment_running = 0;
        sample->communication_healthy = 0;
        sample->active_uav_count = 0;
        sample->stale_uav_count = 0;
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->health_level, 4))
    {
        sample->health_level = ::SYSTEM_HEALTH_UNKNOWN;
        sample->experiment_running = 0;
        sample->communication_healthy = 0;
        sample->active_uav_count = 0;
        sample->stale_uav_count = 0;
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->experiment_running, 1))
    {
        sample->experiment_running = 0;
        sample->communication_healthy = 0;
        sample->active_uav_count = 0;
        sample->stale_uav_count = 0;
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->communication_healthy, 1))
    {
        sample->communication_healthy = 0;
        sample->active_uav_count = 0;
        sample->stale_uav_count = 0;
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->active_uav_count, 4))
    {
        sample->active_uav_count = 0;
        sample->stale_uav_count = 0;
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->stale_uav_count, 4))
    {
        sample->stale_uav_count = 0;
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->dropped_state_count, 8))
    {
        sample->dropped_state_count = 0;
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->max_state_age_ms, 8))
    {
        sample->max_state_age_ms = 0;
        sample->max_compute_time_ms = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->max_compute_time_ms, 8))
    {
        sample->max_compute_time_ms = 0;
        return 0;
    }
    return 0;
}

DDS_ULong SystemStatusGetSerializedSampleSize(const SystemStatus* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(1, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(1, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    return currentAlignment - initialAlignment;
}

DDS_Long SystemStatusSerializeKey(const SystemStatus* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->reporter_id, 4))
    {
        printf("serialize sample->reporter_id failed.");
        return -2;
    }

    return 0;
}

DDS_Long SystemStatusDeserializeKey(
    SystemStatus* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->reporter_id, 4))
    {
        printf("deserialize sample->reporter_id failed.");
        return -2;
    }

    return 0;
}

DDS_ULong SystemStatusGetSerializedKeySize(const SystemStatus* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    return currentAlignment - initialAlignment;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* SystemStatusLoanSampleBuf(SystemStatus* sample, DDS_Boolean takeBuffer)
{
    return NULL;
}

void SystemStatusReturnSampleBuf(DDS_Char* sampleBuf)
{
    ;
}

DDS_Long SystemStatusLoanDeserialize(SystemStatus* sampleBuf,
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
DDS_Long SystemStatusOnSiteDeserialize(CDRDeserializer* cdr,
    SystemStatus* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

DDS_Boolean SystemStatusNoSerializingSupported()
{
    return false;
}

DDS_ULong SystemStatusFixedHeaderLength()
{
    return 0;
}

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/
