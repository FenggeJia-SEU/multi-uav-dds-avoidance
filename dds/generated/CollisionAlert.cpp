/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/
#include "ZRMemPool.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "CollisionAlert.h"

#define T CollisionRiskLevel
#define TSeq CollisionRiskLevelSeq

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TSeq
#undef T

DDS::TypeCode* CollisionRiskLevelGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }

    s_typeCode = DDS::TypeCodeFactory::getInstance().createEnumTC(
        "CollisionRiskLevel",
        32,
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create enum CollisionRiskLevel typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret;
    ret = s_typeCode->addMemberToEnum(0, "COLLISION_RISK_NONE", 0);
    if (ret < 0)
    {
        printf("add enum member COLLISION_RISK_NONE failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(1, "COLLISION_RISK_WARNING", 1);
    if (ret < 0)
    {
        printf("add enum member COLLISION_RISK_WARNING failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToEnum(2, "COLLISION_RISK_CRITICAL", 2);
    if (ret < 0)
    {
        printf("add enum member COLLISION_RISK_CRITICAL failed(%d).", ret);
        DDS::TypeCodeFactory::getInstance().deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    return s_typeCode;
}

TypeCodeHeader* CollisionRiskLevelGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = CollisionRiskLevelGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

#define T CollisionAlert
#define TSeq CollisionAlertSeq
#define TINITIALIZE CollisionAlertInitializeEx
#define TFINALIZE CollisionAlertFinalizeEx
#define TCOPY CollisionAlertCopyEx

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean CollisionAlertInitialize(CollisionAlert* self)
{
    return CollisionAlertInitializeEx(self, NULL, true);
}

void CollisionAlertFinalize(CollisionAlert* self)
{
    CollisionAlertFinalizeEx(self, NULL, true);
}

DDS_Boolean CollisionAlertCopy(
    CollisionAlert* dst,
    const CollisionAlert* src)
{
    return CollisionAlertCopyEx(dst, src, NULL);
}

CollisionAlert* CollisionAlertCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable)
{
    CollisionAlert* newSample = (CollisionAlert*)ZRMalloc(pool, sizeof(CollisionAlert));
    if (newSample == NULL)
    {
        printf("malloc for CollisionAlert failed.");
        return NULL;
    }
    if (!CollisionAlertInitializeEx(newSample, pool, allocMutable))
    {
        printf("initial Sample failed.");
        CollisionAlertDestroySample(pool, newSample);
        return NULL;
    }
    return newSample;
}

void CollisionAlertDestroySample(ZRMemPool* pool, CollisionAlert* sample)
{
    if (sample == NULL) { return; }
    CollisionAlertFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong CollisionAlertGetSerializedSampleMaxSize()
{
    return 80;
}

DDS_ULong CollisionAlertGetSerializedKeyMaxSize()
{
    return 8;
}

DDS_Long CollisionAlertGetKeyHash(
    const CollisionAlert* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result)
{
    DDS_Long ret = CollisionAlertSerializeKey(sample, cdr);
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

DDS_Boolean CollisionAlertHasKey()
{
    return true;
}

TypeCodeHeader* CollisionAlertGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = CollisionAlertGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean CollisionAlertInitializeEx(
    CollisionAlert* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory)
{
    self->self_id = 0;

    self->peer_id = 0;

    self->sequence_number = 0;

    self->alert_timestamp_ms = 0;

    self->self_state_timestamp_ms = 0;

    self->peer_state_timestamp_ms = 0;

    self->active = 0;

    self->risk_level = ::COLLISION_RISK_NONE;

    self->tcpa_s = 0;

    self->dcpa_3d_m = 0;

    self->horizontal_separation_m = 0;

    self->vertical_separation_m = 0;

    return true;
}

void CollisionAlertFinalizeEx(
    CollisionAlert* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers)
{
}

DDS_Boolean CollisionAlertCopyEx(
    CollisionAlert* dst,
    const CollisionAlert* src,
    ZRMemPool* pool)
{
    dst->self_id = src->self_id;
    dst->peer_id = src->peer_id;
    dst->sequence_number = src->sequence_number;
    dst->alert_timestamp_ms = src->alert_timestamp_ms;
    dst->self_state_timestamp_ms = src->self_state_timestamp_ms;
    dst->peer_state_timestamp_ms = src->peer_state_timestamp_ms;
    dst->active = src->active;
    dst->risk_level = src->risk_level;
    dst->tcpa_s = src->tcpa_s;
    dst->dcpa_3d_m = src->dcpa_3d_m;
    dst->horizontal_separation_m = src->horizontal_separation_m;
    dst->vertical_separation_m = src->vertical_separation_m;
    return true;
}

void CollisionAlertPrintData(const CollisionAlert *sample)
{
    if (sample == NULL)
    {
        printf("NULL\n");
        return;
    }
    printf("sample->self_id: %u\n", sample->self_id);
    printf("\n");

    printf("sample->peer_id: %u\n", sample->peer_id);
    printf("\n");

    printf("sample->sequence_number: %llu\n", sample->sequence_number);
    printf("\n");

    printf("sample->alert_timestamp_ms: %llu\n", sample->alert_timestamp_ms);
    printf("\n");

    printf("sample->self_state_timestamp_ms: %llu\n", sample->self_state_timestamp_ms);
    printf("\n");

    printf("sample->peer_state_timestamp_ms: %llu\n", sample->peer_state_timestamp_ms);
    printf("\n");

    printf("sample->active: %d\n", sample->active);
    printf("\n");

    printf("sample->risk_level: %d\n", sample->risk_level);
    printf("\n");

    printf("sample->tcpa_s: %lf\n", sample->tcpa_s);
    printf("\n");

    printf("sample->dcpa_3d_m: %lf\n", sample->dcpa_3d_m);
    printf("\n");

    printf("sample->horizontal_separation_m: %lf\n", sample->horizontal_separation_m);
    printf("\n");

    printf("sample->vertical_separation_m: %lf\n", sample->vertical_separation_m);
    printf("\n");

}

DDS::TypeCode* CollisionAlertGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }
    DDS::TypeCodeFactory &factory = DDS::TypeCodeFactory::getInstance();

    s_typeCode = factory.createStructTC(
        "CollisionAlert",
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create struct CollisionAlert typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret = 0;
    DDS::TypeCode* memberTc = NULL;
    DDS::TypeCode* eleTc = NULL;

    memberTc = factory.getPrimitiveTC(DDS_TK_UINT);
    if (memberTc == NULL)
    {
        printf("Get Member self_id TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        0,
        0,
        "self_id",
        memberTc,
        true,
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
        printf("Get Member peer_id TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        1,
        1,
        "peer_id",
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
        printf("Get Member alert_timestamp_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        3,
        3,
        "alert_timestamp_ms",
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
        printf("Get Member self_state_timestamp_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        4,
        4,
        "self_state_timestamp_ms",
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
        printf("Get Member peer_state_timestamp_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        5,
        5,
        "peer_state_timestamp_ms",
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
        printf("Get Member active TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        6,
        6,
        "active",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = CollisionRiskLevelGetTypeCode();
    if (memberTc == NULL)
    {
        printf("Get Member risk_level TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        7,
        7,
        "risk_level",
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
        printf("Get Member tcpa_s TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        8,
        8,
        "tcpa_s",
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
        printf("Get Member dcpa_3d_m TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        9,
        9,
        "dcpa_3d_m",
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
        printf("Get Member horizontal_separation_m TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        10,
        10,
        "horizontal_separation_m",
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
        printf("Get Member vertical_separation_m TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        11,
        11,
        "vertical_separation_m",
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

DDS_Long CollisionAlertSerialize(const CollisionAlert* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->self_id, 4))
    {
        printf("serialize sample->self_id failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->peer_id, 4))
    {
        printf("serialize sample->peer_id failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->sequence_number, 8))
    {
        printf("serialize sample->sequence_number failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->alert_timestamp_ms, 8))
    {
        printf("serialize sample->alert_timestamp_ms failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->self_state_timestamp_ms, 8))
    {
        printf("serialize sample->self_state_timestamp_ms failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->peer_state_timestamp_ms, 8))
    {
        printf("serialize sample->peer_state_timestamp_ms failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->active, 1))
    {
        printf("serialize sample->active failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->risk_level, 4))
    {
        printf("serialize sample->risk_level failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->tcpa_s, 8))
    {
        printf("serialize sample->tcpa_s failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->dcpa_3d_m, 8))
    {
        printf("serialize sample->dcpa_3d_m failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->horizontal_separation_m, 8))
    {
        printf("serialize sample->horizontal_separation_m failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->vertical_separation_m, 8))
    {
        printf("serialize sample->vertical_separation_m failed.");
        return -2;
    }

    return 0;
}

DDS_Long CollisionAlertDeserialize(
    CollisionAlert* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    //has key :last key name:peer_id
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->self_id, 4))
    {
        printf("deserialize sample->self_id failed.");
        return -2;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->peer_id, 4))
    {
        printf("deserialize sample->peer_id failed.");
        return -2;
    }
    //last key :peer_id has been deserialized
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->sequence_number, 8))
    {
        sample->sequence_number = 0;
        sample->alert_timestamp_ms = 0;
        sample->self_state_timestamp_ms = 0;
        sample->peer_state_timestamp_ms = 0;
        sample->active = 0;
        sample->risk_level = ::COLLISION_RISK_NONE;
        sample->tcpa_s = 0;
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->alert_timestamp_ms, 8))
    {
        sample->alert_timestamp_ms = 0;
        sample->self_state_timestamp_ms = 0;
        sample->peer_state_timestamp_ms = 0;
        sample->active = 0;
        sample->risk_level = ::COLLISION_RISK_NONE;
        sample->tcpa_s = 0;
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->self_state_timestamp_ms, 8))
    {
        sample->self_state_timestamp_ms = 0;
        sample->peer_state_timestamp_ms = 0;
        sample->active = 0;
        sample->risk_level = ::COLLISION_RISK_NONE;
        sample->tcpa_s = 0;
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->peer_state_timestamp_ms, 8))
    {
        sample->peer_state_timestamp_ms = 0;
        sample->active = 0;
        sample->risk_level = ::COLLISION_RISK_NONE;
        sample->tcpa_s = 0;
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->active, 1))
    {
        sample->active = 0;
        sample->risk_level = ::COLLISION_RISK_NONE;
        sample->tcpa_s = 0;
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->risk_level, 4))
    {
        sample->risk_level = ::COLLISION_RISK_NONE;
        sample->tcpa_s = 0;
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->tcpa_s, 8))
    {
        sample->tcpa_s = 0;
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->dcpa_3d_m, 8))
    {
        sample->dcpa_3d_m = 0;
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->horizontal_separation_m, 8))
    {
        sample->horizontal_separation_m = 0;
        sample->vertical_separation_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->vertical_separation_m, 8))
    {
        sample->vertical_separation_m = 0;
        return 0;
    }
    return 0;
}

DDS_ULong CollisionAlertGetSerializedSampleSize(const CollisionAlert* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(1, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    return currentAlignment - initialAlignment;
}

DDS_Long CollisionAlertSerializeKey(const CollisionAlert* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->self_id, 4))
    {
        printf("serialize sample->self_id failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->peer_id, 4))
    {
        printf("serialize sample->peer_id failed.");
        return -2;
    }

    return 0;
}

DDS_Long CollisionAlertDeserializeKey(
    CollisionAlert* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->self_id, 4))
    {
        printf("deserialize sample->self_id failed.");
        return -2;
    }

    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->peer_id, 4))
    {
        printf("deserialize sample->peer_id failed.");
        return -2;
    }

    return 0;
}

DDS_ULong CollisionAlertGetSerializedKeySize(const CollisionAlert* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    return currentAlignment - initialAlignment;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* CollisionAlertLoanSampleBuf(CollisionAlert* sample, DDS_Boolean takeBuffer)
{
    return NULL;
}

void CollisionAlertReturnSampleBuf(DDS_Char* sampleBuf)
{
    ;
}

DDS_Long CollisionAlertLoanDeserialize(CollisionAlert* sampleBuf,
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
DDS_Long CollisionAlertOnSiteDeserialize(CDRDeserializer* cdr,
    CollisionAlert* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

DDS_Boolean CollisionAlertNoSerializingSupported()
{
    return false;
}

DDS_ULong CollisionAlertFixedHeaderLength()
{
    return 0;
}

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/
