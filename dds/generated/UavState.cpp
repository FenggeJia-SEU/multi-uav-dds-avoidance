/*************************************************************/
/*           此文件由编译器生成，请勿随意修改                */
/*************************************************************/
#include "ZRMemPool.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "UavState.h"

#define T Position3D
#define TSeq Position3DSeq
#define TINITIALIZE Position3DInitializeEx
#define TFINALIZE Position3DFinalizeEx
#define TCOPY Position3DCopyEx

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean Position3DInitialize(Position3D* self)
{
    return Position3DInitializeEx(self, NULL, true);
}

void Position3DFinalize(Position3D* self)
{
    Position3DFinalizeEx(self, NULL, true);
}

DDS_Boolean Position3DCopy(
    Position3D* dst,
    const Position3D* src)
{
    return Position3DCopyEx(dst, src, NULL);
}

Position3D* Position3DCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable)
{
    Position3D* newSample = (Position3D*)ZRMalloc(pool, sizeof(Position3D));
    if (newSample == NULL)
    {
        printf("malloc for Position3D failed.");
        return NULL;
    }
    if (!Position3DInitializeEx(newSample, pool, allocMutable))
    {
        printf("initial Sample failed.");
        Position3DDestroySample(pool, newSample);
        return NULL;
    }
    return newSample;
}

void Position3DDestroySample(ZRMemPool* pool, Position3D* sample)
{
    if (sample == NULL) { return; }
    Position3DFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong Position3DGetSerializedSampleMaxSize()
{
    return 24;
}

DDS_ULong Position3DGetSerializedKeyMaxSize()
{
    return 24;
}

DDS_Long Position3DGetKeyHash(
    const Position3D* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result)
{
    DDS_Long ret = Position3DSerializeKey(sample, cdr);
    if (ret < 0)
    {
        printf("serialize key failed.");
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    ret = CDRSerializeGetKeyHash(cdr, result->value, true);
    if (ret < 0)
    {
        printf("get keyhash failed.");
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    result->valid = true;
    return 0;
}

DDS_Boolean Position3DHasKey()
{
    return false;
}

TypeCodeHeader* Position3DGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = Position3DGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean Position3DInitializeEx(
    Position3D* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory)
{
    self->east_m = 0;

    self->north_m = 0;

    self->up_m = 0;

    return true;
}

void Position3DFinalizeEx(
    Position3D* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers)
{
}

DDS_Boolean Position3DCopyEx(
    Position3D* dst,
    const Position3D* src,
    ZRMemPool* pool)
{
    dst->east_m = src->east_m;
    dst->north_m = src->north_m;
    dst->up_m = src->up_m;
    return true;
}

void Position3DPrintData(const Position3D *sample)
{
    if (sample == NULL)
    {
        printf("NULL\n");
        return;
    }
    printf("sample->east_m: %lf\n", sample->east_m);
    printf("\n");

    printf("sample->north_m: %lf\n", sample->north_m);
    printf("\n");

    printf("sample->up_m: %lf\n", sample->up_m);
    printf("\n");

}

DDS::TypeCode* Position3DGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }
    DDS::TypeCodeFactory &factory = DDS::TypeCodeFactory::getInstance();

    s_typeCode = factory.createStructTC(
        "Position3D",
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create struct Position3D typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret = 0;
    DDS::TypeCode* memberTc = NULL;
    DDS::TypeCode* eleTc = NULL;

    memberTc = factory.getPrimitiveTC(DDS_TK_DOUBLE);
    if (memberTc == NULL)
    {
        printf("Get Member east_m TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        0,
        0,
        "east_m",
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
        printf("Get Member north_m TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        1,
        1,
        "north_m",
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
        printf("Get Member up_m TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        2,
        2,
        "up_m",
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

DDS_Long Position3DSerialize(const Position3D* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->east_m, 8))
    {
        printf("serialize sample->east_m failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->north_m, 8))
    {
        printf("serialize sample->north_m failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->up_m, 8))
    {
        printf("serialize sample->up_m failed.");
        return -2;
    }

    return 0;
}

DDS_Long Position3DDeserialize(
    Position3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    // no key
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->east_m, 8))
    {
        sample->east_m = 0;
        sample->north_m = 0;
        sample->up_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->north_m, 8))
    {
        sample->north_m = 0;
        sample->up_m = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->up_m, 8))
    {
        sample->up_m = 0;
        return 0;
    }
    return 0;
}

DDS_ULong Position3DGetSerializedSampleSize(const Position3D* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    return currentAlignment - initialAlignment;
}

DDS_Long Position3DSerializeKey(const Position3D* sample, CDRSerializer *cdr)
{
    if (Position3DSerialize(sample, cdr) < 0)
    {
        return -1;
    }
    return 0;
}

DDS_Long Position3DDeserializeKey(
    Position3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    if (Position3DDeserialize(sample, cdr, pool) < 0)
    {
        return -1;
    }
    return 0;
}

DDS_ULong Position3DGetSerializedKeySize(const Position3D* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += Position3DGetSerializedSampleSize(sample, currentAlignment);
    return currentAlignment - initialAlignment;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* Position3DLoanSampleBuf(Position3D* sample, DDS_Boolean takeBuffer)
{
    return NULL;
}

void Position3DReturnSampleBuf(DDS_Char* sampleBuf)
{
    ;
}

DDS_Long Position3DLoanDeserialize(Position3D* sampleBuf,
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
DDS_Long Position3DOnSiteDeserialize(CDRDeserializer* cdr,
    Position3D* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

DDS_Boolean Position3DNoSerializingSupported()
{
    return false;
}

DDS_ULong Position3DFixedHeaderLength()
{
    return 0;
}

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/
#define T Velocity3D
#define TSeq Velocity3DSeq
#define TINITIALIZE Velocity3DInitializeEx
#define TFINALIZE Velocity3DFinalizeEx
#define TCOPY Velocity3DCopyEx

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean Velocity3DInitialize(Velocity3D* self)
{
    return Velocity3DInitializeEx(self, NULL, true);
}

void Velocity3DFinalize(Velocity3D* self)
{
    Velocity3DFinalizeEx(self, NULL, true);
}

DDS_Boolean Velocity3DCopy(
    Velocity3D* dst,
    const Velocity3D* src)
{
    return Velocity3DCopyEx(dst, src, NULL);
}

Velocity3D* Velocity3DCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable)
{
    Velocity3D* newSample = (Velocity3D*)ZRMalloc(pool, sizeof(Velocity3D));
    if (newSample == NULL)
    {
        printf("malloc for Velocity3D failed.");
        return NULL;
    }
    if (!Velocity3DInitializeEx(newSample, pool, allocMutable))
    {
        printf("initial Sample failed.");
        Velocity3DDestroySample(pool, newSample);
        return NULL;
    }
    return newSample;
}

void Velocity3DDestroySample(ZRMemPool* pool, Velocity3D* sample)
{
    if (sample == NULL) { return; }
    Velocity3DFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong Velocity3DGetSerializedSampleMaxSize()
{
    return 24;
}

DDS_ULong Velocity3DGetSerializedKeyMaxSize()
{
    return 24;
}

DDS_Long Velocity3DGetKeyHash(
    const Velocity3D* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result)
{
    DDS_Long ret = Velocity3DSerializeKey(sample, cdr);
    if (ret < 0)
    {
        printf("serialize key failed.");
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    ret = CDRSerializeGetKeyHash(cdr, result->value, true);
    if (ret < 0)
    {
        printf("get keyhash failed.");
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    result->valid = true;
    return 0;
}

DDS_Boolean Velocity3DHasKey()
{
    return false;
}

TypeCodeHeader* Velocity3DGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = Velocity3DGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean Velocity3DInitializeEx(
    Velocity3D* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory)
{
    self->east_mps = 0;

    self->north_mps = 0;

    self->up_mps = 0;

    return true;
}

void Velocity3DFinalizeEx(
    Velocity3D* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers)
{
}

DDS_Boolean Velocity3DCopyEx(
    Velocity3D* dst,
    const Velocity3D* src,
    ZRMemPool* pool)
{
    dst->east_mps = src->east_mps;
    dst->north_mps = src->north_mps;
    dst->up_mps = src->up_mps;
    return true;
}

void Velocity3DPrintData(const Velocity3D *sample)
{
    if (sample == NULL)
    {
        printf("NULL\n");
        return;
    }
    printf("sample->east_mps: %lf\n", sample->east_mps);
    printf("\n");

    printf("sample->north_mps: %lf\n", sample->north_mps);
    printf("\n");

    printf("sample->up_mps: %lf\n", sample->up_mps);
    printf("\n");

}

DDS::TypeCode* Velocity3DGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }
    DDS::TypeCodeFactory &factory = DDS::TypeCodeFactory::getInstance();

    s_typeCode = factory.createStructTC(
        "Velocity3D",
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create struct Velocity3D typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret = 0;
    DDS::TypeCode* memberTc = NULL;
    DDS::TypeCode* eleTc = NULL;

    memberTc = factory.getPrimitiveTC(DDS_TK_DOUBLE);
    if (memberTc == NULL)
    {
        printf("Get Member east_mps TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        0,
        0,
        "east_mps",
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
        printf("Get Member north_mps TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        1,
        1,
        "north_mps",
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
        printf("Get Member up_mps TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        2,
        2,
        "up_mps",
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

DDS_Long Velocity3DSerialize(const Velocity3D* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->east_mps, 8))
    {
        printf("serialize sample->east_mps failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->north_mps, 8))
    {
        printf("serialize sample->north_mps failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->up_mps, 8))
    {
        printf("serialize sample->up_mps failed.");
        return -2;
    }

    return 0;
}

DDS_Long Velocity3DDeserialize(
    Velocity3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    // no key
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->east_mps, 8))
    {
        sample->east_mps = 0;
        sample->north_mps = 0;
        sample->up_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->north_mps, 8))
    {
        sample->north_mps = 0;
        sample->up_mps = 0;
        return 0;
    }
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->up_mps, 8))
    {
        sample->up_mps = 0;
        return 0;
    }
    return 0;
}

DDS_ULong Velocity3DGetSerializedSampleSize(const Velocity3D* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    return currentAlignment - initialAlignment;
}

DDS_Long Velocity3DSerializeKey(const Velocity3D* sample, CDRSerializer *cdr)
{
    if (Velocity3DSerialize(sample, cdr) < 0)
    {
        return -1;
    }
    return 0;
}

DDS_Long Velocity3DDeserializeKey(
    Velocity3D* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    if (Velocity3DDeserialize(sample, cdr, pool) < 0)
    {
        return -1;
    }
    return 0;
}

DDS_ULong Velocity3DGetSerializedKeySize(const Velocity3D* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += Velocity3DGetSerializedSampleSize(sample, currentAlignment);
    return currentAlignment - initialAlignment;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* Velocity3DLoanSampleBuf(Velocity3D* sample, DDS_Boolean takeBuffer)
{
    return NULL;
}

void Velocity3DReturnSampleBuf(DDS_Char* sampleBuf)
{
    ;
}

DDS_Long Velocity3DLoanDeserialize(Velocity3D* sampleBuf,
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
DDS_Long Velocity3DOnSiteDeserialize(CDRDeserializer* cdr,
    Velocity3D* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

DDS_Boolean Velocity3DNoSerializingSupported()
{
    return false;
}

DDS_ULong Velocity3DFixedHeaderLength()
{
    return 0;
}

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/
#define T UavState
#define TSeq UavStateSeq
#define TINITIALIZE UavStateInitializeEx
#define TFINALIZE UavStateFinalizeEx
#define TCOPY UavStateCopyEx

#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"

#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean UavStateInitialize(UavState* self)
{
    return UavStateInitializeEx(self, NULL, true);
}

void UavStateFinalize(UavState* self)
{
    UavStateFinalizeEx(self, NULL, true);
}

DDS_Boolean UavStateCopy(
    UavState* dst,
    const UavState* src)
{
    return UavStateCopyEx(dst, src, NULL);
}

UavState* UavStateCreateSample(
    ZRMemPool* pool,
    DDS_Boolean allocMutable)
{
    UavState* newSample = (UavState*)ZRMalloc(pool, sizeof(UavState));
    if (newSample == NULL)
    {
        printf("malloc for UavState failed.");
        return NULL;
    }
    if (!UavStateInitializeEx(newSample, pool, allocMutable))
    {
        printf("initial Sample failed.");
        UavStateDestroySample(pool, newSample);
        return NULL;
    }
    return newSample;
}

void UavStateDestroySample(ZRMemPool* pool, UavState* sample)
{
    if (sample == NULL) { return; }
    UavStateFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong UavStateGetSerializedSampleMaxSize()
{
    return 64;
}

DDS_ULong UavStateGetSerializedKeyMaxSize()
{
    return 4;
}

DDS_Long UavStateGetKeyHash(
    const UavState* sample,
    CDRSerializer* cdr,
    DDS::KeyHash_t* result)
{
    DDS_Long ret = UavStateSerializeKey(sample, cdr);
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

DDS_Boolean UavStateHasKey()
{
    return true;
}

TypeCodeHeader* UavStateGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = UavStateGetTypeCode();
    if (userTypeCode == NULL) { return NULL; }
    return userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean UavStateInitializeEx(
    UavState* self,
    ZRMemPool* pool,
    DDS_Boolean allocateMemory)
{
    self->uav_id = 0;

    self->timestamp_ms = 0;

    if (!Position3DInitializeEx(&self->position, pool, allocateMemory))
    {
        printf("Initialize member self->position failed.");
        return false;
    }

    if (!Velocity3DInitializeEx(&self->velocity, pool, allocateMemory))
    {
        printf("Initialize member self->velocity failed.");
        return false;
    }

    return true;
}

void UavStateFinalizeEx(
    UavState* self,
    ZRMemPool* pool,
    DDS_Boolean deletePointers)
{
    Position3DFinalizeEx(&self->position, pool, deletePointers);
    Velocity3DFinalizeEx(&self->velocity, pool, deletePointers);
}

DDS_Boolean UavStateCopyEx(
    UavState* dst,
    const UavState* src,
    ZRMemPool* pool)
{
    dst->uav_id = src->uav_id;
    dst->timestamp_ms = src->timestamp_ms;
    if (!Position3DCopyEx(&dst->position, &src->position, pool))
    {
        printf("copy member position failed.");
        return false;
    }
    if (!Velocity3DCopyEx(&dst->velocity, &src->velocity, pool))
    {
        printf("copy member velocity failed.");
        return false;
    }
    return true;
}

void UavStatePrintData(const UavState *sample)
{
    if (sample == NULL)
    {
        printf("NULL\n");
        return;
    }
    printf("sample->uav_id: %u\n", sample->uav_id);
    printf("\n");

    printf("sample->timestamp_ms: %llu\n", sample->timestamp_ms);
    printf("\n");

    Position3DPrintData(&sample->position);
    printf("\n");

    Velocity3DPrintData(&sample->velocity);
    printf("\n");

}

DDS::TypeCode* UavStateGetTypeCode()
{
    static DDS::TypeCode* s_typeCode = NULL;
    if (s_typeCode != NULL) { return s_typeCode; }
    DDS::TypeCodeFactory &factory = DDS::TypeCodeFactory::getInstance();

    s_typeCode = factory.createStructTC(
        "UavState",
        DDS_EXTENSIBLE_EXTENSIBILITY);
    if (s_typeCode == NULL)
    {
        printf("create struct UavState typecode failed.");
        return s_typeCode;
    }
    DDS_Long ret = 0;
    DDS::TypeCode* memberTc = NULL;
    DDS::TypeCode* eleTc = NULL;

    memberTc = factory.getPrimitiveTC(DDS_TK_UINT);
    if (memberTc == NULL)
    {
        printf("Get Member uav_id TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        0,
        0,
        "uav_id",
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
        printf("Get Member timestamp_ms TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        1,
        1,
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

    memberTc = Position3DGetTypeCode();
    if (memberTc == NULL)
    {
        printf("Get Member position TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        2,
        2,
        "position",
        memberTc,
        false,
        false);
    if (ret < 0)
    {
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }

    memberTc = Velocity3DGetTypeCode();
    if (memberTc == NULL)
    {
        printf("Get Member velocity TypeCode failed.");
        factory.deleteTC(s_typeCode);
        s_typeCode = NULL;
        return NULL;
    }
    ret = s_typeCode->addMemberToStruct(
        3,
        3,
        "velocity",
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

DDS_Long UavStateSerialize(const UavState* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->uav_id, 4))
    {
        printf("serialize sample->uav_id failed.");
        return -2;
    }

    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->timestamp_ms, 8))
    {
        printf("serialize sample->timestamp_ms failed.");
        return -2;
    }

    if (Position3DSerialize(&sample->position, cdr) < 0)
    {
        printf("serialize sample->position failed.");
        return -2;
    }

    if (Velocity3DSerialize(&sample->velocity, cdr) < 0)
    {
        printf("serialize sample->velocity failed.");
        return -2;
    }

    return 0;
}

DDS_Long UavStateDeserialize(
    UavState* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    //has key :last key name:uav_id
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->uav_id, 4))
    {
        printf("deserialize sample->uav_id failed.");
        return -2;
    }
    //last key :uav_id has been deserialized
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->timestamp_ms, 8))
    {
        sample->timestamp_ms = 0;
        if (!Position3DInitializeEx(&sample->position, pool, true))
        {
            printf("Initialize member sample->position failed.");
            return -2;
        }
        if (!Velocity3DInitializeEx(&sample->velocity, pool, true))
        {
            printf("Initialize member sample->velocity failed.");
            return -2;
        }
        return 0;
    }
    if (Position3DDeserialize(&sample->position, cdr, pool) < 0)
    {
        if (!Position3DInitializeEx(&sample->position, pool, true))
        {
            printf("Initialize member sample->position failed.");
            return -2;
        }
        if (!Velocity3DInitializeEx(&sample->velocity, pool, true))
        {
            printf("Initialize member sample->velocity failed.");
            return -2;
        }
        return 0;
    }
    if (Velocity3DDeserialize(&sample->velocity, cdr, pool) < 0)
    {
        if (!Velocity3DInitializeEx(&sample->velocity, pool, true))
        {
            printf("Initialize member sample->velocity failed.");
            return -2;
        }
        return 0;
    }
    return 0;
}

DDS_ULong UavStateGetSerializedSampleSize(const UavState* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    currentAlignment += CDRSerializerGetUntypeSize(8, currentAlignment);

    currentAlignment += Position3DGetSerializedSampleSize(&sample->position, currentAlignment);

    currentAlignment += Velocity3DGetSerializedSampleSize(&sample->velocity, currentAlignment);

    return currentAlignment - initialAlignment;
}

DDS_Long UavStateSerializeKey(const UavState* sample, CDRSerializer *cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*) &sample->uav_id, 4))
    {
        printf("serialize sample->uav_id failed.");
        return -2;
    }

    return 0;
}

DDS_Long UavStateDeserializeKey(
    UavState* sample,
    CDRDeserializer* cdr,
    ZRMemPool* pool)
{
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*) &sample->uav_id, 4))
    {
        printf("deserialize sample->uav_id failed.");
        return -2;
    }

    return 0;
}

DDS_ULong UavStateGetSerializedKeySize(const UavState* sample, DDS_ULong currentAlignment)
{
    DDS_ULong initialAlignment = currentAlignment;

    currentAlignment += CDRSerializerGetUntypeSize(4, currentAlignment);

    return currentAlignment - initialAlignment;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* UavStateLoanSampleBuf(UavState* sample, DDS_Boolean takeBuffer)
{
    return NULL;
}

void UavStateReturnSampleBuf(DDS_Char* sampleBuf)
{
    ;
}

DDS_Long UavStateLoanDeserialize(UavState* sampleBuf,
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
DDS_Long UavStateOnSiteDeserialize(CDRDeserializer* cdr,
    UavState* sample,
    DDS_ULong offset,
    DDS_ULong totalSize,
    DDS_Char* payload,
    DDS_ULong payloadLen,
    DDS_ULong fixedHeaderLen)
{
    return 0;
}

DDS_Boolean UavStateNoSerializingSupported()
{
    return false;
}

DDS_ULong UavStateFixedHeaderLength()
{
    return 0;
}

#endif/*_ZRDDS_INCLUDE_ONSITE_DESERILIZE*/
