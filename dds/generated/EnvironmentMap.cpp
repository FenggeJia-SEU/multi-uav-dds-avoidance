#include "ZRMemPool.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "EnvironmentMap.h"

#define T EnvironmentMap
#define TSeq EnvironmentMapSeq
#define TINITIALIZE EnvironmentMapInitializeEx
#define TFINALIZE EnvironmentMapFinalizeEx
#define TCOPY EnvironmentMapCopyEx
#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"
#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean EnvironmentMapInitialize(EnvironmentMap* self)
{
    return EnvironmentMapInitializeEx(self, NULL, true);
}

void EnvironmentMapFinalize(EnvironmentMap* self)
{
    EnvironmentMapFinalizeEx(self, NULL, true);
}

DDS_Boolean EnvironmentMapCopy(EnvironmentMap* dst, const EnvironmentMap* src)
{
    return EnvironmentMapCopyEx(dst, src, NULL);
}

EnvironmentMap* EnvironmentMapCreateSample(ZRMemPool* pool, DDS_Boolean allocMutable)
{
    EnvironmentMap* sample = (EnvironmentMap*)ZRMalloc(pool, sizeof(EnvironmentMap));
    if (sample == NULL) return NULL;
    if (!EnvironmentMapInitializeEx(sample, pool, allocMutable))
    {
        EnvironmentMapDestroySample(pool, sample);
        return NULL;
    }
    return sample;
}

void EnvironmentMapDestroySample(ZRMemPool* pool, EnvironmentMap* sample)
{
    if (sample == NULL) return;
    EnvironmentMapFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong EnvironmentMapGetSerializedSampleMaxSize() { return 96; }
DDS_ULong EnvironmentMapGetSerializedKeyMaxSize() { return 12; }

DDS_Long EnvironmentMapGetKeyHash(const EnvironmentMap* sample,
    CDRSerializer* cdr, DDS::KeyHash_t* result)
{
    DDS_Long ret = EnvironmentMapSerializeKey(sample, cdr);
    if (ret < 0)
    {
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    ret = CDRSerializeGetKeyHash(cdr, result->value, false);
    if (ret < 0)
    {
        *result = DDS_HANDLE_NIL_NATIVE;
        return -1;
    }
    result->valid = true;
    return 0;
}

DDS_Boolean EnvironmentMapHasKey() { return true; }

TypeCodeHeader* EnvironmentMapGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = EnvironmentMapGetTypeCode();
    return userTypeCode == NULL ? NULL : userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean EnvironmentMapInitializeEx(EnvironmentMap* self, ZRMemPool*, DDS_Boolean)
{
    self->source_id = 0;
    self->map_id = 0;
    self->feature_id = 0;
    self->revision = 0;
    self->feature_count = 0;
    self->feature_type = 0;
    self->timestamp_ms = 0;
    self->active = 0;
    self->center_east_m = 0;
    self->center_north_m = 0;
    self->base_up_m = 0;
    self->heading_rad = 0;
    self->length_m = 0;
    self->width_m = 0;
    self->height_m = 0;
    return true;
}

void EnvironmentMapFinalizeEx(EnvironmentMap*, ZRMemPool*, DDS_Boolean) {}

DDS_Boolean EnvironmentMapCopyEx(EnvironmentMap* dst, const EnvironmentMap* src, ZRMemPool*)
{
    *dst = *src;
    return true;
}

void EnvironmentMapPrintData(const EnvironmentMap* sample)
{
    if (sample != NULL)
    {
        printf("EnvironmentMap source=%u map=%u feature=%u revision=%u\n",
            static_cast<unsigned>(sample->source_id),
            static_cast<unsigned>(sample->map_id),
            static_cast<unsigned>(sample->feature_id),
            static_cast<unsigned>(sample->revision));
    }
}

DDS::TypeCode* EnvironmentMapGetTypeCode()
{
    static DDS::TypeCode* type_code = NULL;
    if (type_code != NULL) return type_code;
    DDS::TypeCodeFactory& factory = DDS::TypeCodeFactory::getInstance();
    type_code = factory.createStructTC("EnvironmentMap", DDS_EXTENSIBLE_EXTENSIBILITY);
    if (type_code == NULL) return NULL;

#define ADD_MEMBER(ID, NAME, KIND, KEY) \
    { DDS::TypeCode* member = factory.getPrimitiveTC(KIND); \
      if (member == NULL || type_code->addMemberToStruct(ID, ID, NAME, member, KEY, false) < 0) \
      { factory.deleteTC(type_code); type_code = NULL; return NULL; } }
    ADD_MEMBER(0, "source_id", DDS_TK_UINT, true);
    ADD_MEMBER(1, "map_id", DDS_TK_UINT, true);
    ADD_MEMBER(2, "feature_id", DDS_TK_UINT, true);
    ADD_MEMBER(3, "revision", DDS_TK_UINT, false);
    ADD_MEMBER(4, "feature_count", DDS_TK_UINT, false);
    ADD_MEMBER(5, "feature_type", DDS_TK_UINT, false);
    ADD_MEMBER(6, "timestamp_ms", DDS_TK_ULONGLONG, false);
    ADD_MEMBER(7, "active", DDS_TK_BOOLEAN, false);
    ADD_MEMBER(8, "center_east_m", DDS_TK_DOUBLE, false);
    ADD_MEMBER(9, "center_north_m", DDS_TK_DOUBLE, false);
    ADD_MEMBER(10, "base_up_m", DDS_TK_DOUBLE, false);
    ADD_MEMBER(11, "heading_rad", DDS_TK_DOUBLE, false);
    ADD_MEMBER(12, "length_m", DDS_TK_DOUBLE, false);
    ADD_MEMBER(13, "width_m", DDS_TK_DOUBLE, false);
    ADD_MEMBER(14, "height_m", DDS_TK_DOUBLE, false);
#undef ADD_MEMBER
    return type_code;
}

DDS_Long EnvironmentMapSerialize(const EnvironmentMap* sample, CDRSerializer* cdr)
{
#define PUT(FIELD, SIZE) if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->FIELD, SIZE)) return -2
    PUT(source_id, 4); PUT(map_id, 4); PUT(feature_id, 4); PUT(revision, 4);
    PUT(feature_count, 4); PUT(feature_type, 4); PUT(timestamp_ms, 8); PUT(active, 1);
    PUT(center_east_m, 8); PUT(center_north_m, 8); PUT(base_up_m, 8);
    PUT(heading_rad, 8); PUT(length_m, 8); PUT(width_m, 8); PUT(height_m, 8);
#undef PUT
    return 0;
}

DDS_Long EnvironmentMapDeserialize(EnvironmentMap* sample,
    CDRDeserializer* cdr, ZRMemPool*)
{
    // All compound-key fields are mandatory. A missing non-key tail is
    // defaulted so ZRDDS key-only lifecycle samples remain safe to deserialize.
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->source_id, 4)) return -2;
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->map_id, 4)) return -2;
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->feature_id, 4)) return -2;

    // Clear the complete non-key tail before reading it. If a lifecycle sample
    // stops at any member, values not present on the wire cannot leak from a
    // previously reused sample object.
    sample->revision = 0;
    sample->feature_count = 0;
    sample->feature_type = 0;
    sample->timestamp_ms = 0;
    sample->active = false;
    sample->center_east_m = 0.0;
    sample->center_north_m = 0.0;
    sample->base_up_m = 0.0;
    sample->heading_rad = 0.0;
    sample->length_m = 0.0;
    sample->width_m = 0.0;
    sample->height_m = 0.0;

#define GET_OR_DEFAULT(FIELD, SIZE) \
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->FIELD, SIZE)) return 0
    GET_OR_DEFAULT(revision, 4);
    GET_OR_DEFAULT(feature_count, 4);
    GET_OR_DEFAULT(feature_type, 4);
    GET_OR_DEFAULT(timestamp_ms, 8);
    GET_OR_DEFAULT(active, 1);
    GET_OR_DEFAULT(center_east_m, 8);
    GET_OR_DEFAULT(center_north_m, 8);
    GET_OR_DEFAULT(base_up_m, 8);
    GET_OR_DEFAULT(heading_rad, 8);
    GET_OR_DEFAULT(length_m, 8);
    GET_OR_DEFAULT(width_m, 8);
    GET_OR_DEFAULT(height_m, 8);
#undef GET_OR_DEFAULT
    return 0;
}

DDS_ULong EnvironmentMapGetSerializedSampleSize(const EnvironmentMap*, DDS_ULong alignment)
{
    const DDS_ULong initial = alignment;
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(8, alignment);
    alignment += CDRSerializerGetUntypeSize(1, alignment);
    for (int index = 0; index < 7; ++index)
    {
        alignment += CDRSerializerGetUntypeSize(8, alignment);
    }
    return alignment - initial;
}

DDS_Long EnvironmentMapSerializeKey(const EnvironmentMap* sample, CDRSerializer* cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->source_id, 4)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->map_id, 4)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->feature_id, 4)) return -2;
    return 0;
}

DDS_Long EnvironmentMapDeserializeKey(EnvironmentMap* sample,
    CDRDeserializer* cdr, ZRMemPool*)
{
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->source_id, 4)) return -2;
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->map_id, 4)) return -2;
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->feature_id, 4)) return -2;
    return 0;
}

DDS_ULong EnvironmentMapGetSerializedKeySize(const EnvironmentMap*, DDS_ULong alignment)
{
    const DDS_ULong initial = alignment;
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    return alignment - initial;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* EnvironmentMapLoanSampleBuf(EnvironmentMap*, DDS_Boolean) { return NULL; }
void EnvironmentMapReturnSampleBuf(DDS_Char*) {}
DDS_Long EnvironmentMapLoanDeserialize(EnvironmentMap*, CDRDeserializer*,
    DDS_ULong, DDS_ULong, DDS_Char*, DDS_ULong, DDS_ULong, DDS_ULong) { return 0; }
#endif

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Long EnvironmentMapOnSiteDeserialize(CDRDeserializer*, EnvironmentMap*,
    DDS_ULong, DDS_ULong, DDS_Char*, DDS_ULong, DDS_ULong) { return 0; }
DDS_Boolean EnvironmentMapNoSerializingSupported() { return false; }
DDS_ULong EnvironmentMapFixedHeaderLength() { return 0; }
#endif
