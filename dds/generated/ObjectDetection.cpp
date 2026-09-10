#include "ZRMemPool.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ObjectDetection.h"

#define T ObjectDetection
#define TSeq ObjectDetectionSeq
#define TINITIALIZE ObjectDetectionInitializeEx
#define TFINALIZE ObjectDetectionFinalizeEx
#define TCOPY ObjectDetectionCopyEx
#include "ZRSequence.cpp"
#include "ZRCPlusPlusSequence.cpp"
#undef TCOPY
#undef TFINALIZE
#undef TINITIALIZE
#undef TSeq
#undef T

DDS_Boolean ObjectDetectionInitialize(ObjectDetection* self)
{
    return ObjectDetectionInitializeEx(self, NULL, true);
}

void ObjectDetectionFinalize(ObjectDetection* self)
{
    ObjectDetectionFinalizeEx(self, NULL, true);
}

DDS_Boolean ObjectDetectionCopy(ObjectDetection* dst, const ObjectDetection* src)
{
    return ObjectDetectionCopyEx(dst, src, NULL);
}

ObjectDetection* ObjectDetectionCreateSample(ZRMemPool* pool, DDS_Boolean allocMutable)
{
    ObjectDetection* sample = (ObjectDetection*)ZRMalloc(pool, sizeof(ObjectDetection));
    if (sample == NULL) return NULL;
    if (!ObjectDetectionInitializeEx(sample, pool, allocMutable))
    {
        ObjectDetectionDestroySample(pool, sample);
        return NULL;
    }
    return sample;
}

void ObjectDetectionDestroySample(ZRMemPool* pool, ObjectDetection* sample)
{
    if (sample == NULL) return;
    ObjectDetectionFinalizeEx(sample, pool, true);
    ZRDealloc(pool, sample);
}

DDS_ULong ObjectDetectionGetSerializedSampleMaxSize() { return 96; }
DDS_ULong ObjectDetectionGetSerializedKeyMaxSize() { return 8; }

DDS_Long ObjectDetectionGetKeyHash(const ObjectDetection* sample,
    CDRSerializer* cdr, DDS::KeyHash_t* result)
{
    DDS_Long ret = ObjectDetectionSerializeKey(sample, cdr);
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

DDS_Boolean ObjectDetectionHasKey() { return true; }

TypeCodeHeader* ObjectDetectionGetInnerTypeCode()
{
#ifdef _ZRDDS_INCLUDE_TYPECODE
    DDS::TypeCode* userTypeCode = ObjectDetectionGetTypeCode();
    return userTypeCode == NULL ? NULL : userTypeCode->getImpl();
#else
    return NULL;
#endif
}

DDS_Boolean ObjectDetectionInitializeEx(ObjectDetection* self, ZRMemPool*, DDS_Boolean)
{
    self->source_id = 0;
    self->detection_index = 0;
    self->frame_id = 0;
    self->detection_count = 0;
    self->capture_timestamp_ms = 0;
    self->valid_until_ms = 0;
    self->class_id = 0;
    self->confidence = 0.0;
    self->center_x_norm = 0.0;
    self->center_y_norm = 0.0;
    self->width_norm = 0.0;
    self->height_norm = 0.0;
    self->range_m = -1.0;
    return true;
}

void ObjectDetectionFinalizeEx(ObjectDetection*, ZRMemPool*, DDS_Boolean) {}

DDS_Boolean ObjectDetectionCopyEx(ObjectDetection* dst,
    const ObjectDetection* src, ZRMemPool*)
{
    *dst = *src;
    return true;
}

void ObjectDetectionPrintData(const ObjectDetection* sample)
{
    if (sample != NULL)
    {
        printf("ObjectDetection source=%u frame=%llu index=%u count=%u\n",
            static_cast<unsigned>(sample->source_id),
            static_cast<unsigned long long>(sample->frame_id),
            static_cast<unsigned>(sample->detection_index),
            static_cast<unsigned>(sample->detection_count));
    }
}

DDS::TypeCode* ObjectDetectionGetTypeCode()
{
    static DDS::TypeCode* type_code = NULL;
    if (type_code != NULL) return type_code;
    DDS::TypeCodeFactory& factory = DDS::TypeCodeFactory::getInstance();
    type_code = factory.createStructTC("ObjectDetection", DDS_EXTENSIBLE_EXTENSIBILITY);
    if (type_code == NULL) return NULL;

#define ADD_MEMBER(ID, NAME, KIND, KEY) \
    { DDS::TypeCode* member = factory.getPrimitiveTC(KIND); \
      if (member == NULL || type_code->addMemberToStruct(ID, ID, NAME, member, KEY, false) < 0) \
      { factory.deleteTC(type_code); type_code = NULL; return NULL; } }
    ADD_MEMBER(0, "source_id", DDS_TK_UINT, true);
    ADD_MEMBER(1, "detection_index", DDS_TK_UINT, true);
    ADD_MEMBER(2, "frame_id", DDS_TK_ULONGLONG, false);
    ADD_MEMBER(3, "detection_count", DDS_TK_UINT, false);
    ADD_MEMBER(4, "capture_timestamp_ms", DDS_TK_ULONGLONG, false);
    ADD_MEMBER(5, "valid_until_ms", DDS_TK_ULONGLONG, false);
    ADD_MEMBER(6, "class_id", DDS_TK_UINT, false);
    ADD_MEMBER(7, "confidence", DDS_TK_DOUBLE, false);
    ADD_MEMBER(8, "center_x_norm", DDS_TK_DOUBLE, false);
    ADD_MEMBER(9, "center_y_norm", DDS_TK_DOUBLE, false);
    ADD_MEMBER(10, "width_norm", DDS_TK_DOUBLE, false);
    ADD_MEMBER(11, "height_norm", DDS_TK_DOUBLE, false);
    ADD_MEMBER(12, "range_m", DDS_TK_DOUBLE, false);
#undef ADD_MEMBER
    return type_code;
}

DDS_Long ObjectDetectionSerialize(const ObjectDetection* sample, CDRSerializer* cdr)
{
#define PUT(FIELD, SIZE) if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->FIELD, SIZE)) return -2
    PUT(source_id, 4); PUT(detection_index, 4); PUT(frame_id, 8);
    PUT(detection_count, 4); PUT(capture_timestamp_ms, 8); PUT(valid_until_ms, 8);
    PUT(class_id, 4); PUT(confidence, 8); PUT(center_x_norm, 8);
    PUT(center_y_norm, 8); PUT(width_norm, 8); PUT(height_norm, 8); PUT(range_m, 8);
#undef PUT
    return 0;
}

DDS_Long ObjectDetectionDeserialize(ObjectDetection* sample,
    CDRDeserializer* cdr, ZRMemPool*)
{
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->source_id, 4)) return -2;
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->detection_index, 4)) return -2;

    sample->frame_id = 0;
    sample->detection_count = 0;
    sample->capture_timestamp_ms = 0;
    sample->valid_until_ms = 0;
    sample->class_id = 0;
    sample->confidence = 0.0;
    sample->center_x_norm = 0.0;
    sample->center_y_norm = 0.0;
    sample->width_norm = 0.0;
    sample->height_norm = 0.0;
    sample->range_m = -1.0;

#define GET_OR_DEFAULT(FIELD, SIZE) \
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->FIELD, SIZE)) return 0
    GET_OR_DEFAULT(frame_id, 8);
    GET_OR_DEFAULT(detection_count, 4);
    GET_OR_DEFAULT(capture_timestamp_ms, 8);
    GET_OR_DEFAULT(valid_until_ms, 8);
    GET_OR_DEFAULT(class_id, 4);
    GET_OR_DEFAULT(confidence, 8);
    GET_OR_DEFAULT(center_x_norm, 8);
    GET_OR_DEFAULT(center_y_norm, 8);
    GET_OR_DEFAULT(width_norm, 8);
    GET_OR_DEFAULT(height_norm, 8);
    GET_OR_DEFAULT(range_m, 8);
#undef GET_OR_DEFAULT
    return 0;
}

DDS_ULong ObjectDetectionGetSerializedSampleSize(const ObjectDetection*, DDS_ULong alignment)
{
    const DDS_ULong initial = alignment;
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(8, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(8, alignment);
    alignment += CDRSerializerGetUntypeSize(8, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    for (int index = 0; index < 6; ++index)
    {
        alignment += CDRSerializerGetUntypeSize(8, alignment);
    }
    return alignment - initial;
}

DDS_Long ObjectDetectionSerializeKey(const ObjectDetection* sample, CDRSerializer* cdr)
{
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->source_id, 4)) return -2;
    if (!CDRSerializerPutUntype(cdr, (DDS_Octet*)&sample->detection_index, 4)) return -2;
    return 0;
}

DDS_Long ObjectDetectionDeserializeKey(ObjectDetection* sample,
    CDRDeserializer* cdr, ZRMemPool*)
{
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->source_id, 4)) return -2;
    if (!CDRDeserializerGetUntype(cdr, (DDS_Octet*)&sample->detection_index, 4)) return -2;
    return 0;
}

DDS_ULong ObjectDetectionGetSerializedKeySize(const ObjectDetection*, DDS_ULong alignment)
{
    const DDS_ULong initial = alignment;
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    alignment += CDRSerializerGetUntypeSize(4, alignment);
    return alignment - initial;
}

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* ObjectDetectionLoanSampleBuf(ObjectDetection*, DDS_Boolean) { return NULL; }
void ObjectDetectionReturnSampleBuf(DDS_Char*) {}
DDS_Long ObjectDetectionLoanDeserialize(ObjectDetection*, CDRDeserializer*,
    DDS_ULong, DDS_ULong, DDS_Char*, DDS_ULong, DDS_ULong, DDS_ULong) { return 0; }
#endif

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Long ObjectDetectionOnSiteDeserialize(CDRDeserializer*, ObjectDetection*,
    DDS_ULong, DDS_ULong, DDS_Char*, DDS_ULong, DDS_ULong) { return 0; }
DDS_Boolean ObjectDetectionNoSerializingSupported() { return false; }
DDS_ULong ObjectDetectionFixedHeaderLength() { return 0; }
#endif
