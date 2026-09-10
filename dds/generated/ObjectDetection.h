#ifndef ObjectDetection_H_
#define ObjectDetection_H_

// ZRDDS 2.5 scalar binding for dds/idl/ObjectDetection.idl.
#include "OsResource.h"
#include "ZRSequence.h"
#include "TypeCode.h"
#include "CDRStream.h"
#include "ZRDDSCppWrapper.h"
#include "ZRBuiltinTypes.h"

typedef struct ZRMemPool ZRMemPool;

typedef struct ObjectDetection
{
    DDS_ULong source_id; // @ID(0) @Key
    DDS_ULong detection_index; // @ID(1) @Key
    DDS_ULongLong frame_id; // @ID(2)
    DDS_ULong detection_count; // @ID(3)
    DDS_ULongLong capture_timestamp_ms; // @ID(4)
    DDS_ULongLong valid_until_ms; // @ID(5)
    DDS_ULong class_id; // @ID(6)
    DDS_Double confidence; // @ID(7)
    DDS_Double center_x_norm; // @ID(8)
    DDS_Double center_y_norm; // @ID(9)
    DDS_Double width_norm; // @ID(10)
    DDS_Double height_norm; // @ID(11)
    DDS_Double range_m; // @ID(12)
} ObjectDetection; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(ObjectDetectionSeq, ObjectDetection);

DDS_Boolean ObjectDetectionInitialize(ObjectDetection* self);
DDS_Boolean ObjectDetectionInitializeEx(ObjectDetection* self, ZRMemPool* pool,
    DDS_Boolean allocateMemory);
void ObjectDetectionFinalize(ObjectDetection* self);
void ObjectDetectionFinalizeEx(ObjectDetection* self, ZRMemPool* pool,
    DDS_Boolean deletePointers);
DDS_Boolean ObjectDetectionCopy(ObjectDetection* dst, const ObjectDetection* src);
DDS_Boolean ObjectDetectionCopyEx(ObjectDetection* dst, const ObjectDetection* src,
    ZRMemPool* pool);
void ObjectDetectionPrintData(const ObjectDetection* sample);
DDS::TypeCode* ObjectDetectionGetTypeCode();
ObjectDetection* ObjectDetectionCreateSample(ZRMemPool* pool, DDS_Boolean allocMutable);
void ObjectDetectionDestroySample(ZRMemPool* pool, ObjectDetection* sample);
DDS_ULong ObjectDetectionGetSerializedSampleMaxSize();
DDS_ULong ObjectDetectionGetSerializedSampleSize(const ObjectDetection* sample,
    DDS_ULong currentAlignment);
DDS_Long ObjectDetectionSerialize(const ObjectDetection* sample, CDRSerializer* cdr);
DDS_Long ObjectDetectionDeserialize(ObjectDetection* sample, CDRDeserializer* cdr,
    ZRMemPool* pool);
DDS_ULong ObjectDetectionGetSerializedKeyMaxSize();
DDS_ULong ObjectDetectionGetSerializedKeySize(const ObjectDetection* sample,
    DDS_ULong currentAlignment);
DDS_Long ObjectDetectionSerializeKey(const ObjectDetection* sample, CDRSerializer* cdr);
DDS_Long ObjectDetectionDeserializeKey(ObjectDetection* sample, CDRDeserializer* cdr,
    ZRMemPool* pool);
DDS_Long ObjectDetectionGetKeyHash(const ObjectDetection* sample, CDRSerializer* cdr,
    DDS::KeyHash_t* result);
DDS_Boolean ObjectDetectionHasKey();
TypeCodeHeader* ObjectDetectionGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean ObjectDetectionNoSerializingSupported();
DDS_ULong ObjectDetectionFixedHeaderLength();
DDS_Long ObjectDetectionOnSiteDeserialize(CDRDeserializer* cdr,
    ObjectDetection* sample, DDS_ULong offset, DDS_ULong totalSize,
    DDS_Char* payload, DDS_ULong payloadLen, DDS_ULong fixedHeaderLen);
#endif

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* ObjectDetectionLoanSampleBuf(ObjectDetection* sample, DDS_Boolean takeBuffer);
void ObjectDetectionReturnSampleBuf(DDS_Char* sampleBuf);
DDS_Long ObjectDetectionLoanDeserialize(ObjectDetection* sampleBuf,
    CDRDeserializer* cdr, DDS_ULong curIndex, DDS_ULong totalNum,
    DDS_Char* base, DDS_ULong offset, DDS_ULong space, DDS_ULong fixedHeaderLen);
#endif

#endif
