#ifndef EnvironmentMap_H_
#define EnvironmentMap_H_

// ZRDDS 2.5 scalar binding for dds/idl/EnvironmentMap.idl.
#include "OsResource.h"
#include "ZRSequence.h"
#include "TypeCode.h"
#include "CDRStream.h"
#include "ZRDDSCppWrapper.h"
#include "ZRBuiltinTypes.h"

typedef struct ZRMemPool ZRMemPool;

typedef struct EnvironmentMap
{
    DDS_ULong source_id; // @ID(0) @Key
    DDS_ULong map_id; // @ID(1) @Key
    DDS_ULong feature_id; // @ID(2) @Key
    DDS_ULong revision; // @ID(3)
    DDS_ULong feature_count; // @ID(4)
    DDS_ULong feature_type; // @ID(5)
    DDS_ULongLong timestamp_ms; // @ID(6)
    DDS_Boolean active; // @ID(7)
    DDS_Double center_east_m; // @ID(8)
    DDS_Double center_north_m; // @ID(9)
    DDS_Double base_up_m; // @ID(10)
    DDS_Double heading_rad; // @ID(11)
    DDS_Double length_m; // @ID(12)
    DDS_Double width_m; // @ID(13)
    DDS_Double height_m; // @ID(14)
} EnvironmentMap; // @Extensibility(EXTENSIBLE)

DDS_USER_SEQUENCE_CPP(EnvironmentMapSeq, EnvironmentMap);

DDS_Boolean EnvironmentMapInitialize(EnvironmentMap* self);
DDS_Boolean EnvironmentMapInitializeEx(EnvironmentMap* self, ZRMemPool* pool,
    DDS_Boolean allocateMemory);
void EnvironmentMapFinalize(EnvironmentMap* self);
void EnvironmentMapFinalizeEx(EnvironmentMap* self, ZRMemPool* pool,
    DDS_Boolean deletePointers);
DDS_Boolean EnvironmentMapCopy(EnvironmentMap* dst, const EnvironmentMap* src);
DDS_Boolean EnvironmentMapCopyEx(EnvironmentMap* dst, const EnvironmentMap* src,
    ZRMemPool* pool);
void EnvironmentMapPrintData(const EnvironmentMap* sample);
DDS::TypeCode* EnvironmentMapGetTypeCode();
EnvironmentMap* EnvironmentMapCreateSample(ZRMemPool* pool, DDS_Boolean allocMutable);
void EnvironmentMapDestroySample(ZRMemPool* pool, EnvironmentMap* sample);
DDS_ULong EnvironmentMapGetSerializedSampleMaxSize();
DDS_ULong EnvironmentMapGetSerializedSampleSize(const EnvironmentMap* sample,
    DDS_ULong currentAlignment);
DDS_Long EnvironmentMapSerialize(const EnvironmentMap* sample, CDRSerializer* cdr);
DDS_Long EnvironmentMapDeserialize(EnvironmentMap* sample, CDRDeserializer* cdr,
    ZRMemPool* pool);
DDS_ULong EnvironmentMapGetSerializedKeyMaxSize();
DDS_ULong EnvironmentMapGetSerializedKeySize(const EnvironmentMap* sample,
    DDS_ULong currentAlignment);
DDS_Long EnvironmentMapSerializeKey(const EnvironmentMap* sample, CDRSerializer* cdr);
DDS_Long EnvironmentMapDeserializeKey(EnvironmentMap* sample, CDRDeserializer* cdr,
    ZRMemPool* pool);
DDS_Long EnvironmentMapGetKeyHash(const EnvironmentMap* sample, CDRSerializer* cdr,
    DDS::KeyHash_t* result);
DDS_Boolean EnvironmentMapHasKey();
TypeCodeHeader* EnvironmentMapGetInnerTypeCode();

#ifdef _ZRDDS_INCLUDE_ONSITE_DESERILIZE
DDS_Boolean EnvironmentMapNoSerializingSupported();
DDS_ULong EnvironmentMapFixedHeaderLength();
DDS_Long EnvironmentMapOnSiteDeserialize(CDRDeserializer* cdr,
    EnvironmentMap* sample, DDS_ULong offset, DDS_ULong totalSize,
    DDS_Char* payload, DDS_ULong payloadLen, DDS_ULong fixedHeaderLen);
#endif

#ifdef _ZRDDS_INCLUDE_NO_SERIALIZE_MODE
DDS_Char* EnvironmentMapLoanSampleBuf(EnvironmentMap* sample, DDS_Boolean takeBuffer);
void EnvironmentMapReturnSampleBuf(DDS_Char* sampleBuf);
DDS_Long EnvironmentMapLoanDeserialize(EnvironmentMap* sampleBuf,
    CDRDeserializer* cdr, DDS_ULong curIndex, DDS_ULong totalNum,
    DDS_Char* base, DDS_ULong offset, DDS_ULong space, DDS_ULong fixedHeaderLen);
#endif

#endif
