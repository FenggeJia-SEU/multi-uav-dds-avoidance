#ifndef ObjectDetectionDataReader_h__
#define ObjectDetectionDataReader_h__

#include "ObjectDetection.h"
#include "ZRDDSDataReader.h"

typedef struct ObjectDetectionSeq ObjectDetectionSeq;
typedef DDS::ZRDDSDataReader<ObjectDetection, ObjectDetectionSeq> ObjectDetectionDataReader;

#endif
