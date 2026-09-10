#include <stdlib.h>
#include "ZRDDSTypePlugin.h"
#include "ObjectDetection.h"
#include "ObjectDetectionTypeSupport.h"
#include "ObjectDetectionDataReader.h"
#include "ObjectDetectionDataWriter.h"
#include "ZRDDSTypeSupport.cpp"

const DDS_Char* ObjectDetection_TYPENAME = "ObjectDetection";
DDSTypeSupportImpl(ObjectDetectionTypeSupport, ObjectDetection, ObjectDetection_TYPENAME);
