#ifndef FormationCommandDataReader_h__
#define FormationCommandDataReader_h__
// ZRDDS 2.5 scalar binding adapted from the checked-in MissionCommand binding.
// Wire contract: dds/idl/FormationCommand.idl.

#include "FormationCommand.h"
#include "ZRDDSDataReader.h"

typedef struct FormationCommandSeq FormationCommandSeq;

typedef DDS::ZRDDSDataReader<FormationCommand, FormationCommandSeq> FormationCommandDataReader;

#endif
