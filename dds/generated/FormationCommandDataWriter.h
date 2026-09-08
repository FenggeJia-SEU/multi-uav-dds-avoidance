#ifndef FormationCommandDataWriter_h__
#define FormationCommandDataWriter_h__
// ZRDDS 2.5 scalar binding adapted from the checked-in MissionCommand binding.
// Wire contract: dds/idl/FormationCommand.idl.

#include "FormationCommand.h"
#include "ZRDDSDataWriter.h"


typedef DDS::ZRDDSDataWriter<FormationCommand> FormationCommandDataWriter;

#endif
