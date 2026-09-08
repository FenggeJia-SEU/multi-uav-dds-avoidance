// ZRDDS 2.5 scalar binding adapted from the checked-in MissionCommand binding.
// Wire contract: dds/idl/FormationCommand.idl.
#include <stdlib.h>
#include "ZRDDSTypePlugin.h"
#include "FormationCommand.h"
#include "FormationCommandTypeSupport.h"
#include "FormationCommandDataReader.h"
#include "FormationCommandDataWriter.h"
#include "ZRDDSTypeSupport.cpp"


const DDS_Char* FormationCommand_TYPENAME = "FormationCommand";
DDSTypeSupportImpl(FormationCommandTypeSupport, FormationCommand, FormationCommand_TYPENAME);
