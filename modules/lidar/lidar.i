%module lidar

%include "architecture/utilities/bskException.swg"
%default_bsk_exception();

%{
#include "lidar.h"
%}

%pythoncode %{
from Basilisk.architecture.swig_common_model import *
%}

%include "swig_conly_data.i"
%include "std_string.i"
%include "std_vector.i"
%include "stdint.i"
%include "swig_eigen.i"
%import "sys_model.i"

%include "LidarScanMsgPayload.h"
%include "LidarTruthMsgPayload.h"
%include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
struct SCStatesMsg_C;

%ignore ScenePose;
%ignore SceneScan;
%ignore SceneClient;
%include "lidar.h"

%pythoncode %{
import sys
protectAllClasses(sys.modules[__name__])
%}
