%module tracker

%include "architecture/utilities/bskException.swg"
%default_bsk_exception();

%{
#include "tracker.h"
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
%include "TargetTrackMsgPayload.h"
%include "architecture/msgPayloadDefC/NavAttMsgPayload.h"
struct NavAttMsg_C;
%include "architecture/msgPayloadDefC/NavTransMsgPayload.h"
struct NavTransMsg_C;
%include "architecture/msgPayloadDefC/HillRelStateMsgPayload.h"
struct HillRelStateMsg_C;
%include "architecture/msgPayloadDefC/DeviceStatusMsgPayload.h"
struct DeviceStatusMsg_C;

%include "tracker.h"

%pythoncode %{
import sys
protectAllClasses(sys.modules[__name__])
%}
