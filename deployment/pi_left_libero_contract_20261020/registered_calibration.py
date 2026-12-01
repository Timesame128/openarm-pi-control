"""Observation adapter for registered frames and coarse full-stroke aperture."""
from pathlib import Path
import sys
import json

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'pi_left_adapter_20261019'))
from adapter import Calibration
from gripper_mapping import FullStrokeMapping
import numpy as np
from axisangle_compat import downward_libero_axisangle


class RegisteredCalibration(Calibration):
    def __init__(self,profile=None,diagnostic=True):
        profile=Path(profile) if profile else HERE/'task_tool_gripper_calibration.json'
        data=json.loads(profile.read_text())
        super().__init__(data,diagnostic=True)
        grip_path=HERE/Path(data['fullstroke_gripper_profile']).name
        self.mapping=FullStrokeMapping(json.loads(grip_path.read_text()))
        self.pending=[p for p in self.pending if p!='measured_gripper_aperture']
        if not self.mapping.data['physical_width_accuracy_verified']:
            self.pending.append('gripper_metric_precision_unverified')
        if not data['frame_registration']['target_checkpoint_environment_version_matched']:
            self.pending.append('checkpoint_environment_registration_version_check')
        self.diagnostic=diagnostic
        if self.pending and not diagnostic:raise ValueError('Precision/deployment checks pending: '+', '.join(self.pending))

    def state(self,model,raw):
        # Keep the original loader's precision gate. The coarse proxy is
        # inserted explicitly with its own provenance and pending checks.
        state,info=super().state(model,raw)
        state[3:6]=downward_libero_axisangle(np.asarray(info['policy_eef_matrix'])[:3,:3])
        info['rotation_encoding']='LIBERO_QUATERNION_POSITIVE_X_DOWNWARD_CHART'
        state[6:]=self.mapping.fingers(raw[7])
        info.update(finger_source='MEASURED_FULL_USABLE_STROKE_FRACTION_PROXY',
                    estimated_aperture_m=self.mapping.aperture(raw[7]),
                    physical_width_accuracy_verified=False,execution_eligible=False,
                    fully_calibrated=False,pending_calibrations=list(self.pending))
        return state,info
