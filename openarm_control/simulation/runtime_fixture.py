"""P0.4b 假设备装配；加载冻结计算模块但不能创建真实设备。"""
import json
from pathlib import Path
import sys

import numpy as np

from openarm_control.motion.cartesian_reference import Registration
from openarm_control.servo.encode_only import frozen_components
from openarm_control.servo.runtime_core import RuntimeActuationCore
from openarm_control.simulation.runtime_fake import FakeBus,FakeLeftDevice
from openarm_control.runtime.runtime_owner import RuntimeOwner
from openarm_control.simulation.runtime_references import NativeFixtureProvider,ReviewedReturn
from openarm_control.runtime.runtime_services import BoundedRecorder,FakeClock,runtime_signal_handlers


class ZeroLoad:
    def gravity(self,q):return np.zeros(8)


def load_bundle(manifest):
    modules=frozen_components(manifest);root=modules['root']
    sys.path.insert(0,str(root/'pi_left_adapter_20261019'))
    from adapter import LeftArmModel
    third=json.loads((Path(manifest).parent/'evidence/step_03_final.json').read_text())
    metadata=json.loads(Path(third['replay_summary']).read_text())
    model=LeftArmModel(Path(metadata['geometry']).read_text())
    profile=json.loads((root/'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json').read_text())
    registration=Registration(profile['policy_from_arm_base_matrix'],profile['openarm_tcp_to_policy_eef_matrix'],
                              profile['motor_sign'],profile['motor_offset_rad'])
    if not np.array_equal(profile['motor_sign'],np.ones(7)) or not np.array_equal(profile['motor_offset_rad'],np.zeros(7)):
        raise ValueError('Fake cold-start fixture requires the pinned identity joint mapping')
    return dict(modules=modules,model=model,registration=registration)


def make_owner(output,bundle,*,clock=None,bus=None,recorder=None,lease_path=None):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    clock=clock or FakeClock();home=bundle['modules']['plan']['home_raw']
    bus=bus or FakeBus(home);device=FakeLeftDevice(bus,clock)
    recorder=recorder or BoundedRecorder(output/'runtime_events.jsonl')
    def factory(row):return RuntimeActuationCore(bundle['modules'],bundle['model'],row,ZeroLoad())
    def review(state):
        return dict(passed=bool(np.max(np.abs(np.asarray(state['qpos_rad'])-np.asarray(home)))<=.003),
                    scope='fake_only',collision_qualified=False,physical_dynamics_qualified=False)
    owner=RuntimeOwner(device=device,clock=clock,lease_path=lease_path or output/'owner.lock',recorder=recorder,
                       core_factory=factory,preflight_review=review)
    return owner


def reach_ready(owner,maximum=180):
    import time
    for _ in range(maximum):
        owner.clock.advance(50_000_000);owner.step();time.sleep(.001)
        if owner.phase=='READY':return
    raise ValueError('Cold initialization did not reach READY')


def _run_nominal_owner(owner,bundle):
    import time
    provider=None
    try:
        owner.start();reach_ready(owner)
        provider=NativeFixtureProvider(bundle['modules'],bundle['model'],bundle['registration'],owner.session)
        for _ in range(6):
            owner.clock.advance(50_000_000);owner.step(provider);time.sleep(.001)
        owner.request_return()
        def factory(seed,state,now):return ReviewedReturn(bundle['modules'],bundle['model'],seed,state,now)
        for _ in range(300):
            owner.clock.advance(50_000_000);owner.step(provider,return_factory=factory);time.sleep(.001)
            if owner.closed:break
        if not owner.closed:raise ValueError('Fake controlled return exceeded fixture deadline')
    finally:
        if not owner.closed:owner.stop()
    result=owner.summary()
    result.update(synthetic_source='zero_load_quantized_ideal_feedback_not_physical',
        native_provider_closed=provider.closed if provider else False,
        maximum_return_velocity_rad_s=owner.return_reference.maximum_velocity if owner.return_reference else None)
    return result


def run_nominal(output,bundle):
    owner=make_owner(output,bundle)
    with runtime_signal_handlers(owner):return _run_nominal_owner(owner,bundle)
