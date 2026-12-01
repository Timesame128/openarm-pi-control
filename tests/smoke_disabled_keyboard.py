"""Minimal synthetic runner smoke, never actual user keys or robot sensors."""
import argparse
import json
from pathlib import Path
import numpy as np
from openarm_control.sensing.disabled_keyboard import (
    DiagnosticWriter, DisabledKeyboardDiagnostic, PublishedDisabledSource, diagnostic_profile)
from openarm_control.sensing.observations import publish_snapshot

BASE = 1_800_000_000_000_000_000
MS = 1_000_000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    root = parser.parse_args().output
    root.mkdir(parents=True, exist_ok=False)
    profile = diagnostic_profile(session='synthetic-disabled-smoke', translation_m=.01, yaw_deg=1.,
                                 deadman_key='space', input_timeout_ns=80*MS,
                                 source_mode='synthetic_protocol_fixture')
    image = np.zeros((16,16,3), np.uint8)
    publish_snapshot(root/'observations', session=profile['session'], sequence=0, generation=0,
                     prompt='SYNTHETIC runner smoke, not actual keyboard capture',
                     main_frame=(BASE,image), wrist_frame=(BASE,image), state_timestamp_ns=BASE,
                     model_state=np.zeros(8), raw_motor_rad=np.zeros(8), created_ns=BASE,
                     source_mode='synthetic_protocol_fixture')
    feedback = dict(owner=profile['owner'],interface='can1',session=profile['session'],generation=0,
                    phase='disabled_readonly',motor_status_codes=[0]*8,hardware_control=False,
                    execution_eligible=False,joint_order=['motor_'+str(i) for i in range(1,9)],
                    provenance='synthetic_protocol_fixture',timestamp_ns=BASE,
                    axis_timestamp_ns=[BASE]*8,qpos_rad=[0.]*8,qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8)
    (root/'feedback.json').write_text(json.dumps(feedback),encoding='utf-8')
    writer = DiagnosticWriter(root/'diagnostic',profile)
    diagnostic = DisabledKeyboardDiagnostic(profile,PublishedDisabledSource(root/'observations',root/'feedback.json'),writer)
    try:
        diagnostic.poll_sources(BASE)
        diagnostic.input_event('key_down','space',BASE+1*MS)
        diagnostic.input_event('key_down','w',BASE+2*MS)
        assert diagnostic.sample_intent(BASE+10*MS)['translation_m'][0] == .01
        diagnostic.input_event('key_up','w',BASE+11*MS)
        assert diagnostic.sample_intent(BASE+20*MS)['translation_m'][0] == 0.
        diagnostic.sample_intent(BASE+151*MS)
        diagnostic.input_event('stop',None,BASE+152*MS)
        assert diagnostic.closed and not diagnostic.summary['training_ready']
        print(json.dumps(dict(diagnostic.summary,scope='synthetic_runner_smoke_only')))
    except BaseException as exc:
        diagnostic.abort(BASE+153*MS,exc)
        raise


if __name__ == '__main__':
    main()

