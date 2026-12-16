"""P0.4 因果参考时钟：已生成的区间才允许用于后续控制采样。"""
import numpy as np
from openarm_control.policy.limits import POLICY_MAX_AGE_NS


def reserve_policy_headroom(event, duration_ns, policy_max_age_ns):
    """未来整段都要落在原年龄阈值内；不足时改为本地限加速度制动。

    使用已配置的来源时限，不改观测时间。制动重新经过参考生成器，不能直接截取
    已丢弃动作的终点，否则会在下一段留下一个未执行的参考跳变。
    """
    effective=dict(event)
    reason=None
    if (type(duration_ns) is not int or not 0<duration_ns<=100_000_000
            or type(policy_max_age_ns) is not int or not duration_ns<=policy_max_age_ns<=POLICY_MAX_AGE_NS):
        raise ValueError('Invalid forward duration or relaxed policy age')
    if event['kind']=='action_shadow':
        if type(event.get('observation_ns')) is not int or event['observation_ns']>event['tick_ns']:
            raise ValueError('Invalid policy source timestamp')
        if event['tick_ns']+duration_ns-event['observation_ns']>policy_max_age_ns:
            effective['kind']='hold'
            reason='insufficient_source_age_for_entire_forward_segment'
    return effective,reason


def warm_reference_seed(row):
    """继承原控制器目标，不把承载偏差包含在新参考原点中。"""
    desired=np.asarray(row['desired'],float)
    if desired.shape!=(8,) or not np.isfinite(desired).all():
        raise ValueError('Missing held reference for warm handoff')
    return desired.copy()


def schedule_reference(reference, published_ns, suppression_reason=None):
    if reference['tick_ns']!=published_ns:
        raise ValueError('Cannot publish a future or retimestamped reference')
    duration=round(reference['dt_s']*1e9)
    if duration<=0:raise ValueError('Empty reference interval')
    return dict(reference=reference,published_ns=published_ns,
                start_ns=published_ns,end_ns=published_ns+duration,
                source_suppression_reason=suppression_reason,
                clock_rule='publish_then_execute_next_interval_no_future_samples')


def sample_reference(segment, now_ns):
    if type(now_ns) is not int or not segment['start_ns']<=now_ns<=segment['end_ns']:
        raise ValueError('Reference not yet available or already exhausted')
    r=segment['reference'];t=(now_ns-segment['start_ns'])/1e9
    q0=np.array(r['reference_start_raw']);v0=np.array(r['reference_velocity_start_raw'])
    acceleration=np.array(r['reference_acceleration_raw'])
    return dict(q=q0+v0*t+.5*acceleration*t*t,velocity=v0+acceleration*t,
                published_ns=segment['published_ns'],sampled_ns=now_ns,
                source_kind=r['source_kind'],session=r.get('session'),
                sequence=r.get('sequence'),row=r.get('row'),
                observation_generation=r.get('observation_generation'),
                gripper_value=r.get('gripper_value'),
                observation_ns=r.get('observation_ns'),
                received_ns=r.get('received_ns'),prediction_timing=r.get('prediction_timing'),renewal=r.get('renewal'),
                source_suppression_reason=segment['source_suppression_reason'])
