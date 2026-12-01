"""Reuse the independent passive monitor with this task's narrower envelope."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'ros2_real_left_flow_20261019'))
from can_audit import CANAudit as PreviousAudit
import numpy as np


class DirectionAudit(PreviousAudit):
    def close(self, execute, anchor, joint, excursion_deg=1.):
        result = super().close(execute, anchor)
        result.pop('targets_within_test_envelope')
        targets = {i: [] for i in range(1, 9)}
        gravity_anchor=np.asarray(getattr(self,'gravity_anchor',np.zeros(7)),float)
        for frame in self.frames:
            i = frame['can_id']; data = bytes.fromhex(frame['data_hex'])
            if (not frame['local'] or i not in targets or len(data) != 8
                    or data in (bytes([255] * 7 + [0xFC]), bytes([255] * 7 + [0xFD]),
                                bytes([255] * 7 + [0xFE]))):
                continue
            targets[i].append((frame['timestamp_ns'], ((data[0] << 8) | data[1]) * 25 / 65535 - 12.5))
        gains_ok, feedback_ok = True, True
        peaks, feed = [], []
        latest = {}
        peak_torque = peak_request = peak_error = 0.
        kp_caps = [230,230,190,190,30,30,30,5]
        kd_caps = [2.7,2.7,2.2,2.2,1.5,1.5,1.5,.1]
        peak_kp, peak_kd = [0.] * 8, [0.] * 8
        for f in self.frames:
            b = bytes.fromhex(f['data_hex'])
            if not f['local'] and f['can_id'] == 20 and len(b) == 8 and b[0]&15 == 4:
                if b[0] >> 4 == 1:
                    q = ((b[1]<<8)|b[2])*25/65535-12.5
                    v = ((b[3]<<4)|(b[4]>>4))*20/4095-10
                    torque = (((b[4]&15)<<8)|b[5])*56/4095-28
                    latest = dict(q=q, v=v, torque=torque, stamp=f['timestamp_ns'])
                    peak_torque = max(peak_torque, abs(torque))
                    feedback_ok &= abs(torque) <= 2.1
                    if anchor is not None:
                        feedback_ok &= -np.deg2rad(.15) <= q-anchor[3] <= np.deg2rad(excursion_deg+.25)
                continue
            if (f['local'] and f['can_id'] in range(1,9) and len(b) == 8
                    and b not in [bytes([255]*7+[v]) for v in (252,253,254)]):
                i = f['can_id']
                kp = (((b[3]&15)<<8)|b[4])*500/4095
                kd = ((b[5]<<4)|(b[6]>>4))*5/4095
                ff_code = ((b[6]&15)<<8)|b[7]
                torque_range = [54,54,28,28,10,10,10,10][i-1]
                ff = ff_code*(2*torque_range)/4095-torque_range
                velocity = ((b[2]<<4)|(b[3]>>4))
                gains_ok &= 0 <= kp <= kp_caps[i-1]+.13 and 0 <= kd <= kd_caps[i-1]+.002
                gains_ok &= abs(kd-kp*kd_caps[i-1]/kp_caps[i-1]) <= .012
                peak_kp[i-1] = max(peak_kp[i-1], kp)
                peak_kd[i-1] = max(peak_kd[i-1], kd)
                gains_ok &= velocity in (2047,2048)
                gains_ok &= abs(ff)<=3.014 if i<8 else ff_code==2047
                if i != 4: continue
                feed.append((f['timestamp_ns'],ff)); peaks.append(kp)
                if kp > 0:
                    if not latest or not 0 <= f['timestamp_ns']-latest['stamp'] < 100_000_000:
                        feedback_ok = False
                    else:
                        q = ((b[0]<<8)|b[1])*25/65535-12.5
                        error = abs(q-latest['q'])
                        desired_velocity = velocity*20/4095-10
                        nominal = kp*(q-latest['q'])+kd*(desired_velocity-latest['v'])+ff
                        peak_error = max(peak_error,error); peak_request = max(peak_request,abs(nominal))
                        # Independent socket timing/encoding tolerances are included.
                        feedback_ok &= error <= np.deg2rad(.75)+25/65535
                        feedback_ok &= abs(nominal) <= 2.01
        if execute:
            gains_ok &= all(0 <= cap-p < .13 for cap,p in zip(kp_caps,peak_kp))
            gains_ok &= all(0 <= cap-d < .002 for cap,d in zip(kd_caps,peak_kd))
        bounded, speed_ok = True, True
        quantum = 25 / 65535
        if execute:
            for i, rows in targets.items():
                if not rows or anchor is None:
                    bounded = speed_ok = False
                    continue
                tolerance = quantum + 1e-9
                lo, hi = ((-np.deg2rad(.15), np.deg2rad(excursion_deg)) if i == joint else
                          (-.001, .001) if i == 8 else (-.003, .003))
                bias=-gravity_anchor[i-1]/kp_caps[i-1] if i<8 else 0.
                lo+=min(0.,bias);hi+=max(0.,bias)
                if i==4: lo-=np.deg2rad(.30);hi+=np.deg2rad(.30)
                bounded &= all(lo - tolerance <= q - anchor[i - 1] <= hi + tolerance for _, q in rows)
                speed = np.deg2rad(.25 if i == joint else .10) if i < 8 else .002
                previous_t, previous_q = rows[0]
                for t, q in rows[1:]:
                    dt = (t - previous_t) / 1e9
                    if dt < .2:
                        continue
                    speed_ok &= abs(q - previous_q) <= speed * dt + 2 * quantum + 1e-9
                    previous_t, previous_q = t, q
        else:
            bounded = speed_ok = all(not rows for rows in targets.values())
        result.update(targets_within_single_joint_envelope=bool(bounded),
                      encoded_targets_obey_speed_cap_with_quantization=bool(speed_ok),
                      peer_gains_and_gravity_envelope_valid=bool(gains_ok),
                      feedback_limits_valid=bool(feedback_ok),
                      j4_peak_feedback_torque_nm=peak_torque,
                      j4_peak_nominal_request_nm=peak_request,
                      j4_peak_tracking_error_deg=float(np.rad2deg(peak_error)),
                      peak_encoded_kp=peak_kp, peak_encoded_kd=peak_kd,
                      j4_gravity_feedforward_range_nm=[min((f for _,f in feed),default=0),max((f for _,f in feed),default=0)],
                      target_counts={i: len(rows) for i, rows in targets.items()},
                      position_encoding_quantum_rad=quantum)
        return result
