"""Offline ONLY: original native callbacks/solver with fake Tk, Dora, Arrow, QP.
Real NumPy smoother arithmetic. No CAN modules imported. No GUI or model runtime.
"""
import ast
import contextlib
import importlib.util
import io
import math
from pathlib import Path
import sys
import time
import types
import unittest
from unittest.mock import patch
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "nodes/dora-openarm-keyboard/src"))
EPOCH = "offline-epoch-A"
POSE = [.3,.1,.2,1.,0.,0.,0.,-.2]
Q = [0.,-.1,0.,.5,0.,0.,0.,-.2]

class Array:
    def __init__(self, data, type=None):
        self.data = data
        self.type = type or types.SimpleNamespace(names=[])
    def to_pylist(self):
        return [({k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in row.items()} if isinstance(row,dict) else row) for row in self.data]
    def __iter__(self): return iter(self.data)
    def __len__(self): return len(self.data)
    def __getitem__(self, i): return self.data[i]
    def __array__(self, dtype=None, copy=None): return np.asarray(self.data,dtype=dtype)
class StructArray(Array):
    def field(self,key): return [types.SimpleNamespace(values=self.data[0][key])]

def arrow():
    m=types.ModuleType("pyarrow")
    m.Array=Array; m.StructArray=StructArray
    m.struct=lambda fields:types.SimpleNamespace(names=list(fields) if isinstance(fields,dict) else [x[0] for x in fields])
    m.list_=lambda t: t; m.float32=lambda:"float32"
    m.array=lambda data,type=None:StructArray(data,type) if len(data) and isinstance(data[0],dict) else Array(data,type)
    m.types=types.SimpleNamespace(is_struct=lambda t:bool(t.names))
    return m
PA=arrow()

def metadata(seq=1,epoch=EPOCH,age_ns=0):
    return {"start_epoch":epoch,"command_seq":seq,"sample_time_ns":time.time_ns()-age_ns}
def event(name,field=None,values=None,meta=None):
    val=PA.array([{field:values}],type=PA.struct({field:None})) if field else PA.array(values or [True])
    return {"type":"INPUT","id":name,"value":val,"metadata":meta or metadata()}
def session(phase="active",epoch=EPOCH,captured_qpos=None):
    return event("session",values=[{"start_epoch":epoch,"phase":phase,
        "captured_qpos":list(Q if captured_qpos is None else captured_qpos),
        "captured_sample_time_ns":time.time_ns()}])

class Node:
    def __init__(self,script): self.script=script;self.outputs=[]
    def send_output(self,name,value,metadata=None): self.outputs.append((name,value.to_pylist(),dict(metadata or {})))
    def __iter__(self):
        for item in self.script:
            if callable(item):
                result=item()
                if isinstance(result,dict): yield result
            else: yield item
    def sent(self,name): return [x for x in self.outputs if x[0]==name]

class Widget:
    def __init__(self,*args,**kwargs): self.text=kwargs.get("text")
    def pack(self,**kwargs): pass
    def config(self,**kwargs): self.text=kwargs.get("text",self.text)
class Button(Widget):
    def __init__(self, root, *, command, state, **kwargs):
        super().__init__(root, **kwargs)
        root.button = self
        self.command, self.state = command, state
    def config(self, *, state):
        self.state = state
    def invoke(self):
        if self.state == "normal":
            self.command()
class Tk(Widget):
    current=None
    def __init__(self): Tk.current=self;self.bindings={};self.protocols={};self.jobs={};self.nextid=0
    def title(self,*a):pass
    def geometry(self,*a):pass
    def bind(self,name,fn):self.bindings[name]=fn
    def protocol(self,name,fn):self.protocols[name]=fn
    def focus_force(self):pass
    def update_idletasks(self):pass
    def update(self):pass
    def destroy(self):pass
    def after(self,delay,fn):self.nextid+=1;self.jobs[self.nextid]=fn;return self.nextid
    def after_cancel(self,id):self.jobs.pop(id,None)
    def flush(self):
        jobs=list(self.jobs.values());self.jobs.clear()
        for fn in jobs:fn()
def press(key,state=0): Tk.current.bindings["<KeyPress>"](types.SimpleNamespace(keysym=key,state=state))
def release(key): Tk.current.bindings["<KeyRelease>"](types.SimpleNamespace(keysym=key));Tk.current.flush()
def key(keyname,state=0):return lambda:press(keyname,state)

def fake_kinematics():
    m=types.ModuleType("openarm_control")
    class Kinematics:
        instances=[]
        def __init__(self,setup,*args):
            self.setup=types.SimpleNamespace(sides=["left"]);self.calls=[];self.target=None;self.gripper=0.;self.q=np.zeros(16)
            self._config=types.SimpleNamespace(data=types.SimpleNamespace(qpos=self.q),update=lambda q: self.q.__setitem__(slice(None),q))
            self._joint_resolver=types.SimpleNamespace(set_qpos=lambda q,values,side:q.__setitem__(slice(8,16) if side=="left" else slice(0,8),values))
            Kinematics.instances.append(self)
        def _require_ik(self):return self
        def fk(self,side,q):self.calls.append(("fk",side));return np.array(POSE[:7])
        def sync(self,q):self.q[:]=q
        def set_target(self,side,pose):self.target=pose;self.calls.append(("target",side))
        def set_gripper(self,side,gripper):self.gripper=gripper
        def ready(self):return self.target is not None
        def solve(self):
            self.calls.append(("solve","left"));r=self.q.copy();r[8]+=.001;r[15]=self.gripper;return r
    m.Kinematics=Kinematics;m.setup_from_args=lambda a:None;m.ik_params_from_args=lambda a:None
    m.register_common_args=lambda a:None;m.register_ik_args=lambda a:None
    return m

@contextlib.contextmanager
def loaded(relative,node,kin=None):
    tk=types.ModuleType("tkinter");tk.Tk=Tk;tk.Label=Widget;tk.Button=Button;tk.TclError=RuntimeError
    dora=types.ModuleType("dora");dora.Node=lambda:node
    modules={"pyarrow":PA,"dora":dora,"tkinter":tk}
    if kin: modules['openarm_control']=kin
    with patch.dict(sys.modules,modules):
        spec=importlib.util.spec_from_file_location("native_under_test",ROOT/relative)
        m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
        with contextlib.redirect_stdout(io.StringIO()):yield m

KB='nodes/dora-openarm-keyboard/src/dora_openarm_keyboard/main.py'
IK='nodes/dora-openarm-kinematics/src/dora_openarm_kinematics/ik.py'
FK='nodes/dora-openarm-kinematics/src/dora_openarm_kinematics/fk.py'
SM='nodes/dora-openarm-smoother/src/dora_openarm_smoother/main.py'

def keyboard_prefix():return [session('idle', ''),event('ui_tick'),key('Return'),session(),event('captured_pose','pose',POSE),event('initial_pose','pose',POSE),event('current_position','qpos',Q)]
def echo_ik(node):
    def echo():
        out=node.sent('target_right')[-1];return event('ik_position_right','qpos',Q,out[2])
    return echo

class KeyboardTests(unittest.TestCase):
    def run_kb(self,script):
        node=Node(script)
        with loaded(KB,node) as m:m.main()
        return node
    def test_w_is_x_5mm_no_repeat_and_no_release_return(self):
        script=keyboard_prefix()+[key('w'),key('w'),lambda:release('w')]
        n=self.run_kb(script)
        self.assertEqual(len(n.sent('command')),1)
        self.assertEqual(len(n.sent('target_right')),1)
        self.assertAlmostEqual(n.sent('target_right')[0][1][0]['pose'][0]-POSE[0],.005)
        self.assertEqual(n.sent('target_right')[0][1][0]['pose'][3:],POSE[3:])
        self.assertEqual(len(n.sent('finish_return')),1) # finalizer only, never release
    def test_r_is_z_5mm_and_modes_gripper_rotation_disabled(self):
        n=self.run_kb(keyboard_prefix()+[key('0',4),key('1',4),key('2',4)]+[key(k) for k in 'ghikjl']+[key('r')])
        self.assertEqual(len(n.sent('target_right')),1)
        self.assertAlmostEqual(n.sent('target_right')[0][1][0]['pose'][2]-POSE[2],.005)
        self.assertNotIn('<Control-Key-0>',Tk.current.bindings)
        self.assertEqual(n.sent('move_position_right'),[])
    def test_pending_and_total_envelope_do_not_queue(self):
        n=Node([]);n.script=keyboard_prefix()+[key('w'),echo_ik(n),lambda:release('w'),key('w')]
        with loaded(KB,n) as m:m.main()
        self.assertEqual(len(n.sent('target_right')),1)
        self.assertEqual(len(n.sent('move_position_right')),1)
    def test_epoch_mismatch_cannot_forward_ik(self):
        n=self.run_kb(keyboard_prefix()+[key('w'),event('ik_position_right','qpos',Q,metadata(epoch='old'))])
        self.assertEqual(n.sent('move_position_right'),[])
    def test_stale_pose_no_target(self):
        n=self.run_kb([session(),event('initial_pose','pose',POSE,metadata(age_ns=1_000_000_000)),event('current_position','qpos',Q),key('w')])
        self.assertEqual(n.sent('target_right'),[])
    def test_close_and_escape_explicit_finish_once(self):
        for action in (key('Escape'),lambda:Tk.current.protocols['WM_DELETE_WINDOW']()):
            n=self.run_kb(keyboard_prefix()+[action,key('w')])
            self.assertEqual(len(n.sent('finish_return')),1)
            self.assertEqual(n.sent('finish_return')[0][2]['start_epoch'],EPOCH)
            self.assertEqual(n.sent('target_right'),[])
    def test_stop_latches_old_and_new_epoch(self):
        n=self.run_kb(keyboard_prefix()+[session('returning'),session(),session(epoch='new'),key('w')])
        self.assertEqual(n.sent('target_right'),[])
    def test_x11_repeat_press_cancels_delayed_release(self):
        def x11_release():Tk.current.bindings['<KeyRelease>'](types.SimpleNamespace(keysym='w'))
        n=self.run_kb(keyboard_prefix()+[key('w'),x11_release,key('w')])
        self.assertEqual(len(n.sent('target_right')),1)

class NativeNodeTests(unittest.TestCase):
    def test_ik_left_sync_then_single_solve(self):
        kin=fake_kinematics();target=POSE.copy();target[0]+=.005
        n=Node([session('idle',''),session(),event('target_left','pose',target),event('position_left','qpos',Q),event('target_left','pose',target),event('tick'),event('target_left','pose',target)])
        with loaded(IK,n,kin) as m:m._run(types.SimpleNamespace())
        self.assertEqual(len(n.sent('position_left')),1)
        self.assertEqual(len([x for x in kin.Kinematics.instances[0].calls if x[0]=='solve']),1)
        self.assertAlmostEqual(n.sent('position_left')[0][1][0]['qpos'][0],.001)
        self.assertEqual(n.sent('position_left')[0][2]['start_epoch'],EPOCH)
    def test_ik_rejects_out_of_envelope_gripper_and_finish_replay(self):
        kin=fake_kinematics();big=POSE.copy();big[0]+=.01;grip=POSE.copy();grip[7]+=.1
        n=Node([session(),event('position_left','qpos',Q),event('target_left','pose',big),event('target_left','pose',grip),event('finish_return'),event('target_left','pose',POSE),session(epoch='new'),event('target_left','pose',POSE,metadata(epoch='new'))])
        with loaded(IK,n,kin) as m:m._run(types.SimpleNamespace())
        self.assertEqual(n.sent('position_left'),[])
    def test_fk_propagates_epoch_and_original_sample_timestamp(self):
        kin=fake_kinematics();meta=metadata();n=Node([event('position_left','qpos',Q,meta)])
        with loaded(FK,n,kin) as m:m._run(types.SimpleNamespace())
        self.assertEqual(n.sent('pose_left')[0][2],meta)
    def test_smoother_reuses_real_numeric_algorithm_and_hold(self):
        target=np.array(Q);target[0]+=.01
        script=[session(),event('tick'),event('current_position','qpos',Q),event('target_position','qpos',target)]
        for _ in range(200):script += [lambda:event('current_position','qpos',Q),event('tick')]
        n=Node(script)
        with loaded(SM,n) as m:m.main()
        outputs=n.sent('move_position_right');positions=np.array([x[1][0]['qpos'] for x in outputs])
        self.assertEqual(len(outputs),200)
        self.assertTrue(np.all(np.abs(np.diff(positions[:,0]))<=math.radians(2)*.02+1e-7))
        self.assertAlmostEqual(positions[-1,0],.01,places=6)
        self.assertTrue(np.allclose(positions[-10:,0],.01))
        self.assertTrue(np.allclose(positions[:,7],Q[7]))
        self.assertEqual([x[2]['command_seq'] for x in outputs],list(range(1,201)))
    def test_smoother_no_target_before_start_and_finish_flush(self):
        target=np.array(Q);target[0]+=.001
        n=Node([event('current_position','qpos',Q),event('target_position','qpos',target),event('tick'),session(),event('current_position','qpos',Q),event('target_position','qpos',target),event('tick'),event('finish_return'),event('tick'),session(),event('target_position','qpos',target,metadata(2)),event('tick')])
        with loaded(SM,n) as m:m.main()
        self.assertEqual(len(n.sent('move_position_right')),1)
    def test_smoother_rejects_gripper_wrong_epoch_and_stale_feedback(self):
        target=np.array(Q);target[7]+=.01
        n=Node([session(),event('current_position','qpos',Q),event('target_position','qpos',target),event('target_position','qpos',Q,metadata(2,epoch='old')),event('tick')])
        with loaded(SM,n) as m:m.main()
        self.assertEqual(len(n.sent('move_position_right')),1)
        self.assertTrue(np.allclose(n.sent('move_position_right')[0][1][0]['qpos'],Q))
        self.assertEqual(n.sent('move_position_right')[0][2]['target_seq'],0)

    def test_smoother_stale_feedback_latches_and_never_replays(self):
        stamp=time.time_ns();clock=[stamp]
        meta={"start_epoch":EPOCH,"command_seq":1,"sample_time_ns":stamp}
        target=np.array(Q);target[0]+=.001
        def advance():clock[0]+=201_000_000
        n=Node([session(),event('current_position','qpos',Q,meta),event('target_position','qpos',target,meta),event('tick'),advance,event('tick'),lambda:event('current_position','qpos',Q),lambda:event('target_position','qpos',target,metadata(2)),event('tick')])
        with loaded(SM,n) as m:
            with patch.object(m.time,'time_ns',lambda:clock[0]):m.main()
        self.assertEqual(len(n.sent('move_position_right')),1)
    def test_smoother_total_joint_envelope_is_tightened(self):
        target=np.array(Q);target[0]+=1.
        script=[session(),event('current_position','qpos',Q),event('target_position','qpos',target)]
        for _ in range(200):script += [lambda:event('current_position','qpos',Q),event('tick')]
        n=Node(script)
        with loaded(SM,n) as m:m.main()
        positions=np.array([x[1][0]['qpos'] for x in n.sent('move_position_right')])
        self.assertLessEqual(np.max(positions[:,0]),.05+1e-7)
        self.assertAlmostEqual(positions[-1,0],.05,places=6)
    def test_smoother_restart_new_process_will_not_replay_without_new_target(self):
        n=Node([session(epoch='new'),event('current_position','qpos',Q,metadata(epoch='new')),event('target_position','qpos',Q,metadata(epoch='old')),event('tick')])
        with loaded(SM,n) as m:m.main()
        self.assertEqual(len(n.sent('move_position_right')),1)
        self.assertTrue(np.allclose(n.sent('move_position_right')[0][1][0]['qpos'],Q))
        self.assertEqual(n.sent('move_position_right')[0][2]['target_seq'],0)

    def test_smoother_initial_hold_no_key_for_400ms_then_target(self):
        now=time.time_ns();clock=[now]
        def advance():clock[0]+=20_000_000
        script=[event('tick'),event('current_position','qpos',Q),event('tick'),session(),event('tick')]
        for _ in range(20):script += [advance,lambda:event('current_position','qpos',Q),event('tick')]
        target=np.array(Q);target[0]+=.001
        script += [lambda:event('target_position','qpos',target),advance,lambda:event('current_position','qpos',Q),event('tick')]
        n=Node(script)
        with loaded(SM,n) as m:
            with patch.object(m.time,'time_ns',lambda:clock[0]):m.main()
        outputs=n.sent('move_position_right')
        self.assertEqual(len(outputs),21)
        self.assertTrue(all(np.allclose(x[1][0]['qpos'],Q) for x in outputs[:20]))
        self.assertTrue(all(x[2]['target_seq']==0 for x in outputs[:20]))
        self.assertGreater(outputs[-1][1][0]['qpos'][0],Q[0])
        self.assertEqual(outputs[-1][2]['target_seq'],1)

    def test_immutable_capture_gripper_survives_post_ramp_drift(self):
        live=np.array(Q);live[0]+=.001;live[7]+=.001
        n=Node([session(),event('current_position','qpos',live),event('tick')])
        with loaded(SM,n) as m:m.main()
        hold=n.sent('move_position_right')[0][1][0]['qpos']
        self.assertTrue(np.allclose(hold,Q))
        kin=fake_kinematics();target=POSE.copy();target[0]+=.005
        n=Node([session(),event('position_left','qpos',live),event('target_left','pose',target)])
        with loaded(IK,n,kin) as m:m._run(types.SimpleNamespace())
        self.assertAlmostEqual(n.sent('position_left')[0][1][0]['qpos'][7],Q[7])
    def test_missing_capture_fails_closed_in_frontends(self):
        malformed=event('session',values=[{'start_epoch':EPOCH,'phase':'active'}])
        for filename in (SM,IK):
            n=Node([malformed,event('current_position','qpos',Q),event('position_left','qpos',Q),event('target_left','pose',POSE),event('tick')])
            with loaded(filename,n,fake_kinematics()) as m:
                if filename==SM:m.main()
                else:m._run(types.SimpleNamespace())
            self.assertFalse(n.sent('move_position_right') or n.sent('position_left'))
    def test_fk_capture_timestamp_never_becomes_live_timestamp(self):
        kin=fake_kinematics();capture=session();old=time.time_ns()-2_000_000_000
        capture['value'].data[0]['captured_sample_time_ns']=old
        live=np.array(Q);live[7]+=.001
        meta=metadata();n=Node([capture,event('position_left','qpos',live,meta)])
        with loaded(FK,n,kin) as m:m._run(types.SimpleNamespace())
        self.assertEqual(n.sent('captured_pose')[-1][2]['captured_sample_time_ns'],old)
        self.assertNotIn('sample_time_ns',n.sent('captured_pose')[-1][2])
        self.assertEqual(n.sent('pose_left')[-1][2]['sample_time_ns'],meta['sample_time_ns'])
        self.assertAlmostEqual(n.sent('captured_pose')[-1][1][0]['pose'][7],Q[7])

class NativeSolverTests(unittest.TestCase):
    def solver(self,fail=False):
        source=(ROOT/'lib/openarm_control/src/openarm_control/kinematics.py').read_text(encoding='utf-8')
        tree=ast.parse(source);cls=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='_IKSolver')
        method=next(x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name=='solve')
        class NoSolutionFound(Exception):pass
        calls=[]
        def solve_ik(*args,**kwargs):
            calls.append(args[2])
            if fail:raise NoSolutionFound()
            return np.ones(14)
        q=np.zeros(14)
        cfg=types.SimpleNamespace(data=types.SimpleNamespace(qpos=q),integrate_inplace=lambda vel,dt:q.__iadd__(vel*dt),update=lambda q:cfg.data.qpos.__setitem__(slice(None),q))
        obj=types.SimpleNamespace(_tasks={},_posture_cost=0.,_nullspace_tasks={},_kinetic_energy_task=None,_freeze_task=None,_config=cfg,_singularity_limits={},_sides=['left'],_max_iters=5,_substep_dt=.004/5,_solver_name='fake',_limits=[],_damping=.001,_joint_resolver=types.SimpleNamespace(get_driver=lambda q,s:(q[:7] if s=='right' else q[7:],None)),_gripper=[.1,-.2])
        env={'np':np,'mink':types.SimpleNamespace(solve_ik=solve_ik,exceptions=types.SimpleNamespace(NoSolutionFound=NoSolutionFound))}
        exec(compile(ast.Module(body=[method],type_ignores=[]),'<original native solve method>','exec'),env)
        with contextlib.redirect_stdout(io.StringIO()):result=env['solve'](obj)
        return result,calls,q
    def test_original_solver_substep_dt_and_gripper_passthrough_fake_qp(self):
        r,calls,q=self.solver();self.assertEqual(len(calls),5);self.assertTrue(np.allclose(q,.004));self.assertAlmostEqual(r[15],-.2,places=6)
    def test_original_solver_failure_restores_state_fake_qp(self):
        r,calls,q=self.solver(True);self.assertIsNone(r);self.assertTrue(np.all(q==0))

class ConfigurationTests(unittest.TestCase):
    def test_left_graph_no_build_hooks_or_right_follower(self):
        y=yaml.safe_load((ROOT/'dataflow-left-cartesian.yaml').read_text());nodes={x['id']:x for x in y['nodes']}
        self.assertEqual(set(nodes),{'follower-left','fk','ik','keyboard','smoother'})
        self.assertTrue(all('build' not in x for x in nodes.values()))
        self.assertIn('--profile left-safe',nodes['follower-left']['args']);self.assertNotIn('--start-on-startup',nodes['follower-left']['args'])
        self.assertEqual(nodes['ik']['inputs']['target_left'],'keyboard/target_right')
        self.assertEqual(nodes['keyboard']['inputs']['ik_position_right'],'ik/position_left')
    def test_disabled_all_mit_profile_preserves_native_calibration_limits(self):
        original=yaml.safe_load((ROOT/'lib/openarm_driver/src/openarm_driver/configs/openarm_cell_higher_pd_zero_offset.yaml').read_text())
        config=yaml.safe_load((ROOT/'configs/left-safe-native.yaml').read_text())
        for field in ('joint_limits','joint_offsets','control_gains','motor_config'):
            self.assertEqual(config[field],original[field])
        self.assertFalse(config['gripper_posforce'])
        self.assertEqual(config['start']['moves'],[]);self.assertEqual(config['stop']['moves'],[])
        self.assertFalse(config['left_safe']['hardware_enabled'])
        self.assertIsNone(config['left_safe']['support_plan'])
        self.assertEqual(config['can_interface']['left_arm'],'can1')
        self.assertTrue(all(x<=.001 for x in config['joint_delta_position_limits']))
        self.assertTrue(all(x<=.05 for x in config['joint_velocity_limits']))
    def test_original_solver_library_unchanged(self):
        import hashlib,json
        manifest=json.loads((ROOT/'provenance/source-manifest.json').read_text())
        files=[x for x in manifest['files'] if x['path'].startswith('lib/openarm_control/')]
        self.assertGreater(len(files),10)
        for x in files:self.assertEqual(hashlib.sha256((ROOT/x['path']).read_bytes()).hexdigest(),x['sha256'])

if __name__=='__main__':unittest.main(verbosity=2)
