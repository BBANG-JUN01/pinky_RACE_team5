import ast,math,time,unittest,tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Scan,Observation
from pinky_loop_racer.planning import visible_reach
from pinky_loop_racer.lap_observer import LapObserver
from pinky_loop_racer.experience import Experience
from test_experience import lap
from validation.simulate import World,scenarios

ROOT=Path(__file__).resolve().parents[1]/'pinky_loop_racer'
def source_function(filename,name,namespace):
    tree=ast.parse((ROOT/filename).read_text())
    fn=next(x for x in ast.walk(tree) if isinstance(x,ast.FunctionDef) and x.name==name)
    exec(compile(ast.Module(body=[fn],type_ignores=[]),str(ROOT/filename),'exec'),namespace)
    return namespace[name]

class Audit(unittest.TestCase):
    def test_left_right_exit_ranking(self):
        c=Config()
        for name,sign in [('left90',1),('right90',-1)]:
            world=World(scenarios(.3)[name][0]);obs=Observation(world.scan([.98,0,0],c),c)
            self.assertGreater(visible_reach(obs,sign*1.4),visible_reach(obs,-sign*1.4))
    def test_stationary_record_rate_uses_elapsed_clock(self):
        o=LapObserver(Config())
        for i in range(40):o.update([0,0,0],[1]*72,None,10000+i*.1,0,.1,'DRIVE',False,i)
        self.assertLessEqual(len(o.records),9)
    def test_partial_limit_emits_event(self):
        o=LapObserver(Config());o.update([0,0,0],[1]*72,None,10,0,.1,'DRIVE',False,0)
        e=o.update([0,0,0],[1]*72,None,611,0,.1,'DRIVE',False,1)
        self.assertEqual(e['event'],'PARTIAL_LAP_RESET')
    def test_reference_invalid_length(self):
        with tempfile.TemporaryDirectory() as d:
            e=Experience(Config(memory_dir=d));e.accept(lap());data=dict(e.data)
            for value in [0,-1,float('nan'),float('inf')]:
                data['length_m']=value
                with self.assertRaises(ValueError):e.validate(data)
            e.close()
    def test_all_missing_scan_rejected(self):
        for value in [0.,float('nan'),-float('inf')]:
            with self.assertRaises(ValueError):Observation(Scan(np.full(360,value),-math.pi,math.pi/180,.02,3,0),Config())
    def test_freshness_boundaries(self):
        ns={'time':NS(monotonic=lambda:10.),'ros_now':lambda node:100.,'stamp':lambda msg:msg}
        f=source_function('ros_support.py','fresh',ns)
        for stamp,rx,expected in [(99.9,9.9,True),(99.5,9.9,False),(99.9,9.5,False),(100.1,10,False),(None,10,False)]:
            self.assertEqual(f(None,stamp,rx,.4),expected)
    def test_guard_fault_contracts(self):
        ns={'fresh':lambda node,msg,rx,limit:msg is not None,'math':math,'velocity':lambda msg:msg}
        fault=source_function('guard.py','fault',ns)
        def fake():return NS(cfg=Config(),scan=True,odom=(0.,0.),command=NS(twist=NS(linear=NS(x=.1),angular=NS(z=0.))),scan_rx=1,odom_rx=1,command_rx=1,count_publishers=lambda _:1,count_subscribers=lambda _:1)
        cases=[('scan',None,'SCAN_TIMEOUT'),('odom',None,'ODOM_TIMEOUT'),('command',None,'COMMAND_TIMEOUT'),('odom',(float('nan'),0),'INVALID_ODOM'),('count_publishers',lambda _:2,'OTHER_CMD_VEL_PUBLISHER'),('count_subscribers',lambda _:0,'NO_MOTOR_SUBSCRIBER')]
        self.assertEqual(fault(fake()),'')
        for key,value,expected in cases:
            n=fake();setattr(n,key,value);self.assertEqual(fault(n),expected)
        for value in [-.1,1.,float('nan')]:
            n=fake();n.command.twist.linear.x=value;self.assertEqual(fault(n),'INVALID_COMMAND')
