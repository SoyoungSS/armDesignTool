from pathlib import Path
from types import SimpleNamespace
import tempfile
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from runtime import mj,np
from control_probe import check


class ControlProbeTests(unittest.TestCase):
    def test_probe_isolated_from_real_state_and_model(self):
        m=mj.MjModel.from_xml_string('<mujoco><worldbody><body><joint name="J1"/><geom type="sphere" size=".05" mass="1"/></body></worldbody><actuator><motor joint="J1"/></actuator></mujoco>');d=mj.MjData(m);d.qpos[0]=.2
        class Controller:
            def control(self, model, data):
                model.body_mass[1]=9;data.ctrl[0]=3
                return dict(cycle=1,phase='test')
        with tempfile.TemporaryDirectory() as directory:
            report=check(SimpleNamespace(create=lambda *args:Controller()),m,d,{},Path(directory))
        self.assertEqual(report['status'],'passed');self.assertEqual(m.body_mass[1],1);self.assertEqual(d.ctrl[0],0);self.assertEqual(d.qpos[0],.2)

    def test_initial_api_error_and_state_overwrite_are_reported(self):
        m=mj.MjModel.from_xml_string('<mujoco><worldbody/></mujoco>');d=mj.MjData(m)
        for mode in ('api','state'):
            class Controller:
                def control(self,model,data):
                    if mode=='api':raise AttributeError('legacy qM')
                    data.time+=1
                    return dict(cycle=1,phase='test')
            with tempfile.TemporaryDirectory() as directory:report=check(SimpleNamespace(create=lambda *args:Controller()),m,d,{},Path(directory))
            self.assertEqual(report['status'],'failed');self.assertEqual(d.time,0)


if __name__=='__main__':unittest.main()
