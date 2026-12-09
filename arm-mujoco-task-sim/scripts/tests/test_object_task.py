import json,sys,tempfile,unittest
from unittest.mock import patch
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from runtime import mj,np
from object_task import ObjectTransfer
from object_contract import errors

XML='''<mujoco><option timestep=".001"/><worldbody><geom name="table" type="plane" size="1 1 .1"/>
<body name="tool" pos="0 0 .035"><joint name="x" type="slide" axis="1 0 0"/><joint name="z" type="slide" axis="0 0 1"/>
<inertial pos="0 0 0" mass=".1" diaginertia=".001 .001 .001"/><site name="tcp"/></body>
<body name="item" pos="0 0 .015"><freejoint/><geom name="cube" type="box" size=".015 .015 .015" mass=".1"/></body></worldbody>
<equality><weld name="grasp" body1="tool" body2="item" active="false"/></equality>
<actuator><position joint="x" kp="2000" kv="50"/><position joint="z" kp="2000" kv="50"/></actuator></mujoco>'''

def contract():
 return {'cycles':1,'simulation_scope':'task','task_requirements':{'kind':'object_transfer','object_count':1,'maximum_object_mass_kg':.1},'task_acceptance':{'kind':'object_transfer','tcp_site':'tcp','position_tolerance_m':.005,'capture_tolerance_m':.005,'lift_height_m':.02,'minimum_transport_m':.01,'stable_s':.2,'linear_speed_max_m_s':.02,'angular_speed_max_rad_s':.2,'max_tilt_rad':.1,'objects':[{'body':'item','grasp_equality':'grasp','support_geom':'table','target_position_m':[.1,0,.015],'grasp_offset_tcp_m':[0,0,-.02]}]}}

class ObjectTaskTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);(self.root/'data').mkdir()
  self.m=mj.MjModel.from_xml_string(XML);self.d=mj.MjData(self.m);mj.mj_forward(self.m,self.d)
  self.tracker=None
 def tearDown(self):
  if self.tracker:self.tracker.close()
  self.tmp.cleanup()
 def tracker_init(self,c=None):
  if c is None:c=contract();c['task_requirements']['maximum_object_mass_kg']=float(self.m.body('item').mass[0])
  self.tracker=ObjectTransfer(self.m,self.d,c,self.root);return self.tracker
 def steps(self,seconds,target):
  start=self.d.qpos[:2].copy()
  for k in range(round(seconds/.001)):
   u=min(1,(k+1)*.001/seconds);s=10*u**3-15*u**4+6*u**5
   self.d.ctrl[:]=start+(np.array(target)-start)*s
   self.d.qfrc_applied[1]=9.81*(.1+(float(self.m.body('item').mass[0]) if self.d.eq_active[0] else 0))
   mj.mj_step(self.m,self.d);mj.mj_forward(self.m,self.d);self.tracker.observe(self.d,1)
 def test_actual_physics_capture_lift_transport_release_and_support(self):
  t=self.tracker_init();self.steps(.3,[0,0]);self.d.eq_active[0]=1;t.observe(self.d,1)
  self.steps(1,[0,.05]);self.steps(1,[.1,.05]);self.steps(1,[.1,0]);self.steps(.3,[.1,0]);self.d.eq_active[0]=0;t.observe(self.d,1);self.steps(.5,[.1,0])
  result=t.report(self.d);self.assertEqual(result['status'],'passed',result);self.assertEqual(result['release_order'],['item']);self.assertTrue(result['objects'][0]['supported'])
 def test_actual_physics_five_kg_payload_transfer(self):
  self.m=mj.MjModel.from_xml_string(XML.replace('name="cube" type="box" size=".015 .015 .015" mass=".1"','name="cube" type="box" size=".015 .015 .015" mass="5"'))
  self.d=mj.MjData(self.m);mj.mj_forward(self.m,self.d)
  self.test_actual_physics_capture_lift_transport_release_and_support()
  self.assertEqual(self.tracker.report(self.d)['objects'][0]['mass_kg'],5)

 def test_high_motion_with_stationary_objects_cannot_pass(self):
  t=self.tracker_init();self.steps(.5,[.01,.08]);self.steps(.5,[-.01,.08])
  self.assertEqual(t.report(self.d)['status'],'failed');self.assertFalse(t.report(self.d)['objects'][0]['captured'])
 def test_remote_weld_capture_is_rejected(self):
  t=self.tracker_init();self.d.qpos[0]=.1;mj.mj_forward(self.m,self.d);self.d.eq_active[0]=1;t.observe(self.d,1)
  self.assertEqual(t.failure['reason'],'capture_without_tcp_approach')
 def test_static_objects_and_wrong_mass_rejected_before_running(self):
  self.m=mj.MjModel.from_xml_string(XML.replace('<freejoint/>',''));self.d=mj.MjData(self.m);mj.mj_forward(self.m,self.d)
  with self.assertRaisesRegex(ValueError,'freejoint'):self.tracker_init()
  self.m=mj.MjModel.from_xml_string(XML);self.d=mj.MjData(self.m);mj.mj_forward(self.m,self.d)
  c=contract();c['task_requirements']['maximum_object_mass_kg']=5
  with self.assertRaisesRegex(ValueError,'mass'):self.tracker_init(c)
 def test_no_release_or_wrong_target_cannot_pass(self):
  t=self.tracker_init();self.steps(.2,[0,0]);self.d.eq_active[0]=1;t.observe(self.d,1);self.steps(1,[0,.05]);self.steps(1,[.05,.05])
  self.assertEqual(t.report(self.d)['status'],'failed');self.d.eq_active[0]=0;t.observe(self.d,1)
  self.assertEqual(t.failure['reason'],'release_without_transport_or_at_wrong_target')
 def test_session_rejects_controller_success_without_object_motion(self):
  from run_task import Session
  c=contract();c.update(schema_version='1.0',model_input='synthetic',task_description='搬运一个方块',scene='scene.xml',adapter='code/task.py',asset_manifest='assets.json',strategy_file='strategy.json',robot_joints=['x','z'],end_effector_sites=['tcp'],initial_conditions='model default',mode='headless',cycle_definition='one actual transfer',between_cycles='none',timing='test',success_criteria=['object moved'],physics_approval='synthetic',strategy='test false completion',state_source='MuJoCo',seed=42,dt_s=.001,max_time_s=1,output_root='runs',unresolved=[],confirmation={**{k:True for k in ['mode','cycles','task','assets_physics','strategy','timing','outputs']},'evidence':'synthetic regression'})
  (self.root/'code').mkdir();(self.root/'scene.xml').write_text(XML);(self.root/'assets.json').write_text('{}');(self.root/'strategy.json').write_text('{}');(self.root/'task_contract.json').write_text(json.dumps(c))
  (self.root/'code/task.py').write_text("class Controller:\n def control(self,m,d):return dict(cycle=1,phase='pretend',done=True)\n def evaluate(self,m,d):return dict(success=True,cycles_completed=1)\ndef create(m,d,c,run):return Controller()\n")
  # Isolate the independent task acceptance gate from the separate tool-geometry gate.
  with patch('run_task.GripperCollision') as tool:
   tool.return_value.enabled=False;tool.return_value.report.return_value={'status':'not_applicable'}
   s=Session(self.root)
  s.tick()
  with patch('analyze.analyze'):s.finish()
  self.assertTrue(s.result['evaluation']['success']);self.assertEqual(s.result['status'],'incomplete_or_failed');self.assertEqual(s.result['reason'],'object_acceptance_failed');self.assertEqual(s.result['task_acceptance']['status'],'failed')

 def test_capture_order_cannot_skip_first_item(self):
  xml=XML.replace('</worldbody>','<body name="item2" pos=".2 0 .015"><freejoint/><geom type="box" size=".015 .015 .015" mass=".1"/></body></worldbody>').replace('</equality>','<weld name="grasp2" body1="tool" body2="item2" active="false"/></equality>')
  self.m=mj.MjModel.from_xml_string(xml);self.d=mj.MjData(self.m);mj.mj_forward(self.m,self.d);c=contract();c['task_requirements']['object_count']=2
  c['task_acceptance']['objects'].append({'body':'item2','grasp_equality':'grasp2','support_geom':'table','target_position_m':[.3,0,.015],'grasp_offset_tcp_m':[0,0,-.02]})
  t=self.tracker_init(c);self.d.eq_active[1]=1;t.observe(self.d,1);self.assertEqual(t.failure['reason'],'invalid_capture_order')

 def test_original_tcp_and_capture_offset_cannot_be_moved_to_a_remote_object(self):
  c=contract();c['task_acceptance']['objects'][0]['grasp_offset_tcp_m']=[0,0,-.35];self.assertTrue(errors(c))
  reference=mj.MjModel.from_xml_string(XML);self.m.site_pos[0,0]=.1
  with self.assertRaisesRegex(ValueError,'Original TCP'):ObjectTransfer(self.m,self.d,contract(),self.root,reference_model=reference)

 def test_requirements_are_frozen_and_object_mass_cannot_be_lowered_during_control(self):
  c=contract();t=self.tracker_init(c);c['task_acceptance']['position_tolerance_m']=100
  self.assertEqual(t.spec['position_tolerance_m'],.005)
  self.m.body_mass[self.m.body('item').id]=.001;t.observe(self.d,1);self.assertEqual(t.failure['reason'],'object_physics_changed')

 def test_contract_cannot_omit_independent_acceptance_or_reduce_count(self):
  c=contract();del c['task_acceptance'];self.assertTrue(errors(c))
  c=contract();c['task_requirements']['object_count']=5;self.assertTrue(errors(c))

if __name__=='__main__':unittest.main()
