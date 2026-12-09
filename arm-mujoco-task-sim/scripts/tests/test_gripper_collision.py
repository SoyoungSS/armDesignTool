from pathlib import Path
import sys,tempfile,unittest,json
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gripper_collision import GripperCollision,mj,np
from collision_checks import TaskCollisionChecks

class GripperCollisionTests(unittest.TestCase):
    def fixture(self,position='.13 .08 0',dynamic=False):
        temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup);scene=Path(temporary.name)/'scene.xml'
        obstacle=f'<body name="obstacle" pos="{position}"><freejoint/><geom name="obstacle_box" type="box" size=".001 .001 .01" mass="1"/></body>' if dynamic else f'<geom name="obstacle_box" type="box" pos="{position}" size=".001 .001 .01"/>'
        scene.write_text(f'<mujoco><worldbody>{obstacle}<body name="arm"><joint name="J1"/><geom name="arm_geom" type="sphere" size=".01" mass="1"/><site name="tcp" pos=".1 0 0"/></body><body name="item" pos=".15 0 0"><freejoint/><geom name="item_geom" type="box" size=".01 .02 .01" mass="5"/></body></worldbody></mujoco>')
        m=mj.MjModel.from_xml_path(str(scene));d=mj.MjData(m);mj.mj_forward(m,d)
        c=dict(task_acceptance=dict(kind='object_transfer',tcp_site='tcp',objects=[dict(body='item',grasp_offset_tcp_m=[.05,0,0])]),collision_policy=dict(default='forbid',phases=dict(initial=[],move=[])),collision_path_mode='planned')
        return m,d,c,scene

    def test_finger_stroke_hits_asset_even_when_robot_and_object_clear(self):
        m,d,c,scene=self.fixture('.125 .029 0');mass=m.body_mass.copy();geoms=m.ngeom;guard=GripperCollision(m,d,c,scene)
        failure=guard.check(d,dict(origin='runtime',phase='move'));self.assertEqual(failure['code'],'gripper_clearance');self.assertIn('obstacle_box',failure['geoms']);self.assertEqual(m.ngeom,geoms);np.testing.assert_array_equal(mass,m.body_mass)

    def test_clear_scene_and_intended_workpiece_contact_are_allowed(self):
        m,d,c,scene=self.fixture();guard=GripperCollision(m,d,c,scene)
        self.assertIsNone(guard.check(d,dict(origin='runtime',phase='move')));self.assertEqual(guard.report()['status'],'passed')

    def test_visual_opt_out_does_not_disable_geometry_guard(self):
        m,d,c,scene=self.fixture('.125 .029 0');c['visual_gripper']={'mode':'off'};guard=GripperCollision(m,d,c,scene)
        self.assertTrue(guard.enabled);self.assertIsNotNone(guard.check(d,dict(origin='runtime',phase='move')))
        c['visual_gripper']={'existing_gripper':True}
        with self.assertRaisesRegex(ValueError,'collision geometry'):GripperCollision(m,d,c,scene)
        c.pop('collision_policy')
        with self.assertRaisesRegex(ValueError,'collision policy'):GripperCollision(m,d,c,scene)

    def test_intermediate_path_collision_is_detected_with_safe_endpoints(self):
        m,d,c,scene=self.fixture('.092 .092 0')
        scene.write_text(scene.read_text().replace('pos=".15 0 0"','pos=".3 0 0"'))
        m=mj.MjModel.from_xml_path(str(scene));d=mj.MjData(m);mj.mj_forward(m,d);guard=GripperCollision(m,d,c,scene)
        q0=d.qpos.copy();qidx=m.jnt_qposadr[m.joint('J1').id]
        end=mj.MjData(m);end.qpos[:]=q0;end.qpos[qidx]=np.pi/2;mj.mj_forward(m,end)
        self.assertIsNone(guard.check(d,dict(origin='runtime',phase='move')));self.assertIsNone(guard.check(end,dict(origin='runtime',phase='move')))
        class Controller:
            def collision_plan(self,model,data):
                def sample(u):
                    q=q0.copy();q[qidx]=u*np.pi/2;return q
                return [dict(phase='move',cycle=1,sample_qpos=sample,travel_bound_m=.6,resolution_m=.001)]
        checks=TaskCollisionChecks(m,c,guard);checks.initialize(d,Controller(),{})
        self.assertEqual(checks.failure['code'],'gripper_clearance');self.assertEqual(checks.failure['origin'],'path');self.assertGreater(checks.failure['fraction'],0);self.assertLess(checks.failure['fraction'],1);np.testing.assert_array_equal(d.qpos,q0)

    def test_dynamic_asset_intrusion_is_caught_at_runtime(self):
        m,d,c,scene=self.fixture(dynamic=True);guard=GripperCollision(m,d,c,scene)
        self.assertIsNone(guard.check(d,dict(origin='runtime',phase='move')))
        adr=m.jnt_qposadr[m.body_jntadr[m.body('obstacle').id]];d.qpos[adr+1]=.029;mj.mj_forward(m,d)
        self.assertIsNotNone(guard.check(d,dict(origin='runtime',phase='move')))

    def test_released_workpiece_can_exit_the_open_jaw_channel_but_not_cross_a_finger(self):
        m,d,c,scene=self.fixture()
        scene.write_text(scene.read_text().replace('<joint name="J1"/>','<joint name="J1" type="slide" axis="1 0 0"/>'))
        m=mj.MjModel.from_xml_path(str(scene));d=mj.MjData(m);mj.mj_forward(m,d);guard=GripperCollision(m,d,c,scene)
        d.qpos[m.jnt_qposadr[m.joint('J1').id]]=-.01;mj.mj_forward(m,d)
        self.assertIsNone(guard.check(d,dict(origin='runtime',phase='withdraw')))
        adr=m.jnt_qposadr[m.body_jntadr[m.body('item').id]];d.qpos[adr+1]=.04;mj.mj_forward(m,d)
        self.assertIsNotNone(guard.check(d,dict(origin='runtime',phase='withdraw')))

    def test_a_projected_corner_beyond_finger_tip_is_not_a_false_aperture_failure(self):
        m,d,c,scene=self.fixture();guard=GripperCollision(m,d,c,scene)
        adr=m.jnt_qposadr[m.body_jntadr[m.body('item').id]]
        d.qpos[adr:adr+3]=[.166,.007,0];angle=np.deg2rad(20)
        d.qpos[adr+3:adr+7]=[np.cos(angle/2),0,0,np.sin(angle/2)];mj.mj_forward(m,d)
        t=guard.tool;axis=d.site_xmat[t.site].reshape(3,3)@t.axes[:,1]
        projected=t.extent(d,'item',axis)+abs((d.xpos[m.body('item').id]-d.site_xpos[t.site])@axis)
        self.assertGreater(projected,t.open_gap)
        self.assertIsNone(guard.check(d,dict(origin='runtime',phase='withdraw')))

    def test_neighbour_workpiece_is_not_exempted_with_the_operation_object(self):
        m,d,c,scene=self.fixture()
        scene.write_text(scene.read_text().replace('</worldbody>','<body name="neighbour" pos=".125 .024 0"><freejoint/><geom name="neighbour_geom" type="box" size=".002 .002 .002" mass=".1"/></body></worldbody>'))
        c['task_acceptance']['objects'].append(dict(body='neighbour',grasp_offset_tcp_m=[.05,0,0]))
        m=mj.MjModel.from_xml_path(str(scene));d=mj.MjData(m);mj.mj_forward(m,d);guard=GripperCollision(m,d,c,scene)
        failure=guard.check(d,dict(origin='runtime',phase='close'))
        self.assertIsNotNone(failure);self.assertIn('neighbour_geom',failure['geoms'])

    def test_planning_margin_is_enforced_and_does_not_change_runtime_threshold(self):
        m,d,c,scene=self.fixture('.125 .035 0');guard=GripperCollision(m,d,c,scene);q=d.qpos.copy()
        self.assertIsNone(guard.check(d,dict(origin='runtime',phase='move')))
        class Controller:
            def collision_plan(self,model,data):
                return [dict(phase='move',sample_qpos=lambda u:q.copy(),travel_bound_m=0,gripper_clearance_m=.003)]
        checks=TaskCollisionChecks(m,c,guard);checks.initialize(d,Controller(),{})
        self.assertEqual(checks.failure['code'],'gripper_clearance');self.assertEqual(checks.failure['expected']['min_clearance_m'],.003)
        self.assertEqual(guard.clearance,.001)

    def test_planner_cannot_lower_the_runtime_tool_clearance(self):
        m,d,c,scene=self.fixture();guard=GripperCollision(m,d,c,scene);q=d.qpos.copy()
        class Controller:
            def collision_plan(self,model,data):return [dict(phase='move',sample_qpos=lambda u:q.copy(),travel_bound_m=0,gripper_clearance_m=.0001)]
        checks=TaskCollisionChecks(m,c,guard);checks.initialize(d,Controller(),{})
        self.assertEqual(checks.failure['code'],'invalid_collision_input');self.assertEqual(guard.clearance,.001)

if __name__=='__main__':unittest.main()
