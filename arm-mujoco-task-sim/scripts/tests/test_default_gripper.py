from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from default_gripper import DefaultGripper,mj,np


def fixture(extra='', rotated=False):
    quat='0.7071067811865476 0 0 0.7071067811865476' if rotated else '1 0 0 0'
    position='.1 .05 0' if rotated else '.15 0 0'
    model=mj.MjModel.from_xml_string(f'''<mujoco><worldbody><body name="arm"><joint name="J1"/><geom name="arm_visual" type="sphere" size=".01" mass="1"/><site name="tcp" pos=".1 0 0" quat="{quat}"/>{extra}</body><body name="item" pos="{position}"><freejoint/><geom name="item_geom" type="box" size=".01 .02 .01" mass="5"/></body></worldbody></mujoco>''')
    data=mj.MjData(model);mj.mj_forward(model,data)
    contract=dict(task_acceptance=dict(kind='object_transfer',tcp_site='tcp',objects=[dict(body='item',grasp_offset_tcp_m=[.05,0,0])]))
    result=dict(task_acceptance=dict(events=[dict(kind='captured',object='item',time_s=1.,cycle=1),dict(kind='released',object='item',time_s=2.,cycle=1)]))
    return model,data,contract,result


class DefaultGripperTests(unittest.TestCase):
    def test_closed_finger_pads_touch_the_declared_object_envelope(self):
        m,d,c,r=fixture();tool=DefaultGripper(m,c,r);geoms=tool.initialize(d);state=tool.frame(d,1.5,1)
        self.assertEqual(len(geoms),5);self.assertAlmostEqual(state['opening_m'],.04)
        left,right=state['positions'][2],state['positions'][4]
        self.assertAlmostEqual(left[1]+.001,-.02);self.assertAlmostEqual(right[1]-.001,.02)
        self.assertEqual(state['held_object'],'item');self.assertFalse(tool.metadata(3)['physics_modified'])
        self.assertAlmostEqual(tool.end,.052)  # Stop at the grasp plane, not beyond the workpiece bottom.

    def test_opening_is_deterministic_when_seeking_and_replaying(self):
        m,d,c,r=fixture();tool=DefaultGripper(m,c,r);tool.initialize(d)
        held=tool.frame(d,1.5,1);opened=tool.frame(d,2.5,1)
        self.assertGreater(opened['opening_m'],held['opening_m']);self.assertIsNone(opened['held_object'])
        self.assertEqual(tool.frame(d,1.5,1),held)
        self.assertGreater(tool.frame(d,.95,1)['opening_m'],held['opening_m'])
        self.assertIsNone(tool.frame(d,1.5,2)['held_object'])

    def test_overlay_does_not_mutate_scene_or_measured_state(self):
        m,d,c,r=fixture();masses=m.body_mass.copy();inertia=m.body_inertia.copy();q=d.qpos.copy();ngeoms=m.ngeom
        tool=DefaultGripper(m,c,r);tool.initialize(d);tool.frame(d,1.5,1)
        np.testing.assert_array_equal(m.body_mass,masses);np.testing.assert_array_equal(m.body_inertia,inertia);np.testing.assert_array_equal(d.qpos,q);self.assertEqual(ngeoms,m.ngeom)

    def test_tcp_orientation_is_applied_in_body_frame(self):
        m,d,c,r=fixture(rotated=True);tool=DefaultGripper(m,c,r);geoms=tool.initialize(d)
        # A local +X finger extends along body +Y after the TCP's quarter turn.
        self.assertAlmostEqual(geoms[0]['pos'][0],.1);self.assertGreater(geoms[0]['pos'][1],0)
        self.assertAlmostEqual(tool.frame(d,1.5,1)['opening_m'],.02)

    def test_real_gripper_explicit_opt_out_and_missing_events_are_respected(self):
        for marker in ['<geom name="left_finger" type="box" size=".01 .01 .01"/>','<joint name="gripper_slide" type="slide"/>']:
            m,d,c,r=fixture(marker);self.assertEqual(DefaultGripper(m,c,r).reason,'existing_gripper')
        m,d,c,r=fixture();c['visual_gripper']=dict(mode='off');self.assertFalse(DefaultGripper(m,c,r).enabled)
        c['visual_gripper']={};r['task_acceptance']['events']=[];self.assertEqual(DefaultGripper(m,c,r).reason,'no_recorded_grasp_events')
        c['task_acceptance']['kind']='free_motion';self.assertFalse(DefaultGripper(m,c,r).enabled)

    def test_more_opening_can_preserve_outer_geometry_with_declared_thicknesses(self):
        m,d,c,r=fixture();a=DefaultGripper(m,c,r);a.initialize(d)
        c['visual_gripper']=dict(opening_margin_m=.007,finger_thickness_m=.0034,pad_thickness_m=.0016,palm_side_margin_m=.007)
        b=DefaultGripper(m,c,r);b.initialize(d)
        self.assertAlmostEqual(b.open_gap-a.open_gap,.001)
        self.assertAlmostEqual(b.open_gap+b.outer_thickness,a.open_gap+a.outer_thickness)
        self.assertAlmostEqual(b.open_gap+b.palm_margin,a.open_gap+a.palm_margin)
        c['visual_gripper']['finger_thickness_m']=0
        with self.assertRaises(ValueError):DefaultGripper(m,c,r)


if __name__=='__main__':unittest.main()
