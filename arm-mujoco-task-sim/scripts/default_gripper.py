"""Default two-finger *visual* tool for recorded ideal-weld object transfers.

No scene, mass, collision mask, TCP, constraint or recorded state is modified.
Geometry is attached in the original TCP body frame. Actual grasp/release events
select its opening; no held state is inferred from mere proximity.
"""
import re
import mujoco as mj
import numpy as np


class DefaultGripper:
    def __init__(self, model, contract, result, require_events=True):
        self.m = model
        self.reason = None
        self.enabled = False
        options = contract.get('visual_gripper', {})
        def dimension(key, default, low, high):
            value=options.get(key,default)
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not np.isfinite(value) or not low<=value<=high:
                raise ValueError(f'visual_gripper.{key} must be finite within [{low}, {high}] metres')
            return float(value)
        self.open_margin=dimension('opening_margin_m',.006,.001,.02)
        self.finger_thickness=dimension('finger_thickness_m',.004,.002,.02)
        self.pad_thickness=dimension('pad_thickness_m',.002,.0005,.005)
        self.palm_margin=dimension('palm_side_margin_m',.008,.004,.02)
        self.outer_thickness=self.finger_thickness+self.pad_thickness
        if options.get('mode') == 'off':
            self.reason = 'disabled_by_contract'; return
        acceptance = contract.get('task_acceptance', {})
        if acceptance.get('kind') != 'object_transfer':
            self.reason = 'not_an_object_transfer'; return
        self.site = model.site(acceptance['tcp_site']).id
        self.body = int(model.site_bodyid[self.site])
        weld=int(model.body_weldid[self.body])
        self.tool_bodies={i for i in range(model.nbody) if weld and int(model.body_weldid[i])==weld} or {self.body}
        for i in range(model.nbody):
            if int(model.body_parentid[i]) in self.tool_bodies:self.tool_bodies.add(i)
        names = [model.body(i).name or '' for i in self.tool_bodies] + [model.geom(i).name or '' for i in range(model.ngeom) if int(model.geom_bodyid[i]) in self.tool_bodies] + [model.joint(i).name or '' for i in range(model.njnt) if int(model.jnt_bodyid[i]) in self.tool_bodies]
        if options.get('existing_gripper') or any(re.search(r'gripper|finger|jaw|claw|夹爪', n, re.I) for n in names):
            self.reason = 'existing_gripper'; return
        self.objects = {o['body']: o for o in acceptance['objects']}
        self.events = sorted(result.get('task_acceptance', {}).get('events', []), key=lambda e: e['time_s'])
        if not self.events and require_events:
            self.reason = 'no_recorded_grasp_events'; return
        first = np.asarray(next(iter(self.objects.values()))['grasp_offset_tcp_m'], float)
        axis = first / np.linalg.norm(first) if np.linalg.norm(first) > 1e-8 else np.array([1., 0, 0])
        closing = np.array([0., 1, 0]) if abs(axis[1]) < .85 else np.array([0., 0, 1])
        closing -= axis * (closing @ axis); closing /= np.linalg.norm(closing)
        self.axes = np.column_stack([axis, closing, np.cross(axis, closing)])
        self.offsets = {name: np.asarray(o['grasp_offset_tcp_m'], float) for name, o in self.objects.items()}
        # A single mounted gripper must have a consistent physical approach axis.
        if any(np.linalg.norm(v-axis*(v@axis)) > .005 or v@axis < -.001 for v in self.offsets.values()):
            self.reason = 'inconsistent_grasp_axes'; return
        self.object_geoms = {}
        for name in self.objects:
            root = model.body(name).id; descendants = {root}
            for i in range(root+1, model.nbody):
                if int(model.body_parentid[i]) in descendants: descendants.add(i)
            geoms = [i for i in range(model.ngeom) if int(model.geom_bodyid[i]) in descendants]
            physical = [i for i in geoms if model.geom_contype[i] or model.geom_conaffinity[i]]
            self.object_geoms[name] = physical or geoms
        self.enabled = True

    def extent(self, data, name, axis):
        origin = data.xpos[self.m.body(name).id]
        bound = .003
        for i in self.object_geoms[name]:
            R = data.geom_xmat[i].reshape(3, 3)
            center, half = self.m.geom_aabb[i, :3], self.m.geom_aabb[i, 3:]
            bound = max(bound, abs((data.geom_xpos[i] + R@center-origin)@axis) + np.abs(R.T@axis)@half)
        return float(bound)

    def initialize(self, data):
        R = data.site_xmat[self.site].reshape(3, 3)
        extents = [self.extent(data, name, R@self.axes[:, 1]) for name in self.objects]
        self.open_gap = max(extents) + self.open_margin
        # Fingers reach the grasp centre, not the far side of the workpiece:
        # extending by the object's entire half-depth can spear its support table.
        along = max(self.offsets[n]@self.axes[:, 0] for n in self.objects)
        self.start = min(.012, min(self.offsets[n]@self.axes[:, 0] - self.extent(data, n, R@self.axes[:, 0]) for n in self.objects)-.004)
        self.end = max(along+.002, self.start+.025)
        self.site_rotation = np.empty(9); mj.mju_quat2Mat(self.site_rotation, self.m.site_quat[self.site])
        self.tool_rotation = self.site_rotation.reshape(3, 3)@self.axes
        quat = np.empty(4); mj.mju_mat2Quat(quat, self.tool_rotation.ravel()); self.quat = quat.tolist()
        self.geoms = [self.geom('palm', [self.start-.006, 0, 0], [.006, self.open_gap+self.palm_margin, .009], [.23,.29,.34,1])]
        for sign, name in [(-1,'left'), (1,'right')]:
            self.geoms.append(self.geom(name+'_finger', [(self.start+self.end)/2, sign*(self.open_gap+self.pad_thickness+self.finger_thickness/2), 0], [(self.end-self.start)/2,self.finger_thickness/2,.006], [.72,.76,.80,1]))
            self.geoms.append(self.geom(name+'_pad', [(self.end+self.start)/2, sign*(self.open_gap+self.pad_thickness/2), 0], [(self.end-self.start)/2,self.pad_thickness/2,.006], [.10,.13,.16,1]))
        return self.geoms

    def body_position(self, local):
        return (self.m.site_pos[self.site] + self.tool_rotation@local).round(7).tolist()

    def geom(self, name, pos, size, rgba):
        return dict(name='default_visual_gripper_'+name, body=self.body, kind='box',
                    pos=self.body_position(pos), size=size, quat=self.quat, rgba=rgba,
                    visual_only=True)

    def frame(self, data, t, cycle):
        held = None; released = None; future = None
        events = [e for e in self.events if e.get('cycle', 1) == cycle and e.get('object') in self.objects]
        for event in events:
            if event['time_s'] > t:
                if event['kind'] == 'captured' and event['time_s']-t < .12: future = event
                break
            if event['kind'] == 'captured': held = event['object']; released = None
            elif event['kind'] == 'released': held = None; released = event
        target = held or (released['object'] if released and t-released['time_s'] < .12 else None) or (future['object'] if future else None)
        gap = self.open_gap
        if target:
            axis = data.site_xmat[self.site].reshape(3,3)@self.axes[:,1]
            closed = min(self.open_gap,self.extent(data, target, axis)+abs((data.xpos[self.m.body(target).id]-data.site_xpos[self.site])@axis))
            fraction = 1. if held else max(0., 1-(t-released['time_s'])/.12) if released else max(0.,1-(future['time_s']-t)/.12)
            gap = self.open_gap + fraction*(closed-self.open_gap)
        positions = [self.geoms[0]['pos']]
        for sign in [-1,1]:
            positions.extend([self.body_position([(self.start+self.end)/2,sign*(gap+self.pad_thickness+self.finger_thickness/2),0]),
                              self.body_position([(self.start+self.end)/2,sign*(gap+self.pad_thickness/2),0])])
        return dict(positions=positions, held_object=held, opening_m=round(2*gap,7))

    def metadata(self, start_index):
        return dict(enabled=self.enabled, reason=self.reason,
                    label='默认夹爪 · 理想夹持，不计算摩擦/夹紧力',
                    scope='visual_only_ideal_grasp', physics_modified=False,
                    geom_start=start_index, geom_count=len(self.geoms) if self.enabled else 0)
