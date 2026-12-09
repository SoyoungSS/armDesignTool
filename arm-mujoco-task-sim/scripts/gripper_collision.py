"""Geometric default-gripper guard, independent of friction/contact dynamics.

The palm and complete finger opening/closing swept volume are queried against
scene collision assets on an isolated model. The actual robot model is untouched.
"""
import copy
import re
import mujoco as mj
import numpy as np
from default_gripper import DefaultGripper


class GripperCollision:
    def __init__(self, model, data, contract, scene):
        config=copy.deepcopy(contract)
        if config.get('task_acceptance',{}).get('kind')=='object_transfer' and not config.get('collision_policy'):
            raise ValueError('Gripper-equipped object transfer requires a scene collision policy')
        config.setdefault('visual_gripper',{}).pop('mode',None)  # Hiding visuals never disables safety geometry.
        self.tool=DefaultGripper(model,config,{},require_events=False)
        self.enabled=self.tool.enabled;self.reason=self.tool.reason;self.checks=0;self.failure=None
        if not self.enabled:
            if self.reason=='inconsistent_grasp_axes':raise ValueError('Default gripper has inconsistent grasp axes; specify a compatible tool and replan')
            if self.reason=='existing_gripper':
                declared=config.get('visual_gripper',{}).get('collision_geoms',[])
                if not declared:
                    declared=[model.geom(i).name for i in range(model.ngeom) if int(model.geom_bodyid[i]) in self.tool.tool_bodies and re.search(r'gripper|finger|jaw|claw|夹爪',(model.geom(i).name or '')+' '+(model.body(int(model.geom_bodyid[i])).name or ''),re.I)]
                if not declared or not any((model.geom(n).contype or model.geom(n).conaffinity) for n in declared):
                    raise ValueError('Existing gripper needs enabled collision geometry; declare visual_gripper.collision_geoms, not just a visual name or flag')
            return
        self.tool.initialize(data);self.real=model;self.clearance=.001
        spec=mj.MjSpec.from_file(str(scene))
        for i,g in enumerate(spec.geoms):
            if not g.name:g.name=f'__gripper_scene_geom_{i}'
        baseline=spec.compile()
        if (baseline.ngeom!=model.ngeom or baseline.nbody!=model.nbody or baseline.nq!=model.nq or
            any(not np.allclose(getattr(baseline,k),getattr(model,k)) for k in ['geom_type','geom_bodyid','geom_size','geom_pos','geom_quat','body_mass','body_inertia'])):
            raise ValueError('Cannot map default gripper collision scene to the executed model')
        names=[baseline.geom(i).name for i in range(baseline.ngeom)]
        body=spec.body(model.body(self.tool.body).name)
        t=self.tool
        # One conservative OBB covers the complete left/right stroke, including pads.
        # Minimum gap zero covers every permitted object size; only the intended
        # nearby workpiece is checked against its exact exterior instead below.
        proxy_specs=[('palm',[t.start-.006,0,0],[.006,t.open_gap+t.palm_margin,.009])]
        for sign,label in [(-1,'left'),(1,'right')]:
            proxy_specs.append((label,[(t.start+t.end)/2,sign*(t.open_gap+t.outer_thickness)/2,0],[(t.end-t.start)/2,(t.open_gap+t.outer_thickness)/2,.006]))
        self.proxy_names=[]
        for name,pos,size in proxy_specs:
            name='__default_gripper_guard_'+name;self.proxy_names.append(name)
            body.add_geom(name=name,type=mj.mjtGeom.mjGEOM_BOX,size=size,pos=t.body_position(pos),quat=t.quat,
                          mass=0,contype=0,conaffinity=0,group=5)
        self.shadow=spec.compile();self.data=mj.MjData(self.shadow)
        if not np.array_equal(self.shadow.body_mass,model.body_mass) or not np.array_equal(self.shadow.body_inertia,model.body_inertia):
            raise ValueError('Gripper collision guard changed dynamics')
        self.proxies=np.array([self.shadow.geom(n).id for n in self.proxy_names]);self.radii=self.shadow.geom_rbound[self.proxies]
        explicit=set(int(i) for pairs in [model.pair_geom1,model.pair_geom2] for i in pairs)
        self.targets=[i for i in range(model.ngeom) if int(model.geom_bodyid[i]) not in t.tool_bodies and
                      (model.geom_contype[i] or model.geom_conaffinity[i] or i in explicit)]
        self.target_shadow=np.array([self.shadow.geom(names[i]).id for i in self.targets]);self.target_radii=self.shadow.geom_rbound[self.target_shadow]
        self.infinite=np.array([model.geom_type[i] in (mj.mjtGeom.mjGEOM_PLANE,mj.mjtGeom.mjGEOM_HFIELD) for i in self.targets])
        self.task_geoms={name:set(indices) for name,indices in t.object_geoms.items()}
        self.last_q=None;self.last_mocap=None

    def sync(self,data):
        if self.last_q is None or not np.array_equal(self.last_q,data.qpos) or not np.array_equal(self.last_mocap,data.mocap_pos) or not np.array_equal(self.data.mocap_quat,data.mocap_quat):
            self.data.qpos[:]=data.qpos;self.data.mocap_pos[:]=data.mocap_pos;self.data.mocap_quat[:]=data.mocap_quat
            mj.mj_kinematics(self.shadow,self.data);self.last_q=data.qpos.copy();self.last_mocap=data.mocap_pos.copy()

    def surfaces(self,data):
        self.sync(data);return self.data.geom_xpos[self.proxies],self.data.geom_xmat[self.proxies]

    def check(self,data,state):
        self.sync(data);self.checks+=1;t=self.tool;d=self.data;m=self.shadow
        # Permit only the intended workpiece at the declared TCP capture position.
        # The swept volume deliberately includes its opening, so verify that object
        # with the exact closing envelope, while the palm remains checked normally.
        near=set();R=data.site_xmat[t.site].reshape(3,3);tcp=data.site_xpos[t.site]
        candidates=[];held=None
        for name,offset in t.offsets.items():
            declared=t.objects[name].get('grasp_equality')
            if declared and data.eq_active[self.real.equality(declared).id]:held=name
            relative=data.xpos[self.real.body(name).id]-tcp
            closing=R@t.axes[:,1];along=R@t.axes[:,0]
            gap=t.extent(data,name,closing)+abs(relative@closing)
            half_length=t.extent(data,name,along)
            axial=(relative@along-half_length<t.end and relative@along+half_length>t.start)
            error=float(np.linalg.norm(relative-R@offset))
            if axial or error<=.005:candidates.append((error,name,gap))
        selected=next((row for row in candidates if row[1]==held),None) if held else min(candidates,default=None)
        if selected:
            _,name,gap=selected
            if gap>t.open_gap+1e-9:
                distance=self.exact_open_distance(name)
                if distance < -1e-7:
                    self.failure=dict(state,code='gripper_aperture_exceeded',geoms=[name],expected=dict(max_half_opening_m=t.open_gap),measured=dict(required_half_opening_m=gap,exact_finger_distance_m=distance),hint='The fully open finger solids penetrate the workpiece. Resize the tool or replan approach/withdrawal; do not disable the geometry check.')
                    return self.failure
            # Only one actual/nearest operation object may use the jaw channel.
            # All neighbouring objects remain obstacles, even if they also fit.
            near.update(self.task_geoms[name])
        for pindex,pid in enumerate(self.proxies):
            delta=d.geom_xpos[self.target_shadow]-d.geom_xpos[pid];radius=self.target_radii+self.radii[pindex]+self.clearance
            candidates=np.flatnonzero(self.infinite | (np.einsum('ij,ij->i',delta,delta)<=radius**2))
            for index in candidates:
                original=self.targets[index]
                if pindex and original in near:continue  # Intentional jaw closure around this object's exterior.
                distance=mj.mj_geomDistance(m,d,int(pid),int(self.target_shadow[index]),self.clearance,None)
                if distance<self.clearance-1e-9:
                    name=self.real.geom(original).name or f'geom#{original}'
                    self.failure=dict(state,code='gripper_clearance',geoms=[self.proxy_names[pindex],name],
                        expected=dict(min_clearance_m=self.clearance),measured=dict(distance_m=float(distance)),
                        hint='Replan the arm/grasp/tool geometry; palm and complete finger stroke must clear scene assets. Do not disable this check.')
                    return self.failure
        return None

    def exact_open_distance(self,name):
        """Narrow-phase fallback: a projected corner may lie beyond the finger tip."""
        m,d,t=self.shadow,self.data,self.tool;ids=self.proxies[1:]
        saved=[getattr(m,key)[ids].copy() for key in ['geom_pos','geom_size','geom_rbound','geom_aabb']]
        try:
            for sign,pid in zip([-1,1],ids):
                m.geom_pos[pid]=t.body_position([(t.start+t.end)/2,sign*(t.open_gap+t.outer_thickness/2),0])
                m.geom_size[pid]=[(t.end-t.start)/2,t.outer_thickness/2,.006]
                m.geom_rbound[pid]=np.linalg.norm(m.geom_size[pid]);m.geom_aabb[pid,3:]=m.geom_size[pid]
            mj.mj_kinematics(m,d)
            targets=[self.target_shadow[i] for i,original in enumerate(self.targets) if original in self.task_geoms[name]]
            return min((float(mj.mj_geomDistance(m,d,int(pid),int(target),.1,None)) for pid in ids for target in targets),default=.1)
        finally:
            for key,value in zip(['geom_pos','geom_size','geom_rbound','geom_aabb'],saved):getattr(m,key)[ids]=value
            mj.mj_kinematics(m,d)

    def report(self):
        return dict(enabled=self.enabled,reason=self.reason,status=('failed' if self.failure else 'passed' if self.checks else 'not_evaluated') if self.enabled else 'not_applicable',
                    queries=self.checks,scope='Default palm and conservative full finger stroke vs scene collision geometry; ideal grasp, no friction/clamping forces',
                    clearance_m=self.clearance if self.enabled else None,first_violation=self.failure,
                    geometry=[dict(name=self.shadow.geom(int(i)).name,body=self.real.body(self.tool.body).name,pos=self.shadow.geom_pos[i].tolist(),quat=self.shadow.geom_quat[i].tolist(),half_size_m=self.shadow.geom_size[i].tolist()) for i in self.proxies] if self.enabled else [])


if __name__=='__main__':
    import argparse,json
    from pathlib import Path
    parser=argparse.ArgumentParser();parser.add_argument('--project',required=True);parser.add_argument('--out',required=True);args=parser.parse_args()
    project=Path(args.project);contract=json.loads((project/'task_contract.json').read_text());scene=project/contract['scene']
    model=mj.MjModel.from_xml_path(str(scene));data=mj.MjData(model)
    if contract.get('initial_keyframe') is not None:mj.mj_resetDataKeyframe(model,data,model.key(contract['initial_keyframe']).id)
    mj.mj_forward(model,data);guard=GripperCollision(model,data,contract,scene)
    if guard.enabled:guard.check(data,dict(phase='initial',cycle=0,time_s=0.,origin='initial_geometry_review'))
    report=guard.report();report['review_scope']='Initial state only; not full trajectory or task acceptance'
    Path(args.out).write_text(json.dumps(report,ensure_ascii=False,indent=2));print(json.dumps(report,ensure_ascii=False))
