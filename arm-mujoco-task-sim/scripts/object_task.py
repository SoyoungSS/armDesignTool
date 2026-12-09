"""Independent acceptance of actual object transfer, from MuJoCo state only."""
import copy,csv
from runtime import mj,np
from object_contract import errors

class ObjectTransfer:
    def __init__(self,model,data,contract,run,reference_model=None):
        issues=errors(contract)
        if issues:raise ValueError('; '.join(issues))
        self.m=model;self.spec=copy.deepcopy(contract['task_acceptance']);self.required_cycles=contract['cycles']
        self.site=model.site(self.spec['tcp_site']).id;self.tool=int(model.site_bodyid[self.site])
        if reference_model is not None:
            original=reference_model.site(self.spec['tcp_site']).id
            if model.body(self.tool).name!=reference_model.body(int(reference_model.site_bodyid[original])).name or not np.allclose(model.site_pos[self.site],reference_model.site_pos[original],rtol=0,atol=1e-9) or not np.allclose(model.site_quat[self.site],reference_model.site_quat[original],rtol=0,atol=1e-9):raise ValueError('Original TCP location and body must not be changed')
        self.items=[];self.failure=None;self.cycle=1;self.completed=[];self.events=[];self.release_order=[]
        for source in self.spec['objects']:
            bid=model.body(source['body']).id;eid=model.equality(source['grasp_equality']).id;support=model.geom(source['support_geom']).id
            if int(model.body_jntnum[bid])!=1 or int(model.jnt_type[model.body_jntadr[bid]])!=int(mj.mjtJoint.mjJNT_FREE):raise ValueError('Transfer object must have its own freejoint: '+source['body'])
            if int(model.eq_type[eid])!=int(mj.mjtEq.mjEQ_WELD) or {int(model.eq_obj1id[eid]),int(model.eq_obj2id[eid])}!={bid,self.tool}:raise ValueError('Grasp weld must connect the object to the TCP body')
            support_body=int(model.geom_bodyid[support]);ancestor=support_body
            while ancestor:
                if int(model.body_jntnum[ancestor]):raise ValueError('Placement support must be fixed to world')
                ancestor=int(model.body_parentid[ancestor])
            if data.eq_active[eid]:raise ValueError('Object must initially be released')
            descendants={i for i in range(model.nbody) if self.descendant(i,bid)}
            geoms={i for i in range(model.ngeom) if int(model.geom_bodyid[i]) in descendants}
            self.items.append(dict(source=source,body=bid,equality=eid,support=support,geoms=geoms,mass_kg=float(model.body_subtreemass[bid]),bodies=sorted(descendants),original_masses=model.body_mass[sorted(descendants)].copy(),original_inertias=model.body_inertia[sorted(descendants)].copy()))
        maximum=contract.get('task_requirements',{}).get('maximum_object_mass_kg')
        if maximum is not None and abs(max(i['mass_kg'] for i in self.items)-maximum)>max(1e-6,maximum*1e-6):raise ValueError('Actual maximum object mass differs from user requirement')
        self.reset(data)
        for item in self.items:
            if np.linalg.norm(item['initial']-item['target'])<self.spec['minimum_transport_m']:raise ValueError('Initial objects must differ from their placement targets')
        self.stream=(run/'data/object_states.csv').open('w',newline='',encoding='utf8');self.writer=csv.writer(self.stream)
        self.writer.writerow(['time_s','cycle','object','x_m','y_m','z_m','target_error_m','grasp_active','lifted','released','supported'])
        self.next_sample=0.

    def descendant(self,body,ancestor):
        while body and body!=ancestor:body=int(self.m.body_parentid[body])
        return body==ancestor

    def reset(self,data):
        self.release_order=[]
        for item in self.items:
            item.update(initial=data.xpos[item['body']].copy(),target=np.array(item['source']['target_position_m']),captured=False,lifted=False,transported=False,released=False,active=False,stable_since=None)

    def supported(self,data,item):
        for index in range(data.ncon):
            contact=data.contact[index];a,b=int(contact.geom1),int(contact.geom2)
            if (a==item['support'] and b in item['geoms']) or (b==item['support'] and a in item['geoms']):
                force=np.zeros(6);mj.mj_contactForce(self.m,data,index,force)
                if force[0]>1e-5:return True
        return False

    def stable(self,data,item):
        v=np.zeros(6);mj.mj_objectVelocity(self.m,data,mj.mjtObj.mjOBJ_BODY,item['body'],v,0)
        normal=data.geom_xmat[item['support']].reshape(3,3)[:,2]
        up=data.xmat[item['body']].reshape(3,3)[:,2]
        return bool(item['released'] and not data.eq_active[item['equality']] and self.supported(data,item)
                    and np.linalg.norm(data.xpos[item['body']]-item['target'])<=self.spec['position_tolerance_m']
                    and np.linalg.norm(v[3:])<=self.spec['linear_speed_max_m_s'] and np.linalg.norm(v[:3])<=self.spec['angular_speed_max_rad_s']
                    and float(normal@up)>=np.cos(self.spec['max_tilt_rad']))

    def fail(self,reason,item,data):
        self.failure={'reason':reason,'object':item['source']['body'],'time_s':float(data.time),'cycle':self.cycle}

    def observe(self,data,cycle):
        if self.failure:return
        if cycle!=self.cycle:
            if cycle!=self.cycle+1 or not self.cycle_passed(data):
                self.failure={'reason':'cycle_changed_before_objects_complete','cycle':cycle};return
            self.completed.append(self.cycle);self.cycle=cycle;self.reset(data)
        t=float(data.time)
        for index,item in enumerate(self.items):
            if not np.array_equal(self.m.body_mass[item['bodies']],item['original_masses']) or not np.array_equal(self.m.body_inertia[item['bodies']],item['original_inertias']):self.fail('object_physics_changed',item,data);return
            active=bool(data.eq_active[item['equality']]);position=data.xpos[item['body']]
            if active and not item['active']:
                expected=data.site_xpos[self.site]+data.site_xmat[self.site].reshape(3,3)@item['source']['grasp_offset_tcp_m']
                if item['captured'] or len(self.release_order)!=index or any(i['active'] for i in self.items):self.fail('invalid_capture_order',item,data);return
                if np.linalg.norm(position-expected)>self.spec['capture_tolerance_m']:self.fail('capture_without_tcp_approach',item,data);return
                body_v=np.zeros(6);tcp_v=np.zeros(6)
                mj.mj_objectVelocity(self.m,data,mj.mjtObj.mjOBJ_BODY,item['body'],body_v,0);mj.mj_objectVelocity(self.m,data,mj.mjtObj.mjOBJ_SITE,self.site,tcp_v,0)
                if np.linalg.norm(body_v[3:]-tcp_v[3:])>.05:self.fail('capture_relative_speed_exceeded',item,data);return
                item['captured']=True;self.events.append(dict(kind='captured',object=item['source']['body'],time_s=t,cycle=cycle))
            if active:
                normal=data.geom_xmat[item['support']].reshape(3,3)[:,2]
                if float((position-item['initial'])@normal)>=self.spec['lift_height_m']:item['lifted']=True
                if np.linalg.norm(position-item['initial'])>=self.spec['minimum_transport_m']:item['transported']=True
            if item['active'] and not active:
                if not item['lifted'] or not item['transported'] or np.linalg.norm(position-item['target'])>self.spec['position_tolerance_m']:self.fail('release_without_transport_or_at_wrong_target',item,data);return
                item['released']=True;self.release_order.append(item['source']['body']);self.events.append(dict(kind='released',object=item['source']['body'],time_s=t,cycle=cycle))
            item['active']=active
            if self.stable(data,item):
                if item['stable_since'] is None:item['stable_since']=t
            else:item['stable_since']=None
        if t+1e-9>=self.next_sample:
            for item in self.items:self.writer.writerow([t,cycle,item['source']['body'],*data.xpos[item['body']],float(np.linalg.norm(data.xpos[item['body']]-item['target'])),item['active'],item['lifted'],item['released'],self.supported(data,item)])
            self.next_sample=t+.04

    def cycle_passed(self,data):
        return not self.failure and len(self.release_order)==len(self.items) and all(self.stable(data,i) and i['stable_since'] is not None and float(data.time)-i['stable_since']>=self.spec['stable_s'] for i in self.items)

    def item_report(self,data,item):
        v=np.zeros(6);mj.mj_objectVelocity(self.m,data,mj.mjtObj.mjOBJ_BODY,item['body'],v,0)
        normal=data.geom_xmat[item['support']].reshape(3,3)[:,2];up=data.xmat[item['body']].reshape(3,3)[:,2]
        return {'body':item['source']['body'],'mass_kg':item['mass_kg'],'captured':item['captured'],'lifted':item['lifted'],'transported':item['transported'],'released':item['released'],'supported':self.supported(data,item),
                'initial_position_m':item['initial'].tolist(),'target_position_m':item['target'].tolist(),'actual_position_m':data.xpos[item['body']].tolist(),'target_error_m':float(np.linalg.norm(data.xpos[item['body']]-item['target'])),
                'linear_speed_m_s':float(np.linalg.norm(v[3:])),'angular_speed_rad_s':float(np.linalg.norm(v[:3])),'tilt_rad':float(np.arccos(np.clip(normal@up,-1,1))),
                'stable_duration_s':float(data.time)-item['stable_since'] if item['stable_since'] is not None else 0.}

    def report(self,data):
        passed=self.cycle==self.required_cycles and len(self.completed)==self.required_cycles-1 and self.cycle_passed(data)
        return {'status':'passed' if passed else 'failed','source':'independent MuJoCo object states; not controller.evaluate',
                'cycles_completed':len(self.completed)+(1 if self.cycle_passed(data) else 0),'object_count':len(self.items),'failure':self.failure if self.failure else (None if passed else {'reason':'objects_not_transferred_or_not_stably_placed'}),'release_order':self.release_order,'events':self.events,
                'objects':[self.item_report(data,item) for item in self.items]}

    def close(self):self.stream.close()
