"""Finite optimization checks use the model generator's actual primitive/fit kernels."""
import json,sys,tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'arm-sim-model-generator/scripts'))
import numpy as np
from arm_sim.model import normalize,InputError
from arm_sim.geometry import build_geometry
from arm_sim.path_geometry import Primitive,mating_regions,in_fit,signed_distance
from arm_sim.collision_review import narrow_phase,project_radius,check_surfaces
from arm_sim.math3d import tf,serializable


def prepare(request,certify=False):
    n=normalize(request)
    with tempfile.TemporaryDirectory(prefix='arm-opt-geometry-') as folder:
        build_geometry(n,Path(folder))
        parts=[Primitive(link,p) for link,g in n['geometry'].items() for p in g['parts'] if p['collision']]
        regions=mating_regions(n,{p.id:p for p in parts})
        surfaces=check_surfaces(n,{p.id:p for p in parts},Path(folder))
        records=[]
        for p in parts:
            records.append({key:getattr(p,key) for key in ['link','name','id','geom','kind','size','visual_size','half','T','role','bore','mesh','samples']})
        native_review=None
        if certify:
            from arm_sim.collision_review import review
            from arm_sim.validation import cases
            native_review=review(n,Path(folder),cases(n))
        return serializable({'native_review':native_review,'model':n['model'],'base_link':n['base_link'],'installation':n['installation'],
                             'parts':records,'fits':[{'parts':list(pair),'region':region} for pair,region in regions.items()],
                             'contact_surfaces':surfaces,'dimensions':n['dimensions'],
                             'scope':'Shared build_geometry/Primitive/mating_regions/narrow_phase; finite states, no CAD or continuous-space proof.'})


def frames_for(bundle,q):
    count=len(q);T=np.broadcast_to(tf(bundle['installation']['base_in_world']),(count,4,4)).copy()
    frames={bundle['base_link']:T.copy()};k=0
    for j in bundle['model']['joints']:
        T=T@tf(j['origin']);motion=np.broadcast_to(np.eye(4),(count,4,4)).copy()
        if j['type']=='revolute':
            axis=np.array(j['axis'],dtype=float);axis/=np.linalg.norm(axis);x,y,z=axis
            K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
            motion[:,:3,:3]=np.eye(3)+np.sin(q[:,k])[:,None,None]*K+(1-np.cos(q[:,k]))[:,None,None]*(K@K);k+=1
        elif j['type']=='prismatic':motion[:,:3,3]=q[:,k,None]*np.array(j['axis']);k+=1
        T=T@motion;frames[j['child']]=T.copy()
    return frames


def separating_gap(a,b,A,B):
    Ra,Rb=A[:3,:3],B[:3,:3];delta=B[:3,3]-A[:3,3]
    axes=np.vstack((Ra.T,Rb.T,np.cross(Ra.T[:,None,:],Rb.T).reshape(-1,3),delta,
                    delta-Ra[:,2]*(delta@Ra[:,2]),delta-Rb[:,2]*(delta@Rb[:,2])))
    lengths=np.linalg.norm(axes,axis=1);dirs=axes[lengths>1e-12]/lengths[lengths>1e-12,None]
    return float(np.max(np.abs(dirs@delta)-project_radius(a,Ra,dirs)-project_radius(b,Rb,dirs)))


def check(bundle,poses,margin,stop_first,obstacles=None):
    parts=[]
    for r in bundle['parts']:
        p=object.__new__(Primitive)
        for key,value in r.items():setattr(p,key,np.asarray(value,dtype=float) if key in ['size','visual_size','half','T','samples'] else value)
        parts.append(p)
    fits={tuple(v['parts']):v['region'] for v in bundle['fits']}
    local=np.asarray([p.T for p in parts]);half=np.asarray([p.half for p in parts]);owners=np.array([p.link for p in parts])
    left,right=np.where(np.triu(owners[:,None]!=owners[None,:],1))
    eligible=[True]*len(poses);findings=[];minimum=None;tested=0;closest=None
    for start in range(0,len(poses),256):
        batch=poses[start:start+256];q=np.asarray([p['q'] for p in batch],dtype=float)
        active=[j for j in bundle['model']['joints'] if j['type']!='fixed']
        if q.shape!=(len(batch),len(active)) or not np.isfinite(q).all():raise ValueError('Invalid joint pose dimensions or nonfinite value')
        if any(np.any(q[:,i]<j['limits'][0]-1e-10) or np.any(q[:,i]>j['limits'][1]+1e-10) for i,j in enumerate(active)):raise ValueError('Requested geometry pose exceeds working limits')
        frames=frames_for(bundle,q);world=np.stack([frames[p.link] for p in parts],axis=1)@local
        centers=world[:,:,:3,3];extents=(np.abs(world[:,:,:3,:3])@half[None,:,:,None])[:,:,:,0]
        for offset,pose in enumerate(batch):
            tested+=1
            gaps=np.abs(centers[offset,left]-centers[offset,right])-extents[offset,left]-extents[offset,right]
            broad=np.all(gaps<margin-1e-12,axis=1)
            far=np.flatnonzero(~broad)
            if len(far):
                distances=np.linalg.norm(np.maximum(gaps[far],0),axis=1);index=int(far[int(np.argmin(distances))]);bound=float(np.min(distances))
                if minimum is None or bound<minimum:
                    minimum=bound;closest={'parts':[parts[left[index]].id,parts[right[index]].id],'stage':pose.get('stage'),'q':pose['q'],'clearance_lower_bound_m':bound,'method':'aabb_separation_lower_bound'}
            for i,k in zip(left[broad],right[broad]):
                a,b,A,B=parts[i],parts[k],world[offset,i],world[offset,k]
                region=fits.get((a.id,b.id))
                if region and in_fit(region,a,b,A,B,1e-10):continue
                gap=separating_gap(a,b,A,B)
                if minimum is None or gap<minimum:
                    minimum=gap;closest={'parts':[a.id,b.id],'stage':pose.get('stage'),'q':pose['q'],'clearance_lower_bound_m':gap,'method':'separating_axis_lower_bound'}
                if gap>=margin-1e-10:continue
                method,depth,witness=narrow_phase(a,b,A,B,1e-10)
                eligible[start+offset]=False
                finding={'parts':[a.id,b.id],'stage':pose.get('stage','pose'),'pose_index':start+offset,'trajectory_id':pose.get('trajectory_id'),
                         'q':pose['q'],'method':method,'overlap_evidence_m':depth,'separating_axis_gap_m':gap,
                         'classification':'penetration' if method not in ['unresolved_candidate','separated_or_touching'] else 'clearance_unresolved',
                         'required_clearance_m':margin,'witness_world_m':witness}
                if len(findings)<24:findings.append(finding)
                if stop_first:return {'status':'failed','tested_poses':tested,'requested_poses':len(poses),'eligible':eligible[:start+offset+1],
                                      'findings':findings,'worst_case':finding,'minimum_clearance_lower_bound_m':minimum,'closest_pair':closest}
                break
            if eligible[start+offset]:
                for oi,obstacle in enumerate(obstacles or []):
                    center=np.asarray(obstacle['center_m'],dtype=float)
                    for pi,part in enumerate(parts):
                        A=world[offset,pi];local_point=(center-A[:3,3])@A[:3,:3]
                        gap=float(signed_distance(part.kind,part.half,np.array([local_point]))[0])-obstacle['radius_m']
                        if minimum is None or gap<minimum:
                            minimum=gap;closest={'parts':[part.id,'obstacle_'+str(oi)],'stage':pose.get('stage'),'q':pose['q'],'clearance_lower_bound_m':gap,'method':'sphere_primitive_distance'}
                        if gap>=margin-1e-10:continue
                        eligible[start+offset]=False
                        finding={'parts':[part.id,'obstacle_'+str(oi)],'stage':pose.get('stage'),'pose_index':start+offset,'trajectory_id':pose.get('trajectory_id'),'q':pose['q'],'method':'sphere_primitive_distance','overlap_evidence_m':max(0.,-gap),'separating_axis_gap_m':gap,'classification':'penetration' if gap<0 else 'clearance_shortfall','required_clearance_m':margin}
                        if len(findings)<24:findings.append(finding)
                        if stop_first:return {'status':'failed','tested_poses':tested,'requested_poses':len(poses),'eligible':eligible[:start+offset+1],'findings':findings,'worst_case':finding,'minimum_clearance_lower_bound_m':minimum,'closest_pair':closest}
                        break
                    if not eligible[start+offset]:break
    bad_surfaces=[s for s in bundle['contact_surfaces'] if s['status']!='passed']
    return {'status':'passed' if all(eligible) and not bad_surfaces else 'failed','tested_poses':tested,'requested_poses':len(poses),
            'eligible':eligible,'findings':findings,'worst_case':min(findings,key=lambda f:f['separating_axis_gap_m'],default=None),
            'minimum_clearance_lower_bound_m':minimum,'closest_pair':closest,'contact_surface_failures':bad_surfaces}


if __name__=='__main__':
    try:
        request=json.load(sys.stdin)
        bundle=request.get('geometry') or prepare(request['input'],request.get('certify',False))
        out={'native_review':bundle['native_review']} if request.get('certify') else {'geometry':bundle} if request.get('prepare_only') else check(bundle,request.get('poses',[]),request.get('clearance_m',0),request.get('stop_first',True),request.get('obstacles',[]))
        print(json.dumps(serializable(out),allow_nan=False))
    except Exception as exc:
        print(json.dumps({'error':str(exc),'code':'INVALID_GEOMETRY' if isinstance(exc,(InputError,ValueError)) else 'GEOMETRY_ENGINE_ERROR'}));sys.exit(1)
