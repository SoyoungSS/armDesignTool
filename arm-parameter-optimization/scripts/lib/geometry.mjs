import {forward,jacobian,rpy,mv,add,sub,norm,scale,dot} from '../../../shared/kinematics/serial.mjs';
import {singularValues} from '../../../shared/kinematics/singularity.mjs';
const clamp=x=>Math.min(1,Math.max(0,x));
export function pointSegment(p,a,b){const d=sub(b,a),l=dot(d,d),t=l?clamp(dot(sub(p,a),d)/l):0;return norm(sub(p,add(a,scale(d,t))));}
export function segmentDistance(a,b,c,d){const u=sub(b,a),v=sub(d,c),w=sub(a,c),A=dot(u,u),B=dot(u,v),C=dot(v,v),D=dot(u,w),E=dot(v,w),den=A*C-B*B;let out=Math.min(pointSegment(a,c,d),pointSegment(b,c,d),pointSegment(c,a,b),pointSegment(d,a,b));if(den>1e-18){const s=(B*E-C*D)/den,t=(A*E-B*D)/den;if(s>=0&&s<=1&&t>=0&&t<=1)out=Math.min(out,norm(sub(add(a,scale(u,s)),add(c,scale(v,t)))));}return out;}
export function clearance(model,q,task){
 const f=forward(model,q),nodes=f.nodes,segments=[];let value=Infinity;
 for(let i=1;i<nodes.length;i++)if(norm(sub(nodes[i],nodes[i-1]))>1e-8)segments.push([nodes[i-1],nodes[i]]);
 const B=rpy(model.base_in_world.rpy_rad),world=p=>add(model.base_in_world.xyz_m,mv(B,p));
 for(let i=0;i<segments.length;i++){const [a,b]=segments[i];for(const obstacle of task.obstacles)value=Math.min(value,pointSegment(obstacle.center_m,world(a),world(b))-obstacle.radius_m-task.proxy_radius_m);for(let j=i+2;j<segments.length;j++)value=Math.min(value,segmentDistance(a,b,...segments[j])-2*task.proxy_radius_m);}
 return Number.isFinite(value)?value:1e6;
}
export function metric(model,q,input,L){const f=forward(model,q),columns=jacobian(f,true),joints=model.joints.filter(j=>j.type!=='fixed');const rows=input.task.orientation_world_rpy_rad?(input.draft.template_id==='scara4'?[0,1,2,5]:[0,1,2,3,4,5]):[0,1,2];const matrix=rows.map(i=>columns.map((col,j)=>col[i]*(joints[j].type==='prismatic'?L:1)/(i<3?L:1)));const values=singularValues(matrix);if(joints.length<rows.length)return 0;return values.at(-1);}
