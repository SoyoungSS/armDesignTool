import {forward,eye,rpy,rot,transpose,mm,mv,add,sub,scale,dot,cross,norm} from '../../../shared/kinematics/serial.mjs';
const unit=a=>scale(a,1/norm(a));
const frame=(p,x,z)=>{const y=unit(cross(z,x));x=unit(cross(y,z));return {xyz_m:p,rotation:[0,1,2].map(i=>[x[i],y[i],z[i]])};};
function relative(a,b){const R=transpose(a.rotation);return {xyz_m:mv(R,sub(b.xyz_m,a.xyz_m)),rotation:mm(R,b.rotation)};}
export function dhForward(dh,q){let p=[...dh.base_transform.xyz_m],R=dh.base_transform.rotation;for(let i=0;i<dh.rows.length;i++){const row=dh.rows[i],theta=row.theta_offset_rad+(row.type==='revolute'?q[i]:0),d=row.d_offset_m+(row.type==='prismatic'?q[i]:0);p=add(p,mv(R,[row.a_m*Math.cos(theta),row.a_m*Math.sin(theta),d]));R=mm(R,mm(rot([0,0,1],theta),rot([1,0,0],row.alpha_rad)));}p=add(p,mv(R,dh.tip_transform.xyz_m));R=mm(R,dh.tip_transform.rotation);return {position_m:p,rotation:R};}
export function makeDH(model){
 const active=model.joints.filter(j=>j.type!=='fixed'),zero=forward(model,active.map(()=>0)),axes=zero.joints,frames=[];
 const z0=axes[0].axis,reference=Math.abs(z0[0])<.8?[1,0,0]:[0,1,0],x0=unit(sub(reference,scale(z0,dot(reference,z0))));frames.push(frame(axes[0].origin,x0,z0));
 for(let i=0;i<axes.length-1;i++){
  const a=axes[i],b=axes[i+1],c=dot(a.axis,b.axis),D=sub(b.origin,a.origin);let pA,pB;
  if(1-c*c>1e-12){const da=dot(a.axis,D),db=dot(b.axis,D),s=(da-c*db)/(1-c*c),t=(c*da-db)/(1-c*c);pA=add(a.origin,scale(a.axis,s));pB=add(b.origin,scale(b.axis,t));}
  else{pB=b.origin;pA=add(a.origin,scale(a.axis,dot(D,a.axis)));}
  const delta=sub(pB,pA),x=norm(delta)>1e-9?unit(delta):norm(cross(a.axis,b.axis))>1e-9?unit(cross(a.axis,b.axis)):frames.at(-1).rotation.map(row=>row[0]);frames.push(frame(pB,x,b.axis));
 }
 frames.push(structuredClone(frames.at(-1)));
 const rows=active.map((j,i)=>{const rel=relative(frames[i],frames[i+1]),theta=Math.atan2(rel.rotation[1][0],rel.rotation[0][0]);return {joint:j.id,name:j.name,type:j.type,a_m:rel.xyz_m[0]*Math.cos(theta)+rel.xyz_m[1]*Math.sin(theta),alpha_rad:Math.atan2(rel.rotation[2][1],rel.rotation[2][2]),d_offset_m:rel.xyz_m[2],theta_offset_rad:theta};});
 const dh={convention:'standard: Rz(theta)*Tz(d)*Tx(a)*Rx(alpha)',coordinates:'base; prepend base_in_world separately',base_in_world:model.base_in_world,base_transform:frames[0],rows,tip_transform:relative(frames.at(-1),{xyz_m:zero.position_m,rotation:zero.rotation}),verification:{samples:12,max_position_error_m:0,max_rotation_element_error:0,passed:true}};
 for(let sample=0;sample<12;sample++){const q=active.map((j,i)=>j.limits[0]+(j.limits[1]-j.limits[0])*((sample*7+i*3)%17)/16),a=forward(model,q),b=dhForward(dh,q);dh.verification.max_position_error_m=Math.max(dh.verification.max_position_error_m,norm(sub(a.position_m,b.position_m)));dh.verification.max_rotation_element_error=Math.max(dh.verification.max_rotation_element_error,...a.rotation.flatMap((row,i)=>row.map((v,j)=>Math.abs(v-b.rotation[i][j]))));}
 dh.verification.passed=dh.verification.max_position_error_m<1e-7&&dh.verification.max_rotation_element_error<1e-7;if(!dh.verification.passed)throw Error('DH 与公共模型 FK 对照失败，不能交付此参数表');return dh;
}
