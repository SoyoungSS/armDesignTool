import {modelForCandidate,resetGeometryRun} from './geometry-guard.mjs';
import {evaluate,rng} from './evaluate.mjs';
import {prepareDexteritySuite} from './dexterity.mjs';
import {prepareRandomSuite} from './random-suite.mjs';
import {candidateModel} from './request.mjs';
export function sobol(count,dimensions,seed=0){
 if(dimensions<1||dimensions>6)throw Error('Sobol supports 1–6 dimensions');
 // Bratley-Fox direction-number parameters, verified against SciPy's first 6 dimensions.
 const parameters=[null,[1,0,[1]],[2,1,[1,3]],[3,1,[1,3,1]],[3,2,[1,1,1]],[4,1,[1,1,3,3]]],random=rng(seed),directions=[];
 for(let d=0;d<dimensions;d++){const v=Array(33).fill(0);if(d===0){for(let i=1;i<=32;i++)v[i]=(2**(32-i))>>>0;}else{const [s,a,m]=parameters[d];for(let i=1;i<=s;i++)v[i]=(m[i-1]*2**(32-i))>>>0;for(let i=s+1;i<=32;i++){v[i]=(v[i-s]^(v[i-s]>>>s))>>>0;for(let k=1;k<s;k++)if((a>>>(s-1-k))&1)v[i]=(v[i]^v[i-k])>>>0;}}directions.push(v);}
 const shift=Array.from({length:dimensions},()=>seed===0?0:Math.floor(random()*2**32)),state=Array(dimensions).fill(0),rows=[];
 for(let n=0;n<count;n++){if(n){let c=1,x=n-1;while(x&1){c++;x>>>=1;}for(let d=0;d<dimensions;d++)state[d]=(state[d]^directions[d][c])>>>0;}rows.push(state.map((x,d)=>((x^shift[d])>>>0)/2**32));}return rows;
}
export function dominates(a,b){if(a.screen_feasible!==b.screen_feasible)return a.screen_feasible;if(!a.screen_feasible)return a.violation<b.violation;return a.objectives.every((x,i)=>x<=b.objectives[i])&&a.objectives.some((x,i)=>x<b.objectives[i]);}
export function fronts(rows){const todo=new Set(rows.map((_,i)=>i)),out=[];while(todo.size){const layer=[...todo].filter(i=>![...todo].some(j=>j!==i&&dominates(rows[j],rows[i])));if(!layer.length)throw Error('Invalid dominance cycle');out.push(layer);for(const i of layer)todo.delete(i);}return out;}
export function crowding(rows,layer){const d=new Map(layer.map(i=>[i,0]));if(layer.length<=2)return new Map(layer.map(i=>[i,Infinity]));for(let dim=0;dim<(rows.find(r=>r.objectives)?.objectives.length??4);dim++){const value=i=>rows[i].screen_feasible?rows[i].objectives[dim]:rows[i].violation,order=[...layer].sort((a,b)=>value(a)-value(b)),lo=value(order[0]),hi=value(order.at(-1));if(hi<=lo)continue;d.set(order[0],Infinity);d.set(order.at(-1),Infinity);for(let k=1;k<order.length-1;k++)d.set(order[k],d.get(order[k])+(value(order[k+1])-value(order[k-1]))/(hi-lo));}return d;}
export const balanced=(row,massScale)=>{const x=row.objectives.map((v,i)=>i===0?v/massScale:v);return Math.max(...x)+.05*x.reduce((a,b)=>a+b,0)/x.length;};
export function select(rows,size){const out=[];for(const layer of fronts(rows)){const d=crowding(rows,layer);out.push(...[...layer].sort((a,b)=>d.get(b)-d.get(a)||a-b).map(i=>rows[i]));if(out.length>=size)break;}return out.slice(0,size);}
export async function optimize(input,{progress=()=>{},artifact=null}={}){
 const emitArtifact=artifact??(async()=>{});resetGeometryRun();input=prepareDexteritySuite(prepareRandomSuite(input,{progress}));
 const cache=new Map(),keys=input.dimension_keys,random=rng(input.settings.seed),ranges=keys.map(k=>input.ranges[k]),popSize=Math.min(16,input.settings.budget),tolerance=input.settings.refinement_tolerance;
 const round=(value,i)=>{const [lo,hi]=ranges[i],step=input.settings.step_mm;return Math.min(hi,Math.max(lo,Math.round(value/step)*step));};
 const baselineValues=keys.map(k=>Number(input.draft.parameters[k]));
 const baseline=evaluate(input,baselineValues),massScale=Math.max(1,baseline.mass_kg);await emitArtifact('baseline',baselineValues,{fine:false});
 progress({stage:'baseline',message:'已计算当前参数基准',completed:0,total:input.settings.budget});
 const evaluateCached=values=>{const rounded=values.map(round),key=JSON.stringify(rounded);if(cache.has(key))return cache.get(key);const row=evaluate(input,rounded);cache.set(key,row);progress({stage:'search',message:'计算候选：'+cache.size,completed:cache.size,total:input.settings.budget,feasible:[...cache.values()].filter(x=>x.screen_feasible).length});return row;};
 let pop=sobol(popSize,keys.length,input.settings.seed).map(point=>evaluateCached(point.map((x,i)=>ranges[i][0]+x*(ranges[i][1]-ranges[i][0]))));
 let attempts=popSize;
 while(attempts<input.settings.budget){
  const rank=new Map(),dist=new Map();fronts(pop).forEach((layer,r)=>{layer.forEach(i=>rank.set(i,r));for(const [i,d]of crowding(pop,layer))dist.set(i,d);});
  const parent=()=>{const a=Math.floor(random()*pop.length),b=Math.floor(random()*pop.length);return pop[rank.get(a)<rank.get(b)||rank.get(a)===rank.get(b)&&dist.get(a)>=dist.get(b)?a:b].values;};
  const children=[];for(let n=0;n<popSize&&attempts<input.settings.budget;n++,attempts++){const a=parent(),b=parent(),alpha=random()*1.2-.1;const values=a.map((x,i)=>{let v=alpha*x+(1-alpha)*b[i];if(random()<1/keys.length)v+=Math.sqrt(-2*Math.log(Math.max(1e-12,random())))*Math.cos(2*Math.PI*random())*(ranges[i][1]-ranges[i][0])*.12;return v;});children.push(evaluateCached(values));}pop=select([...pop,...children],popSize);
 }
 const rows=[...cache.values()],feasible=rows.filter(r=>r.screen_feasible),sorted=[...feasible].sort((a,b)=>balanced(a,massScale)-balanced(b,massScale));
 const shortlist=new Map();for(const row of sorted.slice(0,6))shortlist.set(row.id,row);for(let dim=0;dim<(feasible[0]?.objectives.length??4);dim++){const row=[...feasible].sort((a,b)=>a.objectives[dim]-b.objectives[dim])[0];if(row)shortlist.set(row.id,row);}
 const verified=[],rechecks=[];
 for(const row of shortlist.values()){
  progress({stage:'refining',message:'精查与多工况复核 '+(rechecks.length+1)+' / '+shortlist.size,completed:rechecks.length,total:shortlist.size});
  const fine=evaluate(input,row.values,{fine:true,evidence:!!artifact}),independent=evaluate(input,row.values,{fine:true,independent:true}),heavy=input.task.uncertainty_fraction?evaluate(input,row.values,{fine:true,heavy:true}):fine;
  const changes=fine.objectives&&row.objectives?row.objectives.map((x,i)=>Math.abs(x-fine.objectives[i])/Math.max(.01,Math.abs(x))):null;
  const passed=fine.screen_feasible&&independent.screen_feasible&&heavy.screen_feasible&&changes&&Math.max(...changes)<=tolerance;
  const {evidence:finalEvidence,...fineSummary}=fine;const check={id:row.id,coarse:row,fine:fineSummary,independent,heavy,relative_changes:changes,passed};rechecks.push(check);
  if(passed&&fine.geometry_validation?.status==='passed'){const v={...fineSummary,verified:true,robustness:input.capacities?'checked_capacity_cases':'demand_only_no_capacity_verdict'};verified.push(v);await emitArtifact('candidate_'+v.id,v.values,{fine:true,record:fine});}
 }
 const good=[...verified].sort((a,b)=>balanced(a,massScale)-balanced(b,massScale)),best=good[0]??null;
 const alternatives={};for(const [label,dim]of [['lightweight',0],['low_demand',1],['space',2],['dexterity',3]])alternatives[label]=[...good].sort((a,b)=>a.objectives[dim]-b.objectives[dim])[0]?.id??null;
 const models=Object.fromEntries(good.map(row=>[row.id,modelForCandidate(input,row)]));
 const counts={};for(const row of rows)for(const reason of row.failures)counts[reason]=(counts[reason]??0)+1;
 return {schema_name:'arm-parameter-optimization-result',schema_version:'1.0',source_sha256:input.source_sha256,input_sha256:input.input_sha256,
 trajectory_suite:input.task.suite_metadata??{mode:'manual',count:1},dexterity_suite:input.task.dexterity_suite,
 status:best?'completed':'no_feasible_solution',baseline,candidates:rows,rechecks,verified:good,recommended_id:best?.id??null,alternatives,models,pareto_ids:rows.length?fronts(rows)[0].map(i=>rows[i]).filter(row=>row.screen_feasible).map(row=>row.id):[],failure_counts:counts,
 settings:{...input.settings,mass_scale_kg:massScale,objective_names:['moving_mass_kg','normalized_load_demand','task_space_penalty','dexterity_penalty'],method:'digitally shifted Sobol + NSGA-II, mixed crossover and Gaussian mutation'},
 scope:{global_optimum_proven:false,dexterity:'固定任务区域体素中心的多朝向 IK 成功率作为第四个独立目标；平移机构采用固定工具朝向，SCARA采用yaw朝向，不证明全工作空间灵巧性。',mass_model:'统一圆柱概念估算；真实模组质量与惯量未用于本轮尺寸搜索',collision:'生成器共享零件包络及装配配合；工作限位、组合极限、静力学临界姿态与邻域、任务离散轨迹和灵巧IK解已检查。不证明全关节空间或连续路径无碰撞。',dynamics:'固定任务与节拍，数值导数，逐轴峰值与 RMS；包含重力，不重复叠加静力矩',capacity:input.capacities?'仅声明能力与已检查工况':'未提供模组能力，仅比较相对需求，不判定驱动选型通过'},assumptions:['任务坐标按世界系解释，转换到当前安装基座；关节角 rad，移动轴 m。','所有候选按声明尺寸范围与步长取值，不优化构型轴序。','精查含独立初值及负载/密度共同增加的误差工况；无能力数据时误差工况不作驱动通过判定。','DH 表采用自动建立的标准 DH 坐标系，须连同基座与末端固定变换使用。']};
}
