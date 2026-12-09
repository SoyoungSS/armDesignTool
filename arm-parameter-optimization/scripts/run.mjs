#!/usr/bin/env node
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import path from 'node:path';
import {gzipSync} from 'node:zlib';
import {normalizeRequest} from './lib/request.mjs';
import {evaluate} from './lib/evaluate.mjs';
import {optimize} from './lib/search.mjs';
import {prepareDexteritySuite} from './lib/dexterity.mjs';
import {prepareRandomSuite} from './lib/random-suite.mjs';
import {makeDH} from './lib/dh.mjs';
const args=process.argv.slice(2),value=k=>args[args.indexOf(k)+1];
if(!args.includes('--input')||!args.includes('--output')){console.error('Usage: node scripts/run.mjs --input request.json --output result.json [--report-dir directory]');process.exit(2);}
const inputFile=path.resolve(value('--input')),outputFile=path.resolve(value('--output')),reportDir=path.resolve(args.includes('--report-dir')?value('--report-dir'):path.dirname(outputFile));
try{
 const progress=event=>process.stdout.write(JSON.stringify(event)+'\n');
 const input=prepareDexteritySuite(prepareRandomSuite(normalizeRequest(JSON.parse(await readFile(inputFile,'utf8'))),{progress}));await mkdir(reportDir,{recursive:true});await writeFile(path.join(reportDir,'request.json'),JSON.stringify(input,null,2));
 await writeFile(path.join(reportDir,'dexterity-suite.json'),JSON.stringify(input.task.dexterity_suite,null,2));
 if(input.task.trajectory_suite)await writeFile(path.join(reportDir,'trajectories.json'),JSON.stringify({metadata:input.task.suite_metadata,trajectories:input.task.trajectory_suite},null,2));
 const result=await optimize(input,{progress,artifact:async(name,values,options)=>{const record=options.record??evaluate(input,values,{...options,evidence:true}),directory=path.join(reportDir,name);await mkdir(directory,{recursive:true});if(record.evidence){const index={};for(const [key,data]of Object.entries(record.evidence)){const compressed=key==='trajectory_records',filename=key+(compressed?'.json.gz':'.json'),serialized=JSON.stringify(data,null,compressed?0:2);await writeFile(path.join(directory,filename),compressed?gzipSync(serialized):serialized);index[key]=filename;}await writeFile(path.join(directory,'evidence-index.json'),JSON.stringify(index,null,2));}await writeFile(path.join(directory,'summary.json'),JSON.stringify({...record,evidence:undefined},null,2));}});
 for(const [id,entry]of Object.entries(result.models)){entry.dh=makeDH(entry.model);await writeFile(path.join(reportDir,'candidate_'+id,'dh.json'),JSON.stringify(entry.dh,null,2));}
 const escape=v=>'"'+String(v??'').replaceAll('"','""')+'"';
 const fields=['id',...input.dimension_keys,'screen_feasible','mass_kg','demand','coverage','minimum_sigma','dexterity_pose_success_rate','sampled_dexterous_volume_m3','working_limits','geometry_status','range_fraction','failures'];
 const rows=result.candidates.map(row=>[row.id,...input.dimension_keys.map(k=>row.parameters[k]),row.screen_feasible,row.mass_kg,row.objectives?.[1],row.coverage,row.minimum_sigma,row.dexterity?.pose_success_rate,row.dexterity?.sampled_dexterous_volume_m3,JSON.stringify(row.working_limits??{}),row.geometry_validation?.status??row.safety?.status,row.safety?.range_fraction,row.failures.join(';')]);
 await writeFile(path.join(reportDir,'candidates.csv'),'\ufeff'+[fields,...rows].map(row=>row.map(escape).join(',')).join('\n'));
 const report=['# 机械臂综合参数优化',`构型：${input.draft.template_id}；需求：${input.task.description}`,`输入指纹：${result.input_sha256}`,`状态：${result.status}；候选 ${result.candidates.length}；精查通过 ${result.verified.length}`,`推荐：${result.recommended_id??'没有满足已声明约束且通过复核的候选'}`,...Object.entries(result.scope).map(([key,v])=>'- '+key+': '+v),'## 假设',...result.assumptions.map(v=>'- '+v),'## 精查方案',...result.verified.map(v=>'- '+v.id+' '+JSON.stringify(v.parameters)+'；目标 '+JSON.stringify(v.objectives))].join('\n\n');await writeFile(path.join(reportDir,'report.md'),report);
 await mkdir(path.dirname(outputFile),{recursive:true});await writeFile(outputFile+'.partial',JSON.stringify(result,null,2));await import('node:fs/promises').then(fs=>fs.rename(outputFile+'.partial',outputFile));progress({stage:'finished',message:result.status,verified:result.verified.length,completed:result.candidates.length,total:input.settings.budget,feasible:result.candidates.filter(r=>r.screen_feasible).length});
}catch(error){console.error(error.stack??error.message);process.exitCode=1;}
