import {readFile,writeFile} from 'node:fs/promises';
import path from 'node:path';
import assert from 'node:assert/strict';
import {evaluate,TASK} from './evaluate.mjs';
const root=path.resolve('artifacts/parameter-optimization-validation');
const result=JSON.parse(await readFile(path.join(root,'result.json')));
const strict=result.strict_recommendation;
if(!strict)throw Error('No candidate passed the strict gate');
const coarse=evaluate(strict.parameters_mm),fine=evaluate(strict.parameters_mm,{fine:true});
const changes=coarse.objectives.map((x,i)=>Math.abs(x-fine.objectives[i])/Math.max(Math.abs(x),1e-12));
assert.ok(coarse.screen_feasible&&fine.screen_feasible&&Math.max(...changes)<=.05);
assert.deepEqual(evaluate(strict.parameters_mm,{fine:true}),fine);
const uncertain=evaluate(strict.parameters_mm,{fine:true,task:{...TASK,payload_kg:TASK.payload_kg*1.2,density_kg_m3:TASK.density_kg_m3*1.2}});
const report={parameters_mm:strict.parameters_mm,coarse,fine,relative_objective_change:changes,deterministic_repeat_passed:true,
 combined_payload_density_plus_20pct:uncertain,scope:'Recheck of selected candidate only, not a new search or full engineering acceptance.'};
await writeFile(path.join(root,'strict_final_checks.json'),JSON.stringify(report,null,2));
console.log(JSON.stringify({parameters_mm:strict.parameters_mm,max_relative_objective_change:Math.max(...changes),uncertain_utilization:uncertain.objectives[1],uncertain_screen_feasible:uncertain.screen_feasible}));
