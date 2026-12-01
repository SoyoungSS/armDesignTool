"""Reproducible validation, not a production optimizer or GUI integration.
Uses SciPy Sobol initialization and a small NSGA-II prototype (Gaussian variation).
The persistent Node evaluator calls the repository's three existing Skill kernels.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import random
import subprocess
import sys
import time
from scipy.stats import qmc

ROOT = Path(__file__).resolve().parents[2]
SCALES = [6.0, 1.0, 1.0]


def dominates(a, b):
    if a['screen_feasible'] != b['screen_feasible']:
        return a['screen_feasible']
    if not a['screen_feasible']:
        return a['violation'] < b['violation']
    return all(x <= y for x, y in zip(a['objectives'], b['objectives'])) and any(x < y for x, y in zip(a['objectives'], b['objectives']))


def fronts(pop):
    remaining = list(range(len(pop)))
    out = []
    while remaining:
        layer = [i for i in remaining if not any(dominates(pop[j], pop[i]) for j in remaining if i != j)]
        if not layer:
            raise RuntimeError('Dominance must be acyclic')
        out.append(layer)
        remaining = [i for i in remaining if i not in layer]
    return out


def crowding(pop, layer):
    distance = {i: 0.0 for i in layer}
    if len(layer) <= 2:
        return {i: float('inf') for i in layer}
    for dim in range(3):
        ordered = sorted(layer, key=lambda i: pop[i]['objectives'][dim] if pop[i]['screen_feasible'] else pop[i]['violation'])
        value = lambda i: pop[i]['objectives'][dim] if pop[i]['screen_feasible'] else pop[i]['violation']
        lo, hi = value(ordered[0]), value(ordered[-1])
        if hi <= lo:
            continue
        distance[ordered[0]] = distance[ordered[-1]] = float('inf')
        for k in range(1, len(ordered)-1):
            distance[ordered[k]] += (value(ordered[k+1]) - value(ordered[k-1]))/(hi-lo)
    return distance


def survival(pop, size):
    selected = []
    for layer in fronts(pop):
        distance = crowding(pop, layer)
        selected.extend(sorted(layer, key=lambda i: (-distance[i], pop[i]['parameters_mm'])))
        if len(selected) >= size:
            break
    return [pop[i] for i in selected[:size]]


def score(row):
    # Fixed anchors and scales: rankings do not depend on what other candidates were sampled.
    values = [v/s for v, s in zip(row['objectives'], SCALES)]
    return max(values) + .05*sum(values)/len(values)


class Evaluator:
    def __init__(self):
        self.process = subprocess.Popen(['node', str(Path(__file__).with_name('evaluate.mjs'))], cwd=ROOT,
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.cache = {}

    def evaluate(self, parameters, fine=False, evidence_dir=None, **overrides):
        p = [round(float(x), 2) for x in parameters]
        key = (tuple(p), fine)
        if key in self.cache and evidence_dir is None and not overrides:
            return self.cache[key]
        request = dict(parameters=p, fine=fine, evidence=bool(evidence_dir), **overrides)
        if evidence_dir:
            request['evidence_dir'] = str(evidence_dir)
        self.process.stdin.write(json.dumps(request)+'\n')
        self.process.stdin.flush()
        reply = json.loads(self.process.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply['error'])
        result = reply['result']
        if not overrides:
            self.cache[key] = result
        return result

    def close(self):
        self.process.stdin.close()
        self.process.wait(timeout=10)


def search(evaluator, seed, population=16, generations=5):
    r = random.Random(seed)
    initial = qmc.Sobol(d=2, scramble=True, seed=seed).random_base2(4)
    pop = [evaluator.evaluate([180+240*x for x in row]) for row in initial]
    evaluated = list(pop)
    for generation in range(generations):
        ranks, distances = {}, {}
        for rank, layer in enumerate(fronts(pop)):
            ranks.update({i: rank for i in layer})
            distances.update(crowding(pop, layer))
        def tournament():
            a, b = r.sample(range(len(pop)), 2)
            return pop[min([a, b], key=lambda i: (ranks[i], -distances[i]))]['parameters_mm']
        children = []
        for _ in range(population):
            a, b = tournament(), tournament()
            alpha = r.uniform(-.1, 1.1)
            child = []
            for x, y in zip(a, b):
                v = alpha*x+(1-alpha)*y
                if r.random() < .5:
                    v += r.gauss(0, 24*(1-generation/(generations+1)))
                child.append(min(420, max(180, v)))
            children.append(evaluator.evaluate(child))
        evaluated.extend(children)
        pop = survival(pop+children, population)
        print(f'seed={seed} generation={generation+1} feasible_population={sum(x["screen_feasible"] for x in pop)}/{len(pop)}', flush=True)
    unique = {tuple(x['parameters_mm']): x for x in evaluated}
    rows = list(unique.values())
    feasible = [x for x in rows if x['screen_feasible']]
    return dict(seed=seed, evaluated=len(rows), feasible=len(feasible), recommendation=min(feasible, key=score) if feasible else None,
                pareto=[rows[i] for i in fronts(rows)[0] if rows[i]['screen_feasible']])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=ROOT/'artifacts/parameter-optimization-validation')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    evaluator = Evaluator()
    try:
        baseline = evaluator.evaluate([300, 300])
        grid = [evaluator.evaluate([a, b]) for a in range(180, 421, 40) for b in range(180, 421, 40)]
        grid_feasible = [x for x in grid if x['screen_feasible']]
        print(f'grid={len(grid)} feasible={len(grid_feasible)}', flush=True)
        searches = [search(evaluator, seed) for seed in [42, 137]]
        grid_best = min(grid_feasible, key=score) if grid_feasible else None
        selected = {tuple(x['parameters_mm']): x for x in [baseline, grid_best]+[s['recommendation'] for s in searches] if x}
        # Include three distinct preference alternatives for fine rechecks.
        all_feasible = [r for (p, fine), r in evaluator.cache.items() if not fine and r['screen_feasible']]
        for dim in range(3):
            row = min(all_feasible, key=lambda r: r['objectives'][dim])
            selected[tuple(row['parameters_mm'])] = row
        fine = []
        for coarse in selected.values():
            p = coarse['parameters_mm']
            directory = output/('candidate_'+'_'.join(str(v).replace('.', '_') for v in p))
            refined = evaluator.evaluate(p, fine=True, evidence_dir=directory)
            comparison = dict(parameters_mm=p, coarse=coarse, fine=refined)
            if coarse['objectives'] and refined['objectives']:
                comparison['relative_objective_change'] = [abs(a-b)/max(abs(a), 1e-12) for a, b in zip(coarse['objectives'], refined['objectives'])]
            comparison['stable_within_5pct'] = bool(refined['screen_feasible'] and comparison.get('relative_objective_change') and max(comparison['relative_objective_change']) <= .05)
            fine.append(comparison)
        stable = [r['fine'] for r in fine if r['stable_within_5pct']]
        recommendation = min(stable, key=score) if stable else None
        cache_rows = [r for (p, fine_flag), r in evaluator.cache.items() if not fine_flag]
        import scipy
        task = json.loads(subprocess.check_output(['node', '--input-type=module', '-e', "import {TASK} from './experiments/parameter-optimization/evaluate.mjs';console.log(JSON.stringify(TASK));"], cwd=ROOT, text=True))
        robustness = []
        independent_seed_comparison = []
        quantization = None
        if recommendation:
            original = recommendation
            rounded = [round(x/5)*5 for x in recommendation['parameters_mm']]
            quantized = evaluator.evaluate(rounded, fine=True, evidence_dir=output/'recommended_rounded_5mm')
            quantization = dict(original_parameters_mm=original['parameters_mm'], rounded_parameters_mm=rounded, result=quantized)
            if quantized['screen_feasible']:
                recommendation = quantized
            else:
                recommendation = None
        if recommendation:
            for label, change in [('independent_roi_seed', {'roi_seed': 137}), ('payload_plus_20pct', {'payload_kg': task['payload_kg']*1.2}), ('density_plus_20pct', {'density_kg_m3': task['density_kg_m3']*1.2}), ('payload_and_density_plus_20pct', {'payload_kg': task['payload_kg']*1.2, 'density_kg_m3': task['density_kg_m3']*1.2})]:
                value = evaluator.evaluate(recommendation['parameters_mm'], fine=True, task={**task, **change})
                robustness.append(dict(case=label, result=value))
            for row in stable+[recommendation]:
                value = evaluator.evaluate(row['parameters_mm'], fine=True, task={**task, 'roi_seed': 137})
                independent_seed_comparison.append(value)
        independent_feasible = [x for x in independent_seed_comparison if x['screen_feasible']]
        independent_winner = min(independent_feasible, key=score) if independent_feasible else None
        rank_stable = bool(recommendation and independent_winner and all(abs(a-b)<=5 for a,b in zip(recommendation['parameters_mm'], independent_winner['parameters_mm'])))
        robustness_passed = bool(recommendation and rank_stable and all(x['result']['screen_feasible'] for x in robustness))
        # Separate a stricter task interpretation from the soft space tradeoff above.
        # All 18 ROI poses required, and the scaled trajectory sigma must exceed 0.05.
        strict_checks = []
        eligible = sorted([row for row in all_feasible if row['roi_orientation_coverage']==1 and row['minimum_scaled_sigma']>=.05], key=score)
        strict_seen = set()
        for row in eligible[:16]+[baseline]:
            parameters = [int(__import__('math').ceil(x/5)*5) for x in row['parameters_mm']]
            if tuple(parameters) in strict_seen:
                continue
            strict_seen.add(tuple(parameters))
            primary = evaluator.evaluate(parameters, fine=True)
            independent = evaluator.evaluate(parameters, fine=True, task={**task, 'roi_seed':137})
            passed = all(v['screen_feasible'] and v['roi_orientation_coverage']==1 and v['minimum_scaled_sigma']>=.05 for v in [primary,independent])
            strict_checks.append(dict(parameters_mm=parameters, primary=primary, independent=independent, passed=passed))
        strict_valid = [x['primary'] for x in strict_checks if x['passed']]
        strict_recommendation = min(strict_valid,key=score) if strict_valid else None
        if strict_recommendation:
            evaluator.evaluate(strict_recommendation['parameters_mm'], fine=True, evidence_dir=output/'strict_recommended_model')
        manifest = dict(task=task, task_sha256=hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest(), seed_list=[42,137],
                        objective_scales=SCALES, python=sys.version.split()[0], scipy=scipy.__version__, source_hashes={})
        for file in ['evaluate.mjs','validate.py']:
            manifest['source_hashes'][file] = hashlib.sha256(Path(__file__).with_name(file).read_bytes()).hexdigest()
        manifest['kernel_source_hashes'] = {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in ['shared/model/configuration.mjs','shared/kinematics/serial.mjs','arm-workspace-parametric/scripts/lib/workspace.mjs','arm-statics-parametric/scripts/lib/statics.mjs','arm-kinematics-dynamics/scripts/lib/analyze.mjs','arm-kinematics-dynamics/scripts/lib/dynamics.mjs','arm-kinematics-dynamics/scripts/lib/trajectory.mjs']}
        report = dict(status='prototype_validated' if robustness_passed else 'refinement_required', manifest=manifest,
                      baseline=baseline, grid=dict(evaluated=len(grid), feasible=len(grid_feasible), recommendation=grid_best),
                      searches=searches, fine_rechecks=fine, stable_recommendation=recommendation, robustness_checks=robustness, quantization=quantization, independent_seed_comparison=independent_seed_comparison, independent_seed_winner=independent_winner, recommendation_rank_stable=rank_stable, robustness_passed=robustness_passed, strict_gate=dict(minimum_roi_coverage=1,minimum_scaled_sigma=.05,roi_seeds=[42,137]), strict_gate_checks=strict_checks, strict_recommendation=strict_recommendation,
                      unique_coarse_evaluations=len(cache_rows), elapsed_s=round(time.monotonic()-start, 3),
                      limitations=['Synthetic task and capacities, not the user project or a real module catalog.',
                                   'NSGA-II prototype uses Gaussian variation; no global optimum guarantee.',
                                   'ROI IK success depends on seed and budget; unresolved is not unreachable.',
                                   'Capsule skeleton checks are sampled and do not certify exported geometry or continuous clearance.',
                                   'Joint derivatives are numerical estimates; refinement stability is required.',
                                   'No structural stiffness, thermal/lifetime, physical task simulation, DH export or web integration validation.'])
        (output/'result.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
        with (output/'candidates.csv').open('w', newline='') as f:
            fields=['upper_mm','fore_mm','screen_feasible','mass_kg','drive_utilization','space_penalty','roi_orientation_coverage','minimum_scaled_sigma','failures']
            writer=csv.writer(f);writer.writerow(fields)
            for row in cache_rows:
                writer.writerow([*row['parameters_mm'],row['screen_feasible'],row['mass_kg'],*(row['objectives'][1:] if row['objectives'] else ['', '']),row.get('roi_orientation_coverage',''),row.get('minimum_scaled_sigma',''),';'.join(row['failures'])])
        print(json.dumps({k:report[k] for k in ['status','unique_coarse_evaluations','elapsed_s']})+'\n'+str(output), flush=True)
    finally:
        evaluator.close()


if __name__ == '__main__':
    main()
