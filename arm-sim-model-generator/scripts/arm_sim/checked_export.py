"""Fail-closed export acceptance and bounded repair of real concept-shell dimensions.

Never changes axes, limits, inertial/drive data, collision filters or review scope.
Every attempt is a new immutable generator run; the original request remains intact.
"""
import copy
import shutil
import hashlib
import json
from pathlib import Path
from .pipeline import generate, validate
from .resources import hashes, write_json
from .model import read_input
from .geometry_repair import geometry_repair

POLICY = 'checked-export-v2'


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def protected_data(raw):
    return {key: raw.get(key) for key in ['model', 'physics', 'installation', 'poses', 'drives', 'contact_surfaces', 'metadata', 'export']}


def assess(manifest, checks, require_runtime=True, requested_targets=None):
    statuses = {}
    geometry_ok = (checks.get('collision_review', {}).get('status') == 'passed'
                   and checks.get('module_packing', {}).get('status') in ['passed', 'not_applicable']
                   and checks.get('mesh', {}).get('closed_and_oriented') is True)
    for key in (requested_targets if requested_targets is not None else manifest.get('targets', {})):
        target = manifest.get('targets', {}).get(key, {})
        reasons = []
        if not target.get('generated'):
            reasons.append('target_not_generated')
        if target.get('static_checks') != 'passed':
            reasons.append('static_checks_not_passed')
        if target.get('assembly_validation') not in ['passed', 'not_applicable']:
            reasons.append('assembly_not_passed')
        if target.get('collision_validation') != 'passed' or not geometry_ok:
            reasons.append('collision_or_geometry_not_passed')
        if target.get('status') in ['failed', 'pending']:
            reasons.append('target_failed_or_pending')
        if key == 'mujoco' and require_runtime and target.get('runtime_validation') != 'passed':
            reasons.append('runtime_not_passed')
        statuses[key] = {'accepted': not reasons, 'reasons': reasons,
                         'scope': 'MuJoCo finite-pose/dynamics/step checks' if key == 'mujoco' else 'offline format/assembly/collision checks; target application runtime may be pending'}
    return {'accepted_targets': [k for k, v in statuses.items() if v['accepted']],
            'all_requested_targets_passed': bool(statuses) and all(v['accepted'] for v in statuses.values()),
            'scene_ready': statuses.get('mujoco', {}).get('accepted', False),
            'targets': statuses, 'geometry_passed': geometry_ok}


def generate_checked(input_path, output, targets=None, runtime=False, max_repairs=6):
    if type(max_repairs) is not int or not 0 <= max_repairs <= 8:
        raise ValueError('max_repairs must be an integer from 0 to 8')
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    original = read_input(Path(input_path))
    if targets:
        original.setdefault('export', {})['targets'] = targets
    requested = original.get('export', {}).get('targets', ['urdf'])
    require_runtime = 'mujoco' in requested or runtime
    original_fingerprint = fingerprint(protected_data(original))
    request_dir = output/'checked_requests'
    request_dir.mkdir(exist_ok=True)
    attempts, last, certificate = [], None, None
    candidate = copy.deepcopy(original)
    repair = None
    baseline = None
    baseline_mass_fingerprint = None
    baseline_drives_fingerprint = None
    for index in range(max_repairs+1):
        if fingerprint(protected_data(candidate)) != original_fingerprint:
            raise ValueError('repair changed protected kinematics, physics, drives or acceptance scope')
        request_file = request_dir/f'attempt_{index}.json'
        write_json(request_file, candidate)
        arguments = {'runtime': False}
        if baseline is not None: arguments['frozen_physics'] = baseline
        last = generate(request_file, output, targets, **arguments)
        run = Path(last['run_directory'])
        manifest = read_input(run/'report/manifest.json')
        try:
            checks = read_input(run/'report/validation.json')
        except (OSError, ValueError):
            checks = {}
        try: resolved = read_input(run/'report/normalized_model.json')
        except (OSError, ValueError): resolved = None
        if baseline is None and resolved and not resolved.get('missing_physics'):
            baseline = resolved
            baseline_mass_fingerprint = fingerprint(resolved['mass_properties'])
            baseline_drives_fingerprint = fingerprint(resolved['drives'])
        physical_unchanged = bool(resolved and baseline_mass_fingerprint and fingerprint(resolved['mass_properties']) == baseline_mass_fingerprint and fingerprint(resolved['drives']) == baseline_drives_fingerprint)
        gate = assess(manifest, checks, require_runtime=False, requested_targets=requested)
        # Actual MuJoCo dynamics/step checks follow geometry acceptance, never a known bad assembly.
        if gate['geometry_passed'] and physical_unchanged and manifest.get('targets', {}).get('mujoco', {}).get('generated'):
            last = validate(run, runtime=True)
            manifest = read_input(run/'report/manifest.json')
            checks = read_input(run/'report/validation.json')
        gate = assess(manifest, checks, require_runtime=require_runtime, requested_targets=requested)
        digest_before = hashes(run)
        expected = manifest.get('files', {})
        integrity_ok = digest_before == expected
        if not integrity_ok or not physical_unchanged:
            gate['scene_ready'] = False
            gate['all_requested_targets_passed'] = False
            gate['accepted_targets'] = []
            for v in gate['targets'].values():
                v['accepted'] = False
                v['reasons'].append('resource_fingerprint_mismatch' if not integrity_ok else 'physical_reference_missing_or_changed')
        attempts.append({'index': index, 'run_directory': str(run), 'request_sha256': fingerprint(candidate),
                         'repair': repair, 'protected_data_unchanged': True, 'resolved_physics_unchanged': physical_unchanged, 'inventory_passed': integrity_ok,
                         'gate': gate, 'collision_status': checks.get('collision_review', {}).get('status'),
                         'worst_case': checks.get('collision_review', {}).get('worst_case'),
                         'generated': any(t.get('generated') for t in manifest.get('targets',{}).values()),
                         'generation_error': manifest.get('error'),
                         'confirmed_collision_count': sum(f.get('status')=='failed' for f in checks.get('collision_review',{}).get('findings',[])),
                         'review_candidate_count': sum(f.get('status')!='failed' for f in checks.get('collision_review',{}).get('findings',[]))})
        if gate['scene_ready'] or gate['all_requested_targets_passed']:
            stop = 'accepted_within_declared_checks'
            break
        if index == max_repairs:
            stop = 'repair_budget_exhausted'
            break
        candidate, repair = geometry_repair(candidate, checks, resolved, baseline)
        if candidate is None:
            stop = repair
            break
    # A rejected/invalid repair must not replace a better diagnostic model.
    selected = attempts[-1]
    if not (selected['gate']['scene_ready'] or selected['gate']['all_requested_targets_passed']):
        selected = min(attempts, key=lambda a:(not a['generated'],not a['resolved_physics_unchanged'],
            not a['gate']['geometry_passed'],a['confirmed_collision_count'],a['review_candidate_count'],
            (a['worst_case'] or {}).get('overlap_evidence_m',0)))
    run=Path(selected['run_directory'])
    manifest=read_input(run/'report/manifest.json')
    gate=selected['gate'];integrity_ok=selected['inventory_passed']
    write_json(run/'report/repaired_geometry.json', {'source_dimensions':original.get('dimensions',{}),
        'selected_dimensions':read_input(run/'report/input_snapshot.json').get('dimensions',{}),
        'selected_attempt':selected['index'],'protected_data_sha256':original_fingerprint,
        'resolved_mass_properties_sha256':baseline_mass_fingerprint,
        'note':'Geometry only. Kinematic joint-center distances, axes, limits and original resolved physical properties are unchanged.'})
    certificate = {'schema_version': '1.0', 'policy': POLICY, **gate,
                   'outcome': 'accepted' if gate['scene_ready'] or gate['all_requested_targets_passed'] else 'rejected',
                   'source_input_sha256': hashlib.sha256(Path(input_path).read_bytes()).hexdigest(),
                   'protected_data_sha256': original_fingerprint, 'resolved_mass_properties_sha256': baseline_mass_fingerprint, 'inventory_passed': integrity_ok,
                   'stop_reason': stop, 'selected_attempt':selected['index'], 'attempts': attempts,
                   'geometry_repair_policy': {'minimum_dimension_ratio': .4, 'max_repairs': max_repairs, 'kinematic_parameters_locked': True, 'resolved_physics_locked': True},
                   'scope': 'Finite generated-geometry poses, declared joint ranges, XML/FK/mass/drive checks and MuJoCo finite steps/holds. Not a global collision, stiffness, hardware or user task certification.'}
    history=run/'report/repair_history'
    for item in attempts:
        origin=Path(item['run_directory'])/'report'
        dest=history/('attempt_'+str(item['index']))
        dest.mkdir(parents=True,exist_ok=True)
        item['report_fingerprints']={}
        for name in ['input_snapshot.json','manifest.json','validation.json','joint_layout.json']:
            if (origin/name).is_file():
                shutil.copy2(origin/name,dest/name)
                item['report_fingerprints'][name]=hashlib.sha256((dest/name).read_bytes()).hexdigest()
        write_json(dest/'gate.json',item['gate'])
    write_json(run/'report/export_acceptance.json', certificate)
    manifest['checked_export'] = {'policy': POLICY, 'outcome': certificate['outcome'],
                                  'scene_ready': gate['scene_ready'], 'report': 'report/export_acceptance.json'}
    manifest['files'] = hashes(run)
    write_json(run/'report/manifest.json', manifest)
    # Keep every run; only this final attempt can be advertised by the caller.
    summary = {'run_directory': str(run), 'status': 'completed' if certificate['outcome'] == 'accepted' else 'failed',
               'targets': manifest.get('targets', {}), 'checked_export': manifest['checked_export'],
               'repair_attempts': len(attempts)-1, 'stop_reason': stop}
    write_json(output/'latest_attempt.json', summary)
    write_json(output/'checked_export.json', certificate)
    return summary
