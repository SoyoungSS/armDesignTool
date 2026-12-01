"""Fail-closed export acceptance and bounded repair of inferred assembly clearance.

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

POLICY = 'checked-export-v1'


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


def clearance_repair(raw, checks, repair_index):
    """Only an unknown concept clearance can be changed, and only on collision evidence.

    A wider assembly gap moves real visual and collision components together via the
    generator layout. It never shrinks/disables collision primitives to obtain a pass.
    """
    dimensions = raw.get('dimensions', {})
    appearance = dimensions.get('appearance', {})
    if any(k in appearance for k in ['assembly_clearance_m', 'assembly_clearance_mm']):
        return None, 'explicit_assembly_clearance_requires_design_review'
    if checks.get('collision_review', {}).get('status') not in ['failed', 'needs_review']:
        return None, 'no_supported_geometry_repair'
    if not checks.get('collision_review', {}).get('findings'):
        return None, 'no_collision_evidence_for_repair'
    candidate = copy.deepcopy(raw)
    value = .002 + repair_index*.002
    candidate.setdefault('dimensions', {}).setdefault('appearance', {})['assembly_clearance_m'] = value
    return candidate, {'path': 'dimensions.appearance.assembly_clearance_m', 'from_default_m': .002,
                       'to_m': value, 'basis': 'collision report; regenerate inferred shell layout at a wider assembly gap',
                       'visual_and_collision_geometry_regenerated': True}


def generate_checked(input_path, output, targets=None, runtime=False, max_repairs=2):
    if type(max_repairs) is not int or not 0 <= max_repairs <= 2:
        raise ValueError('max_repairs must be an integer from 0 to 2')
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
    for index in range(max_repairs+1):
        if fingerprint(protected_data(candidate)) != original_fingerprint:
            raise ValueError('repair changed protected kinematics, physics, drives or acceptance scope')
        request_file = request_dir/f'attempt_{index}.json'
        write_json(request_file, candidate)
        last = generate(request_file, output, targets, runtime=False)
        run = Path(last['run_directory'])
        manifest = read_input(run/'report/manifest.json')
        try:
            checks = read_input(run/'report/validation.json')
        except (OSError, ValueError):
            checks = {}
        gate = assess(manifest, checks, require_runtime=False, requested_targets=requested)
        # Actual MuJoCo dynamics/step checks follow geometry acceptance, never a known bad assembly.
        if gate['geometry_passed'] and manifest.get('targets', {}).get('mujoco', {}).get('generated'):
            last = validate(run, runtime=True)
            manifest = read_input(run/'report/manifest.json')
            checks = read_input(run/'report/validation.json')
        gate = assess(manifest, checks, require_runtime=require_runtime, requested_targets=requested)
        digest_before = hashes(run)
        expected = manifest.get('files', {})
        integrity_ok = digest_before == expected
        if not integrity_ok:
            gate['scene_ready'] = False
            gate['all_requested_targets_passed'] = False
            gate['accepted_targets'] = []
            for v in gate['targets'].values():
                v['accepted'] = False
                v['reasons'].append('resource_fingerprint_mismatch')
        attempts.append({'index': index, 'run_directory': str(run), 'request_sha256': fingerprint(candidate),
                         'repair': repair, 'protected_data_unchanged': True, 'inventory_passed': integrity_ok,
                         'gate': gate, 'collision_status': checks.get('collision_review', {}).get('status'),
                         'worst_case': checks.get('collision_review', {}).get('worst_case')})
        if gate['scene_ready'] or gate['all_requested_targets_passed']:
            stop = 'accepted_within_declared_checks'
            break
        if index == max_repairs:
            stop = 'repair_budget_exhausted'
            break
        candidate, repair = clearance_repair(original, checks, index+1)
        if candidate is None:
            stop = repair
            break
    certificate = {'schema_version': '1.0', 'policy': POLICY, **gate,
                   'outcome': 'accepted' if gate['scene_ready'] or gate['all_requested_targets_passed'] else 'rejected',
                   'source_input_sha256': hashlib.sha256(Path(input_path).read_bytes()).hexdigest(),
                   'protected_data_sha256': original_fingerprint, 'inventory_passed': integrity_ok,
                   'stop_reason': stop, 'attempts': attempts,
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
