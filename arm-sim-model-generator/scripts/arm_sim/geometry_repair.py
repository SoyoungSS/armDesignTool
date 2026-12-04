"""Evidence-directed concept-shell repair; kinematic spans and physical data are locked."""
import copy

MIN_RATIO = .4
STEP_RATIO = .8
MIN_DIMENSIONS = {'diameter_m': .008, 'axial_width_m': .004, 'width_m': .008, 'thickness_m': .006}


def geometry_repair(raw, checks, current, baseline):
    findings = checks.get('collision_review', {}).get('findings', [])
    conflicts = checks.get('module_packing', {}).get('conflicts', [])
    if not findings and not conflicts:
        return None, 'no_supported_geometry_repair'
    if not current or not baseline:
        return None, 'geometry_reference_missing'
    candidate = copy.deepcopy(raw)
    dims = candidate.setdefault('dimensions', {})
    changes, requests = [], set()
    joints = current['model']['joints']
    upstream = {j['child']: j for j in joints}

    def request(part_id):
        if '/' not in part_id:
            return
        owner, name = part_id.split('/', 1)
        if name == 'beam':
            requests.add(('links', owner))
        elif name == 'base':
            requests.add(('base', current['base_link']))
        elif name == 'flange':
            requests.add(('flange', owner))
        elif name in ['housing', 'slider'] and owner in upstream:
            requests.add(('joints', upstream[owner]['name']))
        else:
            for joint in sorted(joints, key=lambda j: -len(j['name'])):
                if name.startswith(joint['name']+'_'):
                    requests.add(('joints', joint['name']))
                    break

    for finding in findings:
        for part in finding.get('parts', []):
            request(part)
    for conflict in conflicts:
        for name in conflict.get('joints', []):
            requests.add(('joints', name))

    for group, name in sorted(requests):
        if group == 'joints':
            joint = next((j for j in joints if j['name'] == name), None)
            if joint is None:
                continue
            owner = joint['child']
        else:
            owner = name
        rec = current.get('geometry', {}).get(owner, {}).get('dimensions', {})
        initial = baseline.get('geometry', {}).get(owner, {}).get('dimensions', {})
        keys = ['width_m', 'thickness_m'] if group == 'links' else ['diameter_m', 'axial_width_m']
        if group == 'flange':
            rec, initial = rec.get('flange', {}), initial.get('flange', {})
        spec = dims.setdefault(group, {}).setdefault(name, {}) if group in ['joints', 'links'] else dims.setdefault(group, {})
        for key in keys:
            value, original = rec.get(key, {}).get('value'), initial.get(key, {}).get('value')
            if value is None or original is None:
                continue
            # Do not enlarge an already small input to meet the concept lower bound.
            lower = min(original, max(original*MIN_RATIO, MIN_DIMENSIONS[key]))
            proposed = max(lower, value*STEP_RATIO)
            if proposed >= value-1e-10:
                continue
            spec.pop(key.replace('_m', '_mm'), None)
            spec[key] = proposed
            changes.append({'path': f'dimensions.{group}.'+(name+'.' if group in ['joints','links'] else '')+key,
                            'before_m': value, 'after_m': proposed, 'lower_bound_m': lower})
    # Give an adjacent end housing room by shortening only the outer shell end,
    # never the joint-center distance, beam mass proxy or tool transform.
    for finding in findings:
        parts = finding.get('parts', [])
        for beam_id in parts:
            if not beam_id.endswith('/beam'):
                continue
            owner = beam_id.rsplit('/', 1)[0]
            down = next((j for j in joints if j['parent'] == owner), None)
            if down is None or down['type'] == 'prismatic':
                continue
            # A coincident pair's upstream shell uses the existing layout retreat.
            pairs = current.get('joint_layout', {}).get('pairs', [])
            if any(p['joints'][0] == down['name'] for p in pairs):
                continue
            if down['child']+'/housing' not in parts:
                continue
            span = current['geometry'][owner]['span_m']
            if span <= 1e-6:
                continue
            housing = current['geometry'][down['child']]['dimensions']
            target = min(span*.4, housing['diameter_m']['value']/2+.002)
            spec = dims.setdefault('links', {}).setdefault(owner, {})
            old = spec.get('distal_setback_m', spec.get('distal_setback_mm', 0)*.001)
            if target > old+1e-10:
                spec.pop('distal_setback_mm', None)
                spec['distal_setback_m'] = target
                changes.append({'path': f'dimensions.links.{owner}.distal_setback_m',
                                'before_m': old, 'after_m': target, 'upper_bound_m': span*.4})
    if not changes:
        return None, 'geometry_bounds_exhausted'
    return candidate, {'strategy': 'collision_directed_shell_dimensions', 'changes': changes,
                       'visual_and_collision_geometry_regenerated': True,
                       'minimum_ratio_to_original': MIN_RATIO,
                       'basis': 'reported colliding parts and packing conflicts; real shell and module dimensions change together',
                       'manufacturing_and_module_fit': 'concept geometry only; detailed strength and internal component fit require design review'}
