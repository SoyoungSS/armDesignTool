"""Check an explicitly declared adapter schedule before expensive scene execution.

This checks budgets, not whether a controller follows its schedule. Adapters may
provide timing.schedule_file (or the legacy timing.path) with segments containing
positive duration_s/duration and optional nonnegative wait_budget_s/gate_slack.
"""
import argparse
import json
import math
from pathlib import Path


def number(value, name, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0 or (positive and value == 0):
        raise ValueError(f'{name}: expected finite {"positive" if positive else "nonnegative"} seconds')
    return float(value)


def check(contract, project):
    timing = contract.get('timing', {})
    if not isinstance(timing, dict):
        return dict(status='not_provided', scope='Legacy free-text timing; runtime timeout remains enforced')
    relative = timing.get('schedule_file', timing.get('path'))
    if not relative:
        return dict(status='not_provided', scope='No discrete execution schedule declared; runtime timeout remains enforced')
    if not isinstance(relative, str):
        raise ValueError('Timing schedule must be a project-relative filename')
    root = Path(project).resolve()
    filename = (root / relative).resolve()
    if not filename.is_relative_to(root):
        raise ValueError('Timing schedule must be inside the task project')
    schedule = json.loads(filename.read_text(encoding='utf8'))
    if not isinstance(schedule, dict):
        raise ValueError('Timing schedule must be an object containing segments')
    segments = schedule.get('segments')
    if segments is None and 'schedule_file' not in timing:
        return dict(status='not_provided', scope='Legacy path is not a discrete execution schedule')
    if not isinstance(segments, list) or not segments:
        raise ValueError('Timing schedule needs a nonempty segments list')
    if contract['cycles'] > 1 and timing.get('schedule_scope') not in ('per_cycle', 'all_cycles'):
        raise ValueError('Declare timing.schedule_scope for a multi-cycle schedule')
    motion = waits = 0.
    for i, segment in enumerate(segments):
        if not isinstance(segment, dict):
            raise ValueError(f'segment {i}: expected an object')
        motion += number(segment.get('duration_s', segment.get('duration')), f'segment {i} duration', True)
        # A gate without a declared wait allowance is an incomplete budget.
        wait = segment.get('wait_budget_s', segment.get('gate_slack'))
        if segment.get('gate') and wait is None:
            raise ValueError(f'segment {i}: declare wait_budget_s/gate_slack for the completion gate')
        waits += number(wait if wait is not None else 0, f'segment {i} wait')
    multiplier = contract['cycles'] if timing.get('schedule_scope') == 'per_cycle' else 1
    settling = number(timing.get('settling_budget_s', 0), 'settling_budget_s')
    rounding = number(contract.get('dt_s', 0), 'dt_s') * len(segments) * multiplier
    required = (motion + waits) * multiplier + settling + rounding
    available = number(contract['max_time_s'], 'max_time_s', True)
    return dict(status='passed' if required <= available + 1e-9 else 'failed',
                schedule_file=relative, segment_count=len(segments), motion_s=motion * multiplier,
                wait_budget_s=waits * multiplier, settling_budget_s=settling,
                step_rounding_budget_s=rounding,
                required_time_s=required, available_time_s=available,
                scope='Declared sequential motion and waiting budget; not task completion proof')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(); parser.add_argument('--project', required=True); parser.add_argument('--out', required=True)
    args = parser.parse_args(); root = Path(args.project)
    report = check(json.loads((root / 'task_contract.json').read_text()), root)
    Path(args.out).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf8')
    print(json.dumps(report, ensure_ascii=False))
