import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from timing_budget import check


class TimingBudgetTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.project = Path(self.tmp.name)
        self.c = dict(cycles=1, max_time_s=41, timing=dict(schedule_file='schedule.json', settling_budget_s=1))

    def schedule(self, segments):
        (self.project/'schedule.json').write_text(json.dumps(dict(segments=segments)))

    def test_rejects_65_seconds_inside_41_second_contract(self):
        self.schedule([dict(duration=32, gate='capture', gate_slack=2), dict(duration=33, gate='release', gate_slack=2)])
        result = check(self.c, self.project)
        self.assertEqual(result['status'], 'failed'); self.assertEqual(result['required_time_s'], 70)
        self.c['max_time_s'] = 71
        self.assertEqual(check(self.c, self.project)['status'], 'passed')
        self.c['dt_s'] = .002
        self.assertAlmostEqual(check(self.c, self.project)['required_time_s'], 70.004)

    def test_cycles_and_gate_budget_must_be_explicit(self):
        self.schedule([dict(duration_s=3, gate='capture')])
        with self.assertRaisesRegex(ValueError, 'wait_budget'): check(self.c, self.project)
        self.schedule([dict(duration_s=3, wait_budget_s=2)])
        self.c['cycles'] = 2
        with self.assertRaisesRegex(ValueError, 'schedule_scope'): check(self.c, self.project)
        self.c['timing']['schedule_scope'] = 'per_cycle'
        self.assertEqual(check(self.c, self.project)['required_time_s'], 11)

    def test_unknown_schedule_is_not_claimed_as_verified(self):
        self.c['timing'] = {}
        self.assertEqual(check(self.c, self.project)['status'], 'not_provided')
        self.c['timing'] = dict(schedule_file='../outside.json')
        with self.assertRaisesRegex(ValueError, 'inside'): check(self.c, self.project)

    def test_bad_durations_and_negative_waits_are_rejected(self):
        for entry in [dict(duration=0), dict(duration=True), dict(duration=2, wait_budget_s=-1)]:
            self.schedule([entry])
            with self.assertRaises(ValueError): check(self.c, self.project)


if __name__ == '__main__': unittest.main()
