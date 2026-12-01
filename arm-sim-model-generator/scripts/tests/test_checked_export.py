import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_sim.checked_export import generate_checked, assess, clearance_repair, protected_data
from arm_sim.resources import hashes
SKILL = Path(__file__).resolve().parents[2]

class CheckedExportTests(unittest.TestCase):
    def test_actual_mujoco_runtime_and_auditable_inventory(self):
        import mujoco
        with tempfile.TemporaryDirectory() as directory:
            result = generate_checked(SKILL/'assets/two-revolute-driven.json', directory, ['mujoco','urdf'])
            run = Path(result['run_directory'])
            certificate = json.loads((run/'report/export_acceptance.json').read_text())
            manifest = json.loads((run/'report/manifest.json').read_text())
            self.assertEqual(certificate['outcome'], 'accepted')
            self.assertTrue(certificate['scene_ready'])
            self.assertEqual(manifest['targets']['mujoco']['runtime_validation'], 'passed')
            self.assertEqual(manifest['files'], hashes(run))
            self.assertTrue((run/'report/repair_history/attempt_0/validation.json').is_file())
            mujoco.MjModel.from_xml_path(str(run/manifest['targets']['mujoco']['entry']))

    def test_repair_preserves_design_and_respects_explicit_dimensions(self):
        raw = json.loads((SKILL/'assets/two-revolute-driven.json').read_text())
        before = copy.deepcopy(raw)
        checks = {'collision_review': {'status':'failed', 'findings':[{'parts':['a','b']}]}}
        fixed, evidence = clearance_repair(raw, checks, 1)
        self.assertEqual(raw, before)
        self.assertEqual(protected_data(fixed), protected_data(raw))
        self.assertEqual(fixed['dimensions']['appearance']['assembly_clearance_m'], .004)
        self.assertTrue(evidence['visual_and_collision_geometry_regenerated'])
        self.assertIsNone(clearance_repair(fixed, checks, 2)[0])
        self.assertIsNone(clearance_repair(raw, {'collision_review':{'status':'passed'}}, 1)[0])
        with self.assertRaises(ValueError): generate_checked('unused', '/tmp/unused', max_repairs=3)

    def test_failed_geometry_is_bounded_and_never_runs_physics(self):
        with tempfile.TemporaryDirectory() as directory:
            def failed(request, output, targets, runtime=False):
                run = Path(output)/('attempt_'+str(len(list(Path(output).glob('attempt_*')))))
                (run/'report').mkdir(parents=True)
                manifest = {'targets':{'mujoco':{'generated':True,'status':'failed','static_checks':'passed','assembly_validation':'passed','collision_validation':'failed','runtime_validation':'pending'}}}
                checks = {'mesh':{'closed_and_oriented':True},'module_packing':{'status':'passed'},'collision_review':{'status':'failed','findings':[{'parts':['support','beam']}], 'worst_case':{'overlap_evidence_m':.02}}}
                (run/'report/validation.json').write_text(json.dumps(checks))
                (run/'report/input_snapshot.json').write_text(Path(request).read_text())
                manifest['files'] = hashes(run)
                (run/'report/manifest.json').write_text(json.dumps(manifest))
                return {'run_directory':str(run)}
            with patch('arm_sim.checked_export.generate', side_effect=failed), patch('arm_sim.checked_export.validate') as physics:
                result = generate_checked(SKILL/'assets/two-revolute-driven.json', directory, ['mujoco'])
                physics.assert_not_called()
            cert = json.loads((Path(result['run_directory'])/'report/export_acceptance.json').read_text())
            self.assertEqual(result['status'],'failed')
            self.assertEqual(cert['outcome'],'rejected')
            self.assertFalse(cert['scene_ready'])
            self.assertEqual(len(cert['attempts']),3)
            self.assertEqual(cert['stop_reason'],'repair_budget_exhausted')
            self.assertTrue(all(a['protected_data_unchanged'] for a in cert['attempts']))
            self.assertEqual(len(list((Path(result['run_directory'])/'report/repair_history').iterdir())),3)

    def test_pending_runtime_and_unknown_geometry_are_not_passes(self):
        target = dict(generated=True,status='static_checked',static_checks='passed',assembly_validation='passed',collision_validation='passed',runtime_validation='pending')
        checks = dict(collision_review={'status':'passed'},module_packing={'status':'passed'},mesh={'closed_and_oriented':True})
        self.assertFalse(assess({'targets':{'mujoco':target}},checks)['scene_ready'])
        target['runtime_validation']='passed'
        self.assertTrue(assess({'targets':{'mujoco':target}},checks)['scene_ready'])
        missing=assess({'targets':{'mujoco':target}},checks,requested_targets=['mujoco','isaac'])
        self.assertFalse(missing['all_requested_targets_passed'])
        self.assertFalse(missing['targets']['isaac']['accepted'])
        checks['collision_review']['status']='needs_review'
        self.assertFalse(assess({'targets':{'mujoco':target}},checks)['scene_ready'])

if __name__ == '__main__': unittest.main()
