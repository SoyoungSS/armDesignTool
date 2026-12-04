import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_sim.checked_export import generate_checked, assess, protected_data
from arm_sim.resources import hashes
from arm_sim.geometry_repair import geometry_repair
from arm_sim.model import normalize
from arm_sim.geometry import build_geometry, mass_properties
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

    def test_actual_geometry_repair_keeps_kinematics_and_estimated_inertia(self):
        raw = json.loads((SKILL/'assets/two-revolute-driven.json').read_text())
        raw['dimensions'] = {'joints': {'J1': {'diameter_m':.18,'axial_width_m':.10}},
                             'links': {'J1_link': {'width_m':.12,'thickness_m':.10}}}
        raw['export']['mode']='concept'
        raw['physics']['estimation']={'method':'known_mass_proxy'}
        for joint in raw['model']['joints']:
            for component in joint['components']: component.pop('inertia_kg_m2',None)
        with tempfile.TemporaryDirectory() as directory:
            source=Path(directory)/'request.json';source.write_text(json.dumps(raw))
            before=source.read_bytes()
            result=generate_checked(source,Path(directory)/'output',['mujoco','urdf'])
            run=Path(result['run_directory'])
            certificate=json.loads((run/'report/export_acceptance.json').read_text())
            self.assertEqual(certificate['outcome'],'accepted')
            self.assertEqual(source.read_bytes(),before)
            self.assertGreater(len(certificate['attempts']),1)
            first=Path(certificate['attempts'][0]['run_directory'])
            initial=json.loads((first/'report/normalized_model.json').read_text())
            final=json.loads((run/'report/normalized_model.json').read_text())
            for key in ['model','installation','components','mass_properties','drives','collision_exclusions']:
                self.assertEqual(initial[key],final[key],key)
            self.assertEqual(certificate['attempts'][0]['collision_status'],'failed')
            self.assertEqual(certificate['attempts'][-1]['collision_status'],'passed')
            self.assertTrue(all(a['resolved_physics_unchanged'] for a in certificate['attempts']))
            self.assertLess(final['geometry']['J1_link']['dimensions']['diameter_m']['value'],.18)
            for kind in ['visual','collision']:
                self.assertNotEqual((first/f'meshes/J1_link_housing_{kind}.stl').read_bytes(),(run/f'meshes/J1_link_housing_{kind}.stl').read_bytes())
            self.assertEqual(json.loads((run/'report/manifest.json').read_text())['targets']['mujoco']['runtime_validation'],'passed')

    def test_density_mass_is_not_reestimated_on_repaired_shell(self):
        raw=json.loads((SKILL/'assets/two-revolute-driven.json').read_text())
        raw['model']['joints'][0]['components']=[]
        raw['dimensions']={'joints':{'J1':{'diameter_m':.18,'axial_width_m':.10}},'links':{'J1_link':{'width_m':.12,'thickness_m':.10}}}
        raw['export']['mode']='concept';raw['physics']['estimation']={'method':'uniform_density','density_kg_m3':500}
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);source=root/'request.json';source.write_text(json.dumps(raw))
            result=generate_checked(source,root/'output',['urdf'])
            run=Path(result['run_directory']);cert=json.loads((run/'report/export_acceptance.json').read_text())
            self.assertEqual(cert['outcome'],'accepted')
            original=json.loads((Path(cert['attempts'][0]['run_directory'])/'report/normalized_model.json').read_text())
            final=json.loads((run/'report/normalized_model.json').read_text())
            self.assertEqual(original['mass_properties'],final['mass_properties'])
            naive=normalize(json.loads((run/'report/input_snapshot.json').read_text()));(root/'naive').mkdir()
            g=build_geometry(naive,root/'naive');mass_properties(naive,g)
            self.assertNotEqual(naive['mass_properties']['J1_link']['mass_kg'],final['mass_properties']['J1_link']['mass_kg'])

    def test_geometry_repair_is_local_bounded_and_preserves_input(self):
        raw=json.loads((SKILL/'assets/two-revolute-driven.json').read_text())
        raw['dimensions']={'joints':{'J1':{'diameter_mm':80}},'links':{'J1_link':{'max_envelope_m':[1,1,1]}}}
        before=copy.deepcopy(raw)
        with tempfile.TemporaryDirectory() as directory:
            n=normalize(raw);build_geometry(n,Path(directory))
        checks={'collision_review':{'findings':[{'parts':['base_link/beam','J1_link/housing']}]}}
        fixed,evidence=geometry_repair(raw,checks,n,n)
        self.assertEqual(raw,before)
        self.assertEqual(protected_data(fixed),protected_data(raw))
        self.assertNotIn('diameter_mm',fixed['dimensions']['joints']['J1'])
        self.assertEqual(fixed['dimensions']['links']['J1_link']['max_envelope_m'],[1,1,1])
        self.assertNotIn('J2',fixed['dimensions']['joints'])
        self.assertTrue(all(c['after_m']>=c.get('lower_bound_m',0) for c in evidence['changes']))
        self.assertTrue(evidence['visual_and_collision_geometry_regenerated'])
        with self.assertRaises(ValueError):generate_checked('unused','/tmp/unused',max_repairs=9)

    def test_failed_geometry_is_bounded_and_never_runs_physics(self):
        with tempfile.TemporaryDirectory() as directory:
            def failed(request, output, targets, runtime=False, frozen_physics=None):
                run = Path(output)/('attempt_'+str(len(list(Path(output).glob('attempt_*')))))
                (run/'report').mkdir(parents=True)
                manifest = {'targets':{'mujoco':{'generated':True,'status':'failed','static_checks':'passed','assembly_validation':'passed','collision_validation':'failed','runtime_validation':'pending'}}}
                checks = {'mesh':{'closed_and_oriented':True},'module_packing':{'status':'passed'},'collision_review':{'status':'failed','findings':[{'parts':['base_link/beam','J1_link/housing']}], 'worst_case':{'overlap_evidence_m':.02}}}
                (run/'meshes').mkdir()
                normalized=normalize(json.loads(Path(request).read_text()));build_geometry(normalized,run/'meshes');mass_properties(normalized,{k:{'proxy':{'kind':v['mass_proxy']['kind'],'size':v['mass_proxy']['size'],'T':v['mass_proxy']['T']}} for k,v in normalized['geometry'].items()})
                (run/'report/normalized_model.json').write_text(json.dumps(normalized))
                (run/'report/validation.json').write_text(json.dumps(checks))
                (run/'report/input_snapshot.json').write_text(Path(request).read_text())
                manifest['files'] = hashes(run)
                (run/'report/manifest.json').write_text(json.dumps(manifest))
                return {'run_directory':str(run)}
            with patch('arm_sim.checked_export.generate', side_effect=failed), patch('arm_sim.checked_export.validate') as physics:
                result = generate_checked(SKILL/'assets/two-revolute-driven.json', directory, ['mujoco'],max_repairs=2)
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
