"""Recorded-pose media must be reusable and must not alter physical results."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from export_video import ensure_video


class VideoTests(unittest.TestCase):
    def fixture(self, directory):
        run=Path(directory)
        for name in ['input','data','reports']:(run/name).mkdir()
        (run/'input/scene.xml').write_text('<mujoco><worldbody><body><joint name="J1"/><geom type="capsule" size=".04 .2" pos="0 0 .2" mass="1"/></body></worldbody></mujoco>')
        (run/'input/task_contract.json').write_text(json.dumps({'scene':'scene.xml'}))
        (run/'reports/result.json').write_text('{"status":"incomplete_or_failed","reason":"original timeout"}')
        with (run/'data/replay.jsonl').open('w') as stream:
            for t in [0.,.5,1.]:stream.write(json.dumps({'time_s':t,'qpos':[t*.4],'cycle':1,'phase':'move'})+'\n')
        return run

    def test_media_failure_preserves_measured_result(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=self.fixture(temporary);original=(run/'reports/result.json').read_bytes()
            with patch('export_video.subprocess.run',side_effect=RuntimeError('No encoder')):
                result=ensure_video(run)
            self.assertEqual(result['status'],'failed');self.assertIn('No encoder',result['reason'])
            self.assertEqual((run/'reports/result.json').read_bytes(),original)

    def test_no_replay_is_explicit_unavailable(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=self.fixture(temporary);(run/'data/replay.jsonl').unlink()
            self.assertEqual(ensure_video(run)['status'],'unavailable')

    @unittest.skipUnless(importlib.util.find_spec('OpenGL') and importlib.util.find_spec('imageio_ffmpeg'),'Requires video dependencies')
    def test_real_mp4_and_hash_cache_without_physics_rerun(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=self.fixture(temporary);original=(run/'reports/result.json').read_bytes()
            result=ensure_video(run)
            self.assertEqual(result['status'],'exported',result)
            self.assertEqual(result['recorded_end_s'],1.)
            self.assertGreater(result['frames'],20)
            self.assertEqual((run/result['path']).read_bytes()[4:8],b'ftyp')
            self.assertEqual((run/'reports/result.json').read_bytes(),original)
            with patch('export_video.subprocess.run',side_effect=AssertionError('Cached video should not be rendered again')):
                self.assertEqual(ensure_video(run),result)


if __name__=='__main__':unittest.main()
