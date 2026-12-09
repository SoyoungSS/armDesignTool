"""Reference-layout checks use measured signed peaks and real artifact links."""
import csv
from html.parser import HTMLParser
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from urllib.parse import unquote

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import load_review
import joint_exports
import test_joint_exports as fixture_module


class Links(HTMLParser):
    def __init__(self):
        super().__init__(); self.links=[]
    def handle_starttag(self, tag, attrs):
        self.links += [v for k,v in attrs if k=='href' and not v.startswith('#')]


class ReviewTests(unittest.TestCase):
    def test_signed_peak_time_phase_source_rms_and_portable_links(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=fixture_module.JointExportTests().fixture(temporary)
            path=run/'data/joints.csv'
            path.write_text(path.read_text(encoding='utf-8-sig').replace('-2.0','-9.0'))
            original=path.read_bytes()
            (run/'data/events.jsonl').write_text(json.dumps({'time_s':0.,'event':{'type':'capture','item':4}})+'\n')
            with patch.object(load_review,'plot_all',return_value=({},[])):
                index=joint_exports.export(run)
            review=index['review']
            self.assertEqual(review['format'],'load_review')
            with (run/review['summary_csv']).open(encoding='utf-8-sig') as stream:
                row=next(csv.DictReader(stream))
            self.assertEqual(float(row['peak_signed']),-9.)
            self.assertEqual(float(row['peak_abs']),9.)
            self.assertEqual(float(row['peak_time_s']),0.)
            self.assertEqual(float(row['time_rms']),3.5)  # Use canonical statistics, not decimated lines.
            self.assertEqual(row['held_item'],'4')
            self.assertEqual(row['phase'],'initial')
            for entry in ['index.html','reports/report.html']:
                html=(run/entry).read_text()
                parser=Links();parser.feed(html)
                self.assertTrue(parser.links)
                for link in parser.links:
                    target=(run/entry).parent/unquote(link)
                    self.assertTrue(target.is_file(),(entry,link))
                self.assertIn('incomplete_or_failed',html)
                self.assertNotIn('grocery_sort.mp4',html)
                self.assertNotIn('<script>unsafe',html)
            self.assertEqual(path.read_bytes(),original)

    def test_no_graphing_dependency_reports_partial_without_losing_csv(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=fixture_module.JointExportTests().fixture(temporary)
            with patch('load_review.importlib.util.find_spec',return_value=None):
                index=joint_exports.export(run)
            self.assertEqual(index['review']['status'],'partial')
            self.assertTrue((run/index['modules'][0]['state_csv']).is_file())
            self.assertIn('matplotlib',(run/'index.html').read_text())

    def test_stale_automatic_video_is_not_presented_without_verified_replay(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=fixture_module.JointExportTests().fixture(temporary)
            (run/'media').mkdir()
            (run/'media/simulation.mp4').write_bytes(b'stale unverified media')
            with patch.object(load_review,'plot_all',return_value=({},[])):
                index=joint_exports.export(run)
            self.assertEqual(index['video']['status'],'unavailable')
            self.assertNotIn('<video ',(run/'index.html').read_text())

    def test_replay_section_contains_video_without_trajectory_or_screenshots(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=fixture_module.JointExportTests().fixture(temporary)
            (run/'media').mkdir()
            (run/'media/simulation.mp4').write_bytes(b'test video reference')
            (run/'media/final.png').write_bytes(b'unused screenshot')
            with patch.object(load_review,'plot_all',return_value=({},[])), patch('export_video.ensure_video',return_value={'status':'exported','path':'media/simulation.mp4'}):
                joint_exports.export(run)
            section=(run/'index.html').read_text().split('<h2 id="replay">',1)[1].split('<h2 id="data">',1)[0]
            self.assertIn('<video ',section)
            self.assertNotIn('<img ',section)
            self.assertNotIn('final.png',section)
            self.assertNotIn('trajectory',section)


if __name__=='__main__':unittest.main()
