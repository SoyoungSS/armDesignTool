from pathlib import Path
import sys
import unittest
from unittest.mock import patch
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from storage_budget import estimate,check_space,RESERVE_BYTES

class StorageTests(unittest.TestCase):
    def test_larger_or_finer_tasks_require_more_recording_capacity(self):
        a=estimate(dict(max_time_s=10,dt_s=.001),7,7,42,7,6,10**10)
        b=estimate(dict(max_time_s=100,dt_s=.0001),7,7,42,7,6,10**10)
        self.assertGreater(b['estimated_required_bytes'],a['estimated_required_bytes'])
        low=estimate(dict(max_time_s=100,dt_s=.0001),7,7,42,7,6,RESERVE_BYTES)
        self.assertEqual(low['status'],'failed')
    def test_runtime_reserve_prevents_writing_until_disk_is_full(self):
        with patch('storage_budget.shutil.disk_usage',return_value=SimpleNamespace(free=1)):
            with self.assertRaisesRegex(OSError,'STORAGE_RESERVE_LOW'):check_space('.')
        with patch('storage_budget.shutil.disk_usage',return_value=SimpleNamespace(free=RESERVE_BYTES+1)):check_space('.')

if __name__=='__main__':unittest.main()
