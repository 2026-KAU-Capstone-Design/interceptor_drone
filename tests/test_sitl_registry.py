"""Two foreground registrations must leave one complete JSON registry."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class RegistryTest(unittest.TestCase):
    def test_sequential_registration_replaces_instead_of_appending(self):
        script=Path(__file__).resolve().parents[1]/'tools/register_sitl_process.py'
        with tempfile.TemporaryDirectory() as run:
            for stage in ('agent','px4'):
                subprocess.run([sys.executable,str(script),stage,str(os.getpid()),run],check=True)
            data=json.loads((Path(run)/'manual_processes.json').read_text())
            self.assertEqual(set(data),{'agent','px4'})
            self.assertEqual(data['agent']['pid'],os.getpid())


if __name__=='__main__':
    unittest.main()
