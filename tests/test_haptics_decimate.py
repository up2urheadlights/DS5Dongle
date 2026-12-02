"""Host regression: python tests/test_haptics_decimate.py (requires g++ on PATH).

Builds the BL616 port's whole-number haptics decimator and WDL_Resampler, set
up as the firmware sets it up, and checks that they give the same samples.
See haptics_decimate_test.cpp.
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class HapticsDecimateTests(unittest.TestCase):
    def test_matches_wdl(self):
        wdl = ROOT / 'lib/WDL/WDL'
        self.assertTrue((wdl / 'resample.cpp').exists(),
                        'lib/WDL is not checked out: git submodule update --init lib/WDL')
        with tempfile.TemporaryDirectory() as directory:
            exe = Path(directory) / 'haptics_decimate_test'
            subprocess.run(
                ['g++', '-std=c++17', '-O2', '-Wall', '-fsigned-char',
                 '-DWDL_RESAMPLE_TYPE=float',
                 '-I', str(wdl), '-I', str(ROOT / 'src'),
                 str(ROOT / 'tests/haptics_decimate_test.cpp'),
                 str(wdl / 'resample.cpp'),
                 '-o', str(exe)],
                check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True)
            print(result.stdout, end='')
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
