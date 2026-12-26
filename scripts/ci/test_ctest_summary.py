import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class CTestSummaryTest(unittest.TestCase):
    def test_counts_without_final_summary(self):
        log = """[cpu]     Start 1: works
[cpu] 1/4 Test #1: works ..........   Passed    0.03 sec
[cpu]     Start 2: disabled
[cpu] 2/4 Test #2: disabled .......***Not Run (Disabled)   0.00 sec
[cpu]     Start 3: optional
[cpu] 3/4 Test #3: optional .......***Skipped   0.02 sec
[cpu]     Start 4: interrupted
"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "ctest.log"
            path.write_text(log)
            script = Path(__file__).with_name("ctest_summary.py")
            summary = subprocess.check_output([sys.executable, str(script), str(path)], text=True)
        self.assertIn("| cpu (incomplete, no ctest summary) | 2 | 1 | 3 |", summary)
        self.assertIn("#4 interrupted - Did not finish", summary)
        self.assertNotIn("disabled", summary)
