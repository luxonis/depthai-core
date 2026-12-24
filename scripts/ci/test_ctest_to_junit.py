import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

import ctest_to_junit


class CTestReportTest(unittest.TestCase):
    def test_skipped_case_matches_suite_counts(self):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "ctest.log"
            report = Path(directory) / "report.xml"
            log.write_text(
                "[cpu] 1/2 Test #1: ready ......... Passed 0.01 sec\n"
                "[cpu] 2/2 Test #2: optional ...... ***Skipped 0.02 sec\n"
                "[cpu] 100% tests passed, 0 tests failed out of 2\n"
            )
            ctest_to_junit.write_junit(report, "", *ctest_to_junit.parse_log(log))
            suite = ET.parse(report).getroot().find("testsuite")
            self.assertEqual(suite.get("skipped"), "1")
            self.assertEqual(suite.get("errors"), "0")
            skipped = suite.findall("testcase[skipped]")
            self.assertEqual([case.get("name") for case in skipped], ["#2 optional"])
