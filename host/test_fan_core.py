#!/usr/bin/env python3
"""Build the host C++ core and replay shared golden vectors through it.

Runs gen_golden_vectors.py, compiles firmware/core/tests/test_core.cpp with
g++, and executes the binary over every vector. Both implementations must
agree exactly; any divergence fails loud.
"""

import glob
import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
VECTORS = os.path.join(HERE, "golden_vectors")
TEST_CPP = os.path.join(ROOT, "firmware", "core", "tests", "test_core.cpp")


class CoreTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        proc = subprocess.run(
            [sys.executable, os.path.join(HERE, "gen_golden_vectors.py")],
            capture_output=True, text=True)
        assert proc.returncode == 0, proc.stdout + proc.stderr
        cls.vectors = sorted(glob.glob(os.path.join(VECTORS, "*.a.csv")) +
                             glob.glob(os.path.join(VECTORS, "*.b.csv")))
        assert cls.vectors, "no golden vectors generated"
        cls.binary = os.path.join(VECTORS, "test_core")
        proc = subprocess.run(
            ["g++", "-std=c++17", "-Wall", "-Wextra", "-O1",
             TEST_CPP, "-o", cls.binary],
            capture_output=True, text=True)
        assert proc.returncode == 0, proc.stdout + proc.stderr

    def test_lifecycle_and_replay(self):
        proc = subprocess.run([self.binary] + self.vectors,
                              capture_output=True, text=True)
        print(proc.stdout)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("CORE ALL PASS", proc.stdout)


if __name__ == "__main__":
    unittest.main()
