"""Public release checks. The Citadel staging tests live with its publisher."""
import unittest, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from build_site import require_newer_lite

class LitePublication(unittest.TestCase):
    def test_version_and_build_must_advance_together(self):
        previous = dict(version='0.2.1.26', build=200)
        require_newer_lite(previous, dict(version='0.2.1.27', build=201))
        for version, build in [('0.2.1.27', 199), ('0.2.1.26', 201),
                               ('0.2.1.25', 201), ('0.2.1.27', 200)]:
            with self.assertRaises(ValueError):
                require_newer_lite(previous, dict(version=version, build=build))

if __name__ == '__main__':
    unittest.main()
