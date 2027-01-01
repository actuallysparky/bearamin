import sys, tempfile, unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from prepare_release import prepare

class ReleasePrivacy(unittest.TestCase):
 def test_prebuilt_toolchain_assertion_paths_only(self):
  with tempfile.TemporaryDirectory() as tmp:
   root=Path(tmp); build=root/'build'; build.mkdir()
   prefix=b'/Volumes/data/jenkins/workspace/GNU-toolchain/arm-13/src/newlib-cygwin/newlib/libc/stdlib/'
   for payload,allowed in [(prefix+b'gdtoa-gethex.c',True),(prefix+b'mprec.c',True),(prefix+b'other.c',False),(b'/Users/private/source.c',False),(b'/Volumes/EngineeringState/source.c',False),(prefix+b'mprec.c\x00/Users/private/source.c',False)]:
    for name in ['bearamin-sidecar-s3.bin','bearamin-sidecar-s3--app.bin','bearamin-matrix-vl53l7cx-s3.bin','bearamin-matrix-vl53l7cx-s3--app.bin','bearamin-dpt-multimode.bin']:(build/name).write_bytes(payload)
    with self.assertRaises(ValueError) as caught:prepare('full',build,root/'out',root,version='test')
    self.assertEqual('Private machine data' in str(caught.exception),not allowed)
