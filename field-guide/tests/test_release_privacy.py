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

 def test_uf2_split_private_path_is_rejected(self):
  import struct
  with tempfile.TemporaryDirectory() as tmp:
   root=Path(tmp);payload=b'x'*250+b'/Users/private/source.c';blocks=[]
   for i in range(2):
    part=payload[i*256:(i+1)*256].ljust(256,b'\x00');block=bytearray(512)
    struct.pack_into('<8I',block,0,0x0a324655,0x9e5d5157,0x2000,0x10000000+i*256,256,i,2,0xe48bff56);block[32:288]=part;struct.pack_into('<I',block,508,0x0ab16f30);blocks.append(block)
   (root/'bearamin_virtual_2040.uf2').write_bytes(b''.join(blocks))
   entry=root/'entry.json';entry.write_text('{"version":"0.3.0.9","build":1}')
   with self.assertRaisesRegex(ValueError,'Private machine data'):prepare('virtual',root,root/'out',root,entry=entry)
