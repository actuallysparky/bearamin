import hashlib,json,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from build_site import read_release, validate_midi
from prepare_release import prepare
class ReleaseSafety(unittest.TestCase):
 def fixture(self,p):
  data=b'known firmware bytes';(p/'app.bin').write_bytes(data)
  m={'schema':1,'product':'virtual','build':10,'version':'0.3.0.2','files':{'app.bin':{'size':len(data),'sha256':hashlib.sha256(data).hexdigest()}}};(p/'metadata.json').write_text(json.dumps(m));return m
 def test_tampered_image_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);self.fixture(p);(p/'app.bin').write_bytes(b'changed firmware bytes')
   with self.assertRaises(ValueError):read_release(p,'virtual')
 def test_path_escape_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);m=self.fixture(p);m['files']['../app.bin']=m['files'].pop('app.bin');(p/'metadata.json').write_text(json.dumps(m))
   with self.assertRaises(ValueError):read_release(p,'virtual')
 def test_wrong_product_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);self.fixture(p)
   with self.assertRaises(ValueError):read_release(p,'lite')
 def test_symlink_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);self.fixture(p);(p/'real.bin').write_bytes((p/'app.bin').read_bytes());(p/'app.bin').unlink();(p/'app.bin').symlink_to(p/'real.bin')
   with self.assertRaises(ValueError):read_release(p,'virtual')
 def test_lite_midi_payload_packaged_exactly(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);build=p/'build';build.mkdir();companions=p/'companions';companions.mkdir();out=p/'out'
   raw=bytes([0xe9])+b'\x00'*511;app=raw+hashlib.sha256(raw).digest()
   full=bytearray(b'\xff'*4194304);full[0]=0xe9;full[12:14]=b'\x09\x00';full[0x10000:0x10000+len(app)]=app
   files={'Bearamin-Lite-MIDI--full.bin':bytes(full),'Bearamin-Lite-MIDI--app.bin':app,'Bearamin-Lite-MIDI--partitions.bin':b'\xff'*3072}
   for n,v in files.items():(build/n).write_bytes(v)
   source={'version':'0.2.1.4','build':2026123001,'update':'sysex','update_abi':1,'update_chunk_size':256,'files':{n:{'size':len(v),'sha256':hashlib.sha256(v).hexdigest()} for n,v in files.items()}}
   (build/'manifest.json').write_text(json.dumps(source));(companions/'family.json').write_text(json.dumps({'products':{'bridge':{}}}))
   for n in ['T-Dongle-MIDI.bin','TDongleBridge.bin','partition-table.bin']:(companions/n).write_bytes(b'bytes')
   m=prepare('lite',build,out,p,companions)
   meta,payload=validate_midi(out,m['installer'],'lite',full)
   self.assertEqual(payload,app);self.assertEqual(meta['build'],source['build']);self.assertEqual(meta['imageSha256'],app[-32:].hex())
   source['update_abi']=2;(build/'manifest.json').write_text(json.dumps(source))
   with self.assertRaises(ValueError):prepare('lite',build,p/'bad',p,companions)
if __name__=='__main__':unittest.main()
