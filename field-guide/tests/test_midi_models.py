import copy,hashlib,struct,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from build_site import validate_midi
class MidiModels(unittest.TestCase):
 def fixture(self,p,model):
  if model=='slofo':
   raw=b'SLOFO-RP2350-MIDI-ABI1\0'.ljust(4096,b'\0');full=bytearray(17*512)
   for i,address in enumerate((0x10000000,*(0x10010000+i*256 for i in range(16)))):
    struct.pack_into('<I',full,i*512+12,address)
    if i:full[i*512+32:i*512+288]=raw[(i-1)*256:i*256]
   identity={'target':'slofo-rp2350-matrix','hardware':'waveshare-rp2350-matrix','address':0x10010000,'url':'installer/SloFO-MIDI.bin'}
  else:
   body=b'\xe9'+b'\0'*479;raw=body+hashlib.sha256(body).digest();full=bytearray(0x10000+len(raw));full[0x10000:]=raw
   identity={'target':'bearamin-lite-midi-prototype','hardware':'bearcv-dual-mcp4728-v1','url':'installer/Bearamin-Lite-MIDI-app.bin','imageSha256':raw[-32:].hex()}
  m={'schema':1,'method':'sysex','abi':1,'version':'2026.12.20.1','build':2026122001,'size':len(raw),'sha256':hashlib.sha256(raw).hexdigest(),**identity}
  (p/Path(m['url']).name).write_bytes(raw)
  return {'version':m['version'],'build':m['build'],'midi':m},bytes(full)
 def test_bound_payload_and_full_install_agree(self):
  for model in ('lite','slofo'):
   with self.subTest(model=model),tempfile.TemporaryDirectory() as d:
    p=Path(d);r,full=self.fixture(p,model)
    self.assertEqual(len(validate_midi(p,r,model,full)[1]),4096 if model=='slofo' else 512)
    for key,value in [('target','other'),('hardware','other'),('abi',2),('version','0.0.0.1'),('build',0),('size',0x200001),('sha256','0'*64),('url','installer/Other.bin')]:
     changed=copy.deepcopy(r);changed['midi'][key]=value
     with self.assertRaises(ValueError):validate_midi(p,changed,model,full)
    changed=bytearray(full);changed[1056 if model=='slofo' else 0x10000]^=1
    with self.assertRaises(ValueError):validate_midi(p,r,model,bytes(changed))
 def test_partial_slofo_sector_rejected_before_publication(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);r,full=self.fixture(p,'slofo');r['midi']['size']=4095
   with self.assertRaisesRegex(ValueError,'4 KiB'):validate_midi(p,r,'slofo',full)
 def test_legacy_release_does_not_advertise_midi(self):
  self.assertIsNone(validate_midi(Path('.'),{'version':'0.0.0.1','build':0},'slofo',b''))
if __name__=='__main__':unittest.main()
