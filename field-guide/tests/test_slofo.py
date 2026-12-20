import hashlib,json,struct,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from build_site import validate_slofo
class SlofoImage(unittest.TestCase):
 def fixture(self,p,mutate=None):
  b=bytearray(1024)
  for i in range(2):
   struct.pack_into('<8I',b,i*512,0x0a324655,0x9e5d5157,0x2000,0x10000000+i*256,256,i,2,0xe48bff59)
   struct.pack_into('<I',b,i*512+508,0x0ab16f30)
  if mutate:struct.pack_into('<I',b,*mutate)
  (p/'SloFO.uf2').write_bytes(b)
  claim={'size':len(b),'sha256':hashlib.sha256(b).hexdigest()}
  r={'schema':1,'target':'slofo-rp2350-matrix','hardware':'waveshare-rp2350-matrix','method':'uf2','url':'installer/SloFO.uf2','version':'2026.12.18.2','build':2026121802,**claim}
  (p/'metadata.json').write_text(json.dumps({'schema':1,'product':'slofo','version':r['version'],'build':r['build'],'installer':r,'files':{'SloFO.uf2':claim}}))
 def test_target_layout_rejected_even_with_matching_hash(self):
  for mutate in (None,(28,0xe48bff56),(12,0x10ff0000),(524,0x10000000),(12,0x10000100)):
   with tempfile.TemporaryDirectory() as d:
    p=Path(d);self.fixture(p,mutate)
    if mutate:
     with self.assertRaises(ValueError):validate_slofo(p)
    else:self.assertEqual(len(validate_slofo(p)[1]),1024)
 def test_metadata_identity_matches_installer_and_payload(self):
  for change in ('version','missing-file','claim'):
   with tempfile.TemporaryDirectory() as d:
    p=Path(d);self.fixture(p);path=p/'metadata.json';m=json.loads(path.read_text())
    if change=='version':m['version']=m['installer']['version']='unknown'
    elif change=='missing-file':m['files']={'Other.uf2':m['files'].pop('SloFO.uf2')};(p/'Other.uf2').write_bytes((p/'SloFO.uf2').read_bytes())
    else:m['installer']['sha256']='0'*64
    path.write_text(json.dumps(m))
    with self.assertRaises(ValueError):validate_slofo(p)
if __name__=='__main__':unittest.main()
