#!/usr/bin/env python3
"""Assemble the shared public installer from verified current release assets."""
import argparse, hashlib, json, re, shutil, subprocess, tempfile, time
from pathlib import Path
PRODUCTS={'lite':'bearamin-lite-','virtual':'bearamin-virtual-','full':'bearamin-beta.'}
STATIC=('style.css','app.js','protocol.js','install-protocol.js','install.css','panel.png','boot-slofo.png','boot-bearamin.png','usb-help.html','bootsel.html','manuals/Bearamin-Lite-User-Manual.pdf','manuals/Bearamin-Virtual-User-Manual.pdf','manuals/SloFO-User-Manual.pdf')
def read_release(directory, product):
 m=json.loads((directory/'metadata.json').read_text())
 if m.get('schema')!=1 or m.get('product')!=product or type(m.get('build')) is not int or m['build']<0:raise ValueError('Invalid release identity')
 if not isinstance(m.get('files'),dict) or not m['files']:raise ValueError('Missing release payloads')
 for name,claim in m['files'].items():
  if not re.fullmatch(r'[A-Za-z0-9_.-]+',name):raise ValueError('Unsafe release filename')
  p=directory/name
  if not p.is_file() or p.is_symlink() or not 0<p.stat().st_size<=32*1024*1024:raise ValueError('Invalid release payload')
  b=p.read_bytes()
  if len(b)!=claim['size'] or hashlib.sha256(b).hexdigest()!=claim['sha256']:raise ValueError('Release size/hash mismatch')
 return m


MIDI_SPECS={
 'slofo':('slofo-rp2350-matrix','waveshare-rp2350-matrix','installer/SloFO-MIDI.bin',0x1f0000,0x10010000),
 'lite':('bearamin-lite-midi-prototype','bearcv-dual-mcp4728-v1','installer/Bearamin-Lite-MIDI-app.bin',0x140000,None),
}
def validate_midi(directory, installer, model, full):
 m=installer.get('midi')
 if m is None:return None
 target,hardware,url,limit,address=MIDI_SPECS[model]
 if (m.get('schema'),m.get('target'),m.get('hardware'),m.get('method'),m.get('abi'),m.get('url'),m.get('version'),m.get('build'))!=(1,target,hardware,'sysex',1,url,installer['version'],installer['build']):raise ValueError('Wrong MIDI update identity/ABI')
 if (address is None and 'address' in m) or (address is not None and m.get('address')!=address):raise ValueError('Wrong MIDI update address')
 if type(m.get('size')) is not int or not 512<=m['size']<=limit:raise ValueError('MIDI update bounds rejected')
 if model=='slofo' and m['size']%4096:raise ValueError('SloFo MIDI firmware must include complete 4 KiB flash sectors')
 path=directory/Path(url).name
 if path.is_symlink():raise ValueError('Symlink MIDI update rejected')
 raw=path.read_bytes()
 if len(raw)!=m['size'] or hashlib.sha256(raw).hexdigest()!=m.get('sha256'):raise ValueError('MIDI update hash/size mismatch')
 if model=='lite':
  if raw[0]!=0xe9 or len(raw)<32 or hashlib.sha256(raw[:-32]).digest()!=raw[-32:] or m.get('imageSha256')!=raw[-32:].hex() or full[0x10000:0x10000+len(raw)]!=raw:raise ValueError('Lite OTA image differs from full installer')
 else:
  import struct
  if b'SLOFO-RP2350-MIDI-ABI1\0' not in raw:raise ValueError('Missing SloFO updater ABI marker')
  pages={struct.unpack_from('<I',full,i+12)[0]:full[i+32:i+288] for i in range(0,len(full),512)}
  expected=b''.join(pages.get(address+i,b'') for i in range(0,len(raw),256))[:len(raw)]
  if expected!=raw:raise ValueError('SloFO MIDI image differs from full installer')
 return m,raw

def validate_slofo(directory):
 m=read_release(directory,'slofo');r=m['installer']
 if not isinstance(m.get('version'),str) or not re.fullmatch(r'\d+(?:\.\d+){3}',m['version']) or 'SloFO.uf2' not in m['files']:raise ValueError('Invalid SloFO release identity')
 if m['files']['SloFO.uf2']!={'size':r.get('size'),'sha256':r.get('sha256')}:raise ValueError('SloFO installer/file claim mismatch')
 if (r.get('schema'),r.get('target'),r.get('hardware'),r.get('url'),r.get('method'),r.get('version'),r.get('build'))!=(1,'slofo-rp2350-matrix','waveshare-rp2350-matrix','installer/SloFO.uf2','uf2',m['version'],m['build']):raise ValueError('Wrong SloFO target')
 data=(directory/'SloFO.uf2').read_bytes()
 if len(data)!=r['size'] or hashlib.sha256(data).hexdigest()!=r['sha256']:raise ValueError('SloFO catalog hash mismatch')
 import struct
 if not data or len(data)%512 or len(data)>32*1024*1024:raise ValueError('Invalid SloFO UF2 size')
 n=len(data)//512;seen=set()
 for i in range(n):
  b=data[i*512:(i+1)*512];a=struct.unpack_from('<I',b,12)[0]
  if struct.unpack_from('<8I',b)!=(0x0a324655,0x9e5d5157,0x2000,a,256,i,n,0xe48bff59) or struct.unpack_from('<I',b,508)[0]!=0x0ab16f30 or a%256 or not 0x10000000<=a<=0x10ff0000-256 or a in seen:raise ValueError('Wrong SloFO UF2 target/layout')
  seen.add(a)
 if 0x10000000 not in seen:raise ValueError('SloFO bootstrap image required')
 validate_midi(directory,r,'slofo',data)
 return r,data

def assemble(source, releases, destination):
 lite=read_release(releases/'lite','lite');virtual=read_release(releases/'virtual','virtual')
 sr,sd=validate_slofo(releases/'slofo')
 # Validate the declared hardware and image layout, independently of catalog text.
 lr=lite['installer'];vr=virtual['installer'];bridge=lite['companions']['bridge']
 if lr['target']!='bearamin-lite-midi-prototype' or lr['hardware']!=['bearcv-dual-mcp4728-v1'] or lr['url']!='installer/Bearamin-Lite-MIDI.bin':raise ValueError('Wrong Lite target')
 if (vr['target'],vr['hardware'],vr['url'],vr['method'])!=('bearamin-virtual-rp2040','waveshare-rp2040-zero','installer/Bearamin-Virtual.uf2','uf2'):raise ValueError('Wrong Virtual target')
 if (bridge['target'],bridge['hardware'],bridge['url'])!=('tdongle-wireless-midi','lilygo-tdongle-s3','installer/T-Dongle-MIDI.bin'):raise ValueError('Wrong companion target')
 import struct
 full=(releases/'lite/Bearamin-Lite-MIDI.bin').read_bytes();app=(releases/'lite/Bearamin-Lite-MIDI-app.bin').read_bytes()
 if len(full)!=4194304 or full[0]!=0xe9 or struct.unpack_from('<H',full,12)[0]!=9 or full[0x10000:0x10000+len(app)]!=app or hashlib.sha256(app[:-32]).digest()!=app[-32:] or lr['imageSha256']!=app[-32:].hex():raise ValueError('Invalid Lite image')
 lm=validate_midi(releases/'lite',lr,'lite',full)
 sm=validate_midi(releases/'slofo',sr,'slofo',sd)
 # Reuse the firmware-specific UF2 / MIDI ABI / bridge partition validation.
 from family_artifacts import validate
 with tempfile.TemporaryDirectory() as tmp:
  p=Path(tmp)
  for r,d in [(vr,releases/'virtual'),(bridge,releases/'lite')]:
   name=Path(r['url']).name;shutil.copyfile(d/name,p/name)
  for name,d in [('Bearamin-Virtual-MIDI.bin',releases/'virtual'),('TDongleBridge.bin',releases/'lite'),('partition-table.bin',releases/'lite')]:shutil.copyfile(d/name,p/name)
  (p/'family.json').write_text(json.dumps({'schema':1,'products':{'virtual':vr,'bridge':bridge}}));validate(p)
 destination.mkdir(parents=True,exist_ok=True)
 for name in STATIC:
  (destination/name).parent.mkdir(parents=True,exist_ok=True)
  shutil.copyfile(source/name,destination/name)
 # Root is the friendly installer; guide.html retains the musical settings page.
 (destination/'guide.html').write_text((source/'index.html').read_text())
 for name in ('index.html','install.html'):(destination/name).write_text((source/'install.html').read_text().replace('href="index.html','href="guide.html'))
 (destination/'install.js').write_text((source/'install.js').read_text().replace('index.html?','guide.html?'))
 (destination/'installer').mkdir(exist_ok=True);(destination/'firmware').mkdir(exist_ok=True)
 for r,d in [(lr,releases/'lite'),(vr,releases/'virtual'),(vr['midi'],releases/'virtual'),(bridge,releases/'lite')]:
  name=Path(r['url']).name;data=(d/name).read_bytes()
  if len(data)!=r['size'] or hashlib.sha256(data).hexdigest()!=r['sha256']:raise ValueError('Catalog does not match payload')
  (destination/r['url']).write_bytes(data)
 (destination/sr['url']).write_bytes(sd)
 for item in (lm,sm):
  if item:
   meta,payload=item;(destination/meta['url']).write_bytes(payload)
 (destination/'installer/release.json').write_text(json.dumps(lr,indent=2)+'\n')
 (destination/'installer/family.json').write_text(json.dumps({'schema':1,'products':{'virtual':vr,'bridge':bridge,'slofo':sr}},indent=2)+'\n')
 (destination/'firmware/latest.json').write_text('{"schema":1,"products":{}}\n')
 for name in ('index.html','install.html','guide.html','usb-help.html','bootsel.html'):
  p=destination/name;s=p.read_text()
  for asset in (*STATIC,'install.js'):
   if (destination/asset).is_file():s=s.replace('"'+asset+'"','"'+asset+'?v='+hashlib.sha256((destination/asset).read_bytes()).hexdigest()[:16]+'"')
  p.write_text(s)
 (destination/'.nojekyll').touch()
 print('Verified latest installer: Lite '+lr['version']+', Virtual '+vr['version'])

def require_newer_lite(previous, candidate):
 def version(item):
  return tuple(map(int, item['version'].split('.')))
 if version(candidate) <= version(previous) or candidate['build'] <= previous['build']:
  raise ValueError('Lite version and build ID must both increase')

def download_latest(repo, destination):
 all_releases=json.loads(subprocess.check_output(['gh','api','--paginate','--slurp',f'repos/{repo}/releases'],text=True))
 items=[r for page in all_releases for r in page if not r['draft']]
 slofo_pages=json.loads(subprocess.check_output(['gh','api','--paginate','--slurp','repos/actuallysparky/SloLFO/releases'],text=True))
 slofo_items=[r for page in slofo_pages for r in page if not r['draft'] and not r['prerelease']]
 for product,prefix in {**PRODUCTS,'slofo':'slofo-'}.items():
  source_repo='actuallysparky/SloLFO' if product=='slofo' else repo
  source_items=slofo_items if product=='slofo' else items
  if product=='full':continue # Full keeps its own sidecar UI.
  candidates=[]
  for r in source_items:
   if not r['tag_name'].startswith(prefix):continue
   with tempfile.TemporaryDirectory() as tmp:
    subprocess.run(['gh','release','download',r['tag_name'],'--repo',source_repo,'--pattern','metadata.json','--dir',tmp],check=True,stdout=subprocess.DEVNULL)
    m=json.loads((Path(tmp)/'metadata.json').read_text());candidates.append((m['build'],m['version'],r,m))
  if not candidates:raise ValueError('No published '+product+' release')
  # Select the newest numeric version, breaking ties by build ID.
  candidates.sort(key=lambda x:(tuple(map(int,re.findall(r"\d+",x[1]))),x[0]));best=candidates[-1]
  for c in candidates:
   if c[0]==best[0] and c[3]['files']!=best[3]['files']:raise ValueError('Conflicting firmware under one build ID')
   if c[1]==best[1] and c[3]['files']!=best[3]['files']:raise ValueError('Conflicting firmware under one version')
  d=destination/product;d.mkdir(parents=True,exist_ok=True)
  subprocess.run(['gh','release','download',best[2]['tag_name'],'--repo',source_repo,'--dir',str(d)],check=True,stdout=subprocess.DEVNULL)
  read_release(d,product)

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--releases',type=Path);p.add_argument('--github');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 source=Path(__file__).resolve().parents[1]
 if a.github:
  with tempfile.TemporaryDirectory() as tmp:
   d=Path(tmp);download_latest(a.github,d);assemble(source,d,a.output)
 else:assemble(source,a.releases,a.output)
