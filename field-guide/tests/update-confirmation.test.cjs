'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),crypto=require('node:crypto'),fs=require('node:fs'),vm=require('node:vm');
const I=require('../install-protocol.js'),P=require('../protocol.js');
function harness({model='slofo',mode='success',returnAt=1500,malformedFinish=false,lostFinish=false,reinstall=false,reboot=true,transientDisconnect=false}={}){
  let clock=0,committed=false,permissions=0,identityRequests=0;
  const messages=[],snapshots=[],sent=[],elements=new Map();
  const element=id=>{if(!elements.has(id))elements.set(id,{textContent:'',style:{},hidden:false,disabled:false,setAttribute(){},close(){},classList:{add(){},remove(){},toggle(){}}});return elements.get(id);};
  const bytes=new Uint8Array(model==='slofo'?4096:700),spec=I.midiModels[model];
  const release={schema:1,target:spec.target,hardware:spec.hardware,url:spec.url,method:'sysex',abi:1,version:model==='slofo'?'2026.12.28.2':model==='lite'?'0.2.1.4':'0.2.1.0',build:2026122802,size:bytes.length,sha256:crypto.createHash('sha256').update(bytes).digest('hex'),...(spec.address!==undefined?{address:spec.address}:{}),...(model==='lite'?{imageSha256:'b'.repeat(64)}:{})};
  const target={protocol:1,uid:model==='virtual'?'0011223344556677':'mock-physical-unit',model,hardware:spec.hardware,version:model==='lite'?'0.2.1.0':'0.0.0.1',build:model==='lite'?2026122001:0,transport:'USB MIDI',capabilities:{update:'sysex',updateAbi:1,settings:false,field:false,diagnostics:false,display:false}};
  if(reinstall){target.version=release.version;target.build=model==='virtual'?0:release.build;}
  const returned={...target,version:release.version,build:model==='virtual'?0:release.build,...(model==='lite'?{digest:release.imageSha256}:{})};
  if(mode==='wrong-unit')returned.uid='different-unit';
  if(mode==='wrong-model'){returned.model='lite';returned.hardware=I.midiModels.lite.hardware;}
  if(mode==='wrong-version')returned.version='0.0.0.1';
  if(mode==='wrong-build')returned.build++;
  if(mode==='wrong-digest')returned.digest='c'.repeat(64);
  const oldInput={id:'old-input',name:'SloFo MIDI',state:'connected',open:async()=>{}},newInput={id:'new-input',name:'SloFo MIDI',state:'connected',open:async()=>{}};
  const newOutput={id:'new-output',name:'SloFo MIDI',state:'connected',open:async()=>{},send(wire){const q=P.decode(wire);assert.equal(q.op,'identity');identityRequests++;newInput.onmidimessage?.({data:P.encode({op:'identity',request:q.request,data:returned})});}};
  const available=()=>committed&&mode!=='absent'&&clock>=returnAt;
  const access={inputs:{values:()=>available()?[newInput].values():[].values()},outputs:{values:()=>available()?[newOutput].values():[].values()}};
  const FakeDate=class extends Date{static now(){return clock;}};
  let context;
  const output={id:'old-output',name:'SloFo MIDI',state:'connected',send(wire){const q=P.decode(wire);if(q.op==='identity'){oldInput.onmidimessage({data:P.encode({op:'identity',request:q.request,data:target})});return;}sent.push(q.op);if(q.op==='update.finish')committed=true;const data=q.op==='diagnostics.read'?{dacReady:true}:q.op==='update.begin'?{chunkSize:256,offset:0}:q.op==='update.chunk'?{offset:q.data.offset+q.data.bytes.length,sequence:q.data.sequence}:q.op==='update.finish'?(malformedFinish?{}:{ok:true}):{};if(!(lostFinish&&q.op==='update.finish'))oldInput.onmidimessage?.({data:P.encode({op:q.op,request:q.request,uid:q.uid,data})});if(q.op==='update.finish'&&reboot){oldInput.state='disconnected';output.state='disconnected';access.onstatechange?.({port:oldInput});if(transientDisconnect){oldInput.state='connected';output.state='connected';}}}};
  context=vm.createContext({document:{getElementById:element,querySelector:()=>({hidden:false})},navigator:{requestMIDIAccess:async()=>{permissions++;return access;}},window:{isSecureContext:true},BearaminInstall:I,BearaminProtocol:P,crypto:crypto.webcrypto,URL,Uint8Array,Blob,location:{href:'https://example.invalid/guide.html',origin:'https://example.invalid',search:''},Date:FakeDate,setTimeout(fn,ms){return setTimeout(()=>{clock+=ms;fn();},0);},clearTimeout,fetch:async()=>({ok:true,arrayBuffer:async()=>bytes.buffer}),fixture:target,payloadRelease:release,oldInput,oldOutput:output,midiAccess:access,messages,snapshots});
  const source=fs.readFileSync(require.resolve('../app.js'),'utf8');vm.runInContext(source.slice(0,source.indexOf('let helpAnchor=')),context);
  vm.runInContext(`device=fixture;input=oldInput;output=oldOutput;access=midiAccess;release=()=>payloadRelease;paint=()=>{};render=()=>{sync();snapshots.push({phase:updateOutcome?.phase,message:document.getElementById('save-state').textContent,device:device?.uid});};toast=text=>messages.push(text);oldInput.onmidimessage=event=>receive(event,oldInput);`,context);
  return {run:()=>vm.runInContext('install()',context),outcome:()=>vm.runInContext('updateOutcome',context),card:()=>vm.runInContext('updateStatusCard()',context),device:()=>vm.runInContext('device',context),busy:()=>vm.runInContext('busy',context),permissions:()=>permissions,clock:()=>clock,identityRequests:()=>identityRequests,sent,messages,snapshots,target,release,returned,context};
}
for(const model of ['slofo','lite','virtual'])test(model+' reports verified only after same physical identity returns with expected firmware',async()=>{
  const h=harness({model});await h.run();assert.equal(h.outcome().phase,'verified');assert.equal(h.device().uid,h.target.uid);assert.equal(h.device().version,h.release.version);assert.equal(h.device().build,model==='virtual'?0:h.release.build);assert.ok(h.identityRequests()>0);assert.equal(h.permissions(),0);assert.equal(h.busy(),false);
  assert.ok(h.snapshots.some(s=>s.phase==='restarting'&&!s.device&&/Firmware sent/.test(s.message)));assert.ok(h.messages.at(-1).startsWith('Update verified.'));assert.match(h.card(),/Update verified/);
});
test('SloFO check guidance appears only after a verified version change on the same module',async()=>{
  const h=harness();
  assert.doesNotMatch(h.card(),/green check/);
  await h.run();
  assert.match(h.card(),/green check for about three seconds/);
  h.device().uid='other';
  assert.doesNotMatch(h.card(),/green check/);
  for(const options of [{reinstall:true,transientDisconnect:true},{mode:'wrong-build'},{model:'virtual'},{model:'lite'}]){
    const other=harness(options);
    await other.run();
    assert.doesNotMatch(other.card(),/green check/);
  }
});

test('late USB re-enumeration is retried throughout the confirmation window',async()=>{const h=harness({returnAt:32000});await h.run();assert.equal(h.outcome().phase,'verified');assert.ok(h.clock()>=32000);});
for(const mode of ['absent','wrong-unit','wrong-model','wrong-version','wrong-build'])test(mode+' never produces success after staging commit',async()=>{
  const h=harness({mode});await h.run();assert.equal(h.outcome().phase,'failed');assert.equal(h.device(),null);assert.ok(!h.messages.some(m=>m.startsWith('Update verified.')));assert.ok(!h.sent.includes('update.abort'),'never abort an acknowledged committed update');assert.match(h.card(),/Update not confirmed/);assert.match(h.card(),/bootsel.html#slofo/);assert.equal(h.busy(),false);assert.equal(h.snapshots.at(-1).message,h.outcome().message);
});
for(const reboot of [false,true])test('malformed finish acknowledgement cannot verify success, transport reboot='+reboot,async()=>{const h=harness({malformedFinish:true,reboot});await h.run();assert.equal(h.outcome().phase,'failed');assert.equal(h.identityRequests(),0);assert.match(h.outcome().message,/staging commit/);assert.equal(h.sent.at(-1),'update.finish');});
test('a later manual connection can confirm the previously unconfirmed expected firmware',async()=>{const h=harness({mode:'absent'});await h.run();h.context.confirmed={...h.target,version:h.release.version,build:h.release.build};await vm.runInContext('attach({device:confirmed,input:{},output:{}},{afterUpdate:true})',h.context);assert.equal(h.outcome().phase,'verified');});
test('same version but wrong build is rejected for SloFo and Lite; Virtual retains explicit build0 contract',()=>{
  for(const model of ['slofo','lite','virtual']){const h=harness({model});assert.equal(I.verifyUpdatedIdentity(h.returned,h.target,h.release),true);assert.throws(()=>I.verifyUpdatedIdentity({...h.returned,build:h.returned.build+1},h.target,h.release),/build/);}
});

test('same-version reinstall cannot verify an unchanged endpoint that never rebooted',async()=>{const h=harness({reinstall:true,reboot:false});await h.run();assert.equal(h.outcome().phase,'failed');assert.equal(h.outcome().disconnected,false);assert.match(h.outcome().message,/did not disconnect/);assert.ok(!h.messages.some(m=>m.startsWith('Update verified.')));});
test('same-version reinstall verifies after an observed disconnect and matching return',async()=>{const h=harness({reinstall:true,transientDisconnect:true});await h.run();assert.equal(h.outcome().phase,'verified');assert.equal(h.outcome().disconnected,true);});

test('manual reconnect cannot bypass missing reboot evidence after an identical reinstall',async()=>{const h=harness({reinstall:true,reboot:false});await h.run();h.context.confirmed=h.returned;await vm.runInContext('attach({device:confirmed,input:{},output:{}},{afterUpdate:true})',h.context);assert.equal(h.outcome().phase,'failed');assert.equal(h.outcome().disconnected,false);});
test('manual power-cycle after an unconfirmed identical reinstall may supply the missing transport evidence',async()=>{const h=harness({reinstall:true,reboot:false});await h.run();h.context.confirmed=h.returned;await vm.runInContext("oldInput.state='disconnected';midiAccess.onstatechange({port:oldInput});attach({device:confirmed,input:{},output:{}},{afterUpdate:true})",h.context);assert.equal(h.outcome().phase,'verified');assert.equal(h.outcome().disconnected,true);});

test('Lite returning the wrong application digest never verifies',async()=>{const h=harness({model:'lite',mode:'wrong-digest'});await h.run();assert.equal(h.outcome().phase,'failed');assert.match(h.outcome().message,/digest/);});

test('Virtual lost finish ACK followed by expected new version verifies, with no abort',async()=>{const h=harness({model:'virtual',lostFinish:true});await h.run();assert.equal(h.outcome().phase,'verified');assert(!h.sent.includes('update.abort'));});
test('Virtual lost same-version finish ACK reports healthy restart without claiming a verified reinstall',async()=>{const h=harness({model:'virtual',lostFinish:true,reinstall:true});await h.run();assert.equal(h.outcome().phase,'restarted');assert(!h.sent.includes('update.abort'));});
test('Virtual lost finish ACK without correct returned identity must not verify or abort',async()=>{const h=harness({model:'virtual',lostFinish:true,mode:'wrong-version'});await h.run();assert.equal(h.outcome().phase,'failed');assert(!h.sent.includes('update.abort'));});
