'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict'),fs=require('fs'),vm=require('vm'),crypto=require('crypto'),path=require('path');
const P=require('../protocol.js'),I=require('../install-protocol.js');
const source=fs.readFileSync(path.join(__dirname,'../app.js'),'utf8');
const old={protocol:1,model:'slofo',uid:'slofo-exact',hardware:'waveshare-rp2350-matrix',version:'2026.12.29.1',build:2026122901,transport:'USB MIDI',capabilities:{update:'sysex',updateAbi:1,updateChunkSize:256}};
const base={schema:1,target:'slofo-rp2350-matrix',hardware:old.hardware,method:'sysex',url:'installer/SloFO-MIDI.bin',address:0x10010000,size:4096,abi:1,version:'2026.12.30.1',build:2026123001};
const bytes=new Uint8Array(base.size);const release={...base,sha256:crypto.createHash('sha256').update(bytes).digest('hex')};
function context({same=false,badOffset=false,finishError='MIDI_DISCONNECTED',returned,disconnectSeen=true}={}){
 const target=same?{...old,version:release.version,build:release.build}:old;
 const actual=returned||{...target,version:release.version,build:release.build};
 const calls=[];const elem={close(){},classList:{add(){},remove(){},toggle(){}},textContent:''};
 const ctx=vm.createContext({document:{getElementById:()=>elem,querySelectorAll:()=>[]},BearaminProtocol:P,BearaminInstall:I,crypto:crypto.webcrypto,URL,Uint8Array,location:{href:'http://localhost/guide.html',origin:'http://localhost'},fetch:async()=>({ok:true,arrayBuffer:async()=>bytes.buffer}),setTimeout,clearTimeout,target,releaseInfo:release,actual,calls,badOffset,finishError,disconnectSeen});
 vm.runInContext(source.slice(0,source.indexOf('let helpAnchor=')),ctx);
 vm.runInContext(`
  device=target;input={state:'connected'};output={state:'connected'};
  render=()=>{};paint=()=>{};toast=()=>{};watchMidiState=()=>{};confirmUpdateMessage=()=>{};
  release=()=>releaseInfo;
  request=async(op,data)=>{calls.push(op);
   if(op==='update.begin')return {offset:0,chunkSize:256};
   if(op==='update.chunk')return {offset:badOffset?0:data.offset+data.bytes.length};
   if(op==='update.finish'){
    if(finishError){updateOutcome.disconnected=disconnectSeen;const e=Error('Device disconnected.');e.code=finishError;throw e;}
    updateOutcome.disconnected=disconnectSeen;return {ok:true};
   }
   return {ok:true};
  };
  disconnect=async()=>{generation++;device=null;input=null;output=null;};
  confirmMidiUpdate=async(t,r,{requireObservedRestart=false}={})=>{
    if((requireObservedRestart||identicalReinstall(t,r))&&!updateOutcome.disconnected)throw Error('No restart observed');
    BearaminInstall.verifyUpdatedIdentity(actual,t,r);return {device:actual,input:{},output:{}};
  };
  attach=async(found)=>{device=found.device;};
 `,ctx);
 return {run:async()=>{await vm.runInContext('install()',ctx);return JSON.parse(vm.runInContext('JSON.stringify(updateOutcome)',ctx));},calls};
}
test('old SloFO final disconnect after all bytes: confirm exact new version',async()=>{let h=context();let s=await h.run();assert.equal(s.phase,'verified');assert.equal(s.bytesAcked,4096);assert.equal(h.calls.filter(x=>x==='update.finish').length,1);assert(!h.calls.includes('update.abort'));});
test('same-version lost ACK shows healthy restart, never fabricated verified commit',async()=>{let h=context({same:true});let s=await h.run();assert.equal(s.phase,'restarted');assert.match(s.message,/final reinstall confirmation was not returned/);assert(!h.calls.includes('update.abort'));});
test('same-version acknowledged commit and restart verifies normally',async()=>{let h=context({same:true,finishError:null});let s=await h.run();assert.equal(s.phase,'verified');});
test('actual old firmware after lost finish remains unverified',async()=>{let h=context({returned:old});let s=await h.run();assert.equal(s.phase,'failed');assert(!h.calls.includes('update.abort'));});
test('wrong UID on reconnect never verifies',async()=>{let h=context({returned:{...old,uid:'another',version:release.version,build:release.build}});assert.equal((await h.run()).phase,'failed');});
test('timeout without observed reboot never verifies',async()=>{let h=context({disconnectSeen:false,finishError:'MIDI_REPLY_TIMEOUT'});assert.equal((await h.run()).phase,'failed');});
test('wrong chunk acknowledgment aborts before finish',async()=>{let h=context({badOffset:true});let s=await h.run();assert.equal(s.phase,'failed');assert(h.calls.includes('update.abort'));assert(!h.calls.includes('update.finish'));});
test('device error not treated as lost ACK or retried',async()=>{let h=context({finishError:'REJECTED'});let s=await h.run();assert.equal(s.phase,'failed');assert(!h.calls.includes('update.abort'));});
test('multi-device handoff binds exact physical UID; model-only route filters without reprompting',()=>{
 const all=[{device:old},{device:{...old,uid:'second-slofo'}},{device:{...old,model:'lite',hardware:'bearcv-dual-mcp4728-v1',uid:'lite-1'}}];
 const ctx=vm.createContext({BearaminProtocol:P,BearaminInstall:I,document:{getElementById(){}},URLSearchParams,all});
 vm.runInContext(source.slice(0,source.indexOf('let helpAnchor=')),ctx);
 const select=q=>JSON.parse(vm.runInContext('JSON.stringify(matchingDevices(all,new URLSearchParams('+JSON.stringify(q)+')).map(x=>x.device.uid))',ctx));
 assert.deepEqual(select('model=slofo&uid=slofo-exact'),['slofo-exact']);
 assert.deepEqual(select('model=lite'),['lite-1']);
 assert.deepEqual(select('model=slofo'),['slofo-exact','second-slofo']);
 assert.deepEqual(select(''),['slofo-exact','second-slofo','lite-1']);
 assert.throws(()=>select('model=slofo&uid=lite-1'),/selected module/);
 assert.throws(()=>select('model=slofo&uid=missing'),/selected module/);
 assert.throws(()=>select('uid=slofo-exact'),/identified/);
});
test('installer links carry the selected UID including special URL characters',()=>{
 const script=fs.readFileSync(path.join(__dirname,'../install.js'),'utf8'), start=script.indexOf('function guideLink('),end=script.indexOf('async function prepareInstall',start);
 const ctx=vm.createContext({encodeURIComponent});vm.runInContext(script.slice(start,end),ctx);
 const url=new URL(vm.runInContext("guideLink('slofo',{uid:'a&b + c'},'&update=1')",ctx),'http://localhost/');
 assert.equal(url.searchParams.get('uid'),'a&b + c');assert.equal(url.searchParams.get('model'),'slofo');assert.equal(url.searchParams.get('update'),'1');
});
