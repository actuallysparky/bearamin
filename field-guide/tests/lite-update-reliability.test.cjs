'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),crypto=require('node:crypto'),fs=require('node:fs'),vm=require('node:vm');
const I=require('../install-protocol.js'),P=require('../protocol.js');
function harness({mode='drop-chunk',preview=true}={}){
  const elements=new Map();const element=id=>{if(!elements.has(id))elements.set(id,{textContent:'',style:{},hidden:false,disabled:false,close(){},classList:{add(){},remove(){},toggle(){}}});return elements.get(id);};
  const bytes=Uint8Array.from({length:700},(_,i)=>i%256), spec=I.midiModels.lite;
  const r={schema:1,target:spec.target,hardware:spec.hardware,url:spec.url,method:'sysex',abi:1,version:'0.2.1.4',build:2026123001,size:bytes.length,sha256:crypto.createHash('sha256').update(bytes).digest('hex'),imageSha256:'a'.repeat(64)};
  const target={protocol:1,model:'lite',hardware:spec.hardware,uid:'fixture-old-0-2-1-0',transport:'USB MIDI',version:'0.2.1.0',build:2026122001,capabilities:{update:'sysex',updateAbi:1,settings:false,field:preview}};
  const recorded=[],written=[],acks=[],snapshots=[];let clock=0,count=0,active=false,committed=false,ctx,previous=null,offset=0;
  const oldInput={id:'old-input',name:'Bearamin Lite',state:'connected',open:async()=>{}};
  const out={id:'old-output',name:'Bearamin Lite',state:'connected',send(wire){
    const q=P.decode(wire);recorded.push(q);assert.equal(q.uid,target.uid);
    function reply(data,op=q.op,error){acks.push({request:q.request,op,data});oldInput.onmidimessage({data:P.encode({op,request:q.request,uid:q.uid,data,...(error?{error}:{} )})});}
    if(q.op==='diagnostics.read'){
      assert.equal(active,false);assert.deepEqual(q.data,{});
      if(mode==='preflight-timeout')return;
      if(mode==='preflight-not-ready'){reply({dacReady:false,sensor:'Not receiving',outputFault:true});return;}
      if(mode==='preflight-missing'){reply({sensor:'Ready'});return;}
      if(mode==='preflight-ambiguous'){reply({dacReady:'true'});return;}
      if(mode==='preflight-wrong-uid'){oldInput.onmidimessage({data:P.encode({op:q.op,request:q.request,uid:'other-unit',data:{dacReady:true}})});return;}
      if(mode==='preflight-replacement'){reply({dacReady:true});vm.runInContext('device={...device,uid:"replacement"}',ctx);return;}
      reply({dacReady:true,sensor:'Ready',outputFault:false});return;
    }
    if(q.op==='update.begin'){active=true;assert.deepEqual(q.data.release,r);if(mode==='begin-timeout')return;reply({chunkSize:256,offset:0});return;}
    if(q.op==='update.chunk'){
      assert.equal(active,true);const data=q.data,previousMatch=previous&&previous.offset===data.offset&&previous.sequence===data.sequence&&JSON.stringify(previous.bytes)===JSON.stringify(data.bytes);
      if(!previousMatch){assert.equal(data.offset,offset);assert.equal(data.sequence,offset/256);written.push(...data.bytes);offset+=data.bytes.length;previous=data;}
      if(mode==='drop-chunk'&&data.sequence===1&&count++===0)return;
      if(mode==='all-chunk-lost'&&data.sequence===1)return;
      if(mode==='op-reject'&&data.sequence===1){reply({},'error','Invalid update chunk; restart the update.');return;}
      if(mode==='wrong-ack'&&data.sequence===1){reply({offset:offset+256,sequence:data.sequence});return;}
      if(mode==='wrong-module'&&data.sequence===1){vm.runInContext('device={...device,uid:"different-module"}',ctx);return;}
      reply({offset,sequence:data.sequence});return;
    }
    if(q.op==='update.finish'){
      assert.equal(written.length,r.size);assert.deepEqual(written,Array.from(bytes));assert.equal(q.data.sha256,r.sha256);
      if(mode==='malformed-finish'){reply({});return;}
      if(mode==='finish-error'){reply({},'error','Firmware verification failed.');return;}
      if(mode==='finish-lost-no-boot')return;
      committed=true;
      if(mode==='finish-lost')return;
      reply({ok:true});return;
    }
    if(q.op==='update.abort'){assert.equal(committed,false);if(mode==='abort-unconfirmed')return;active=false;reply({ok:true});return;}
    if(q.op==='field.subscribe'){assert.equal(active,false);reply({hz:15});return;}
    assert.fail(q.op);
  }};
  if(mode==='abort-unconfirmed'){
    // Drop acknowledgement at a precommit stage then also lose abort ACK.
    const send=out.send;out.send=function(wire){const q=P.decode(wire);if(q.op==='update.chunk'){recorded.push(q);return;}send.call(out,wire);};
  }
  const fakeDate=class extends Date{static now(){return clock;}};
  ctx=vm.createContext({document:{getElementById:element,querySelector:()=>({hidden:false})},BearaminInstall:I,BearaminProtocol:P,URL,location:{href:'https://fixture.invalid/guide.html',origin:'https://fixture.invalid',search:''},crypto:crypto.webcrypto,Uint8Array,Blob,Date:fakeDate,setTimeout(fn,ms){return setTimeout(()=>{clock+=ms;fn();},0);},clearTimeout,fetch:async()=>({ok:true,arrayBuffer:async()=>bytes.buffer}),fixture:target,payloadRelease:r,oldInput,oldOutput:out,snapshots,verified:()=>committed});
  const source=fs.readFileSync(require.resolve('../app.js'),'utf8');vm.runInContext(source.slice(0,source.indexOf('let helpAnchor=')),ctx);
  vm.runInContext('device=fixture;release=()=>payloadRelease;input=oldInput;output=oldOutput;oldInput.onmidimessage=event=>receive(event,oldInput);render=()=>{snapshots.push(updateOutcome?.message);};confirmUpdateMessage=()=>snapshots.push(updateOutcome.message);toast=()=>{};disconnect=async()=>{device=null;};confirmMidiUpdate=async(t,r)=>{if(!verified())throw Error("The expected build did not return.");return {device:{...t,version:r.version,build:r.build},input:oldInput,output:oldOutput};};attach=async found=>{device=found.device;};',ctx);
  return {run:()=>vm.runInContext('install()',ctx),state:()=>vm.runInContext('updateOutcome',ctx),recorded,written,snapshots,bytes,r};
}
test('old Lite ABI1: an exact duplicate chunk is re-acknowledged after a lost response, without rewriting bytes',async()=>{
  const h=harness();await h.run();assert.equal(h.state().phase,'verified');const retry=h.recorded.filter(q=>q.op==='update.chunk'&&q.data.sequence===1);assert.equal(retry.length,2);assert.notEqual(retry[0].request,retry[1].request);assert.deepEqual(retry[0].data,retry[1].data);assert.deepEqual(h.written,Array.from(h.bytes));assert.ok(h.snapshots.some(x=>/retrying the same bytes/.test(x)));assert.equal(h.recorded.filter(q=>q.op==='update.finish').length,1);
});
for(const mode of ['wrong-ack','op-reject','all-chunk-lost'])test('old Lite '+mode+' aborts before finish and restores preview only after confirmed abort',async()=>{
  const h=harness({mode});await h.run();assert.equal(h.state().phase,'failed');assert.equal(h.state().bytesAcked,256);assert.match(h.state().message,/Transfer at 256 of 700 bytes confirmed/i);assert.ok(!h.recorded.some(q=>q.op==='update.finish'));assert.deepEqual(h.recorded.slice(-2).map(q=>q.op),['update.abort','field.subscribe']);
  assert.equal(h.recorded.filter(q=>q.op==='update.chunk'&&q.data.sequence===1).length,mode==='all-chunk-lost'?3:1);
});
test('old Lite wrong-module: no retry, finish, abort or preview reaches another UID',async()=>{const h=harness({mode:'wrong-module'});await h.run();assert.equal(h.state().phase,'failed');assert.equal(h.recorded.at(-1).op,'update.chunk');assert.match(h.state().message,/cancellation was not confirmed/);});
test('old Lite begin timeout: reports phase, never repeats begin, restores preview only after abort ACK',async()=>{const h=harness({mode:'begin-timeout'});await h.run();assert.match(h.state().message,/Preparing the update/);assert.deepEqual(h.recorded.map(q=>q.op),['diagnostics.read','update.begin','update.abort','field.subscribe']);});
test('old Lite missing abort ACK: no preview restart or unproven cancellation',async()=>{const h=harness({mode:'abort-unconfirmed'});await h.run();assert.match(h.state().message,/cancellation was not confirmed/);assert.equal(h.recorded.at(-1).op,'update.abort');assert.ok(!h.recorded.some(q=>q.op==='field.subscribe'));});
test('old Lite lost finish acknowledgement: independently verify returned build, never re-send finish or abort',async()=>{const h=harness({mode:'finish-lost'});await h.run();assert.equal(h.state().phase,'verified');assert.equal(h.recorded.at(-1).op,'update.finish');assert.ok(!h.recorded.some(q=>q.op==='update.abort'));});
for(const mode of ['finish-lost-no-boot','malformed-finish','finish-error'])test('old Lite uncertain finish '+mode+' requires explicit reconnect and no abort or replay',async()=>{const h=harness({mode});await h.run();assert.equal(h.state().phase,'failed');assert.match(h.state().message,/commit could be complete/);assert.equal(h.recorded.at(-1).op,'update.finish');assert.equal(h.recorded.filter(q=>q.op==='update.finish').length,1);assert.ok(!h.recorded.some(q=>q.op==='update.abort'));});

for(const mode of ['preflight-not-ready','preflight-missing','preflight-ambiguous','preflight-timeout','preflight-wrong-uid','preflight-replacement'])test('Lite DAC guard: '+mode+' prevents every firmware mutation',async()=>{
  const h=harness({mode});await h.run();assert.equal(h.state().phase,'failed');assert.equal(h.state().stage,'preflight');assert.deepEqual(h.recorded.map(q=>q.op),['diagnostics.read']);assert.equal(h.written.length,0);assert.match(h.state().message,/assembled Bearamin Lite|assembled carrier/);assert.match(h.state().message,/USB recovery/);
});
test('Lite DAC guard: a fresh, exact UID-bound dacReady:true response permits the normal validated begin and transfer',async()=>{
  const h=harness({mode:'assembled'});await h.run();assert.equal(h.state().phase,'verified');assert.deepEqual(h.recorded.slice(0,2).map(q=>q.op),['diagnostics.read','update.begin']);assert.deepEqual(h.written,Array.from(h.bytes));
});
