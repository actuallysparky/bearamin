'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),crypto=require('node:crypto'),fs=require('node:fs'),vm=require('node:vm');
const I=require('../install-protocol.js'),P=require('../protocol.js');
function harness(model,replaceAfterBegin=false,chunkSize=256){
 const elements=new Map();const element=id=>{if(!elements.has(id))elements.set(id,{textContent:'',disabled:false,hidden:false,close(){},classList:{add(){},remove(){},toggle(){}}});return elements.get(id);};
 const bytes=new Uint8Array(700).map((_,i)=>i%256),spec=I.midiModels[model],release={schema:1,target:spec.target,hardware:spec.hardware,url:spec.url,method:'sysex',abi:1,version:model==='slofo'?'2026.12.20.1':'0.2.1.0',build:2026122001,size:bytes.length,sha256:crypto.createHash('sha256').update(bytes).digest('hex'),...(spec.address!==undefined?{address:spec.address}:{}),...(model==='lite'?{imageSha256:'b'.repeat(64)}:{})};
 const target={protocol:1,model,hardware:spec.hardware,uid:'MOCK-ONLY',version:'0.0.0.1',build:0,capabilities:{update:'sysex',updateAbi:1,settings:false}},sent=[];
 const mockInput={id:'MOCK-INPUT'};let ctx;const wire=data=>{const q=P.decode(data);assert.ok(q,'real outgoing SysEx decodes');sent.push(q);ctx.reply={data:P.encode({op:q.op,uid:q.uid,request:q.request,data:q.op==='update.begin'?{chunkSize}:{}})};vm.runInContext('receive(reply,mockInput)',ctx);if(replaceAfterBegin&&q.op==='update.begin')vm.runInContext('device={...device,uid:"REPLACEMENT"}',ctx);};
 ctx=vm.createContext({document:{getElementById:element},BearaminProtocol:P,BearaminInstall:I,URL,location:{href:'https://example.invalid/field-guide/guide.html',origin:'https://example.invalid'},crypto:crypto.webcrypto,Uint8Array,Blob,setTimeout(){},clearTimeout(){},fetch:async()=>({ok:true,arrayBuffer:async()=>bytes.buffer}),fixture:target,payloadRelease:release,record:sent,replaceAfterBegin,mockInput,wire});
 const source=fs.readFileSync(require.resolve('../app.js'),'utf8');vm.runInContext(source.slice(0,source.indexOf('let helpAnchor=')),ctx);
 vm.runInContext(`device=fixture;release=()=>payloadRelease;render=()=>{};toast=()=>{};disconnect=async()=>{device=null;};input=mockInput;output={send:wire};`,ctx);
 return {run:()=>vm.runInContext('install()',ctx),sent,bytes,release};
}
for(const model of ['lite','slofo'])test(model+' browser transfer sends bound begin/chunks/finish without musical MIDI',async()=>{const h=harness(model);await h.run();assert.deepEqual(h.sent.map(x=>x.op),['update.begin','update.chunk','update.chunk','update.chunk','update.finish']);assert.deepEqual(h.sent[0].data.release,h.release);assert.deepEqual(h.sent.slice(1,4).map(x=>x.data.offset),[0,256,512]);assert.deepEqual(h.sent.slice(1,4).map(x=>x.data.sequence),[0,1,2]);assert.deepEqual(h.sent.slice(1,4).flatMap(x=>Array.from(x.data.bytes)),Array.from(h.bytes));assert.ok(h.sent.every(x=>x.uid==='MOCK-ONLY'));assert.equal(h.sent[4].data.sha256,h.release.sha256);});
test('replacement after begin never receives chunks, finish or abort',async()=>{const h=harness('slofo',true);await h.run();assert.deepEqual(h.sent.map(x=>x.op),['update.begin']);});

test('wrong begin chunk size aborts without transferring firmware',async()=>{const h=harness('lite',false,128);await h.run();assert.deepEqual(h.sent.map(x=>x.op),['update.begin','update.abort']);});
