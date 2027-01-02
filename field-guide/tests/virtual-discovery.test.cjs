'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const P = require('../protocol.js');
const I = require('../install-protocol.js');
const source = name => fs.readFileSync(require.resolve('../'+name+'.js'), 'utf8');

function controllers({generic=false, drop=1, version='0.3.0.9'}={}){
  const units = ['0011223344556677','0011223344558899'].map(uid=>({
    protocol:1, uid, model:'virtual', hardware:'waveshare-rp2040-zero', version, build:0,
    transport:'USB MIDI', capabilities:{settings:true, field:false, diagnostics:false, update:'sysex'}
  }));
  const settings = units.map(()=>({
    channel:1,rate:15,ccX:20,ccY:21,ccZ:22,ccPresence:23,note:60,velocity:100,
    near:60,far:600,hold:250,cells:4,spankSpeed:250,spankDepth:150,cooldown:300,
    brightness:50,smoothing:40,rotation:'0',curveX:'linear',curveY:'linear',curveZ:'linear',
    invertX:false,invertY:false,invertZ:false,mirror:false,presenceEnabled:true,spankEnabled:true,displayEnabled:true
  }));
  const inputs=new Map(), outputs=new Map(), sent=[[],[]], stale=[];
  units.forEach((unit,i)=>{
    const name=generic?'USB MIDI Device':'Bearamin MIDI';
    const input={name,id:'in-'+i,state:'connected',async open(){},async close(){}};
    const output={name,id:'out-'+i,state:'connected',async open(){},async close(){},send(wire){
      const cmd=P.decode(wire);
      if(!cmd){
        if(!generic)input.onmidimessage({data:Uint8Array.of(0xf0,0x7e,0x7f,6,2,0x7d,0x41,0x42,2,0,0,3,0,9,0xf7)});
        return;
      }
      sent[i].push(cmd);
      const emit=payload=>input.onmidimessage?.({data:P.encode({op:cmd.op,request:cmd.request,uid:unit.uid,data:payload})});
      if(cmd.op==='identity'){
        if(i===1&&drop>0){drop--;stale.push(()=>emit(units[0]));return;}
        if(i===1&&stale.length)stale.shift()();
        emit(unit);
      }else if(cmd.op==='settings.read')emit({settings:settings[i],revision:0});
      else if(cmd.op==='settings.write'){settings[i]=cmd.data.settings;emit({revision:1});}
    }};
    inputs.set(input.id,input);outputs.set(output.id,output);
  });
  const spec=I.models.virtual;
  const release={schema:1,target:spec.target,hardware:spec.hardware,url:spec.url,method:'uf2',
    size:512,build:1,version:'0.3.0.9',sha256:'a'.repeat(64)};
  release.midi={...release,method:'sysex',abi:1,address:0x10004000,url:I.midiModels.virtual.url};
  const nodes=new Map();
  const element=id=>{
    if(!nodes.has(id))nodes.set(id,{hidden:true,disabled:false,style:{},classList:{add(){},remove(){},toggle(){}},
      addEventListener(){},setAttribute(){},close(){},showModal(){},replaceChildren(...items){this.children=items;},
      append(item){this.children.push(item);}});
    return nodes.get(id);
  };
  const location={search:'',href:'https://example.invalid/guide.html',origin:'https://example.invalid'};
  const environment={crypto:require('node:crypto').webcrypto,URL,URLSearchParams,location,window:{isSecureContext:true,addEventListener(){},scrollTo(){}},
    navigator:{requestMIDIAccess:async()=>({inputs,outputs})},document:{getElementById:element,createElement:()=>({}),querySelector:()=>element('rail')},
    BearaminInstall:I,BearaminProtocol:P,clearTimeout,setTimeout:(fn,ms)=>setTimeout(fn,ms>1000?5:ms),
    fetch:async()=>({ok:true,json:async()=>({schema:1,products:{virtual:release}})})};
  let ctx=vm.createContext({...environment});
  const run=code=>vm.runInContext(code,ctx);
  run(source('install'));
  async function guide(href){
    location.search=new URL(href,location.href).search;
    ctx=vm.createContext({...environment});
    const app=source('app');
    run(app.slice(0,app.indexOf('let helpAnchor='))+';render=()=>{};function paint(){};');
    await run('connect()');
  }
  return {run,guide,units,element,sent,location,settings,release};
}

test('two identical Virtual controllers, dropped first JSON reply and delayed stale reply',async()=>{
  const h=controllers();
  await h.run('identify()');
  const choices=h.element('device-choices').children;
  assert.equal(choices.length,2);
  assert.match(choices[0].textContent,/Bearamin MIDI.*556677/);
  assert.match(choices[1].textContent,/Bearamin MIDI.*558899/);
  const attempts=h.sent[1].map(cmd=>cmd.request);
  assert.equal(attempts.length,2);
  assert.notEqual(attempts[0],attempts[1]);
  await choices[1].onclick();
  const link=h.element('play-guide').href;
  assert.equal(link,'guide.html?connect=1&model=virtual&uid='+h.units[1].uid);
  await h.guide(link);
  assert.equal(h.run('device.uid'),h.units[1].uid);
  await h.run('draft.near=90;save()');
  assert.equal(h.settings[1].near,90);
  assert.equal(h.settings[0].near,60);
  assert.ok(h.sent[0].every(cmd=>cmd.op==='identity'));
  assert.deepEqual(h.sent[1].filter(cmd=>cmd.op==='settings.write').map(cmd=>cmd.uid),[h.units[1].uid]);
  assert.equal(h.run('saved.near'),90);
});

test('standard-only Virtual gives recovery and retry, never a port UID handoff',async()=>{
  const h=controllers({drop:2});
  await h.run('identify()');
  assert.match(h.element('discovery-status').textContent,/Retry/);
  assert.equal(h.element('ready').hidden,true);
  assert.equal(h.location.href,'https://example.invalid/guide.html');
  assert.equal(h.sent[1].length,2);
  assert.ok(h.element('device-choices').children.some(b=>b.textContent==='Virtual USB recovery'));
  await h.run('identify()');
  assert.equal(h.element('device-choices').children.length,2);
});

test('explicit generic output carries a verified UID to the editor and only probes the selected output',async()=>{
  const h=controllers({generic:true});
  await h.run('identify()');
  assert.deepEqual(h.sent,[[],[]]);
  await h.element('device-choices').children[1].onclick();
  const link=h.element('play-guide').href;
  assert.match(link,/uid=0011223344558899&port=out-1/);
  await h.guide(link);
  assert.equal(h.run('device.uid'),h.units[1].uid);
  assert.deepEqual(h.sent[0],[]);
  h.units[1].uid=h.units[0].uid;
  await h.run('draft.near=90;save()');
  assert.match(h.element('toast').textContent,/Could not confirm/);
  assert.ok(h.sent[1].every(cmd=>cmd.op!=='settings.write'));
});

test('an unverified Virtual cannot start an update or send an abort',async()=>{
  const h=controllers({drop:0});
  await h.guide('guide.html?connect=1&model=virtual&uid='+h.units[1].uid);
  h.units[1].hardware='other-board';
  const bytes=new Uint8Array(512);
  const release={...h.release.midi,size:512,sha256:require('node:crypto').createHash('sha256').update(bytes).digest('hex')};
  h.run('release=()=>('+JSON.stringify(release)+');');
  h.run('fetch=async()=>({ok:true,arrayBuffer:async()=>new Uint8Array(512).buffer});');
  await h.run('install()');
  assert.match(h.element('toast').textContent,/Could not confirm/);
  assert.ok(h.sent.flat().every(cmd=>!cmd.op.startsWith('update.')));
});

test('Virtual identity requires the correct carrier and a physical flash UID',()=>{
  const v=controllers().units[0];
  assert.ok(I.virtualIdentity(v));
  for(const uid of ['port:test-port','', '0123456789abcdef0'])assert.equal(I.virtualIdentity({...v,uid}),false);
  assert.equal(I.virtualIdentity({...v,hardware:'other-board'}),false);
});
