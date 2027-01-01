'use strict';

const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const test=require('node:test');
const vm=require('node:vm');

const source=fs.readFileSync(path.join(__dirname,'../app.js'),'utf8');
const renewal=source.slice(source.lastIndexOf('setInterval(()=>{if(device?.capabilities?.field'));

function renew({field,busy,paused=false}) {
  const calls=[];
  let timer;
  vm.runInNewContext(renewal,{
    device:field?{capabilities:{field:true}}:null,
    busy,paused,changingPreview:false,
    subscribePreview:()=>{calls.push(1);return Promise.resolve();},
    setInterval:(callback,delay)=>{timer={callback,delay};},
  });
  assert.ok(timer,'Field Guide must register a preview-lease renewal timer.');
  timer.callback();
  return {calls,delay:timer.delay};
}

test('Field Guide renews only an active field-preview lease every minute',()=>{
  const active=renew({field:true,busy:false});
  assert.equal(active.delay,60000);
  assert.equal(active.calls.length,1);
  assert.deepEqual(renew({field:true,busy:false,paused:true}).calls,[]);
  assert.deepEqual(renew({field:false,busy:false}).calls,[]);
  assert.deepEqual(renew({field:true,busy:true}).calls,[]);
});

for(const [model,fieldRates,rate] of [['lite',[15],15],['virtual',[15],15],['virtual',undefined,5]]){
  test(model+' pause, resume and disconnect control the preview lease at '+rate+' Hz',async()=>{
    const calls=[],buttons={};
    const ctx=vm.createContext({
      BearaminProtocol:{},calls,fixture:{model,capabilities:{field:true,fieldRates}},
      document:{getElementById:()=>({addEventListener:(event,fn)=>buttons[event]=fn,setAttribute(){}})}
    });
    const handler=source.slice(source.indexOf("$('pause').addEventListener"),source.indexOf('function previewStrength('));
    vm.runInContext(source.slice(0,source.indexOf('let helpAnchor='))+handler+
      'device=fixture;output={};render=()=>{};function paint(){};request=async(op,data)=>calls.push([op,data.hz]);',ctx);
    await buttons.click();
    assert.equal(vm.runInContext('paused',ctx),true);
    await buttons.click();
    await buttons.click();
    await vm.runInContext('disconnect()',ctx);
    assert.equal(vm.runInContext('paused',ctx),false);
    assert.deepEqual(calls.map(([op,hz])=>op+hz),[0,rate,0,0].map(hz=>'field.subscribe'+hz));
  });
}
