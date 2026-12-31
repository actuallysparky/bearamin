'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const source=fs.readFileSync(path.join(__dirname,'../app.js'),'utf8');
function run(model,supported,settings,code){
 const context=vm.createContext({BearaminProtocol:require('../protocol.js'),model,supported,settings});
 vm.runInContext(source.slice(0,source.indexOf('let helpAnchor=')),context);
 return vm.runInContext(`device={model,capabilities:{midiFollowsRange:supported}};draft=settings;`+code,context);
}
const settings={channel:1,rate:15,ccX:20,ccY:21,ccZ:22,ccPresence:23,note:60,velocity:100,near:60,far:600,hold:250,cells:4,spankSpeed:250,spankDepth:150,cooldown:300,smoothing:0,presenceEnabled:true,spankEnabled:true,invertX:false,invertY:false,invertZ:false,mirror:true,rotation:180,curveX:'linear',curveY:'linear',curveZ:'linear'};
test('Range checkbox appears only on capable Lite and reflects saved value',()=>{
 assert.match(run('lite',true,{...settings,midiFollowsRange:false},'midiPage()'),/data-key="midiFollowsRange"/);
 assert.doesNotMatch(run('lite',true,{...settings,midiFollowsRange:false},'midiPage()'),/data-key="midiFollowsRange" checked/);
 assert.match(run('lite',true,{...settings,midiFollowsRange:true},'midiPage()'),/data-key="midiFollowsRange" checked/);
 for(const [model,supported]of [['lite',false],['virtual',false],['virtual',true]])assert.doesNotMatch(run(model,supported,settings,'midiPage()'),/data-key="midiFollowsRange"/);
});
test('Range validation is strict on capable firmware and compatible with old Lite and Virtual',()=>{
 for(const enabled of [false,true])assert.doesNotThrow(()=>run('lite',true,{...settings,midiFollowsRange:enabled},'validate(draft)'));
 for(const invalid of [undefined,0,'false',null])assert.throws(()=>run('lite',true,{...settings,midiFollowsRange:invalid},'validate(draft)'),/midiFollowsRange/);
 for(const model of ['lite','virtual'])assert.doesNotThrow(()=>run(model,false,settings,'validate(draft)'));
});
