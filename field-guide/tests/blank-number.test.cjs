const test = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const source = require('node:fs').readFileSync(require('node:path').join(__dirname,'../app.js'),'utf8');
const input = source.slice(source.indexOf("$('content').addEventListener('input'"),source.indexOf("$('content').addEventListener('change'"));
for (const model of ['lite','virtual']) test(model+' distinguishes blank fields from zero',async()=>{
  const callbacks = {}, writes=[];
  const context = vm.createContext({model,BearaminProtocol:{},callbacks,writes,
    document:{getElementById:()=>({addEventListener:(name,fn)=>callbacks[name]=fn})}});
  vm.runInContext(source.slice(0,source.indexOf('let helpAnchor='))+input,context);
  vm.runInContext(`sync=()=>{};
    device={model,capabilities:{}};
    draft={channel:1,rate:15,ccX:20,ccY:21,ccZ:22,ccPresence:23,note:60,velocity:100,
      near:60,far:600,hold:250,cells:4,spankSpeed:250,spankDepth:150,cooldown:300,
      smoothing:40,rotation:'0',mirror:false,curveX:'linear',curveY:'linear',curveZ:'linear',
      invertX:false,invertY:false,invertZ:false,presenceEnabled:true,spankEnabled:true};
    saved=clone(draft);
    request=async (...args)=>writes.push(args);
    function enter(value){callbacks.input({target:{type:'number',dataset:{key:'ccX'},value}});}
    enter('');`,context);
  assert.throws(()=>vm.runInContext('validate(draft)',context),/ccX/);
  await vm.runInContext('save()',context);
  assert.deepEqual(writes,[]);
  const field={type:'number',dataset:{key:'ccX'},value:''};
  callbacks.focusout({target:field});
  assert.equal(field.value,'20');
  assert.equal(vm.runInContext('dirty()',context),false);
  vm.runInContext("enter('0');validate(draft)",context);
  assert.equal(vm.runInContext('draft.ccX',context),0);
});
