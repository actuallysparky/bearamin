'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const html=fs.readFileSync(path.join(__dirname,'../index.html'),'utf8');
const source=fs.readFileSync(path.join(__dirname,'../app.js'),'utf8');

test('brand links to the Field Guide root from a connected editor URL',()=>{
 const href=html.match(/<a class="brand" href="([^"]+)"/)?.[1];
 assert.ok(href);
 assert.equal(new URL(href,'https://actuallysparky.github.io/bearamin/guide.html?connect=1&model=lite#system').href,'https://actuallysparky.github.io/bearamin/');
 assert.equal(new URL(href,'http://localhost:18763/guide.html?connect=1#system').href,'http://localhost:18763/');
});
test('brand allows normal navigation when idle but protects an in-flight operation',()=>{
 const listener=source.match(/document\.querySelector\('\.brand'\)\.addEventListener\('click',e=>\{[^}]*\}\);/);
 assert.ok(listener);
 let handler;
 const context=vm.createContext({busy:false,document:{querySelector:()=>({addEventListener:(type,fn)=>{assert.equal(type,'click');handler=fn;}})}});
 vm.runInContext(listener[0],context);
 let prevented=false;
 handler({preventDefault(){prevented=true;}});
 assert.equal(prevented,false);
 context.busy=true;
 handler({preventDefault(){prevented=true;}});
 assert.equal(prevented,true);
});

function disconnectHarness(href){
 const events=[];let address=href;
 const nodes=new Map(),element=id=>{if(!nodes.has(id))nodes.set(id,{innerHTML:'',showModal(){events.push('confirm');},close(){events.push('close');}});return nodes.get(id);};
 const location={get href(){return address;},set href(value){events.push('navigate');address=value;}};
 const context=vm.createContext({document:{getElementById:element},URL,location,BearaminProtocol:require('../protocol.js'),BearaminInstall:require('../install-protocol.js'),clearTimeout});
 vm.runInContext(source.slice(0,source.indexOf('let helpAnchor='))+";render=()=>{};function paint(){};device={model:'slofo',capabilities:{}};input={};output={};",context);
 return {context,location,events,run:code=>vm.runInContext(code,context)};
}
for(const href of ['https://actuallysparky.github.io/bearamin/guide.html?connect=1&model=slofo&uid=test&update=1#system','http://localhost:18763/guide.html?model=lite#settings'])test('manual disconnect returns to clean install root: '+new URL(href).hostname,async()=>{
 const h=disconnectHarness(href);await h.run('connect()');assert.equal(h.location.href,new URL('./',href).href);assert.equal(h.run('device'),null);assert.deepEqual(h.events,['navigate']);
});
test('unsaved settings require confirmation before disconnecting and returning home',async()=>{
 const href='https://example.invalid/bearamin/guide.html?model=lite#settings',h=disconnectHarness(href);h.run('saved={value:1};draft={value:2};');await h.run('connect()');assert.equal(h.location.href,href);assert.notEqual(h.run('device'),null);assert.deepEqual(h.events,['confirm']);await h.run("actions['disconnect-confirm']()");assert.equal(h.location.href,'https://example.invalid/bearamin/');assert.equal(h.run('device'),null);assert.deepEqual(h.events,['confirm','close','navigate']);
});
test('internal update disconnects stay on the guide',async()=>{
 const href='https://example.invalid/bearamin/guide.html?connect=1&update=1',h=disconnectHarness(href);await h.run('disconnect()');assert.equal(h.location.href,href);assert.equal(h.run('device'),null);assert.deepEqual(h.events,[]);
});
test('manual return home cannot interrupt an in-flight operation',async()=>{
 const href='https://example.invalid/bearamin/guide.html',h=disconnectHarness(href);h.run('busy=true;');await h.run('disconnectToHome()');assert.equal(h.location.href,href);assert.notEqual(h.run('device'),null);assert.deepEqual(h.events,[]);
});
