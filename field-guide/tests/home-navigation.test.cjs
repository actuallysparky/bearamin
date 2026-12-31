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
