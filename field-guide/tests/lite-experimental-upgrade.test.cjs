'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const I=require('../install-protocol.js'),P=require('../protocol.js');
function harness(build=2026123103){
 const elements=new Map(),element=id=>{if(!elements.has(id))elements.set(id,{hidden:true,disabled:false,checked:false,textContent:'',addEventListener(){},setAttribute(k,v){this[k]=v;},replaceChildren(){},append(){}});return elements.get(id);};
 const midi={schema:1,target:'bearamin-lite-midi-prototype',hardware:'bearcv-dual-mcp4728-v1',abi:1,method:'sysex',url:'installer/Bearamin-Lite-MIDI-app.bin',version:'0.2.1.26',build:2026123104,size:512,sha256:'a'.repeat(64),imageSha256:'b'.repeat(64)};
 const release={schema:1,target:midi.target,hardware:[midi.hardware],version:midi.version,build:midi.build,midi,imageSha256:midi.imageSha256,chip:'ESP32-S3',offset:0,size:4194304,sha256:'c'.repeat(64),url:'installer/Bearamin-Lite-MIDI.bin'};
 const device={protocol:1,model:'lite',hardware:midi.hardware,uid:'test-lite',transport:'USB MIDI',version:'0.2.1.25-exp.latefix',build,capabilities:{update:'sysex',updateAbi:1}};
 const location={search:"",href:""};
 const context=vm.createContext({location,URLSearchParams,document:{getElementById:element,createElement:()=>({})},window:{isSecureContext:true,addEventListener(){},scrollTo(){}},navigator:{serial:{}},BearaminInstall:I,BearaminProtocol:P,device,fetch:async url=>{assert.equal(url,'installer/release.json');return {ok:true,json:async()=>release};},URL,Blob,Uint8Array,setTimeout,clearTimeout,customElements:{whenDefined:async()=>{}}});
 vm.runInContext(fs.readFileSync(require.resolve('../install.js'),'utf8'),context);
 return {element,location,prepare:()=>vm.runInContext("prepareInstall('lite',device)",context)};
}
test('verified Lite experimental identity follows safe MIDI update route by build',async()=>{
 const h=harness();await h.prepare();assert.equal(h.element('ready').hidden,false,h.element('install-status').textContent);assert.equal(h.element('usb-install').hidden,true);assert.match(h.element('play-guide').href,/guide.html.*update=1/);assert.equal(h.element('play-guide').textContent,'Update ↗');assert.equal(h.location.href,h.element('play-guide').href);
});
