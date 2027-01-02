'use strict';
(function(root){
  function validate(v){if(!v||v.schema!==1||v.target!=='bearamin-lite-midi-prototype'||!Array.isArray(v.hardware)||v.hardware.length!==1||v.hardware[0]!=='bearcv-dual-mcp4728-v1'||v.chip!=='ESP32-S3'||v.offset!==0||v.size!==4194304||!Number.isSafeInteger(v.build)||v.build<0||typeof v.version!=='string'||typeof v.version!=='string'||!/^[-a-zA-Z0-9.+]+$/.test(v.version)||!/^[a-f0-9]{64}$/.test(v.sha256)||!/^[a-f0-9]{64}$/.test(v.imageSha256)||v.url!=='installer/Bearamin-Lite-MIDI.bin')throw Error('Firmware information could not be verified.');return v;}
  async function verify(bytes,release){validate(release);if(bytes.byteLength!==release.size)throw Error('Firmware download is incomplete.');const digest=await root.crypto.subtle.digest('SHA-256',bytes);const hash=Array.from(new Uint8Array(digest),v=>v.toString(16).padStart(2,'0')).join('');if(hash!==release.sha256)throw Error('Firmware download could not be verified.');return true;}
  function manifest(release,url){validate(release);return {name:'Bearamin Lite',version:release.version,new_install_improv_wait_time:0,new_install_prompt_erase:false,builds:[{chipFamily:'ESP32-S3',parts:[{path:url,offset:0}]}]};}
  const models={slofo:{name:'SloFO',target:'slofo-rp2350-matrix',hardware:'waveshare-rp2350-matrix',url:'installer/SloFO.uf2',size:32*1024*1024,method:'uf2'},virtual:{name:'Bearamin Virtual',target:'bearamin-virtual-rp2040',hardware:'waveshare-rp2040-zero',url:'installer/Bearamin-Virtual.uf2',size:2*1024*1024*2,method:'uf2'},bridge:{name:'T-Dongle Wireless MIDI',target:'tdongle-wireless-midi',hardware:'lilygo-tdongle-s3',url:'installer/T-Dongle-MIDI.bin',size:16*1024*1024,method:'esp'}};
  function validateFamily(v,model){const spec=models[model];if(!spec||!v||v.schema!==1||v.target!==spec.target||v.hardware!==spec.hardware||v.url!==spec.url||v.method!==spec.method||!Number.isSafeInteger(v.size)||v.size<=0||v.size>spec.size||(model==='bridge'&&v.size!==spec.size)||!Number.isSafeInteger(v.build)||v.build<0||typeof v.version!=='string'||!/^[-a-zA-Z0-9.+]+$/.test(v.version)||!/^[a-f0-9]{64}$/.test(v.sha256))throw Error('Firmware information could not be verified.');return v;}
  async function verifyFamily(bytes,v,model){validateFamily(v,model);if(model==='slofo')validateSlofoUf2(bytes);if(bytes.byteLength!==v.size)throw Error('Firmware download is incomplete.');const hash=Array.from(new Uint8Array(await root.crypto.subtle.digest('SHA-256',bytes)),x=>x.toString(16).padStart(2,'0')).join('');if(hash!==v.sha256)throw Error('Firmware download could not be verified.');return true;}
  function validateSlofoUf2(bytes){const b=new DataView(bytes),n=bytes.byteLength/512,seen=new Set();if(!Number.isInteger(n)||n<1||n>65280)throw Error('Invalid SloFO UF2.');for(let i=0;i<n;i++){const o=i*512,a=b.getUint32(o+12,true);if(b.getUint32(o,true)!==0x0a324655||b.getUint32(o+4,true)!==0x9e5d5157||b.getUint32(o+8,true)!==0x2000||b.getUint32(o+16,true)!==256||b.getUint32(o+20,true)!==i||b.getUint32(o+24,true)!==n||b.getUint32(o+28,true)!==0xe48bff59||b.getUint32(o+508,true)!==0x0ab16f30||a<0x10000000||a+256>0x10ff0000||a%256||seen.has(a))throw Error('Wrong SloFO UF2 target or layout.');seen.add(a);}if(!seen.has(0x10000000))throw Error('SloFO requires the full installation image.');return true;}
  function familyIdentity(data){if(data.length!==15||Array.from(data.slice(1,-1)).some(v=>v>127)||data[0]!==0xf0||data[1]!==0x7e||data[3]!==6||data[4]!==2||data[5]!==0x7d||data[6]!==0x41||data[7]!==0x42||data[9]!==0||data[14]!==0xf7||![2,3].includes(data[8]))return null;return {model:data[8]===2?'virtual':'bridge',version:Array.from(data.slice(10,14)).join('.')};}
  function virtualIdentity(device){
    return device?.model==='virtual' && device.hardware===models.virtual.hardware &&
      typeof device.uid==='string' && /^[0-9a-f]{16}$/i.test(device.uid);
  }
  function versionState(current,latest){if(!/^(\d+\.){3}\d+$/.test(current)||!/^(\d+\.){3}\d+$/.test(latest))return {label:'Update',enabled:false,message:'Firmware version could not be verified.'};const a=current.split('.').map(Number),b=latest.split('.').map(Number);for(let i=0;i<4;i++){if(a[i]>b[i])return {label:'Update',enabled:false,message:'Your module has newer firmware than the website.'};if(a[i]<b[i])return {label:'Update',enabled:true,message:'New firmware is ready for your module.'};}return {label:'Re-install',enabled:true,message:'Your module is up to date.'};}
  const midiModels={
    virtual:{target:'bearamin-virtual-rp2040',hardware:'waveshare-rp2040-zero',url:'installer/Bearamin-Virtual-MIDI.bin',address:0x10004000,max:0xfc000},
    lite:{target:'bearamin-lite-midi-prototype',hardware:'bearcv-dual-mcp4728-v1',url:'installer/Bearamin-Lite-MIDI-app.bin',max:0x140000},
    slofo:{target:'slofo-rp2350-matrix',hardware:'waveshare-rp2350-matrix',url:'installer/SloFO-MIDI.bin',address:0x10010000,max:0x1f0000}
  };
  function validateMidi(v,model='virtual'){
    const spec=midiModels[model];
    if(!spec||!v||v.schema!==1||v.target!==spec.target||v.hardware!==spec.hardware||v.abi!==1||v.method!=='sysex'||v.url!==spec.url||!Number.isSafeInteger(v.size)||v.size<512||v.size>spec.max||typeof v.version!=='string'||!/^(\d+\.){3}\d+$/.test(v.version)||v.version.split('.').some(x=>!Number.isSafeInteger(Number(x)))||!/^[a-f0-9]{64}$/.test(v.sha256)||(spec.address!==undefined&&v.address!==spec.address)||(model==='lite'&&v.address!==undefined))throw Error('MIDI firmware information could not be verified.');
    if(model==='slofo'&&v.size%4096)throw Error('SloFo MIDI firmware must include complete 4 KiB flash sectors.');
    if(model!=='virtual'&&(!Number.isSafeInteger(v.build)||v.build<0))throw Error('MIDI firmware build could not be verified.');
    if(model==='lite'&&!/^[a-f0-9]{64}$/.test(v.imageSha256))throw Error('MIDI application digest could not be verified.');
    return v;
  }
  function verifyUpdatedIdentity(actual,target,release){
    if(!actual||actual.uid!==target.uid||actual.model!==target.model||actual.hardware!==target.hardware)throw Error('A different module answered. Reconnect the module you updated to confirm its firmware.');
    if(actual.version!==release.version)throw Error(`Your module returned with firmware ${actual.version}, not ${release.version}. The update has not been confirmed.`);
    // Existing Virtual firmware deliberately reports build0; its four-part
    // version is the release identity. New SloFo/Lite routes report the build.
    const expectedBuild=target.model==='virtual'?0:release.build;
    if(actual.build!==expectedBuild)throw Error('Your module returned with an unexpected firmware build. The update has not been confirmed.');
    if(target.model==='lite'&&actual.digest!==release.imageSha256)throw Error('The installed firmware digest does not match the release.');
    return true;
  }
  function midiReady(device,release){
    if(!device||device.capabilities?.update!=='sysex'||!midiModels[device.model]||device.hardware!==midiModels[device.model].hardware)return false;
    try{validateMidi(release,device.model);}catch{return false;}
    return device.model==='virtual'||device.capabilities.updateAbi===release.abi;
  }
  function usbMidiReconnect(device,release){
    if(device?.model!=='lite'||device.hardware!=='bearcv-dual-mcp4728-v1'||device.updateTarget!=='BEARAMIN-LITE-USB-MIDI-OTA1'||device.capabilities?.update==='sysex')return false;
    try{validateMidi(release,'lite');return true;}catch{return false;}
  }
  root.BearaminInstall={virtualIdentity,verifyUpdatedIdentity,usbMidiReconnect,midiModels,midiReady,validateSlofoUf2,validateMidi,versionState,validate,verify,manifest,models,validateFamily,verifyFamily,familyIdentity};if(typeof module!=='undefined')module.exports=root.BearaminInstall;
})(typeof window!=='undefined'?window:globalThis);
