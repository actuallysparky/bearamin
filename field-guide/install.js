 'use strict';
const installElement=id=>document.getElementById(id), I=BearaminInstall, P=BearaminProtocol;
let firmwareBlobUrl,manifestBlobUrl,selection=0,midiAccess,currentSelection,identifying=false,pendingGuideUpdate;
const descriptions={
 slofo:{name:'SloFo',file:'SloFO.uf2',note:'For the Waveshare RP2350-Matrix SloFo carrier. Saved settings are retained; new units start in bipolar mode.',steps:['Disconnect rack power and USB.','Find BOOT just to the right of the USB-C port when looking into it. Hold BOOT while connecting USB, wait two seconds, then release it. The recovery guide has a drawing.','Download the verified firmware below and copy it onto the RP2350 USB drive. These steps work for a first installation or an update.','Wait for the drive to disappear and SloFo to restart. Disconnect USB before reconnecting rack power.'],finish:'SloFo is controlled by its encoder. After this first installation, connect by USB MIDI for future updates.'},
 lite:{name:'Bearamin Lite',file:'Bearamin-Lite-MIDI.bin',note:'For the ESP32-S3 Matrix with two MCP4728 DACs. Installation replaces stored settings and Bluetooth pairings.',steps:['Disconnect rack power and USB. Use desktop Chrome or Edge.','Find BOOT on the underside of the Matrix module, just to the right of USB-C when looking into the port. Hold BOOT while connecting a USB data cable, wait two seconds, then release it. The recovery guide has a drawing.','Choose Install, select your Bearamin’s USB port, and follow the prompts. Keep it connected via USB.','Restart your Bearamin, then open Field Guide and choose Connect.'],finish:'Bluetooth is available after installation.'},
 virtual:{name:'Bearamin Virtual',file:'Bearamin-Virtual.uf2',note:'For the Waveshare RP2040-Zero carrier. VCV Rack and USB MIDI remain available together.',steps:['Close VCV Rack and any app using your Bearamin.','Unplug USB. Hold BOOT while reconnecting USB, then release BOOT.','Download firmware below. Copy it onto the RPI-RP2 drive that appears on your computer.','Wait for the drive to disappear and your Bearamin to restart. Reconnect it in VCV Rack or your DAW.'],finish:'Virtual connects by USB. For future updates, connect over MIDI. Field Guide also lets you tune your MIDI and gestures.'},
 bridge:{name:'T-Dongle Wireless MIDI',file:'T-Dongle-MIDI.bin',note:'For the LilyGO T-Dongle S3. Installation replaces internal pairing and staging data; configuration on the SD card is retained.',steps:['Use desktop Chrome or Edge. Disconnect the bridge from your DAW and wireless MIDI peer.','Enter USB download mode using the T-Dongle’s BOOT button while connecting USB.','Choose Install, select the T-Dongle USB port, and keep it connected until installation finishes.','Restart the bridge, then reconnect your wireless MIDI peer and DAW.'],finish:'Your little forest accomplice is ready for USB and wireless MIDI.'}
};
function clean(){if(firmwareBlobUrl)URL.revokeObjectURL(firmwareBlobUrl);if(manifestBlobUrl)URL.revokeObjectURL(manifestBlobUrl);firmwareBlobUrl=manifestBlobUrl=null;installElement('usb-install').hidden=true;installElement('firmware-download').hidden=true;installElement('firmware-download').textContent='Download firmware ↓';installElement('install-confirm').checked=false;installElement('install-confirm').disabled=true;installElement('install-button').disabled=true;}
function guideLink(model,device,extra=''){
 const uid=device?.uid;
 const port=device?.selectedPort?'&port='+encodeURIComponent(device.selectedPort):'';
 return 'guide.html?connect=1&model='+encodeURIComponent(model)+(uid?'&uid='+encodeURIComponent(uid):'')+port+extra;
}
async function prepareInstall(model,device,reinstall=false){
 pendingGuideUpdate=null;currentSelection={model,device};installElement('play-guide').textContent='Let’s play ↗';installElement("ready").hidden=true;
 const token=++selection;clean();const d=descriptions[model];if(!d)return;
 installElement('install-illustration').hidden=model!=='lite';installElement('open-guide').hidden=model==='slofo'&&!device;
 installElement('installation').hidden=false;installElement('device-label').textContent=d.name.toUpperCase();installElement('install-version').textContent='Checking firmware…';installElement('install-status').textContent='Gathering fresh tracks…';
 installElement('connected-version').textContent=device?'Connected version: '+device.version:model==='slofo'?'Install or update · SloFo':'First installation · '+d.name;
 installElement('install-steps').replaceChildren(...d.steps.map(text=>{const li=document.createElement('li');li.textContent=text;return li;}));
 installElement('hardware-note').textContent=(device?.bootstrap?'':'')+d.note;installElement('finish-note').textContent=d.finish;installElement('confirm-text').textContent='I’m installing this on '+d.name+' and understand the installation steps above.';
 try{
  const response=await fetch(model==='lite'?'installer/release.json':'installer/family.json',{cache:'no-store'});if(!response.ok)throw Error('No firmware build is available.');
  const data=await response.json();if(token!==selection)return;const release=model==='lite'?I.validate(data):I.validateFamily(data.products?.[model],model);
  if(release.midi)I.validateMidi(release.midi,model);
  if(model==='slofo'&&!release.midi)installElement('finish-note').textContent='SloFo is controlled by its encoder. This build uses the USB drive route for firmware updates.';
  if(device&&!device.bootstrap&&device.version===release.version&&(model!=='lite'||P.updateState(device,release).label==='Re-install'&&P.updateState(device,release).enabled)&&!reinstall){
    if(token!==selection)return;
    installElement('installation').hidden=true;installElement('ready').hidden=false;installElement('ready-name').textContent=d.name+' is ready.';installElement('ready-status').textContent=model==='bridge'?'Your MIDI bridge is up to date. Let’s get playing.':'You’re up to date. Shape your sound in Field Guide.';installElement('play-guide').href=guideLink(model,device);return;
  }
  if(!reinstall&&I.usbMidiReconnect(device,release.midi)){
    installElement('installation').hidden=true;installElement('ready').hidden=false;installElement('ready-name').textContent='USB is the update trail.';installElement('ready-status').textContent='Firmware updates use USB MIDI. Connect a data USB cable and choose Connect again. Bluetooth MIDI stays available for settings.';installElement('play-guide').textContent='Connect again ↗';installElement('play-guide').href='install.html?connect=1';return;
  }
  if(I.midiReady(device,release.midi)&&!reinstall&&(model==='lite'?P.updateState(device,release):I.versionState(device.version,release.version)).enabled){
    installElement('installation').hidden=true;installElement('ready').hidden=false;installElement('ready-name').textContent='An update is ready.';installElement('ready-status').textContent='A few fresh tracks for your bear. Update over MIDI, then get back to the racket.';installElement('play-guide').textContent='Update ↗';installElement('play-guide').href=guideLink(model,device,'&update=1');if(identifying)pendingGuideUpdate=installElement('play-guide').href;else location.href=installElement('play-guide').href;return;
  }
  const binary=await fetch(release.url,{cache:'no-store'});if(!binary.ok)throw Error('Could not download firmware. Reload and try again.');
  const bytes=await binary.arrayBuffer();await (model==='lite'?I.verify(bytes,release):I.verifyFamily(bytes,release,model));if(token!==selection)return;
  if(device&&!device.bootstrap){const newer=model==='lite'?P.updateState(device,release).enabled===false:device.version.split('.').map(Number).some((n,i,a)=>a.slice(0,i).every((x,j)=>x===Number(release.version.split('.')[j]))&&n>Number(release.version.split('.')[i]));if(newer){installElement('install-status').textContent='Your device has newer or different firmware than this release.';return;}}
  firmwareBlobUrl=URL.createObjectURL(new Blob([bytes],{type:'application/octet-stream'}));
  installElement('install-version').textContent=release.version;installElement('install-status').textContent='Fresh tracks, checked and ready. Follow the steps below.';
  installElement('firmware-download').href=firmwareBlobUrl;installElement('firmware-download').download=d.file;
  if(model==='virtual'||model==='slofo'){installElement('firmware-download').hidden=false;installElement('firmware-download').textContent=device?(device.version===release.version?'Re-install ↓':'Update ↓'):'Download firmware ↓';installElement('install-confirm').disabled=false;return;}
  const manifest=model==='lite'?I.manifest(release,firmwareBlobUrl):{name:d.name,version:release.version,new_install_improv_wait_time:0,new_install_prompt_erase:false,builds:[{chipFamily:'ESP32-S3',parts:[{path:firmwareBlobUrl,offset:0}]}]};
  manifestBlobUrl=URL.createObjectURL(new Blob([JSON.stringify(manifest)],{type:'application/json'}));installElement('usb-install').setAttribute('manifest',manifestBlobUrl);installElement('usb-install').hidden=false;installElement('firmware-download').hidden=false;
  let loaderTimer;try{await Promise.race([customElements.whenDefined('esp-web-install-button'),new Promise((_,reject)=>{loaderTimer=setTimeout(()=>reject(Error('The USB installer could not load. Reload and try again.')),15000);})]);}finally{clearTimeout(loaderTimer);}if(token!==selection)return;
  installElement('install-button').textContent=(device?(device.bootstrap?'Install ':device.version===release.version?'Re-install ':'Update '):'Install ')+d.name;installElement('install-confirm').disabled=false;
  if(!window.isSecureContext||!('serial' in navigator))installElement('install-status').textContent='Use desktop Chrome or Edge on HTTPS to install by USB.';
 }catch(e){if(token===selection){installElement('install-status').textContent=e.message;installElement('install-version').textContent='Installation unavailable';}}
}
// A standard inquiry identifies the product, but only the JSON reply carries its UID.
let identityRequest=Math.floor(Math.random()*1000000);
function probeInstaller(inputs,output,selected){
 const named=/bearamin lite|bearamin virtual|bearamin midi|ESP32S3_DEV|slofo/i.test(output.name||'');
 const virtualPort=/bearamin virtual|bearamin midi/i.test(output.name||'');
 return new Promise((resolve,reject)=>{
  let timer,request,standard,finished=false;
  function finish(result,error){
   if(finished)return;
   finished=true;
   clearTimeout(timer);
   for(const input of inputs)input.onmidimessage=null;
   if(error)reject(error);else resolve(result);
  }
  function inquire(retry=false){
   request=++identityRequest;
   timer=setTimeout(()=>{
    if(!retry&&(standard?.model==='virtual'||virtualPort||selected))inquire(true);
    else finish(standard||null);
   },retry?3000:virtualPort||selected?1500:named?8000:1300);
   try{output.send(P.encode({op:'identity',request,data:{protocol:1}}));}
   catch(error){finish(null,error);}
  }
  for(const input of inputs)input.onmidimessage=e=>{
   const reply=I.familyIdentity(e.data);
   if(reply?.model==='bridge'&&!selected)return finish({...reply,uid:'port:'+output.id});
   if(reply?.model==='virtual'&&!/t-dongle/i.test(output.name||''))standard=reply;
   const message=P.decode(e.data);
   if(!request||message?.request!==request||message.op!=='identity'||!P.validIdentity(message.data))return;
   const device=message.data;
   if(I.virtualIdentity(device))finish({...device,portName:output.name,selectedPort:selected?output.id:undefined});
   else if(!selected&&((device.model==='lite'&&device.hardware==='bearcv-dual-mcp4728-v1')||
                       (device.model==='slofo'&&device.hardware==='waveshare-rp2350-matrix')))finish(device);
  };
  try{
   if(!selected)output.send(new Uint8Array([0xf0,0x7e,0x7f,6,1,0xf7]));
   if(finished)return;
   if(named||selected)inquire();
   else timer=setTimeout(()=>finish(standard||null),1300);
  }catch(error){finish(null,error);}
 });
}
function choice(label,select){
 const button=document.createElement('button');
 button.className='button subtle';
 button.textContent=label;
 button.onclick=select;
 installElement('device-choices').append(button);
}
async function identify(selectedPort){
 if(identifying)return;
 identifying=true;pendingGuideUpdate=null;
 const status=installElement('discovery-status');
 installElement('identify').disabled=true;
 installElement('ready').hidden=true;
 status.textContent='Following the MIDI tracks…';
 installElement('device-choices').replaceChildren();
 try{
  if(!navigator.requestMIDIAccess||!window.isSecureContext)throw Error('Use desktop Chrome or Edge on HTTPS to connect.');
  midiAccess=await navigator.requestMIDIAccess({sysex:true});
  const inputs=[...midiAccess.inputs.values()],outputs=[...midiAccess.outputs.values()];
  const found=[],generic=[];
  let virtualOnly=false;
  for(const input of inputs)await input.open();
  for(const output of outputs){
   if(selectedPort&&output.id!==selectedPort)continue;
   await output.open();
   const device=await probeInstaller(inputs,output,!!selectedPort);
   if(device?.model==='virtual'&&!device.uid)virtualOnly=true;
   else if(device)found.push(device);
   if(!selectedPort&&!/bearamin|slofo|ESP32S3_DEV|t-dongle/i.test(output.name||''))generic.push(output);
  }
  const unique=new Map();
  for(const d of found){const prior=unique.get(d.uid);if(!prior||/usb/i.test(d.transport||''))unique.set(d.uid,d);}
  const devices=[...unique.values()];
  if(!devices.length&&selectedPort){
   status.textContent='This port did not confirm a Bearamin Virtual. Connect again and choose its USB MIDI port.';
   choice('Virtual USB recovery',()=>prepareInstall('virtual'));
   return;
  }
  if(virtualOnly||(!devices.length&&generic.length)){
   status.textContent=virtualOnly?'Bearamin Virtual found. Retry the connection to open settings, or choose USB recovery.':'Choose a MIDI port for Bearamin Virtual.';
   for(const port of generic)choice('Check '+(port.name||'MIDI port')+' · '+port.id,()=>identify(port.id));
   if(virtualOnly)choice('Virtual USB recovery',()=>prepareInstall('virtual'));
  }
  if(!devices.length){
   if(!virtualOnly&&!generic.length)throw Error('No bear answered yet. Check your USB data cable or Bluetooth MIDI connection. The MIDI connection help has the next steps.');
   return;
  }
  if(devices.length===1&&!virtualOnly){
   status.textContent='Found '+descriptions[devices[0].model].name+'.';
   await prepareInstall(devices[0].model,devices[0]);
  }else{
   if(!virtualOnly)status.textContent='Choose the device you want to install.';
   for(const d of devices){
    const label=descriptions[d.model].name+' · '+d.version+(d.model==='virtual'?' · '+(d.portName||'USB MIDI')+' · '+d.uid.slice(-6):'');
    choice(label,()=>{status.textContent='Selected '+label+'.';return prepareInstall(d.model,d);});
   }
  }
 }catch(e){status.textContent=e.name==='NotAllowedError'?'Allow MIDI access to find your Bearamin.':e.message;}finally{
  try{if(midiAccess){for(const p of midiAccess.inputs.values()){p.onmidimessage=null;await p.close();}for(const p of midiAccess.outputs.values())await p.close();}}
  catch(e){pendingGuideUpdate=null;status.textContent='Could not release the MIDI connection. Try connecting again.';}
  finally{midiAccess=null;identifying=false;installElement('identify').disabled=false;}
  const next=pendingGuideUpdate;pendingGuideUpdate=null;if(next)location.href=next;
 }
}
installElement('identify').addEventListener('click',()=>identify());
installElement('choose-lite').addEventListener('click',()=>prepareInstall('lite'));
installElement('choose-virtual').addEventListener('click',()=>prepareInstall('virtual'));
installElement('choose-slofo').addEventListener('click',()=>prepareInstall('slofo'));
installElement('install-confirm').addEventListener('change',e=>{installElement('install-button').disabled=!e.target.checked;});
window.addEventListener('pagehide',clean);

installElement("show-reinstall").addEventListener("click",()=>{if(currentSelection?.device?.capabilities?.update==='sysex'){location.href=guideLink(currentSelection.model,currentSelection.device,'&update=1&reinstall=1');}else if(currentSelection)prepareInstall(currentSelection.model,currentSelection.device,true);});

if(typeof location!=="undefined"){const q=new URLSearchParams(location.search);if(q.get("model")==="slofo")prepareInstall("slofo");else if(["lite","virtual"].includes(q.get("model")))prepareInstall(q.get("model"));else if(q.get("connect")==="1")identify();}
