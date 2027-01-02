'use strict';
const $=id=>document.getElementById(id), P=BearaminProtocol, clone=v=>JSON.parse(JSON.stringify(v));
const html=v=>String(v).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const names={slofo:'SloFo',lite:'Bearamin Lite',virtual:'Bearamin Virtual',bridge:'T-Dongle Wireless MIDI'};
let page='midi', access, device=null, input=null, output=null, saved=null, draft=null, catalog={products:{}}, installerRelease=null, familyCatalog={products:{}}, busy=false, paused=false, frame=null, lastFrame=0, generation=0, nextRequest=1, toastTimer, updateOutcome=null, bridgePeerThru=null, bridgeRequest=1;
const pending=new Map(), probes=new Map(), bridgePending=new Map();
const keys={channel:[1,16],rate:[1,30],ccX:[0,119],ccY:[0,119],ccZ:[0,119],ccPresence:[0,119],note:[0,127],velocity:[1,127],near:[20,1000],far:[50,1500],hold:[0,1000],cells:[1,64],spankSpeed:[50,2000],spankDepth:[20,500],cooldown:[50,2000],smoothing:[0,500],brightness:[0,100]};
const toggles=['presenceEnabled','spankEnabled','invertX','invertY','invertZ','mirror','displayEnabled','midiFollowsRange'];
function toast(text){$('toast').textContent=text;$('toast').classList.add('show');clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').classList.remove('show'),4500);}
function missingNumber(){return draft && Object.keys(keys).some(key=>draft[key]===null);}
function dirty(){return draft&&JSON.stringify(draft)!==JSON.stringify(saved);}
function action(name,label,kind='subtle',disabled=false){return `<button class="button ${kind}" data-action="${name}" ${disabled?'disabled':''}>${label}</button>`;}
function card(tag,title,body){return `<section class="card"><span class="eyebrow">${tag}</span><h2>${title}</h2>${body}</section>`;}
function value(key){return draft?.[key]??'';}
const settingHelp={
  midiFollowsRange:'Makes MIDI X, Y and Z follow the physical Range knob, narrowing around 64. Fully off holds all three at 64. Default: off; CV always follows Range.',
  channel:'Give your bear a voice: choose the MIDI channel for performance messages. Default: channel 1.',
  rate:'How quickly the pawprints travel: sets how often movement values are sent over MIDI. Default: 30 Hz on Lite; 15 Hz on Virtual.',
  ccX:'Chooses the controller number for left-to-right movement. Default: CC 20.',
  ccY:'Chooses the controller number for up-and-down movement. Default: CC 21.',
  ccZ:'Chooses the controller number for hand depth. Default: CC 22.',
  ccPresence:'Chooses the controller number that signals whether a hand is detected. Default: CC 23.',
  hold:'Keeps Presence active briefly after your hand disappears, reducing flicker. Default: 250 ms.',
  note:'Chooses the MIDI note triggered by a Spank gesture. Default: note 60 (middle C; octave names vary between DAWs).',
  velocity:'Sets how strongly the Spank note plays. Default: 100 out of 127.',
  rotation:'Rotates the sensing field to match how your Bearamin is mounted. Default: 180° on Lite; 0° on Virtual.',
  cells:'Sets how many sensing cells must detect a hand before Presence activates. Default: 4 of 64 cells.',
  near:'The near edge of your patch of forest: sets the closest usable depth. Default: 60 mm.',
  far:'The far edge of your patch of forest: sets the furthest usable depth. Default: 600 mm.',
  spankSpeed:'Sets the minimum speed of a hand moving toward the sensor to trigger Spank. Default: 250 mm/s.',
  spankDepth:'Sets how close your hand must be to trigger Spank. Default: 150 mm. To turn off Spank, set this below Near.',
  cooldown:'Give that swat a moment to settle: sets the shortest wait between Spank triggers, helping prevent double hits. Default: 300 ms.',
  smoothing:'Softens rapid changes in Virtual’s MIDI and VCV movement values. Rack Slew adds further smoothing. Default: 40 ms.',
  mirror:'Flips left and right across the sensing field. Default: on for Lite; off for Virtual.',
  displayEnabled:'Let your bear glow, or dim the den: turns LED feedback on or off. Default: on.',
  brightness:'Sets LED brightness within the device’s limited brightness range. Default: 50%; Max is the allowed brightness cap.',
};
for(const a of ['X','Y','Z']){
  settingHelp['curve'+a]=`Changes how ${a} movement responds: linear is even, gentle softens the response, and steep makes it stronger. Default: linear.`;
  settingHelp['invert'+a]=`Reverses the direction of the ${a} movement values. Default: off.`;
}
function help(key,label){return `<button type="button" class="help-button" data-help="${key}" aria-label="Help for ${html(label)}" aria-describedby="help-${key}">?</button><span id="help-${key}" class="help-copy">${html(settingHelp[key])}</span>`;}
function fieldLabel(key,label){return `<div class="field-label"><label for="f-${key}">${label}</label>${help(key,label)}</div>`;}
function number(key,label){const range=keys[key];return `<div class="field">${fieldLabel(key,label)}<input id="f-${key}" aria-describedby="help-${key}" data-key="${key}" type="number" min="${range[0]}" max="${range[1]}" step="1" value="${html(value(key))}" ${!draft||busy?'disabled':''}></div>`;}
function select(key,label,options){return `<div class="field">${fieldLabel(key,label)}<select id="f-${key}" aria-describedby="help-${key}" data-key="${key}" ${!draft||busy?'disabled':''}>${!draft?'<option value="">—</option>':''}${options.map(([v,t])=>`<option value="${v}" ${String(value(key))===String(v)?'selected':''}>${t}</option>`).join('')}</select></div>`;}
function toggle(key,label){return `<div class="toggle-field"><label class="toggle"><input type="checkbox" aria-describedby="help-${key}" data-key="${key}" ${value(key)===true?'checked':''} ${!draft||busy?'disabled':''}><span></span><div>${label}</div></label>${help(key,label)}</div>`;}
function release(){const family=familyCatalog.products?.[device?.model];if(family&&family.hardware===device.hardware){if(BearaminInstall.midiReady(device,family.midi))return BearaminInstall.validateMidi(family.midi,device.model);return {...family,updateRoute:'usb-install'};}if(device?.model==='lite'&&installerRelease?.hardware?.includes(device.hardware)&&device.capabilities?.update==='sysex'&&BearaminInstall.midiReady(device,installerRelease.midi))return BearaminInstall.validateMidi(installerRelease.midi,'lite');if(device?.model==='lite'&&installerRelease?.hardware?.includes(device.hardware)&&BearaminInstall.usbMidiReconnect(device,installerRelease.midi))return {...installerRelease,updateRoute:'usb-midi-reconnect'};const r=catalog.products?.[device?.model];if(r&&r.hardware?.includes(device.hardware))return r;if(device?.model==='lite'&&!device.capabilities.update&&installerRelease?.hardware?.includes(device.hardware))return {...installerRelease,updateRoute:'usb-install'};return null;}
function sync(){document.querySelector('.live-rail').hidden=['bridge','slofo'].includes(device?.model);
  $('device-name').textContent=device?names[device.model]:'No bear connected';$('transport').textContent=device?(device.transport||'MIDI connected'):'USB MIDI or Bluetooth MIDI';
  $('version-label').textContent=device?`Firmware ${device.version}`:'A cable. A bear. Let’s begin.';$('connection-text').textContent=device?'Connected':'Disconnected';$('connection-dot').style.background=device?'var(--lime)':'var(--muted)';
  $('connect').textContent=device?'Disconnect':'Connect your module ↗';$('connect').disabled=busy;$('save').hidden=device?.model==='slofo';$('revert').hidden=device?.model==='slofo';$('save').disabled=!dirty()||busy||missingNumber();$('revert').disabled=!dirty()||busy;
  $('save-state').textContent=updateOutcome?updateOutcome.message:busy?'Please keep your module connected.':!device?'Say hello to your bear. We’ll read its settings.':!draft?device?.model==='slofo'?'Ready for firmware updates. Musical controls stay on the encoder.':device?.model==='bridge'?'Ready for USB and wireless MIDI.':'Settings could not be read.':missingNumber()?'Enter a value or leave the field to restore it.':dirty()?'Unsaved changes.':'All tucked away. Your settings are saved.';
  $('save-state').classList.toggle('dirty',!!dirty());syncPause();
}
function commissioningGuide() {
  const phase = device?.diagnostics?.commissioning;
  if (updateOutcome?.phase !== 'verified' || device?.model !== 'lite' ||
      device.uid !== updateOutcome.target.uid || device.version !== updateOutcome.expected.version ||
      device.build !== updateOutcome.expected.build || device.version === updateOutcome.target.version ||
      device.digest !== updateOutcome.expected.imageSha256 ||
      !['automatic','red','green','blue','range','slew','save','check'].includes(phase)) return '';
  const diagram = (knob, up) => {
    const rows = [0, 2, 7, 2, 2, 2, 2, 0];
    if (!up) rows.reverse();
    const pixels = rows.map(row => Array.from({length:8}, (_, x) =>
      row & (1 << (knob === 'Range' ? x : 7-x)) ? '■' : '·').join('')).join('\n');
    return `<figure><pre aria-hidden="true">${pixels}</pre><figcaption>${knob} ${up ? '↑' : '↓'}</figcaption></figure>`;
  };
  return `<section class="commissioning"><h3>Finish setting up Lite</h3>
    <p>Wait for the red, green and blue screens. The arrow on the left means Range. The arrow on the right means Slew.</p>
    <div class="commissioning-diagrams">${diagram('Range',false)}${diagram('Range',true)}${diagram('Slew',false)}${diagram('Slew',true)}</div>
    <p>Turn Range fully counterclockwise, slowly clockwise, then slowly back. Repeat with Slew. Pause at each end until the arrow changes. If it stays put, repeat that sweep more slowly.</p>
    <p>A green check means you’re ready to play. If you see a red X, restart Lite and try again.</p></section>`;
}

function slofoUpdateGuide() {
  if (updateOutcome?.phase !== 'verified' || device?.model !== 'slofo' ||
      updateOutcome.target.model !== 'slofo' || device.uid !== updateOutcome.target.uid ||
      device.version !== updateOutcome.expected.version || device.build !== updateOutcome.expected.build ||
      device.version === updateOutcome.target.version) return '';
  return '<p>After a version change, SloFo shows a green check for about three seconds when its memory test passes. If you see it, wait for the waveform before turning or tapping the encoder. The knob works during the check, but the display can hide your selection.</p>';
}

function updateStatusCard(){
  if(!updateOutcome)return '';
  const titles={transferring:'Sending firmware…',restarting:'Firmware sent. Waiting for your module.',verified:'Update verified.',restarted:'Your module is back.',failed:'Update not confirmed.'};
  const recovery=updateOutcome.phase==='failed'?`<p>Keep your module connected via USB. If it still does not answer, <a href="bootsel.html#${html(updateOutcome.target.model)}">follow the USB recovery steps ↗</a>.</p>`:'';
  return card('FIRMWARE UPDATE',titles[updateOutcome.phase],`<p id="update-progress-message" role="status" aria-live="polite">${html(updateOutcome.message)}</p>${recovery}${commissioningGuide()}${slofoUpdateGuide()}`);
}
function firmwarePrompt(){const r=release(),s=['virtual','bridge','slofo'].includes(device?.model)&&r?BearaminInstall.versionState(device.version,r.version):P.updateState(device,r);return device&&s.enabled&&s.label==='Update'?card('FRESH TRACKS','An update is ready.',`<p>Freshen up your ${html(names[device.model])}, then get back to the racket.</p><a class="button primary" href="install.html?connect=1">Update firmware ↗</a>`):'';}
function midiPage(){if(device?.model==='slofo')return firmwarePrompt()+card('SLOW COMPANY','Connected. Take your time.', '<p>Use the encoder on your SloFo to set the pace. Open System to check for firmware updates.</p>');if(device?.model==='bridge'){const enabled=bridgePeerThru?.enabled===true,persistence=bridgePeerThru?.result===2?'<p class="micro">This bridge did not provide a MIDI Thru setting.</p>':bridgePeerThru?.result===1?'<p class="micro">Active now. Saving across restarts has not been confirmed.</p>':bridgePeerThru?'<p class="micro">Tucked away in the bridge configuration.</p>':'<p class="micro">Reading bridge settings…</p>';return firmwarePrompt()+card('YOUR FOREST ACCOMPLICE','Connected. Ready to play.', `<p>Your T-Dongle carries MIDI between USB and your wireless peer. Open your DAW, choose the bridge’s MIDI port, and make something move.</p><div class="toggle-field"><label class="toggle"><input id="bridge-peer-thru" type="checkbox" ${enabled?'checked':''} ${busy||!bridgePeerThru||bridgePeerThru.result===2?'disabled':''}><span></span><div>MIDI Thru between BLE peers</div></label></div><p class="micro">Start with it off: wireless MIDI goes only to USB. On also forwards it to the other connected BLE peers. The bridge never returns data to its ingress link and skips another link only when it can positively identify it as the same device. Enable this only when your instruments do not also soft-thru MIDI.</p>${persistence}`);}
  const rows=['X','Y','Z'].map(a=>`<div class="mapping-row"><b>${a} <span class="micro">${{X:'left / right',Y:'up / down',Z:'depth'}[a]}</span></b><div class="mapping-control"><input aria-label="${a} CC number" aria-describedby="help-cc${a}" data-key="cc${a}" type="number" min="0" max="119" value="${html(value('cc'+a))}" ${!draft||busy?'disabled':''}>${help('cc'+a,a+' CC number')}</div><div class="mapping-control"><select aria-label="${a} response curve" aria-describedby="help-curve${a}" data-key="curve${a}" ${!draft||busy?'disabled':''}>${!draft?'<option>—</option>':''}${['linear','gentle','steep'].map(v=>`<option ${value('curve'+a)===v?'selected':''}>${v}</option>`).join('')}</select>${help('curve'+a,a+' response curve')}</div><div class="mapping-control"><label><input aria-label="Invert ${a}" aria-describedby="help-invert${a}" type="checkbox" data-key="invert${a}" ${value('invert'+a)===true?'checked':''} ${!draft||busy?'disabled':''}> Invert</label>${help('invert'+a,'Invert '+a)}</div></div>`).join('');
  return firmwarePrompt()+`<section class="hero compact"><div><span class="eyebrow">MAKE MOTION YOURS.</span><h1>MIDI &<br><em>gestures.</em></h1><p>${device?html(names[device.model])+' · Choose your voice. Find the feel. Make a lovely racket.':'Bearamin or SloFo: connect your module and let’s follow its tracks.'}</p>${!device?action('connect','Connect your module ↗','primary'):''}</div>${device?.model==='virtual'?'':'<img src="panel.png" alt="Bearamin Lite Eurorack panel">'}</section>`+
  card('GIVE THOSE PAWS A VOICE','MIDI mapping',`<div class="form-grid">${select('channel','MIDI channel',Array.from({length:16},(_,i)=>[i+1,'Channel '+(i+1)]))}${select('rate','Response rate',device?.model==='virtual'?[[15,'15 Hz']]:[[15,'15 Hz'],[30,'30 Hz']])}</div><div class="mapping-head"><span>AXIS</span><span>CC</span><span>FEEL</span><span>DIRECTION</span></div>${rows}${device?.model==='lite'&&device?.capabilities?.midiFollowsRange?toggle('midiFollowsRange','MIDI follows Range'):''}`)+
  card('A WAVE. A SWAT. A LITTLE COMMOTION.','Presence & Spank',`<div class="form-grid">${number('ccPresence','Presence CC')}${number('hold','Release hold (ms)')}</div><div class="form-grid">${number('note','Spank note')}${number('velocity','Velocity')}</div>`)+
  card('ROOM TO ROAM','Gesture settings',`<div class="form-grid">${select('rotation','Orientation',[[0,'0°'],[90,'90°'],[180,'180°'],[270,'270°']])}${number('cells','Minimum sensing cells')}${number('near','Near distance (mm)')}${number('far','Far distance (mm)')}${number('spankSpeed','Spank approach speed (mm/s)')}${number('spankDepth','Spank distance (mm)')}${number('cooldown','Spank retrigger delay (ms)')}${device?.model==='virtual'?number('smoothing','Gesture smoothing (ms)'):''}</div>${toggle('mirror','Mirror left / right')}<p class="micro">${device?.model==='virtual'?'For VCV, install <a href="https://github.com/actuallysparky/Bearamin-VCV/releases/tag/v2.1.3" target="_blank" rel="noopener">Bearamin 2.1.3</a> and Virtual firmware 0.3.0.6 or newer. Saved Field Guide settings apply automatically in new and existing Rack modules. Range and Slew remain in Rack.':'Range and Slew remain on the performance knobs.'}</p>`);
}
function systemPage(){
  const r=release(), state=['virtual','bridge','slofo'].includes(device?.model)&&r?BearaminInstall.versionState(device.version,r.version):P.updateState(device,r);
  const diagnostics=device?.diagnostics;
  const updateControl=r?.updateRoute==='usb-midi-reconnect'?action('reconnect','Connect USB MIDI ↗','primary',busy):r?.updateRoute==='usb-install'&&state.enabled&&!busy?`<a class="button ${state.label==='Update'?'primary':'subtle'}" href="install.html">${state.label}</a>`:action('update',state.label,state.label==='Update'?'primary':'subtle',!state.enabled||busy||!device?.capabilities?.update);
  return `<div class="page-heading"><span class="eyebrow">KNOW YOUR BEAR</span><h1>Under the fur.</h1><p>Fresh tracks, a little light, and the occasional health check. Look after your bear.</p></div>`+
  card('FIRMWARE','Any fresh tracks?',`<div class="definition"><span>On your device</span><b>${device?html(device.version):'Connect to check'}</b></div><div class="definition"><span>Latest available</span><b>${r?html(r.version):device?'No release published yet':'Connect to check'}</b></div><p class="${r&&device&&r.build>device.build?'upgrade-callout':''}">${html(state.message)}</p>${r?.notes?`<p>${html(r.notes)}</p>`:''}<div class="actions">${updateControl}${action('check','Check for updates','subtle',busy)}</div><p class="micro">Keep your module connected via USB while updating.</p>${r?.updateRoute==='usb-midi-reconnect'?'<p class="micro">Firmware updates use USB MIDI. Connect a data USB cable and choose Connect again. Bluetooth MIDI stays available for settings.</p>':device&&!device.capabilities.update?'<p class="micro">Need a paw? <a href="usb-help.html">Follow the MIDI connection steps ↗</a>.</p>':''}`)+
  (device?.capabilities?.ble?card('BLUETOOTH','Let your bear say hello',`<p>Your Bearamin accepts new connections for two minutes after power-on. After that, previously paired devices can reconnect.</p>${action('reset-bonds','Reset Bluetooth pairings','subtle',busy)}<p class="micro">Resetting pairings opens a fresh two-minute connection window.</p>`):'')+
  (device?.capabilities?.display?card('A LITTLE LIGHT','A little glow for your growl',`${toggle('displayEnabled','Enable LED feedback')}<div class="field">${fieldLabel('brightness','Brightness')}<input type="range" aria-describedby="help-brightness" id="f-brightness" data-key="brightness" min="0" max="100" step="1" value="${html(value('brightness'))}" ${!draft||busy?'disabled':''}><div class="range-labels"><span>Min</span><output id="brightness-value">${html(value('brightness'))}%</output><span>Max</span></div></div>`):'')+
  (device?.model==='slofo'?'':card('SIGNAL HEALTH','Diagnostics',device?`<div class="definition"><span>Sensor</span><b>${diagnostics?html(diagnostics.sensor||'Unknown'):'Reading unavailable'}</b></div><div class="definition"><span>Frame rate</span><b>${diagnostics&&Number.isFinite(diagnostics.sensorHz)?html(diagnostics.sensorHz)+' Hz':'—'}</b></div><div class="definition"><span>Tracking</span><b>${lastFrame&&Date.now()-lastFrame<1000?'Receiving':'Waiting for a fresh frame'}</b></div><div class="actions">${action('refresh','Refresh status','subtle',busy)}</div>`:'<p>Connect your module for a look under the fur.</p>'))+
  (!device||device.capabilities.ble?card('IF YOU NEED A HAND','Connect by Bluetooth',`<ol class="steps"><li>Power on Bearamin Lite and turn on Bluetooth on your computer.</li><li>Within two minutes, connect Bearamin in your computer’s Bluetooth MIDI settings.</li><li>Return here, choose Connect, and allow MIDI access.</li></ol><p>On Mac, open Audio MIDI Setup → Window → Show MIDI Studio → Bluetooth, then choose Connect beside Bearamin.</p><p class="micro">Other computers need a Bluetooth MIDI connection tool that makes Bearamin available to Chrome or Edge. Previously paired devices can reconnect later; for a new pairing window, restart your Bearamin or use Reset Bluetooth pairings while connected.</p><p class="micro">Bluetooth is available on Lite; Virtual connects by USB.</p><a class="micro" href="https://support.apple.com/guide/audio-midi-setup/ams33f013765/mac" target="_blank" rel="noopener">Mac Bluetooth MIDI setup instructions ↗</a>`):'')+
  card('IF YOU NEED A HAND','Connect by USB' ,`<p>Plug your Bearamin or SloFo directly into your computer, then choose Connect. If it isn’t answering, <a href="usb-help.html">follow the MIDI connection steps ↗</a>. If it does not appear, try another USB data cable.</p>${device?.model==='virtual'?'<p>Your Virtual updates over USB MIDI. If it isn’t answering, <a href="usb-help.html">follow the MIDI connection steps ↗</a>.</p>':device?.model==='lite'?'<p>Firmware updates use USB MIDI. Connect by USB and choose Update.</p>':''}`);
}
function render(){hideHelp();$('breadcrumb').textContent=`FIELD GUIDE / ${page==='midi'?(device?.model==='slofo'?'YOUR SLOFO':'MIDI & GESTURES'):'SYSTEM'}`;document.querySelectorAll('nav [data-page]').forEach(b=>{if(b.dataset.page==='midi')b.innerHTML='<span>01</span> '+(device?.model==='slofo'?'Your SloFo':'MIDI & gestures');b.dataset.page===page?b.setAttribute('aria-current','page'):b.removeAttribute('aria-current');});$('content').innerHTML=updateStatusCard()+(page==='midi'?midiPage():systemPage());sync();}
function modal(title,body,confirm,label){$('modal-body').innerHTML=`<h2>${title}</h2>${body}${confirm?`<div class="actions">${action(confirm,label,'primary')}</div>`:''}`;$('modal').showModal();}
function previewRate(){
  return device?.capabilities?.fieldRates?.includes(15) ? 15 : 5;
}
function subscribePreview(timeout=8000){
  return request('field.subscribe',{hz:paused ? 0 : previewRate()},timeout);
}
let changingPreview=false;
function syncPause(){
  $('pause').textContent=paused?'▶':'Ⅱ';
  $('pause').setAttribute('aria-label',paused?'Resume live field':'Pause live field');
  $('pause').disabled=busy||changingPreview||!device?.capabilities?.field;
}
function request(op,data={},timeout=8000){if(!device||!output)return Promise.reject(Error('Connect your module first.'));const request=nextRequest++;return new Promise((resolve,reject)=>{const timer=setTimeout(()=>{pending.delete(request);const error=Error('Your module did not respond. Reconnect and try again.');error.code='MIDI_REPLY_TIMEOUT';error.operation=op;reject(error);},timeout);pending.set(request,{resolve,reject,timer,op,uid:device.uid});try{output.send(P.encode({op,request,uid:device.uid,data}));}catch(e){clearTimeout(timer);pending.delete(request);reject(e);}});}
function bridgeMessage(data){const bytes=Array.from(data||[]);if(bytes.length!==10||bytes[0]!==0xf0||bytes[1]!==0x7d||bytes[2]!==0x41||bytes[3]!==0x42||bytes[4]!==3||bytes[5]!==0x22||bytes[9]!==0xf7)return null;if(![0,1].includes(bytes[7])||![0,1,2].includes(bytes[8]))return null;return {request:bytes[6],enabled:bytes[7]===1,result:bytes[8]};}
function bridgeRequestPeerThru(command,enabled){if(!output||device?.model!=='bridge')return Promise.reject(Error('Connect the T-Dongle first.'));const request=bridgeRequest++&0x7f||1;const bytes=command===0x20?[0xf0,0x7d,0x41,0x42,3,command,request,0xf7]:[0xf0,0x7d,0x41,0x42,3,command,request,enabled?1:0,0xf7];return new Promise((resolve,reject)=>{const timer=setTimeout(()=>{bridgePending.delete(request);reject(Error('The bridge did not answer. Reconnect and try again.'));},4000);bridgePending.set(request,{resolve,reject,timer});try{output.send(new Uint8Array(bytes));}catch(e){clearTimeout(timer);bridgePending.delete(request);reject(e);}});}
async function setBridgePeerThru(enabled) {
  try {
    busy = true;
    render();
    const state = await bridgeRequestPeerThru(0x21, enabled);
    if (state.result === 2) {
      toast('The bridge rejected the MIDI Thru change.');
      return;
    }
    bridgePeerThru = state;
    toast(state.result === 1 ? 'MIDI Thru changed. Saving was not confirmed.' : 'MIDI Thru setting saved.');
  } catch (error) {
    toast(error.message);
  } finally {
    busy = false;
    render();
  }
}
function receive(event,port){const bridge=bridgeMessage(event.data);if(bridge&&port===input){const wait=bridgePending.get(bridge.request);if(wait){clearTimeout(wait.timer);bridgePending.delete(bridge.request);wait.resolve(bridge);return;}}const identity=BearaminInstall.familyIdentity(event.data);if(identity?.model==='bridge'){const entry=[...probes.entries()].find(([,p])=>/t-dongle/i.test(p.output.name||''));if(entry){const [id,p]=entry;probes.delete(id);p.resolve({device:{protocol:1,model:'bridge',uid:'port:'+p.output.id,hardware:'lilygo-tdongle-s3',version:identity.version,build:0,transport:'USB MIDI',capabilities:{settings:false,field:false,diagnostics:false,ble:false,display:false,update:false}},input:port,output:p.output});}return;}const msg=P.decode(event.data);if(!msg)return;
  const probe=probes.get(msg.request);if(probe&&(!probe.input||probe.input===port)&&msg.op==='identity'&&probeIdentity(probe,port,msg.data)){clearTimeout(probe.timer);probes.delete(msg.request);probe.resolve({device:msg.data,input:port,output:probe.output});return;}
  if(port!==input||msg.uid!==device?.uid)return;
  const wait=pending.get(msg.request);if(wait){if(msg.op!==wait.op&&msg.op!=='error')return;clearTimeout(wait.timer);pending.delete(msg.request);msg.op==='error'?wait.reject(Error(msg.error||'The device could not apply this change.')):wait.resolve(msg.data);return;}
  if(!paused&&msg.op==='field'&&msg.data&&Array.isArray(msg.data.mm)&&msg.data.mm.length===64&&msg.data.mm.every(v=>v===null||(Number.isFinite(v)&&v>0&&v<=4000))){frame=msg.data;lastFrame=Date.now();paint();}
}
async function disconnect(){
  // Send before clearing the session. A missing reply must never delay teardown.
  if(!['transferring','restarting'].includes(updateOutcome?.phase) && device?.capabilities?.field && output?.state!=='disconnected'){
    request('field.subscribe',{hz:0},1000).catch(()=>{});
  }
  paused=false;
  changingPreview=false;
  generation++;
  for(const q of pending.values()){clearTimeout(q.timer);const error=Error('Device disconnected.');error.code='MIDI_DISCONNECTED';error.operation=q.op;q.reject(error);}pending.clear();for(const q of bridgePending.values()){clearTimeout(q.timer);q.reject(Error('Device disconnected.'));}bridgePending.clear();bridgePeerThru=null;device=null;input=null;output=null;saved=null;draft=null;frame=null;lastFrame=0;render();paint();if(access)for(const port of access.inputs.values())port.onmidimessage=null;}
async function disconnectToHome(){if(busy)return;await disconnect();location.href=new URL('./',location.href).href;}
function midiCandidate(port) {
  return /bearamin|slofo/i.test(port.name || '') || /^ESP32S3_DEV$/i.test(port.name || '');
}

function probeIdentity(probe, port, identity) {
  if (!P.validIdentity(identity)) return false;
  const generic = [probe.output, port].some(p => /^ESP32S3_DEV$/i.test(p.name || ''));
  return !generic || (identity.model === 'lite' && identity.hardware === 'bearcv-dual-mcp4728-v1'
    && /^lite-[a-f0-9]{12}$/i.test(identity.uid));
}

function probePort(port,timeout,expectedInput=null){
  const id=nextRequest++;
  return new Promise(resolve=>{
    const probe={resolve,output:port,input:expectedInput};
    probes.set(id,probe);
    probe.timer=setTimeout(()=>{if(probes.delete(id))resolve(null);},timeout);
    try{
      port.send(P.encode({op:'identity',request:id,data:{protocol:1}}));
      if(/t-dongle/i.test(port.name||''))port.send(new Uint8Array([0xf0,0x7e,0x7f,6,1,0xf7]));
    }catch{clearTimeout(probe.timer);probes.delete(id);resolve(null);}
  });
}
async function discoverMidiDevices(midi,timeout=8000,selectedPort=null){
  const inputs=[...midi.inputs.values()].filter(p=>p.state!=='disconnected'&&(selectedPort||midiCandidate(p)));
  const outputs=[...midi.outputs.values()].filter(p=>p.state!=='disconnected'&&(selectedPort?p.id===selectedPort:midiCandidate(p)));
  if(!inputs.length||!outputs.length)return [];
  const opened=await Promise.all(inputs.map(async p=>{try{await p.open();p.onmidimessage=e=>receive(e,p);return p;}catch{return null;}}));
  if(!opened.some(Boolean))return [];
  const found=await Promise.all(outputs.map(async port=>{
    try{await port.open();}catch{return null;}
    const retry=selectedPort||/bearamin virtual|bearamin midi/i.test(port.name||'');
    const reply=await probePort(port,retry?Math.min(timeout,1500):timeout);
    return reply||(retry?probePort(port,Math.min(timeout,3000)):null);
  }));
  const unique=new Map();for(const d of found.filter(Boolean)){const old=unique.get(d.device.uid);if(!old||/usb/i.test(d.device.transport||''))unique.set(d.device.uid,d);}
  return [...unique.values()];
}
function identicalReinstall(target,expected){return target.version===expected.version&&target.build===(target.model==='virtual'?0:expected.build);}
function observeUpdateDisconnect(event){
  if(!updateOutcome||!['transferring','restarting','failed'].includes(updateOutcome.phase))return;
  const ports=[updateOutcome.originalInput,updateOutcome.originalOutput];
  if(ports.some(port=>port&&(port.state==='disconnected'||event?.port?.id===port.id&&event?.port?.state==='disconnected')))updateOutcome.disconnected=true;
}
function watchMidiState(){if(access)access.onstatechange=event=>{observeUpdateDisconnect(event);if(device&&(input?.state==='disconnected'||output?.state==='disconnected'))disconnect();};}
const updateDelay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function confirmMidiUpdate(target,expected,{requireObservedRestart=false}={}){
  const token=generation;
  if(!access)access=await navigator.requestMIDIAccess({sysex:true});
  // Finish acknowledges a verified staging commit, not a successful application boot.
  // Give the device time to leave its old USB session before probing fresh endpoints.
  const requireRestart=requireObservedRestart||identicalReinstall(target,expected);
  const deadline=Date.now()+45000;
  await updateDelay(1500);
  while(Date.now()<deadline){
    if(token!==generation)throw Error('The update check was interrupted. Reconnect to confirm your firmware.');
    observeUpdateDisconnect();
    const selectedPort=target.model==='virtual'&&location.search?new URLSearchParams(location.search).get('port'):null;
    const found=await discoverMidiDevices(access,1500,selectedPort);
    const same=found.find(d=>d.device.uid===target.uid);
    if(same){
      // A stale response from the old app can arrive before USB disconnects.
      // Only the requested UID/model/hardware and expected release can succeed.
      if(same.device.model!==target.model||same.device.hardware!==target.hardware)throw Error('A different module answered. Reconnect the module you updated.');
      if(same.device.version===expected.version&&same.device.build===(target.model==='virtual'?0:expected.build)){
        BearaminInstall.verifyUpdatedIdentity(same.device,target,expected);
        if(target.model==='lite'&&same.device.digest!==expected.imageSha256)throw Error('The installed firmware digest does not match the release.');
        if(!requireRestart||updateOutcome?.disconnected)return same;
      }
    }
    await updateDelay(500);
  }
  if(requireRestart&&!updateOutcome?.disconnected)throw Error('The module did not disconnect and return after its firmware was sent. The reinstall has not been confirmed.');
  throw Error(`Firmware was sent, but ${names[target.model]} has not returned with ${expected.version}. The update has not been confirmed.`);
}
function matchingDevices(devices,query){
  const model=query.get('model'),uid=query.get('uid');
  if(uid&&!model)throw Error('The previously selected module could not be identified.');
  if(!model)return devices;
  if(!Object.hasOwn(names,model))throw Error('Unknown module selection.');
  const matches=devices.filter(d=>d.device.model===model&&(!uid||d.device.uid===uid));
  if(!matches.length)throw Error(uid?'The selected module did not answer. Reconnect that module to continue.':'The requested module did not answer. Connect it to continue.');
  return matches;
}
async function connect(){if(device){if(dirty()){modal('Discard unsaved changes?','<p>Disconnecting will discard the changes you have not saved.</p>','disconnect-confirm','Disconnect');return;}return disconnectToHome();}
  if(!window.isSecureContext)return toast('Open Field Guide using HTTPS to connect.');
  if(!navigator.requestMIDIAccess)return toast('Use Chrome or Edge on a computer with MIDI support.');
  busy=true;sync();const token=++generation;
  try{access=await navigator.requestMIDIAccess({sysex:true});if(token!==generation)return;
    watchMidiState();
    const query=new URLSearchParams(location.search);
    const selectedPort=query.get('model')==='virtual'&&query.get('uid')?query.get('port'):null;
    const discovered=await discoverMidiDevices(access,8000,selectedPort);
    if(token!==generation)return;
    if(!discovered.length){
      if(!selectedPort&&[...access.outputs.values()].some(port=>!midiCandidate(port))){
        modal('Choose a MIDI port','<p>For Bearamin Virtual, select its USB MIDI port on the <a href="install.html?connect=1">install page</a>.</p>');
        return;
      }
      throw Error('Your module didn’t answer. Return to the install page to choose a MIDI port or retry.');
    }
    // Honor the exact discovery selection handed off from the installer.
    // Multiple matching physical devices still require explicit selection.
    const devices=matchingDevices(discovered,query);
    if(devices.length>1){modal('Choose your module',devices.map((d,i)=>`<p>${action('choose-'+i,html(names[d.device.model])+' · '+html(d.output.name||'MIDI')+' · '+html(d.device.uid))}</p>`));devices.forEach((d,i)=>actions['choose-'+i]=async()=>{$('modal').close();await attach(d);});}
    else await attach(devices[0]);
  }catch(e){toast(e.name==='SecurityError'||e.name==='NotAllowedError'?'Allow MIDI access to connect your module.':e.message);}finally{busy=false;render();}
}
async function attach(found,{afterUpdate=false}={}){paused=false;device=found.device;input=found.input;output=found.output;
  if(updateOutcome?.phase==='failed'&&device.uid===updateOutcome.target.uid&&(!identicalReinstall(updateOutcome.target,updateOutcome.expected)||updateOutcome.committed&&updateOutcome.disconnected)){try{BearaminInstall.verifyUpdatedIdentity(device,updateOutcome.target,updateOutcome.expected);updateOutcome.phase='verified';updateOutcome.message=`Update verified. ${names[device.model]} is running ${device.version}.`;}catch{}}
  if(['verified','restarted'].includes(updateOutcome?.phase)&&device.uid!==updateOutcome.target.uid)updateOutcome=null;
render();if(device.model==='bridge'){try{bridgePeerThru=await bridgeRequestPeerThru(0x20);}catch(e){toast(e.message);}render();return;}if(!device.capabilities.settings){render();if(!afterUpdate&&new URLSearchParams(location.search).get('update')==='1'){await loadCatalog();if(new URLSearchParams(location.search).get('reinstall')==='1'||release()?.version!==device.version)await update();}return;}try{const response=await request('settings.read');validate(response.settings);saved=clone(response.settings);draft=clone(saved);device.settingsRevision=response.revision;if(device.capabilities.diagnostics)device.diagnostics=await request('diagnostics.read');if(device.capabilities.field)await subscribePreview();}catch(e){toast(e.message);}render();if(!afterUpdate&&new URLSearchParams(location.search).get('update')==='1'){await loadCatalog();if(new URLSearchParams(location.search).get('reinstall')==='1'||release()?.version!==device.version)await update();}}
function validate(settings){if(!settings||typeof settings!=='object'||Array.isArray(settings))throw Error('Settings could not be read.');for(const [key,[lo,hi]]of Object.entries(keys)){if(key==='brightness'&&!device?.capabilities?.display)continue;if(key==='smoothing'&&device?.model!=='virtual')continue;if(!Number.isInteger(settings[key])||settings[key]<lo||settings[key]>hi)throw Error('Check '+key+'.');}for(const key of toggles){if(key==='midiFollowsRange'&&!(device?.model==='lite'&&device?.capabilities?.midiFollowsRange))continue;if(key==='displayEnabled'&&!device?.capabilities?.display)continue;if(typeof settings[key]!=='boolean')throw Error('Check '+key+'.');}for(const a of ['X','Y','Z'])if(!['linear','gentle','steep'].includes(settings['curve'+a]))throw Error('Choose a response curve.');if(!['0','90','180','270'].includes(String(settings.rotation)))throw Error('Choose an orientation.');if(settings.near>=settings.far)throw Error('Near distance must be less than far distance.');const ccs=[settings.ccX,settings.ccY,settings.ccZ,...(settings.presenceEnabled?[settings.ccPresence]:[])];if(new Set(ccs).size!==ccs.length)throw Error('Use a different CC for each signal.');if(![15,30].includes(settings.rate)||(device?.model==='virtual'&&settings.rate!==15))throw Error('Choose a supported response rate.');}
async function verifyVirtualBeforeWrite(target){
  if(target.model!=='virtual')return;
  const selectedInput=input,selectedOutput=output;
  const reply=await probePort(selectedOutput,3000,selectedInput);
  if(!reply||input!==selectedInput||output!==selectedOutput||
     selectedInput.state==='disconnected'||selectedOutput.state==='disconnected'||
     reply.device.uid!==target.uid||reply.device.model!==target.model||reply.device.hardware!==target.hardware){
    throw Error('Could not confirm your Bearamin Virtual. Reconnect before trying again.');
  }
  updateBound(target);
}
async function save(){if(missingNumber())return;try{validate(draft);busy=true;sync();await verifyVirtualBeforeWrite(device);await request('settings.write',{revision:device.settingsRevision,settings:draft});const response=await request('settings.read');validate(response.settings);if(JSON.stringify(Object.entries(response.settings).sort())!==JSON.stringify(Object.entries(draft).sort()))throw Error('Settings readback did not match. Reconnect before saving again.');saved=clone(response.settings);draft=clone(saved);device.settingsRevision=response.revision;toast('Settings saved.');}catch(e){toast(e.message);}finally{busy=false;render();}}
async function loadCatalog(){try{const response=await fetch('installer/family.json',{cache:'no-store'});if(!response.ok)throw Error();const v=await response.json();if(v.schema!==1||!v.products)throw Error();for(const [model,release]of Object.entries(v.products))BearaminInstall.validateFamily(release,model);familyCatalog=v;}catch{familyCatalog={products:{}};}try{const response=await fetch('installer/release.json',{cache:'no-store'});installerRelease=response.ok?BearaminInstall.validate(await response.json()):null;}catch{installerRelease=null;}try{const response=await fetch('firmware/latest.json',{cache:'no-store'});if(!response.ok)throw Error();const data=await response.json();if(data.schema!==1||!data.products||typeof data.products!=='object'||Array.isArray(data.products))throw Error();for(const r of Object.values(data.products)){if(!Number.isSafeInteger(r.build)||r.build<0||!Number.isSafeInteger(r.size)||r.size<=0||r.size>4*1024*1024||!Array.isArray(r.hardware)||!r.hardware.every(v=>typeof v==='string')||typeof r.version!=='string'||typeof r.url!=='string'||!/^([a-f0-9]{64})$/.test(r.sha256)||!/^([a-f0-9]{64})$/.test(r.imageSha256))throw Error();}catalog=data;}catch{catalog={products:{}};toast('Could not check for updates. Try again.');}render();}
async function update(){const r=release(),state=['virtual','bridge','slofo'].includes(device?.model)&&r?BearaminInstall.versionState(device.version,r.version):P.updateState(device,r);if(!state.enabled||!device.capabilities.update)return;if(dirty())return toast('Save or revert your settings first.');modal(state.label+' firmware?',`<p>A brief paws in the performance. Keep your module connected via USB until the update is finished.</p><p>Installing ${html(r.version)}.</p>`,'update-confirm',state.label);}
function confirmUpdateMessage(){$('save-state').textContent=updateOutcome.message;const message=$('update-progress-message');if(message)message.textContent=updateOutcome.message;}
function updateBound(target){if(device?.uid!==target.uid||device?.model!==target.model||device?.hardware!==target.hardware)throw Error('Update connection lost. Reconnect to check the device.');}
// Lite ABI1 explicitly accepts one exact duplicate of the immediately preceding
// 256-byte chunk. Retry only a missing acknowledgement, never a rejected chunk,
// another device, an unknown operation, or the irreversible finish command.
function liteUpdateConnection(target){updateBound(target);if(input!==updateOutcome.originalInput||output!==updateOutcome.originalOutput||input?.state==='disconnected'||output?.state==='disconnected')throw Error('Update connection lost. Reconnect to check the device.');}
function liteStage(stage,message){updateOutcome.stage=stage;updateOutcome.message=message;confirmUpdateMessage();}
// Old and current Lite USB MIDI updaters require a responsive, safely
// writable carrier DAC before opening the inactive firmware slot. An
// unassembled Matrix cannot satisfy that device-side guard.
async function liteDacPreflight(target){
  liteUpdateConnection(target);
  liteStage('preflight','Checking the connected Bearamin Lite carrier before opening the update slot.');
  const guidance='Use the assembled Bearamin Lite with Eurorack power disconnected and a USB data cable, or follow USB recovery for a standalone Matrix.';
  let status;
  try{status=await request('diagnostics.read',{},8000);liteUpdateConnection(target);}
  catch(error){throw Error(`Could not confirm the carrier DAC readiness. ${guidance} ${error.message}`);}
  if(status?.dacReady!==true){
    const reason=status?.dacReady===false?'The carrier DACs are not ready; a standalone Matrix needs the assembled carrier for USB MIDI updates.':'The module did not provide an unambiguous DAC-ready status.';
    throw Error(`${reason} ${guidance}`);
  }
}

async function liteChunk(target,offset,sequence,bytes){
  const payload=P.liteChunkPayload(target,offset,sequence,bytes);
  for(let attempt=0;attempt<3;attempt++){
    liteUpdateConnection(target);
    try{
      const ack=await request('update.chunk',payload,6000);
      liteUpdateConnection(target);
      if(ack?.offset!==offset+bytes.length||ack?.sequence!==sequence)throw Error('The module acknowledged a different firmware offset or chunk.');
      return;
    }catch(error){
      if(error.code!=='MIDI_REPLY_TIMEOUT'||attempt===2)throw error;
      liteUpdateConnection(target);
      liteStage('chunk',`Waiting for chunk ${sequence+1}; retrying the same bytes (${attempt+1}/2), ${updateOutcome.bytesAcked} bytes confirmed.`);
      await updateDelay(100);
    }
  }
}
async function install(){const target=clone(device),r=release();let committed=false,liteBeginSent=false,liteFinishSent=false,finishSent=false,virtualBeginSent=false;$('modal').close();busy=true;
  if(target.capabilities.update==='sysex')updateOutcome={phase:'transferring',target,expected:r,originalInput:input,originalOutput:output,disconnected:false,committed:false,bytesAcked:0,message:'Sending firmware. Keep your module connected via USB.'};
  watchMidiState();
  render();try{
    const url=new URL(r.url,location.href);if(url.origin!==location.origin||!(url.pathname.startsWith(new URL('firmware/',location.href).pathname)||BearaminInstall.midiReady(target,r)&&url.pathname===new URL(BearaminInstall.midiModels[target.model].url,location.href).pathname))throw Error('The firmware release address is invalid.');
    const response=await fetch(url,{cache:'no-store'});if(!response.ok)throw Error('Could not download firmware. Try again.');const bytes=new Uint8Array(await response.arrayBuffer());if(bytes.length!==r.size||bytes.length>4*1024*1024)throw Error('Firmware download is incomplete.');const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),v=>v.toString(16).padStart(2,'0')).join('');if(hash!==r.sha256)throw Error('Firmware download could not be verified.');
    updateBound(target);
    await verifyVirtualBeforeWrite(target);
    if(target.capabilities.update==='uf2'){
      await request('update.bootsel',{build:r.build,sha256:r.sha256});const url=URL.createObjectURL(new Blob([bytes],{type:'application/octet-stream'}));const link=document.createElement('a');link.href=url;link.download='Bearamin-Virtual.uf2';link.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
      await disconnect();modal('Finish your update','<ol class="steps"><li>Open the RPI-RP2 drive that appears on your computer.</li><li>Copy Bearamin-Virtual.uf2 from your downloads onto that drive.</li><li>Wait for your Bearamin to restart, then choose Connect.</li></ol>');
    }else if(target.capabilities.update==='sysex'){
      if(!BearaminInstall.midiReady(target,r))throw Error('We couldn’t start the MIDI update. Follow the MIDI connection help and try again.');
      const lite=target.model==='lite';
      if(lite){liteUpdateConnection(target);updateOutcome.bytesAcked=0;await liteDacPreflight(target);liteUpdateConnection(target);liteStage('begin','Preparing the inactive firmware slot. Keep your module connected via USB.');liteBeginSent=true;}
      if(target.model==='virtual')virtualBeginSent=true;
      const begin=await request('update.begin',{release:r},15000),chunkSize=256;
      if(begin?.chunkSize!==256||begin.offset!==0)throw Error('The update size or initial offset was not confirmed.');
      for(let offset=0,sequence=0;offset<bytes.length;offset+=chunkSize,sequence++){
        updateBound(target);
        if(lite){liteStage('chunk',`Sending firmware… ${Math.floor(offset/bytes.length*100)}% (chunk ${sequence+1}/${Math.ceil(bytes.length/chunkSize)})`);await liteChunk(target,offset,sequence,bytes.slice(offset,offset+chunkSize));updateOutcome.bytesAcked=Math.min(bytes.length,offset+chunkSize);}
        else {const ack=await request('update.chunk',{sequence,offset,bytes:Array.from(bytes.slice(offset,offset+chunkSize))},6000);
          const next=Math.min(bytes.length,offset+chunkSize);
          if(ack?.offset!==next)throw Error('The next firmware offset was not confirmed.');
          updateOutcome.bytesAcked=next;
        }
        updateOutcome.message=`Sending firmware… ${Math.floor(Math.min(bytes.length,offset+chunkSize)/bytes.length*100)}%`;confirmUpdateMessage();
      }
      updateBound(target);
      if(lite){liteUpdateConnection(target);liteStage('finish','All bytes acknowledged. Verifying and committing the inactive firmware slot.');liteFinishSent=true;}
      finishSent=true;if(!lite){updateOutcome.message='All bytes acknowledged. Verifying firmware and waiting for restart.';confirmUpdateMessage();}
      let finished;
      try{finished=await request('update.finish',{sha256:r.sha256},15000);}catch(error){
        // A lost finish acknowledgement is not proof of failure: the device may
        // already have committed. Do not send abort, begin, or finish again.
        const lost=['MIDI_REPLY_TIMEOUT','MIDI_DISCONNECTED'].includes(error.code);
        if(!lost||!['lite','virtual','slofo'].includes(target.model)||updateOutcome.bytesAcked!==bytes.length)throw error;
        if(lite&&identicalReinstall(target,r))throw error;
        updateOutcome.phase='restarting';updateOutcome.message='Firmware sent. Waiting for your module to restart and report its installed firmware.';
        await disconnect();const found=await confirmMidiUpdate(target,r,{requireObservedRestart:true});await attach(found,{afterUpdate:true});
        if(identicalReinstall(target,r)){
          // Legacy SloFO and Virtual do not report a commit digest. After a lost finish ACK
          // same-version identity and USB restart prove health, not the flash commit.
          updateOutcome.phase='restarted';updateOutcome.message=`${names[device.model]} restarted normally on ${device.version}. All firmware bytes were received; the final reinstall confirmation was not returned. No recovery is needed while the module is responding normally.`;
        }else{updateOutcome.phase='verified';updateOutcome.message=`Update verified. ${names[device.model]} is running ${device.version}.`;}
        toast(updateOutcome.message);return;
      }
      if(finished?.ok!==true)throw Error('The module did not confirm its firmware staging commit. Do not retry until the installed firmware has been checked.');
      committed=true;updateOutcome.committed=true;
      updateOutcome.phase='restarting';updateOutcome.message=`Firmware sent. Waiting for ${names[target.model]} to restart and report ${r.version}.`;
      await disconnect();
      const found=await confirmMidiUpdate(target,r);await attach(found,{afterUpdate:true});
      updateOutcome.phase='verified';updateOutcome.message=`Update verified. ${names[target.model]} is running ${r.version}.`;toast(updateOutcome.message);
    }else throw Error('This update method is not supported.');
  }catch(e){
    let message=e.message;
    if(target.model==='lite'&&target.capabilities.update==='sysex'){
      const stage=updateOutcome?.stage||'download',ack=updateOutcome?.bytesAcked||0;
      message=`${stage==='preflight'?'Carrier safety preflight':stage==='begin'?'Preparing the update':stage==='chunk'?`Transfer at ${ack.toLocaleString()} of ${r.size.toLocaleString()} bytes confirmed`:stage==='finish'?'Final firmware verification':'Firmware download'}: ${e.message}`;
      if(liteFinishSent&&!committed)message+=' The commit could be complete; reconnect to check the installed version before retrying.';
      else if(liteBeginSent&&!committed){
        try{liteUpdateConnection(target);const abort=await request('update.abort',{},3000);if(abort?.ok!==true)throw Error('Abort was not confirmed.');
          // update.begin clears preview leases on Lite. Restore only after an
          // acknowledged abort; a missing abort response does not prove safety.
          if(target.capabilities.field)await subscribePreview(3000).catch(()=>{});
          message+=' Transfer cancelled safely.';
        }catch{message+=' Transfer cancellation was not confirmed; reconnect to check the module.';}
      }
    }else if(!committed&&!finishSent&&device?.uid===target.uid&&(target.model!=='virtual'||virtualBeginSent))await request('update.abort',{},3000).catch(()=>{});
    if(updateOutcome){updateOutcome.phase='failed';updateOutcome.message=message;}toast(message);
  }finally{busy=false;render();}}
const actions={connect,reconnect:async()=>{await disconnect();await connect();},check:loadCatalog,update,'update-confirm':install,'disconnect-confirm':()=>{$('modal').close();return disconnectToHome();},
  refresh:async()=>{try{device.diagnostics=await request('diagnostics.read');render();}catch(e){toast(e.message);}},
  'reset-bonds':()=>modal('Reset Bluetooth pairings?','<p>This forgets every paired device and ends your current Field Guide session. Your Bearamin will accept new pairings for two minutes right away.</p><p>Your saved musical settings stay unchanged.</p>','reset-confirm','Reset pairings'),
  'reset-confirm':async()=>{try{await request('bluetooth.reset');$('modal').close();await disconnect();toast('Pairings reset. Reconnect Bluetooth MIDI within two minutes.');}catch(e){toast(e.message);}}
};
let helpAnchor=null, pinnedHelp=false;
function hideHelp(){const tip=$('setting-tooltip');if(tip)tip.hidden=true;helpAnchor=null;pinnedHelp=false;}
function showHelp(button,pin=false){const tip=$('setting-tooltip');helpAnchor=button;pinnedHelp=pin;tip.textContent=settingHelp[button.dataset.help];tip.hidden=false;const box=button.getBoundingClientRect(),bounds=tip.getBoundingClientRect();tip.style.left=Math.max(12,Math.min(box.right-bounds.width,window.innerWidth-bounds.width-12))+'px';tip.style.top=(box.bottom+bounds.height+16<window.innerHeight?box.bottom+8:Math.max(12,box.top-bounds.height-8))+'px';}
document.addEventListener('pointerover',e=>{const b=e.target.closest('[data-help]');if(b&&!pinnedHelp)showHelp(b);});
document.addEventListener('pointerout',e=>{const b=e.target.closest('[data-help]');if(b===helpAnchor&&!pinnedHelp&&document.activeElement!==b)hideHelp();});
document.addEventListener('focusin',e=>{const b=e.target.closest('[data-help]');if(b)showHelp(b);else hideHelp();});
document.addEventListener('click',e=>{const b=e.target.closest('[data-help]');if(b){if(helpAnchor===b&&pinnedHelp)hideHelp();else showHelp(b,true);}else hideHelp();});
document.addEventListener('keydown',e=>{if(e.key==='Escape')hideHelp();});
window.addEventListener('resize',hideHelp);window.addEventListener('scroll',hideHelp,true);
document.addEventListener('click',e=>{const nav=e.target.closest('[data-page]');if(nav&&!busy){page=nav.dataset.page;render();}const b=e.target.closest('[data-action]');if(b&&!b.disabled&&!busy&&actions[b.dataset.action])actions[b.dataset.action]();});
$('content').addEventListener('input',e=>{
  if(!draft||busy)return;
  const field=e.target, key=field.dataset.key;
  if(!key)return;
  if(field.type==='checkbox')draft[key]=field.checked;
  else if(['number','range'].includes(field.type)||['channel','rate'].includes(key)){
    draft[key]=field.value===''?null:Number(field.value);
  }else draft[key]=field.value;
  if(key==='brightness')$('brightness-value').textContent=field.value+'%';
  sync();
});
$('content').addEventListener('focusout',e=>{
  const field=e.target, key=field.dataset.key;
  if(field.type!=='number'||!draft||draft[key]!==null)return;
  draft[key]=saved[key];
  field.value=String(saved[key]);
  sync();
});
$('content').addEventListener('change',e=>{if(e.target.id==='bridge-peer-thru'&&!busy)setBridgePeerThru(e.target.checked);});
$('connect').addEventListener('click',connect);$('save').addEventListener('click',save);$('revert').addEventListener('click',()=>{draft=clone(saved);render();});$('close-modal').addEventListener('click',()=>$('modal').close());document.querySelector('.brand').addEventListener('click',e=>{if(busy)e.preventDefault();});
$('pause').addEventListener('click',async()=>{
  if(busy||changingPreview||!device?.capabilities?.field)return;
  changingPreview=true;
  const session=generation;
  paused=!paused;
  if(!paused){frame=null;lastFrame=0;}
  syncPause();
  paint();
  try{await subscribePreview(3000);}
  catch(error){
    if(session!==generation)return;
    paused=!paused;
    paint();
    toast(error.message);
  }finally{
    if(session===generation){
      changingPreview=false;
      syncPause();
    }
  }
});
function previewStrength(mm,range){
  const near=range?.near,far=range?.far;
  if(!Number.isInteger(mm)||mm<=0||!Number.isInteger(near)||!Number.isInteger(far)||near<20||near>1000||far<50||far>1500||near>=far||mm>far)return null;
  return Math.max(0,Math.min(1,(far-mm)/(far-near)));
}
function paint(){const ctx=$('matrix').getContext('2d'),fresh=device&&frame&&(paused||Date.now()-lastFrame<1000);ctx.fillStyle='#081710';ctx.fillRect(0,0,320,320);for(let i=0;i<64;i++){const v=fresh?frame.mm[i]:null;const strength=previewStrength(v,Number.isInteger(frame?.near)&&Number.isInteger(frame?.far)?frame:saved);ctx.fillStyle=strength===null?'#0b1c14':`rgb(${20+Math.round(24*strength)},${53+Math.round(155*strength)},${38+Math.round(175*strength)})`;ctx.beginPath();ctx.roundRect(i%8*40+3,Math.floor(i/8)*40+3,34,34,5);ctx.fill();}for(const a of ['x','y','z']){const v=fresh&&Number.isInteger(frame[a])&&frame[a]>=0&&frame[a]<=127?frame[a]:null;$('value-'+a).textContent=v??'—';$('bar-'+a).style.width=(v===null?0:v/127*100)+'%';}$('presence').textContent=fresh&&frame.presence?'● PRESENCE':'○ PRESENCE';$('spank').textContent=fresh&&frame.spank?'● SPANK':'○ SPANK';$('monitor-state').textContent=!device?'Connect, then wave a paw. Your field will appear here.':!device.capabilities.field?'Field preview is unavailable on this firmware.':paused?'Live field paused.':fresh?'Your paws, as seen by your bear.':'Waiting for fresh pawprints.';}
render();paint();loadCatalog();setInterval(()=>{if(!paused)paint();},200);


if(new URLSearchParams(location.search).get("connect")==="1")connect();


// Renew the optional preview lease only while this editor owns a connected session.
setInterval(()=>{if(device?.capabilities?.field&&!busy&&!paused&&!changingPreview)subscribePreview().catch(()=>{});},60000);
