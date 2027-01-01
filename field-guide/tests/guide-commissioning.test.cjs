const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const source = fs.readFileSync(require.resolve('../app.js'), 'utf8');
const context = vm.createContext({BearaminProtocol: require('../protocol.js')});
vm.runInContext(source.slice(0, source.indexOf('let helpAnchor=')), context);

test('only a verified Lite update with pending commissioning shows the diagrams', () => {
  const render = (phase, commissioning, model = 'lite', digest = 'matching') =>
    vm.runInContext(`device = {model:'${model}',uid:'test',build:30,version:'0.2.1.27',
      digest:'${digest}',diagnostics:{commissioning:'${commissioning}'}};
      updateOutcome = ${phase ? "{phase:'"+phase+"',target:{uid:'test',version:'0.2.1.26'},expected:{build:30,version:'0.2.1.27',imageSha256:'matching'}}" : 'null'};
      commissioningGuide()`, context);
  for (const state of [null, 'failed', 'restarting', 'transferring']) {
    assert.equal(render(state, 'range'), '');
  }
  for (const phase of ['passed', 'failed', 'unknown']) assert.equal(render('verified', phase), '');
  assert.equal(render('verified', 'range', 'virtual'), '');
  assert.equal(render('verified', 'range', 'lite', 'wrong'), '');
  const guide = render('verified', 'slew');
  assert.equal(vm.runInContext('updateOutcome.target.version = device.version; commissioningGuide()', context), '');
  assert.equal(guide.match(/<figure>/g).length, 4);
  assert.match(guide, /Range ↓.*Range ↑.*Slew ↓.*Slew ↑/s);
});

test('generic ports require the Lite hardware and UID handshake', () => {
  const port = {name:'ESP32S3_DEV'};
  const identity = {model:'lite', hardware:'bearcv-dual-mcp4728-v1',
    uid:'lite-0123456789ab', protocol:1, version:'0.2.1.27', build:30, capabilities:{}};
  assert.ok(context.midiCandidate(port));
  assert.ok(context.probeIdentity({output:port}, port, identity));
  for (const changed of [{uid:'unknown'}, {model:'virtual'}, {hardware:'other'}]) {
    assert.equal(context.probeIdentity({output:port}, port, {...identity, ...changed}), false);
  }
  assert.equal(context.midiCandidate({name:'ESP32S3_DEV 2'}), false);
});
