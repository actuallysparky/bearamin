#pragma once
#include "lite_preview.h"
#include "lite_sensor_recovery.h"
#include "lite_update_esp.h"
#include "lite_update_wire.h"
#include "lite_commission_esp.h"
#include "lite_ble_admission.h"
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
#include "../common/lite_sensor_handoff.h"
#endif
namespace lite_runtime {
using lite::Settings;
USBMIDI midi("Bearamin Lite");
lite_update::Session<LiteOtaBackend> midiUpdater;
bool otaPendingVerification=false;uint32_t otaBootAt=0;
Settings config;
Preferences preferences;
uint32_t revision=0;
char uid[32]={},digest[65]={};
bearfield::DepthFrame8x8 lastCanonical={};
uint32_t lastMidiMs=0,frameCount=0,resetAfterMs=0,rateEpoch=0,rateFrames=0;
float measuredHz=0;
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
lite_sensor::Handoff<VL53L7CX_ResultsData> sensorHandoff;
TaskHandle_t sensorReaderTask=nullptr;
bool initializingSensor=false;
uint32_t sensorResultsDiscarded=0;
void sensorReader(void*){
  for(;;){
    ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
    if(sensorHandoff.state()!=lite_sensor::State::Reading)continue;
    // The main task cannot touch Wire/matrixSensor until complete publishes.
    const bool ok=initializingSensor ? beginSensor(true)
        : matrixSensor.getRangingData(&sensorHandoff.readerData());
    sensorHandoff.complete(ok,uint64_t(esp_timer_get_time()));
  }
}
bool beginSensorReader(){
  if(sensorReaderTask)return true;
  const bool ok=xTaskCreatePinnedToCore(sensorReader,"lite-sensor",8192,nullptr,1,&sensorReaderTask,0)==pdPASS;
  LITE_BOOT_NOTE(SensorWorker,ok?8192:0,ok?1:2);
  return ok;
}
#endif
std::atomic<uint32_t> pairStart{0},bleEpoch{1};
std::atomic<uint16_t> bleHandle{BLE_HS_CONN_HANDLE_NONE},bleMtu{23};
std::atomic<bool> bleSecure{false},bleSubscribed{false},admittedBond{false},advDirty{false},rxOverflow{false};
lite_ble::BondSnapshot<NimBLEAddress> preconnectionBonds;
#ifdef LITE_BLE_LINK_DIAGNOSTICS
std::atomic<uint32_t> bleConnections{0},bleDisconnections{0},bleAuthentications{0},bleSubscriptions{0},bleWrites{0},bleAcceptedWrites{0};
std::atomic<int> bleLastDisconnect{0},bleSecurityStartRc{0};
uint32_t bleDecodedRequests=0;
#endif
NimBLEServer* server=nullptr;
NimBLECharacteristic* characteristic=nullptr;
QueueHandle_t bleRx=nullptr;
struct RxChunk{uint32_t epoch;uint16_t n;uint8_t bytes[244];};
struct Endpoint:lite::PerformanceState {
  lite::Decoder decoder;
#ifdef LITE_BLE_SYSEX_FIX_EXPERIMENT
  lite_ble::SysExReceiver bleWireDecoder;
#endif
  uint8_t reply[lite::kMaxWire]={};size_t length=0,offset=0;
  lite::PreviewLease preview;
  bool replyIsPreview=false;uint32_t previewSequence=0,previewSent=0,previewDropped=0;
  uint32_t epoch=0;
  void clear(){decoder.reset();
#ifdef LITE_BLE_SYSEX_FIX_EXPERIMENT
    bleWireDecoder.reset();
#endif
    length=offset=0;events.clear();noteHeld=presence=panic=false;panicMask=0;preview={};replyIsPreview=false;for(auto&v:sent)v=255;}
};
Endpoint usb,ble;
using lite::writeSettings;using lite::readSettings;
using lite::Record;
bool readRecord(const char*key,Record&r){
  return preferences.getBytesLength(key)==sizeof(r)&&
      preferences.getBytes(key,&r,sizeof(r))==sizeof(r)&&lite::readStoredRecord(r);
}
bool persist(const Settings&s){
  if(revision==UINT32_MAX)return false;
  Record r={};r.magic=0x42414c54;r.schema=2;r.generation=revision+1;r.settings=s;r.crc=lite::crc32(reinterpret_cast<const uint8_t*>(&r),offsetof(Record,crc));
  const char*key=r.generation%2?"slot1":"slot0";
  if(preferences.putBytes(key,&r,sizeof(r))!=sizeof(r))return false;
  Record check={};return readRecord(key,check)&&memcmp(&check,&r,sizeof(r))==0;
}
lite_sensor::Recovery sensorRecovery;
void resetGestureState(){
  auto profile=bearfield::BearCvV1();profile.minimumDepthMm=config.near;profile.playableMaximumMm=config.far;profile.fadeMaximumMm=config.far+1;profile.maximumSourceDepthMm=config.far;profile.presenceHoldMs=config.hold;profile.minimumBlobCells=config.cells;profile.spankMaximumDepthMm=config.spankDepth;profile.spankMinimumApproachMmPerSecond=config.spankSpeed;profile.spankRefractoryMs=config.cooldown;
  fieldProcessor=bearfield::Processor(profile);fieldState=fieldProcessor.target();spankGesture.reset();trajectoryAuthority=bearamin_trajectory::Authority();lastSensorFrameMs=0;
  trajectoryAxes={};
  lastCanonical={};
  matrixDisplayFrame={};
  sensorRecovery.restartWatch(millis());
}
void applyConfig(){
  resetGestureState();
  setDisplayBrightness(config.displayEnabled?lite::brightnessRaw(config.brightness):0);
  forceSafeOutputs();
}
void error(JsonDocument&doc,const char*text){doc["op"]="error";doc["error"]=text;doc.remove("data");}
void queueReply(Endpoint&e,JsonDocument&doc){
  static char json[lite::kMaxJson+1];size_t n=measureJson(doc);
  if(n>lite::kMaxJson){++e.txFailures;return;}
  serializeJson(doc,json,sizeof(json));e.replyIsPreview=false;e.length=lite::encode(json,n,e.reply,sizeof(e.reply));e.offset=0;
}
void releasePerformance(Endpoint&e){e.release();}
void identify(JsonObject data,bool isBle){
  data["protocol"]=1;data["model"]="lite";data["hardware"]="bearcv-dual-mcp4728-v1";data["uid"]=uid;data["version"]=LITE_VERSION;data["build"]=LITE_BUILD_ID;data["digest"]=digest;data["updateTarget"]="BEARAMIN-LITE-USB-MIDI-OTA1";data["transport"]=isBle?"Bluetooth MIDI":"USB MIDI";
  auto caps=data["capabilities"].to<JsonObject>();caps["settings"]=true;caps["midiFollowsRange"]=true;caps["field"]=true;caps["fieldRates"].to<JsonArray>().add(15);caps["diagnostics"]=true;caps["display"]=true;caps["ble"]=true;if(isBle)caps["update"]=false;else {caps["update"]="sysex";caps["updateAbi"]=1;caps["updateChunkSize"]=256;caps["updateChunkCodec"]="base64";}
}
void diagnostics(JsonObject data){
#ifdef LITE_BLE_LINK_DIAGNOSTICS
  auto link=data["bleLink"].to<JsonObject>();
  link["connected"]=bleHandle.load()!=BLE_HS_CONN_HANDLE_NONE;link["secure"]=bleSecure.load();link["subscribed"]=bleSubscribed.load();
  link["admittedBond"]=admittedBond.load();link["mtu"]=bleMtu.load();link["epoch"]=bleEpoch.load();
  link["connections"]=bleConnections.load();link["disconnections"]=bleDisconnections.load();link["authentications"]=bleAuthentications.load();link["subscriptions"]=bleSubscriptions.load();
  link["writes"]=bleWrites.load();link["acceptedWrites"]=bleAcceptedWrites.load();link["decodedRequests"]=bleDecodedRequests;
  link["lastDisconnectReason"]=bleLastDisconnect.load();link["securityStartRc"]=bleSecurityStartRc.load();
  link["ready"]=ble.ready;link["pendingReplyBytes"]=ble.length-ble.offset;
  link["decoderRejects"]=ble.bleWireDecoder.rejected;
  link["storedBonds"]=NimBLEDevice::getNumBonds();
#endif
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
  data["sensorReaderStarted"]=sensorReaderTask!=nullptr;
  data["sensorReaderState"]=uint32_t(sensorHandoff.state());
  data["sensorResultsDiscarded"]=sensorResultsDiscarded;
#endif
#ifdef LITE_DAC_CLOCK_EXPERIMENT
  data["dacConfiguredHz"]=dacWire.getClock();
#endif
#ifdef LITE_CV250_EXPERIMENT
  data["cvTargetHz"]=kOutputHz;data["displayTargetHz"]=kDisplayHz;
  data["cvMissedDeadlines"]=outputSchedule.missed();data["displayMissedDeadlines"]=displaySchedule.missed();
#endif
#ifdef LITE_STARTUP_DIAGNOSTICS
  auto boot=data["boot"].to<JsonObject>();
  boot["build"]=lite_boot::retained.build;boot["lastStage"]=lite_boot::retained.lastStage;
  boot["lastState"]=lite_boot::lastState;boot["firstFault"]=lite_boot::retained.firstFault;boot["firstDetail"]=lite_boot::retained.firstDetail;
  boot["previousBuild"]=lite_boot::previous.build;boot["previousFault"]=lite_boot::previous.firstFault;
  boot["previousDetail"]=lite_boot::previous.firstDetail;
#endif
#ifdef LITE_EXPERIMENT_AUTO_RECOVERY
  data["autoRecoveryLastFaults"]=lite_recovery_esp::retained.lastFaults;
  data["autoRecoveryLastUptimeMs"]=lite_recovery_esp::retained.lastUptime;
  data["autoRecoveryCrashStreak"]=lite_recovery_esp::retained.crashStreak;
  data["autoRecoveryBootQualified"]=lite_recovery_esp::supervisor.qualified();
#endif
  data["commissioning"]=lite_commission::name(commissioning::sequence.phase);data["commissioningFailure"]=lite_commission::name(commissioning::sequence.failure);data["imuInitialized"]=imuReady;data["imuGravityReads"]=commissioning::gravityReads;data["imuGravitySamples"]=commissioning::gravitySamples;data["imuCTRL2"]=commissioning::gravityCtrl2;data["imuGravityG2"]=commissioning::gravitySquared;
  data["sensorRecoveryAttempts"]=sensorRecovery.attempts();
  const bool fresh=sensorReady && lastSensorFrameMs && millis()-lastSensorFrameMs<=kSensorStaleMs;
  data["sensor"]=sensorRecovery.active() && !commissioning::sequence.active() ? "Retrying"
      : fresh ? "Ready" : "Not receiving";
  data["sensorHz"]=measuredHz;data["sourceFrames"]=frameCount;data["dacReady"]=dacReady;data["outputFault"]=outputFault;data["uptimeMs"]=millis();data["freeHeap"]=ESP.getFreeHeap();data["minimumHeap"]=ESP.getMinFreeHeap();data["usbQueueOverflows"]=usb.events.overflow;data["bleQueueOverflows"]=ble.events.overflow;data["usbTxRetries"]=usb.txFailures;data["bleTxRetries"]=ble.txFailures;data["usbPreviewHz"]=usb.preview.active(millis())?15:0;data["blePreviewHz"]=ble.preview.active(millis())?15:0;data["usbPreviewSent"]=usb.previewSent;data["blePreviewSent"]=ble.previewSent;data["usbPreviewDropped"]=usb.previewDropped;data["blePreviewDropped"]=ble.previewDropped;data["resetReason"]=int(esp_reset_reason());data["pairingOpen"]=lite::pairingOpen(millis(),pairStart.load());
}
void handle(Endpoint&e,bool isBle){
  JsonDocument request;auto parse=deserializeJson(request,e.decoder.json,DeserializationOption::NestingLimit(8));
  if(parse||!request["request"].is<uint32_t>()||!request["op"].is<const char*>())return;
  const char*op=request["op"];if(strlen(op)>40)return;
  if(strcmp(op,"identity")&&(!request["uid"].is<const char*>()||strcmp(request["uid"],uid)))return;
  JsonDocument reply;reply["op"]=op;reply["request"]=request["request"].as<uint32_t>();reply["uid"]=uid;auto data=reply["data"].to<JsonObject>();
  if(!strncmp(op,"update.",7)){
    if(isBle)error(reply,"Firmware updates require USB MIDI.");
    else if(!strcmp(op,"update.abort")){if(midiUpdater.committed)error(reply,"Update already committed; restarting.");else {midiUpdater.abort();data["ok"]=true;}}
    else if(!strcmp(op,"update.begin")){
      lite_update::Claim c{};bool parsed=lite_update::parseBegin(request["data"].as<JsonObjectConst>(),c);
      if(!parsed||!midiUpdater.valid(c,LITE_VERSION))error(reply,"Unsupported firmware target, version or size.");
      else {usb.prepareUpdate();ble.prepareUpdate();resetAfterMs=0;usb.preview={};ble.preview={};forceSafeOutputs();if(!dacReady||!writeCvCodes(currentCodes))error(reply,"Safe outputs could not be confirmed; use USB hardware recovery.");else if(!midiUpdater.begin(c,LITE_VERSION,millis()))error(reply,"Could not start update.");else {data["offset"]=0;data["chunkSize"]=256;}}
    }else if(!strcmp(op,"update.chunk")){
      uint8_t bytes[256];uint32_t offset=0,sequence=0,n=0;bool ok=lite_update::parseChunk(request["data"].as<JsonObjectConst>(),offset,sequence,bytes,n);
      if(!ok||!midiUpdater.chunk(offset,sequence,bytes,n,millis()))error(reply,"Invalid update chunk; restart the update.");else {data["offset"]=midiUpdater.offset;data["sequence"]=sequence;}
    }else if(!strcmp(op,"update.finish")){if(!request["data"]["sha256"].is<const char*>()||!midiUpdater.finish(request["data"]["sha256"].as<const char*>(),millis()))error(reply,"Firmware verification failed.");else data["ok"]=true;}
    else error(reply,"Unsupported update operation.");
  }
  else if(midiUpdater.active&&strcmp(op,"identity"))error(reply,"Firmware update in progress.");
  else if(!strcmp(op,"identity")){if(!request["data"]["protocol"].is<int>()||request["data"]["protocol"].as<int>()!=1)error(reply,"Unsupported protocol.");else identify(data,isBle);}
  else if(!strcmp(op,"settings.read")){writeSettings(data["settings"].to<JsonObject>(),config);data["revision"]=revision;}
  else if(!strcmp(op,"settings.write")&&commissioning::sequence.active())error(reply,"Complete first-run commissioning before changing settings.");
  else if(!strcmp(op,"settings.write")){
    Settings next;
    if(!request["data"]["revision"].is<uint32_t>()||request["data"]["revision"].as<uint32_t>()!=revision)error(reply,"Settings changed. Reconnect and try again.");
    else if(!readSettings(request["data"]["settings"].as<JsonObjectConst>(),next))error(reply,"Check your settings and try again.");
    else if(!persist(next))error(reply,"Settings could not be saved.");
    else {releasePerformance(usb);releasePerformance(ble);config=next;++revision;applyConfig();data["revision"]=revision;}
  }else if(!strcmp(op,"diagnostics.read"))diagnostics(data);
  else if(!strcmp(op,"field.subscribe")){
    if(!request["data"]["hz"].is<double>()||!lite::PreviewLease::supported(request["data"]["hz"].as<double>()))error(reply,"Choose a supported preview rate.");
    else {e.preview.subscribe(request["data"]["hz"].as<double>(),millis());data["hz"]=e.preview.enabled?15:0;}
  }else if(!strcmp(op,"bluetooth.reset")){data["ok"]=true;resetAfterMs=millis()+300;}
  else error(reply,"This prototype does not support that operation.");
  queueReply(e,reply);
}
class ServerCallbacks:public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*s,NimBLEConnInfo&c)override{
#ifdef LITE_BLE_LINK_DIAGNOSTICS
    ++bleConnections;
#endif
    if(bleHandle.load()!=BLE_HS_CONN_HANDLE_NONE){s->disconnect(c);return;}
    const int bonds=NimBLEDevice::getNumBonds();
    if(bonds<0||!preconnectionBonds.capture(size_t(bonds),[](size_t i){return NimBLEDevice::getBondedAddress(int(i));})||
       (!lite::pairingOpen(millis(),pairStart.load())&&!preconnectionBonds.size())){s->disconnect(c);return;}
    // A bonded central may present an unresolved private address here. Keep
    // controller filtering and defer application admission to authentication.
    admittedBond=preconnectionBonds.contains(c.getIdAddress());bleHandle=c.getConnHandle();bleMtu=23;bleSecure=false;bleSubscribed=false;++bleEpoch;advDirty=true;
#ifdef LITE_BLE_LINK_DIAGNOSTICS
    int securityRc=0;NimBLEDevice::startSecurity(c.getConnHandle(),&securityRc);bleSecurityStartRc=securityRc;
#else
    NimBLEDevice::startSecurity(c.getConnHandle());
#endif
  }
  void onMTUChange(uint16_t mtu,NimBLEConnInfo&c)override{if(c.getConnHandle()==bleHandle.load())bleMtu=mtu;}
  void onDisconnect(NimBLEServer*,NimBLEConnInfo&c,int reason)override{
#ifdef LITE_BLE_LINK_DIAGNOSTICS
    ++bleDisconnections;bleLastDisconnect=reason;
#else
    (void)reason;
#endif
    if(bleHandle.load()==c.getConnHandle()){bleHandle=BLE_HS_CONN_HANDLE_NONE;bleSecure=false;bleSubscribed=false;++bleEpoch;advDirty=true;}}
  void onAuthenticationComplete(NimBLEConnInfo&c)override{
#ifdef LITE_BLE_LINK_DIAGNOSTICS
    ++bleAuthentications;
#endif
    if(bleHandle.load()!=c.getConnHandle())return; // stale/rejected callbacks never delete bonds
    const bool known=preconnectionBonds.contains(c.getIdAddress());
    const bool open=lite::pairingOpen(millis(),pairStart.load());
    if(!lite_ble::authenticatedAdmission(true,c.isEncrypted(),c.isBonded(),known,open)){
      if(c.isBonded()&&!known&&!open)NimBLEDevice::deleteBond(c.getIdAddress());
      server->disconnect(c);return;
    }
    admittedBond=known;bleSecure=true;advDirty=true;
  }
} serverCallbacks;
class MidiCallbacks:public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic*c,NimBLEConnInfo&info)override{
#ifdef LITE_BLE_LINK_DIAGNOSTICS
    ++bleWrites;
#endif
    if(!bleSecure.load()||!info.isEncrypted()||!info.isBonded()||info.getConnHandle()!=bleHandle.load())return;
    auto v=c->getValue();
#ifdef LITE_BLE_SYSEX_FIX_EXPERIMENT
    // A continuation may be only a header and data; its first data byte is
    // deliberately not timestamp-prefixed. Main-task decoder owns assembly.
    if(v.size()<2||v.size()>244||(v[0]&0xc0)!=0x80)return;
#else
    if(v.size()<3||v.size()>244||!(v[0]&0x80)||!(v[1]&0x80))return;
#endif
    RxChunk chunk={};chunk.epoch=bleEpoch.load();chunk.n=v.size();memcpy(chunk.bytes,v.data(),v.size());if(xQueueSend(bleRx,&chunk,0)!=pdTRUE)rxOverflow=true;
#ifdef LITE_BLE_LINK_DIAGNOSTICS
    else ++bleAcceptedWrites;
#endif
  }
  void onSubscribe(NimBLECharacteristic*,NimBLEConnInfo&info,uint16_t sub)override{
#ifdef LITE_BLE_LINK_DIAGNOSTICS
    ++bleSubscriptions;
#endif
    if(info.getConnHandle()==bleHandle.load())bleSubscribed=(sub&1)!=0;}
} midiCallbacks;
void advertise(){
  auto adv=NimBLEDevice::getAdvertising();adv->stop();
  if(bleHandle.load()!=BLE_HS_CONN_HANDLE_NONE)return;
  bool open=lite::pairingOpen(millis(),pairStart.load());int bonds=NimBLEDevice::getNumBonds();
  if(!open&&!bonds)return;
  for(int i=0;i<bonds;++i)NimBLEDevice::whiteListAdd(NimBLEDevice::getBondedAddress(i));
  adv->setScanFilter(!open,!open);adv->setDiscoverableMode(open?BLE_GAP_DISC_MODE_GEN:BLE_GAP_DISC_MODE_NON);
  if(!adv->start())Serial.println("BLE advertising could not start");
}
void beginBle(){
  bleRx=xQueueCreate(16,sizeof(RxChunk));if(!bleRx){Serial.println("BLE RX queue unavailable");return;}
  NimBLEDevice::init("Bearamin Lite");NimBLEDevice::setSecurityAuth(true,false,true);NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC|BLE_SM_PAIR_KEY_DIST_ID);NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC|BLE_SM_PAIR_KEY_DIST_ID);
  NimBLEDevice::setMTU(247);server=NimBLEDevice::createServer();server->setCallbacks(&serverCallbacks);server->advertiseOnDisconnect(false);
  auto service=server->createService("03b80e5a-ede8-4b33-a751-6ce34ec4c700");
  characteristic=service->createCharacteristic("7772e5db-3868-4112-a1a9-f2669d106bf3",NIMBLE_PROPERTY::READ|NIMBLE_PROPERTY::WRITE_NR|NIMBLE_PROPERTY::WRITE|NIMBLE_PROPERTY::NOTIFY|NIMBLE_PROPERTY::READ_ENC|NIMBLE_PROPERTY::WRITE_ENC,244);
  characteristic->setCallbacks(&midiCallbacks);service->start();auto adv=NimBLEDevice::getAdvertising();adv->addServiceUUID(service->getUUID());adv->enableScanResponse(true);adv->setName("Bearamin Lite");advertise();
}
#ifdef LITE_CV_PRIORITY_EXPERIMENT
void servicePriorityOutputs(){
  // Additional checkpoints use the same fixed-phase scheduler and complete
  // safety routine. Never run performance during commissioning or updating.
  if(!midiUpdater.active&&!commissioning::sequence.active())serviceOutputs(esp_timer_get_time());
}
#endif
void sensorReadFailed(){
  LITE_BOOT_NOTE(SensorRead,0,2);
  sensorReady=false;
  sensorState=InitializerState::kError;
  outputFault=true;
  sensorRecovery.failed(millis());
  forceSafeOutputs();
  usb.prepareUpdate();
  ble.prepareUpdate();
  resetGestureState();
}

void sensorInitialized(bool success){
  if(!success){
    sensorRecovery.failed(millis());
    return;
  }
  sensorReady=true;
  sensorRecovery.initialized(millis());
}

void readSensor(){
  const bool playing=!commissioning::sequence.active();
  const uint32_t nowMs=millis();
  if(!sensorReady && !sensorRecovery.active() && playing){
    // A commissioned unit may also have missed the sensor at boot.
    sensorReadFailed();
  }
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
  const bool asynchronous=playing;
  if(asynchronous && initializingSensor){
    if(sensorHandoff.busy())return;
    const bool success=sensorHandoff.state()==lite_sensor::State::Ready;
    sensorHandoff.release();
    initializingSensor=false;
    sensorInitialized(success);
    return;
  }
#endif
  if(!sensorReady){
    if(!playing || !sensorRecovery.retryDue(nowMs))return;
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
    // A timed-out read still owns Wire until the worker completes.
    if(sensorHandoff.busy())return;
    sensorHandoff.release();
    if(!beginSensorReader()){sensorRecovery.failed(nowMs);return;}
    sensorRecovery.attempting();
    initializingSensor=true;
    if(sensorHandoff.request(esp_timer_get_time()))xTaskNotifyGive(sensorReaderTask);
    else {initializingSensor=false;sensorRecovery.failed(nowMs);}
#else
    sensorRecovery.attempting();
    sensorInitialized(beginSensor(true));
#endif
    return;
  }
  if(playing && sensorRecovery.stale(nowMs,kSensorStaleMs)){
    sensorReadFailed();
    return;
  }
  const VL53L7CX_ResultsData*results=&matrixResults;
  uint64_t capturedUs=0;
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
  if(asynchronous){
    if(!beginSensorReader()){sensorReadFailed();return;}
    const auto state=sensorHandoff.state();
    if(state==lite_sensor::State::Reading)return;
    if(state==lite_sensor::State::Failed){sensorHandoff.release();sensorReadFailed();return;}
    if(state==lite_sensor::State::Idle){
      if(matrixSensor.isDataReady()&&sensorHandoff.request(esp_timer_get_time()))xTaskNotifyGive(sensorReaderTask);
      return;
    }
    // A completed pre-update frame must never freshen the source on abort.
    if(!sensorHandoff.fresh(esp_timer_get_time(),uint64_t(kSensorStaleMs)*1000)){
      ++sensorResultsDiscarded;sensorHandoff.release();sensorReadFailed();return;
    }
    results=&sensorHandoff.result();capturedUs=sensorHandoff.completedUs();
#ifdef LITE_TIMING_EXPERIMENT
    lite_timing::sourceObserved(sensorHandoff.observedUs());
#endif
  }else
#endif
  {
    if(!matrixSensor.isDataReady())return;
#ifdef LITE_TIMING_EXPERIMENT
    lite_timing::sourceObserved();
#endif
    if(!matrixSensor.getRangingData(&matrixResults)){sensorReadFailed();return;}
    capturedUs=esp_timer_get_time();
  }
  const uint32_t frameMs=millis();
  if(!sensorRecovery.frame(frameMs,kSensorStaleMs)){
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
    if(asynchronous)sensorHandoff.release();
#endif
    return;
  }
  bearfield::DepthFrame8x8 raw={};raw.sequence=++sourceSequence;raw.capturedUs=capturedUs;
  for(int i=0;i<64;++i){int16_t d=results->distance_mm[i];raw.distanceMm[i]=d>0?d:0;uint8_t status=results->target_status[i];if((status==5||status==9)&&d>0&&d<=2000)raw.validMask|=UINT64_C(1)<<i;}
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
  if(asynchronous)sensorHandoff.release();
#endif
  bearfield::SensorMountConfig mount=kSensorMount;mount.rawToCanonical.rotation=static_cast<bearfield::QuarterTurns>(config.rotation/90);mount.rawToCanonical.mirrorX=config.mirror;
  lastCanonical=bearfield::orientFrame(raw,mount);
  matrixDisplayFrame=lastCanonical;
  lastCanonical=bearcv_spank::playable(lastCanonical,config.near,config.far);
  fieldProcessor.process(lastCanonical,raw.capturedUs);
  fieldState=fieldProcessor.target();
  spankGesture.apply(lastCanonical,fieldState,millis(),config.spankDepth,config.spankSpeed,
                     config.cooldown,config.cells);
  ++frameCount;
  chaosInfluence=(float(fieldState.xNorm12)-2048)/4095+(float(fieldState.yNorm12)-2048)/8190;
  uint16_t target[]={fieldState.xNorm12,fieldState.yNorm12,fieldState.zNorm12,fieldState.pitchNorm12,fieldState.rollNorm12};
  uint32_t now=millis();uint16_t tau=bearcv::trajectoryTauMs(bearcv::normalizedKnob(readPerformanceKnob(kSlewAdcPin)));
  if(!trajectoryAuthority.publishTarget(target,now,tau)){
    LITE_BOOT_NOTE(TargetPublish, 0, 2);
    nonDacOutputFault=outputFault=true;
    forceSafeOutputs();
    return;
  }
  if(sensorState==InitializerState::kError && !sensorRecovery.active()){
    sensorState=InitializerState::kReady;
    outputFault=!dacReady||nonDacOutputFault;
  }
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
  // Age is measured from acquisition, never from delayed result consumption.
  lastSensorFrameMs=asynchronous?uint32_t(raw.capturedUs/1000):now;
#else
  lastSensorFrameMs=now;
#endif
#ifdef LITE_TIMING_EXPERIMENT
  lite_timing::sourcePublished(sourceSequence, uint32_t(fieldState.present) | (uint32_t(fieldState.spankHeld)<<1));
#endif
}
void samplePerformance(Endpoint&e){
  bool healthy=!outputFault&&sensorReady&&lastSensorFrameMs&&millis()-lastSensorFrameMs<=kSensorStaleMs;
  // MIDI Range is opt-in, after curves/invert, centered on CC 64.
  e.sample(config,healthy,fieldState.present,fieldState.spankHeld,trajectoryAxes.norm,
      config.midiFollowsRange?bearcv::normalizedKnob(analogRead(kRangeAdcPin)):1.0f);
}
bool sendEvent(Endpoint&,bool isBle,lite::Event v){
  if(isBle){uint16_t ts=millis()&8191;uint8_t packet[]={uint8_t(0x80|((ts>>7)&63)),uint8_t(0x80|(ts&127)),v.status,v.a,v.b};return characteristic->notify(packet,sizeof(packet),bleHandle.load());}
  midiEventPacket_t packet={uint8_t(v.status>>4),v.status,v.a,v.b};return midi.writePacket(&packet);
}
bool sendReplyPart(Endpoint&e,bool isBle){
  size_t n=std::min<size_t>(3,e.length-e.offset);bool ok;
  if(isBle){uint8_t packet[244];auto slice=lite::bleSlice(e.reply+e.offset,e.length-e.offset,bleMtu.load(),millis()&8191,packet,sizeof(packet));n=slice.consumed;ok=n&&characteristic->notify(packet,slice.length,bleHandle.load());}
  else {bool final=e.offset+n==e.length;midiEventPacket_t packet={uint8_t(final?4+n:4),e.reply[e.offset],uint8_t(n>1?e.reply[e.offset+1]:0),uint8_t(n>2?e.reply[e.offset+2]:0)};ok=midi.writePacket(&packet);}
  if(ok){e.offset+=n;if(e.offset==e.length){if(e.replyIsPreview)++e.previewSent;e.replyIsPreview=false;e.length=e.offset=0;}}else ++e.txFailures;
  return ok;
}
bool freshPreview(uint32_t now){return sensorReady&&lastSensorFrameMs&&now-lastSensorFrameMs<=kSensorStaleMs;}
void transmit(Endpoint&e,bool isBle,bool axesDue){
  uint32_t now=millis();
  // Replace obsolete telemetry only before its first byte. A started SysEx finishes intact.
  if(e.replyIsPreview&&!e.offset&&(!e.preview.active(now)||!freshPreview(now)||e.previewSequence!=lastCanonical.sequence)){e.length=0;e.replyIsPreview=false;++e.previewDropped;}
  lite::transmit(e,config,axesDue,isBle?4:16,[&](){return sendReplyPart(e,isBle);},[&](lite::Event v){return sendEvent(e,isBle,v);});
}
void preview(Endpoint&e){
  uint32_t now=millis();if(e.length||!e.ready||!e.preview.due(now,lastCanonical.sequence,freshPreview(now)))return;
  if(e.panic||e.events.size())return;
  JsonDocument doc;doc["op"]="field";doc["uid"]=uid;auto data=doc["data"].to<JsonObject>();auto cells=data["mm"].to<JsonArray>();
  for(int i=0;i<64;++i){if(lastCanonical.validMask&(UINT64_C(1)<<i))cells.add(lastCanonical.distanceMm[i]);else cells.add(nullptr);}
  data["near"]=config.near;data["far"]=config.far;
  data["seq"]=lastCanonical.sequence;data["captureUs"]=lastCanonical.capturedUs;
  data["x"]=e.axes[0];data["y"]=e.axes[1];data["z"]=e.axes[2];data["presence"]=e.presence;data["spank"]=e.noteHeld;queueReply(e,doc);
  if(e.length){e.replyIsPreview=true;e.previewSequence=lastCanonical.sequence;e.preview.mark(lastCanonical.sequence);}
}
void receiveUsb(){
  if(usb.length&&(!usb.replyIsPreview||usb.offset))return;midiEventPacket_t packet;
  for(int i=0;i<48&&midi.readPacket(&packet);++i){uint8_t cin=packet.header&15,n=cin==4?3:cin>=5&&cin<=7?cin-4:0;if((packet.header>>4)!=0)continue;const uint8_t bytes[]={packet.byte1,packet.byte2,packet.byte3};for(int j=0;j<n;++j)if(usb.decoder.feed(bytes[j],millis())){handle(usb,false);return;}}
}
void receiveBle(){
  if(!bleRx||(ble.length&&(!ble.replyIsPreview||ble.offset)))return;if(rxOverflow.exchange(false)){ble.decoder.reset();
#ifdef LITE_BLE_SYSEX_FIX_EXPERIMENT
    ble.bleWireDecoder.reset();
#endif
    xQueueReset(bleRx);}
  RxChunk chunk;
#ifdef LITE_BLE_SYSEX_FIX_EXPERIMENT
  for(int i=0;i<4&&xQueueReceive(bleRx,&chunk,0)==pdTRUE;++i){
    if(chunk.epoch!=bleEpoch.load())continue;
    if(ble.bleWireDecoder.packet(chunk.bytes,chunk.n,[&](uint8_t byte){return ble.decoder.feed(byte,millis());})){
#ifdef LITE_BLE_LINK_DIAGNOSTICS
      ++bleDecodedRequests;
#endif
      handle(ble,true);return;
    }
  }
#else
  for(int i=0;i<4&&xQueueReceive(bleRx,&chunk,0)==pdTRUE;++i){if(chunk.epoch!=bleEpoch.load())continue;for(int j=2;j<chunk.n;++j){uint8_t v=chunk.bytes[j];if((v&0x80)&&v!=0xf0&&v!=0xf7)continue;if(ble.decoder.feed(v,millis())){handle(ble,true);return;}}}
#endif
}
void resetBonds(){
  releasePerformance(usb);releasePerformance(ble);
  for(int i=0;i<NimBLEDevice::getNumBonds();++i)NimBLEDevice::whiteListRemove(NimBLEDevice::getBondedAddress(i));
  if(bleHandle.load()!=BLE_HS_CONN_HANDLE_NONE)server->disconnect(bleHandle.load());
  NimBLEDevice::deleteAllBonds();pairStart=millis();usb.preview.subscribe(0,millis());ble.preview.subscribe(0,millis());usb.decoder.reset();ble.decoder.reset();if(bleRx)xQueueReset(bleRx);advDirty=true;resetAfterMs=0;
}
void begin(){
#ifdef LITE_STARTUP_DIAGNOSTICS
  lite_boot::initialize();
  LITE_BOOT_NOTE(Begin, 0, 1);
#endif
#ifdef LITE_EXPERIMENT_AUTO_RECOVERY
  lite_recovery_esp::initialize();
#endif
  pairStart=millis();
  uint8_t mac[6];esp_read_mac(mac,ESP_MAC_WIFI_STA);snprintf(uid,sizeof(uid),"lite-%02x%02x%02x%02x%02x%02x",mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
#ifdef LITE_STARTUP_DIAGNOSTICS
  lite_boot::setIdentity(uid);
#endif
  uint8_t hash[32]={};const esp_partition_t*app=esp_ota_get_running_partition();if(app&&esp_partition_get_sha256(app,hash)==ESP_OK)for(int i=0;i<32;++i)snprintf(digest+2*i,3,"%02x",hash[i]);
  USB.productName("Bearamin Lite");USB.manufacturerName("Hivemind Synthesis");USB.serialNumber(uid);midi.begin();USB.begin();
  LITE_BOOT_NOTE(Usb, 0, 1);
  bearcvSetup();Wire.setTimeOut(20);
  preferences.begin("bearamin-lite",false);Record a={},b={};bool av=readRecord("slot0",a),bv=readRecord("slot1",b);if(av||bv){const Record&r=av&&(!bv||a.generation>b.generation)?a:b;config=r.settings;revision=r.generation;}
  LITE_BOOT_NOTE(Settings, revision, 1);
  applyConfig();LITE_BOOT_NOTE(Ble, 0, 0);beginBle();LITE_BOOT_NOTE(Ble, 0, 1);esp_ota_img_states_t otaState{};otaPendingVerification=esp_ota_get_state_partition(esp_ota_get_running_partition(),&otaState)==ESP_OK&&otaState==ESP_OTA_IMG_PENDING_VERIFY;otaBootAt=millis();commissioning::begin(millis());LITE_BOOT_NOTE(Commission, commissioning::sequence.phase, 1);Serial.printf("Bearamin Lite %s build %lu; USB MIDI + bonded BLE MIDI; settings revision %lu\n",LITE_VERSION,(unsigned long)LITE_BUILD_ID,(unsigned long)revision);
}
void loop(){
  uint32_t now=millis();if(otaPendingVerification){if(uint32_t(now-otaBootAt)>=10000&&sensorReady&&lastSensorFrameMs&&uint32_t(now-lastSensorFrameMs)<=kSensorStaleMs&&dacReady&&!outputFault&&esp_ota_mark_app_valid_cancel_rollback()==ESP_OK)otaPendingVerification=false;else if(uint32_t(now-otaBootAt)>30000)ESP.restart();}midiUpdater.poll(now);if(midiUpdater.active&&!midiUpdater.committed&&!tud_mounted())midiUpdater.abort();if(midiUpdater.committed&&int32_t(now-midiUpdater.restartAt)>=0&&!usb.length)ESP.restart();
#ifdef LITE_CV250_EXPERIMENT
  if(midiUpdater.active||commissioning::sequence.active())pausePerformanceSchedules();
#endif
  if(!midiUpdater.active){if(!dacReady&&now-lastDacRecoveryMs>=bearcv_boot::kRetryMs){lastDacRecoveryMs=now;DacProvisionStatus status=DacProvisionStatus::kAddressVerifyFailed;dacReady=beginDacs(&status);LITE_BOOT_NOTE(Dac, status, dacReady?1:2);if(dacReady)outputFault=nonDacOutputFault||!sensorReady||sensorRecovery.active();Serial.printf("DAC recovery: %s\n",dacProvisionStatusText(status));}
#ifdef LITE_CV_PRIORITY_EXPERIMENT
  servicePriorityOutputs();
#endif
#ifdef LITE_ASYNC_SENSOR_EXPERIMENT
  // Reader requests originate only in readSensor. While Reading, even the
  // main-task pin remap/IMU poll must wait; no mutex is held across CV service.
  if(!sensorHandoff.busy()){
    if(!commissioning::sequence.active()&&!sensorRecovery.active())pollChaosImu(now);
    Wire.setTimeOut(20);
  }
#else
  if(!commissioning::sequence.active()&&!sensorRecovery.active())pollChaosImu(now);Wire.setTimeOut(20);
#endif
  readSensor();if(commissioning::sequence.active()){commissioning::tick(millis());if(!commissioning::sequence.active()){applyConfig();chaosUnlock.begin(millis());}}else {
    serviceOutputs(esp_timer_get_time());
#ifdef LITE_CV250_EXPERIMENT
    servicePerformanceDisplay(esp_timer_get_time());
#endif
#ifdef LITE_CV_PRIORITY_EXPERIMENT
    servicePriorityOutputs();
#endif
  }}else forceSafeOutputs();
  if(now-rateEpoch>=1000){measuredHz=float(frameCount-rateFrames)*1000/uint32_t(now-rateEpoch);rateFrames=frameCount;rateEpoch=now;}
  bool usbReady=tud_mounted();if(usbReady!=usb.ready){usb.clear();usb.ready=usbReady;usb.panic=usbReady;}
  uint32_t epoch=bleEpoch.load();bool bleReady=bleSecure.load()&&bleSubscribed.load();if(ble.epoch!=epoch||bleReady!=ble.ready){ble.clear();ble.ready=bleReady;ble.epoch=epoch;ble.panic=bleReady;}
  if(!midiUpdater.active&&!commissioning::sequence.active()){samplePerformance(usb);samplePerformance(ble);}
  bool due=now-lastMidiMs>=1000u/config.rate;if(due)lastMidiMs=now;
  const bool sendAxes = due && lite::performanceEnabled(midiUpdater.active, commissioning::sequence.active());
  transmit(usb, false, sendAxes);
  transmit(ble, true, sendAxes);
  receiveUsb();receiveBle();const uint32_t rxNow=millis();usb.decoder.expire(rxNow);ble.decoder.expire(rxNow);
  if(!midiUpdater.active&&!commissioning::sequence.active()){preview(usb);preview(ble);}
  static bool wasOpen=true;bool open=lite::pairingOpen(now,pairStart.load());if(open!=wasOpen){wasOpen=open;advDirty=true;}if(server&&advDirty.exchange(false))advertise();
  if(resetAfterMs&&int32_t(now-resetAfterMs)>=0&&!usb.length&&!ble.length)resetBonds();
#ifdef LITE_EXPERIMENT_AUTO_RECOVERY
  const uint32_t recoveryNow=millis();
  const bool recoveryFresh=lastSensorFrameMs&&uint32_t(recoveryNow-lastSensorFrameMs)<=kSensorStaleMs;
  const bool commissionFailed=commissioning::sequence.phase==lite_commission::Phase::Failed;
  const uint32_t recoveryFaults=(!dacReady?uint32_t(lite_recovery::Dac):0u)|(!sensorReady?uint32_t(lite_recovery::Sensor):0u)|
      (outputFault?uint32_t(lite_recovery::Output):0u)|(!recoveryFresh?uint32_t(lite_recovery::NoFreshFrame):0u)|
      (commissionFailed?uint32_t(lite_recovery::Commission):0u);
  lite_recovery_esp::handle(lite_recovery_esp::supervisor.tick(recoveryNow,
      !recoveryFaults,commissioning::sequence.active()&&!commissionFailed,
      midiUpdater.active,recoveryFaults),forceSafeOutputs
#ifdef LITE_STARTUP_DIAGNOSTICS
      ,lite_boot::beforeRecovery
#endif
      );
#endif
#ifdef LITE_TIMING_EXPERIMENT
  lite_timing::poll(!commissioning::sequence.active() && !midiUpdater.active && dacReady && sensorReady && !outputFault && lastSensorFrameMs && millis()-lastSensorFrameMs<=kSensorStaleMs, dacReady, sensorReady, outputFault, uint32_t(commissioning::sequence.phase));
#endif
#ifdef LITE_STARTUP_DIAGNOSTICS
  lite_boot::state(uint32_t(dacReady)|(uint32_t(sensorReady)<<1)|(uint32_t(outputFault)<<2)|
      (uint32_t(nonDacOutputFault)<<3)|(uint32_t(bipolarDacState)<<4)|(uint32_t(unipolarDacState)<<6)|
      (uint32_t(sensorState)<<8)|
      (uint32_t(lastSensorFrameMs&&uint32_t(millis()-lastSensorFrameMs)<=kSensorStaleMs)<<10)|
      (uint32_t(commissioning::sequence.phase)<<16),millis());
  bool diagnosticsBusy=midiUpdater.active;
#ifdef LITE_TIMING_EXPERIMENT
  diagnosticsBusy=diagnosticsBusy||lite_timing::capture.active()||lite_timing::dumping;
#endif
  lite_boot::poll(diagnosticsBusy,millis());
#endif
#ifdef LITE_CV_PRIORITY_EXPERIMENT
  servicePriorityOutputs();
#endif
  delay(1);
}
#undef LITE_INT_FIELDS
#undef LITE_BOOL_FIELDS
} // namespace lite_runtime
