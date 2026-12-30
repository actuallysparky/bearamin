#include <cassert>
#include <ArduinoJson.h>
#include "../firmware/BearaminLiteMidi/lite_contract.h"
#include "../firmware/BearaminLiteMidi/lite_update_wire.h"
int main(){JsonDocument doc;lite_update::Claim c{};
assert(!deserializeJson(doc,R"({"data":{"release":{"size":841072,"abi":1,"target":"bearamin-lite-midi-prototype","hardware":"bearcv-dual-mcp4728-v1","version":"0.2.1.0","sha256":"0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"}}})"));
doc["op"]="update.begin";doc["request"]=17;doc["uid"]="lite-test";char text[4097];size_t textSize=serializeJson(doc,text,sizeof(text));uint8_t wire[lite::kMaxWire];size_t wireSize=lite::encode(text,textSize,wire,sizeof(wire));assert(wireSize);lite::Decoder decoder;bool decoded=false;for(size_t i=0;i<wireSize;++i)decoded=decoder.feed(wire[i],1)||decoded;assert(decoded);JsonDocument received;assert(!deserializeJson(received,decoder.json));assert(lite_update::parseBegin(received["data"],c));
auto data=doc["data"].as<JsonObject>();assert(lite_update::parseBegin(data,c)&&c.size==841072&&c.abi==1);

JsonDocument saved;saved.set(doc);for(const char*key:{"size","abi","target","hardware","version","sha256"}){doc.set(saved);doc["data"]["release"][key]=true;assert(!lite_update::parseBegin(doc["data"],c));}
doc.set(saved);doc["data"]=saved["data"]["release"];assert(!lite_update::parseBegin(doc["data"],c));
uint8_t bytes[256];uint32_t offset=0,seq=0,n=0;deserializeJson(doc,R"({"offset":0,"sequence":0,"bytes":[0,127,255]})");assert(lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n)&&n==3&&bytes[2]==255);doc["sequence"]="0";assert(!lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));doc["sequence"]=0;doc["bytes"][0]=256;assert(!lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));}
