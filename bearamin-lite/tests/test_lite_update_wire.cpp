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
uint8_t bytes[256];uint32_t offset=0,seq=0,n=0;deserializeJson(doc,R"({"offset":0,"sequence":0,"bytes":[0,127,255]})");assert(lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n)&&n==3&&bytes[2]==255);doc["sequence"]="0";assert(!lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));doc["sequence"]=0;doc["bytes"][0]=256;assert(!lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));
// New compact wire encoding preserves all bytes and strict limits, while
// accepting the legacy numeric-array encoding for compatible hosts.
deserializeJson(doc,R"({"offset":256,"sequence":1,"bytesB64":"AH//"})");
assert(lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n)&&offset==256&&seq==1&&n==3&&bytes[0]==0&&bytes[1]==127&&bytes[2]==255);
for(auto v:{"AA==","AAA=","////"}){doc["bytesB64"]=v;assert(lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));}
for(auto v:{"","A","AA=A","A===","AB==","AAB=","AA==AAAA","$$==","AA A","AAAA="}){doc["bytesB64"]=v;assert(!lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));}
doc["bytesB64"]="AA==";doc["bytes"].to<JsonArray>().add(0);assert(!lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));doc.remove("bytes");
const char alphabet[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
for(int size=1;size<=256;++size){
  uint8_t expected[256];std::string b64;
  for(int k=0;k<size;++k)expected[k]=uint8_t(k*131+size);
  for(int k=0;k<size;k+=3){unsigned a=expected[k],b=k+1<size?expected[k+1]:0,c=k+2<size?expected[k+2]:0;b64+=alphabet[a>>2];b64+=alphabet[((a&3)<<4)|(b>>4)];b64+=k+1<size?alphabet[((b&15)<<2)|(c>>6)]:'=';b64+=k+2<size?alphabet[c&63]:'=';}
  doc["bytesB64"]=b64;assert(lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n)&&n==unsigned(size)&&!memcmp(bytes,expected,n));
  if(size==256){JsonDocument frame;frame["op"]="update.chunk";frame["request"]=999999u;frame["uid"]="lite-d40592412034";frame["data"].set(doc);size_t z=serializeJson(frame,text,sizeof(text));assert(z<512);size_t encoded=lite::encode(text,z,wire,sizeof(wire));assert(encoded<600);}
}
doc["bytesB64"]=std::string(344,'A');assert(!lite_update::parseChunk(doc.as<JsonObjectConst>(),offset,seq,bytes,n));
}
