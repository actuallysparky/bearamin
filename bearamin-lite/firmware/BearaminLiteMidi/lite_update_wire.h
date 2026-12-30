#pragma once
#include <ArduinoJson.h>
#include "lite_update.h"
namespace lite_update {
inline bool parseBegin(JsonObjectConst data,Claim&out){auto r=data["release"].as<JsonObjectConst>();if(r.isNull()||!r["size"].is<uint32_t>()||!r["abi"].is<uint32_t>())return false;for(const char*key:{"target","hardware","version","sha256"})if(!r[key].is<const char*>())return false;out={r["size"].as<uint32_t>(),r["abi"].as<uint32_t>(),r["target"].as<const char*>(),r["hardware"].as<const char*>(),r["version"].as<const char*>(),r["sha256"].as<const char*>()};return true;}
inline int base64Value(char v){
  if(v>='A'&&v<='Z')return v-'A';
  if(v>='a'&&v<='z')return v-'a'+26;
  if(v>='0'&&v<='9')return v-'0'+52;
  if(v=='+')return 62;
  if(v=='/')return 63;
  return -1;
}
inline bool parseCompactBytes(JsonVariantConst encoded,uint8_t*bytes,uint32_t&n){
  if(!encoded.is<const char*>())return false;
  JsonString value=encoded.as<JsonString>();
  const char*s=value.c_str();size_t len=value.size();n=0;
  if(!s||!len||len>344||len%4||strlen(s)!=len)return false;
  for(size_t i=0;i<len;i+=4){
    int a=base64Value(s[i]),b=base64Value(s[i+1]);
    bool last=i+4==len,pad2=s[i+2]=='=',pad3=s[i+3]=='=';
    int c=pad2?0:base64Value(s[i+2]),d=pad3?0:base64Value(s[i+3]);
    if(a<0||b<0||c<0||d<0||((pad2||pad3)&&!last)||(pad2&&!pad3)||(pad2&&(b&15))||(pad3&&!pad2&&(c&3)))return false;
    unsigned count=pad2?1:pad3?2:3;
    if(n+count>256)return false;
    bytes[n++]=uint8_t((a<<2)|(b>>4));
    if(count>1)bytes[n++]=uint8_t((b<<4)|(c>>2));
    if(count>2)bytes[n++]=uint8_t((c<<6)|d);
  }
  return n>0;
}
inline bool parseChunk(JsonObjectConst data,uint32_t&offset,uint32_t&sequence,uint8_t*bytes,uint32_t&n){
  if(!bytes||!data["offset"].is<uint32_t>()||!data["sequence"].is<uint32_t>())return false;
  auto compact=data["bytesB64"];auto legacy=data["bytes"];n=0;
  if(!compact.isNull()){
    if(!legacy.isNull()||!parseCompactBytes(compact,bytes,n))return false;
  }else{
    if(!legacy.is<JsonArrayConst>())return false;
    auto a=legacy.as<JsonArrayConst>();if(!a.size()||a.size()>256)return false;
    for(auto v:a){if(!v.is<unsigned>()||v.as<unsigned>()>255)return false;bytes[n++]=v.as<unsigned>();}
  }
  offset=data["offset"].as<uint32_t>();sequence=data["sequence"].as<uint32_t>();return true;
}
}
