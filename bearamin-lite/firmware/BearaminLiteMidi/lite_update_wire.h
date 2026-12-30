#pragma once
#include <ArduinoJson.h>
#include "lite_update.h"
namespace lite_update {
inline bool parseBegin(JsonObjectConst data,Claim&out){auto r=data["release"].as<JsonObjectConst>();if(r.isNull()||!r["size"].is<uint32_t>()||!r["abi"].is<uint32_t>())return false;for(const char*key:{"target","hardware","version","sha256"})if(!r[key].is<const char*>())return false;out={r["size"].as<uint32_t>(),r["abi"].as<uint32_t>(),r["target"].as<const char*>(),r["hardware"].as<const char*>(),r["version"].as<const char*>(),r["sha256"].as<const char*>()};return true;}
inline bool parseChunk(JsonObjectConst data,uint32_t&offset,uint32_t&sequence,uint8_t*bytes,uint32_t&n){if(!data["offset"].is<uint32_t>()||!data["sequence"].is<uint32_t>()||!data["bytes"].is<JsonArrayConst>())return false;auto a=data["bytes"].as<JsonArrayConst>();if(!a.size()||a.size()>256)return false;n=0;for(auto v:a){if(!v.is<unsigned>()||v.as<unsigned>()>255)return false;bytes[n++]=v.as<unsigned>();}offset=data["offset"].as<uint32_t>();sequence=data["sequence"].as<uint32_t>();return true;}
}
