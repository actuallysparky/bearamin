#pragma once
#include <cstdint>
#include <cstring>
#include <cstdio>
namespace lite_update {
constexpr uint32_t maxSize=0x140000,timeoutMs=120000;
inline bool versionAllowed(const char* candidate,const char* current){unsigned a[4],b[4];int e=0;if(!candidate||!current)return false;for(const char*p=candidate;*p;++p)if((*p<'0'||*p>'9')&&*p!='.')return false;if(sscanf(candidate,"%u.%u.%u.%u%n",a,a+1,a+2,a+3,&e)!=4||candidate[e]||sscanf(current,"%u.%u.%u.%u",b,b+1,b+2,b+3)!=4)return false;bool newer=false;for(int i=0;i<4;++i){if(a[i]>127)return false;if(!newer){if(a[i]<b[i])return false;if(a[i]>b[i])newer=true;}}return true;}
struct Claim{uint32_t size,abi;const char*target;const char*hardware;const char*version;const char*sha256;};
template<class Backend>struct Session{
 Backend backend;bool active=false,committed=false;uint32_t length=0,offset=0,lastAt=0,restartAt=0;char hash[65]={},version[24]={};uint8_t previous[256]={};uint32_t previousAt=0,previousSize=0;
 bool valid(const Claim&c,const char*current)const{if(committed||c.abi!=1||c.size<512||c.size>maxSize||!c.target||strcmp(c.target,"bearamin-lite-midi-prototype")||!c.hardware||strcmp(c.hardware,"bearcv-dual-mcp4728-v1")||!c.version||strlen(c.version)>=sizeof(version)||!versionAllowed(c.version,current)||!c.sha256||strlen(c.sha256)!=64)return false;for(int i=0;i<64;++i)if(!((c.sha256[i]>='0'&&c.sha256[i]<='9')||(c.sha256[i]>='a'&&c.sha256[i]<='f')))return false;return true;}
 void abort(){if(active&&!committed)backend.abort();active=false;previousSize=0;}
 bool begin(const Claim&c,const char*current,uint32_t now){if(!valid(c,current))return false;abort();if(!backend.begin(c.size))return false;length=c.size;offset=0;lastAt=now;restartAt=0;strcpy(hash,c.sha256);strcpy(version,c.version);active=true;return true;}
 bool chunk(uint32_t at,uint32_t sequence,const uint8_t*bytes,uint32_t n,uint32_t now){if(!active||committed||!bytes||!n||n>256||at>length||at%256||sequence!=at/256||n!=((length-at)>256?256:(length-at)))return false;if(at!=offset){if(previousSize==n&&at==previousAt&&!memcmp(previous,bytes,n)){lastAt=now;return true;}return false;}if(!backend.write(bytes,n)){abort();return false;}memcpy(previous,bytes,n);previousAt=at;previousSize=n;offset+=n;lastAt=now;return true;}
 bool finish(const char*claim,uint32_t now){if(!active||committed||offset!=length||!claim||strcmp(claim,hash))return false;if(!backend.finish(hash,version)){abort();return false;}committed=true;restartAt=now+500;return true;}
 void poll(uint32_t now){if(active&&!committed&&uint32_t(now-lastAt)>timeoutMs)abort();}
};
}
