#pragma once
#include "lite_update.h"
#include "mbedtls/sha256.h"
struct LiteOtaBackend{
 esp_ota_handle_t handle=0;const esp_partition_t*partition=nullptr;bool open=false;
 bool begin(uint32_t size){const auto*running=esp_ota_get_running_partition();partition=esp_ota_get_next_update_partition(nullptr);if(!running||!partition||partition->address==running->address||partition->size!=lite_update::maxSize||size>partition->size)return false;written=0;open=esp_ota_begin(partition,OTA_WITH_SEQUENTIAL_WRITES,&handle)==ESP_OK;return open;}
 void abort(){if(open)esp_ota_abort(handle);open=false;}
 bool write(const uint8_t*b,size_t n){if(!open||esp_ota_write(handle,b,n)!=ESP_OK)return false;written+=n;return true;}
 bool finish(const char*expected,const char*version){
  if(!open)return false;uint8_t actual[32];mbedtls_sha256_context ctx;mbedtls_sha256_init(&ctx);if(mbedtls_sha256_starts(&ctx,0)){mbedtls_sha256_free(&ctx);abort();return false;}uint8_t block[512];
  // Session supplies exact length through the backend's byte counter.
  for(uint32_t at=0;at<written;at+=sizeof(block)){size_t n=std::min<uint32_t>(sizeof(block),written-at);if(esp_partition_read(partition,at,block,n)!=ESP_OK){mbedtls_sha256_free(&ctx);abort();return false;}if(mbedtls_sha256_update(&ctx,block,n)){mbedtls_sha256_free(&ctx);abort();return false;}}if(mbedtls_sha256_finish(&ctx,actual)){mbedtls_sha256_free(&ctx);abort();return false;}mbedtls_sha256_free(&ctx);char hex[65];for(int i=0;i<32;++i)snprintf(hex+i*2,3,"%02x",actual[i]);if(strcmp(hex,expected)){abort();return false;}
  esp_app_desc_t desc{};if(esp_ota_get_partition_description(partition,&desc)!=ESP_OK){abort();return false;}
  // Require the requested version in the installed image, not only in JSON.
  for(const char*required:{version,"BEARAMIN-LITE-USB-MIDI-OTA1"}){bool found=false;char overlap[32]={};size_t carry=0;for(uint32_t at=0;at<written&&!found;at+=512){uint8_t scan[544];memcpy(scan,overlap,carry);size_t n=std::min<uint32_t>(512,written-at);if(esp_partition_read(partition,at,scan+carry,n)!=ESP_OK){abort();return false;}size_t total=carry+n;for(size_t i=0;i+strlen(required)+1<=total;++i)if(!memcmp(scan+i,required,strlen(required)+1)){found=true;break;}carry=std::min<size_t>(31,total);memcpy(overlap,scan+total-carry,carry);}
  if(!found){abort();return false;}}esp_err_t ok=esp_ota_end(handle);open=false;if(ok!=ESP_OK)return false;return esp_ota_set_boot_partition(partition)==ESP_OK;
 }
 uint32_t written=0;
};
