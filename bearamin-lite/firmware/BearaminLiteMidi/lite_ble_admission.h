#pragma once
#include <array>
#include <cstddef>
namespace lite_ble {
// Freeze the pre-connection bond set. A newly created bond must never turn
// itself into an authorized late connection during address resolution.
template<class Address, size_t Capacity=16> class BondSnapshot {
  std::array<Address,Capacity> addresses_{};
  size_t count_=0;
 public:
  template<class Lookup> bool capture(size_t count, Lookup lookup) {
    count_=0;
    if(count>Capacity)return false;
    for(size_t i=0;i<count;++i)addresses_[i]=lookup(i);
    count_=count;return true;
  }
  bool contains(const Address& address)const {
    for(size_t i=0;i<count_;++i)if(addresses_[i]==address)return true;
    return false;
  }
  size_t size()const{return count_;}
};
inline bool authenticatedAdmission(bool currentConnection,bool encrypted,bool bonded,
                                   bool preexistingBond,bool pairingOpen) {
  return currentConnection&&encrypted&&bonded&&(preexistingBond||pairingOpen);
}
} // namespace lite_ble
