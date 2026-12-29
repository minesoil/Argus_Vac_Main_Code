#pragma once

#include <array>
#include <cstdint>
#include <cstring>

class FakeEEPROM {
 public:
  FakeEEPROM() { bytes_.fill(0xff); }

  uint8_t read(int address) const { return bytes_.at(address); }
  void update(int address, uint8_t value) { bytes_.at(address) = value; }

  template <class T>
  void get(int address, T& value) {
    std::memcpy(&value, bytes_.data() + address, sizeof(value));
  }

  template <class T>
  void put(int address, const T& value) {
    std::memcpy(bytes_.data() + address, &value, sizeof(value));
  }

 private:
  std::array<uint8_t, 18> bytes_;
};

inline FakeEEPROM EEPROM;
