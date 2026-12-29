// Offline fixture for the host-compiled sketch and in-memory serial link.

#include <charconv>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace {
constexpr std::size_t MaxInputBytes = 80;
constexpr char HexDigits[] = "0123456789ABCDEF";

uint32_t nowMs = 0;
uint32_t millis() { return nowMs; }

struct Acknowledgement {
  std::string bytes;
  float leftSpeed;
  float rightSpeed;
};

struct FakeSerial {
  std::deque<uint8_t> input;
  std::vector<Acknowledgement> acknowledgements;

  void begin(unsigned long) {}
  bool available() const { return !input.empty(); }
  int read() {
    int byte = input.front();
    input.pop_front();
    return byte;
  }
  void print(const char* text);
} Serial;
}

#include "ArgusMega33.ino"

namespace {
void FakeSerial::print(const char* text) {
  acknowledgements.push_back({text, leftMotor.speed(), rightMotor.speed()});
}

int nibble(char digit) {
  if (digit >= '0' && digit <= '9') return digit - '0';
  if (digit >= 'A' && digit <= 'F') return digit - 'A' + 10;
  return -1;
}

bool decodeLine(const std::string& line, uint32_t& stamp, std::deque<uint8_t>& bytes) {
  std::istringstream tokens(line);
  std::string timeText, hex, extra;
  if (!(tokens >> timeText >> hex) || (tokens >> extra)) return false;

  const char* end = timeText.data() + timeText.size();
  const auto parsed = std::from_chars(timeText.data(), end, stamp);
  if (parsed.ec != std::errc{} || parsed.ptr != end) return false;
  if (hex == "-") return true;
  if (hex.size() % 2 != 0 || hex.size() > 2 * MaxInputBytes) return false;

  for (std::size_t i = 0; i < hex.size(); i += 2) {
    const int high = nibble(hex[i]);
    const int low = nibble(hex[i + 1]);
    if (high < 0 || low < 0) return false;
    bytes.push_back(static_cast<uint8_t>(16 * high + low));
  }
  return true;
}

std::string encodeHex(const std::string& bytes) {
  std::string hex;
  hex.reserve(2 * bytes.size());
  for (unsigned char byte : bytes) {
    hex.push_back(HexDigits[byte >> 4]);
    hex.push_back(HexDigits[byte & 0x0f]);
  }
  return hex;
}

bool tickSketch() {
  Serial.acknowledgements.clear();
  do {
    const std::size_t pending = Serial.input.size();
    loop();
    if (Serial.acknowledgements.size() > 1) return false;
    if (Serial.input.empty()) return true;
    if (Serial.input.size() >= pending) return false;
  } while (true);
}

void printState() {
  std::cout << control.boot << ' ' << control.epoch << ' ' << int(control.armed)
            << ' ' << control.sequence << ' ' << control.left << ' ' << control.right
            << ' ' << leftMotor.speed() << ' ' << rightMotor.speed() << ' ';
  if (Serial.acknowledgements.empty()) {
    std::cout << "0 0 -";
  } else {
    const auto& ack = Serial.acknowledgements.front();
    std::cout << ack.leftSpeed << ' ' << ack.rightSpeed << ' ' << encodeHex(ack.bytes);
  }
  std::cout << std::endl;
}
}

int main() {
  setup();
  std::cout << std::setprecision(std::numeric_limits<float>::max_digits10);
  std::string line;
  while (std::getline(std::cin, line)) {
    uint32_t stamp;
    std::deque<uint8_t> bytes;
    if (!decodeLine(line, stamp, bytes)) {
      std::cerr << "Invalid sketch fixture input\n";
      return 2;
    }
    nowMs = stamp;
    Serial.input.swap(bytes);
    if (!tickSketch()) {
      std::cerr << "Sketch fixture could not complete one request\n";
      return 3;
    }
    printState();
  }
  return std::cin.eof() ? 0 : 2;
}
