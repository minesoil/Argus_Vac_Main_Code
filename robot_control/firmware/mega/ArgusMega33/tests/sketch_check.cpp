#include <cassert>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <optional>
#include <utility>
#include <string>
#include <vector>

namespace {
uint32_t nowMs = 0;
uint32_t millis() { return nowMs; }

struct Print {
  std::string text;
  float leftSpeed;
  float rightSpeed;
};

struct FakeSerial {
  std::deque<uint8_t> input;
  std::vector<Print> output;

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

#include "../ArgusMega33.ino"

namespace {
void FakeSerial::print(const char* text) {
  output.push_back({text, leftMotor.speed(), rightMotor.speed()});
}

std::string wireFrame(char prefix, const std::string& payload) {
  char trailer[7];
  snprintf(trailer, sizeof(trailer), ",%04X\n",
           unsigned(crc16(payload.data(), payload.size())));
  return prefix + payload + trailer;
}

std::optional<std::pair<float, float>> firstRunSpeeds;

void captureFirstRun() {
  if (!firstRunSpeeds) firstRunSpeeds.emplace(leftMotor.speed(), rightMotor.speed());
}

void runLoop(uint32_t time) {
  firstRunSpeeds.reset();
  nowMs = time;
  const auto leftRuns = leftMotor.runs;
  const auto rightRuns = rightMotor.runs;
  loop();
  assert(leftMotor.runs > leftRuns && rightMotor.runs > rightRuns);
}

void send(const std::string& payload) {
  Serial.output.clear();
  for (unsigned char byte : wireFrame('@', payload)) {
    Serial.input.push_back(byte | 0x80);
  }
  while (Serial.available()) {
    const auto pending = Serial.input.size();
    runLoop(nowMs);
    assert(Serial.input.size() < pending);
  }
}

const Print& expectAck(const std::string& payload) {
  assert(Serial.output.size() == 1);
  assert(Serial.output.front().text == wireFrame('!', payload));
  return Serial.output.front();
}

void expectStopped() {
  assert(firstRunSpeeds && firstRunSpeeds->first == 0 && firstRunSpeeds->second == 0);
  assert(leftMotor.lastRunSpeed == 0 && rightMotor.lastRunSpeed == 0);
}

void expectMoving() {
  assert(leftMotor.lastRunSpeed > 0 && rightMotor.lastRunSpeed < 0);
}
}

int main() {
  AccelStepper::onRunSpeed = captureFirstRun;
  setup();
  send("A,1,1,0,0,0");
  expectAck("A,1,1,0,0,0");
  const std::string oldDrive = "D,1,1,1,40,30";
  send(oldDrive);
  expectAck(oldDrive);
  runLoop(10);
  expectMoving();

  send("S,0,0,3141592653,0,0");
  const auto& stop = expectAck("S,1,2,3141592653,0,0");
  assert(stop.leftSpeed == 0 && stop.rightSpeed == 0);
  expectStopped();

  send("A,1,2,0,0,0");
  expectAck("A,1,2,0,0,0");
  runLoop(20);
  expectStopped();
  send(oldDrive);
  assert(Serial.output.empty());
  expectStopped();
  runLoop(30);
  expectStopped();
  runLoop(50);
  expectStopped();

  // Obtain the current epoch after the rejection revoked the session.
  send("Q,0,0,8,0,0");
  assert(Serial.output.size() == 1);
  unsigned long epoch = 0;
  int scanned = sscanf(Serial.output.front().text.c_str(), "!Q,1,%lu,", &epoch);
  assert(scanned == 1 && epoch > 2);
  expectAck("Q,1," + std::to_string(epoch) + ",8,0,0");
  const auto session = "1," + std::to_string(epoch);
  const auto arm = "A," + session + ",0,0,0";
  const auto drive = "D," + session + ",1,40,30";
  send(arm);
  expectAck(arm);
  const uint32_t driveAt = 60;
  runLoop(driveAt);
  send(drive);
  expectAck(drive);
  runLoop(driveAt + 10);
  expectMoving();
  runLoop(driveAt + 349);
  expectMoving();
  runLoop(driveAt + 350);
  expectStopped();
  puts("PASS V3.3 Mega sketch Stop before ACK, stale Drive rejection and 350 ms lease");
}
