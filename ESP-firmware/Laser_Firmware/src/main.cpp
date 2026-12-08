#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include "LidarConfig.hpp"
#include "LidarCore.hpp"
#include "UpdateSecrets.hpp"
#include "WifiSecrets.hpp"

namespace {
WiFiUDP udp;
lidar::Parser parser;
lidar::Assembler<config::kBins> assembler;
uint8_t tx[lidar::kMaxDatagram];
IPAddress destination;
uint16_t destination_port = config::kPort;
uint32_t boot_id, scan_id = 0, sent = 0, tx_fail = 0, overruns = 0, rx_errors = 0;
uint32_t rx_bytes = 0, last_good_ms = 0, status_ms = 0, wifi_retry_ms = 0;
uint32_t packet_baseline = 0, observed_bad = 0, markers = 0;
uint32_t ack_count = 0, last_ack_ms = 0, startup_epoch_ms = 0;
bool udp_ready = false, stream_ready = false, ack_received = false;
bool scan_sent = false;
uint32_t last_scan_sent_ms = 0;
uint8_t ack_window[12]{};
enum class StartupPhase : uint8_t { QueryVersion, Start, LowExposure, Complete };
StartupPhase startup_phase = StartupPhase::QueryVersion;

uint64_t uptimeUs() {
  static uint32_t last = 0;
  static uint64_t upper = 0;
  uint32_t now = micros();
  if (now < last) upper += 1ULL << 32;
  last = now;
  return upper | now;
}

void writeStatusLed(bool on) {
  bool high = config::kStatusLedActiveLow ? !on : on;
  digitalWrite(config::kStatusLedPin, high ? HIGH : LOW);
}

void updateStatusLed(uint32_t now) {
  // No delay: one short pulse per complete scan, or 100 ms each second while offline.
  bool on = WiFi.status() != WL_CONNECTED ? now%1000 < 100 :
      scan_sent && now-last_scan_sent_ms < config::kStatusLedPulseMs;
  static bool previous = false;
  if (on != previous) { writeStatusLed(on); previous = on; }
}

bool sendTo(const uint8_t* data, size_t size, IPAddress ip, uint16_t port) {
  if (!udp_ready || WiFi.status() != WL_CONNECTED) return false;
  if (!udp.beginPacket(ip, port)) { ++tx_fail; return false; }
  if (udp.write(data, size) != size) { udp.endPacket(); ++tx_fail; return false; }
  if (!udp.endPacket()) { ++tx_fail; return false; }
  return true;
}

void sendScan(const lidar::Scan<config::kBins>& scan) {
  ++scan_id;
  if (!udp_ready) return;
  bool all_sent = true;
  for (uint16_t offset = 0; offset < config::kBins;) {
    size_t n = lidar::encode(tx, scan, boot_id, scan_id, uptimeUs(), offset,
        config::kRangeMinMm, config::kRangeMaxMm, parser.good, parser.bad,
        overruns, config::kSparse);
    if (sendTo(tx, n, destination, destination_port)) ++sent;
    else all_sent = false;
    offset += lidar::u16(tx+32);
  }
  if (all_sent) { scan_sent = true; last_scan_sent_ms = millis(); }
}

void beginLidarSerial() {
  Serial.end();
  Serial.setRxBufferSize(config::kSerialBuffer);
  Serial.begin(config::kBaud, SERIAL_8N1);
  Serial.setDebugOutput(false); // GPIO1 TX is connected to the lidar, never log here.
  parser.reset(); assembler.reset();
  packet_baseline = parser.good;
  observed_bad = parser.bad;
  stream_ready = ack_received = false;
  memset(ack_window, 0, sizeof(ack_window));
  startup_epoch_ms = millis();
  startup_phase = StartupPhase::QueryVersion;
}

void acceptPacket(const lidar::Packet& packet) {
  if (!stream_ready) {
    if (parser.good-packet_baseline < 8) return;
    stream_ready = true;
    observed_bad = parser.bad;
    assembler.reset();
  }
  if (parser.bad != observed_bad) { assembler.invalidate(); observed_bad = parser.bad; }
  last_good_ms = millis();
  if (packet.start()) ++markers;
  assembler.accept(packet, uptimeUs(), config::kBaud, config::kRangeMinMm,
                   config::kRangeMaxMm, config::kMountYawDeg, sendScan);
}

void receiveControl() {
  int size = udp.parsePacket();
  if (!size) return;
  uint64_t received = uptimeUs();
  uint8_t control[8];
  int n = udp.read(control, sizeof(control));
  if (size != 8 || n != 8 || memcmp(control, "MLHI", 4)) return;
  destination = udp.remoteIP(); destination_port = udp.remotePort();
  uint8_t reply[28];
  memcpy(reply, "MLSY", 4); lidar::put32(reply+4, boot_id);
  memcpy(reply+8, control+4, 4);
  lidar::put64(reply+12, received); lidar::put64(reply+20, uptimeUs());
  sendTo(reply, sizeof(reply), destination, destination_port);
}

void sendStatus() {
  char msg[640];
  int n = snprintf(msg, sizeof(msg),
    "MLST{\"firmware\":\"m1c1-udp-1\",\"model\":\"MiniV1\",\"boot\":%lu,\"ip\":\"%s\","
    "\"uptime_ms\":%lu,\"rssi\":%d,\"heap\":%u,\"baud\":%lu,\"sample_bytes\":2,\"ready\":%s,"
    "\"stamp_reference\":\"scan_start\",\"rx_bytes\":%lu,\"good_packets\":%lu,\"bad_packets\":%lu,\"overruns\":%lu,"
    "\"rx_errors\":%lu,\"scans\":%lu,\"dropped\":%lu,\"datagrams\":%lu,\"tx_fail\":%lu,"
    "\"last_good_ms\":%lu,\"markers\":%lu,\"startup_phase\":%u,\"ack_count\":%lu,\"ota\":true}",
    (unsigned long)boot_id, WiFi.localIP().toString().c_str(), (unsigned long)millis(),
    WiFi.RSSI(), ESP.getFreeHeap(), (unsigned long)config::kBaud, stream_ready ? "true" : "false",
    (unsigned long)rx_bytes, (unsigned long)parser.good, (unsigned long)parser.bad,
    (unsigned long)overruns, (unsigned long)rx_errors, (unsigned long)scan_id,
    (unsigned long)assembler.dropped, (unsigned long)sent, (unsigned long)tx_fail,
    (unsigned long)last_good_ms, (unsigned long)markers, unsigned(startup_phase),
    (unsigned long)ack_count);
  if (n > 0 && size_t(n) < sizeof(msg)) sendTo((uint8_t*)msg, n, destination, destination_port);
}

void pollStartup(uint32_t now) {
  if (!stream_ready && now-startup_epoch_ms > config::kStartupRetryMs) {
    startup_epoch_ms = now; startup_phase = StartupPhase::QueryVersion; ack_received = false;
  }
  // Preserve the startup sequence verified on this MiniV1, including its initial query.
  if (startup_phase == StartupPhase::QueryVersion && now-startup_epoch_ms > 2000) {
    const uint8_t version[] = {0xaa, 0x55, 0xfc, 0x03};
    Serial.write(version, sizeof(version)); startup_phase = StartupPhase::Start;
  } else if (startup_phase == StartupPhase::Start && now-startup_epoch_ms > 4000) {
    const uint8_t start[] = {0xaa, 0x55, 0xf0, 0x0f};
    Serial.write(start, sizeof(start)); startup_phase = StartupPhase::LowExposure;
  } else if (startup_phase == StartupPhase::LowExposure && ack_received && now-last_ack_ms > 5000) {
    const uint8_t low[] = {0xaa, 0x55, 0xf1, 0x0e};
    Serial.write(low, sizeof(low)); startup_phase = StartupPhase::Complete;
  }
}
}  // namespace

void setup() {
  boot_id = os_random();
  writeStatusLed(false);
  pinMode(config::kStatusLedPin, OUTPUT);
  destination.fromString(config::kFallbackHost);
  // MiniV1 is UART controlled. Keep the adapter's unused PWM outputs inactive.
  pinMode(4, INPUT); pinMode(5, INPUT);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);
  WiFi.hostname("miniv1-lidar");
  WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);
  ArduinoOTA.setHostname("miniv1-lidar");
  ArduinoOTA.setPassword(LIDAR_OTA_PASSWORD);
  ArduinoOTA.onStart([] { assembler.invalidate(); });
  ArduinoOTA.begin(false);
  beginLidarSerial();
}

void loop() {
  uptimeUs();
  if (Serial.hasOverrun()) { ++overruns; assembler.invalidate(); }
  if (Serial.hasRxError()) { ++rx_errors; assembler.invalidate(); }
  unsigned budget = 2048;
  while (budget-- && Serial.available()) {
    uint8_t byte = Serial.read(); ++rx_bytes;
    memmove(ack_window, ack_window+1, sizeof(ack_window)-1);
    ack_window[sizeof(ack_window)-1] = byte;
    if (lidar::isStartAck(ack_window)) { ack_received = true; ++ack_count; last_ack_ms = millis(); }
    parser.feed(byte, acceptPacket);
    if (stream_ready && parser.bad != observed_bad) { assembler.invalidate(); observed_bad = parser.bad; }
  }
  uint32_t now = millis();
  if (stream_ready && now-last_good_ms > config::kSerialTimeoutMs) beginLidarSerial();
  pollStartup(now);
  if (WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.handle();
    if (!udp_ready) udp_ready = udp.begin(config::kPort);
    if (udp_ready) {
      receiveControl();
      if (now-status_ms >= 1000) { status_ms = now; sendStatus(); }
    }
  } else {
    if (udp_ready) { udp.stop(); udp_ready = false; }
    if (now-wifi_retry_ms > 15000) { wifi_retry_ms = now; WiFi.reconnect(); }
  }
  updateStatusLed(millis());
  yield();
}
