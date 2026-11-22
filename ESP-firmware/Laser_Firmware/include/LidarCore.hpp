#pragma once
// Standalone sensor/protocol code: deliberately independent of Arduino and ROS.
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lidar {
inline uint16_t u16(const uint8_t* p) { return p[0] | (uint16_t(p[1]) << 8); }
inline void put16(uint8_t* p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
inline void put32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = v >> (8*i); }
inline void put64(uint8_t* p, uint64_t v) { for (int i = 0; i < 8; ++i) p[i] = v >> (8*i); }
inline float wrap(float a) { a = std::fmod(a, 360.0f); return a < 0 ? a + 360 : a; }
inline float correction(float mm) {
  return mm > 0 ? std::atan(19.16f * (mm - 90.15f) / (90.15f * mm)) * 57.2957795131f : 0;
}
inline bool isStartAck(const uint8_t* p) {
  if (p[0] != 0xaa || p[1] != 0x55 ||
      p[2] != 0x50 || p[3] != 7) return false;
  uint8_t checksum = 0;
  for (unsigned i = 0; i < 12; ++i) checksum ^= p[i];
  return checksum == 0;
}
inline uint32_t crc32(const uint8_t* p, size_t n, uint32_t crc = 0xffffffffU) {
  for (size_t i = 0; i < n; ++i) {
    crc ^= p[i];
    for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1)));
  }
  return crc;  // Final XOR is applied by the caller, after all segments.
}

struct Packet {
  const uint8_t* bytes;
  uint8_t count() const { return bytes[3]; }
  bool start() const { return bytes[2] & 1; }
  float first() const { return wrap((u16(bytes+4) >> 1) / 64.0f); }
  float span() const { return wrap((u16(bytes+6) >> 1) / 64.0f - first()); }
  float distance(unsigned i) const {
    const uint8_t* s = bytes + 10 + i*2;
    return u16(s) / 4.0f;
  }
};

// Length-directed parsing. Embedded AA 55 is ordinary payload; on corruption
// slide by one byte and search again, retaining the remaining buffered bytes.
class Parser {
 public:
  uint32_t good = 0, bad = 0;
  void reset() { used_ = 0; }
  template<class Callback> void feed(uint8_t byte, Callback cb) {
    if (used_ == sizeof(buf_)) { discard(1); ++bad; }
    buf_[used_++] = byte;
    for (;;) {
      if (used_ < 2) return;
      if (buf_[0] != 0xaa || buf_[1] != 0x55) { discard(1); continue; }
      if (used_ < 10) return;
      unsigned n = buf_[3];
      if (!n || !(u16(buf_+4)&1) || !(u16(buf_+6)&1) ||
          // Legacy packets and even ring markers can carry unwrapped angles >360.
          (u16(buf_+4)>>1) >= 420*64 || (u16(buf_+6)>>1) >= 420*64 ||
          ((buf_[2]&1) && n != 1)) { ++bad; discard(1); continue; }
      unsigned length = 10 + n*2;
      if (used_ < length) return;
      uint16_t cs = 0x55aa ^ u16(buf_+2) ^ u16(buf_+4) ^ u16(buf_+6);
      for (unsigned i = 0; i < n; ++i) {
        const uint8_t* s = buf_ + 10 + i*2;
        cs ^= u16(s);
      }
      if (cs != u16(buf_+8)) { ++bad; discard(1); continue; }
      ++good;
      cb(Packet{buf_});
      discard(length);
    }
  }
 private:
  uint8_t buf_[10 + 255*2]{};
  size_t used_ = 0;
  void discard(size_t n) { used_ -= n; std::memmove(buf_, buf_+n, used_); }
};

template<unsigned Bins> struct Scan {
  uint16_t ranges[Bins]{};
  uint64_t start_us = 0, ray0_us = 0;
  uint32_t period_us = 0;
  uint16_t points = 0;
};

template<unsigned Bins> class Assembler {
 public:
  Scan<Bins> scan;
  uint32_t dropped = 0;
  void invalidate() { dirty_ = true; }
  void reset() { active_ = false; dirty_ = false; }
  // now_us: receipt of the packet's last byte; subtract UART serialization.
  template<class Callback> void accept(const Packet& p, uint64_t now_us, uint32_t baud,
                                       uint16_t min_mm, uint16_t max_mm, float yaw, Callback cb) {
    const uint64_t wire = uint64_t(10 + p.count()*2)*10000000ULL / baud;
    const uint64_t last_ray = now_us > wire ? now_us - wire : 0;
    if (p.start()) {
      if (active_) {
        uint64_t dt = last_ray - scan.start_us;
        float closing_gap = wrap(p.first() - last_angle_);
        float turn = travel_ + closing_gap;
        if (!dirty_ && closing_gap <= 12 && turn >= 348 && turn <= 372 &&
            dt >= 50000 && dt <= 500000 && scan.points >= 100) {
          scan.period_us = uint32_t(dt);
          if (!scan.ray0_us) scan.ray0_us = scan.start_us;
          cb(scan);
          previous_period_ = scan.period_us;
        } else ++dropped;
      }
      scan = Scan<Bins>{};
      scan.start_us = last_ray;
      active_ = true; dirty_ = false; travel_ = 0; last_angle_ = p.first(); ray0_error_ = 360;
    }
    if (!active_) return;
    float gap = wrap(p.first() - last_angle_);
    if (gap > 12 || p.span() > 60) dirty_ = true;
    travel_ += gap + p.span();
    last_angle_ = wrap(p.first()+p.span());
    scan.points += p.count();
    for (unsigned i = 0; i < p.count(); ++i) {
      float phase = p.count() > 1 ? p.span()*i/(p.count()-1) : 0;
      float mm = p.distance(i);
      float angle = wrap(-(p.first()+phase-correction(mm))+yaw);
      // Nearest angular bin; keep the closest return if samples collide.
      unsigned bin = unsigned(angle*Bins/360 + 0.5f) % Bins;
      float ray_error = angle < 180 ? angle : 360-angle;
      if (ray_error < ray0_error_) {
        uint64_t back = uint64_t((p.span()-phase)*previous_period_/360.0f);
        scan.ray0_us = last_ray > back ? last_ray-back : last_ray;
        ray0_error_ = ray_error;
      }
      if (mm < min_mm || mm > max_mm) continue;
      uint16_t d = uint16_t(mm+0.5f);
      if (!scan.ranges[bin] || d < scan.ranges[bin]) {
        scan.ranges[bin] = d;
      }
    }
  }
 private:
  bool active_ = false, dirty_ = false;
  float last_angle_ = 0, travel_ = 0, ray0_error_ = 360;
  uint32_t previous_period_ = 142857;
};

constexpr unsigned kHeader = 64, kMaxDatagram = 1200;
template<unsigned Bins> size_t encode(uint8_t* out, const Scan<Bins>& s, uint32_t boot,
    uint32_t id, uint64_t send_us, uint16_t offset, uint16_t min_mm,
    uint16_t max_mm, uint32_t good, uint32_t bad, uint32_t overruns, bool sparse = false) {
  constexpr unsigned stride = 2;
  unsigned count = 0;
  if (sparse) {
    unsigned present = 0;
    while (offset+count < Bins) {
      unsigned next_present = present + (s.ranges[offset+count] != 0);
      if (kHeader+(count+8)/8+next_present*stride > kMaxDatagram) break;
      present = next_present; ++count;
    }
  } else {
    count = (kMaxDatagram-kHeader)/stride;
    if (count > Bins-offset) count = Bins-offset;
  }
  std::memset(out, 0, kHeader);
  std::memcpy(out, "MLSC", 4); out[4] = 1; out[5] = sparse ? 2 : 0;
  put16(out+6, kHeader); put32(out+8, boot); put32(out+12, id);
  put64(out+16, s.ray0_us); put32(out+24, s.period_us);
  put16(out+28, Bins); put16(out+30, offset); put16(out+32, count); put16(out+34, s.points);
  put32(out+36, good); put32(out+40, bad); put32(out+44, overruns);
  put64(out+48, send_us); put16(out+56, min_mm); put16(out+58, max_mm);
  unsigned mask_bytes = sparse ? (count+7)/8 : 0;
  std::memset(out+kHeader, 0, mask_bytes);
  size_t length = kHeader+mask_bytes;
  for (unsigned i = 0; i < count; ++i) {
    if (sparse) {
      if (!s.ranges[offset+i]) continue;
      out[kHeader+i/8] |= 1U << (i%8);
    }
    put16(out+length, s.ranges[offset+i]); length += 2;
  }
  put32(out+60, crc32(out+kHeader, length-kHeader, crc32(out, 60)) ^ 0xffffffffU);
  return length;
}
}  // namespace lidar
