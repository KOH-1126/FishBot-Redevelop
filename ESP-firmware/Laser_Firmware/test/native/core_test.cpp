#include "LidarCore.hpp"
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
using namespace lidar;

std::vector<uint8_t> frame(bool start, unsigned count, float first, float last, uint16_t mm=1000) {
  std::vector<uint8_t> b(10+2*count);
  b[0]=0xaa; b[1]=0x55; b[2]=start; b[3]=count;
  put16(b.data()+4, (unsigned(first*64)<<1)|1);
  put16(b.data()+6, (unsigned(last*64)<<1)|1);
  uint16_t cs=0x55aa ^ u16(b.data()+2) ^ u16(b.data()+4) ^ u16(b.data()+6);
  for (unsigned i=0; i<count; ++i) {
    put16(b.data()+10+i*2, mm*4);
    cs ^= u16(b.data()+10+i*2);
  }
  put16(b.data()+8,cs);
  return b;
}

unsigned writeFixture(const std::string& name, const Scan<720>& scan, bool sparse) {
  FILE* f=std::fopen(name.c_str(),"wb"); assert(f);
  uint8_t out[1200]; unsigned parts=0;
  for (uint16_t off=0; off<720;) {
    auto n=encode(out,scan,7,8,2000000,off,100,6000,99,0,0,sparse);
    assert(n<=1200);
    uint8_t len[2]; put16(len,n);
    std::fwrite(len,1,2,f); std::fwrite(out,1,n,f);
    off+=u16(out+32); ++parts;
  }
  std::fclose(f);
  return parts;
}

void testScanTimestampUsesStartMarker() {
  Assembler<720> assembler;
  constexpr uint64_t first_marker_us = 1000000;
  constexpr uint64_t period_us = 100000;
  constexpr uint32_t baud = 115200;
  unsigned scans = 0;
  auto emit = [&](const Scan<720>& scan) {
    uint8_t encoded[kMaxDatagram];
    const uint64_t marker_us = first_marker_us + scans * period_us;
    assert(scan.period_us == period_us);
    assert(encode(encoded, scan, 7, scans, marker_us + period_us, 0, 100, 6000,
                  0, 0, 0, true) > 0);
    const uint8_t* timestamp = encoded + 16;
    uint64_t stamp_us = 0;
    for (unsigned i = 0; i < 8; ++i) stamp_us |= uint64_t(timestamp[i]) << (8 * i);
    assert(stamp_us == marker_us);
    ++scans;
  };
  auto accept = [&](const std::vector<uint8_t>& bytes, uint64_t time_us) {
    const uint64_t wire_us = uint64_t(bytes.size()) * 10000000 / baud;
    assembler.accept(Packet{bytes.data()}, time_us + wire_us, baud, 100, 6000, 0, emit);
  };

  // A missing return at raw zero changes which end of the scan is closest to zero
  // after distance correction. The timestamp must still refer to the same marker.
  for (unsigned i = 0; i < 3; ++i) {
    const uint64_t marker_us = first_marker_us + i * period_us;
    accept(frame(true, 1, 0, 0, i == 1 ? 1000 : 0), marker_us);
    for (unsigned angle = 1; angle < 351; angle += 10) {
      accept(frame(false, 10, angle, angle + 9), marker_us + (angle + 9) * period_us / 360);
    }
    accept(frame(false, 9, 351, 359), marker_us + 359 * period_us / 360);
    accept(frame(false, 1, 360, 360, 0), marker_us + period_us - 100);
  }
  accept(frame(true, 1, 0, 0), first_marker_us + 3 * period_us);
  assert(scans == 3);
}

int main(int argc, char** argv) {
  testScanTimestampUsesStartMarker();
  assert((crc32((const uint8_t*)"123456789",9)^0xffffffffU)==0xcbf43926);
  assert(std::fabs(correction(1000)-10.9442)<0.001);
  {
    uint8_t ack[]={0xaa,0x55,0x50,7,0,0,0,0,0,0,0,0xa8};
    assert(isStartAck(ack)); ack[11]^=1; assert(!isStartAck(ack));
  }
  {
    // Complete frame recorded from this MiniV1 before replacement firmware.
    const uint8_t actual[]={0xaa,0x55,0x01,0x01,0xbf,0x00,0xbf,0x00,0xa7,0x6c,0x0c,0x38};
    Parser parser; unsigned n=0;
    for (auto byte:actual) parser.feed(byte,[&](const Packet& p) {
      ++n; assert(p.start()); assert(p.distance(0)==3587); assert(p.first()==1.484375f);
    });
    assert(n==1);
  }
  {
    // Actual MiniV1 tail packet, with an unwrapped 360.40625-degree end angle.
    const uint8_t actual[]={0xaa,0x55,0x00,0x12,0x6d,0xac,0x35,0xb4,0x8a,0x5f,0xdc,0x1c,0xb4,0x1c,0x00,0x00,0x60,0x3b,0x40,0x3b,0xf8,0x3a,0xc0,0x3a,0x54,0x3a,0x1c,0x3a,0x00,0x00,0xcc,0x39,0xbc,0x39,0xa8,0x39,0x8c,0x39,0x68,0x39,0x54,0x39,0x20,0x39,0x08,0x39};
    Parser parser; unsigned n=0;
    for (auto byte:actual) parser.feed(byte,[&](const Packet& p) {
      ++n; assert(p.count()==18); assert(p.first()==344.84375f); assert(p.span()==15.5625f);
    });
    assert(n==1 && parser.bad==0);
  }
  {
    // A live marker had FSA=LSA=0xb483 (361.015625 degrees).
    auto b=frame(true,1,361.015625f,361.015625f,1942);
    Parser parser; unsigned n=0;
    for (auto c:b) parser.feed(c,[&](const Packet& p) {
      ++n; assert(p.start()); assert(p.first()==1.015625f); assert(p.span()==0);
    });
    assert(n==1 && parser.bad==0);
  }
  {
    Parser parser; unsigned n=0;
    auto cb=[&](const Packet& p) { ++n; assert(p.count()==25); assert(p.distance(0)==1000); };
    auto good=frame(false,25,350,10), broken=good;
    broken.back()^=0x80;
    for (auto c:broken) parser.feed(c,cb);
    for (auto c:good) parser.feed(c,cb);
    assert(n==1 && parser.bad>0);
    auto embedded=frame(false,255,0,50);
    uint16_t cs=u16(embedded.data()+8) ^ u16(embedded.data()+10) ^ 0x55aa;
    put16(embedded.data()+10,0x55aa); put16(embedded.data()+8,cs);
    for (auto c:embedded) parser.feed(c,[&](const Packet& p) { ++n; assert(p.count()==255); });
    assert(n==2);
  }
  Assembler<720> assembler; unsigned scans=0;
  auto emit=[&](const Scan<720>& s) {
    ++scans; assert(s.period_us==144000); assert(s.points>=350);
    assert(s.ranges[0]==1000); assert(s.ranges[1]==0);
    if (argc>1) {
      assert(writeFixture(argv[1],s,false)==2);
      assert(writeFixture(std::string(argv[1])+".sparse",s,true)==1);
    }
  };
  float corr=correction(1000);
  auto consume=[&](bool start,unsigned count,float a,float b,uint64_t t) {
    auto bytes=frame(start,count,wrap(a+corr),wrap(b+corr));
    uint64_t wire=uint64_t(bytes.size())*10000000/115200;
    assembler.accept(Packet{bytes.data()},t+wire,115200,100,6000,0,emit);
  };
  consume(true,1,0,0,1000000);
  for (unsigned k=1; k<360; k+=10) consume(false,10,k,k+9,1000000+(k+9)*400);
  consume(true,1,0,0,1144000);
  assert(scans==1);
  assembler.invalidate();
  for (unsigned k=1; k<360; k+=10) consume(false,10,k,k+9,1144000+(k+9)*400);
  consume(true,1,0,0,1288000);
  assert(scans==1 && assembler.dropped==1);
  // Missing tail packets are detected at the next boundary.
  for (unsigned k=1; k<340; k+=10) consume(false,10,k,k+9,1288000+(k+9)*400);
  consume(true,1,0,0,1432000);
  assert(scans==1 && assembler.dropped==2);
  // A missing marker must not combine two revolutions.
  for (unsigned turn=0; turn<2; ++turn)
    for (unsigned k=1; k<360; k+=10) consume(false,10,k,k+9,1432000+turn*144000+(k+9)*400);
  consume(true,1,0,0,1720000);
  assert(scans==1 && assembler.dropped==3);
  if (argc>1) {
    Scan<720> dense;
    dense.start_us=1000000; dense.period_us=144000; dense.points=720;
    for (auto& range:dense.ranges) range=1000;
    assert(writeFixture(std::string(argv[1])+".dense-sparse",dense,true)==2);
  }
  std::puts("MiniV1 core: recorded packets, checksum/resync, geometry, scan boundaries, CRC and wire fixtures passed");
}
