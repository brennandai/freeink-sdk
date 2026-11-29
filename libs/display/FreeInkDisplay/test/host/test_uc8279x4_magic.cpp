#include <algorithm>
#include <cassert>
#include <vector>

#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Uc8279X4Driver.h"
#undef private
#include "src/lut/Uc8279X4GcLuts.h"

namespace {
using namespace freeink;
using Bytes = std::vector<uint8_t>;

Bytes commands(const EpdBus& bus) {
  Bytes result;
  for (const auto& w : bus.writes) result.push_back(w.command);
  return result;
}

const Bytes& last(const EpdBus& bus, uint8_t command) {
  auto it = std::find_if(bus.writes.rbegin(), bus.writes.rend(), [=](const auto& w) { return w.command == command; });
  assert(it != bus.writes.rend());
  return it->bytes;
}

void expectPlane(const Bytes& wire, uint8_t color) {
  assert(wire.size() == 60000);
  assert(std::all_of(wire.begin(), wire.begin() + 12000, [](uint8_t b) { return b == 0xff; }));
  assert(std::all_of(wire.begin() + 12000, wire.end(), [=](uint8_t b) { return b == color; }));
}

void expectGraySettleBank(const EpdBus& bus) {
  // Stock PRE_BW_MID doses, including the normally late four-frame BB pulse.
  for (unsigned row = 0; row < 5; ++row) {
    const uint8_t drive = row == 2 ? 0x80 : row == 3 ? 0x40 : 0;
    Bytes expected = {1, 6, 1, 6, 6, 1, 1, 1, 2, 4, 0, 0, 1, 1};
    for (unsigned slot : {1, 2, 3, 4, 8, 9}) expected[slot] |= drive;
    if (row == 1) expected[2] |= 0x80;
    if (row == 4) expected[9] |= 0x40;
    expected.resize(42);
    assert(last(bus, 0x20 + row) == expected);
  }
}

// Decode the bus uploads into one rail selector per frame, independently of
// the production phase layout. VCOM, WW and KK must be idle at every frame.
void expectMagicBank(const EpdBus& bus) {
  for (uint8_t reg = 0x20; reg <= 0x24; ++reg) {
    const auto& lut = last(bus, reg);
    assert(lut.size() == 42);
    Bytes frames;
    for (size_t offset = 0; offset < lut.size(); offset += 7) {
      if (lut[offset] == 0) {
        assert(std::all_of(lut.begin() + offset, lut.end(), [](uint8_t b) { return b == 0; }));
        break;
      }
      assert(lut[offset] == 1 && lut[offset + 5] == 1 && lut[offset + 6] == 1);
      for (unsigned phase = 1; phase <= 4; ++phase) {
        const auto byte = lut[offset + phase];
        frames.insert(frames.end(), byte & 0x3f, byte >> 6);
      }
    }
    assert(frames.size() == 25);
    const int target = reg == 0x22 ? 2 : reg == 0x23 ? 1 : 0;
    for (unsigned i = 0; i < frames.size(); ++i) {
      const bool drive = EXPECTED_MAGIC_PULSES == 1 ? i < 21 : i < 7 || (i >= 9 && i < 16) || i >= 18;
      assert(frames[i] == (drive ? target : 0));
    }
  }
}

void expectRefusal(FreeInkDisplay& d) {
  d._bus.clear();
  assert(!d.tryDisplayMagicPass());
  assert(d._bus.writes.empty());
}

void expectMagic(FreeInkDisplay& d, uint8_t color, bool turnOff = false) {
  auto& bus = d._bus;
  bus.clear();
  const auto* draw = d.getFrameBuffer();
  assert(d.tryDisplayMagicPass(turnOff));
  assert(draw == d.getFrameBuffer());
  Bytes expected = {0x13, 0x91, 0x90, 0x00, 0x03, 0xe1, 0x50, 0xe0, 0xe5,
                    0x20, 0x21, 0x22, 0x23, 0x24, 0x12, 0x92, 0x10};
  if (turnOff) expected.push_back(0x02);
  assert(commands(bus) == expected);
  const auto refresh = std::find(expected.begin(), expected.end(), 0x12);
  const size_t afterRefresh = (refresh - expected.begin()) + 1;
  assert(std::count(bus.busyWaitWriteCounts.begin(), bus.busyWaitWriteCounts.end(), afterRefresh) == 1);
  assert(last(bus, 0x00) == Bytes({0x37, 0x4d}));
  assert(last(bus, 0x90) == Bytes({0, 0, 3, 0x1f, 0, 120, 2, 0x57, 1}));
  assert(last(bus, 0x50) == Bytes{0xd7} && last(bus, 0xe5) == Bytes{0x5a});
  expectMagicBank(bus);
  expectPlane(last(bus, 0x13), color);
  assert(last(bus, 0x10) == last(bus, 0x13));
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  assert(std::equal(draw, draw + d.getBufferSize(), d.frameBufferActive));
#endif
}

void testGray(FreeInkDisplay& d, GrayscaleMode mode, bool text) {
  const Bytes low(48000, 0x30), high(48000, 0x3c);
  d.clearScreen(0x03);
  d.displayBuffer(FreeInkDisplay::FULL_REFRESH);
  d.clearScreen(0x03);
  d.setReaderRefresh(text);
  assert(d.displayGrayscaleBase(mode, FreeInkDisplay::FAST_REFRESH));
  d.copyGrayscaleBuffers(low.data(), high.data());
  d._bus.clear();
  d.displayGrayBuffer();
  if (text) {
    // Stable's text block is installed while off and kept for status-bar AA.
    assert(last(d._bus, 0x00) == Bytes({0x37, 0x48}));
    assert(last(d._bus, 0x82) == Bytes{0x26});
    d._bus.clear();
    assert(d.displayGrayscaleWindow(0, 0, 8, 1));
    const auto updates = commands(d._bus);
    assert(std::count(updates.begin(), updates.end(), 0x01) == 0);
    expectRefusal(d);
  }
  d.cleanupGrayscaleBuffers(d.getFrameBuffer());
  expectRefusal(d);
  if (mode == GrayscaleMode::Overlay || mode == GrayscaleMode::ImageOverlay) {
    d._bus.clear();
    d.displayBuffer(FreeInkDisplay::FAST_REFRESH);
    if (mode == GrayscaleMode::ImageOverlay) expectGraySettleBank(d._bus);
    else assert(last(d._bus, 0x00) == Bytes({0x17, 0x4d}));  // text voltages required OTP
    expectRefusal(d);  // the Fast paint did not discharge the strong-clean obligation
  }
  d._bus.clear();
  d.preferQuickClean();
  d.displayBuffer(FreeInkDisplay::FULL_REFRESH);
  const auto& strong = kUc8279X4GcMergedStrong[4];
  assert(last(d._bus, 0x24) == Bytes(strong.data, strong.data + UC8279X4_GC_LUT_LEN));
  d.clearScreen(0x6e);
  expectMagic(d, 0x6e);
}
}  // namespace

void testUc8279X4Magic() {
  const auto saved = BoardConfig::ACTIVE;
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::UC8279;
  BoardConfig::ACTIVE.displayControllerVariant = 2;
  FreeInkDisplay d(1, 2, 3, 4, 5, 6);
  Uc8279X4Driver driver;
  expectRefusal(d);
  d._driver = &driver;
  d.begin();  // run_pro's driver-selector flags leave the injected real driver selected
  d.skipInitialResync();
  expectRefusal(d);
  d.clearScreen(0x5a);
  d.displayBuffer(FreeInkDisplay::FULL_REFRESH);
  expectPlane(last(d._bus, 0x10), 0x5a);

  for (auto variant : {0, 1, 3, 0x67, 0x68, 0x69, 0xff}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    expectRefusal(d);
  }
  BoardConfig::ACTIVE.displayControllerVariant = 2;
  for (auto board : {BoardConfig::Board::XteinkX4Classic, BoardConfig::Board::XteinkX4, BoardConfig::Board::XteinkX3}) {
    BoardConfig::ACTIVE.board = board;
    expectRefusal(d);
  }
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::UC8179;
  expectRefusal(d);
  BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::UC8279;
  if (EXPECTED_GC_WAVEFORM != 2) {
    expectRefusal(d);
  } else {
    // 0x5a -> 0xa6 -> 0x5a exercises all four OLD/NEW rows in both directions.
    // expectMagic checks the wire LUT and the committed OLD plane after each turn.
    d.clearScreen(0xa6);
    expectMagic(d, 0xa6);
    d.clearScreen(0x5a);
    expectMagic(d, 0x5a);
    d.clearScreen(0xc3);
    expectMagic(d, 0xc3);
    d.clearScreen(0x5a);
    expectMagic(d, 0x5a, true);
    d.clearScreen(0x35);
    expectRefusal(d);  // no hidden same-color DU prime in a selective refresh
    d.displayBuffer(FreeInkDisplay::FULL_REFRESH);
    d.clearScreen(0xc3);
    expectMagic(d, 0xc3);
    d._bus.clear();
    d.clearScreen(0xf1);
    d.displayBuffer(FreeInkDisplay::FAST_REFRESH);
    assert(commands(d._bus) == Bytes({0x13, 0x50, 0xe0, 0xe5, 0x03, 0xe1, 0x91, 0x90, 0x00, 0x12, 0x92, 0x10}));
    expectPlane(last(d._bus, 0x10), 0xf1);

    d.clearScreen(0x13);
    d.displayBufferAsync();
    d.clearScreen(0x72);  // redraw-safe async: drain must seed from 0x13, Magic must send 0x72
    d._bus.clear();
    assert(d.tryDisplayMagicPass() && !d.isRefreshPending());
    assert(d._bus.writes[0].command == 0x92 && d._bus.writes[1].command == 0x10);
    expectPlane(d._bus.writes[1].bytes, 0x13);
    expectPlane(last(d._bus, 0x13), 0x72);
    expectPlane(last(d._bus, 0x10), 0x72);

    d.displayBufferAsync();
    d.requestResync();
    d._bus.clear();
    assert(!d.tryDisplayMagicPass() && !d.isRefreshPending());
    assert(commands(d._bus) == Bytes({0x92, 0x10}));  // only finish the in-flight refresh
    d.displayBuffer(FreeInkDisplay::FULL_REFRESH);
    d.setInverted(true);
    expectRefusal(d);
    d.displayBuffer(FreeInkDisplay::FULL_REFRESH);
    expectRefusal(d);
    d.setInverted(false);
    expectRefusal(d);

    testGray(d, GrayscaleMode::Overlay, true);
    testGray(d, GrayscaleMode::Overlay, true);  // a B/W OTP prime replaced the previous text voltages
    testGray(d, GrayscaleMode::ImageOverlay, false);
    testGray(d, GrayscaleMode::Direct, false);
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
    assert(d.releaseSecondaryBuffer());
    d.clearScreen(0xa2);
    d.displayBufferAsync();
    assert(!d.isRefreshPending());
    expectPlane(last(d._bus, 0x10), 0xa2);
    d.clearScreen(0x3a);
    assert(d.tryDisplayMagicPass());
    expectPlane(last(d._bus, 0x10), 0x3a);
    assert(d.reallocSecondaryBuffer());
#endif
    d.copyGrayscaleMsbBuffers(d.getFrameBuffer());  // even an unpaired raw plane upload breaks equality
    expectRefusal(d);
    d.displayBuffer(FreeInkDisplay::FULL_REFRESH);
    d.deepSleep();
    expectRefusal(d);
    d.begin();
    expectRefusal(d);
  }
  d.releaseBuffers();
  expectRefusal(d);
  free(driver._grayBase);
  BoardConfig::ACTIVE = saved;
}
