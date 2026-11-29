#include <algorithm>
#include <cassert>
#include <vector>
// Inspect private state without adding test-only methods to the SDK API.
#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Uc8279X4Driver.h"
#undef private
#include "BoardConfig.h"
#include "src/lut/Uc8279X4GcLuts.h"

using namespace freeink;
using Bytes = std::vector<uint8_t>;

static uint8_t lastRegister(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command && !i->bytes.empty()) return i->bytes[0];
  assert(false);
  return 0;
}

static const Bytes& lastPlane(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command) return i->bytes;
  assert(false);
  static const Bytes empty;
  return empty;
}

static Bytes frame(unsigned seed) {
  Bytes b(48000);
  for (size_t i = 0; i < b.size(); ++i) b[i] = uint8_t((i * 37 + i / 100 * 11 + seed) ^ (i >> 8));
  return b;
}

static const Uc8279X4GcLut* expectedGcBank(bool strong) {
  if (EXPECTED_GC_WAVEFORM == 1) return kUc8279X4GcControl;
  if (EXPECTED_GC_WAVEFORM == 2) return strong ? kUc8279X4GcMergedStrong : kUc8279X4GcMerged;
  return nullptr;
}

static Bytes commandsOf(const EpdBus& bus) {
  Bytes commands;
  for (const auto& w : bus.writes) commands.push_back(w.command);
  return commands;
}

// The stock DU a register GC runs first after PON so the controller holds the
// OTP drive settings rather than its MTP power-on defaults.
static Bytes primeCommands() { return {0x50, 0xe0, 0xe5, 0x03, 0xe1, 0x04, 0x91, 0x90, 0x00, 0x12, 0x92}; }

static Bytes gcCommands(bool powerOn, bool registerGc) {
  Bytes expected = {0x13, 0x10};
  const bool prime = powerOn && registerGc;
  if (prime) {
    const Bytes primeDu = primeCommands();
    expected.insert(expected.end(), primeDu.begin(), primeDu.end());
  }
  for (uint8_t command : {0x50, 0xe0, 0xe5}) expected.push_back(command);
  if (powerOn && !prime) expected.push_back(0x04);
  expected.push_back(0x00);
  if (registerGc)
    for (uint8_t reg = 0x20; reg <= 0x24; ++reg) expected.push_back(reg);
  expected.push_back(0x12);
  expected.push_back(0x10);
  return expected;
}

// Half seeds OLD with the complement of the visible rows and white padding.
static void assertScrubSeed(const Bytes& old, const Bytes& page) {
  assert(old.size() == 60000);
  for (unsigned y = 0; y < 600; ++y)
    for (unsigned x = 0; x < 100; ++x) {
      assert(old[y * 100 + x] == (y >= 120 ? uint8_t(~page[(y - 120) * 100 + x]) : 0xff));
    }
}

// The register GC seeds OLD with the target so only WW/KK rows run; the OTP GC
// keeps the stock white seed (Full/promoted Fast) and complement scrub (Half).
static void assertGcSeed(const EpdBus& bus, const Bytes& page, bool registerGc, RefreshMode mode) {
  const Bytes& old = bus.writes[1].bytes;
  if (registerGc) {
    assert(old == bus.writes[0].bytes);
  } else if (mode == RefreshMode::Half) {
    assertScrubSeed(old, page);
  } else {
    assert(old == Bytes(60000, 0xff));
  }
}

// Full-width B/W drive registers remain the factory values, except the PSR LUT source.
static void checkGcRegisters(const EpdBus& bus, bool registerGc, bool strong) {
  assert(lastRegister(bus, 0x50) == 0x97);
  assert(lastRegister(bus, 0xe0) == 0x02);
  assert(lastRegister(bus, 0xe5) == 0x1e);
  const auto& psr = lastPlane(bus, 0x00);
  assert(psr == Bytes({uint8_t(registerGc ? 0x37 : 0x17), 0x4d}));
  const Uc8279X4GcLut* bank = registerGc ? expectedGcBank(strong) : nullptr;
  unsigned luts = 0;
  for (const auto& w : bus.writes) {
    if (w.command < 0x20 || w.command > 0x24) continue;
    assert(bank != nullptr);
    const auto& row = bank[w.command - 0x20];
    assert(row.reg == w.command);
    assert(w.bytes == Bytes(row.data, row.data + UC8279X4_GC_LUT_LEN));
    if (EXPECTED_GC_WAVEFORM == 2) {
      // Decode the wire row independently: invert, four idle frames, then an
      // uninterrupted drive to the final color. No late tail on either rail.
      const uint8_t target = w.command == 0x20 ? 0 : (w.command <= 0x22 ? 2 : 1);
      const uint8_t opposite = target == 0 ? 0 : 3 - target;
      const unsigned framesPerDirection = strong ? 32 : 20;
      Bytes expected(framesPerDirection, opposite), actual;
      expected.insert(expected.end(), 4, 0);
      expected.insert(expected.end(), framesPerDirection, target);
      for (unsigned group = 0; group < 7; ++group) {
        const auto* phase = w.bytes.data() + group * 7;
        if (!phase[0]) {
          assert(std::all_of(phase, w.bytes.data() + w.bytes.size(), [](uint8_t byte) { return byte == 0; }));
          break;
        }
        assert(phase[0] == 1 && phase[5] == 1 && phase[6] == 1);
        for (unsigned i = 1; i <= 4; ++i) actual.insert(actual.end(), phase[i] & 0x3f, phase[i] >> 6);
      }
      assert(actual == expected);
    }
    ++luts;
  }
  assert(luts == (bank != nullptr ? UC8279X4_GC_LUT_COUNT : 0u));
}

static void testGcOnBoard(BoardConfig::Board board) {
  BoardConfig::ACTIVE.board = board;
  BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::UC8279;
  const auto page = frame(51);
  for (uint8_t variant : {0x02, 0x03, 0x67, 0x68, 0x69, 0xff}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    const bool registerGc = board == BoardConfig::Board::XteinkX4Pro && variant == 0x02 && expectedGcBank(false);
    Uc8279X4Driver driver;
    FreeInkDisplay display(1, 2, 3, 4, 5, 6);
    assert(!display.supportsPageTurnCleanup());
    display._driver = &driver;
    assert(display.supportsPageTurnCleanup() == (registerGc && EXPECTED_GC_WAVEFORM == 2));
    auto& bus = display._bus;
    driver.begin(bus);
    bus.clear();
    // The first paint after begin() is a promoted Fast; it must take the same GC.
    display.preferQuickClean();
    driver.display(bus, page.data(), nullptr, RefreshMode::Fast, false);
    assert(commandsOf(bus) == gcCommands(true, registerGc));
    assert(lastPlane(bus, 0x13).size() == 60000);
    if (registerGc) {
      // The priming DU runs the OTP partial (REG cleared) before the register GC.
      const auto psr = std::find_if(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x00; });
      assert(psr != bus.writes.end() && psr->bytes == Bytes({0x17, 0x4d}));
    }
    assertGcSeed(bus, page, registerGc, RefreshMode::Fast);
    checkGcRegisters(bus, registerGc, true);
    for (auto mode : {RefreshMode::Full, RefreshMode::Half}) {
      for (bool quick : {false, true}) {
        bus.clear();
        if (quick) display.preferQuickClean();
        driver.display(bus, page.data(), nullptr, mode, false);
        assert(commandsOf(bus) == gcCommands(false, registerGc));
        checkGcRegisters(bus, registerGc, !quick);
        assertGcSeed(bus, page, registerGc, mode);
      }
      bus.clear();
      display.preferQuickClean(true);
      driver.display(bus, page.data(), nullptr, mode, false);
      assert(commandsOf(bus) == gcCommands(false, registerGc));
      checkGcRegisters(bus, registerGc, false);
    }
    // The B/W DU stays on the OTP bank with its stock registers.
    bus.clear();
    driver.display(bus, page.data(), nullptr, RefreshMode::Fast, false);
    assert(commandsOf(bus) == Bytes({0x13, 0x50, 0xe0, 0xe5, 0x03, 0xe1, 0x91, 0x90, 0x00, 0x12, 0x92, 0x10}));
    assert(lastRegister(bus, 0x50) == 0xd7 && lastRegister(bus, 0xe5) == 0x5a);
    assert(lastPlane(bus, 0x00) == Bytes({0x17, 0x4d}));
    bus.clear();
    driver.displayWindow(bus, page.data(), nullptr, 16, 24, 80, 12, false);
    assert(lastPlane(bus, 0x90) == Bytes({0, 16, 0, 95, 0, 144, 0, 155, 1}));
    assert(lastPlane(bus, 0x00) == Bytes({0x17, 0x4d}));
    // Sleep paints power down after the GC completes, then the panel sleeps.
    bus.clear();
    display.preferQuickClean();
    driver.display(bus, page.data(), nullptr, RefreshMode::Half, true);
    Bytes sleepPaint = gcCommands(false, registerGc);
    sleepPaint.push_back(0x02);
    assert(commandsOf(bus) == sleepPaint && !driver._isScreenOn);
    checkGcRegisters(bus, registerGc, true);
    driver.deepSleep(bus);
    assert(bus.writes.back().command == 0x07 && bus.writes.back().bytes == Bytes({0xa5}));
    // A wake GC powers the panel on before the PSR latch and the bank upload.
    driver.begin(bus);
    bus.clear();
    display.preferQuickClean();
    driver.display(bus, page.data(), nullptr, RefreshMode::Full, false);
    assert(commandsOf(bus) == gcCommands(true, registerGc));
    checkGcRegisters(bus, registerGc, true);
    free(driver._grayBase);
  }
}

static void testGcAfterGray(GrayscaleMode mode, bool onePassText) {
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::UC8279;
  BoardConfig::ACTIVE.displayControllerVariant = 0x02;
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  Uc8279X4Driver driver;
  display._driver = &driver;
  auto& bus = display._bus;
  const auto page = frame(12), mask = frame(21);
  driver.begin(bus);
  driver.display(bus, page.data(), nullptr, RefreshMode::Full, false);
  driver.setReaderRefresh(onePassText);
  driver.beginGrayscale(bus, page.data(), mode, RefreshMode::Fast, false);
  driver.copyGrayscaleLsb(bus, mask.data());
  driver.copyGrayscaleMsb(bus, mask.data());
  driver.displayGray(bus, page.data(), false, nullptr, false);
  driver.cleanupGrayscaleBuffers(bus, page.data());

  const bool registerGc = expectedGcBank(false) != nullptr;
  for (bool strong : {true, false}) {
    bus.clear();
    display.preferQuickClean();
    driver.display(bus, page.data(), nullptr, RefreshMode::Half, false);
    checkGcRegisters(bus, registerGc, strong);
    // The RC3 text and image packets change analog settings. An OTP DU
    // restores them before the first register GC, even with power still on.
    const auto commands = commandsOf(bus);
    assert(std::count(commands.begin(), commands.end(), 0x12) == (strong && registerGc ? 2 : 1));
    assert(std::count(commands.begin(), commands.end(), 0x04) == 0);
  }
  free(driver._grayBase);
}

static void testCleanLeavingDirectGray(BoardConfig::Board board, uint8_t variant) {
  BoardConfig::ACTIVE.board = board;
  BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::UC8279;
  BoardConfig::ACTIVE.displayControllerVariant = variant;
  const bool registerGc = board == BoardConfig::Board::XteinkX4Pro && variant == 2 && expectedGcBank(false);
  const auto page = frame(37), next = frame(62), lo = frame(19), hi = frame(111);
  const Bytes blank(60000, 0xff);
  Bytes destination = blank;
  std::copy(page.begin(), page.end(), destination.begin() + 12000);
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  Uc8279X4Driver driver;
  display._driver = &driver;
  auto& bus = display._bus;
  driver.begin(bus);
  for (auto mode : {RefreshMode::Half, RefreshMode::Full, RefreshMode::Fast}) {
    for (bool poweredOff : {false, true}) {
      bus.clear();
      driver.beginGrayscale(bus, page.data(), GrayscaleMode::Direct, RefreshMode::Fast, false);
      driver.copyGrayscaleLsb(bus, lo.data());
      driver.copyGrayscaleMsb(bus, hi.data());
      driver.displayGray(bus, page.data(), poweredOff, nullptr, false);
      const auto grayCommands = commandsOf(bus);
      assert(std::count(grayCommands.begin(), grayCommands.end(), 0x12) == 1);
      assert(lastPlane(bus, 0x00) == Bytes({0x37, 0x4d}) && lastRegister(bus, 0x50) == 0x97);
      assertScrubSeed(lastPlane(bus, 0x10), lo);
      assertScrubSeed(lastPlane(bus, 0x13), hi);
      driver.cleanupGrayscaleBuffers(bus, next.data());
      bus.clear();

      const bool manual = mode == RefreshMode::Full;
      if (mode != RefreshMode::Fast) display.preferQuickClean(manual);
      const bool deferred = driver.displayStart(bus, page.data(), nullptr, mode, false);
      assert(deferred);
      driver.displayFinish(bus, page.data());
      Bytes expected = {0x10, 0x13};
      Bytes du = primeCommands();
      if (!poweredOff) du.erase(std::find(du.begin(), du.end(), 0x04));
      expected.insert(expected.end(), du.begin(), du.end());
      const auto gc = gcCommands(false, registerGc);
      expected.insert(expected.end(), gc.begin(), gc.end());
      assert(commandsOf(bus) == expected);
      // The first activation exits the image waveform: B/W differential CDI,
      // factory fast TSSET, OTP PSR after PON. Nothing from the image LUTs runs.
      assert(bus.writes[2].bytes == Bytes{0xd7} && bus.writes[4].bytes == Bytes{0x5a});
      const auto psr = std::find_if(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x00; });
      assert(psr->bytes == Bytes({0x17, 0x4d}));
      if (mode != RefreshMode::Fast && registerGc && EXPECTED_GC_WAVEFORM == 2) {
        // No image selectors, target pattern, or changed pixels anywhere in the
        // 600-gate scan. Only the subsequent GC may present the page.
        assert(bus.writes[0].bytes == blank && bus.writes[1].bytes == blank);
      } else {
        // Preserve upstream's visible destination DU for requested Fast (even
        // if promoted to a GC) and panels/builds outside the merged policy.
        assertScrubSeed(bus.writes[0].bytes, page);
        assert(bus.writes[1].bytes == destination);
      }
      const auto firstGcWrite = 2 + du.size();
      assert(bus.writes[firstGcWrite].bytes == destination);
      if (registerGc) assert(bus.writes[firstGcWrite + 1].bytes == destination);
      checkGcRegisters(bus, registerGc, !manual);
      assert(lastPlane(bus, 0x10) == destination);

      // A second page uses the differential baseline just established; the
      // next iteration must then be able to display a fresh Direct image.
      bus.clear();
      driver.display(bus, next.data(), nullptr, RefreshMode::Fast, false);
      assert(commandsOf(bus) == Bytes({0x13, 0x50, 0xe0, 0xe5, 0x03, 0xe1, 0x91, 0x90, 0x00, 0x12, 0x92, 0x10}));
      assert(lastPlane(bus, 0x00) == Bytes({0x17, 0x4d}));
      assert(lastPlane(bus, 0x10) == lastPlane(bus, 0x13));
      assert(std::equal(next.begin(), next.end(), lastPlane(bus, 0x10).begin() + 12000));
    }
  }
  free(driver._grayBase);
}

// Exercise the same facade calls as a manual screen refresh, including an
// in-flight paint, reader AA, and a paint that powers off the panel.
static void testManualGc() {
  if (EXPECTED_GC_WAVEFORM != 2) return;
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::UC8279;
  BoardConfig::ACTIVE.displayControllerVariant = 2;
  Uc8279X4Driver driver;
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  const auto page = frame(12), mask = frame(21);
  display.setFramebuffer(page.data());
  auto& bus = display._bus;
  const auto clean = [&](bool manual, bool turnOff, bool strong) {
    bus.clear();
    display.preferQuickClean(manual);
    display.displayBuffer(FreeInkDisplay::HALF_REFRESH, turnOff);
    checkGcRegisters(bus, true, strong);
    assert((bus.writes.back().command == 0x02) == turnOff);
  };

  clean(true, false, false);   // manual on wake; OTP drive settings still primed
  assert(commandsOf(bus) == gcCommands(true, true));
  clean(false, false, true);   // wake recovery still owed
  clean(false, false, false);

  display.setReaderRefresh(true);
  for (bool turnOff : {false, true}) {
    display.setFramebuffer(page.data());
    display.displayGrayscaleBase(FreeInkDisplay::FAST_REFRESH);
    display.copyGrayscaleBuffers(mask.data(), mask.data());
    bus.clear();
    display.displayGrayBuffer();
    // The upstream one-pass text voltage block is reinstalled after an OTP
    // prime. A second gray activation (the status bar) must reuse the block.
    assert(lastPlane(bus, 0x01) == Bytes({0x43, 0, 0x78, 0x78, 0x17}));
    bus.clear();
    assert(display.displayGrayscaleWindow(0, 0, 8, 1));
    const auto window = commandsOf(bus);
    assert(std::count(window.begin(), window.end(), 0x01) == 0);
    display.cleanupGrayscaleBuffers(page.data());
    clean(true, turnOff, false);
    const auto manualCommands = commandsOf(bus);
    assert(std::count(manualCommands.begin(), manualCommands.end(), 0x12) == 2);  // prime + GC
    display.displayBufferAsync(FreeInkDisplay::FAST_REFRESH);
    clean(false, false, true);   // intervening Fast cannot discharge post-AA recovery
    clean(false, false, false);
  }

  clean(true, true, false);     // power-off alone also leaves recovery due
  clean(false, false, true);
  display.preferQuickClean(true);
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  bus.clear();
  display.displayBuffer(FreeInkDisplay::FULL_REFRESH);  // Fast consumed the manual hint
  checkGcRegisters(bus, true, true);

  display.preferQuickClean(true);
  display.displayGrayscaleBase(FreeInkDisplay::FAST_REFRESH);
  display.copyGrayscaleBuffers(mask.data(), mask.data());
  display.displayGrayBuffer();
  bus.clear();
  display.displayBuffer(FreeInkDisplay::FULL_REFRESH);  // gray consumed the manual hint
  checkGcRegisters(bus, true, true);
  display.releaseBuffers();
  free(driver._grayBase);
}

void testUc8279X4Gc() {
  const auto saved = BoardConfig::ACTIVE;
  for (auto board : {BoardConfig::Board::XteinkX4Pro, BoardConfig::Board::XteinkX4Classic, BoardConfig::Board::XteinkX4})
    testGcOnBoard(board);
  testGcAfterGray(GrayscaleMode::Overlay, true);
  testGcAfterGray(GrayscaleMode::Absolute, false);
  testCleanLeavingDirectGray(BoardConfig::Board::XteinkX4Pro, 0x02);
  testCleanLeavingDirectGray(BoardConfig::Board::XteinkX4Pro, 0x03);
  testCleanLeavingDirectGray(BoardConfig::Board::XteinkX4Classic, 0x02);
  testManualGc();
  BoardConfig::ACTIVE = saved;
}
