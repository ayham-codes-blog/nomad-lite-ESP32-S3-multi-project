// NomadSD.cpp - SPI SD card adapter for custom ESP32-S3 wiring (SCK=13, MISO=9, MOSI=11, CS=10)
#include <SdFatConfig.h>
#include "FsLib/FsLib.h"
#include "common/FsBlockDeviceInterface.h"
#undef FILE_READ
#undef FILE_WRITE

#include "NomadSD.h"
#include <FSImpl.h>
#include <SPI.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "driver/gpio.h"

using namespace fs;

#define CUSTOM_SD_SCK  13
#define CUSTOM_SD_MISO 9
#define CUSTOM_SD_MOSI 11
#define CUSTOM_SD_CS   10

// One recursive mutex guards every SdFat call. Same task may re-enter; it is always taken and
// given by the same task, so FreeRTOS priority inheritance is valid (no xTaskPriorityDisinherit assert).
static SemaphoreHandle_t s_lock = nullptr;

struct FsLockGuard {
  bool held = false;
  FsLockGuard() { if (s_lock) held = (xSemaphoreTakeRecursive(s_lock, portMAX_DELAY) == pdTRUE); }
  ~FsLockGuard() { if (held) xSemaphoreGiveRecursive(s_lock); }
};

static void ensureLock() {
  if (!s_lock) s_lock = xSemaphoreCreateRecursiveMutex();
}

static bool s_cardInited = false;
static NomadSDStats s_stats = {};
static bool s_cardAnswered = false;
static volatile TaskHandle_t s_watchTask = nullptr;
static volatile uint32_t s_watchErrors = 0;
static bool s_mounted = false;
static volatile bool s_volFull = false;
static uint32_t s_fullRefused = 0;
static inline uint32_t cardErrorsSoFar() { return s_stats.readErrors + s_stats.writeErrors; }

static SdSpiCard s_spiCard;
static FsVolume s_vol;

// ---- SPI bus, clock and recovery state ----------------------------------------------------------
// The card gets its own SPI peripheral (SPI3 / HSPI) so nothing that uses the default `SPI` object
// (FSPI / SPI2, where display code normally lives) can re-route or reset the SD pins.
#ifndef NOMAD_SD_SPI_BUS
#define NOMAD_SD_SPI_BUS HSPI
#endif
// First clock tried. The ladder only ever moves toward slower: 4 -> 2 -> 1 MHz.
#ifndef NOMAD_SD_MHZ_START
#define NOMAD_SD_MHZ_START 4
#endif
static SPIClass s_sdSpi(NOMAD_SD_SPI_BUS);
static const uint8_t kSdMhz[] = { 4, 2, 1 };
static const uint8_t kSdMhzN = sizeof(kSdMhz) / sizeof(kSdMhz[0]);
static uint8_t  s_clkIdx = 0;
static bool     s_clkInit = false;
static uint32_t s_sectors = 0;            // cached at init: sectorCount() costs a CMD9 every call
static uint32_t s_lastOkMs = 0;           // last block read/write that succeeded
static uint32_t s_noRetryUntil = 0;       // after a failed re-init, fail fast instead of stalling every caller
static uint32_t s_lastRecoverMs = 0;
static uint8_t  s_recentRecov = 0;        // full re-inits inside the last minute
static uint32_t s_recoveries = 0;
static char     s_modeDesc[40] = "SPI 1-bit (not started)";

// >= 74 clocks with CS high, slow: resyncs a card that was left half way through a command or a
// multi-block transfer by a glitch on the wires.
static void busResync() {
  digitalWrite(CUSTOM_SD_CS, HIGH);
  s_sdSpi.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));
  for (int i = 0; i < 16; i++) s_sdSpi.transfer(0xFF);
  s_sdSpi.endTransaction();
}

// Starts the SD card on our SPI pins. Safe to call again after s_spiCard.end(): the bus is torn
// down and re-attached to OUR pins every time (SdFat's own begin() would use the default pins).
static bool spiCardBegin() {
  if (!s_clkInit) {
    s_clkInit = true;
    s_clkIdx = 0;
    while (s_clkIdx + 1 < kSdMhzN && kSdMhz[s_clkIdx] > NOMAD_SD_MHZ_START) s_clkIdx++;
  }
  pinMode(CUSTOM_SD_CS, OUTPUT);
  digitalWrite(CUSTOM_SD_CS, HIGH);
  for (uint8_t i = s_clkIdx; i < kSdMhzN && (i <= s_clkIdx || !s_mounted); i++) {   // walk down only while first mounting
    s_sdSpi.end();
    s_sdSpi.begin(CUSTOM_SD_SCK, CUSTOM_SD_MISO, CUSTOM_SD_MOSI, -1);   // CS is driven by SdFat
    // pull-up on MISO (applied after the pin is routed): a loose wire then reads as 0xFF, not noise
    gpio_set_pull_mode((gpio_num_t)CUSTOM_SD_MISO, GPIO_PULLUP_ONLY);
    delay(10);
    busResync();
    SdSpiConfig cfg(CUSTOM_SD_CS, SHARED_SPI, SD_SCK_MHZ(kSdMhz[i]), &s_sdSpi);
    if (s_spiCard.begin(cfg)) {
      s_clkIdx = i;
      s_sectors = s_spiCard.sectorCount();
      snprintf(s_modeDesc, sizeof(s_modeDesc), "SPI 1-bit @ %uMHz", (unsigned)kSdMhz[i]);
      s_lastOkMs = millis();
      return true;
    }
    s_spiCard.end();
    delay(40);
  }
  return false;
}

// One step of the recovery ladder; the caller holds s_lock.
//   attempt 1: just resync the bus (cheap, fixes a card stuck mid-transfer)
//   attempt 2: full card re-init at the current clock
//   attempt 3: full card re-init, one clock step slower
// Three full re-inits inside a minute also step the clock down, so a marginal wiring harness settles
// on a speed it can hold instead of re-initialising for ever.
static bool cardRecoverLocked(int attempt) {
  const uint32_t now = millis();
  if ((int32_t)(s_noRetryUntil - now) > 0) return false;
  if (attempt == 1 && s_cardInited) { busResync(); delay(3); return true; }
  s_cardInited = false;
  s_spiCard.end();
  delay(attempt >= 3 ? 250 : 60);          // give a sagging supply time to come back before the next init
  bool ok = spiCardBegin();
  if (!ok) { delay(300); ok = spiCardBegin(); }    // one more go after a longer settle
  s_cardInited = ok;
  if (ok) {
    s_recoveries++;
    if (now - s_lastRecoverMs < 60000) s_recentRecov++; else s_recentRecov = 1;
    s_lastRecoverMs = now;
    if (s_recentRecov >= 3 && s_clkIdx + 1 < kSdMhzN) { s_clkIdx++; s_recentRecov = 0; }   // takes effect at the next init
  } else {
    s_noRetryUntil = millis() + 1500;
  }
  return ok;
}

class SpiCardBlockDev : public FsBlockDeviceInterface {
public:
  bool isBusy() override { return s_cardInited ? s_spiCard.isBusy() : false; }
  bool readSector(uint32_t sector, uint8_t *dst) override { return readSectors(sector, dst, 1); }
  bool readSectors(uint32_t sector, uint8_t *dst, size_t ns) override {
    if (!s_cardInited && !(s_mounted && cardRecoverLocked(2))) {
      s_stats.readErrors++; s_stats.lastErrorMs = millis();   // card not answering: callers must say "busy", not "not found"
      return false;
    }
    if (s_sectors && (uint64_t)sector + ns > s_sectors) return false;      // past the end: not a bus fault
    const int64_t t0 = esp_timer_get_time();
    bool ok = rawRead(sector, dst, ns);
    for (int attempt = 1; !ok && attempt <= 3; attempt++) {
      if (!cardRecoverLocked(attempt)) break;
      ok = rawRead(sector, dst, ns);
      if (ok) s_stats.readRetried++;
    }
    if (ok) s_lastOkMs = millis();
    const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
    s_stats.reads++;
    s_stats.sectorsRead += ns;
    if (us > s_stats.maxReadUs) s_stats.maxReadUs = us;
    if (us > NOMAD_SD_SLOW_MS * 1000) s_stats.slowReads++;
    if (!ok) {
      s_stats.readErrors++; s_stats.lastErrorMs = millis();
      if (s_watchTask && xTaskGetCurrentTaskHandle() == s_watchTask) s_watchErrors++;
    }
    return ok;
  }
  bool writeSector(uint32_t sector, const uint8_t *src) override { return writeSectors(sector, src, 1); }
  bool writeSectors(uint32_t sector, const uint8_t *src, size_t ns) override {
    if (!s_cardInited && !(s_mounted && cardRecoverLocked(2))) {
      s_stats.writeErrors++; s_stats.lastErrorMs = millis();
      return false;
    }
    if (s_sectors && (uint64_t)sector + ns > s_sectors) return false;
    bool ok = rawWrite(sector, src, ns);
    for (int attempt = 1; !ok && attempt <= 3; attempt++) {
      if (!cardRecoverLocked(attempt)) break;
      ok = rawWrite(sector, src, ns);       // rewriting whole sectors is idempotent
      if (ok) s_stats.writeRetried++;
    }
    if (ok) s_lastOkMs = millis();
    s_stats.writes++;
    s_stats.sectorsWritten += ns;
    if (!ok) {
      s_stats.writeErrors++; s_stats.lastErrorMs = millis();
      if (s_watchTask && xTaskGetCurrentTaskHandle() == s_watchTask) s_watchErrors++;
    }
    return ok;
  }
  uint32_t sectorCount() override { return s_cardInited ? s_sectors : 0; }
  bool syncDevice() override { return s_cardInited ? s_spiCard.syncDevice() : true; }
private:
  static bool rawRead(uint32_t sector, uint8_t *dst, size_t ns) {
    if (!s_cardInited) return false;
    return (ns == 1) ? s_spiCard.readSector(sector, dst) : s_spiCard.readSectors(sector, dst, ns);
  }
  static bool rawWrite(uint32_t sector, const uint8_t *src, size_t ns) {
    if (!s_cardInited) return false;
    return (ns == 1) ? s_spiCard.writeSector(sector, src) : s_spiCard.writeSectors(sector, src, ns);
  }
};

static SpiCardBlockDev s_dev;

static bool cardInit(bool, int) {
  if (s_cardInited) return true;
  if (!spiCardBegin()) return false;
  s_cardInited = true;
  return true;
}

static String normalizePath(const char *path) {
  if (!path || !*path) return String("/");
  String p(path);
  if (p[0] != '/') p = "/" + p;
  while (p.length() > 1 && p.endsWith("/")) p.remove(p.length() - 1);
  return p;
}

static oflag_t modeToOflag(const char *mode) {
  bool a = false, w = false, plus = false;
  for (const char *p = mode ? mode : "r"; *p; ++p) {
    if (*p == 'w') w = true;
    else if (*p == 'a') a = true;
    else if (*p == '+') plus = true;
  }
  if (a) return plus ? (O_RDWR | O_CREAT | O_APPEND) : (O_WRONLY | O_CREAT | O_APPEND);
  if (w) return plus ? (O_RDWR | O_CREAT | O_TRUNC) : (O_WRONLY | O_CREAT | O_TRUNC);
  return plus ? O_RDWR : O_RDONLY;
}

static time_t fatToUnixTime(uint16_t d, uint16_t t) {
  struct tm tv = {};
  tv.tm_year = ((d >> 9) & 0x7F) + 1980 - 1900;
  tv.tm_mon = ((d >> 5) & 0x0F) - 1;
  tv.tm_mday = d & 0x1F;
  tv.tm_hour = (t >> 11) & 0x1F;
  tv.tm_min = (t >> 5) & 0x3F;
  tv.tm_sec = (t & 0x1F) * 2;
  return mktime(&tv);
}

static void nomadDateTimeCallback(uint16_t *date, uint16_t *time, uint8_t *ms10) {
  time_t now = 1752321600 + (time_t)(millis() / 1000UL);
  struct tm tm_now;
  gmtime_r(&now, &tm_now);
  *date = FS_DATE(tm_now.tm_year + 1900, tm_now.tm_mon + 1, tm_now.tm_mday);
  *time = FS_TIME(tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec);
  if (ms10) *ms10 = 0;
}

static inline FsFile *h2f(void *h) { return reinterpret_cast<FsFile *>(h); }
NomadFile64::NomadFile64() : _h(new FsFile()) {}
NomadFile64::~NomadFile64() { if (_h) { close(); delete h2f(_h); _h = nullptr; } }
NomadFile64::NomadFile64(NomadFile64 &&o) noexcept : _h(o._h) { o._h = nullptr; }
NomadFile64 &NomadFile64::operator=(NomadFile64 &&o) noexcept {
  if (this != &o) { if (_h) { close(); delete h2f(_h); } _h = o._h; o._h = nullptr; }
  return *this;
}
bool NomadFile64::open(const char *path) { FsLockGuard lk; return _h && s_mounted && h2f(_h)->open(&s_vol, normalizePath(path).c_str(), O_RDONLY); }
void NomadFile64::close() { FsLockGuard lk; if (_h && h2f(_h)->isOpen()) h2f(_h)->close(); }
bool NomadFile64::isOpen() const { FsLockGuard lk; return _h && h2f(_h)->isOpen(); }
uint64_t NomadFile64::size() const { FsLockGuard lk; return (_h && h2f(_h)->isOpen()) ? h2f(_h)->fileSize() : 0; }
uint64_t NomadFile64::position() const { FsLockGuard lk; return (_h && h2f(_h)->isOpen()) ? h2f(_h)->curPosition() : 0; }
bool NomadFile64::seek(uint64_t pos) { FsLockGuard lk; return _h && h2f(_h)->isOpen() && h2f(_h)->seekSet(pos); }
size_t NomadFile64::read(uint8_t *buf, size_t len) { FsLockGuard lk; if (!_h || !h2f(_h)->isOpen()) return 0; int n = h2f(_h)->read(buf, len); return n < 0 ? 0 : (size_t)n; }
size_t NomadFile64::readAt(uint64_t pos, uint8_t *buf, size_t len) {
  FsLockGuard lk; if (!_h || !h2f(_h)->isOpen()) return 0;
  FsFile *f = h2f(_h); if (f->curPosition() != pos && !f->seekSet(pos)) return 0;
  int n = f->read(buf, len); return n < 0 ? 0 : (size_t)n;
}
class NomadFileImpl : public FileImpl {
public:
  NomadFileImpl(FsFile f, const String &fullPath, bool append = false) : _f(std::move(f)), _path(fullPath), _append(append) {
    int idx = _path.lastIndexOf('/');
    _name = (idx >= 0 && idx + 1 < (int)_path.length()) ? _path.substring(idx + 1) : _path;
  }
  ~NomadFileImpl() override { close(); }
  size_t write(const uint8_t *buf, size_t size) override {
    FsLockGuard lk; if (!_f.isOpen()) return 0;
    const bool grows = _append || _f.curPosition() + size > _f.fileSize();
    if (s_volFull && grows) { s_fullRefused++; return 0; }
    if (_f.getWriteError()) return 0;
    const uint32_t errs = cardErrorsSoFar();
    size_t n = _f.write(buf, size);
    if (!_f.getWriteError()) return n;
    if (grows && _f.isWritable() && cardErrorsSoFar() == errs) s_volFull = true;
    return 0;
  }
  size_t read(uint8_t *buf, size_t size) override { FsLockGuard lk; if (!_f.isOpen()) return 0; int n = _f.read(buf, size); return n < 0 ? 0 : (size_t)n; }
  void flush() override { FsLockGuard lk; if (_f.isOpen()) _f.sync(); }
  bool seek(uint32_t pos, SeekMode mode) override {
    FsLockGuard lk; if (!_f.isOpen()) return false;
    if (mode == SeekSet) return _f.seekSet(pos);
    if (mode == SeekCur) return _f.seekCur((int64_t)pos);
    if (mode == SeekEnd) return _f.seekEnd(-(int64_t)pos);
    return false;
  }
  size_t position() const override { FsLockGuard lk; return (size_t)_f.curPosition(); }
  size_t size() const override { FsLockGuard lk; if (!_f.isOpen() || _f.isDir()) return 0; uint64_t sz = _f.fileSize(); return sz > (uint64_t)SIZE_MAX ? SIZE_MAX : (size_t)sz; }
  bool setBufferSize(size_t) override { return false; }
  void close() override { FsLockGuard lk; if (_f.isOpen()) _f.close(); }
  time_t getLastWrite() override { FsLockGuard lk; uint16_t d = 0, t = 0; return (_f.isOpen() && _f.getModifyDateTime(&d, &t)) ? fatToUnixTime(d, t) : 0; }
  const char *path() const override { return _path.c_str(); }
  const char *name() const override { return _name.c_str(); }
  boolean isDirectory(void) override { FsLockGuard lk; return _f.isOpen() && _f.isDir(); }
  FileImplPtr openNextFile(const char *) override {
    FsLockGuard lk; if (!_f.isOpen() || !_f.isDir()) return FileImplPtr();
    FsFile child; if (!child.openNext(&_f, O_RDONLY)) return FileImplPtr();
    char nbuf[512] = {0}; child.getName(nbuf, sizeof(nbuf));
    return FileImplPtr(new NomadFileImpl(std::move(child), (_path == "/") ? String("/") + nbuf : _path + "/" + nbuf));
  }
  boolean seekDir(long position) override { FsLockGuard lk; return _f.isOpen() && _f.isDir() && _f.seekSet((uint64_t)position); }
  String getNextFileName(void) override { return getNextFileName(nullptr); }
  String getNextFileName(bool *isDir) override {
    FsLockGuard lk; if (!_f.isOpen() || !_f.isDir()) return String("");
    FsFile child; if (!child.openNext(&_f, O_RDONLY)) return String("");
    char nbuf[512] = {0}; child.getName(nbuf, sizeof(nbuf));
    if (isDir) *isDir = child.isDir(); child.close();
    return (_path == "/") ? String("/") + nbuf : _path + "/" + nbuf;
  }
  void rewindDirectory(void) override { FsLockGuard lk; if (_f.isOpen() && _f.isDir()) _f.rewind(); }
  operator bool() override { FsLockGuard lk; return _f.isOpen(); }
private:
  mutable FsFile _f; String _path; String _name; bool _append = false;
};

// Finds a top-level entry by walking the root listing, case-insensitively. Used only when opening
// it by name failed: the boot log showed empty template folders that list fine but do not open by name.
static FsFile scanRootFor(const String &path) {
  if (path.length() < 2 || path.indexOf('/', 1) >= 0) return FsFile();
  FsFile root;
  if (!root.open(&s_vol, "/", O_RDONLY)) return FsFile();
  String want = path.substring(1);
  root.rewind();
  FsFile child;
  char nb[256];
  while (child.openNext(&root, O_RDONLY)) {
    nb[0] = 0; child.getName(nb, sizeof(nb));
    if (want.equalsIgnoreCase(nb)) return child;
    child.close();
  }
  return FsFile();
}

class NomadFSImpl : public FSImpl {
public:
  FileImplPtr open(const char *path, const char *mode, const bool create) override {
    FsLockGuard lk; if (!s_mounted) return FileImplPtr();
    String p = normalizePath(path); oflag_t of = modeToOflag(mode);
    (void)create;
    if (of & O_CREAT) {   // a write always makes its folder (the library default is create=false)
      int idx = p.lastIndexOf('/');
      if (idx > 0) {
        String parent = p.substring(0, idx);
        FsFile pf = s_vol.open(parent.c_str(), O_RDONLY);
        const bool there = pf.isOpen();
        const bool isFolder = there && pf.isDir();
        const bool emptyFile = there && !isFolder && pf.fileSize() == 0;
        pf.close();
        if (emptyFile) {   // an empty FILE where a folder belongs (seen as /.system-index): replace it
          FsFile rf;
          if (rf.open(&s_vol, parent.c_str(), O_WRONLY)) rf.remove();
          s_vol.mkdir(parent.c_str(), true);
        } else if (!there) {
          s_vol.mkdir(parent.c_str(), true);
        }
      }
    }
    FsFile f = s_vol.open(p.c_str(), of);
    if (!f.isOpen() && of == O_RDONLY) {
      FsFile hit = scanRootFor(p);
      if (hit.isOpen()) return FileImplPtr(new NomadFileImpl(std::move(hit), p, false));
    }
    if (!f.isOpen()) return FileImplPtr();
    if (of & O_TRUNC) s_volFull = false;
    return FileImplPtr(new NomadFileImpl(std::move(f), p, (of & O_APPEND) != 0));
  }
  bool exists(const char *path) override { FsLockGuard lk; if (!s_mounted) return false; String p = normalizePath(path); if (p == "/") return true; if (s_vol.exists(p.c_str())) return true; FsFile hit = scanRootFor(p); const bool found = hit.isOpen(); hit.close(); return found; }
  bool rename(const char *a, const char *b) override { FsLockGuard lk; return s_mounted && s_vol.rename(normalizePath(a).c_str(), normalizePath(b).c_str()); }
  bool remove(const char *path) override {
    FsLockGuard lk; if (!s_mounted) return false;
    FsFile f; if (!f.open(&s_vol, normalizePath(path).c_str(), O_WRONLY)) return false;
    bool held = f.dataLength() > 0; if (!f.remove()) { f.close(); return false; }
    if (held) s_volFull = false; return true;
  }
  bool mkdir(const char *path) override {
    FsLockGuard lk; if (!s_mounted) return false; String p = normalizePath(path);
    if (s_vol.exists(p.c_str())) { FsFile f = s_vol.open(p.c_str(), O_RDONLY); bool d = f.isOpen() && f.isDir(); f.close(); return d; }
    if (s_volFull) { s_fullRefused++; return false; }
    return s_vol.mkdir(p.c_str(), true);
  }
  bool rmdir(const char *path) override { FsLockGuard lk; if (!s_mounted || !s_vol.rmdir(normalizePath(path).c_str())) return false; s_volFull = false; return true; }
};

NomadSDFS::NomadSDFS() : FS(FSImplPtr(new NomadFSImpl())) {}
uint64_t NomadSDFS::fileSize64(const char *path) { FsLockGuard lk; if (!s_mounted) return 0; FsFile f; if (!f.open(&s_vol, normalizePath(path).c_str(), O_RDONLY)) return 0; uint64_t sz = f.isDir() ? 0 : f.fileSize(); f.close(); return sz; }
bool NomadSDFS::fileStat64(const char *path, uint64_t &size, time_t &mtime) {
  FsLockGuard lk; if (!s_mounted) return false; FsFile f; if (!f.open(&s_vol, normalizePath(path).c_str(), O_RDONLY)) return false;
  bool file = !f.isDir(); uint16_t d = 0, t = 0; size = file ? f.fileSize() : 0; mtime = (file && f.getModifyDateTime(&d, &t)) ? fatToUnixTime(d, t) : 0; f.close(); return file;
}
bool NomadSDFS::setPins(int, int, int, int, int, int) { return true; }
bool NomadSDFS::begin(const char *mp, bool m1, bool, int f, uint8_t) {
  ensureLock();
  FsLockGuard lk; if (s_mounted) return true; s_cardAnswered = false;
  if (!cardInit(m1, f)) return false;
  s_cardAnswered = true; FsDateTime::setCallback(nomadDateTimeCallback);
  if (!s_vol.begin(&s_dev, true, 1) && !s_vol.begin(&s_dev, true, 0)) return false;
  s_mounted = true; s_volFull = false; _impl->mountpoint(mp); return true;
}
bool NomadSDFS::beginRaw(bool m1, int f) { ensureLock(); FsLockGuard lk; return cardInit(m1, f); }
void NomadSDFS::end() { FsLockGuard lk; s_mounted = false; if (s_cardInited) { s_cardInited = false; s_spiCard.end(); _impl->mountpoint(NULL); } }
sdcard_type_t NomadSDFS::cardType() { FsLockGuard lk; return s_cardInited ? CARD_SDHC : CARD_NONE; }
uint64_t NomadSDFS::cardSize() { FsLockGuard lk; return s_cardInited ? (uint64_t)s_sectors * 512ULL : 0; }
uint64_t NomadSDFS::totalBytes() { FsLockGuard lk; return s_mounted ? (uint64_t)s_vol.clusterCount() * s_vol.sectorsPerCluster() * 512ULL : 0; }
uint64_t NomadSDFS::usedBytes() { FsLockGuard lk; if (!s_mounted) return 0; int32_t fc = s_vol.freeClusterCount(); return fc < 0 ? 0 : ((uint64_t)s_vol.clusterCount() - fc) * s_vol.sectorsPerCluster() * 512ULL; }
bool NomadSDFS::exFatUsedSliced(uint64_t &usedOut, SemaphoreHandle_t) { usedOut = usedBytes(); return s_mounted; }
TaskHandle_t NomadSDFS::lockHolder() { return s_lock ? xSemaphoreGetMutexHolder(s_lock) : nullptr; }
int NomadSDFS::sectorSize() { return s_cardInited ? 512 : 0; }
int NomadSDFS::numSectors() { return s_cardInited ? (int)s_sectors : 0; }
bool NomadSDFS::readRAW(uint8_t *b, uint32_t s) { FsLockGuard lk; return s_dev.readSector(s, b); }
bool NomadSDFS::writeRAW(uint8_t *b, uint32_t s) { FsLockGuard lk; return s_dev.writeSector(s, b); }
bool NomadSDFS::readRAWMulti(uint8_t *b, uint32_t s, size_t c) { FsLockGuard lk; return s_dev.readSectors(s, b, c); }
bool NomadSDFS::writeRAWMulti(const uint8_t *b, uint32_t s, size_t c) { FsLockGuard lk; return s_dev.writeSectors(s, b, c); }
const char *NomadSDFS::fsTypeName() { FsLockGuard lk; if (!s_mounted) return "none"; return s_vol.fatType() == FAT_TYPE_EXFAT ? "exFAT" : (s_vol.fatType() == 32 ? "FAT32" : "FAT16"); }
bool NomadSDFS::isExFat() { FsLockGuard lk; return s_mounted && s_vol.fatType() == FAT_TYPE_EXFAT; }
NomadSDFS NomadSD;
bool nomadSDCardAnswered() { return s_cardAnswered; }
bool nomadSDFull() { return s_volFull; }
uint32_t nomadSDFullRefused() { return s_fullRefused; }
bool NomadSDFS::reserve(const char *path, uint32_t bytes) {
  FsLockGuard lk; if (!s_mounted || s_volFull) return false;
  String p = normalizePath(path); if (s_vol.exists(p.c_str())) return false;
  FsFile f = s_vol.open(p.c_str(), O_RDWR | O_CREAT | O_EXCL); if (!f.isOpen()) return false;
  bool ok = f.preAllocate(bytes); f.close(); if (!ok) s_vol.remove(p.c_str()); return ok;
}
void nomadSDWatchBegin() { s_watchErrors = 0; s_watchTask = xTaskGetCurrentTaskHandle(); }
uint32_t nomadSDWatchEnd() { s_watchTask = nullptr; return s_watchErrors; }
void nomadSDStatsPeek(NomadSDStats &out) { out = s_stats; }
void nomadSDStats(NomadSDStats &out) { FsLockGuard lk; out = s_stats; }
bool nomadSDCardInfo(NomadSDCardInfo &out) {
  FsLockGuard lk; memset(&out, 0, sizeof(out)); if (!s_cardInited) return false;
  out.ok = true; out.bytes = NomadSD.cardSize(); out.freqKhz = (uint32_t)kSdMhz[s_clkIdx] * 1000; out.busWidth = 1; out.sdhc = true; return true;
}

// Re-initialise the card without dropping the mounted volume (open files and caches stay valid).
// The block layer already runs this ladder on every failed read or write; this is for the health check.
bool nomadSDRecover() {
  FsLockGuard lk;
  if (!s_mounted) return false;
  return cardRecoverLocked(2);
}
uint32_t nomadSDRecoveries() { return s_recoveries; }
const char *nomadSDModeDesc() { return s_modeDesc; }
uint32_t nomadSDClockMHz() { return kSdMhz[s_clkIdx]; }
// ms since a block read or write last succeeded (0xFFFFFFFF = never). Activity proves the card is there.
uint32_t nomadSDMsSinceOk() { return s_lastOkMs ? (uint32_t)(millis() - s_lastOkMs) : 0xFFFFFFFFu; }
void nomadSDLastError(uint8_t &code, uint8_t &data) {
  FsLockGuard lk;
  code = s_spiCard.errorCode();
  data = s_spiCard.errorData();
}
