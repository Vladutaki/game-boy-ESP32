#include <SPI.h>
#include <SD.h>
#include <TFT_eSPI.h>
#include <SPIFFS.h>
#include <string.h>
#include "peanut_gb.h"
#include "Pins.h"
#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#include <esp_partition.h>
#include <esp_err.h>
#include <esp32-hal-cpu.h>
#include <esp32-hal-psram.h>
#ifndef ESP_PARTITION_MMAP_HANDLE_T
// Some Arduino cores may not expose the exact typedef name; provide a fallback
typedef void* esp_partition_mmap_handle_t;
#endif
#endif

// --- Display (TFT_eSPI) ---
TFT_eSPI tft = TFT_eSPI();

// --- Utilities ---
static void run_input_test();
static void draw_menu();
static bool scan_sd_games();
static bool load_selected_game_into_ram();
static void draw_text_xy(int x, int y, uint16_t fg, uint16_t bg, const char* s) {
  if (!s) return;
  int cx = x;
  int cy = y;
  // Use built-in 6x8 font metrics for spacing
  const int cw = 6;
  const int ch = 8;
  for (const char* p = s; *p; ++p) {
    char c = *p;
    if (c == '\n') { cx = x; cy += ch + 2; continue; }
    tft.drawChar(cx, cy, c, fg, bg, 1);
    cx += cw;
    if (cx > 234) { cx = x; cy += ch + 2; }
    if (cy > 232) break;
  }
}

static void draw_text_xy_scaled(int x, int y, uint16_t fg, uint16_t bg, const char* s, int scale) {
  if (!s || scale < 1) return;
  int cx = x;
  int cy = y;
  const int cw = 6 * scale;
  const int ch = 8 * scale;
  for (const char* p = s; *p; ++p) {
    char c = *p;
    if (c == '\n') { cx = x; cy += ch + scale; continue; }
    tft.drawChar(cx, cy, c, fg, bg, scale);
    cx += cw;
    if (cx > 240 - cw) { cx = x; cy += ch + scale; }
    if (cy > 240 - ch) break;
  }
}

// --- SD & ROM ---
File romFile;
size_t romSize = 0;

// ROM buffering: try to load whole ROM into RAM, otherwise use a page-associative cache
uint8_t *romBuffer = NULL;
// Dynamic cache sizing (tries big caches if RAM allows)
// nominal initial cache target (will be adjusted based on available heap)
static const size_t romCacheTarget = 131072; // 128KB target
// Page-associative cache backing pool and slots
static uint8_t *romCachePool = NULL; // contiguous pool (slotCount * slotSize)
static size_t romCachePoolAllocated = 0; // total bytes allocated for pool
static size_t romCacheSlotSize = 4096; // default page size (4KB)
static int romCacheSlotCount = 0; // derived from poolAllocated / slotSize
// Per-slot metadata (allocated dynamically when pool is created)
static uint32_t *romCacheSlotBase = NULL; // base address for each slot
static uint32_t *romCacheSlotUsed = NULL; // LRU counter per slot
static uint8_t *romCacheSlotValid = NULL; // 0/1 valid flags
static uint32_t romCacheUsedCounter = 1; // monotonic counter for LRU
static bool useRomCache = false;
static uint32_t romLastMissAddr = 0;
static bool useDirectSD = false;
// Input mapping debug / inversion for testing
static bool invertJoypad = true; // default to active-low mapping expected by emulator
// Scaling modes: default (native 160x144 centered), letterbox (240x216 aspect-correct), fullscreen (240x240 stretched)
enum ScaleMode { SCALE_DEFAULT = 0, SCALE_LETTERBOX = 1, SCALE_FULLSCREEN = 2 };
static ScaleMode scaleMode = SCALE_DEFAULT;
// When entering browse mode, reset edge-detection to avoid spurious presses
static bool resetBrowseKeys = false;
// Mode: when true, don't load/run a ROM, only list games on SD
enum RunMode { MODE_BROWSE, MODE_LOADING, MODE_EMULATE };
static RunMode runMode = MODE_BROWSE;
// Simple game list (root only)
static const int MAX_GAMES = 64;
static char* gameList[MAX_GAMES] = {nullptr};
static int gameCount = 0;
static int selectedIndex = 0;
// ROM cache metrics
static uint32_t romCacheHitCount = 0;
static uint32_t romCacheMissCount = 0;
// ROM mapping variables (if rom is stored in a flash partition)
#if defined(ESP_PLATFORM)
static const uint8_t *romMappedPtr = NULL;
static esp_partition_mmap_handle_t romMapHandle = 0;
static const esp_partition_t *romPartition = NULL;
#endif

// --- Emulator context ---
struct gb_s gb;
uint16_t *fb = nullptr; // Framebuffer (160x144), allocated at runtime (PSRAM if available)
// Per-row dirty flags: mark lines modified by lcd_draw_line so we can
// perform cheap partial redraws. Small (144 bytes) to avoid bss pressure.
static uint8_t rowDirty[144] = {0};
// Perf logging
static char currentGameName[96] = {0};
static bool perfCsvInitialized = false;

static inline const char* scaleModeName(ScaleMode m) {
  switch (m) {
    case SCALE_DEFAULT: return "default";
    case SCALE_LETTERBOX: return "letterbox";
    case SCALE_FULLSCREEN: return "fullscreen";
  }
  return "unknown";
}

static void ensure_perf_csv_header() {
  if (perfCsvInitialized) return;
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS mount failed; perf CSV disabled");
    return;
  }
  if (!SPIFFS.exists("/perf_log.csv")) {
    File f = SPIFFS.open("/perf_log.csv", FILE_WRITE);
    if (f) {
      f.println("uptime_ms,game,scale,fps,emu_us,draw_us,SPI_eff_MHz");
      f.close();
    }
  }
  perfCsvInitialized = true;
}

static void log_perf_csv(uint32_t fps, unsigned long long avgEmuUs, unsigned long long avgDrawUs, unsigned long long avgEffHz) {
  ensure_perf_csv_header();
  if (!perfCsvInitialized) return;
  // Format SPI_eff with 1 decimal MHz
  unsigned long mhzInt = (unsigned long)(avgEffHz / 1000000ULL);
  unsigned long mhzFrac = (unsigned long)((avgEffHz % 1000000ULL) / 100000ULL); // 1 decimal
  File f = SPIFFS.open("/perf_log.csv", FILE_APPEND);
  if (f) {
    f.print(millis()); f.print(',');
    f.print(currentGameName[0] ? currentGameName : "-"); f.print(',');
    f.print(scaleModeName(scaleMode)); f.print(',');
    f.print(fps); f.print(',');
    f.print((unsigned long)avgEmuUs); f.print(',');
    f.print((unsigned long)avgDrawUs); f.print(',');
    f.print(mhzInt); f.print('.'); f.println(mhzFrac);
    f.close();
  }
}

// --- Callbacks Peanut-GB ---
uint8_t gb_rom_read(struct gb_s *gb, uint_fast32_t addr) {
  if (addr >= romSize) return 0xFF;
  // If ROM is mapped in flash partition, read from mapped pointer
#if defined(ESP_PLATFORM)
  if (romMappedPtr) return romMappedPtr[addr];
#endif
  // If whole ROM is loaded in RAM, return directly
  if (romBuffer) return romBuffer[addr];

  // Otherwise use a block cache to minimize SD reads
  if (useDirectSD) {
    // Very slow fallback: read a single byte from the file
    romFile.seek(addr);
    int v = romFile.read();
    if (v < 0) return 0xFF;
    return (uint8_t)v;
  }

  if (!useRomCache || romCachePoolAllocated == 0 || romCacheSlotCount == 0) return 0xFF;

  // compute page base for requested address
  uint32_t pageBase = (addr / romCacheSlotSize) * romCacheSlotSize;

  // search for the page in slots
  for (int i = 0; i < romCacheSlotCount; ++i) {
    if (romCacheSlotValid[i] && romCacheSlotBase[i] == pageBase) {
      // hit
  romCacheSlotUsed[i] = ++romCacheUsedCounter;
  romCacheHitCount++;
  return romCachePool[i * romCacheSlotSize + (addr - pageBase)];
    }
  }

  // Miss: choose victim slot by LRU or first unused
  static uint32_t cache_miss_count = 0;
  cache_miss_count++;
  romCacheMissCount++;
  romLastMissAddr = addr;
  if ((cache_miss_count & 0x7F) == 0) {
    Serial.printf("ROM page cache miss #%u pageBase=%u addr=%u slotSize=%u slots=%d lastMiss=0x%X\n",
                  cache_miss_count, pageBase, addr, (unsigned)romCacheSlotSize, romCacheSlotCount, romLastMissAddr);
  }

  int victim = -1;
  uint32_t oldest = UINT32_MAX;
  for (int i = 0; i < romCacheSlotCount; ++i) {
    if (!romCacheSlotValid[i]) { victim = i; break; }
    if (romCacheSlotUsed[i] < oldest) { oldest = romCacheSlotUsed[i]; victim = i; }
  }
  if (victim < 0) victim = 0;

  // read page into victim slot
  uint8_t *slotPtr = romCachePool + (size_t)victim * romCacheSlotSize;
  digitalWrite(TFT_CS, HIGH);
  romFile.seek(pageBase);
  size_t toRead = romSize > pageBase ? romSize - pageBase : 0;
  if (toRead > romCacheSlotSize) toRead = romCacheSlotSize;
  size_t actuallyRead = romFile.read(slotPtr, toRead);
  if (actuallyRead == 0) return 0xFF;
  romCacheSlotBase[victim] = pageBase;
  romCacheSlotValid[victim] = 1;
  romCacheSlotUsed[victim] = ++romCacheUsedCounter;

  // directional prefetch: try to prefetch the next page into another slot (best-effort)
  uint32_t offsetInPage = addr - pageBase;
  bool prefetchNext = (offsetInPage >= (romCacheSlotSize / 2));
  uint32_t prefetchBase = prefetchNext ? pageBase + romCacheSlotSize : (pageBase >= romCacheSlotSize ? pageBase - romCacheSlotSize : UINT32_MAX);
  if (prefetchBase != UINT32_MAX && prefetchBase < romSize) {
    // find a slot for prefetch (unused preferred, otherwise evict LRU different from victim)
    int pfSlot = -1;
    for (int i = 0; i < romCacheSlotCount; ++i) {
      if (i == victim) continue;
      if (!romCacheSlotValid[i]) { pfSlot = i; break; }
    }
    if (pfSlot < 0) {
      // pick LRU that's not the victim
      uint32_t oldest2 = UINT32_MAX;
      for (int i = 0; i < romCacheSlotCount; ++i) {
        if (i == victim) continue;
        if (romCacheSlotUsed[i] < oldest2) { oldest2 = romCacheSlotUsed[i]; pfSlot = i; }
      }
    }
    if (pfSlot >= 0) {
      uint8_t *pfPtr = romCachePool + (size_t)pfSlot * romCacheSlotSize;
      romFile.seek(prefetchBase);
      size_t toRead2 = romSize > prefetchBase ? romSize - prefetchBase : 0;
      if (toRead2 > romCacheSlotSize) toRead2 = romCacheSlotSize;
      size_t r2 = romFile.read(pfPtr, toRead2);
      if (r2 > 0) {
        romCacheSlotBase[pfSlot] = prefetchBase;
        romCacheSlotValid[pfSlot] = 1;
        // do not bump used counter for prefetch to keep LRU semantics
      }
    }
  }

  // return byte from victim slot
  return slotPtr[addr - romCacheSlotBase[victim]];
}

uint8_t gb_cart_ram_read(struct gb_s *gb, uint_fast32_t addr) { return 0xFF; }
void gb_cart_ram_write(struct gb_s *gb, uint_fast32_t addr, uint8_t val) {}

void gb_error(struct gb_s *gb, enum gb_error_e err, uint16_t val) {
  Serial.printf("GB ERROR %d at %04X\n", err, val);
  while (1);
}

void lcd_draw_line(struct gb_s *gb, const uint8_t *pixels, uint_fast32_t y) {
  // removed per-frame serial prints to reduce overhead

  for (uint_fast32_t x = 0; x < 160; x++) {
    uint8_t shade = pixels[x] & 3;
    uint16_t color;
    switch (shade) {
  case 0: color = TFT_WHITE; break;
  case 1: color = 0xD69A; /* light gray */ break;
  case 2: color = 0x8410; /* dark gray */ break;
  default: color = TFT_BLACK; break;
    }
    fb[y * 160 + x] = color;
  }
  if (y < 144) rowDirty[y] = 1;
}

// --- Input mapping ---
uint8_t read_joypad() {
  uint8_t state = 0;
  if (digitalRead(BTN_A) == LOW) state |= JOYPAD_A;
  if (digitalRead(BTN_B) == LOW) state |= JOYPAD_B;
  if (digitalRead(BTN_SELECT) == LOW) state |= JOYPAD_SELECT;
  if (digitalRead(BTN_START) == LOW) state |= JOYPAD_START;
  if (digitalRead(BTN_RIGHT) == LOW) state |= JOYPAD_RIGHT;
  if (digitalRead(BTN_LEFT) == LOW) state |= JOYPAD_LEFT;
  if (digitalRead(BTN_UP) == LOW) state |= JOYPAD_UP;
  if (digitalRead(BTN_DOWN) == LOW) state |= JOYPAD_DOWN;
  return state;
}

void setup() {
  // Ensure CPU runs at 240MHz as early as possible
  #if defined(ESP_PLATFORM)
  if (ESP.getCpuFreqMHz() != 240) {
    setCpuFrequencyMhz(240);
    delay(10);
  }
  #endif
  Serial.begin(115200);
  // Mount SPIFFS for logging (best-effort)
  SPIFFS.begin(true);
  // print heap/psram info early
  bool ok = psramInit();
  Serial.printf("psramInit=%d size=%u free=%u\n", ok, ESP.getPsramSize(), ESP.getFreePsram());
  #if defined(ESP_PLATFORM)
    Serial.printf("CPU frequency: %u MHz\n", ESP.getCpuFreqMHz());
  #endif
    // Print CPU frequency
  #if defined(ESP_PLATFORM)
    Serial.printf("CPU frequency: %u MHz\n", ESP.getCpuFreqMHz());
  #endif

  // Butoane
  pinMode(BTN_A, INPUT_PULLUP);
  pinMode(BTN_B, INPUT_PULLUP);
  pinMode(BTN_SELECT, INPUT_PULLUP);
  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_UP, INPUT_PULLUP);
  pinMode(BTN_DOWN, INPUT_PULLUP);
  pinMode(BTN_LEFT, INPUT_PULLUP);
  pinMode(BTN_RIGHT, INPUT_PULLUP);

  // Use active-low mapping by default; no need to hold any button at boot
  Serial.println("Input mapping: active-low (no boot combo required)");

  // If user holds START+SELECT during boot, enter input test mode
  if (digitalRead(BTN_START) == LOW && digitalRead(BTN_SELECT) == LOW) {
    run_input_test();
    // run_input_test() will reboot on exit
  }

  // Ensure display and SD CS/DC/RST pins are outputs and deselected to avoid
  // SPI bus conflicts during initialization.
  pinMode(TFT_CS, OUTPUT);
  pinMode(TFT_DC, OUTPUT);
  pinMode(TFT_RST, OUTPUT);
  digitalWrite(TFT_CS, HIGH); // deselect TFT
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);  // deselect SD

  // Allocate framebuffer early for later emulator use
  const size_t fbSize = (size_t)160 * 144 * sizeof(uint16_t);
#if defined(ESP_PLATFORM)
  fb = (uint16_t*) heap_caps_malloc(fbSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!fb) fb = (uint16_t*) malloc(fbSize);
#else
  fb = (uint16_t*) malloc(fbSize);
#endif
  if (!fb) {
    Serial.println("FATAL: framebuffer allocation failed");
    while (1) { delay(1000); }
  }
  memset(fb, 0, fbSize);
  Serial.printf("Framebuffer allocated at %p, size=%u bytes (PSRAM=%s)\n", (void*)fb, (unsigned)fbSize, (ESP.getFreePsram() ? "preferred" : "not used"));

  // Browse flow: scan SD first (TFT idle), then init TFT and draw menu
  if (!scan_sd_games()) {
    // Show error on TFT if SD failed
    tft.init();
    tft.setRotation(0);
    tft.fillScreen(TFT_BLACK);
  draw_text_xy(8, 8, TFT_RED, TFT_BLACK, "SD init FAILED");
  } else {
    tft.init();
  // Init DMA if library/build supports it
  tft.initDMA();
    tft.setRotation(0);
    tft.fillScreen(TFT_BLACK);
  tft.setTextWrap(false);
    draw_menu();
  }
  // Stay in browse mode; emulator init will occur after selection in loop()
  return;

  // The rest of setup() (SPIFFS/emulator init) is skipped in browse-first flow

  // Defer TFT init until after any SD activity to avoid SPI contention

  // We avoid initializing SD here to prevent SPI conflicts and boot failures
  // when the card is present in the socket. SD will only be initialized if we
  // actually need to copy a ROM into SPIFFS below. Add a small startup delay
  // to let peripherals stabilise.
  delay(200);
  bool sdAvailable = false;
  // SPIFFS is not used in browse-first mode

  const char *romPath = "/super_mario.gb";
  bool needCopy = false;
  if (!SPIFFS.exists(romPath)) {
    needCopy = true;
    Serial.println("ROM not found in SPIFFS; will copy from SD...");
  } else {
    // If file exists but is empty (previous failed copy), remove and recopy
    File existing = SPIFFS.open(romPath, FILE_READ);
    if (existing) {
      size_t sz = existing.size();
      existing.close();
      if (sz == 0) {
        Serial.println("Existing ROM in SPIFFS is empty; will recopy from SD");
        SPIFFS.remove(romPath);
        needCopy = true;
      }
    } else {
      needCopy = true;
    }
  }

  if (false && needCopy) {
    Serial.println("Copying ROM from SD to SPIFFS...");
    // Try to initialize SD with a conservative SPI clock to improve
    // compatibility when the TFT and SD share the SPI bus.
    if (!SD.begin(SD_CS, SPI, 4000000)) {
      Serial.println("SD init failed at 4MHz (trying 1MHz)");
      if (!SD.begin(SD_CS, SPI, 1000000)) {
        Serial.println("SD init failed for copy (trying default init)");
        if (!SD.begin(SD_CS)) {
          Serial.println("ROM not found on SD or SD init failed");
          while (1);
        }
      }
    }
    sdAvailable = true;
    File sdRom = SD.open(romPath, FILE_READ);
    if (!sdRom) {
      Serial.println("ROM not found on SD");
      while (1);
    }
    File spRom = SPIFFS.open(romPath, FILE_WRITE);
    if (!spRom) {
      Serial.println("Failed to create ROM file in SPIFFS");
      sdRom.close();
      while (1);
    }
  const size_t bufSize = 4096;
  uint8_t *buf = nullptr;
#if defined(ESP_PLATFORM)
  buf = (uint8_t*) heap_caps_malloc(bufSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#endif
  if (!buf) buf = (uint8_t*) malloc(bufSize);
    size_t total = 0;
    while (sdRom.available()) {
      size_t r = sdRom.read(buf, bufSize);
      if (r == 0) break;
      spRom.write(buf, r);
      total += r;
    }
    spRom.flush();
    free(buf);
    sdRom.close();
    spRom.close();
    Serial.printf("ROM copied to SPIFFS (%u bytes)\n", total);
    // End SD to release SPI bus for TFT; we don't need SD at runtime
    SD.end();
  }

  // Skip opening ROM from SPIFFS in browse-first mode
  // romFile = SPIFFS.open(romPath, FILE_READ);
  int openAttempt = 0;
  while (!romFile && openAttempt < 3) {
    Serial.printf("SPIFFS open failed for %s (attempt %d), retrying...\n", romPath, openAttempt+1);
    delay(200);
    romFile = SPIFFS.open(romPath, FILE_READ);
    openAttempt++;
  }
  // Commented out SPIFFS header read
  // uint8_t header[16];

  // We no longer need the SD interface at runtime when using SPIFFS — free SPI bus
  if (sdAvailable) { SD.end(); sdAvailable = false; }

  // Print memory stats to help diagnose runtime stability
#if defined(ESP_PLATFORM)
  Serial.printf("Memory: freeHeap=%u freePsram=%u\n", ESP.getFreeHeap(), ESP.getFreePsram());
#else
  Serial.printf("Memory: freeHeap=%u\n", ESP.getFreeHeap());
#endif
  // SPIFFS header debug removed

  // Now that SD work is complete, initialise the TFT display
  // TFT already initialized in browse flow when needed

#if defined(ESP_PLATFORM)
  // Safe attempt: if a 'romdata' partition exists and is large enough, mmap it read-only.
  romPartition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "romdata");
  if (romPartition) {
    Serial.printf("Found partition 'romdata' size=%u\n", (unsigned)romPartition->size);
    if (romPartition->size >= romSize) {
#if defined(ESP_PARTITION_MMAP_DATA)
      const void *ptr = NULL;
      esp_err_t r = esp_partition_mmap(romPartition, 0, romSize, ESP_PARTITION_MMAP_DATA, &ptr, &romMapHandle);
      if (r == ESP_OK && ptr) {
        romMappedPtr = (const uint8_t*)ptr;
        Serial.println("ROM mapped from romdata partition (read-only)");
        // Close SPIFFS file; we will use mapped ROM
        romFile.close();
      } else {
        Serial.printf("romdata mmap failed: %d\n", r);
      }
#else
      Serial.println("Partition mmap not supported in this SDK build");
#endif
    } else {
      Serial.println("romdata partition exists but is too small for this ROM");
    }
  } else {
    Serial.println("romdata partition not found (will use SPIFFS)");
  }
#endif

  // Emulator will be initialized after a game is selected
}

// --- SD helpers ---
static bool has_game_ext(const char* name) {
  // Accept only .gb (Game Boy) files, case-insensitive
  size_t n = strlen(name);
  if (n < 3) return false;
  auto ieq = [](char a, char b){ return (a==b) || ((a^b)==32); };
  if (n >= 3 && name[n-3] == '.') {
    return ieq(name[n-2],'g') && ieq(name[n-1],'b');
  }
  return false;
}

static bool scan_sd_games() {
  // Clear previous list
  for (int i = 0; i < MAX_GAMES; ++i) { if (gameList[i]) { free(gameList[i]); gameList[i] = nullptr; } }
  gameCount = 0; selectedIndex = 0;

  if (!SD.begin(SD_CS, SPI, 4000000)) {
    Serial.println("SD init failed at 4MHz (trying 1MHz)");
    if (!SD.begin(SD_CS, SPI, 1000000)) {
      Serial.println("SD init failed");
      return false;
    }
  }
  File root = SD.open("/");
  if (!root) { Serial.println("Open root failed"); SD.end(); return false; }
  Serial.println("=== SD files (.gb) ===");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    if (f.isDirectory()) { f.close(); continue; }
    const char* nm = f.name();
    if (has_game_ext(nm)) {
      Serial.println(nm);
      if (gameCount < MAX_GAMES) {
        size_t len = strlen(nm);
        bool needsSlash = (len == 0 || nm[0] != '/');
        char* s = (char*) malloc(len + 1 + (needsSlash ? 1 : 0));
        if (s) {
          char* p = s;
          if (needsSlash) { *p++ = '/'; }
          strcpy(p, nm);
          gameList[gameCount++] = s;
        }
      }
    }
    f.close();
  }
  SD.end();
  return true;
}

// Export performance CSV from SPIFFS to microSD root as /perf_log_XXXX.csv
static bool export_perf_log_to_sd() {
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS mount failed for export");
    return false;
  }
  if (!SPIFFS.exists("/perf_log.csv")) {
    Serial.println("/perf_log.csv not found in SPIFFS");
    return false;
  }
  File src = SPIFFS.open("/perf_log.csv", FILE_READ);
  if (!src) { Serial.println("Open perf_log.csv failed"); return false; }
  // Prepare SD
  if (!SD.begin(SD_CS, SPI, 4000000)) {
    if (!SD.begin(SD_CS, SPI, 1000000)) { src.close(); Serial.println("SD init failed for export"); return false; }
  }
  // Build destination filename with a simple suffix from millis
  char dstName[32];
  unsigned long t = millis() & 0xFFFF;
  snprintf(dstName, sizeof(dstName), "/perf_log_%04lx.csv", (unsigned long)t);
  File dst = SD.open(dstName, FILE_WRITE);
  if (!dst) { src.close(); SD.end(); Serial.println("Create dest file failed"); return false; }
  const size_t bufSize = 4096;
  uint8_t *buf = nullptr;
#if defined(ESP_PLATFORM)
  buf = (uint8_t*) heap_caps_malloc(bufSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#endif
  if (!buf) buf = (uint8_t*) malloc(bufSize);
  if (!buf) { src.close(); dst.close(); SD.end(); Serial.println("Alloc buffer failed"); return false; }
  size_t total = 0;
  while (src.available()) {
    size_t r = src.read(buf, bufSize);
    if (r == 0) break;
    size_t w = dst.write(buf, r);
    if (w != r) { free(buf); src.close(); dst.close(); SD.end(); Serial.println("Write error to SD"); return false; }
    total += r;
  }
  free(buf);
  src.close();
  dst.flush();
  dst.close();
  SD.end();
  Serial.printf("Exported perf log to %s (%u bytes)\n", dstName, (unsigned)total);
  return true;
}

static void draw_menu() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextWrap(false);
  // Title at top-left
  draw_text_xy_scaled(0, 0, TFT_WHITE, TFT_BLACK, "SD Browser", 2);
  // Size indicator just below the title
  char sizeBuf[32];
  const char* szName = (scaleMode == SCALE_DEFAULT) ? "default" : (scaleMode == SCALE_LETTERBOX ? "letterbox" : "fullscreen");
  snprintf(sizeBuf, sizeof(sizeBuf), "size: %s", szName);
  draw_text_xy(0, 18, TFT_WHITE, TFT_BLACK, sizeBuf);

  int y = 36;
  const int lineH = 18;
  int start = 0;
  if (selectedIndex >= 14) start = selectedIndex - 13;
  for (int i = start; i < gameCount && y <= 228; ++i) {
    if (i == selectedIndex) {
      tft.fillRect(0, y-2, 240, lineH, TFT_WHITE);
  const char* dn = gameList[i] ? gameList[i] : "";
  if (dn[0] == '/') dn++;
  draw_text_xy_scaled(0, y, TFT_BLACK, TFT_WHITE, dn, 2);
    } else {
  const char* dn = gameList[i] ? gameList[i] : "";
  if (dn[0] == '/') dn++;
  draw_text_xy_scaled(0, y, TFT_WHITE, TFT_BLACK, dn, 2);
    }
    y += lineH;
  }
  if (gameCount == 0) {
  draw_text_xy_scaled(0, 36, TFT_WHITE, TFT_BLACK, "No games found", 2);
  }
  // Footer hint
  draw_text_xy(0, 232, TFT_DARKGREY, TFT_BLACK, "A: export perf_log to SD");
}

static bool load_selected_game_into_ram() {
  if (selectedIndex < 0 || selectedIndex >= gameCount) return false;
  const char* name = gameList[selectedIndex];
  // Save current game name (basename without leading slash)
  {
    const char* dn = name ? name : "";
    if (dn[0] == '/') dn++;
    strncpy(currentGameName, dn, sizeof(currentGameName) - 1);
    currentGameName[sizeof(currentGameName) - 1] = '\0';
  }
  // Stop any TFT transaction and deselect TFT before using SD
  tft.endWrite();
  digitalWrite(TFT_CS, HIGH);

  // Open SD and read the file fully into RAM
  if (!SD.begin(SD_CS, SPI, 4000000)) {
    if (!SD.begin(SD_CS, SPI, 1000000)) return false;
  }
  File f = SD.open(name, FILE_READ);
  if (!f) { SD.end(); return false; }
  size_t size = f.size();
  Serial.printf("Loading %s (%u bytes) into RAM...\n", name, (unsigned)size);

  // Free previous buffers if any
  if (romBuffer) { free(romBuffer); romBuffer = nullptr; }
  if (romCachePool) { free(romCachePool); romCachePool = nullptr; }

#if defined(ESP_PLATFORM)
  romBuffer = (uint8_t*) heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!romBuffer) romBuffer = (uint8_t*) malloc(size);
#else
  romBuffer = (uint8_t*) malloc(size);
#endif
  if (!romBuffer) { f.close(); SD.end(); return false; }
  size_t readBytes = f.read(romBuffer, size);
  f.close();
  SD.end();
  if (readBytes != size) { free(romBuffer); romBuffer = nullptr; return false; }
  romSize = size;
  useRomCache = false;
  useDirectSD = false;
  romMappedPtr = NULL;
  Serial.println("ROM loaded into RAM; starting emulator");

  // Re-select TFT and prepare emulator
  digitalWrite(TFT_CS, HIGH); // kept high until tft.startWrite in draw
  // Initialize emulator core now that ROM is ready
  gb_init(&gb, gb_rom_read, gb_cart_ram_read, gb_cart_ram_write, gb_error, NULL);
  gb_init_lcd(&gb, lcd_draw_line);
  return true;
}

// --- Input Test Mode ---
static void drawBtnLine(int y, const char* name, int pin, int val) {
  char buf[32];
  snprintf(buf, sizeof(buf), "%s (%d): %s", name, pin, val == LOW ? "PRESSED" : "released");
  tft.setTextColor(val == LOW ? TFT_GREEN : TFT_WHITE, TFT_BLACK);
  tft.setCursor(8, y);
  tft.print("                                  "); // clear line
  tft.setCursor(8, y);
  tft.print(buf);
}

static void run_input_test() {
  Serial.println("=== INPUT TEST MODE ===");
  Serial.println("Hold START+SELECT ~1s to exit (device will reboot)");
  // Special-case GPIOs without internal pull-ups
  // GPIO35 has no internal pull-up; use INPUT only and require external pull-up/down
  pinMode(BTN_B, INPUT);

  // Initialize display for test
  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(8, 8);
  tft.print("INPUT TEST - START+SELECT to exit");

  // Warn about known pin caveats
  tft.setCursor(8, 24);
  tft.setTextColor(TFT_ORANGE, TFT_BLACK);
  tft.print("Note: BTN_B on GPIO35 has no PULLUP");
  Serial.println("Note: BTN_B (GPIO35) has no internal pull-up; requires external resistor");
#if defined(BZ)
  if (BZ == BTN_A) {
    Serial.println("Warning: BTN_A shares pin with buzzer (GPIO22) - conflict");
    tft.setCursor(8, 36);
    tft.print("Warning: BTN_A shares GPIO with buzzer");
  }
#endif

  // Track last states to reduce flicker
  int last_up = HIGH, last_left = HIGH, last_down = HIGH, last_right = HIGH;
  int last_a = HIGH, last_b = HIGH, last_start = HIGH, last_select = HIGH;
  unsigned long bothDownSince = 0;

  for (;;) {
    int s_up = digitalRead(BTN_UP);
    int s_left = digitalRead(BTN_LEFT);
    int s_down = digitalRead(BTN_DOWN);
    int s_right = digitalRead(BTN_RIGHT);
    int s_a = digitalRead(BTN_A);
    int s_b = digitalRead(BTN_B);
    int s_start = digitalRead(BTN_START);
    int s_select = digitalRead(BTN_SELECT);

    if (s_up != last_up) { last_up = s_up; drawBtnLine(60,  "UP",     BTN_UP, s_up); Serial.printf("UP=%d\n", s_up); }
    if (s_left != last_left) { last_left = s_left; drawBtnLine(75,  "LEFT",   BTN_LEFT, s_left); Serial.printf("LEFT=%d\n", s_left); }
    if (s_down != last_down) { last_down = s_down; drawBtnLine(90,  "DOWN",   BTN_DOWN, s_down); Serial.printf("DOWN=%d\n", s_down); }
    if (s_right != last_right) { last_right = s_right; drawBtnLine(105, "RIGHT",  BTN_RIGHT, s_right); Serial.printf("RIGHT=%d\n", s_right); }
    if (s_a != last_a) { last_a = s_a; drawBtnLine(135, "A",      BTN_A, s_a); Serial.printf("A=%d\n", s_a); }
    if (s_b != last_b) { last_b = s_b; drawBtnLine(150, "B",      BTN_B, s_b); Serial.printf("B=%d\n", s_b); }
    if (s_start != last_start) { last_start = s_start; drawBtnLine(165, "START",  BTN_START, s_start); Serial.printf("START=%d\n", s_start); }
    if (s_select != last_select) { last_select = s_select; drawBtnLine(180, "SELECT", BTN_SELECT, s_select); Serial.printf("SELECT=%d\n", s_select); }

    // Exit condition: both START and SELECT held ~1s
    if (s_start == LOW && s_select == LOW) {
      if (bothDownSince == 0) bothDownSince = millis();
      if (millis() - bothDownSince > 1000) {
        Serial.println("Exiting input test: rebooting...");
        delay(100);
        ESP.restart();
      }
    } else {
      bothDownSince = 0;
    }

    delay(30);
  }
}

void loop() {
  if (runMode == MODE_BROWSE) {
    static uint8_t last = 0xFF;
  uint8_t now = read_joypad();
  if (resetBrowseKeys) { last = now; resetBrowseKeys = false; }
  // edge detection: read_joypad returns bit=1 when pressed; detect 0->1 transitions
  uint8_t pressed = (now & (~last));
    last = now;
    bool changed = false;
    if (pressed & JOYPAD_UP) { if (selectedIndex > 0) { selectedIndex--; changed = true; } }
  if (pressed & JOYPAD_DOWN) { if (selectedIndex + 1 < gameCount) { selectedIndex++; changed = true; } }
  // LEFT/RIGHT cycle scaling mode: default -> letterbox -> fullscreen
  if (pressed & JOYPAD_LEFT) { scaleMode = (ScaleMode)((scaleMode + 2) % 3); changed = true; }
  if (pressed & JOYPAD_RIGHT) { scaleMode = (ScaleMode)((scaleMode + 1) % 3); changed = true; }
    // A: export perf log to SD
    if (pressed & JOYPAD_A) {
      tft.fillRect(0, 220, 240, 20, TFT_BLACK);
      draw_text_xy(0, 220, TFT_YELLOW, TFT_BLACK, "Exporting perf_log to SD...");
      bool ok = export_perf_log_to_sd();
      tft.fillRect(0, 220, 240, 20, TFT_BLACK);
      if (ok) draw_text_xy(0, 220, TFT_GREEN, TFT_BLACK, "Export done (root)");
      else draw_text_xy(0, 220, TFT_RED, TFT_BLACK, "Export FAILED");
      delay(900);
      changed = true;
    }
  if (changed) draw_menu();
  if ((pressed & JOYPAD_SELECT) || (pressed & JOYPAD_START)) {
      tft.fillScreen(TFT_BLACK);
      draw_text_xy(8, 8, TFT_RED, TFT_BLACK, "Loading...");
      if (load_selected_game_into_ram()) {
        runMode = MODE_EMULATE;
        // Clear menu artifacts
        tft.fillScreen(TFT_BLACK);
      } else {
        draw_text_xy(8, 24, TFT_RED, TFT_BLACK, "Load failed");
        delay(800);
        draw_menu();
      }
    }
    delay(30);
    return;
  }
  if (runMode == MODE_EMULATE) {
    // proceed with existing emulator frame loop below
  }
  // Per-frame counters for effective SPI frequency estimate
  uint32_t bytesSentThisFrame = 0;
  unsigned long drawUsFrame = 0;
  static unsigned long long effHzSum = 0; // sum of instantaneous effective Hz over the last reporting window
  static uint32_t effSamples = 0;
  // Read raw inputs and optionally invert mapping for the emulator under test
  uint8_t rawJoy = read_joypad();
  const uint8_t JOYPAD_MASK = (JOYPAD_A | JOYPAD_B | JOYPAD_SELECT | JOYPAD_START |
                               JOYPAD_RIGHT | JOYPAD_LEFT | JOYPAD_UP | JOYPAD_DOWN);
  uint8_t mappedJoy = invertJoypad ? (uint8_t)((~rawJoy) & JOYPAD_MASK) : (uint8_t)(rawJoy & JOYPAD_MASK);
  gb.direct.joypad = mappedJoy;

  // Hold SELECT for 2 seconds to return to main menu
  static unsigned long selectDownSince = 0;
  if (rawJoy & JOYPAD_SELECT) {
    if (selectDownSince == 0) selectDownSince = millis();
    if (millis() - selectDownSince >= 2000) {
      // Switch back to browse menu
      runMode = MODE_BROWSE;
      resetBrowseKeys = true;
      // Clear screen and draw menu
      tft.fillScreen(TFT_BLACK);
      draw_menu();
      // reset timer and exit this frame early
      selectDownSince = 0;
      return;
    }
  } else {
    selectDownSince = 0;
  }

    // input debug prints removed
  // Per-frame timing: measure emulator execution time
  static unsigned long long totalEmuUs = 0;
  static uint32_t emuSamples = 0;
  static unsigned long long totalDrawUs = 0;
  static uint32_t drawSamples = 0;
  unsigned long emuStart = micros();
  gb_run_frame(&gb);
  unsigned long emuEnd = micros();
  unsigned long emuUs = emuEnd - emuStart;
  totalEmuUs += (unsigned long long)emuUs;
  emuSamples++;

    // memory telemetry prints removed

  // Desen pe TFT
  int xOffset = (240 - 160) / 2;
  int yOffset = (240 - 144) / 2;

  static uint32_t frameCount = 0;
  frameCount++;
    // frame counter print removed

  // FPS counter: count frames per second
  static uint32_t fpsFrames = 0;
  static unsigned long fpsLastTs = 0;
  fpsFrames++;
  unsigned long nowMs = millis();
  if (nowMs - fpsLastTs >= 1000) {
    // print fps and cache stats every second, include avg emulation/draw times
    unsigned long long avgEmu = emuSamples ? (totalEmuUs / emuSamples) : 0;
    unsigned long long avgDraw = drawSamples ? (totalDrawUs / drawSamples) : 0;
    unsigned long long avgEff = effSamples ? (effHzSum / effSamples) : 0ULL;
    unsigned long effMHzInt = (unsigned long)(avgEff / 1000000ULL);
    unsigned long effMHzFrac = (unsigned long)((avgEff % 1000000ULL) / 100000ULL); // 1 decimal place
    Serial.printf("FPS: %u emu_us=%llu draw_us=%llu SPI_eff=%lu.%lu MHz cacheHits=%u cacheMisses=%u\n",
                  fpsFrames, avgEmu, avgDraw, effMHzInt, effMHzFrac, romCacheHitCount, romCacheMissCount);
  // Append CSV record
  log_perf_csv(fpsFrames, avgEmu, avgDraw, avgEff);
    // reset counters for next interval
    fpsFrames = 0;
    fpsLastTs = nowMs;
    totalEmuUs = 0;
    emuSamples = 0;
    totalDrawUs = 0;
  drawSamples = 0;
  effHzSum = 0;
  effSamples = 0;
  }

    // periodic stats prints removed

  // Faster direct push: set address window and write pixels in one transaction
  // Optional scale-to-240 mode: scale 160x144 -> 240x216 (1.5x) and center vertically
    // Scale-to-240 mode: scale 160x144 -> 240x240 (nearest-neighbor) and fill screen
    // Enable by default to fill the whole 240x240 display.
  // Disable scaling while profiling to measure native draw/emulation costs
  if (scaleMode == SCALE_DEFAULT) {
    // Partial redraw: find runs of dirty rows and push only those to the TFT.
  unsigned long drawStart = micros();
  tft.startWrite();
        int row = 0;
        int writtenRows = 0;
        while (row < 144) {
          // skip clean rows
          while (row < 144 && !rowDirty[row]) row++;
          if (row >= 144) break;
          // start of dirty run
          int runStart = row;
          while (row < 144 && rowDirty[row]) row++;
          int runLen = row - runStart;
          // write run [runStart .. runStart+runLen-1]
          tft.setAddrWindow(xOffset, yOffset + runStart, 160, runLen);
          tft.pushColors(&fb[runStart * 160], (uint32_t)runLen * 160);
          // clear dirty flags for written rows
          for (int r = runStart; r < runStart + runLen; ++r) rowDirty[r] = 0;
          writtenRows += runLen;
        }
  tft.endWrite();
        unsigned long drawEnd = micros();
        unsigned long drawUs = drawEnd - drawStart;
  drawUsFrame = drawUs;
  bytesSentThisFrame = (uint32_t)writtenRows * 160U * 2U; // RGB565
        // account draw time even if nothing was written
        totalDrawUs += (unsigned long long)drawUs;
        drawSamples++;
      } else {
      // Precompute maps once: X dest->src and Y src->dest range
      static bool mapInit = false;
      static uint16_t xMap[240];
      static uint16_t yStart[144];   // for fullscreen (240)
      static uint16_t yEnd[144];
      static uint16_t yStart216[144]; // for letterbox (216)
      static uint16_t yEnd216[144];
      static uint16_t rowBuf[240]; // scaled line buffer
      if (!mapInit) {
        for (int dx = 0; dx < 240; ++dx) xMap[dx] = (dx * 160) / 240;
        for (int sy = 0; sy < 144; ++sy) {
          // fullscreen 240 mapping
          uint16_t s = (sy * 240) / 144;
          uint16_t e = ((sy + 1) * 240) / 144;
          if (e > 0) e -= 1; // inclusive end
          yStart[sy] = s;
          yEnd[sy] = e;
          // letterbox 216 mapping
          uint16_t s2 = (sy * 216) / 144;
          uint16_t e2 = ((sy + 1) * 216) / 144;
          if (e2 > 0) e2 -= 1;
          yStart216[sy] = s2;
          yEnd216[sy] = e2;
        }
        mapInit = true;
      }
      unsigned long drawStart = micros();
      tft.startWrite();
      if (scaleMode == SCALE_LETTERBOX) {
        // 240x216 aspect-correct, centered vertically
        const uint16_t yOff = (uint16_t)((240 - 216) / 2); // 12
        // draw black bars (top and bottom) once per frame
        tft.setAddrWindow(0, 0, 240, yOff);
        uint16_t blackLine[240];
        for (int i = 0; i < 240; ++i) blackLine[i] = TFT_BLACK;
        for (uint16_t r = 0; r < yOff; ++r) {
          #ifdef USE_DMA_TO_TFT
          tft.pushImageDMA(0, r, 240, 1, blackLine);
          #else
          tft.pushColors(blackLine, 240);
          #endif
        }
        tft.setAddrWindow(0, yOff, 240, 216);
        for (int sy = 0; sy < 144; ++sy) {
          const uint16_t *src = &fb[sy * 160];
          for (int dx = 0; dx < 240; ++dx) rowBuf[dx] = src[xMap[dx]];
          uint16_t s = yStart216[sy];
          uint16_t e = yEnd216[sy];
          uint16_t h = (uint16_t)(e - s + 1);
          for (uint16_t r = 0; r < h; ++r) {
            #ifdef USE_DMA_TO_TFT
            tft.pushImageDMA(0, yOff + s + r, 240, 1, rowBuf);
            #else
            tft.pushColors(rowBuf, 240);
            #endif
          }
          rowDirty[sy] = 0;
        }
        // bottom bar
        const uint16_t bottomH = (uint16_t)(240 - (yOff + 216));
        if (bottomH) {
          tft.setAddrWindow(0, yOff + 216, 240, bottomH);
          for (uint16_t r = 0; r < bottomH; ++r) {
            #ifdef USE_DMA_TO_TFT
            tft.pushImageDMA(0, yOff + 216 + r, 240, 1, blackLine);
            #else
            tft.pushColors(blackLine, 240);
            #endif
          }
        }
      } else { // SCALE_FULLSCREEN
        // Single full-frame window to reduce command overhead
        tft.setAddrWindow(0, 0, 240, 240);
        for (int sy = 0; sy < 144; ++sy) {
          const uint16_t *src = &fb[sy * 160];
          for (int dx = 0; dx < 240; ++dx) rowBuf[dx] = src[xMap[dx]];
          uint16_t s = yStart[sy];
          uint16_t e = yEnd[sy];
          uint16_t h = (uint16_t)(e - s + 1);
          for (uint16_t r = 0; r < h; ++r) {
            #ifdef USE_DMA_TO_TFT
            tft.pushImageDMA(0, s + r, 240, 1, rowBuf);
            #else
            tft.pushColors(rowBuf, 240);
            #endif
          }
          rowDirty[sy] = 0;
        }
      }
      tft.endWrite();

      unsigned long drawEnd = micros();
      unsigned long drawUs = drawEnd - drawStart;
      drawUsFrame = drawUs;
      bytesSentThisFrame = (scaleMode == SCALE_LETTERBOX)
                             ? (240U * 216U * 2U)
                             : (240U * 240U * 2U);
      totalDrawUs += (unsigned long long)drawUs;
      drawSamples++;
      }

  // Accumulate effective SPI frequency sample for this frame
  if (bytesSentThisFrame && drawUsFrame) {
    uint64_t bits = (uint64_t)bytesSentThisFrame * 8ULL;
    uint64_t effHz = (bits * 1000000ULL) / (uint64_t)drawUsFrame;
    effHzSum += effHz;
    effSamples++;
  }
}