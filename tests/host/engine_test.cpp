// Host test for the leggett_bed engine: compiles the real leggett_bed.cpp
// against stub ESPHome/ESP-IDF headers with a fake clock, and checks the
// frames it would write. Run: tests/host/run.sh

#include "../../components/leggett_bed/leggett_bed.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

bool g_verbose = false;

// ---- fake ESP-IDF -----------------------------------------------------------
static int64_t g_now = 0;
struct fake_timer {
  esp_timer_cb_t cb;
  void *arg;
  int64_t period{0};
  int64_t next{0};
};
static std::vector<fake_timer *> g_timers;
struct Frame {
  int64_t t_ms;
  std::vector<uint8_t> bytes;
  uint32_t word() const {
    if (bytes.size() == 6)
      return esphome::encode_uint32(bytes[2], bytes[3], bytes[4], bytes[5]);
    return esphome::encode_uint32(bytes[3], bytes[4], bytes[5], bytes[6]);
  }
};
static std::vector<Frame> g_frames;
static bool g_bonded = false;

int64_t esp_timer_get_time() { return g_now; }
esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *out) {
  auto *t = new fake_timer{a->callback, a->arg};
  g_timers.push_back(t);
  *out = t;
  return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t p) {
  t->period = p;
  t->next = g_now + p;
  return ESP_OK;
}
esp_err_t esp_timer_restart(esp_timer_handle_t t, uint64_t p) {
  t->period = p;
  t->next = g_now + p;
  return ESP_OK;
}
int esp_ble_get_bond_device_num() { return g_bonded ? 1 : 0; }
esp_err_t esp_ble_get_bond_device_list(int *num, esp_ble_bond_dev_t *list) {
  if (g_bonded) {
    uint8_t a[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01};
    memcpy(list[0].bd_addr, a, 6);
  }
  *num = g_bonded ? 1 : 0;
  return ESP_OK;
}
esp_err_t esp_ble_remove_bond_device(uint8_t *) {
  g_bonded = false;
  return ESP_OK;
}
esp_err_t esp_ble_gattc_write_char(esp_gatt_if_t, uint16_t, uint16_t, uint16_t len, uint8_t *v,
                                   esp_gatt_write_type_t type, esp_gatt_auth_req_t) {
  if (type != ESP_GATT_WRITE_TYPE_NO_RSP)
    std::printf("unexpected write type\n");
  g_frames.push_back(Frame{g_now / 1000, std::vector<uint8_t>(v, v + len)});
  return ESP_OK;
}

// Advance the fake clock to t_ms, firing timers on the way.
static void run_to(int64_t t_ms) {
  int64_t target = t_ms * 1000;
  for (;;) {
    fake_timer *due = nullptr;
    for (auto *t : g_timers)
      if (t->period > 0 && t->next <= target && (due == nullptr || t->next < due->next))
        due = t;
    if (due == nullptr)
      break;
    g_now = due->next;
    due->next += due->period;
    due->cb(due->arg);
  }
  g_now = target;
}

// ---- harness ----------------------------------------------------------------
using namespace esphome;
using namespace esphome::leggett_bed;

struct TestBed : LeggettBed {
  ble_client::BLEClient client;
  TestBed() { this->set_ble_client_parent(&this->client); }
  void connect_and_discover() {
    esp_ble_gattc_cb_param_t p{};
    p.search_cmpl.conn_id = 1;
    this->gattc_event_handler(ESP_GATTC_SEARCH_CMPL_EVT, 3, &p);
  }
  void auth(bool ok) {
    esp_ble_gap_cb_param_t p{};
    memcpy(p.ble_security.auth_cmpl.bd_addr, this->client.bda, 6);
    p.ble_security.auth_cmpl.success = ok;
    p.ble_security.auth_cmpl.fail_reason = ok ? 0 : 0x06;
    this->gap_event_handler(ESP_GAP_BLE_AUTH_CMPL_EVT, &p);
  }
  void drop_link() {
    esp_ble_gattc_cb_param_t p{};
    memcpy(p.disconnect.remote_bda, this->client.bda, 6);
    p.disconnect.reason = 0x08;
    this->gattc_event_handler(ESP_GATTC_DISCONNECT_EVT, 3, &p);
  }
  // CU170 status notification: 09 0B, the mask twice, ten trailing bytes.
  void notify(uint32_t mask) {
    uint8_t v[20];
    memset(v, 0xFF, sizeof(v));
    v[0] = 0x09;
    v[1] = 0x0B;
    for (int i = 0; i < 2; i++) {
      v[2 + 4 * i] = mask >> 24;
      v[3 + 4 * i] = mask >> 16;
      v[4 + 4 * i] = mask >> 8;
      v[5 + 4 * i] = mask;
    }
    esp_ble_gattc_cb_param_t p{};
    p.notify.conn_id = 1;
    p.notify.handle = this->client.status_chr.handle;
    p.notify.value = v;
    p.notify.value_len = sizeof(v);
    this->gattc_event_handler(ESP_GATTC_NOTIFY_EVT, 3, &p);
  }
  void notify_registered() {
    esp_ble_gattc_cb_param_t p{};
    p.reg_for_notify.handle = this->client.status_chr.handle;
    this->gattc_event_handler(ESP_GATTC_REG_FOR_NOTIFY_EVT, 3, &p);
  }
  uint32_t last_flat_ms{0};
  int holds_cleared{0};
};

static int g_failures = 0;
static int g_checks = 0;
#define CHECK(cond, ...) \
  do { \
    g_checks++; \
    if (!(cond)) { \
      g_failures++; \
      std::printf("  FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
      std::printf(__VA_ARGS__); \
      std::printf("\n"); \
    } \
  } while (0)

static void dump() {
  for (auto &f : g_frames)
    std::printf("    t=%6lld ms  word=0x%08x  len=%zu\n", (long long) f.t_ms, f.word(), f.bytes.size());
}

// Fresh, bonded, encrypted bed at t=0.
static TestBed *fresh(uint32_t refresh_ms = 100, bool selector = true) {
  for (auto *t : g_timers)
    t->period = 0;  // retire previous beds' timers
  g_now = 0;
  g_frames.clear();
  g_bonded = true;
  auto *b = new TestBed();
  b->client.has_selector = selector;
  b->set_refresh_interval(refresh_ms);
  b->add_on_flat_complete_callback([b](uint32_t ms) { b->last_flat_ms = ms; });
  b->add_on_holds_cleared_callback([b]() { b->holds_cleared++; });
  b->setup();
  b->connect_and_discover();
  b->auth(true);
  g_frames.clear();
  return b;
}

static std::vector<Frame> frames_between(int64_t a, int64_t b) {
  std::vector<Frame> out;
  for (auto &f : g_frames)
    if (f.t_ms >= a && f.t_ms < b)
      out.push_back(f);
  return out;
}

static int64_t max_gap(const std::vector<Frame> &fs) {
  int64_t g = 0;
  for (size_t i = 1; i < fs.size(); i++)
    g = std::max(g, fs[i].t_ms - fs[i - 1].t_ms);
  return g;
}

// ---- tests ------------------------------------------------------------------
static void test_single_move() {
  std::printf("single move: head up 1000 ms\n");
  auto *b = fresh();
  run_to(1000);  // align
  g_frames.clear();
  CHECK(b->move("head", true, 1000), "move refused");
  run_to(5000);
  auto &f = g_frames;
  CHECK(f.size() == 14, "expected 10 key + 4 release frames, got %zu", f.size());
  for (size_t i = 0; i < f.size() && i < 10; i++)
    CHECK(f[i].word() == KEY_HEAD_UP && f[i].t_ms == 1000 + int64_t(i) * 100, "frame %zu t=%lld w=%x", i,
          (long long) f[i].t_ms, f[i].word());
  for (size_t i = 10; i < f.size(); i++)
    CHECK(f[i].word() == 0 && f[i].t_ms == 2000 + int64_t(i - 10) * 100, "release %zu t=%lld", i,
          (long long) f[i].t_ms);
  // Plain revision-1 frame, as logged on the real beds: 04 02 00 00 00 01.
  std::vector<uint8_t> head_up{0x04, 0x02, 0x00, 0x00, 0x00, 0x01};
  CHECK(!f.empty() && f[0].bytes == head_up, "head-up frame bytes");
  CHECK(max_gap(f) == 100, "max gap %lld", (long long) max_gap(f));
  b->loop();
}

static void test_concurrent() {
  std::printf("concurrent: head up 1000, feet down 500 from t=250\n");
  auto *b = fresh();
  b->move("head", true, 1000);
  run_to(250);
  b->move("feet", false, 500);
  run_to(4000);
  auto fs = g_frames;
  bool saw_both = false, saw_head_only_after = false;
  for (auto &f : fs) {
    if (f.word() == (KEY_HEAD_UP | KEY_FEET_DOWN))
      saw_both = true;
    if (saw_both && f.word() == KEY_HEAD_UP)
      saw_head_only_after = true;
  }
  CHECK(saw_both, "no combined frame");
  CHECK(saw_head_only_after, "head did not continue alone");
  // Head ends at 1000 (timed from its own first frame), then 4 zeros.
  int64_t last_head = 0;
  for (auto &f : fs)
    if (f.word() & KEY_HEAD_UP)
      last_head = f.t_ms;
  CHECK(last_head < 1000 && last_head >= 900, "last head frame %lld", (long long) last_head);
  int64_t last_feet = 0;
  for (auto &f : fs)
    if (f.word() & KEY_FEET_DOWN)
      last_feet = f.t_ms;
  CHECK(last_feet < 750 && last_feet >= 650, "last feet frame %lld", (long long) last_feet);
  int zeros = 0;
  for (auto &f : fs)
    zeros += f.word() == 0;
  CHECK(zeros == 4, "zeros %d", zeros);
  CHECK(max_gap(fs) <= 100, "max gap %lld", (long long) max_gap(fs));
}

static void test_stop() {
  std::printf("stop during move\n");
  auto *b = fresh();
  b->move("head", true, 5000);
  run_to(320);
  b->stop();
  run_to(3000);
  auto after = frames_between(320, 3000);
  CHECK(after.size() == 5, "expected CU170 stop + 4 zeros, got %zu", after.size());
  if (after.size() == 5) {
    CHECK(after[0].word() == KEY_CU170_STOP && after[0].t_ms == 320, "stop key first");
    for (int i = 1; i < 5; i++)
      CHECK(after[i].word() == 0 && after[i].t_ms == 320 + i * 100, "zero %d at %lld", i, (long long) after[i].t_ms);
  }
  CHECK(b->holds_cleared == 1, "holds_cleared %d", b->holds_cleared);
}

static void test_stop_motor_keeps_other() {
  std::printf("stop_motor keeps the other motor\n");
  auto *b = fresh();
  b->move("head", true, 3000);
  b->move("lumbar", false, 3000);
  run_to(550);  // between ticks: the check sees only the immediate frame
  b->stop_motor("lumbar");
  auto at = frames_between(550, 551);
  CHECK(at.size() == 1 && at[0].word() == KEY_HEAD_UP, "immediate frame without lumbar");
  run_to(1000);
  CHECK(g_frames.back().word() == KEY_HEAD_UP, "head continues");
}

static void test_reversal() {
  std::printf("reversal: head up then head down\n");
  auto *b = fresh();
  b->move("head", true, 2000);
  run_to(550);
  b->move("head", false, 1000);
  run_to(750);
  auto fs = frames_between(550, 750);
  CHECK(fs.size() == 2, "frames %zu", fs.size());
  if (fs.size() == 2) {
    CHECK(fs[0].word() == 0, "gap frame without the motor, got %x", fs[0].word());
    CHECK(fs[1].word() == KEY_HEAD_DOWN, "then down, got %x", fs[1].word());
  }
  run_to(4000);
  int64_t last_down = 0;
  for (auto &f : g_frames)
    if (f.word() == KEY_HEAD_DOWN)
      last_down = f.t_ms;
  CHECK(last_down >= 1550 && last_down < 1650, "down timed from its first frame, last %lld", (long long) last_down);
}

static void test_renewal() {
  std::printf("renewal extends the hold\n");
  auto *b = fresh();
  b->move("feet", true, 1000);
  run_to(800);
  b->move("feet", true, 1000);  // renew: ends at 1800
  run_to(5000);
  int64_t last = 0;
  for (auto &f : g_frames)
    if (f.word() == KEY_FEET_UP)
      last = f.t_ms;
  CHECK(last >= 1700 && last < 1800, "last feet frame %lld", (long long) last);
}

static void test_recall() {
  std::printf("recall memory 2\n");
  auto *b = fresh();
  CHECK(b->recall_memory(2), "recall refused");
  run_to(5000);
  CHECK(g_frames.size() == 10, "expected 10 frames and no release, got %zu", g_frames.size());
  for (auto &f : g_frames)
    CHECK(f.word() == KEY_MEMORY_2, "word %x", f.word());
  CHECK(!b->recall_memory(5), "slot 5 accepted");
}

static void test_recall_after_move() {
  std::printf("recall while moving: release first\n");
  auto *b = fresh();
  b->move("head", true, 5000);
  run_to(350);
  b->recall_memory(1);
  run_to(3000);
  auto fs = frames_between(350, 3000);
  CHECK(fs.size() == 14, "4 zeros + 10 recall frames, got %zu", fs.size());
  for (size_t i = 0; i < fs.size(); i++)
    CHECK(fs[i].word() == (i < 4 ? 0u : KEY_MEMORY_1), "frame %zu word %x", i, fs[i].word());
}

static void test_store() {
  std::printf("store memory 4\n");
  auto *b = fresh();
  CHECK(!b->store_memory(3), "slot 3 (Snore) accepted");
  CHECK(b->store_memory(4), "store refused");
  run_to(10000);
  int arm = 0, slot = 0, zeros = 0;
  for (auto &f : g_frames) {
    arm += f.word() == KEY_MEMORY_STORE;
    slot += f.word() == KEY_MEMORY_4;
    zeros += f.word() == 0;
    CHECK((f.word() & KEY_FLAT) == 0, "FLAT bit in a store frame");
  }
  CHECK(arm == 50 && slot == 20 && zeros == 4, "arm %d slot %d zeros %d", arm, slot, zeros);
  CHECK(g_frames.size() == 74, "total %zu", g_frames.size());
}

static void test_flat() {
  std::printf("flat 45 s\n");
  auto *b = fresh();
  b->flat(45);
  run_to(50000);
  b->loop();
  int flat = 0, zeros = 0;
  for (auto &f : g_frames) {
    flat += f.word() == KEY_FLAT;
    zeros += f.word() == 0;
  }
  CHECK(flat == 450 && zeros == 4, "flat %d zeros %d", flat, zeros);
  CHECK(b->last_flat_ms == 45000, "flat complete %u", b->last_flat_ms);
}

static void test_flat_interrupted() {
  std::printf("flat interrupted by a move: no completion\n");
  auto *b = fresh();
  b->flat(45);
  run_to(2050);
  b->move("head", true, 500);
  run_to(5000);
  b->loop();
  CHECK(b->last_flat_ms == 0, "completion fired");
  auto fs = frames_between(2050, 5000);
  CHECK(fs.size() >= 5 && fs[0].word() == 0 && fs[3].word() == 0 && fs[4].word() == KEY_HEAD_UP,
        "release before the move");
}

static void test_cap() {
  std::printf("cap at 60 s\n");
  auto *b = fresh();
  b->move("head", false, 120000);
  run_to(70000);
  int64_t last = 0;
  for (auto &f : g_frames)
    if (f.word() == KEY_HEAD_DOWN)
      last = f.t_ms;
  CHECK(last >= 59900 && last < 60000, "last key frame %lld", (long long) last);
  b->flat(600);
  run_to(140000);
  int64_t flat_last = 0;
  for (auto &f : g_frames)
    if (f.word() == KEY_FLAT)
      flat_last = f.t_ms;
  CHECK(flat_last - 70000 < 60000, "flat ran %lld ms", (long long) (flat_last - 70000));
}

static void test_light() {
  std::printf("light toggle\n");
  auto *b = fresh();
  b->light_toggle();
  run_to(2000);
  CHECK(g_frames.size() == 5, "frames %zu", g_frames.size());
  CHECK(!g_frames.empty() && g_frames[0].word() == KEY_LIGHT, "light first");
  CHECK(g_frames.size() == 5 && g_frames[1].t_ms == 100 && g_frames[1].word() == 0, "release after 100 ms");
}

static void test_not_ready() {
  std::printf("refuse when not encrypted; link drop stops the stream\n");
  for (auto *t : g_timers)
    t->period = 0;
  g_now = 0;
  g_frames.clear();
  g_bonded = false;
  auto *b = new TestBed();
  b->setup();
  b->connect_and_discover();
  CHECK(b->client.pair_calls == 0, "paired without a request (no bond)");
  CHECK(!b->move("head", true, 1000), "move accepted on an unencrypted link");
  run_to(1000);
  CHECK(g_frames.empty(), "frames sent");
  b->pair_now();
  CHECK(b->client.pair_calls == 1, "pair_now did not pair");
  b->auth(true);
  CHECK(b->is_ready(), "not ready after auth");

  auto *c = fresh();
  CHECK(c->client.pair_calls == 1, "bonded reconnect did not encrypt with stored keys");
  c->move("head", true, 5000);
  run_to(300);
  c->drop_link();
  size_t n = g_frames.size();
  run_to(2000);
  CHECK(g_frames.size() == n, "frames after link drop");
  c->connect_and_discover();
  c->auth(true);
  run_to(4000);
  CHECK(g_frames.size() == n, "hold resumed after reconnect");
  CHECK(c->holds_cleared == 1, "holds_cleared %d", c->holds_cleared);
}

static void test_envelope() {
  std::printf("revision 0 envelope\n");
  auto *b = fresh(100, false);
  b->move("head", true, 100);
  run_to(1000);
  std::vector<uint8_t> want{0xE5, 0xFE, 0x16, 0x00, 0x00, 0x00, 0x01, 0x05};
  CHECK(!g_frames.empty() && g_frames[0].bytes == want, "envelope bytes");
  // Doc table: pillow up E5 FE 16 00 00 00 10 F6
  b->move("pillow", true, 100);
  run_to(2000);
  std::vector<uint8_t> pillow{0xE5, 0xFE, 0x16, 0x00, 0x00, 0x00, 0x10, 0xF6};
  bool found = false;
  for (auto &f : g_frames)
    found |= f.bytes == pillow;
  CHECK(found, "pillow envelope");
}

static void test_50ms() {
  std::printf("50 ms cadence keeps 100 ms release spacing\n");
  auto *b = fresh(50);
  b->move("head", true, 1000);
  run_to(3000);
  int keys = 0;
  std::vector<int64_t> zeros;
  for (auto &f : g_frames) {
    keys += f.word() == KEY_HEAD_UP;
    if (f.word() == 0)
      zeros.push_back(f.t_ms);
  }
  CHECK(keys == 20, "keys %d", keys);
  CHECK(zeros.size() == 4 && zeros[1] - zeros[0] == 100 && zeros[3] - zeros[2] == 100, "zero spacing");
}


// A tap: the key once, then exactly four zero frames 100 ms apart, starting
// one 100 ms interval after the key (integration _tap_keycode + LEGGETT_HOLD).
static void check_tap(const std::vector<Frame> &fs, int64_t t0, uint32_t key, const char *what) {
  CHECK(fs.size() == 5, "%s: frames %zu", what, fs.size());
  if (fs.size() != 5)
    return;
  CHECK(fs[0].word() == key && fs[0].t_ms == t0, "%s: key 0x%08x at %lld", what, fs[0].word(), (long long) fs[0].t_ms);
  for (int i = 1; i < 5; i++)
    CHECK(fs[i].word() == 0 && fs[i].t_ms == t0 + i * 100, "%s: zero %d at %lld", what, i, (long long) fs[i].t_ms);
}

static void test_massage() {
  std::printf("massage taps: words, plain and envelope bytes, timing\n");
  struct Case {
    const char *control;
    uint32_t key;
    std::vector<uint8_t> plain, envelope;  // ha-adjustable-bed okin-nframe.md, Leggett Okin keys
  };
  const Case cases[] = {
      {"toggle", 0x00000100, {0x04, 0x02, 0x00, 0x00, 0x01, 0x00}, {0xE5, 0xFE, 0x16, 0x00, 0x00, 0x01, 0x00, 0x05}},
      {"head_up", 0x00000800, {0x04, 0x02, 0x00, 0x00, 0x08, 0x00}, {0xE5, 0xFE, 0x16, 0x00, 0x00, 0x08, 0x00, 0xFE}},
      {"head_down", 0x00800000, {0x04, 0x02, 0x00, 0x80, 0x00, 0x00}, {0xE5, 0xFE, 0x16, 0x00, 0x80, 0x00, 0x00, 0x86}},
      {"foot_up", 0x00000400, {0x04, 0x02, 0x00, 0x00, 0x04, 0x00}, {0xE5, 0xFE, 0x16, 0x00, 0x00, 0x04, 0x00, 0x02}},
      {"foot_down", 0x01000000, {0x04, 0x02, 0x01, 0x00, 0x00, 0x00}, {0xE5, 0xFE, 0x16, 0x01, 0x00, 0x00, 0x00, 0x05}},
      {"mode", 0x10000000, {0x04, 0x02, 0x10, 0x00, 0x00, 0x00}, {0xE5, 0xFE, 0x16, 0x10, 0x00, 0x00, 0x00, 0xF6}},
  };
  for (const auto &c : cases) {
    for (int rev = 1; rev >= 0; rev--) {
      auto *b = fresh(100, rev == 1);
      run_to(1000);
      g_frames.clear();
      CHECK(b->massage(c.control), "%s refused", c.control);
      run_to(3000);
      check_tap(g_frames, 1000, c.key, c.control);
      if (!g_frames.empty())
        CHECK(g_frames[0].bytes == (rev == 1 ? c.plain : c.envelope), "%s: revision %d bytes", c.control, rev);
      CHECK(b->holds_cleared == 0, "%s: holds_cleared %d", c.control, b->holds_cleared);
    }
  }
  // Aliases and the enum overload.
  auto *b = fresh();
  CHECK(b->massage("Head-Up"), "Head-Up refused");
  run_to(1000);
  CHECK(!g_frames.empty() && g_frames[0].word() == KEY_MASSAGE_HEAD_UP, "alias word");
  g_frames.clear();
  CHECK(b->massage(MASSAGE_FOOT_DOWN), "enum refused");
  run_to(2000);
  check_tap(g_frames, 1000, KEY_MASSAGE_FOOT_DOWN, "enum foot_down");
  // No discrete off on this base, and nothing unknown is sent.
  g_frames.clear();
  CHECK(!b->massage("off"), "off accepted");
  CHECK(!b->massage("wave2"), "unknown accepted");
  run_to(3000);
  CHECK(g_frames.empty(), "frames for a refused control");
}

static bool has_motor_and_other(const Frame &f) {
  uint32_t motors = 0xFF;  // head, feet, pillow, lumbar up/down
  return (f.word() & motors) != 0 && (f.word() & ~motors) != 0;
}

static void test_massage_never_mixed() {
  std::printf("massage during a move: release first, never ORed\n");
  auto *b = fresh();
  b->move("head", true, 5000);
  run_to(350);
  CHECK(b->massage("mode"), "massage refused");
  run_to(3000);
  auto fs = frames_between(350, 3000);
  CHECK(fs.size() == 9, "4 zeros + tap (1 + 4), got %zu", fs.size());
  if (fs.size() == 9) {
    for (int i = 0; i < 4; i++)
      CHECK(fs[i].word() == 0 && fs[i].t_ms == 350 + i * 100, "release %d", i);
    check_tap(std::vector<Frame>(fs.begin() + 4, fs.end()), 750, KEY_MASSAGE_MODE, "after move");
  }
  CHECK(b->holds_cleared == 1, "holds_cleared %d", b->holds_cleared);
  for (auto &f : g_frames)
    CHECK(!has_motor_and_other(f), "mixed word 0x%08x", f.word());

  std::printf("move during a massage tap: tap released first\n");
  b = fresh();
  b->massage("toggle");
  run_to(50);
  b->move("feet", true, 300);
  run_to(2000);
  CHECK(g_frames.size() >= 6 && g_frames[0].word() == KEY_MASSAGE_TOGGLE, "tap first");
  if (g_frames.size() >= 6) {
    for (int i = 1; i < 5; i++)
      CHECK(g_frames[i].word() == 0, "release %d before the move, got 0x%08x", i, g_frames[i].word());
    CHECK(g_frames[5].word() == KEY_FEET_UP, "then the move");
  }
  for (auto &f : g_frames)
    CHECK(!has_motor_and_other(f), "mixed word 0x%08x", f.word());
}

static void test_status_request() {
  std::printf("subscribing asks for status with four idle zero frames\n");
  auto *b = fresh();
  run_to(1000);
  g_frames.clear();
  b->notify_registered();
  run_to(2000);
  CHECK(g_frames.size() == 4, "frames %zu", g_frames.size());
  for (size_t i = 0; i < g_frames.size(); i++)
    CHECK(g_frames[i].word() == 0 && g_frames[i].t_ms == 1000 + int64_t(i) * 100, "zero %zu at %lld", i,
          (long long) g_frames[i].t_ms);
  // Not while something streams.
  b->move("head", true, 1000);
  run_to(2350);
  size_t n = g_frames.size();
  b->notify_registered();
  run_to(2360);
  CHECK(g_frames.size() == n, "status zeros cut into a move");
  run_to(2450);
  CHECK(g_frames.size() == n + 1 && g_frames.back().word() == KEY_HEAD_UP, "move interrupted by the status request");
}

static void test_light_set() {
  std::printf("light_set follows the reported state\n");
  auto *b = fresh();
  CHECK(b->light_state() == -1, "state known before any report");
  // Unknown: refused; the base is asked for its status instead (zeros, no toggle).
  CHECK(!b->light_set(true), "light_set accepted while unknown");
  run_to(1000);
  CHECK(g_frames.size() == 4, "status request frames %zu", g_frames.size());
  for (auto &f : g_frames)
    CHECK(f.word() == 0, "light key sent while unknown");

  b->notify(0x00000000);  // light off
  CHECK(b->light_state() == 0, "state %d", b->light_state());
  g_frames.clear();
  CHECK(b->light_set(false), "light_set(false) when off");
  run_to(2000);
  CHECK(g_frames.empty(), "toggled although already off");

  CHECK(b->light_set(true), "light_set(true) refused");
  run_to(3000);
  check_tap(g_frames, 2000, KEY_LIGHT, "light on");
  // Waiting for confirmation: a repeat must not toggle it back off.
  g_frames.clear();
  CHECK(b->light_set(true), "repeat refused");
  b->notify(0x00000000);  // the receipt carries the old state
  CHECK(b->light_set(true), "repeat after receipt refused");
  run_to(3500);
  CHECK(g_frames.empty(), "toggled twice");
  b->notify(STATUS_LIGHT_MASK | STATUS_SLEEP_TIMER_MASK);  // the new state
  CHECK(b->light_state() == 1, "state %d", b->light_state());
  b->loop();
  run_to(6000);
  b->loop();
  CHECK(b->light_state() == 1, "confirmed state dropped");
  CHECK(b->light_set(true), "light_set(true) when on");
  run_to(7000);
  CHECK(g_frames.empty(), "toggled although already on");

  // light_toggle with a known state also waits for the new one.
  CHECK(b->light_toggle(), "toggle refused");
  CHECK(b->light_set(false), "light_set(false) after toggle refused");
  run_to(8000);
  CHECK(g_frames.size() == 5 && g_frames[0].word() == KEY_LIGHT, "toggle frames %zu", g_frames.size());

  std::printf("unconfirmed toggle leaves the state unknown\n");
  b->notify(0x00000000);
  g_frames.clear();
  CHECK(b->light_set(true), "light_set(true) refused");
  run_to(10000);
  b->loop();
  CHECK(b->light_state() == 0, "state changed before the timeout");
  run_to(11100);
  b->loop();
  CHECK(b->light_state() == -1, "state %d after 3 s without confirmation", b->light_state());

  std::printf("link loss forgets the light state\n");
  b->notify(STATUS_LIGHT_MASK);
  b->drop_link();
  CHECK(b->light_state() == -1, "state kept across the link drop");
  CHECK(!b->light_set(false), "light_set accepted without a link");
}

int main(int argc, char **argv) {
  g_verbose = argc > 1 && std::string(argv[1]) == "-v";
  test_single_move();
  test_concurrent();
  test_stop();
  test_stop_motor_keeps_other();
  test_reversal();
  test_renewal();
  test_recall();
  test_recall_after_move();
  test_store();
  test_flat();
  test_flat_interrupted();
  test_cap();
  test_light();
  test_not_ready();
  test_envelope();
  test_50ms();
  test_massage();
  test_massage_never_mixed();
  test_status_request();
  test_light_set();
  std::printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures && g_verbose)
    dump();
  return g_failures ? 1 : 0;
}
