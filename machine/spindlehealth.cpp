// SPDX-License-Identifier: MIT OR Apache-2.0

#include "spindlehealth.hpp"

#include "fs/vfs.hpp"
#include "machine_registry.hpp"
#include "miniOS.hpp"
#include "motion/motion.hpp"
#include "toolchanger.hpp"
#include "toolpods.hpp"
#include "ui/operator_api.hpp"
#include "util.hpp"

namespace machine::spindlehealth {

Service g_service;

namespace {

constexpr const char* kPath = "system/machine/spindle.cfg";
constexpr size_t   kFile = 256;                        // always as long: write_blob keeps a new copy whenever a file grows
constexpr uint32_t kSaveEveryS = 300;                  // of turning; what a power cut can lose
constexpr uint32_t kBrokenMs = 500;
constexpr int32_t  kMoved = 10;                        // 0.1 mm: the drawbar has left its place
constexpr int32_t  kCool = 30;                         // 3 degrees under a limit before it is forgotten

uint64_t now_us() noexcept {
    auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_us() : 0;
}
bool on(const char* signal) noexcept {
    bool value = false;
    return signal[0] != '\0' && g_registry.get_bool(signal, value) && value;
}
int32_t size_of(int32_t v) noexcept { return v < 0 ? -v : v; }
const toolpods::Health& line() noexcept { return toolpods::g_service.health(); }

} // namespace

bool Service::present() const noexcept { return line().used; }

Snapshot Service::snapshot() const noexcept {
    kernel::core::ScopedLock lock(lock_);
    return s_;
}

size_t Service::history(Sample* out, size_t most) const noexcept {
    kernel::core::ScopedLock lock(lock_);
    const uint32_t all = samples_.load(std::memory_order_relaxed);
    size_t n = all < HISTORY ? all : HISTORY - 1;          // the oldest place is being written
    if (n > most) n = most;
    for (size_t i = 0; i < n; ++i) out[i] = past_[(next_ + HISTORY - n + i) % HISTORY];
    return n;
}

// With lock_ held, as judge().
void Service::read(Sensor s, const char* name, int32_t least, int32_t most) noexcept {
    if (name[0] == '\0') { s_.level[s] = Level::None; return; }
    int32_t v = 0;
    if (!g_registry.get_int(name, v) || v < least || v > most) {
        if (bad_ms_[s] < kBrokenMs) ++bad_ms_[s]; else s_.level[s] = Level::Broken;
        return;
    }
    bad_ms_[s] = 0;
    if (s_.level[s] == Level::None || s_.level[s] == Level::Broken) s_.level[s] = Level::Good;
    s_.value[s] = v;
    if (v > s_.peak[s]) s_.peak[s] = v;
}

void Service::judge(Sensor s, int32_t warn, int32_t stop, int32_t back, uint32_t warn_ms, uint32_t stop_ms) noexcept {
    auto& l = s_.level[s];
    if (l == Level::None || l == Level::Broken || bad_ms_[s] != 0) { over_ms_[s] = far_ms_[s] = 0; return; }
    const int32_t v = s_.value[s];
    far_ms_[s] = v >= stop ? far_ms_[s] + 1 : 0;
    over_ms_[s] = v >= warn ? over_ms_[s] + 1 : 0;
    if (far_ms_[s] >= stop_ms) { far_ms_[s] = stop_ms; l = Level::Stop; }
    else if (over_ms_[s] >= warn_ms) { over_ms_[s] = warn_ms; if (l == Level::Good) l = Level::Warn; }
    else if (v < warn - back) l = Level::Good;
}

// The clamp opens: what the oil presses with when the drawbar begins to move is what the springs
// pull with. Closed on a tool, the drawbar has to end where it always does.
void Service::watch_drawbar(uint32_t dt) noexcept {
    const auto& h = line();
    const auto& ch = toolpods::g_service.changer();
    int32_t oil = 0;
    const bool gauge = h.oil[0] != '\0' && g_registry.get_int(h.oil, oil) && oil >= -50 && oil <= 4000;
    s_.oil_bar10 = gauge ? oil : 0;
    if (s_.level[Drawbar] == Level::None || s_.level[Drawbar] == Level::Broken || bad_ms_[Drawbar] != 0) { resting_ = false; return; }
    const int32_t at = s_.value[Drawbar];
    const bool shut = on(ch.clamped) && !on(ch.unclamped);
    if (shut && !on(ch.unclamp)) {
        resting_ = true;
        moving_ = false;
        rest_ = at;
        off_ms_ = size_of(at - h.on_tool) > h.tolerance ? off_ms_ + dt : 0;
        if (off_ms_ >= 500) { off_ms_ = 500; s_.level[Drawbar] = Level::Warn; } else if (off_ms_ == 0) s_.level[Drawbar] = Level::Good;
    } else if (resting_ && !moving_ && on(ch.unclamp) && size_of(at - rest_) >= kMoved) {
        moving_ = true;
        resting_ = false;
        ++s_.clamps;
        changed_.store(true, std::memory_order_release);
        if (gauge && oil > 0) {
            s_.spring_bar10 = oil;
            if (relearn_.exchange(false, std::memory_order_acq_rel)) s_.new_bar10 = oil;
        }
    }
    const int32_t as_new = s_.new_bar10 > 0 ? s_.new_bar10 : h.release_bar10;
    if (h.oil[0] == '\0' || as_new <= 0) { s_.level[Springs] = Level::None; return; }
    if (!gauge) { s_.level[Springs] = Level::Broken; return; }
    if (s_.spring_bar10 <= 0) { s_.level[Springs] = Level::None; return; }
    s_.value[Springs] = static_cast<int32_t>(static_cast<int64_t>(s_.spring_bar10) * 1000 / as_new);
    s_.level[Springs] = s_.value[Springs] < h.weak ? Level::Warn : Level::Good;
}

void Service::tick() noexcept {
    if (!present()) return;
    const auto& h = line();
    const uint64_t now = now_us();
    uint64_t dt = now - last_us_;
    last_us_ = now;
    if (dt > 100'000) dt = 0;                          // the first time, or the clock was put right
    const auto& m = motion::g_motion;
    const int32_t axis = kernel::ui::operator_api::spindle_axis_index();
    int32_t rpm = 0, load = 0;
    if (axis >= 0) {
        const auto& a = m.axis(static_cast<size_t>(axis));
        rpm = size_of(a.target_velocity);
        load = size_of(a.actual_torque_permille.load(std::memory_order_relaxed));
    }
    bool stop = false;
    {
        kernel::core::ScopedLock lock(lock_);
        s_.present = true;
        s_.rpm = rpm;
        s_.load_permille = load;
        read(Front, h.front, -200, 2000);
        read(Rear, h.rear, -200, 2000);
        read(Winding, h.winding, -200, 2500);
        read(Vibration, h.vibration, 0, 10'000);
        read(Drawbar, h.drawbar, -100, 2000);
        judge(Front, h.bearing_warn, h.bearing_stop, kCool, 1000, 1000);
        judge(Rear, h.bearing_warn, h.bearing_stop, kCool, 1000, 1000);
        judge(Winding, h.winding_warn, h.winding_stop, kCool, 1000, 1000);
        judge(Vibration, h.vibration_warn, h.vibration_stop, h.vibration_warn / 10, 500, 100);
        watch_drawbar(1);
        // While it stands it cannot shake: what made it stop stays until RESET.
        if (s_.level[Vibration] == Level::Stop && !s_.shaken) {
            s_.shaken = true;
            shook_ = s_.value[Vibration];
            trip_epoch_ = m.stop_epoch();
        } else if (s_.shaken && m.stop_epoch() != trip_epoch_ && s_.level[Vibration] != Level::Stop) {
            s_.shaken = false;
        }
        // What was too hot keeps the machine still until it is below its warning.
        for (const Sensor s : {Front, Rear, Winding}) stop = stop || s_.level[s] == Level::Stop;
        stop = stop || s_.shaken;
        s_.inhibit = stop;

        if (rpm != 0) second_us_ += static_cast<uint32_t>(dt);
        if (second_us_ >= 1'000'000) {
            second_us_ -= 1'000'000;
            ++s_.turned_s;
            if (rpm > FAST_RPM) ++s_.fast_s;
            ++unsaved_s_;
        }
        if (unsaved_s_ >= kSaveEveryS || (rpm == 0 && unsaved_s_ >= 10)) { unsaved_s_ = 0; changed_.store(true, std::memory_order_release); }
        sample_ms_ += static_cast<uint32_t>((dt + 500) / 1000);
        auto& p = past_[next_];
        const auto keep = [&](Sensor s) { return static_cast<int16_t>(s_.level[s] == Level::None || s_.level[s] == Level::Broken ? INT16_MIN : s_.value[s]); };
        if (const int16_t v = keep(Vibration); v > p.vibration) p.vibration = v;       // the worst of the 15 s
        if (samples_.load(std::memory_order_relaxed) == 0 || sample_ms_ >= SAMPLE_S * 1000) {
            sample_ms_ = 0;
            p.front = keep(Front); p.rear = keep(Rear); p.winding = keep(Winding);
            p.rpm = static_cast<int16_t>(rpm > INT16_MAX ? INT16_MAX : rpm);
            next_ = (next_ + 1) % HISTORY;
            past_[next_].vibration = INT16_MIN;
            samples_.fetch_add(1, std::memory_order_release);
        }
    }
    if (stop != said_) { (void)g_registry.set_bool("spindle_inhibit", stop); said_ = stop; }
}

void Service::words(Sensor s, char* out, size_t size) const noexcept {
    const Level l = s_.level[s];
    const int32_t v = s_.value[s];
    static constexpr const char* kName[SENSORS] = {"FRONT BEARINGS", "REAR BEARINGS", "MOTOR", "VIBRATION", "DRAWBAR", "CLAMP SPRINGS"};
    if (s == Vibration && s_.shaken) {
        kernel::util::k_snprintf(out, size, "SPINDLE SHOOK, %d.%02d MM/S: LOOK AT IT, RESET", static_cast<int>(shook_ / 100), static_cast<int>(shook_ % 100));
    } else if (l == Level::Broken) {
        kernel::util::k_snprintf(out, size, "%s: THE SENSOR GIVES NO SENSE", s == Springs ? "RELEASE OIL" : kName[s]);
    } else if (s <= Winding) {
        kernel::util::k_snprintf(out, size, l == Level::Stop ? "%s TOO HOT, %d C: LET IT COOL" : "%s WARM, %d C: CHECK %s", kName[s], static_cast<int>(v / 10), s == Winding ? "WATER, LOAD" : "OIL, WATER");
    } else if (s == Vibration) {
        kernel::util::k_snprintf(out, size, "SPINDLE SHAKES, %d.%02d MM/S: CHECK THE TOOL", static_cast<int>(v / 100), static_cast<int>(v % 100));
    } else if (s == Drawbar) {
        kernel::util::k_snprintf(out, size, "DRAWBAR %s: CLEAN HOLDER, GRIPPER", v < line().on_tool ? "STOPS SHORT" : "GOES TOO FAR");
    } else {
        kernel::util::k_snprintf(out, size, "CLAMP SPRINGS AT %d %%: CHANGE THEM", static_cast<int>(v / 10));
    }
}

bool Service::warning(Sensor s, char* out, size_t size, bool& stops) const noexcept {
    kernel::core::ScopedLock lock(lock_);
    const Level l = s_.level[s];
    stops = s == Vibration ? s_.shaken : l == Level::Stop;
    if (!stops && l != Level::Warn && l != Level::Broken) return false;
    words(s, out, size);
    return true;
}

void Service::message(char* out, size_t size) const noexcept {
    out[0] = '\0';
    bool stops = false;
    for (int pass = 0; pass < 2; ++pass) for (size_t s = 0; s < SENSORS; ++s) {
        if (warning(static_cast<Sensor>(s), out, size, stops) && (pass == 1 || stops)) return;
        out[0] = '\0';
    }
}

void Service::new_springs() noexcept {
    relearn_.store(true, std::memory_order_release);
    kernel::core::ScopedLock lock(lock_);
    s_.clamps = 0;
    s_.spring_bar10 = 0;
    changed_.store(true, std::memory_order_release);
}

void Service::new_bearings() noexcept {
    kernel::core::ScopedLock lock(lock_);
    s_.turned_s = s_.fast_s = 0;
    changed_.store(true, std::memory_order_release);
}

void Service::clear_peaks() noexcept {
    kernel::core::ScopedLock lock(lock_);
    for (size_t i = 0; i < SENSORS; ++i) s_.peak[i] = s_.value[i];
}

void Service::save_if_changed() noexcept {
    if (!present() || !changed_.exchange(false, std::memory_order_acq_rel)) return;
    const Snapshot s = snapshot();
    static char text[kFile];
    const int n = kernel::util::k_snprintf(text, sizeof(text), "turned=%lu\nfast=%lu\nclamps=%lu\nnew=%ld\nlast=%ld\nlearn=%d\n", static_cast<unsigned long>(s.turned_s),
                                           static_cast<unsigned long>(s.fast_s), static_cast<unsigned long>(s.clamps),
                                           static_cast<long>(s.new_bar10), static_cast<long>(s.spring_bar10), relearn_.load(std::memory_order_acquire) ? 1 : 0);
    for (size_t used = n > 0 ? static_cast<size_t>(n) : 0; used < sizeof(text); ++used) text[used] = '\n';
    (void)kernel::vfs::write_blob(kPath, text, sizeof(text), nullptr);
}

void Service::load() noexcept {
    const char* data = nullptr;
    size_t size = 0;
    static char text[kFile];
    if (!kernel::vfs::lookup(kPath, data, size) || !data || size == 0) {
        auto* fs = kernel::g_platform ? kernel::g_platform->get_fs_ops() : nullptr;
        if (!fs || !fs->read(kPath, text, sizeof(text), &size) || size == 0) return;
        data = text;
    }
    const auto number = [&](const char* key) {
        const size_t len = kernel::util::kstrlen(key);
        for (size_t i = 0; i + len < size; ++i) {
            if (i != 0 && data[i - 1] != '\n') continue;
            size_t k = 0;
            while (k < len && data[i + k] == key[k]) ++k;
            if (k != len) continue;
            uint32_t v = 0;
            for (size_t p = i + len; p < size && data[p] >= '0' && data[p] <= '9' && v < 200'000'000; ++p) v = v * 10 + static_cast<uint32_t>(data[p] - '0');
            return v;
        }
        return uint32_t{0};
    };
    relearn_.store(number("learn=") == 1, std::memory_order_release);
    kernel::core::ScopedLock lock(lock_);
    s_.turned_s = number("turned=");
    s_.fast_s = number("fast=");
    s_.clamps = number("clamps=");
    const uint32_t fresh = number("new="), last = number("last=");
    s_.new_bar10 = fresh <= 4000 ? static_cast<int32_t>(fresh) : 0;
    s_.spring_bar10 = last <= 4000 ? static_cast<int32_t>(last) : 0;
}

} // namespace machine::spindlehealth
