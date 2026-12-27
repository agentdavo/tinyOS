// SPDX-License-Identifier: MIT OR Apache-2.0
// The sensors of the spindle: temperatures of its bearings and its motor, vibration at the front
// bearings, where the drawbar is, and the pressure of the oil that releases it. On a machine whose
// tool file has a `health` line; a sensor that the line does not name is not watched.
//
// Each reading has two limits. At the first it raises a warning and nothing stops. At the second
// the machine is held as if the door had opened: the axes slow down on their path, then the spindle
// stops, and nothing starts by itself (motion::Kernel::cycle_permitted, the signal
// `spindle_inhibit`). A temperature lets go when it is below its warning again; vibration only
// after a RESET, because it is gone as soon as the spindle stands. Jogging always works. A sensor
// that gives no sense is a warning: it stops nothing, but nothing is watched there either.
//
// The springs of the drawbar are measured whenever it opens. The oil has to press as hard as they
// pull before it moves, so the pressure at that moment shows their force.
//
// This protects the spindle, not people: it is no safety function.
#pragma once

#include "core.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace machine::spindlehealth {

enum Sensor : size_t { Front = 0, Rear, Winding, Vibration, Drawbar, Springs, SENSORS };
enum class Level : uint8_t { None = 0, Good, Warn, Stop, Broken };   // None: there is no such sensor, or nothing is known yet

struct Snapshot {
    bool    present = false;
    Level   level[SENSORS]{};
    // Tenths of a degree; hundredths of mm/s; hundredths of a mm; springs in per mille of new ones.
    int32_t value[SENSORS]{};
    int32_t peak[SENSORS]{};                           // highest, or for the springs the last but one
    bool    inhibit = false, shaken = false;           // shaken: until RESET
    int32_t rpm = 0, load_permille = 0;
    int32_t oil_bar10 = 0, spring_bar10 = 0, new_bar10 = 0;
    uint32_t turned_s = 0, fast_s = 0, clamps = 0;
};

struct Sample { int16_t front, rear, winding, vibration, rpm; };

class Service {
public:
    static constexpr size_t   HISTORY = 240;
    static constexpr uint32_t SAMPLE_S = 15;           // an hour in all
    static constexpr int32_t  FAST_RPM = 10'000;

    bool present() const noexcept;
    void tick() noexcept;                              // every ms, on the interpreter's thread
    Snapshot snapshot() const noexcept;
    size_t   history(Sample* out, size_t most) const noexcept;       // oldest first
    uint32_t samples() const noexcept { return samples_.load(std::memory_order_acquire); }
    // Why nothing starts, or the worst warning. Empty if all is well.
    void     message(char* out, size_t size) const noexcept;
    // One sensor for the alarm list; false if it has nothing to say.
    bool     warning(Sensor s, char* out, size_t size, bool& stops) const noexcept;

    void new_springs() noexcept;                       // the next release says what new ones pull
    void new_bearings() noexcept;                      // hours from zero
    void clear_peaks() noexcept;

    // Kept on the card by itself. save_if_changed() may wait for the card: the panel's thread.
    void load() noexcept;
    void save_if_changed() noexcept;

private:
    void read(Sensor s, const char* name, int32_t least, int32_t most) noexcept;
    void judge(Sensor s, int32_t warn, int32_t stop, int32_t back, uint32_t warn_ms, uint32_t stop_ms) noexcept;
    void watch_drawbar(uint32_t dt) noexcept;
    void words(Sensor s, char* out, size_t size) const noexcept;

    mutable kernel::core::Spinlock lock_;              // s_ and past_
    Snapshot s_{};
    Sample   past_[HISTORY]{};
    size_t   next_ = 0;
    std::atomic<uint32_t> samples_{0};
    std::atomic<bool>     changed_{false}, relearn_{false};
    uint32_t over_ms_[SENSORS]{}, far_ms_[SENSORS]{}, bad_ms_[SENSORS]{};
    uint64_t last_us_ = 0;
    uint32_t second_us_ = 0, sample_ms_ = 0, unsaved_s_ = 0, trip_epoch_ = 0, off_ms_ = 0;
    int32_t  shook_ = 0, rest_ = 0, oil_ = 0;
    bool     moving_ = false, resting_ = false, said_ = false;
};

extern Service g_service;

} // namespace machine::spindlehealth
