// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once

#include "core.hpp"

#include <cstddef>
#include <cstdint>

namespace machine::toolpods {

enum class PodMotion : uint8_t {
    Linear = 0,
    Rotary,
};

// A tool changer with a chain magazine and a swing arm. The pod's chain turns on
// `Pod::motion_axis`, one round of it is 360 degrees. The pot at the change place tips
// down; a double arm on its own servo takes the tools of the pot and of the spindle at
// once, goes down, half a turn round and up again. Its jaws open to the front of the way
// up in angle, so it comes to the tools from below their angle and leaves the same way.
// Positions in mm and degrees. A machine whose file has no `changer` line changes tools
// by hand. machine/toolchanger.cpp does it.
struct Changer {
    float gauge_zero = 0.0f;            // machine zero is the tip of a tool this long
    bool   used = false;
    size_t pod = 0;
    uint8_t arm_axis = 0xFF;
    // Out of the way, at the tools with one end, and with the other: about half a turn on.
    float  park = 0.0f, grip = 0.0f, swap = 0.0f;
    float  x = 0.0f, y = 0.0f, z = 0.0f;       // the spindle with its tool in reach of the arm
    float  z_safe = 0.0f;                      // height to travel in X and Y
    float  longest = 0.0f;                     // tool there is room for, from the face of the spindle, mm
    // Diameters, mm. One thicker than `wide` needs the pockets on both sides of its own empty, and
    // `widest` is what passes everything on the arm. 0 = the file does not say: not watched.
    float  wide = 0.0f, widest = 0.0f;
    int32_t angle_mdeg = 0;                    // of the spindle
    char   unclamp[32]{};                      // output: open the clamp
    char   clamped[32]{}, unclamped[32]{};     // inputs
    char   empty[32]{};                        // input, may be missing: the clamp has closed on nothing
    char   lower[32]{};                        // output: the arm down, with the tools
    char   arm_up[32]{}, arm_down[32]{};       // inputs
    // input, empty = the arm has none: it is right down and both its jaws are bolted shut. Never on
    // while it is up, for there the jaws are open.
    char   arm_locked[32]{};
    char   pot[32]{};                          // output: tip the pot down
    char   pot_up[32]{}, pot_down[32]{};       // inputs
    // For a valve with two coils, which stays where it is without power: the other coil.
    char   lift[32]{};                         // output, empty = the pot goes up when `pot` is off
    char   in_line[32]{};                      // input: a pocket stands right at the change place, empty = none
    char   door[32]{};                         // output, empty = no door
    char   door_opened[32]{}, door_shut[32]{}; // inputs
};

// A tool setter fixed on the machine: a touching one with a disc stylus, or a laser
// beam along X. x, y: centre of the disc or where the tool crosses the beam, z: the
// disc's top or the beam, as machine positions of the tip of the tool that machine
// zero was set with. machine/toolsetter.cpp measures with it.
struct Setter {
    bool  used = false;
    bool  laser = false;
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float radius = 0.0f;                       // of the disc, or half the width of the beam that counts
    float z_safe = 0.0f;
    char  signal[32]{};                        // input
};

// The lock of the spindle for turning, a toothed ring that oil presses down and springs
// lift. machine/spindlelock.cpp works it.
// How the tilting table gives way under its own weight, as its designer worked it out: the
// `sag` line. machine/kincal starts from it and lets the ball correct it as far as `..._sure`
// allows. Nanoradians and nanometres; the terms are those of kincal::More.
struct Sag {
    bool    used = false;
    int32_t twist = 0, twist_level = 0, droop = 0, twist_sure = 0, droop_sure = 0;
};
// What watches the spindle, the `health` line: names of signals, empty = there is none, and limits.
// machine/spindlehealth.cpp works with it. Tenths of a degree, hundredths of mm/s and of a mm,
// tenths of a bar, per mille.
struct Health {
    bool    used = false;
    char    front[32]{}, rear[32]{}, winding[32]{}, vibration[32]{}, drawbar[32]{}, oil[32]{};
    int32_t bearing_warn = 0, bearing_stop = 0, winding_warn = 0, winding_stop = 0, vibration_warn = 0, vibration_stop = 0;
    int32_t on_tool = 0, tolerance = 0;        // where the drawbar ends on a tool, from released
    int32_t release_bar10 = 0, weak = 0;       // what new springs take to open, and when they are to be changed
};
struct Lock {
    bool    used = false;
    int32_t teeth = 0;
    char    output[32]{};                      // on: press it
    char    locked[32]{}, unlocked[32]{};      // inputs: right down, right up
};

// The workpiece probe in the spindle. A radio interface switches it on and off and
// gives its trigger, an error and a warning for its battery. machine/workprobe.cpp.
struct Probe {
    bool used = false;
    char output[32]{};                         // on: the probe is awake
    char signal[32]{}, error[32]{};            // inputs: it touches; no answer from it
    char battery[32]{};                        // input, may be missing
};

struct Station {
    bool used = false;
    uint16_t index = 0;
    int32_t position_counts = 0;
    float machine_x = 0.0f;
    float machine_y = 0.0f;
    float machine_z = 0.0f;
    float machine_a = 0.0f;
    uint16_t physical_tool = 0;
    uint16_t virtual_tool = 0;
    char name[24]{};
};

struct Pod {
    bool used = false;
    char id[24]{};
    char title[32]{};
    char axis_name[8]{};
    int8_t motion_axis = -1;
    PodMotion motion = PodMotion::Linear;
    // Machine-space anchor of the pod body. Station offsets are expressed
    // relative to this anchor in the render path (toolpod_station_transform
    // composes pod.machine_* with station.machine_*).
    float machine_x = 0.0f;
    float machine_y = 0.0f;
    float machine_z = 0.0f;
    size_t station_count = 0;
    size_t active_station = 0;
    bool locked = true;
    bool clamp_required = false;
    static constexpr size_t MAX_STATIONS = 32;
    Station stations[MAX_STATIONS]{};
};

class Service {
public:
    static constexpr size_t MAX_PODS = 8;

    bool load_tsv(const char* buf, size_t len) noexcept;
    size_t pod_count() const noexcept;
    const Pod* pod(size_t idx) const noexcept;
    const Pod* pod_by_id(const char* id) const noexcept;
    bool find_pod(const char* id, size_t& idx_out) const noexcept;
    bool select_station(const char* pod_id, size_t station_idx) noexcept;
    bool select_station(size_t pod_idx, size_t station_idx) noexcept;
    bool assign_virtual_tool(const char* pod_id, size_t station_idx, uint16_t virtual_tool) noexcept;
    bool assign_virtual_tool(size_t pod_idx, size_t station_idx, uint16_t virtual_tool) noexcept;
    bool set_locked(const char* pod_id, bool locked) noexcept;
    bool set_locked(size_t pod_idx, bool locked) noexcept;
    bool lookup_virtual_tool(uint16_t virtual_tool, size_t& pod_idx, size_t& station_idx) const noexcept;
    const Changer& changer() const noexcept { return changer_; }
    void set_arm(float park, float grip, float swap) noexcept { changer_.park = park; changer_.grip = grip; changer_.swap = swap; }
    // The two tools change places in the list. False if one of them has none.
    bool trade_pockets(uint16_t a, uint16_t b) noexcept;
    const Setter& setter() const noexcept { return setter_; }
    const Probe& probe() const noexcept { return probe_; }
    const Lock& lock() const noexcept { return ring_; }
    const Health& health() const noexcept { return health_; }
    const Sag& sag() const noexcept { return sag_; }
    void set_setter_place(float x, float y, float z) noexcept { setter_.x = x; setter_.y = y; setter_.z = z; }
    void set_setter_radius(float r) noexcept { setter_.radius = r; }
    const Station* active_station(size_t pod_idx) const noexcept;
    const Station* active_station(const char* pod_id) const noexcept;

    // ---- Tool change state machine (operator-confirmation flow) ----
    // First-cut: this is a confirmation wizard, not an ATC controller.
    // request_tool_change() walks Idle → Moving → Done with a status
    // message; once Done, accept_tool_change() commits the swap by calling
    // select_station() on the resolved (pod, station). abort_tool_change()
    // returns to Idle without committing. The wizard is gated on master
    // deadline-fault by the operator_api wrapper, not in here.
    enum class ChangeState : uint8_t {
        Idle = 0, Releasing, Moving, Picking, Verifying, Done, Faulted,
    };
    struct ChangeStatus {
        ChangeState state = ChangeState::Idle;
        uint32_t step = 0;
        uint32_t total_steps = 0;
        uint16_t target_tool = 0;
        uint16_t current_tool = 0;
        bool     target_resolved = false;
        size_t   target_pod_idx = 0;
        size_t   target_station_idx = 0;
        char     message[64]{};
    };
    ChangeStatus tool_change_state() const noexcept;
    bool request_tool_change(uint32_t target_tool) noexcept;
    bool abort_tool_change() noexcept;
    bool accept_tool_change() noexcept;

private:
    void reset() noexcept;
    int resolve_motion_axis(const char* axis_name) const noexcept;

    Pod pods_[MAX_PODS]{};
    size_t count_ = 0;
    Changer changer_{};
    Setter  setter_{};
    Lock    ring_{};
    Health  health_{};
    Sag     sag_{};
    Probe probe_{};
    mutable kernel::core::Spinlock lock_;
    ChangeStatus change_status_{};
};

extern Service g_service;

} // namespace machine::toolpods
