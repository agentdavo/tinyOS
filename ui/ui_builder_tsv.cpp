// SPDX-License-Identifier: MIT OR Apache-2.0

#include "ui_builder_tsv.hpp"

#include "render/gles1.hpp"
#include "render/kinematic_model.hpp"
#include "render/machine_model.hpp"
#include "machine/machine_registry.hpp"
#include "machine/toolpods.hpp"
#include "machine/pallet.hpp"
#include "cnc/programs.hpp"
#include "cnc/mdi.hpp"
#include "cnc/interpreter.hpp"
#include "cnc/jobs.hpp"
#include "motion/motion.hpp"
#include "ui/operator_api.hpp"
#include "ui/mcode_editor.hpp"
#include "ui/gear_page.hpp"
#include "ui/measure_page.hpp"
#include "ui/axes_page.hpp"
#include "ui/spindle_page.hpp"
#include "ui/tool_pages.hpp"
#include "machine/toolchanger.hpp"
#include "ui/ui.hpp"
#include "ui/splash.hpp"
#include "miniOS.hpp"
#include "klog.hpp"
#include "util.hpp"
#include "util_math.hpp"

#include <cstring>
#include <new>

#include "fs/vfs.hpp"

#include "core.hpp"

namespace ui_builder {

namespace {

using kernel::ui::Color;
using kernel::ui::Container;
using kernel::ui::Framebuffer;
using kernel::ui::Panel;
using kernel::ui::UIEvent;
using kernel::ui::Widget;
namespace gles1 = render::gles1;
namespace kinematic = render::kinematic;
namespace machine = render::machine;

constexpr uint32_t kTransparent = 0x00000000U;

// C10: theme tokens — named color slots declared once at the top of
// embedded_ui.tsv via a `theme key1=#hex1 key2=#hex2 ...` record.
// Widget color fields then reference `$key` instead of hand-coding the
// hex. Operator-facing themes (high-contrast, outdoor, dark) become a
// single TSV swap instead of touching every widget.
struct ThemeToken {
    char name[32];
    uint32_t color;
};
constexpr uint32_t MAX_THEME_TOKENS = 64;
static ThemeToken g_theme_tokens[MAX_THEME_TOKENS];
static uint32_t g_theme_token_count = 0;

uint32_t lookup_theme_token(const char* name) {
    if (!name || !*name) return kTransparent;
    for (uint32_t i = 0; i < g_theme_token_count; ++i) {
        if (strcmp(g_theme_tokens[i].name, name) == 0) {
            return g_theme_tokens[i].color;
        }
    }
    return kTransparent;
}

bool set_theme_token(const char* name, uint32_t color) {
    if (!name || !*name) return false;
    for (uint32_t i = 0; i < g_theme_token_count; ++i) {
        if (strcmp(g_theme_tokens[i].name, name) == 0) {
            g_theme_tokens[i].color = color;
            return true;
        }
    }
    if (g_theme_token_count >= MAX_THEME_TOKENS) return false;
    auto& slot = g_theme_tokens[g_theme_token_count++];
    size_t i = 0;
    while (i + 1 < sizeof(slot.name) && name[i]) { slot.name[i] = name[i]; ++i; }
    slot.name[i] = '\0';
    slot.color = color;
    return true;
}
constexpr uint32_t MAX_LAYOUT_CHILDREN = 32;

enum class RecordType : uint8_t {
    Unknown = 0,
    Page,
    Dialog,    // A4: Z-layer above pages; same parse shape as Page.
    Theme,     // C10: declare named color tokens for $name lookups.
    Include,
    Child,
    Action,
    Widget,
};

enum class BuilderEvent : uint8_t {
    None = 0,
    Click,
    Change,
    Timer,
    // D15: long-press gesture. BuilderButton emits this instead of
    // Click when the operator holds for ≥ 500 ms before release (and
    // less than spec_.hold_ms — otherwise D18's hold-to-confirm fires
    // the normal Click). TSV records target via
    // `action widget=X event=long_press target=...`.
    LongPress,
};

struct ActionSpec {
    char widget_id[MAX_FIELD_LEN] = {};
    char target[MAX_FIELD_LEN] = {};
    BuilderEvent event = BuilderEvent::None;
};

struct PageSpec {
    char id[MAX_FIELD_LEN] = {};
    char title[MAX_FIELD_LEN] = {};
    uint32_t first_widget = 0;
    uint32_t widget_count = 0;
    Widget* root = nullptr;
    // A4: dialog Z-layer. Pages declared as `dialog id=foo` get is_dialog
    // = true. Dialogs are hidden by default, shown via show_dialog() or
    // `action target=dialog:show:foo`, and render *above* the active
    // page (Container::render iterates in TSV-add order; dialogs are
    // declared after pages so they render last). set_active_page skips
    // dialogs so they never appear via goto: navigation.
    bool is_dialog = false;
    // Set when another page `include`s this one: it is a fragment (the
    // bottom nav bar) and must never be the page the operator lands on.
    bool is_template = false;
};

struct ChildSpec {
    char parent_id[MAX_FIELD_LEN] = {};
    char widget_id[MAX_FIELD_LEN] = {};
    Align align = Align::Left;
};

struct WidgetNode {
    WidgetSpec spec;
    Widget* widget = nullptr;
    int parent = -1;
    int page = -1;
    Align child_align = Align::Left;
};

struct LayoutBucket {
    int parent = -1;
    int children[MAX_LAYOUT_CHILDREN]{};
    uint32_t count = 0;
};

static WidgetNode g_widgets[MAX_WIDGETS];
static uint32_t g_widget_count = 0;
static PageSpec g_pages[MAX_PAGES];
static uint32_t g_page_count = 0;
static ActionSpec g_actions[MAX_ACTIONS];
static uint32_t g_action_count = 0;
// Sorted index over g_actions, populated by build_action_index() after a
// successful validate_actions(). Lets action_target_for_widget binary-search
// instead of doing an O(action_count) strcmp scan on every button render.
// Empty (g_action_index_count = 0) until parse completes; lookups fall back
// to the linear scan in that window.
static uint16_t g_action_index[MAX_ACTIONS];
static uint32_t g_action_index_count = 0;
static ChildSpec g_child_links[MAX_CHILD_LINKS];
static uint32_t g_child_link_count = 0;
// Every widget outline (panel, label well, button, input, slider, image) is
// this wide; only the keyboard-focus and active-selection rings differ.
// Labels used 1 px, panels/inputs 2 px and scaled buttons 3 px.
constexpr uint32_t kUiLineWidth = 2;

static Widget* g_root_widget = nullptr;
static int g_active_page = 0;
static Widget* g_focusables[MAX_WIDGETS];
static int32_t g_focus_orders[MAX_WIDGETS];
// Page each focusable lives on (-1 = global). Only widgets on the active
// page (or the open dialog) take keyboard focus; Tab used to walk every
// button on all ~20 pages, most of them hidden.
static int16_t g_focus_pages[MAX_WIDGETS];
static uint32_t g_focusable_count = 0;
static int g_focus_index = -1;
class BuilderInput;
static BuilderInput* g_inputs[MAX_WIDGETS];
static uint32_t g_input_count = 0;
static constexpr uint32_t kInputFeedbackTicks = 12;
static char g_last_error[160] = {};
static uint32_t g_last_error_line = 0;
static uint32_t g_click_trace_count = 0;
static kernel::core::Spinlock g_state_lock;

// g_state_lock is held across whole-tree renders, which run on several
// threads (UI loop, CLI ui_page / ui_dump / test ui, HMI) and take ~1 s on
// TCG for the GLES machine view. Waiters yield rather than spin, so a
// higher-priority waiter on the same core can't starve the holder.
void acquire_state_lock() noexcept {
    while (!g_state_lock.try_acquire_general()) {
        if (kernel::g_scheduler_ptr && kernel::g_platform) {
            kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
        } else {
            kernel::util::cpu_relax();
        }
    }
}

struct StateGuard {
    StateGuard() noexcept { acquire_state_lock(); }
    ~StateGuard() { g_state_lock.release_general(); }
    StateGuard(const StateGuard&) = delete;
    StateGuard& operator=(const StateGuard&) = delete;
};

// ---- Hold-to-run jog ----
// One jog button can be held at a time. The jog ends on release anywhere,
// sliding off the button, a second touch, losing keyboard focus, a page or
// dialog change, a UI reload, or any stop. Containers stop offering an event
// at the first child that takes it, so the button may never see its own
// release: BuilderRoot and tick() watch this record instead. If this UI stops
// ticking, the motion thread's deadman stops the axis after kJogHoldUs.
struct HeldJog {
    std::atomic<bool> active{false};
    std::atomic<bool> cancel{false};   // page change, possibly on another thread
    const Widget* owner = nullptr;
    uint32_t axis = 0;
    int32_t  sign = 1;
    uint32_t key = 0;                  // keycode holding it; 0 = touch
    uint32_t epoch = 0;                // motion stop_epoch() at the press
    bool     started = false;
};
static HeldJog g_held_jog;
static constexpr uint32_t kJogHoldUs = 500'000;   // 5 UI ticks

void end_held_jog() {
    if (!g_held_jog.active.load(std::memory_order_acquire)) return;
    g_held_jog.active.store(false, std::memory_order_release);
    if (g_held_jog.started) kernel::ui::operator_api::stop_continuous_jog(g_held_jog.axis);
}

// For threads that don't own the record: stop the axis now and let the UI
// thread drop the record.
void cancel_held_jog() {
    if (!g_held_jog.active.load(std::memory_order_acquire)) return;
    g_held_jog.cancel.store(true, std::memory_order_release);
    kernel::ui::operator_api::stop_continuous_jog(g_held_jog.axis);
}


// ---- Per-tick operator snapshot cache ---------------------------------------
// Every bound label used to take ~3 locked operator_api snapshots per poll
// (compute_text fetched machine_snapshot() whatever it was bound to, and
// format_bind_value always fetched offsets_snapshot() before the bind's own),
// and render repeated it: ~150 locked copies per 100 ms on the dashboard.
// Render/bind code now reads one copy per snapshot kind per tick. tick()
// starts a new generation; actions and input commits invalidate so their
// effect shows on the next repaint; entries also expire after 100 ms for
// renders outside the UI loop (CLI ui_page / ui_dump, HMI reload).
// Action code (run_action_target, "using namespace operator_api") still
// calls the live functions.
namespace snapcache {
kernel::core::Spinlock g_lock;
uint32_t g_gen = 1;
constexpr uint64_t kMaxAgeNs = 100000000ULL;

inline uint64_t now_ns() {
    auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_ns() : 0;
}

template <typename T, T (*Fn)()>
T get() {
    static T value{};
    static uint32_t gen = 0;
    static uint64_t at_ns = 0;
    const uint64_t now = now_ns();
    kernel::core::ScopedLock lock(g_lock);
    if (gen != g_gen || now - at_ns > kMaxAgeNs || now == 0) {
        value = Fn();
        gen = g_gen;
        at_ns = now;
    }
    return value;
}

void invalidate() {
    kernel::core::ScopedLock lock(g_lock);
    ++g_gen;
}
} // namespace snapcache

inline kernel::ui::operator_api::MachineSnapshot cached_machine_snapshot() {
    return snapcache::get<kernel::ui::operator_api::MachineSnapshot, &kernel::ui::operator_api::machine_snapshot>();
}
inline kernel::ui::operator_api::EthercatSnapshot cached_ethercat_snapshot() {
    return snapcache::get<kernel::ui::operator_api::EthercatSnapshot, &kernel::ui::operator_api::ethercat_snapshot>();
}
inline kernel::ui::operator_api::OffsetsSnapshot cached_offsets_snapshot() {
    return snapcache::get<kernel::ui::operator_api::OffsetsSnapshot, &kernel::ui::operator_api::offsets_snapshot>();
}
inline kernel::ui::operator_api::MacroSnapshot cached_macro_snapshot() {
    return snapcache::get<kernel::ui::operator_api::MacroSnapshot, &kernel::ui::operator_api::macro_snapshot>();
}
inline kernel::ui::operator_api::AlarmsSnapshot cached_alarms_snapshot() {
    return snapcache::get<kernel::ui::operator_api::AlarmsSnapshot, &kernel::ui::operator_api::alarms_snapshot>();
}
inline kernel::ui::operator_api::HomingSnapshot cached_homing_snapshot() {
    return snapcache::get<kernel::ui::operator_api::HomingSnapshot, &kernel::ui::operator_api::homing_snapshot>();
}
inline kernel::ui::operator_api::ProbeWizardSnapshot cached_probe_wizard_snapshot() {
    return snapcache::get<kernel::ui::operator_api::ProbeWizardSnapshot, &kernel::ui::operator_api::probe_wizard_snapshot>();
}
inline kernel::ui::operator_api::CalibrationSnapshot cached_calibration_snapshot() {
    return snapcache::get<kernel::ui::operator_api::CalibrationSnapshot, &kernel::ui::operator_api::calibration_snapshot>();
}
inline kernel::ui::operator_api::RestartReviewSnapshot cached_restart_review_snapshot() {
    return snapcache::get<kernel::ui::operator_api::RestartReviewSnapshot, &kernel::ui::operator_api::restart_review_snapshot>();
}
inline kernel::ui::operator_api::NetworkSnapshot cached_network_snapshot() {
    return snapcache::get<kernel::ui::operator_api::NetworkSnapshot, &kernel::ui::operator_api::network_snapshot>();
}
inline kernel::ui::operator_api::AxisStatusSnapshot cached_axis_status_snapshot() {
    return snapcache::get<kernel::ui::operator_api::AxisStatusSnapshot, &kernel::ui::operator_api::axis_status_snapshot>();
}
inline kernel::ui::operator_api::ToolChangeSnapshot cached_tool_change_snapshot() {
    return snapcache::get<kernel::ui::operator_api::ToolChangeSnapshot, &kernel::ui::operator_api::tool_change_snapshot>();
}

void advance_focus(int step);
bool focus_reachable(uint32_t i);

// Bridges for view:* actions so run_action_target (defined before the
// BuilderImage class) can reach BuilderImage's static camera/shading helpers.
// Implemented below the class definition.
void view_reset_all_cameras();
void view_zoom_all(float factor);
void view_cycle_shade_mode();

// Reusable widget-local float depth buffer in .bss covering `mv_view`
// (1040 x 1260 = 1,310,400 floats ~= 5.0 MiB, safely inside 128 MB RAM).
// Shared across GLES1 widgets under StateGuard; never allocated from the
// kernel bump heap so TSV hot-reloads never leak depth memory.
constexpr size_t kMaxDepthPixels = 1040u * 1260u;
alignas(16) static float g_gles1_depth_buf[kMaxDepthPixels];

void trace_click_delivery(const char* fmt, const char* a = nullptr, const char* b = nullptr,
                          long c = 0, long d = 0) {
    if (g_click_trace_count >= 12) return;
    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;
    if (!uart || !fmt) return;
    char buf[192];
    kernel::util::k_snprintf(buf, sizeof(buf), fmt,
                             a ? a : "", b ? b : "", c, d);
    uart->puts(buf);
    ++g_click_trace_count;
}

void register_focusable(Widget* widget, int32_t focus_order, int page) {
    if (!widget || g_focusable_count >= MAX_WIDGETS) return;
    uint32_t insert_at = g_focusable_count;
    while (insert_at > 0 && focus_order < g_focus_orders[insert_at - 1]) {
        g_focusables[insert_at] = g_focusables[insert_at - 1];
        g_focus_orders[insert_at] = g_focus_orders[insert_at - 1];
        g_focus_pages[insert_at] = g_focus_pages[insert_at - 1];
        --insert_at;
    }
    g_focusables[insert_at] = widget;
    g_focus_orders[insert_at] = focus_order;
    g_focus_pages[insert_at] = static_cast<int16_t>(page);
    ++g_focusable_count;
    // No automatic focus: nothing is keyboard-focused until the operator
    // presses Tab or taps a control (focus used to start on whichever
    // widget sorted first, usually on a hidden page).
}

Color to_color(uint32_t argb, Color fallback = Color::Black()) {
    if (argb == kTransparent) return fallback;
    return Color(static_cast<uint8_t>((argb >> 16) & 0xFF),
                 static_cast<uint8_t>((argb >> 8) & 0xFF),
                 static_cast<uint8_t>(argb & 0xFF),
                 static_cast<uint8_t>((argb >> 24) & 0xFF));
}

void copy_field(char* dst, size_t dst_size, const char* src, size_t src_len) {
    if (!dst || dst_size == 0) return;
    size_t n = src_len;
    if (n >= dst_size) n = dst_size - 1;
    if (src && n > 0) memcpy(dst, src, n);
    dst[n] = '\0';
}

int32_t simple_atoi(const char* s) {
    if (!s) return 0;
    int sign = 1;
    if (*s == '-') {
        sign = -1;
        ++s;
    }
    int32_t n = 0;
    while (*s >= '0' && *s <= '9') {
        n = n * 10 + (*s - '0');
        ++s;
    }
    return n * sign;
}

float simple_atof(const char* s) {
    return kernel::util::parse_float(s, 0.0f);
}

uint8_t simple_hex(char c) {
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(c - 'a' + 10);
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(c - 'A' + 10);
    return 0;
}

uint32_t parse_color(const char* s) {
    if (!s || *s == '\0') return kTransparent;
    // C10: $name → theme token lookup.
    if (s[0] == '$' && s[1]) {
        return lookup_theme_token(s + 1);
    }
    if (s[0] == '#' && s[1] && s[2] && s[3] && s[4] && s[5] && s[6]) {
        const uint8_t r = static_cast<uint8_t>(simple_hex(s[1]) * 16 + simple_hex(s[2]));
        const uint8_t g = static_cast<uint8_t>(simple_hex(s[3]) * 16 + simple_hex(s[4]));
        const uint8_t b = static_cast<uint8_t>(simple_hex(s[5]) * 16 + simple_hex(s[6]));
        return 0xFF000000U | (static_cast<uint32_t>(r) << 16) |
               (static_cast<uint32_t>(g) << 8) | static_cast<uint32_t>(b);
    }
    if (strcmp(s, "black") == 0) return 0xFF000000U;
    if (strcmp(s, "white") == 0) return 0xFFFFFFFFU;
    if (strcmp(s, "red") == 0) return 0xFFFF0000U;
    if (strcmp(s, "green") == 0) return 0xFF00FF00U;
    if (strcmp(s, "blue") == 0) return 0xFF0000FFU;
    if (strcmp(s, "yellow") == 0) return 0xFFFFFF00U;
    if (strcmp(s, "cyan") == 0) return 0xFF00FFFFU;
    if (strcmp(s, "magenta") == 0) return 0xFFFF00FFU;
    if (strcmp(s, "gray") == 0) return 0xFF808080U;
    if (strcmp(s, "darkgray") == 0) return 0xFF404040U;
    if (strcmp(s, "lightgray") == 0) return 0xFFC0C0C0U;
    if (strcmp(s, "orange") == 0) return 0xFFFFA500U;
    return kTransparent;
}

uint32_t parse_font_size(const char* s) {
    if (!s || *s == '\0') return 16;
    if (strcmp(s, "small") == 0) return 12;
    if (strcmp(s, "medium") == 0) return 16;
    if (strcmp(s, "large") == 0) return 24;
    if (strcmp(s, "xlarge") == 0) return 32;
    const int32_t n = simple_atoi(s);
    return n > 0 ? static_cast<uint32_t>(n) : 16U;
}

WidgetType parse_type(const char* s) {
    if (!s) return WidgetType::Unknown;
    if (strcmp(s, "label") == 0) return WidgetType::Label;
    if (strcmp(s, "button") == 0) return WidgetType::Button;
    if (strcmp(s, "panel") == 0) return WidgetType::Panel;
    if (strcmp(s, "container") == 0) return WidgetType::Container;
    if (strcmp(s, "slider") == 0) return WidgetType::Slider;
    if (strcmp(s, "input") == 0) return WidgetType::Input;
    if (strcmp(s, "progress") == 0) return WidgetType::Progress;
    if (strcmp(s, "image") == 0) return WidgetType::Image;
    if (strcmp(s, "graph") == 0) return WidgetType::Graph;
    return WidgetType::Unknown;
}

LayoutType parse_layout(const char* s) {
    if (!s) return LayoutType::None;
    if (strcmp(s, "horizontal") == 0) return LayoutType::Horizontal;
    if (strcmp(s, "vertical") == 0) return LayoutType::Vertical;
    if (strcmp(s, "grid") == 0) return LayoutType::Grid;
    return LayoutType::None;
}

Align parse_align(const char* s) {
    if (!s) return Align::Left;
    if (strcmp(s, "center") == 0) return Align::Center;
    if (strcmp(s, "right") == 0) return Align::Right;
    return Align::Left;
}

BuilderEvent parse_event(const char* s) {
    if (!s) return BuilderEvent::None;
    if (strcmp(s, "click") == 0) return BuilderEvent::Click;
    if (strcmp(s, "change") == 0) return BuilderEvent::Change;
    if (strcmp(s, "timer") == 0) return BuilderEvent::Timer;
    if (strcmp(s, "long_press") == 0) return BuilderEvent::LongPress;
    return BuilderEvent::None;
}

RecordType parse_record_type(const char* s) {
    if (!s) return RecordType::Unknown;
    if (strcmp(s, "page") == 0) return RecordType::Page;
    if (strcmp(s, "dialog") == 0) return RecordType::Dialog;
    if (strcmp(s, "theme") == 0) return RecordType::Theme;
    if (strcmp(s, "include") == 0) return RecordType::Include;
    if (strcmp(s, "child") == 0) return RecordType::Child;
    if (strcmp(s, "action") == 0) return RecordType::Action;
    return parse_type(s) != WidgetType::Unknown ? RecordType::Widget : RecordType::Unknown;
}

void set_error(uint32_t line, const char* message) {
    g_last_error_line = line;
    copy_field(g_last_error, sizeof(g_last_error), message, message ? strlen(message) : 0);
}

void clear_error() {
    g_last_error[0] = '\0';
    g_last_error_line = 0;
}

struct KeyValueField {
    char key[32] = {};
    char value[MAX_FIELD_LEN] = {};
};

uint32_t parse_fields(const char* record, size_t len, KeyValueField* fields, uint32_t max_fields) {
    if (!record || len == 0 || !fields || max_fields == 0) return 0;
    const char* end = record + len;
    const char* type_end = record;
    while (type_end < end && *type_end != '\t' && *type_end != '\n') ++type_end;

    const char* p = type_end;
    if (p < end && *p == '\t') ++p;

    uint32_t count = 0;
    while (p < end && *p != '\n' && count < max_fields) {
        const char* key_start = p;
        while (p < end && *p != '=' && *p != '\t' && *p != '\n') ++p;
        const size_t key_len = static_cast<size_t>(p - key_start);
        if (key_len == 0 || key_len >= sizeof(fields[count].key)) {
            while (p < end && *p != '\t' && *p != '\n') ++p;
            if (p < end && *p == '\t') ++p;
            continue;
        }
        copy_field(fields[count].key, sizeof(fields[count].key), key_start, key_len);
        if (p < end && *p == '=') {
            ++p;
            const char* value_start = p;
            while (p < end && *p != '\t' && *p != '\n') ++p;
            copy_field(fields[count].value, sizeof(fields[count].value), value_start,
                       static_cast<size_t>(p - value_start));
        }
        ++count;
        if (p < end && *p == '\t') ++p;
    }
    return count;
}

const char* field_value(const KeyValueField* fields, uint32_t count, const char* key) {
    if (!fields || !key) return nullptr;
    for (uint32_t i = 0; i < count; ++i) {
        if (strcmp(fields[i].key, key) == 0) return fields[i].value;
    }
    return nullptr;
}

[[maybe_unused]] int32_t text_x_for_align(int32_t x, uint32_t width, const char* text, Align align) {
    if (!text || align == Align::Left || width == 0) return x;
    const int32_t text_w = static_cast<int32_t>(strlen(text) * 8U);
    if (align == Align::Center) return x + static_cast<int32_t>(width / 2) - text_w / 2;
    return x + static_cast<int32_t>(width) - text_w - 8;
}

// uint16_t — the existing catalogue + three new operator-facing pages
// (network, axis status, tool change) push this enum past 256 entries.
enum class BindKind : uint16_t {
    None = 0,
    Mode,
    Alarm,
    Prompt,
    CycleProgress,
    Torque,
    // In the order of MachineSnapshot::motor_torque.
    TorqueX, TorqueY, TorqueY2, TorqueZ, TorqueB, TorqueC, TorqueSpindle,
    Feed,
    Spindle,
    AxisX,
    AxisY,
    AxisZ,
    AxisB,
    AxisC,
    PageIndex,
    PageName,
    ProgramName,
    ProgramCount,
    ProgramBlocks,
    ProgramBytes,
    PreviewPoints,
    WorkName,
    ToolName,
    WorkOffsetX,
    WorkOffsetY,
    WorkOffsetZ,
    WorkOffsetA,
    ToolLength,
    ToolRadius,
    ToolWear,
    MacroName,
    MacroActive,
    MacroStatus,
    MacroStep,
    MacroCount,
    MacroMessage,
    ProbeX,
    ProbeY,
    ProbeZ,
    ProbeDone,
    ProbeStylus,
    ProbeCenterX,
    ProbeCenterY,
    ProbeSizeX,
    ProbeSizeY,
    ProbeShiftX,
    ProbeShiftY,
    ProbeShiftZ,
    ProbeSphereReady,
    ProbeSpherePoints,
    AxisXCmd, AxisYCmd, AxisZCmd, AxisBCmd, AxisCCmd,
    AxisXAct, AxisYAct, AxisZAct, AxisBAct, AxisCAct,
    AxisXDtg, AxisYDtg, AxisZDtg, AxisBDtg, AxisCDtg,
    AxisXHomed, AxisYHomed, AxisZHomed, AxisBHomed, AxisCHomed,
    Wcs,
    Units,
    SpindleRpm,
    SpindleLoad,
    BlockCurrent,
    BlockNext,
    Runtime,
    Parts,
    MdiInput,
    MdiLast,
    MdiStatus,
    MdiMessage,
    MdiDepth,
    SelectedAxis,
    JogIncrement,
    ActiveTool,
    ViewToolpath,
    ViewToolpods,
    EcState,
    EcSlaves,
    EcMiss,
    EcTrips,
    EcFault,
    EcCycleP99,
    EcCycleMax,
    EcPeriod,
    EcCycles,
    EcTxFrames,
    EcRxFrames,
    EcDcFault,         // bool: DC sync drift latch tripped
    EcDcDriftMaxNs,    // peak |drift| since boot, ns
    EcDcDriftLastNs,   // most recent sample, ns (signed; rendered abs)
    EcDcSamples,       // total DC drift samples taken
    EcDcTrips,         // total DC drift fault latches
    SpindleOverride,   // operator-side spindle override percent (0..150)
    RestartPending,    // bool: restart-confirm wizard staged
    RestartLine,       // target line number
    RestartTool,       // reconstructed active tool (1-based)
    RestartWcs,        // reconstructed WCS (G54..G59)
    RestartFeed,       // reconstructed F word
    RestartSpindle,    // reconstructed S word
    RestartCoolant,    // reconstructed coolant flags rendered as text
    RestartTable,      // table as a spindle, or the angle the spindle is locked at
    RestartPlace,      // where the axes go first
    RestartNote,       // what CYCLE START will do, or what is in the way
    RestartBlocked,    // 1 if something is in the way
    StoppedLine,       // line the last run was stopped in
    OptionalStop,      // M1 pauses
    Channel0BarrierMs, // Channel 0 barrier-timeout countdown in ms
    Channel1BarrierMs, // Channel 1 barrier-timeout countdown in ms
    // C14: per-channel HMI bindings. Mill-turn (two channels) wants
    // side-by-side feed / spindle / state readouts on the same page;
    // the existing `feed` and `spindle` binds aggregate across the
    // machine. These four expose channel-N's overrides directly via
    // motion::g_motion.channel(N).overrides.
    Channel0FeedPermille,
    Channel1FeedPermille,
    Channel0SpindlePermille,
    Channel1SpindlePermille,
    Alarm0Id, Alarm0Severity, Alarm0Axis, Alarm0Message, Alarm0Time,
    Alarm1Id, Alarm1Severity, Alarm1Axis, Alarm1Message, Alarm1Time,
    Alarm2Id, Alarm2Severity, Alarm2Axis, Alarm2Message, Alarm2Time,
    Alarm3Id, Alarm3Severity, Alarm3Axis, Alarm3Message, Alarm3Time,
    AlarmActiveCount,
    AlarmHistoryCount,
    // Per-slot WCS readouts (G54..G59 X/Y/Z/A) — 24 entries laid out as
    // axis-major within each slot to keep the switch arithmetic trivial:
    // (bind - WorkOffset0X) / 4 = slot, ... % 4 = axis.
    WorkOffset0X, WorkOffset0Y, WorkOffset0Z, WorkOffset0A,
    WorkOffset1X, WorkOffset1Y, WorkOffset1Z, WorkOffset1A,
    WorkOffset2X, WorkOffset2Y, WorkOffset2Z, WorkOffset2A,
    WorkOffset3X, WorkOffset3Y, WorkOffset3Z, WorkOffset3A,
    WorkOffset4X, WorkOffset4Y, WorkOffset4Z, WorkOffset4A,
    WorkOffset5X, WorkOffset5Y, WorkOffset5Z, WorkOffset5A,
    // Per-slot tool table (T1..T8) — same layout: slot-major, three
    // fields per slot (length, radius, wear).
    Tool0Length, Tool0Radius, Tool0Wear,
    Tool1Length, Tool1Radius, Tool1Wear,
    Tool2Length, Tool2Radius, Tool2Wear,
    Tool3Length, Tool3Radius, Tool3Wear,
    Tool4Length, Tool4Radius, Tool4Wear,
    Tool5Length, Tool5Radius, Tool5Wear,
    Tool6Length, Tool6Radius, Tool6Wear,
    Tool7Length, Tool7Radius, Tool7Wear,
    AxisXNearLimit, AxisYNearLimit, AxisZNearLimit, AxisBNearLimit, AxisCNearLimit,
    OperatorMode,
    // Per-row program browser readouts (slot 0..7) — name / size / selected /
    // loaded laid out as field-major within each row so the dispatch in
    // bound_numeric_value / format_bind_value stays a single arithmetic step.
    Program0Name, Program0Size, Program0Selected, Program0Loaded,
    Program1Name, Program1Size, Program1Selected, Program1Loaded,
    Program2Name, Program2Size, Program2Selected, Program2Loaded,
    Program3Name, Program3Size, Program3Selected, Program3Loaded,
    Program4Name, Program4Size, Program4Selected, Program4Loaded,
    Program5Name, Program5Size, Program5Selected, Program5Loaded,
    Program6Name, Program6Size, Program6Selected, Program6Loaded,
    Program7Name, Program7Size, Program7Selected, Program7Loaded,
    // Guided-homing wizard — operator-driven plan state surfaced from
    // ui::operator_api::homing_snapshot().
    HomingAxis, HomingMethod, HomingState, HomingMessage, HomingFastCps, HomingSlowCps,
    // Guided probing wizard — operator-driven cycle plan + live progress
    // surfaced from ui::operator_api::probe_wizard_snapshot().
    ProbeWizardState, ProbeWizardCycle, ProbeWizardStep, ProbeWizardTotal,
    ProbeWizardMessage, ProbeWizardResultX, ProbeWizardResultY, ProbeWizardResultZ,
    ProbeWizardResultValid,
    // The M-CODES page; ui/mcode_editor.cpp says what each one stands for.
    McodeFirst, McodeLast = McodeFirst + kernel::ui::mcode_editor::kBinds - 1,
    // TOOLS, CHANGER and MILL-TURN; ui/tool_pages.cpp.
    ToolPageFirst, ToolPageLast = ToolPageFirst + kernel::ui::tool_pages::kBinds - 1,
    // GEAR; ui/gear_page.cpp.
    GearFirst, GearLast = GearFirst + kernel::ui::gear_page::kBinds - 1,
    // PROBE under OFFSETS; ui/measure_page.cpp.
    MeasureFirst, MeasureLast = MeasureFirst + kernel::ui::measure_page::kBinds - 1,
    // 5-AXIS under COMPENSATION; ui/axes_page.cpp.
    Axes5First, Axes5Last = Axes5First + kernel::ui::axes_page::kBinds - 1,
    // SPINDLE under SERVICE; ui/spindle_page.cpp.
    HealthFirst, HealthLast = HealthFirst + kernel::ui::spindle_page::kBinds - 1,
    // Compensation operator surface (cal_*, cal_geometry, sphere_*) backed by
    // ui::operator_api::calibration_snapshot(). PEC table rows are
    // axis-major: the snapshot already filters to the operator-selected
    // axis, so binds 0..7 are positions and errors for that axis.
    CalPecAxis, CalPecEnabled, CalPecCount,
    CalPecPendingPos, CalPecPendingErr, CalRotaryOffset,
    CalPec0Pos, CalPec0Err, CalPec1Pos, CalPec1Err,
    CalPec2Pos, CalPec2Err, CalPec3Pos, CalPec3Err,
    CalPec4Pos, CalPec4Err, CalPec5Pos, CalPec5Err,
    CalPec6Pos, CalPec6Err, CalPec7Pos, CalPec7Err,
    CalGeomXy, CalGeomXz, CalGeomYz, CalGeomEnabled,
    // Network setup page — projection of hmi::Service state via
    // operator_api::network_snapshot. IP / gateway / pending fields are
    // formatted dotted-quad in format_bind_value; mac is colon-hex.
    NetIp, NetGateway, NetMac, NetDhcpState, NetLinkState,
    NetPendingIp, NetPendingGateway, NetPendingPingTarget,
    NetLastPingTarget, NetLastPingResult, NetLastPingRtt,
    NetRxRequests, NetTxResponses, NetUptime, NetNicName,
    // Per-axis status sub-page — reads the SELECTED axis. All bindings
    // pull from operator_api::axis_status_snapshot() so a single
    // set_selected_axis call refreshes every value on the page.
    AxisDetailDrive, AxisDetailTrajState, AxisDetailMode,
    AxisDetailEnabled, AxisDetailFault, AxisDetailHomed,
    AxisDetailErrorCode, AxisDetailFollowingErr, AxisDetailMaxFollowingErr,
    AxisDetailVmax, AxisDetailAccel, AxisDetailJerk,
    AxisDetailCmd, AxisDetailAct, AxisDetailStatusWord, AxisDetailControlWord,
    // Tool change wizard — confirmation flow over the toolpod registry.
    ToolChangeCurrent, ToolChangeTarget, ToolChangeState, ToolChangeMessage,
    ToolChangeCurrentPod, ToolChangeCurrentStation, ToolChangeCurrentLabel,
    ToolChangeTargetPod, ToolChangeTargetStation, ToolChangeTargetLabel,
    ToolChangeStep, ToolChangeTotalSteps,
    // Tier 5 — operator-visible look-ahead / fault / TCP surfaces. Numeric
    // bindings return the live count for sliders + labels; string bindings
    // (KlogTail / TcpStatus) build a multi-line text the fault dialog can
    // show inline. The motion / klog / interp APIs already exist —
    // operator-side CLI verbs are queue_depth / tq / klog / tcp.
    LookaheadDepthCh0, LookaheadDepthCh1,
    LookaheadCapacity,            // motion::PathQueue::DEPTH (constant; useful for slider max=)
    KlogTail,                     // last few klog lines, formatted via klog::tail
    TcpStatus,                    // "off / head CB / ch0 on" composite string
    // Lights-out — per-pallet status text + scheduler dashboard. Pallet
    // bindings index into ::machine::pallet::g_service by row 0..3.
    PalletId0, PalletId1, PalletId2, PalletId3,
    PalletStatus0, PalletStatus1, PalletStatus2, PalletStatus3,
    PalletProgram0, PalletProgram1, PalletProgram2, PalletProgram3,
    PalletCycles0, PalletCycles1, PalletCycles2, PalletCycles3,
    SchedulerState,               // "idle / running / holding / stopped"
    SchedulerActiveJob,           // active job's id or "(none)"
    SchedulerJobCount,            // number of jobs in the queue
};

int mcode_bind(BindKind bind) {
    const int at = static_cast<int>(bind) - static_cast<int>(BindKind::McodeFirst);
    return at >= 0 && at < kernel::ui::mcode_editor::kBinds ? at : -1;
}

int tool_page_bind(BindKind bind) {
    const int at = static_cast<int>(bind) - static_cast<int>(BindKind::ToolPageFirst);
    return at >= 0 && at < kernel::ui::tool_pages::kBinds ? at : -1;
}

int gear_bind(BindKind bind) {
    const int at = static_cast<int>(bind) - static_cast<int>(BindKind::GearFirst);
    return at >= 0 && at < kernel::ui::gear_page::kBinds ? at : -1;
}

int measure_bind(BindKind bind) {
    const int at = static_cast<int>(bind) - static_cast<int>(BindKind::MeasureFirst);
    return at >= 0 && at < kernel::ui::measure_page::kBinds ? at : -1;
}

int axes5_bind(BindKind bind) {
    const int at = static_cast<int>(bind) - static_cast<int>(BindKind::Axes5First);
    return at >= 0 && at < kernel::ui::axes_page::kBinds ? at : -1;
}

int health_bind(BindKind bind) {
    const int at = static_cast<int>(bind) - static_cast<int>(BindKind::HealthFirst);
    return at >= 0 && at < kernel::ui::spindle_page::kBinds ? at : -1;
}

BindKind parse_bind(const char* s) {
    if (strncmp(s, "health:", 7) == 0) {
        const int at = kernel::ui::spindle_page::bind_index(s + 7);
        return at < 0 ? BindKind::None : static_cast<BindKind>(static_cast<int>(BindKind::HealthFirst) + at);
    }
    if (strncmp(s, "axes5:", 6) == 0) {
        const int at = kernel::ui::axes_page::bind_index(s + 6);
        return at < 0 ? BindKind::None : static_cast<BindKind>(static_cast<int>(BindKind::Axes5First) + at);
    }
    if (strncmp(s, "measure:", 8) == 0) {
        const int at = kernel::ui::measure_page::bind_index(s + 8);
        return at < 0 ? BindKind::None : static_cast<BindKind>(static_cast<int>(BindKind::MeasureFirst) + at);
    }
    if (strncmp(s, "gear:", 5) == 0) {
        const int at = kernel::ui::gear_page::bind_index(s + 5);
        return at < 0 ? BindKind::None : static_cast<BindKind>(static_cast<int>(BindKind::GearFirst) + at);
    }
    if (strncmp(s, "tools:", 6) == 0) {
        const int at = kernel::ui::tool_pages::bind_index(s + 6);
        return at < 0 ? BindKind::None : static_cast<BindKind>(static_cast<int>(BindKind::ToolPageFirst) + at);
    }
    if (strncmp(s, "mcode:", 6) == 0) {
        const int at = kernel::ui::mcode_editor::bind_index(s + 6);
        return at < 0 ? BindKind::None : static_cast<BindKind>(static_cast<int>(BindKind::McodeFirst) + at);
    }
    if (!s || *s == '\0') return BindKind::None;
    if (strcmp(s, "mode") == 0) return BindKind::Mode;
    if (strcmp(s, "alarm") == 0) return BindKind::Alarm;
    if (strcmp(s, "prompt") == 0) return BindKind::Prompt;
    if (strcmp(s, "cycle_progress") == 0) return BindKind::CycleProgress;
    if (strcmp(s, "torque") == 0) return BindKind::Torque;
    if (strcmp(s, "torque:x") == 0) return BindKind::TorqueX;
    if (strcmp(s, "torque:y") == 0) return BindKind::TorqueY;
    if (strcmp(s, "torque:y2") == 0) return BindKind::TorqueY2;
    if (strcmp(s, "torque:z") == 0) return BindKind::TorqueZ;
    if (strcmp(s, "torque:b") == 0 || strcmp(s, "torque:a") == 0) return BindKind::TorqueB;
    if (strcmp(s, "torque:c") == 0) return BindKind::TorqueC;
    if (strcmp(s, "torque:spindle") == 0) return BindKind::TorqueSpindle;
    if (strcmp(s, "feed") == 0) return BindKind::Feed;
    if (strcmp(s, "spindle") == 0) return BindKind::Spindle;
    if (strcmp(s, "spindle_override") == 0) return BindKind::SpindleOverride;
    if (strcmp(s, "restart:pending") == 0) return BindKind::RestartPending;
    if (strcmp(s, "restart:line")    == 0) return BindKind::RestartLine;
    if (strcmp(s, "restart:tool")    == 0) return BindKind::RestartTool;
    if (strcmp(s, "restart:wcs")     == 0) return BindKind::RestartWcs;
    if (strcmp(s, "restart:feed")    == 0) return BindKind::RestartFeed;
    if (strcmp(s, "restart:spindle") == 0) return BindKind::RestartSpindle;
    if (strcmp(s, "restart:coolant") == 0) return BindKind::RestartCoolant;
    if (strcmp(s, "restart:table")   == 0) return BindKind::RestartTable;
    if (strcmp(s, "restart:place")   == 0) return BindKind::RestartPlace;
    if (strcmp(s, "restart:note")    == 0) return BindKind::RestartNote;
    if (strcmp(s, "restart:blocked") == 0) return BindKind::RestartBlocked;
    if (strcmp(s, "restart:stopped") == 0) return BindKind::StoppedLine;
    if (strcmp(s, "optional_stop")   == 0) return BindKind::OptionalStop;
    if (strcmp(s, "channel:0:barrier_ms") == 0) return BindKind::Channel0BarrierMs;
    if (strcmp(s, "channel:1:barrier_ms") == 0) return BindKind::Channel1BarrierMs;
    if (strcmp(s, "channel:0:feed") == 0)       return BindKind::Channel0FeedPermille;
    if (strcmp(s, "channel:1:feed") == 0)       return BindKind::Channel1FeedPermille;
    if (strcmp(s, "channel:0:spindle") == 0)    return BindKind::Channel0SpindlePermille;
    if (strcmp(s, "channel:1:spindle") == 0)    return BindKind::Channel1SpindlePermille;
    if (strcmp(s, "axis:x") == 0) return BindKind::AxisX;
    if (strcmp(s, "axis:y") == 0) return BindKind::AxisY;
    if (strcmp(s, "axis:z") == 0) return BindKind::AxisZ;
    if (strcmp(s, "axis:b") == 0 || strcmp(s, "axis:a") == 0) return BindKind::AxisB;
    if (strcmp(s, "axis:c") == 0) return BindKind::AxisC;
    if (strcmp(s, "page") == 0) return BindKind::PageIndex;
    if (strcmp(s, "page_name") == 0) return BindKind::PageName;
    if (strcmp(s, "program_name") == 0) return BindKind::ProgramName;
    if (strcmp(s, "program_count") == 0) return BindKind::ProgramCount;
    if (strcmp(s, "program_blocks") == 0) return BindKind::ProgramBlocks;
    if (strcmp(s, "program_bytes") == 0) return BindKind::ProgramBytes;
    if (strcmp(s, "preview_points") == 0) return BindKind::PreviewPoints;
    if (strcmp(s, "work_name") == 0) return BindKind::WorkName;
    if (strcmp(s, "tool_name") == 0) return BindKind::ToolName;
    if (strcmp(s, "work_offset:x") == 0) return BindKind::WorkOffsetX;
    if (strcmp(s, "work_offset:y") == 0) return BindKind::WorkOffsetY;
    if (strcmp(s, "work_offset:z") == 0) return BindKind::WorkOffsetZ;
    if (strcmp(s, "work_offset:b") == 0 || strcmp(s, "work_offset:a") == 0) return BindKind::WorkOffsetA;
    if (strcmp(s, "tool_length") == 0) return BindKind::ToolLength;
    if (strcmp(s, "tool_radius") == 0) return BindKind::ToolRadius;
    if (strcmp(s, "tool_wear") == 0) return BindKind::ToolWear;
    if (strcmp(s, "macro_name") == 0) return BindKind::MacroName;
    if (strcmp(s, "macro_active") == 0) return BindKind::MacroActive;
    if (strcmp(s, "macro_status") == 0) return BindKind::MacroStatus;
    if (strcmp(s, "macro_step") == 0) return BindKind::MacroStep;
    if (strcmp(s, "macro_count") == 0) return BindKind::MacroCount;
    if (strcmp(s, "macro_message") == 0) return BindKind::MacroMessage;
    if (strcmp(s, "probe_x") == 0) return BindKind::ProbeX;
    if (strcmp(s, "probe_y") == 0) return BindKind::ProbeY;
    if (strcmp(s, "probe_z") == 0) return BindKind::ProbeZ;
    if (strcmp(s, "probe_done") == 0) return BindKind::ProbeDone;
    if (strcmp(s, "probe_stylus") == 0) return BindKind::ProbeStylus;
    if (strcmp(s, "probe_center_x") == 0) return BindKind::ProbeCenterX;
    if (strcmp(s, "probe_center_y") == 0) return BindKind::ProbeCenterY;
    if (strcmp(s, "probe_size_x") == 0) return BindKind::ProbeSizeX;
    if (strcmp(s, "probe_size_y") == 0) return BindKind::ProbeSizeY;
    if (strcmp(s, "probe_shift_x") == 0) return BindKind::ProbeShiftX;
    if (strcmp(s, "probe_shift_y") == 0) return BindKind::ProbeShiftY;
    if (strcmp(s, "probe_shift_z") == 0) return BindKind::ProbeShiftZ;
    if (strcmp(s, "probe_sphere_ready") == 0) return BindKind::ProbeSphereReady;
    if (strcmp(s, "probe_sphere_points") == 0) return BindKind::ProbeSpherePoints;
    if (strcmp(s, "axis:x:cmd") == 0) return BindKind::AxisXCmd;
    if (strcmp(s, "axis:y:cmd") == 0) return BindKind::AxisYCmd;
    if (strcmp(s, "axis:z:cmd") == 0) return BindKind::AxisZCmd;
    if (strcmp(s, "axis:b:cmd") == 0 || strcmp(s, "axis:a:cmd") == 0) return BindKind::AxisBCmd;
    if (strcmp(s, "axis:c:cmd") == 0) return BindKind::AxisCCmd;
    if (strcmp(s, "axis:x:act") == 0) return BindKind::AxisXAct;
    if (strcmp(s, "axis:y:act") == 0) return BindKind::AxisYAct;
    if (strcmp(s, "axis:z:act") == 0) return BindKind::AxisZAct;
    if (strcmp(s, "axis:b:act") == 0 || strcmp(s, "axis:a:act") == 0) return BindKind::AxisBAct;
    if (strcmp(s, "axis:c:act") == 0) return BindKind::AxisCAct;
    if (strcmp(s, "axis:x:dtg") == 0) return BindKind::AxisXDtg;
    if (strcmp(s, "axis:y:dtg") == 0) return BindKind::AxisYDtg;
    if (strcmp(s, "axis:z:dtg") == 0) return BindKind::AxisZDtg;
    if (strcmp(s, "axis:b:dtg") == 0 || strcmp(s, "axis:a:dtg") == 0) return BindKind::AxisBDtg;
    if (strcmp(s, "axis:c:dtg") == 0) return BindKind::AxisCDtg;
    if (strcmp(s, "axis:x:homed") == 0) return BindKind::AxisXHomed;
    if (strcmp(s, "axis:y:homed") == 0) return BindKind::AxisYHomed;
    if (strcmp(s, "axis:z:homed") == 0) return BindKind::AxisZHomed;
    if (strcmp(s, "axis:b:homed") == 0 || strcmp(s, "axis:a:homed") == 0) return BindKind::AxisBHomed;
    if (strcmp(s, "axis:c:homed") == 0) return BindKind::AxisCHomed;
    if (strcmp(s, "wcs") == 0) return BindKind::Wcs;
    if (strcmp(s, "units") == 0) return BindKind::Units;
    if (strcmp(s, "spindle_rpm") == 0) return BindKind::SpindleRpm;
    if (strcmp(s, "spindle_load") == 0) return BindKind::SpindleLoad;
    if (strcmp(s, "block_current") == 0) return BindKind::BlockCurrent;
    if (strcmp(s, "block_next") == 0) return BindKind::BlockNext;
    if (strcmp(s, "runtime") == 0) return BindKind::Runtime;
    if (strcmp(s, "parts") == 0) return BindKind::Parts;
    if (strcmp(s, "mdi:input") == 0) return BindKind::MdiInput;
    if (strcmp(s, "mdi:last") == 0) return BindKind::MdiLast;
    if (strcmp(s, "mdi:status") == 0) return BindKind::MdiStatus;
    if (strcmp(s, "mdi:message") == 0) return BindKind::MdiMessage;
    if (strcmp(s, "mdi:depth") == 0) return BindKind::MdiDepth;
    if (strcmp(s, "selected_axis") == 0) return BindKind::SelectedAxis;
    if (strcmp(s, "jog_increment") == 0) return BindKind::JogIncrement;
    if (strcmp(s, "active_tool") == 0) return BindKind::ActiveTool;
    if (strcmp(s, "view_toolpath") == 0) return BindKind::ViewToolpath;
    if (strcmp(s, "view_toolpods") == 0) return BindKind::ViewToolpods;
    if (strcmp(s, "ec:state")  == 0) return BindKind::EcState;
    if (strcmp(s, "ec:slaves") == 0) return BindKind::EcSlaves;
    if (strcmp(s, "ec:miss")   == 0) return BindKind::EcMiss;
    if (strcmp(s, "ec:trips")  == 0) return BindKind::EcTrips;
    if (strcmp(s, "ec:fault")  == 0) return BindKind::EcFault;
    if (strcmp(s, "ec:p99")    == 0) return BindKind::EcCycleP99;
    if (strcmp(s, "ec:max")    == 0) return BindKind::EcCycleMax;
    if (strcmp(s, "ec:period") == 0) return BindKind::EcPeriod;
    if (strcmp(s, "ec:cycles") == 0) return BindKind::EcCycles;
    if (strcmp(s, "ec:tx")     == 0) return BindKind::EcTxFrames;
    if (strcmp(s, "ec:rx")     == 0) return BindKind::EcRxFrames;
    if (strcmp(s, "ec:dc_fault")     == 0) return BindKind::EcDcFault;
    if (strcmp(s, "ec:dc_drift_max") == 0) return BindKind::EcDcDriftMaxNs;
    if (strcmp(s, "ec:dc_drift_last")== 0) return BindKind::EcDcDriftLastNs;
    if (strcmp(s, "ec:dc_samples")   == 0) return BindKind::EcDcSamples;
    if (strcmp(s, "ec:dc_trips")     == 0) return BindKind::EcDcTrips;
    if (strcmp(s, "alarm:active_count")  == 0) return BindKind::AlarmActiveCount;
    if (strcmp(s, "alarm:history_count") == 0) return BindKind::AlarmHistoryCount;
    // Per-slot WCS / tool tokens. Match exact strings; any typo falls
    // through to BindKind::None so the editor's catalogue stays the
    // single source of truth for valid names.
    {
        static const struct { const char* s; BindKind b; } kWcs[] = {
            {"wcs:G54:x", BindKind::WorkOffset0X}, {"wcs:G54:y", BindKind::WorkOffset0Y},
            {"wcs:G54:z", BindKind::WorkOffset0Z}, {"wcs:G54:a", BindKind::WorkOffset0A}, {"wcs:G54:b", BindKind::WorkOffset0A},
            {"wcs:G55:x", BindKind::WorkOffset1X}, {"wcs:G55:y", BindKind::WorkOffset1Y},
            {"wcs:G55:z", BindKind::WorkOffset1Z}, {"wcs:G55:a", BindKind::WorkOffset1A}, {"wcs:G55:b", BindKind::WorkOffset1A},
            {"wcs:G56:x", BindKind::WorkOffset2X}, {"wcs:G56:y", BindKind::WorkOffset2Y},
            {"wcs:G56:z", BindKind::WorkOffset2Z}, {"wcs:G56:a", BindKind::WorkOffset2A}, {"wcs:G56:b", BindKind::WorkOffset2A},
            {"wcs:G57:x", BindKind::WorkOffset3X}, {"wcs:G57:y", BindKind::WorkOffset3Y},
            {"wcs:G57:z", BindKind::WorkOffset3Z}, {"wcs:G57:a", BindKind::WorkOffset3A}, {"wcs:G57:b", BindKind::WorkOffset3A},
            {"wcs:G58:x", BindKind::WorkOffset4X}, {"wcs:G58:y", BindKind::WorkOffset4Y},
            {"wcs:G58:z", BindKind::WorkOffset4Z}, {"wcs:G58:a", BindKind::WorkOffset4A}, {"wcs:G58:b", BindKind::WorkOffset4A},
            {"wcs:G59:x", BindKind::WorkOffset5X}, {"wcs:G59:y", BindKind::WorkOffset5Y},
            {"wcs:G59:z", BindKind::WorkOffset5Z}, {"wcs:G59:a", BindKind::WorkOffset5A}, {"wcs:G59:b", BindKind::WorkOffset5A},
        };
        for (const auto& e : kWcs) if (strcmp(s, e.s) == 0) return e.b;
        static const struct { const char* s; BindKind b; } kTools[] = {
            {"tool:T1:length", BindKind::Tool0Length}, {"tool:T1:radius", BindKind::Tool0Radius}, {"tool:T1:wear", BindKind::Tool0Wear},
            {"tool:T2:length", BindKind::Tool1Length}, {"tool:T2:radius", BindKind::Tool1Radius}, {"tool:T2:wear", BindKind::Tool1Wear},
            {"tool:T3:length", BindKind::Tool2Length}, {"tool:T3:radius", BindKind::Tool2Radius}, {"tool:T3:wear", BindKind::Tool2Wear},
            {"tool:T4:length", BindKind::Tool3Length}, {"tool:T4:radius", BindKind::Tool3Radius}, {"tool:T4:wear", BindKind::Tool3Wear},
            {"tool:T5:length", BindKind::Tool4Length}, {"tool:T5:radius", BindKind::Tool4Radius}, {"tool:T5:wear", BindKind::Tool4Wear},
            {"tool:T6:length", BindKind::Tool5Length}, {"tool:T6:radius", BindKind::Tool5Radius}, {"tool:T6:wear", BindKind::Tool5Wear},
            {"tool:T7:length", BindKind::Tool6Length}, {"tool:T7:radius", BindKind::Tool6Radius}, {"tool:T7:wear", BindKind::Tool6Wear},
            {"tool:T8:length", BindKind::Tool7Length}, {"tool:T8:radius", BindKind::Tool7Radius}, {"tool:T8:wear", BindKind::Tool7Wear},
        };
        for (const auto& e : kTools) if (strcmp(s, e.s) == 0) return e.b;
    }
    if (strcmp(s, "axis:x:near_limit") == 0) return BindKind::AxisXNearLimit;
    if (strcmp(s, "axis:y:near_limit") == 0) return BindKind::AxisYNearLimit;
    if (strcmp(s, "axis:z:near_limit") == 0) return BindKind::AxisZNearLimit;
    if (strcmp(s, "axis:b:near_limit") == 0 || strcmp(s, "axis:a:near_limit") == 0) return BindKind::AxisBNearLimit;
    if (strcmp(s, "axis:c:near_limit") == 0) return BindKind::AxisCNearLimit;
    if (strcmp(s, "operator_mode") == 0) return BindKind::OperatorMode;
    if (strcmp(s, "alarm:0:id")   == 0) return BindKind::Alarm0Id;
    if (strcmp(s, "alarm:0:sev")  == 0) return BindKind::Alarm0Severity;
    if (strcmp(s, "alarm:0:axis") == 0) return BindKind::Alarm0Axis;
    if (strcmp(s, "alarm:0:msg")  == 0) return BindKind::Alarm0Message;
    if (strcmp(s, "alarm:0:time") == 0) return BindKind::Alarm0Time;
    if (strcmp(s, "alarm:1:id")   == 0) return BindKind::Alarm1Id;
    if (strcmp(s, "alarm:1:sev")  == 0) return BindKind::Alarm1Severity;
    if (strcmp(s, "alarm:1:axis") == 0) return BindKind::Alarm1Axis;
    if (strcmp(s, "alarm:1:msg")  == 0) return BindKind::Alarm1Message;
    if (strcmp(s, "alarm:1:time") == 0) return BindKind::Alarm1Time;
    if (strcmp(s, "alarm:2:id")   == 0) return BindKind::Alarm2Id;
    if (strcmp(s, "alarm:2:sev")  == 0) return BindKind::Alarm2Severity;
    if (strcmp(s, "alarm:2:axis") == 0) return BindKind::Alarm2Axis;
    if (strcmp(s, "alarm:2:msg")  == 0) return BindKind::Alarm2Message;
    if (strcmp(s, "alarm:2:time") == 0) return BindKind::Alarm2Time;
    if (strcmp(s, "alarm:3:id")   == 0) return BindKind::Alarm3Id;
    if (strcmp(s, "alarm:3:sev")  == 0) return BindKind::Alarm3Severity;
    if (strcmp(s, "alarm:3:axis") == 0) return BindKind::Alarm3Axis;
    if (strcmp(s, "alarm:3:msg")  == 0) return BindKind::Alarm3Message;
    if (strcmp(s, "alarm:3:time") == 0) return BindKind::Alarm3Time;
    {
        static const struct { const char* s; BindKind b; } kPrograms[] = {
            {"program:0:name", BindKind::Program0Name}, {"program:0:size", BindKind::Program0Size},
            {"program:0:selected", BindKind::Program0Selected}, {"program:0:loaded", BindKind::Program0Loaded},
            {"program:1:name", BindKind::Program1Name}, {"program:1:size", BindKind::Program1Size},
            {"program:1:selected", BindKind::Program1Selected}, {"program:1:loaded", BindKind::Program1Loaded},
            {"program:2:name", BindKind::Program2Name}, {"program:2:size", BindKind::Program2Size},
            {"program:2:selected", BindKind::Program2Selected}, {"program:2:loaded", BindKind::Program2Loaded},
            {"program:3:name", BindKind::Program3Name}, {"program:3:size", BindKind::Program3Size},
            {"program:3:selected", BindKind::Program3Selected}, {"program:3:loaded", BindKind::Program3Loaded},
            {"program:4:name", BindKind::Program4Name}, {"program:4:size", BindKind::Program4Size},
            {"program:4:selected", BindKind::Program4Selected}, {"program:4:loaded", BindKind::Program4Loaded},
            {"program:5:name", BindKind::Program5Name}, {"program:5:size", BindKind::Program5Size},
            {"program:5:selected", BindKind::Program5Selected}, {"program:5:loaded", BindKind::Program5Loaded},
            {"program:6:name", BindKind::Program6Name}, {"program:6:size", BindKind::Program6Size},
            {"program:6:selected", BindKind::Program6Selected}, {"program:6:loaded", BindKind::Program6Loaded},
            {"program:7:name", BindKind::Program7Name}, {"program:7:size", BindKind::Program7Size},
            {"program:7:selected", BindKind::Program7Selected}, {"program:7:loaded", BindKind::Program7Loaded},
        };
        for (const auto& e : kPrograms) if (strcmp(s, e.s) == 0) return e.b;
    }
    if (strcmp(s, "homing:axis")    == 0) return BindKind::HomingAxis;
    if (strcmp(s, "homing:method")  == 0) return BindKind::HomingMethod;
    if (strcmp(s, "homing:state")   == 0) return BindKind::HomingState;
    if (strcmp(s, "homing:message") == 0) return BindKind::HomingMessage;
    if (strcmp(s, "homing:fast")    == 0) return BindKind::HomingFastCps;
    if (strcmp(s, "homing:slow")    == 0) return BindKind::HomingSlowCps;
    if (strcmp(s, "probe:wizard:state")        == 0) return BindKind::ProbeWizardState;
    if (strcmp(s, "probe:wizard:cycle")        == 0) return BindKind::ProbeWizardCycle;
    if (strcmp(s, "probe:wizard:step")         == 0) return BindKind::ProbeWizardStep;
    if (strcmp(s, "probe:wizard:total")        == 0) return BindKind::ProbeWizardTotal;
    if (strcmp(s, "probe:wizard:message")      == 0) return BindKind::ProbeWizardMessage;
    if (strcmp(s, "probe:wizard:result_x")     == 0) return BindKind::ProbeWizardResultX;
    if (strcmp(s, "probe:wizard:result_y")     == 0) return BindKind::ProbeWizardResultY;
    if (strcmp(s, "probe:wizard:result_z")     == 0) return BindKind::ProbeWizardResultZ;
    if (strcmp(s, "probe:wizard:result_valid") == 0) return BindKind::ProbeWizardResultValid;
    if (strcmp(s, "cal:pec:axis")        == 0) return BindKind::CalPecAxis;
    if (strcmp(s, "cal:pec:enabled")     == 0) return BindKind::CalPecEnabled;
    if (strcmp(s, "cal:pec:count")       == 0) return BindKind::CalPecCount;
    if (strcmp(s, "cal:pec:pending_pos") == 0) return BindKind::CalPecPendingPos;
    if (strcmp(s, "cal:pec:pending_err") == 0) return BindKind::CalPecPendingErr;
    if (strcmp(s, "cal:rotary:offset")   == 0) return BindKind::CalRotaryOffset;
    {
        // PEC table rows — keep both columns parsed in the same loop so
        // any typo falls through to BindKind::None and surfaces in the
        // editor catalogue check.
        static const struct { const char* s; BindKind b; } kPec[] = {
            {"cal:pec:0:pos", BindKind::CalPec0Pos}, {"cal:pec:0:err", BindKind::CalPec0Err},
            {"cal:pec:1:pos", BindKind::CalPec1Pos}, {"cal:pec:1:err", BindKind::CalPec1Err},
            {"cal:pec:2:pos", BindKind::CalPec2Pos}, {"cal:pec:2:err", BindKind::CalPec2Err},
            {"cal:pec:3:pos", BindKind::CalPec3Pos}, {"cal:pec:3:err", BindKind::CalPec3Err},
            {"cal:pec:4:pos", BindKind::CalPec4Pos}, {"cal:pec:4:err", BindKind::CalPec4Err},
            {"cal:pec:5:pos", BindKind::CalPec5Pos}, {"cal:pec:5:err", BindKind::CalPec5Err},
            {"cal:pec:6:pos", BindKind::CalPec6Pos}, {"cal:pec:6:err", BindKind::CalPec6Err},
            {"cal:pec:7:pos", BindKind::CalPec7Pos}, {"cal:pec:7:err", BindKind::CalPec7Err},
        };
        for (const auto& e : kPec) if (strcmp(s, e.s) == 0) return e.b;
    }
    if (strcmp(s, "cal:geom:xy")        == 0) return BindKind::CalGeomXy;
    if (strcmp(s, "cal:geom:xz")        == 0) return BindKind::CalGeomXz;
    if (strcmp(s, "cal:geom:yz")        == 0) return BindKind::CalGeomYz;
    if (strcmp(s, "cal:geom:enabled")   == 0) return BindKind::CalGeomEnabled;
    if (strcmp(s, "net:ip")             == 0) return BindKind::NetIp;
    if (strcmp(s, "net:gateway")        == 0) return BindKind::NetGateway;
    if (strcmp(s, "net:mac")            == 0) return BindKind::NetMac;
    if (strcmp(s, "net:dhcp")           == 0) return BindKind::NetDhcpState;
    if (strcmp(s, "net:link")           == 0) return BindKind::NetLinkState;
    if (strcmp(s, "net:pending_ip")     == 0) return BindKind::NetPendingIp;
    if (strcmp(s, "net:pending_gateway")== 0) return BindKind::NetPendingGateway;
    if (strcmp(s, "net:pending_ping")   == 0) return BindKind::NetPendingPingTarget;
    if (strcmp(s, "net:ping_target")    == 0) return BindKind::NetLastPingTarget;
    if (strcmp(s, "net:ping_result")    == 0) return BindKind::NetLastPingResult;
    if (strcmp(s, "net:ping_rtt")       == 0) return BindKind::NetLastPingRtt;
    if (strcmp(s, "net:rx_requests")    == 0) return BindKind::NetRxRequests;
    if (strcmp(s, "net:tx_responses")   == 0) return BindKind::NetTxResponses;
    if (strcmp(s, "net:uptime")         == 0) return BindKind::NetUptime;
    if (strcmp(s, "net:nic")            == 0) return BindKind::NetNicName;
    if (strcmp(s, "axis:detail:state")    == 0) return BindKind::AxisDetailDrive;
    if (strcmp(s, "axis:detail:traj")     == 0) return BindKind::AxisDetailTrajState;
    if (strcmp(s, "axis:detail:mode")     == 0) return BindKind::AxisDetailMode;
    if (strcmp(s, "axis:detail:enabled")  == 0) return BindKind::AxisDetailEnabled;
    if (strcmp(s, "axis:detail:fault")    == 0) return BindKind::AxisDetailFault;
    if (strcmp(s, "axis:detail:homed")    == 0) return BindKind::AxisDetailHomed;
    if (strcmp(s, "axis:detail:err_code") == 0) return BindKind::AxisDetailErrorCode;
    if (strcmp(s, "axis:detail:fe")       == 0) return BindKind::AxisDetailFollowingErr;
    if (strcmp(s, "axis:detail:fe_max")   == 0) return BindKind::AxisDetailMaxFollowingErr;
    if (strcmp(s, "axis:detail:vmax")     == 0) return BindKind::AxisDetailVmax;
    if (strcmp(s, "axis:detail:accel")    == 0) return BindKind::AxisDetailAccel;
    if (strcmp(s, "axis:detail:jerk")     == 0) return BindKind::AxisDetailJerk;
    if (strcmp(s, "axis:detail:cmd")      == 0) return BindKind::AxisDetailCmd;
    if (strcmp(s, "axis:detail:act")      == 0) return BindKind::AxisDetailAct;
    if (strcmp(s, "axis:detail:sw")       == 0) return BindKind::AxisDetailStatusWord;
    if (strcmp(s, "axis:detail:cw")       == 0) return BindKind::AxisDetailControlWord;
    if (strcmp(s, "tc:current")     == 0) return BindKind::ToolChangeCurrent;
    if (strcmp(s, "tc:target")      == 0) return BindKind::ToolChangeTarget;
    if (strcmp(s, "tc:state")       == 0) return BindKind::ToolChangeState;
    if (strcmp(s, "tc:msg")         == 0) return BindKind::ToolChangeMessage;
    if (strcmp(s, "tc:current_pod") == 0) return BindKind::ToolChangeCurrentPod;
    if (strcmp(s, "tc:current_st")  == 0) return BindKind::ToolChangeCurrentStation;
    if (strcmp(s, "tc:current_lbl") == 0) return BindKind::ToolChangeCurrentLabel;
    if (strcmp(s, "tc:target_pod")  == 0) return BindKind::ToolChangeTargetPod;
    if (strcmp(s, "tc:target_st")   == 0) return BindKind::ToolChangeTargetStation;
    if (strcmp(s, "tc:target_lbl")  == 0) return BindKind::ToolChangeTargetLabel;
    if (strcmp(s, "tc:step")        == 0) return BindKind::ToolChangeStep;
    if (strcmp(s, "tc:total")       == 0) return BindKind::ToolChangeTotalSteps;
    if (strcmp(s, "lookahead:0")    == 0) return BindKind::LookaheadDepthCh0;
    if (strcmp(s, "lookahead:1")    == 0) return BindKind::LookaheadDepthCh1;
    if (strcmp(s, "lookahead:max")  == 0) return BindKind::LookaheadCapacity;
    if (strcmp(s, "klog:tail")      == 0) return BindKind::KlogTail;
    if (strcmp(s, "tcp:status")     == 0) return BindKind::TcpStatus;
    if (strcmp(s, "pallet:0:id")        == 0) return BindKind::PalletId0;
    if (strcmp(s, "pallet:1:id")        == 0) return BindKind::PalletId1;
    if (strcmp(s, "pallet:2:id")        == 0) return BindKind::PalletId2;
    if (strcmp(s, "pallet:3:id")        == 0) return BindKind::PalletId3;
    if (strcmp(s, "pallet:0:status")    == 0) return BindKind::PalletStatus0;
    if (strcmp(s, "pallet:1:status")    == 0) return BindKind::PalletStatus1;
    if (strcmp(s, "pallet:2:status")    == 0) return BindKind::PalletStatus2;
    if (strcmp(s, "pallet:3:status")    == 0) return BindKind::PalletStatus3;
    if (strcmp(s, "pallet:0:program")   == 0) return BindKind::PalletProgram0;
    if (strcmp(s, "pallet:1:program")   == 0) return BindKind::PalletProgram1;
    if (strcmp(s, "pallet:2:program")   == 0) return BindKind::PalletProgram2;
    if (strcmp(s, "pallet:3:program")   == 0) return BindKind::PalletProgram3;
    if (strcmp(s, "pallet:0:cycles")    == 0) return BindKind::PalletCycles0;
    if (strcmp(s, "pallet:1:cycles")    == 0) return BindKind::PalletCycles1;
    if (strcmp(s, "pallet:2:cycles")    == 0) return BindKind::PalletCycles2;
    if (strcmp(s, "pallet:3:cycles")    == 0) return BindKind::PalletCycles3;
    if (strcmp(s, "scheduler:state")    == 0) return BindKind::SchedulerState;
    if (strcmp(s, "scheduler:active")   == 0) return BindKind::SchedulerActiveJob;
    if (strcmp(s, "scheduler:jobcount") == 0) return BindKind::SchedulerJobCount;
    return BindKind::None;
}

int alarm_row_index(BindKind bind) {
    switch (bind) {
        case BindKind::Alarm0Id: case BindKind::Alarm0Severity: case BindKind::Alarm0Axis:
        case BindKind::Alarm0Message: case BindKind::Alarm0Time: return 0;
        case BindKind::Alarm1Id: case BindKind::Alarm1Severity: case BindKind::Alarm1Axis:
        case BindKind::Alarm1Message: case BindKind::Alarm1Time: return 1;
        case BindKind::Alarm2Id: case BindKind::Alarm2Severity: case BindKind::Alarm2Axis:
        case BindKind::Alarm2Message: case BindKind::Alarm2Time: return 2;
        case BindKind::Alarm3Id: case BindKind::Alarm3Severity: case BindKind::Alarm3Axis:
        case BindKind::Alarm3Message: case BindKind::Alarm3Time: return 3;
        default: return -1;
    }
}

const char* alarm_severity_text(kernel::ui::operator_api::AlarmsSnapshot::Severity sev) {
    using S = kernel::ui::operator_api::AlarmsSnapshot::Severity;
    switch (sev) {
        case S::Info:     return "INFO";
        case S::Warning:  return "WARN";
        case S::Error:    return "ERR";
        case S::Critical: return "CRIT";
    }
    return "?";
}

int32_t motor_torque(BindKind bind) {
    return cached_machine_snapshot().motor_torque[static_cast<int>(bind) - static_cast<int>(BindKind::TorqueX)];
}

int32_t bound_numeric_value(BindKind bind) {
    if (const int at = mcode_bind(bind); at >= 0) return kernel::ui::mcode_editor::value(at);
    if (const int at = tool_page_bind(bind); at >= 0) return kernel::ui::tool_pages::value(at);
    if (const int at = gear_bind(bind); at >= 0) return kernel::ui::gear_page::value(at);
    if (const int at = measure_bind(bind); at >= 0) return kernel::ui::measure_page::value(at);
    if (const int at = axes5_bind(bind); at >= 0) return kernel::ui::axes_page::value(at);
    if (const int at = health_bind(bind); at >= 0) return kernel::ui::spindle_page::value(at);
    switch (bind) {
        case BindKind::CycleProgress: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.cycle_progress);
        }
        case BindKind::Torque: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.torque);
        }
        case BindKind::TorqueX: case BindKind::TorqueY: case BindKind::TorqueY2: case BindKind::TorqueZ:
        case BindKind::TorqueB: case BindKind::TorqueC: case BindKind::TorqueSpindle: {
            // Whole percent either way, so that noise does not repaint it.
            const int32_t t = motor_torque(bind);
            if (t == kernel::ui::operator_api::MachineSnapshot::kNoTorque) return -1;
            return ((t < 0 ? -t : t) + 5) / 10 * 10;
        }
        case BindKind::Feed: {
            const auto snap = cached_machine_snapshot();
            return snap.feed;
        }
        case BindKind::SpindleOverride: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.spindle_override);
        }
        case BindKind::Spindle: {
            const auto snap = cached_machine_snapshot();
            return snap.spindle;
        }
        case BindKind::AxisX: {
            const auto snap = cached_machine_snapshot();
            return snap.axis_pos[0];
        }
        case BindKind::AxisY: {
            const auto snap = cached_machine_snapshot();
            return snap.axis_pos[1];
        }
        case BindKind::AxisZ: {
            const auto snap = cached_machine_snapshot();
            return snap.axis_pos[2];
        }
        case BindKind::AxisB: {
            const auto snap = cached_machine_snapshot();
            return snap.axis_pos[3];
        }
        case BindKind::AxisC: {
            const auto snap = cached_machine_snapshot();
            return snap.axis_pos[4];
        }
        case BindKind::PageIndex: return g_active_page;
        case BindKind::ProgramCount: {
            const auto& program = kernel::ui::operator_api::program_snapshot();
            return static_cast<int32_t>(program.program_count);
        }
        case BindKind::ProgramBlocks: {
            const auto& program = kernel::ui::operator_api::program_snapshot();
            return static_cast<int32_t>(program.programs[program.selected_index].blocks);
        }
        case BindKind::ProgramBytes: {
            const auto& program = kernel::ui::operator_api::program_snapshot();
            return static_cast<int32_t>(program.selected_size);
        }
        case BindKind::PreviewPoints: {
            const auto& program = kernel::ui::operator_api::program_snapshot();
            return static_cast<int32_t>(program.preview_points);
        }
        case BindKind::WorkOffsetX: {
            const auto offsets = cached_offsets_snapshot();
            return offsets.rows[0].work_offset;
        }
        case BindKind::WorkOffsetY: {
            const auto offsets = cached_offsets_snapshot();
            return offsets.rows[1].work_offset;
        }
        case BindKind::WorkOffsetZ: {
            const auto offsets = cached_offsets_snapshot();
            return offsets.rows[2].work_offset;
        }
        case BindKind::WorkOffsetA: {
            const auto offsets = cached_offsets_snapshot();
            return offsets.rows[3].work_offset;
        }
        case BindKind::ToolLength: {
            const auto offsets = cached_offsets_snapshot();
            return offsets.active_tool < offsets.tools.size()
                ? static_cast<int32_t>(offsets.tools[offsets.active_tool].length * 10000.0f) : 0;
        }
        case BindKind::ToolRadius: {
            const auto offsets = cached_offsets_snapshot();
            return offsets.active_tool < offsets.tools.size()
                ? static_cast<int32_t>(offsets.tools[offsets.active_tool].radius * 10000.0f) : 0;
        }
        case BindKind::ToolWear: {
            const auto offsets = cached_offsets_snapshot();
            return offsets.active_tool < offsets.tools.size()
                ? static_cast<int32_t>(offsets.tools[offsets.active_tool].wear * 10000.0f) : 0;
        }
        case BindKind::MacroStep: {
            const auto macro = cached_macro_snapshot();
            return static_cast<int32_t>(macro.active_step);
        }
        case BindKind::MacroCount: {
            const auto macro = cached_macro_snapshot();
            return static_cast<int32_t>(macro.count);
        }
        case BindKind::ProbeX: {
            int32_t value = 0;
            return ::machine::g_registry.get_int("probe_result_x", value) ? value : 0;
        }
        case BindKind::ProbeY: {
            int32_t value = 0;
            return ::machine::g_registry.get_int("probe_result_y", value) ? value : 0;
        }
        case BindKind::ProbeZ: {
            int32_t value = 0;
            return ::machine::g_registry.get_int("probe_result_z", value) ? value : 0;
        }
        case BindKind::ProbeDone: {
            bool value = false;
            return ::machine::g_registry.get_bool("probe_cycle_done", value) && value ? 1 : 0;
        }
        case BindKind::ProbeStylus: {
            bool value = false;
            return ::machine::g_registry.get_bool("probe_stylus_ok", value) && value ? 1 : 0;
        }
        case BindKind::ProbeCenterX: {
            float value = 0.0f;
            return ::machine::g_registry.get_float("probe_center_x_mm", value)
                ? static_cast<int32_t>(value * 10000.0f) : 0;
        }
        case BindKind::ProbeCenterY: {
            float value = 0.0f;
            return ::machine::g_registry.get_float("probe_center_y_mm", value)
                ? static_cast<int32_t>(value * 10000.0f) : 0;
        }
        case BindKind::ProbeSizeX: {
            float value = 0.0f;
            return ::machine::g_registry.get_float("probe_pocket_size_x_mm", value)
                ? static_cast<int32_t>(value * 10000.0f) : 0;
        }
        case BindKind::ProbeSizeY: {
            float value = 0.0f;
            return ::machine::g_registry.get_float("probe_pocket_size_y_mm", value)
                ? static_cast<int32_t>(value * 10000.0f) : 0;
        }
        case BindKind::ProbeShiftX: {
            float value = 0.0f;
            return ::machine::g_registry.get_float("probe_shift_x_mm", value)
                ? static_cast<int32_t>(value * 10000.0f) : 0;
        }
        case BindKind::ProbeShiftY: {
            float value = 0.0f;
            return ::machine::g_registry.get_float("probe_shift_y_mm", value)
                ? static_cast<int32_t>(value * 10000.0f) : 0;
        }
        case BindKind::ProbeShiftZ: {
            float value = 0.0f;
            return ::machine::g_registry.get_float("probe_shift_z_mm", value)
                ? static_cast<int32_t>(value * 10000.0f) : 0;
        }
        case BindKind::ProbeSphereReady: {
            bool value = false;
            return ::machine::g_registry.get_bool("probe_sphere_ready", value) && value ? 1 : 0;
        }
        case BindKind::ProbeSpherePoints: {
            int32_t value = 0;
            return ::machine::g_registry.get_int("probe_sphere_point_count", value) ? value : 0;
        }
        case BindKind::AxisXCmd: case BindKind::AxisYCmd:
        case BindKind::AxisZCmd: case BindKind::AxisBCmd: case BindKind::AxisCCmd: {
            const auto snap = cached_machine_snapshot();
            const int idx = static_cast<int>(bind) - static_cast<int>(BindKind::AxisXCmd);
            return snap.cmd_pos[idx];
        }
        case BindKind::AxisXAct: case BindKind::AxisYAct:
        case BindKind::AxisZAct: case BindKind::AxisBAct: case BindKind::AxisCAct: {
            const auto snap = cached_machine_snapshot();
            const int idx = static_cast<int>(bind) - static_cast<int>(BindKind::AxisXAct);
            return snap.axis_pos[idx];
        }
        case BindKind::AxisXDtg: case BindKind::AxisYDtg:
        case BindKind::AxisZDtg: case BindKind::AxisBDtg: case BindKind::AxisCDtg: {
            const auto snap = cached_machine_snapshot();
            const int idx = static_cast<int>(bind) - static_cast<int>(BindKind::AxisXDtg);
            return snap.dtg[idx];
        }
        case BindKind::AxisXHomed: case BindKind::AxisYHomed:
        case BindKind::AxisZHomed: case BindKind::AxisBHomed: case BindKind::AxisCHomed: {
            const auto snap = cached_machine_snapshot();
            const int idx = static_cast<int>(bind) - static_cast<int>(BindKind::AxisXHomed);
            return snap.axis_homed[idx] ? 1 : 0;
        }
        case BindKind::Wcs: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.wcs_index);
        }
        case BindKind::Units: {
            const auto snap = cached_machine_snapshot();
            return snap.inch_mode ? 1 : 0;
        }
        case BindKind::SpindleRpm: {
            const auto snap = cached_machine_snapshot();
            return snap.spindle_rpm;
        }
        case BindKind::SpindleLoad: {
            const auto snap = cached_machine_snapshot();
            return snap.spindle_load;
        }
        case BindKind::BlockCurrent: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.block_current);
        }
        case BindKind::BlockNext: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.block_next);
        }
        case BindKind::Runtime: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.runtime_ms);
        }
        case BindKind::Parts: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.parts);
        }
        case BindKind::MdiDepth: {
            const auto s = cnc::mdi::g_service.snapshot();
            return static_cast<int32_t>(s.depth);
        }
        case BindKind::SelectedAxis: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.selected_axis);
        }
        case BindKind::JogIncrement: {
            const auto snap = cached_machine_snapshot();
            return snap.jog_increment;
        }
        case BindKind::ActiveTool: {
            const auto offsets = cached_offsets_snapshot();
            return static_cast<int32_t>(offsets.active_tool);
        }
        case BindKind::ViewToolpath: {
            const auto snap = cached_machine_snapshot();
            return snap.view_toolpath ? 1 : 0;
        }
        case BindKind::ViewToolpods: {
            const auto snap = cached_machine_snapshot();
            return snap.view_toolpods ? 1 : 0;
        }
        case BindKind::AlarmActiveCount: {
            const auto snap = cached_alarms_snapshot();
            return static_cast<int32_t>(snap.active_count);
        }
        case BindKind::AlarmHistoryCount: {
            const auto snap = cached_alarms_snapshot();
            return static_cast<int32_t>(snap.history_count);
        }
        case BindKind::Alarm0Id: case BindKind::Alarm1Id:
        case BindKind::Alarm2Id: case BindKind::Alarm3Id: {
            const auto snap = cached_alarms_snapshot();
            const int row = alarm_row_index(bind);
            if (row < 0 || static_cast<size_t>(row) >= snap.active_count) return 0;
            return static_cast<int32_t>(snap.active[row].id);
        }
        case BindKind::Alarm0Time: case BindKind::Alarm1Time:
        case BindKind::Alarm2Time: case BindKind::Alarm3Time: {
            const auto snap = cached_alarms_snapshot();
            const int row = alarm_row_index(bind);
            if (row < 0 || static_cast<size_t>(row) >= snap.active_count) return 0;
            return static_cast<int32_t>(snap.active[row].timestamp_ns / 1000000000ULL);
        }
        case BindKind::WorkOffset0X: case BindKind::WorkOffset0Y:
        case BindKind::WorkOffset0Z: case BindKind::WorkOffset0A:
        case BindKind::WorkOffset1X: case BindKind::WorkOffset1Y:
        case BindKind::WorkOffset1Z: case BindKind::WorkOffset1A:
        case BindKind::WorkOffset2X: case BindKind::WorkOffset2Y:
        case BindKind::WorkOffset2Z: case BindKind::WorkOffset2A:
        case BindKind::WorkOffset3X: case BindKind::WorkOffset3Y:
        case BindKind::WorkOffset3Z: case BindKind::WorkOffset3A:
        case BindKind::WorkOffset4X: case BindKind::WorkOffset4Y:
        case BindKind::WorkOffset4Z: case BindKind::WorkOffset4A:
        case BindKind::WorkOffset5X: case BindKind::WorkOffset5Y:
        case BindKind::WorkOffset5Z: case BindKind::WorkOffset5A: {
            const auto offsets = cached_offsets_snapshot();
            const int delta = static_cast<int>(bind) - static_cast<int>(BindKind::WorkOffset0X);
            const size_t slot = static_cast<size_t>(delta / 4);
            const size_t axis = static_cast<size_t>(delta % 4);
            if (slot >= offsets.work.size()) return 0;
            return static_cast<int32_t>(offsets.work[slot].axis[axis] * 10000.0f);
        }
        case BindKind::Tool0Length: case BindKind::Tool0Radius: case BindKind::Tool0Wear:
        case BindKind::Tool1Length: case BindKind::Tool1Radius: case BindKind::Tool1Wear:
        case BindKind::Tool2Length: case BindKind::Tool2Radius: case BindKind::Tool2Wear:
        case BindKind::Tool3Length: case BindKind::Tool3Radius: case BindKind::Tool3Wear:
        case BindKind::Tool4Length: case BindKind::Tool4Radius: case BindKind::Tool4Wear:
        case BindKind::Tool5Length: case BindKind::Tool5Radius: case BindKind::Tool5Wear:
        case BindKind::Tool6Length: case BindKind::Tool6Radius: case BindKind::Tool6Wear:
        case BindKind::Tool7Length: case BindKind::Tool7Radius: case BindKind::Tool7Wear: {
            const auto offsets = cached_offsets_snapshot();
            const int delta = static_cast<int>(bind) - static_cast<int>(BindKind::Tool0Length);
            const size_t slot = static_cast<size_t>(delta / 3);
            const int field = delta % 3;
            if (slot >= offsets.tools.size()) return 0;
            const float v = field == 0 ? offsets.tools[slot].length :
                            field == 1 ? offsets.tools[slot].radius :
                                         offsets.tools[slot].wear;
            return static_cast<int32_t>(v * 10000.0f);
        }
        case BindKind::AxisXNearLimit: case BindKind::AxisYNearLimit:
        case BindKind::AxisZNearLimit: case BindKind::AxisBNearLimit: case BindKind::AxisCNearLimit: {
            const auto snap = cached_machine_snapshot();
            const int idx = static_cast<int>(bind) - static_cast<int>(BindKind::AxisXNearLimit);
            return snap.axis_near_limit[idx] ? 1 : 0;
        }
        case BindKind::OptionalStop: return kernel::ui::operator_api::optional_stop() ? 1 : 0;
        case BindKind::RestartBlocked: return cached_restart_review_snapshot().blocked[0] != '\0' ? 1 : 0;
        case BindKind::OperatorMode: {
            const auto snap = cached_machine_snapshot();
            return static_cast<int32_t>(snap.operator_mode);
        }
        case BindKind::Program0Name: case BindKind::Program0Size: case BindKind::Program0Selected: case BindKind::Program0Loaded:
        case BindKind::Program1Name: case BindKind::Program1Size: case BindKind::Program1Selected: case BindKind::Program1Loaded:
        case BindKind::Program2Name: case BindKind::Program2Size: case BindKind::Program2Selected: case BindKind::Program2Loaded:
        case BindKind::Program3Name: case BindKind::Program3Size: case BindKind::Program3Selected: case BindKind::Program3Loaded:
        case BindKind::Program4Name: case BindKind::Program4Size: case BindKind::Program4Selected: case BindKind::Program4Loaded:
        case BindKind::Program5Name: case BindKind::Program5Size: case BindKind::Program5Selected: case BindKind::Program5Loaded:
        case BindKind::Program6Name: case BindKind::Program6Size: case BindKind::Program6Selected: case BindKind::Program6Loaded:
        case BindKind::Program7Name: case BindKind::Program7Size: case BindKind::Program7Selected: case BindKind::Program7Loaded: {
            const auto& ps = kernel::ui::operator_api::program_snapshot();
            const int delta = static_cast<int>(bind) - static_cast<int>(BindKind::Program0Name);
            const size_t slot = static_cast<size_t>(delta / 4);
            const int field = delta % 4;
            if (slot >= ps.programs.size() || slot >= ps.program_count) return 0;
            switch (field) {
                case 0: return 0;  // name surfaced via format_bind_value
                case 1: return static_cast<int32_t>(ps.programs[slot].bytes);
                case 2: return ps.programs[slot].selected ? 1 : 0;
                case 3: return ps.programs[slot].loaded ? 1 : 0;
            }
            return 0;
        }
        case BindKind::HomingAxis: {
            const auto h = cached_homing_snapshot();
            return h.selected_axis;
        }
        case BindKind::HomingMethod: {
            const auto h = cached_homing_snapshot();
            return h.method_id;
        }
        case BindKind::HomingState: {
            const auto h = cached_homing_snapshot();
            return static_cast<int32_t>(h.state);
        }
        case BindKind::HomingFastCps: {
            const auto h = cached_homing_snapshot();
            return h.fast_cps;
        }
        case BindKind::HomingSlowCps: {
            const auto h = cached_homing_snapshot();
            return h.slow_cps;
        }
        case BindKind::ProbeWizardState: {
            const auto w = cached_probe_wizard_snapshot();
            return static_cast<int32_t>(w.state);
        }
        case BindKind::ProbeWizardCycle: {
            const auto w = cached_probe_wizard_snapshot();
            return static_cast<int32_t>(w.cycle);
        }
        case BindKind::ProbeWizardStep: {
            const auto w = cached_probe_wizard_snapshot();
            return w.step;
        }
        case BindKind::ProbeWizardTotal: {
            const auto w = cached_probe_wizard_snapshot();
            return w.total_steps;
        }
        case BindKind::ProbeWizardResultX: {
            const auto w = cached_probe_wizard_snapshot();
            return w.result_x;
        }
        case BindKind::ProbeWizardResultY: {
            const auto w = cached_probe_wizard_snapshot();
            return w.result_y;
        }
        case BindKind::ProbeWizardResultZ: {
            const auto w = cached_probe_wizard_snapshot();
            return w.result_z;
        }
        case BindKind::ProbeWizardResultValid: {
            const auto w = cached_probe_wizard_snapshot();
            return w.result_valid ? 1 : 0;
        }
        case BindKind::CalPecAxis: {
            return cached_calibration_snapshot().pec_axis;
        }
        case BindKind::CalPecEnabled: {
            return cached_calibration_snapshot().pec_enabled ? 1 : 0;
        }
        case BindKind::CalPecCount: {
            return static_cast<int32_t>(
                cached_calibration_snapshot().pec_point_count);
        }
        case BindKind::CalPecPendingPos:
            return kernel::ui::operator_api::cal_pec_pending_pos();
        case BindKind::CalPecPendingErr:
            return kernel::ui::operator_api::cal_pec_pending_err();
        case BindKind::CalRotaryOffset:
            return cached_calibration_snapshot().rotary_offset_a;
        case BindKind::CalPec0Pos: case BindKind::CalPec1Pos:
        case BindKind::CalPec2Pos: case BindKind::CalPec3Pos:
        case BindKind::CalPec4Pos: case BindKind::CalPec5Pos:
        case BindKind::CalPec6Pos: case BindKind::CalPec7Pos: {
            const auto snap = cached_calibration_snapshot();
            const size_t row = static_cast<size_t>(
                static_cast<int>(bind) - static_cast<int>(BindKind::CalPec0Pos)) / 2;
            return row < snap.kMaxPecRows ? snap.pec_pos[row] : 0;
        }
        case BindKind::CalPec0Err: case BindKind::CalPec1Err:
        case BindKind::CalPec2Err: case BindKind::CalPec3Err:
        case BindKind::CalPec4Err: case BindKind::CalPec5Err:
        case BindKind::CalPec6Err: case BindKind::CalPec7Err: {
            const auto snap = cached_calibration_snapshot();
            const size_t row = static_cast<size_t>(
                static_cast<int>(bind) - static_cast<int>(BindKind::CalPec0Err)) / 2;
            return row < snap.kMaxPecRows ? snap.pec_err[row] : 0;
        }
        case BindKind::CalGeomXy:
            return cached_calibration_snapshot().geom_xy_urad;
        case BindKind::CalGeomXz:
            return cached_calibration_snapshot().geom_xz_urad;
        case BindKind::CalGeomYz:
            return cached_calibration_snapshot().geom_yz_urad;
        case BindKind::CalGeomEnabled:
            return cached_calibration_snapshot().geom_enabled ? 1 : 0;
        case BindKind::NetIp:
            return static_cast<int32_t>(cached_network_snapshot().local_ip);
        case BindKind::NetGateway:
            return static_cast<int32_t>(cached_network_snapshot().gateway);
        case BindKind::NetPendingIp:
            return static_cast<int32_t>(cached_network_snapshot().pending_ip);
        case BindKind::NetPendingGateway:
            return static_cast<int32_t>(cached_network_snapshot().pending_gateway);
        case BindKind::NetPendingPingTarget:
            return static_cast<int32_t>(cached_network_snapshot().pending_ping_target);
        case BindKind::NetLastPingTarget:
            return static_cast<int32_t>(cached_network_snapshot().last_ping_target);
        case BindKind::NetLastPingRtt:
            return static_cast<int32_t>(cached_network_snapshot().last_ping_rtt_ms);
        case BindKind::NetDhcpState:
            return static_cast<int32_t>(cached_network_snapshot().dhcp_state);
        case BindKind::NetLinkState:
            return static_cast<int32_t>(cached_network_snapshot().link_state);
        case BindKind::NetLastPingResult:
            return static_cast<int32_t>(cached_network_snapshot().last_ping_result);
        case BindKind::NetUptime:
            return static_cast<int32_t>(cached_network_snapshot().uptime_s);
        case BindKind::NetRxRequests:
            return static_cast<int32_t>(cached_network_snapshot().rx_requests);
        case BindKind::NetTxResponses:
            return static_cast<int32_t>(cached_network_snapshot().tx_responses);
        // Per-axis status sub-page — selected_axis is the implicit input.
        case BindKind::AxisDetailDrive:
            return cached_axis_status_snapshot().drive_state;
        case BindKind::AxisDetailTrajState:
            return cached_axis_status_snapshot().traj_state;
        case BindKind::AxisDetailMode:
            return cached_axis_status_snapshot().mode;
        case BindKind::AxisDetailEnabled:
            return cached_axis_status_snapshot().enabled ? 1 : 0;
        case BindKind::AxisDetailFault:
            return cached_axis_status_snapshot().fault_latched ? 1 : 0;
        case BindKind::AxisDetailHomed:
            return cached_axis_status_snapshot().homed ? 1 : 0;
        case BindKind::AxisDetailErrorCode:
            return cached_axis_status_snapshot().last_error_code;
        case BindKind::AxisDetailFollowingErr:
            return cached_axis_status_snapshot().following_error;
        case BindKind::AxisDetailMaxFollowingErr:
            return cached_axis_status_snapshot().max_following_error;
        case BindKind::AxisDetailVmax:
            return cached_axis_status_snapshot().vmax_cps;
        case BindKind::AxisDetailAccel:
            return cached_axis_status_snapshot().accel_cps2;
        case BindKind::AxisDetailJerk:
            return cached_axis_status_snapshot().jerk_cps3;
        case BindKind::AxisDetailCmd:
            return cached_axis_status_snapshot().cmd_pos;
        case BindKind::AxisDetailAct:
            return cached_axis_status_snapshot().actual_pos;
        case BindKind::AxisDetailStatusWord:
            return cached_axis_status_snapshot().status_word;
        case BindKind::AxisDetailControlWord:
            return cached_axis_status_snapshot().control_word;
        // Tool change wizard.
        case BindKind::ToolChangeCurrent:
            return static_cast<int32_t>(cached_tool_change_snapshot().current_tool);
        case BindKind::ToolChangeTarget:
            return static_cast<int32_t>(cached_tool_change_snapshot().target_tool);
        case BindKind::ToolChangeState:
            return static_cast<int32_t>(cached_tool_change_snapshot().state);
        case BindKind::ToolChangeCurrentStation:
            return static_cast<int32_t>(cached_tool_change_snapshot().current_station);
        case BindKind::ToolChangeTargetStation:
            return static_cast<int32_t>(cached_tool_change_snapshot().target_station);
        case BindKind::ToolChangeStep:
            return static_cast<int32_t>(cached_tool_change_snapshot().step);
        case BindKind::ToolChangeTotalSteps:
            return static_cast<int32_t>(cached_tool_change_snapshot().total_steps);
        case BindKind::LookaheadDepthCh0:
        case BindKind::LookaheadDepthCh1: {
            const size_t ci = (bind == BindKind::LookaheadDepthCh0) ? 0u : 1u;
            return static_cast<int32_t>(motion::g_motion.path_waiting(ci));
        }
        case BindKind::LookaheadCapacity:
            return static_cast<int32_t>(motion::PathQueue::DEPTH - 1);
        case BindKind::PalletCycles0:
        case BindKind::PalletCycles1:
        case BindKind::PalletCycles2:
        case BindKind::PalletCycles3: {
            const size_t row = static_cast<size_t>(static_cast<int>(bind) -
                                                   static_cast<int>(BindKind::PalletCycles0));
            const auto* pl = ::machine::pallet::g_service.pallet(row);
            return pl ? static_cast<int32_t>(pl->cycles_completed) : 0;
        }
        case BindKind::SchedulerJobCount:
            return static_cast<int32_t>(cnc::jobs::g_runtime.job_count());
        // C14: per-channel override readouts. Returns the permille
        // multiplier currently active on the channel (1000 = 100 %).
        // Out-of-range channel indices return 0.
        case BindKind::Channel0FeedPermille:
        case BindKind::Channel1FeedPermille: {
            const size_t ch = (bind == BindKind::Channel0FeedPermille) ? 0u : 1u;
            if (ch >= ::motion::g_motion.channel_count()) return 0;
            return static_cast<int32_t>(::motion::g_motion.channel(ch).overrides.feed_permille);
        }
        case BindKind::Channel0SpindlePermille:
        case BindKind::Channel1SpindlePermille: {
            const size_t ch = (bind == BindKind::Channel0SpindlePermille) ? 0u : 1u;
            if (ch >= ::motion::g_motion.channel_count()) return 0;
            return static_cast<int32_t>(::motion::g_motion.channel(ch).overrides.spindle_permille);
        }
        default: return 0;
    }
}

void format_bind_value(BindKind bind, char* buf, size_t buf_size, const char* prefix) {
    if (!buf || buf_size == 0) return;
    if (const int at = mcode_bind(bind); at >= 0) { kernel::ui::mcode_editor::text(at, buf, buf_size); return; }
    if (const int at = tool_page_bind(bind); at >= 0) { kernel::ui::tool_pages::text(at, buf, buf_size); return; }
    if (const int at = gear_bind(bind); at >= 0) { kernel::ui::gear_page::text(at, buf, buf_size); return; }
    if (const int at = measure_bind(bind); at >= 0) { kernel::ui::measure_page::text(at, buf, buf_size); return; }
    if (const int at = axes5_bind(bind); at >= 0) { kernel::ui::axes_page::text(at, buf, buf_size); return; }
    if (const int at = health_bind(bind); at >= 0) { kernel::ui::spindle_page::text(at, buf, buf_size); return; }
    const auto offsets = cached_offsets_snapshot();
    switch (bind) {
        case BindKind::ProgramName:
            copy_field(buf, buf_size, kernel::ui::operator_api::selected_program_name(),
                       strlen(kernel::ui::operator_api::selected_program_name()));
            return;
        case BindKind::WorkName:
            copy_field(buf, buf_size, offsets.workset_name, strlen(offsets.workset_name));
            return;
        case BindKind::ToolName:
            copy_field(buf, buf_size, offsets.tool_name, strlen(offsets.tool_name));
            return;
        case BindKind::MacroName: {
            const auto macro = cached_macro_snapshot();
            copy_field(buf, buf_size, macro.selected_name, strlen(macro.selected_name));
            return;
        }
        case BindKind::MacroActive: {
            const auto macro = cached_macro_snapshot();
            copy_field(buf, buf_size, macro.active_name, strlen(macro.active_name));
            return;
        }
        case BindKind::MacroStatus: {
            const auto macro = cached_macro_snapshot();
            copy_field(buf, buf_size, macro.status, strlen(macro.status));
            return;
        }
        case BindKind::MacroMessage: {
            const auto macro = cached_macro_snapshot();
            copy_field(buf, buf_size, macro.message, strlen(macro.message));
            return;
        }
        case BindKind::ProbeDone: {
            const char* text = bound_numeric_value(bind) != 0 ? "DONE" : "IDLE";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ProbeStylus: {
            const char* text = bound_numeric_value(bind) != 0 ? "QUALIFIED" : "UNQUALIFIED";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ProbeSphereReady: {
            const char* text = bound_numeric_value(bind) != 0 ? "READY" : "IDLE";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::WorkOffsetX:
        case BindKind::WorkOffsetY:
        case BindKind::WorkOffsetZ:
        case BindKind::WorkOffsetA:
        case BindKind::ToolLength:
        case BindKind::ToolRadius:
        case BindKind::ToolWear:
        case BindKind::ProbeCenterX:
        case BindKind::ProbeCenterY:
        case BindKind::ProbeSizeX:
        case BindKind::ProbeSizeY:
        case BindKind::ProbeShiftX:
        case BindKind::ProbeShiftY:
        case BindKind::ProbeShiftZ:
        case BindKind::WorkOffset0X: case BindKind::WorkOffset0Y:
        case BindKind::WorkOffset0Z: case BindKind::WorkOffset0A:
        case BindKind::WorkOffset1X: case BindKind::WorkOffset1Y:
        case BindKind::WorkOffset1Z: case BindKind::WorkOffset1A:
        case BindKind::WorkOffset2X: case BindKind::WorkOffset2Y:
        case BindKind::WorkOffset2Z: case BindKind::WorkOffset2A:
        case BindKind::WorkOffset3X: case BindKind::WorkOffset3Y:
        case BindKind::WorkOffset3Z: case BindKind::WorkOffset3A:
        case BindKind::WorkOffset4X: case BindKind::WorkOffset4Y:
        case BindKind::WorkOffset4Z: case BindKind::WorkOffset4A:
        case BindKind::WorkOffset5X: case BindKind::WorkOffset5Y:
        case BindKind::WorkOffset5Z: case BindKind::WorkOffset5A:
        case BindKind::Tool0Length: case BindKind::Tool0Radius: case BindKind::Tool0Wear:
        case BindKind::Tool1Length: case BindKind::Tool1Radius: case BindKind::Tool1Wear:
        case BindKind::Tool2Length: case BindKind::Tool2Radius: case BindKind::Tool2Wear:
        case BindKind::Tool3Length: case BindKind::Tool3Radius: case BindKind::Tool3Wear:
        case BindKind::Tool4Length: case BindKind::Tool4Radius: case BindKind::Tool4Wear:
        case BindKind::Tool5Length: case BindKind::Tool5Radius: case BindKind::Tool5Wear:
        case BindKind::Tool6Length: case BindKind::Tool6Radius: case BindKind::Tool6Wear:
        case BindKind::Tool7Length: case BindKind::Tool7Radius: case BindKind::Tool7Wear: {
            const double value = static_cast<double>(bound_numeric_value(bind)) / 10000.0;
            kernel::util::k_snprintf(buf, buf_size, "%s%.4f", prefix ? prefix : "", value);
            return;
        }
        case BindKind::OperatorMode: {
            const int32_t v = bound_numeric_value(bind);
            const char* text = v == 0 ? "AUTO" : v == 1 ? "MDI" : v == 2 ? "JOG" : v == 3 ? "SETUP" : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::AxisX: case BindKind::AxisY: case BindKind::AxisZ:
        case BindKind::AxisB: case BindKind::AxisC:
        case BindKind::AxisXCmd: case BindKind::AxisYCmd: case BindKind::AxisZCmd:
        case BindKind::AxisBCmd: case BindKind::AxisCCmd:
        case BindKind::AxisXAct: case BindKind::AxisYAct: case BindKind::AxisZAct:
        case BindKind::AxisBAct: case BindKind::AxisCAct:
        case BindKind::AxisXDtg: case BindKind::AxisYDtg: case BindKind::AxisZDtg:
        case BindKind::AxisBDtg: case BindKind::AxisCDtg: {
            size_t ax_idx = 0;
            if (bind >= BindKind::AxisX && bind <= BindKind::AxisC)
                ax_idx = static_cast<size_t>(static_cast<int>(bind) - static_cast<int>(BindKind::AxisX));
            else if (bind >= BindKind::AxisXCmd && bind <= BindKind::AxisCCmd)
                ax_idx = static_cast<size_t>(static_cast<int>(bind) - static_cast<int>(BindKind::AxisXCmd));
            else if (bind >= BindKind::AxisXAct && bind <= BindKind::AxisCAct)
                ax_idx = static_cast<size_t>(static_cast<int>(bind) - static_cast<int>(BindKind::AxisXAct));
            else
                ax_idx = static_cast<size_t>(static_cast<int>(bind) - static_cast<int>(BindKind::AxisXDtg));
            const float cpu = kernel::ui::operator_api::axis_counts_per_unit(ax_idx);
            const double value = static_cast<double>(bound_numeric_value(bind)) / static_cast<double>(cpu);
            kernel::util::k_snprintf(buf, buf_size, "%s%+9.4f", prefix ? prefix : "", value);
            return;
        }
        case BindKind::AxisXHomed: case BindKind::AxisYHomed:
        case BindKind::AxisZHomed: case BindKind::AxisBHomed: case BindKind::AxisCHomed: {
            const char* text = bound_numeric_value(bind) ? "HOMED" : "---";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Wcs: {
            const char* names[6] = {"G54", "G55", "G56", "G57", "G58", "G59"};
            const int32_t idx = bound_numeric_value(bind);
            const char* name = (idx >= 0 && idx < 6) ? names[idx] : "G54";
            copy_field(buf, buf_size, name, strlen(name));
            return;
        }
        case BindKind::Units: {
            const char* text = bound_numeric_value(bind) ? "inch" : "mm";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Runtime: {
            const uint32_t total_s = static_cast<uint32_t>(bound_numeric_value(bind)) / 1000u;
            kernel::util::k_snprintf(buf, buf_size, "%s%02u:%02u:%02u", prefix ? prefix : "",
                                     (total_s / 3600u) % 100u, (total_s / 60u) % 60u, total_s % 60u);
            return;
        }
        case BindKind::MdiInput: {
            const auto s = cnc::mdi::g_service.snapshot();
            copy_field(buf, buf_size, s.input, strlen(s.input));
            return;
        }
        case BindKind::MdiLast: {
            const auto s = cnc::mdi::g_service.snapshot();
            copy_field(buf, buf_size, s.last, strlen(s.last));
            return;
        }
        case BindKind::MdiStatus: {
            const auto s = cnc::mdi::g_service.snapshot();
            const char* text = "IDLE";
            switch (s.status) {
                case cnc::mdi::Status::Idle: text = "IDLE"; break;
                case cnc::mdi::Status::Queued: text = "QUEUED"; break;
                case cnc::mdi::Status::Running: text = "RUN"; break;
                case cnc::mdi::Status::Error: text = "ERROR"; break;
            }
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::MdiMessage: {
            const auto s = cnc::mdi::g_service.snapshot();
            copy_field(buf, buf_size, s.message, strlen(s.message));
            return;
        }
        case BindKind::SelectedAxis: {
            static const char* kNames[5] = {"X", "Y", "Z", MINIOS_TILT_AXIS, "C"};
            const int32_t v = bound_numeric_value(bind);
            const char* name = (v >= 0 && v < 5) ? kNames[v] : "?";
            copy_field(buf, buf_size, name, strlen(name));
            return;
        }
        case BindKind::JogIncrement: {
            const float mm = static_cast<float>(bound_numeric_value(bind)) / 1000.0f;
            kernel::util::k_snprintf(buf, buf_size, "%s%.4f mm", prefix ? prefix : "",
                                     static_cast<double>(mm));
            return;
        }
        case BindKind::EcState: {
            const auto snap = cached_ethercat_snapshot();
            const char* text =
                !snap.available                              ? "OFFLINE" :
                snap.master_state == 1                       ? "INIT"    :
                snap.master_state == 2                       ? "PRE-OP"  :
                snap.master_state == 4                       ? "SAFE-OP" :
                snap.master_state == 8                       ? "OP"      :
                snap.master_state == 0x10                    ? "FAULT"   : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::EcFault: {
            const auto snap = cached_ethercat_snapshot();
            const char* text = snap.deadline_fault ? "LATCHED" : "ok";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::EcDcFault: {
            const auto snap = cached_ethercat_snapshot();
            const char* text = snap.dc_sync_faulted ? "DC FAULT" : "ok";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Torque:
            kernel::util::k_snprintf(buf, buf_size, "%ld%%", static_cast<long>((bound_numeric_value(bind) + 5) / 10));
            return;
        case BindKind::TorqueX: case BindKind::TorqueY: case BindKind::TorqueY2: case BindKind::TorqueZ:
        case BindKind::TorqueB: case BindKind::TorqueC: case BindKind::TorqueSpindle: {
            const int32_t t = motor_torque(bind);
            if (t == kernel::ui::operator_api::MachineSnapshot::kNoTorque) { copy_field(buf, buf_size, "---", 3); return; }
            const int32_t whole = ((t < 0 ? -t : t) + 5) / 10;
            kernel::util::k_snprintf(buf, buf_size, "%s%ld%%", t < 0 && whole ? "-" : "", static_cast<long>(whole));
            return;
        }
        case BindKind::RestartPending: {
            const auto r = cached_restart_review_snapshot();
            const char* text = !r.pending ? "ok" : r.reading ? "READING" : !r.ok ? "NO LINE" : r.blocked[0] ? "BLOCKED" : "STAGED";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::RestartLine: {
            const auto r = cached_restart_review_snapshot();
            kernel::util::k_snprintf(buf, buf_size, "%s%lu", prefix ? prefix : "",
                                     static_cast<unsigned long>(r.target_line));
            return;
        }
        case BindKind::RestartTool: {
            const auto r = cached_restart_review_snapshot();
            if (r.tool_empty) { copy_field(buf, buf_size, "EMPTY", 5); return; }
            kernel::util::k_snprintf(buf, buf_size, "%sT%lu%s", prefix ? prefix : "",
                                     static_cast<unsigned long>(r.active_tool + 1),
                                     r.tool_length_active ? " (H)" : "");
            return;
        }
        case BindKind::RestartWcs: {
            const auto r = cached_restart_review_snapshot();
            const char* names[] = {"G54", "G55", "G56", "G57", "G58", "G59"};
            const char* text = r.active_work < 6 ? names[r.active_work] : "G54";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::RestartFeed: {
            const auto r = cached_restart_review_snapshot();
            if (static_cast<float>(r.feed) == r.feed_rate) kernel::util::k_snprintf(buf, buf_size, "%sF%lu", prefix ? prefix : "", static_cast<unsigned long>(r.feed));
            else kernel::util::k_snprintf(buf, buf_size, "%sF%.3f", prefix ? prefix : "", static_cast<double>(r.feed_rate));
            return;
        }
        case BindKind::RestartSpindle: {
            const auto r = cached_restart_review_snapshot();
            if (r.spindle == 0) copy_field(buf, buf_size, "OFF", 3);
            else kernel::util::k_snprintf(buf, buf_size, "%s S%ld", r.spindle < 0 ? "M4" : "M3", static_cast<long>(r.spindle < 0 ? -r.spindle : r.spindle));
            return;
        }
        case BindKind::RestartTable: {
            const auto r = cached_restart_review_snapshot();
            char lock[24] = "";
            if (r.lock_mdeg >= 0) kernel::util::k_snprintf(lock, sizeof(lock), "%sLOCKED AT %.1f", r.table ? "  " : "", static_cast<double>(r.lock_mdeg) / 1000.0);
            if (r.table && r.css) kernel::util::k_snprintf(buf, buf_size, "%s G96 S%.0f%s", r.table_rpm < 0 ? "M4 P2" : "M3 P2", static_cast<double>(r.css_speed), lock);
            else if (r.table) kernel::util::k_snprintf(buf, buf_size, "%s S%ld%s", r.table_rpm < 0 ? "M4 P2" : "M3 P2", static_cast<long>(r.table_rpm < 0 ? -r.table_rpm : r.table_rpm), lock);
            else kernel::util::k_snprintf(buf, buf_size, "%s", lock[0] ? lock : "---");
            return;
        }
        case BindKind::RestartPlace: {
            const auto r = cached_restart_review_snapshot();
            kernel::util::k_snprintf(buf, buf_size, "%s", r.place[0] ? r.place : "the axes stay where they are");
            return;
        }
        case BindKind::RestartNote: {
            const auto r = cached_restart_review_snapshot();
            if (r.reading) kernel::util::k_snprintf(buf, buf_size, "Reading the program up to the line.");
            else if (!r.ok) kernel::util::k_snprintf(buf, buf_size, "Not possible any more: CANCEL and choose the line again.");
            else if (r.blocked[0]) kernel::util::k_snprintf(buf, buf_size, "CANCEL, then %s.", r.blocked);
            else if (r.macros[0]) kernel::util::k_snprintf(buf, buf_size, "%s ran before this line and is not run again.", r.macros);
            else kernel::util::k_snprintf(buf, buf_size, "CYCLE START then raises Z, sets all this, and comes down slowly.");
            return;
        }
        case BindKind::StoppedLine: {
            const size_t line = kernel::ui::operator_api::stopped_line();
            if (line == 0) copy_field(buf, buf_size, "---", 3);
            else kernel::util::k_snprintf(buf, buf_size, "%s%lu", prefix ? prefix : "", static_cast<unsigned long>(line));
            return;
        }
        case BindKind::OptionalStop:
            copy_field(buf, buf_size, kernel::ui::operator_api::optional_stop() ? "M1 STOP: ON" : "M1 STOP: OFF", 12);
            return;
        case BindKind::RestartCoolant: {
            const auto r = cached_restart_review_snapshot();
            const char* text = r.coolant_flood ? (r.coolant_mist ? "FLOOD+MIST" : "FLOOD")
                              : (r.coolant_mist ? "MIST" : "OFF");
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Channel0BarrierMs:
        case BindKind::Channel1BarrierMs: {
            const auto& prog = kernel::ui::operator_api::program_snapshot();
            const auto ec = cached_ethercat_snapshot();
            const size_t ch = (bind == BindKind::Channel0BarrierMs) ? 0u : 1u;
            const uint32_t cycles = (ch < prog.channels.size())
                ? prog.channels[ch].barrier_cycles_remaining : 0u;
            const uint32_t period_us = ec.period_us ? ec.period_us : 250u;
            const uint64_t ms = (static_cast<uint64_t>(cycles) * period_us) / 1000u;
            if (cycles == 0) {
                copy_field(buf, buf_size, "-", 1);
                return;
            }
            kernel::util::k_snprintf(buf, buf_size, "%s%llu ms",
                                     prefix ? prefix : "",
                                     static_cast<unsigned long long>(ms));
            return;
        }
        case BindKind::Alarm0Severity: case BindKind::Alarm1Severity:
        case BindKind::Alarm2Severity: case BindKind::Alarm3Severity: {
            const auto snap = cached_alarms_snapshot();
            const int row = alarm_row_index(bind);
            const char* text = "---";
            if (row >= 0 && static_cast<size_t>(row) < snap.active_count) {
                text = alarm_severity_text(snap.active[row].severity);
            }
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Alarm0Axis: case BindKind::Alarm1Axis:
        case BindKind::Alarm2Axis: case BindKind::Alarm3Axis: {
            const auto snap = cached_alarms_snapshot();
            const int row = alarm_row_index(bind);
            const char* text = "-";
            if (row >= 0 && static_cast<size_t>(row) < snap.active_count && snap.active[row].axis) {
                text = snap.active[row].axis;
            }
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Alarm0Message: case BindKind::Alarm1Message:
        case BindKind::Alarm2Message: case BindKind::Alarm3Message: {
            const auto snap = cached_alarms_snapshot();
            const int row = alarm_row_index(bind);
            const char* text = "";
            if (row >= 0 && static_cast<size_t>(row) < snap.active_count && snap.active[row].message) {
                text = snap.active[row].message;
            }
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Alarm0Id: case BindKind::Alarm1Id:
        case BindKind::Alarm2Id: case BindKind::Alarm3Id: {
            const auto snap = cached_alarms_snapshot();
            const int row = alarm_row_index(bind);
            if (row < 0 || static_cast<size_t>(row) >= snap.active_count) {
                copy_field(buf, buf_size, "-", 1);
                return;
            }
            kernel::util::k_snprintf(buf, buf_size, "%s%lu", prefix ? prefix : "",
                                     static_cast<unsigned long>(snap.active[row].id));
            return;
        }
        case BindKind::Alarm0Time: case BindKind::Alarm1Time:
        case BindKind::Alarm2Time: case BindKind::Alarm3Time: {
            const auto snap = cached_alarms_snapshot();
            const int row = alarm_row_index(bind);
            if (row < 0 || static_cast<size_t>(row) >= snap.active_count) {
                copy_field(buf, buf_size, "-", 1);
                return;
            }
            // Best-effort: render as "Xs" using seconds since epoch from
            // the snapshot. No wall clock available for true relative.
            const uint32_t s = static_cast<uint32_t>(snap.active[row].timestamp_ns / 1000000000ULL);
            kernel::util::k_snprintf(buf, buf_size, "%s%us", prefix ? prefix : "", s);
            return;
        }
        case BindKind::EcSlaves:
        case BindKind::EcMiss:
        case BindKind::EcTrips:
        case BindKind::EcCycleP99:
        case BindKind::EcCycleMax:
        case BindKind::EcPeriod:
        case BindKind::EcCycles:
        case BindKind::EcTxFrames:
        case BindKind::EcRxFrames:
        case BindKind::EcDcDriftMaxNs:
        case BindKind::EcDcDriftLastNs:
        case BindKind::EcDcSamples:
        case BindKind::EcDcTrips: {
            const auto snap = cached_ethercat_snapshot();
            unsigned long long v = 0;
            switch (bind) {
                case BindKind::EcSlaves:    v = (unsigned long long)snap.slave_count;    break;
                case BindKind::EcMiss:      v = snap.deadline_miss;                       break;
                case BindKind::EcTrips:     v = snap.deadline_trips;                      break;
                case BindKind::EcCycleP99:  v = snap.cycle_p99_us;                        break;
                case BindKind::EcCycleMax:  v = snap.cycle_max_us;                        break;
                case BindKind::EcPeriod:    v = snap.period_us;                           break;
                case BindKind::EcCycles:    v = snap.cycles;                              break;
                case BindKind::EcTxFrames:  v = snap.tx_frames;                           break;
                case BindKind::EcRxFrames:  v = snap.rx_frames;                           break;
                case BindKind::EcDcDriftMaxNs: v = snap.dc_drift_max_ns;                  break;
                case BindKind::EcDcDriftLastNs: {
                    const int64_t s = snap.last_dc_drift_ns;
                    v = (unsigned long long)(s < 0 ? -s : s);
                    break;
                }
                case BindKind::EcDcSamples: v = snap.dc_sync_samples;                     break;
                case BindKind::EcDcTrips:   v = snap.dc_sync_trips;                       break;
                default: break;
            }
            kernel::util::k_snprintf(buf, buf_size, "%s%llu", prefix ? prefix : "", v);
            return;
        }
        case BindKind::Program0Name: case BindKind::Program1Name:
        case BindKind::Program2Name: case BindKind::Program3Name:
        case BindKind::Program4Name: case BindKind::Program5Name:
        case BindKind::Program6Name: case BindKind::Program7Name: {
            const auto& ps = kernel::ui::operator_api::program_snapshot();
            const size_t slot = static_cast<size_t>(
                (static_cast<int>(bind) - static_cast<int>(BindKind::Program0Name)) / 4);
            const char* text = (slot < ps.programs.size() && slot < ps.program_count &&
                                ps.programs[slot].name) ? ps.programs[slot].name : "---";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::Program0Size: case BindKind::Program1Size:
        case BindKind::Program2Size: case BindKind::Program3Size:
        case BindKind::Program4Size: case BindKind::Program5Size:
        case BindKind::Program6Size: case BindKind::Program7Size: {
            const int32_t bytes = bound_numeric_value(bind);
            if (bytes <= 0) {
                copy_field(buf, buf_size, "---", 3);
                return;
            }
            if (bytes < 1024) {
                kernel::util::k_snprintf(buf, buf_size, "%s%ld B", prefix ? prefix : "",
                                         static_cast<long>(bytes));
            } else {
                const float kb = static_cast<float>(bytes) / 1024.0f;
                kernel::util::k_snprintf(buf, buf_size, "%s%.1f kB", prefix ? prefix : "",
                                         static_cast<double>(kb));
            }
            return;
        }
        case BindKind::Program0Selected: case BindKind::Program1Selected:
        case BindKind::Program2Selected: case BindKind::Program3Selected:
        case BindKind::Program4Selected: case BindKind::Program5Selected:
        case BindKind::Program6Selected: case BindKind::Program7Selected:
        case BindKind::Program0Loaded: case BindKind::Program1Loaded:
        case BindKind::Program2Loaded: case BindKind::Program3Loaded:
        case BindKind::Program4Loaded: case BindKind::Program5Loaded:
        case BindKind::Program6Loaded: case BindKind::Program7Loaded: {
            const char* text = bound_numeric_value(bind) ? "*" : "";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::HomingMessage: {
            const auto h = cached_homing_snapshot();
            copy_field(buf, buf_size, h.status_message ? h.status_message : "",
                       h.status_message ? strlen(h.status_message) : 0);
            return;
        }
        case BindKind::HomingAxis: {
            static const char* kNames[5] = {"X", "Y", "Z", MINIOS_TILT_AXIS, "C"};
            const int32_t v = bound_numeric_value(bind);
            const char* name = (v >= 0 && v < 5) ? kNames[v] : "?";
            copy_field(buf, buf_size, name, strlen(name));
            return;
        }
        case BindKind::HomingState: {
            const int32_t v = bound_numeric_value(bind);
            const char* names[6] = {"IDLE", "READY", "SEARCH", "APPROACH", "DONE", "FAULT"};
            const char* text = (v >= 0 && v < 6) ? names[v] : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::HomingMethod: {
            const auto h = cached_homing_snapshot();
            copy_field(buf, buf_size, h.method_name ? h.method_name : "(none)",
                       h.method_name ? strlen(h.method_name) : 6);
            return;
        }
        case BindKind::HomingFastCps:
        case BindKind::HomingSlowCps: {
            kernel::util::k_snprintf(buf, buf_size, "%s%ld cps", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
        }
        case BindKind::ProbeWizardState: {
            const int32_t v = bound_numeric_value(bind);
            const char* names[6] = {"IDLE", "SELECT", "CONFIRM", "RUNNING", "INSPECT", "FAULT"};
            const char* text = (v >= 0 && v < 6) ? names[v] : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ProbeWizardCycle: {
            const auto w = cached_probe_wizard_snapshot();
            copy_field(buf, buf_size, w.cycle_name ? w.cycle_name : "(none)",
                       w.cycle_name ? strlen(w.cycle_name) : 6);
            return;
        }
        case BindKind::ProbeWizardMessage: {
            const auto w = cached_probe_wizard_snapshot();
            copy_field(buf, buf_size, w.status_message ? w.status_message : "",
                       w.status_message ? strlen(w.status_message) : 0);
            return;
        }
        case BindKind::ProbeWizardResultValid: {
            const int32_t v = bound_numeric_value(bind);
            const char* text = v ? "VALID" : "---";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ProbeWizardStep:
        case BindKind::ProbeWizardTotal:
        case BindKind::ProbeWizardResultX:
        case BindKind::ProbeWizardResultY:
        case BindKind::ProbeWizardResultZ:
            kernel::util::k_snprintf(buf, buf_size, "%s%ld", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
        case BindKind::CalPecAxis: {
            static const char* kNames[5] = {"X", "Y", "Z", MINIOS_TILT_AXIS, "C"};
            const int32_t v = bound_numeric_value(bind);
            const char* name = (v >= 0 && v < 5) ? kNames[v] : "?";
            copy_field(buf, buf_size, name, strlen(name));
            return;
        }
        case BindKind::CalPecEnabled:
        case BindKind::CalGeomEnabled: {
            const char* text = bound_numeric_value(bind) ? "ON" : "OFF";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::CalGeomXy: case BindKind::CalGeomXz: case BindKind::CalGeomYz: {
            kernel::util::k_snprintf(buf, buf_size, "%s%+ld urad", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
        }
        case BindKind::CalRotaryOffset: {
            kernel::util::k_snprintf(buf, buf_size, "%s%+ld cnt", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
        }
        case BindKind::CalPec0Pos: case BindKind::CalPec1Pos:
        case BindKind::CalPec2Pos: case BindKind::CalPec3Pos:
        case BindKind::CalPec4Pos: case BindKind::CalPec5Pos:
        case BindKind::CalPec6Pos: case BindKind::CalPec7Pos:
        case BindKind::CalPec0Err: case BindKind::CalPec1Err:
        case BindKind::CalPec2Err: case BindKind::CalPec3Err:
        case BindKind::CalPec4Err: case BindKind::CalPec5Err:
        case BindKind::CalPec6Err: case BindKind::CalPec7Err:
        case BindKind::CalPecPendingPos:
        case BindKind::CalPecPendingErr:
        case BindKind::CalPecCount: {
            // Hide rows that haven't been populated by surfacing "---" so
            // the table doesn't render eight zero rows on a clear axis.
            const auto snap = cached_calibration_snapshot();
            const bool is_row =
                bind >= BindKind::CalPec0Pos && bind <= BindKind::CalPec7Err;
            if (is_row) {
                const size_t row = (bind >= BindKind::CalPec0Err)
                    ? static_cast<size_t>(static_cast<int>(bind) - static_cast<int>(BindKind::CalPec0Err)) / 2
                    : static_cast<size_t>(static_cast<int>(bind) - static_cast<int>(BindKind::CalPec0Pos)) / 2;
                if (row >= snap.pec_point_count) {
                    copy_field(buf, buf_size, "---", 3);
                    return;
                }
            }
            kernel::util::k_snprintf(buf, buf_size, "%s%ld", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
        }
        // Network setup page formatters. IPs are stored host-order in the
        // snapshot; format big-endian-style for the operator (a.b.c.d). The
        // hmi service stores IPs in host order so byte 0 = MSB.
        case BindKind::NetIp:
        case BindKind::NetGateway:
        case BindKind::NetPendingIp:
        case BindKind::NetPendingGateway:
        case BindKind::NetPendingPingTarget:
        case BindKind::NetLastPingTarget: {
            const uint32_t v = static_cast<uint32_t>(bound_numeric_value(bind));
            if (v == 0) { copy_field(buf, buf_size, "---", 3); return; }
            kernel::util::k_snprintf(buf, buf_size, "%s%u.%u.%u.%u", prefix ? prefix : "",
                                     (v >> 24) & 0xFFu, (v >> 16) & 0xFFu,
                                     (v >> 8) & 0xFFu, v & 0xFFu);
            return;
        }
        case BindKind::NetMac: {
            const auto snap = cached_network_snapshot();
            kernel::util::k_snprintf(buf, buf_size, "%s%02X:%02X:%02X:%02X:%02X:%02X",
                                     prefix ? prefix : "",
                                     snap.mac[0], snap.mac[1], snap.mac[2],
                                     snap.mac[3], snap.mac[4], snap.mac[5]);
            return;
        }
        case BindKind::NetDhcpState: {
            using DS = kernel::ui::operator_api::NetworkSnapshot::DhcpState;
            const auto snap = cached_network_snapshot();
            const char* text = "?";
            switch (snap.dhcp_state) {
                case DS::Idle: text = "IDLE"; break;
                case DS::Discovering: text = "DISCOVERING"; break;
                case DS::Bound: text = "BOUND"; break;
                case DS::Timeout: text = "TIMEOUT"; break;
                case DS::Static: text = "STATIC"; break;
            }
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::NetLinkState: {
            using LS = kernel::ui::operator_api::NetworkSnapshot::LinkState;
            const auto snap = cached_network_snapshot();
            const char* text = snap.link_state == LS::Up ? "UP" :
                               snap.link_state == LS::Probing ? "PROBING" : "DOWN";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::NetLastPingResult: {
            using PR = kernel::ui::operator_api::NetworkSnapshot::PingResultKind;
            const auto snap = cached_network_snapshot();
            const char* text = "---";
            switch (snap.last_ping_result) {
                case PR::None: text = "---"; break;
                case PR::Ok: text = "OK"; break;
                case PR::Busy: text = "BUSY"; break;
                case PR::BadAddress: text = "BAD ADDR"; break;
                case PR::Timeout: text = "TIMEOUT"; break;
                case PR::SendFailed: text = "SEND FAIL"; break;
            }
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::NetLastPingRtt: {
            const int32_t v = bound_numeric_value(bind);
            if (v <= 0) { copy_field(buf, buf_size, "---", 3); return; }
            kernel::util::k_snprintf(buf, buf_size, "%s%ld ms", prefix ? prefix : "", static_cast<long>(v));
            return;
        }
        case BindKind::NetUptime: {
            const uint32_t s = static_cast<uint32_t>(bound_numeric_value(bind));
            kernel::util::k_snprintf(buf, buf_size, "%s%02u:%02u:%02u", prefix ? prefix : "",
                                     (s / 3600u) % 100u, (s / 60u) % 60u, s % 60u);
            return;
        }
        case BindKind::NetNicName: {
            const auto snap = cached_network_snapshot();
            copy_field(buf, buf_size, snap.nic_name, strlen(snap.nic_name));
            return;
        }
        case BindKind::NetRxRequests:
        case BindKind::NetTxResponses: {
            kernel::util::k_snprintf(buf, buf_size, "%s%lld", prefix ? prefix : "",
                                     static_cast<long long>(static_cast<uint32_t>(bound_numeric_value(bind))));
            return;
        }
        // Per-axis status sub-page formatters.
        case BindKind::AxisDetailDrive: {
            // Names follow motion::DriveState ordering (NotReady..Fault).
            static const char* kNames[] = {"NOT READY", "DISABLED", "READY", "ON",
                                           "ENABLED", "QSTOP", "FAULT REACT", "FAULT"};
            const int32_t v = bound_numeric_value(bind);
            const char* text = (v >= 0 && v < 8) ? kNames[v] : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::AxisDetailTrajState: {
            // motion::TrajState ordering: Idle, MoveReady, Accel, ConstantVel, Decel, Holding.
            static const char* kNames[] = {"IDLE", "READY", "ACCEL", "CRUISE", "DECEL", "HOLDING"};
            const int32_t v = bound_numeric_value(bind);
            const char* text = (v >= 0 && v < 6) ? kNames[v] : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::AxisDetailMode: {
            // motion::Mode ordering: None, CSP, CSV, CST, PP, PV, TQ, Homing.
            static const char* kNames[] = {"---", "CSP", "CSV", "CST", "PP", "PV", "TQ", "HM"};
            const int32_t v = bound_numeric_value(bind);
            const char* text = (v >= 0 && v < 8) ? kNames[v] : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::AxisDetailEnabled: {
            const char* text = bound_numeric_value(bind) ? "ENABLED" : "DISABLED";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::AxisDetailFault: {
            const char* text = bound_numeric_value(bind) ? "LATCHED" : "ok";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::AxisDetailHomed: {
            const char* text = bound_numeric_value(bind) ? "HOMED" : "---";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::AxisDetailErrorCode:
        case BindKind::AxisDetailStatusWord:
        case BindKind::AxisDetailControlWord: {
            kernel::util::k_snprintf(buf, buf_size, "%s0x%04X", prefix ? prefix : "",
                                     static_cast<unsigned>(bound_numeric_value(bind)) & 0xFFFFu);
            return;
        }
        case BindKind::AxisDetailFollowingErr:
        case BindKind::AxisDetailMaxFollowingErr:
        case BindKind::AxisDetailCmd:
        case BindKind::AxisDetailAct: {
            const float cpu = kernel::ui::operator_api::axis_counts_per_unit(
                cached_axis_status_snapshot().selected_axis);
            const double value = static_cast<double>(bound_numeric_value(bind)) / static_cast<double>(cpu);
            kernel::util::k_snprintf(buf, buf_size, "%s%+9.4f", prefix ? prefix : "", value);
            return;
        }
        case BindKind::AxisDetailVmax:
        case BindKind::AxisDetailAccel:
        case BindKind::AxisDetailJerk: {
            kernel::util::k_snprintf(buf, buf_size, "%s%ld", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
        }
        // Tool change wizard formatters. The state labels are deliberately
        // *not* "RELEASING / PICKING / VERIFYING" — the wizard does not
        // drive a physical changer (see operator_api.hpp:ToolChangeSnapshot
        // and machine::toolpods::Service). It's a confirmation flow over a
        // manual swap: operator triggers, swaps tool by hand, accepts.
        // Naming the states after physical motions misleads operators into
        // thinking the spindle moved when it did not.
        case BindKind::ToolChangeState: {
            using TS = kernel::ui::operator_api::ToolChangeSnapshot::State;
            const int32_t v = bound_numeric_value(bind);
            const char* names[] = {"IDLE", "REQUESTED", "AWAIT SWAP", "AWAIT SWAP",
                                   "AWAIT SWAP", "DONE", "FAULTED"};
            const char* text = (v >= 0 && v <= static_cast<int32_t>(TS::Faulted)) ? names[v] : "?";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ToolChangeMessage: {
            const auto snap = cached_tool_change_snapshot();
            copy_field(buf, buf_size, snap.status_message, strlen(snap.status_message));
            return;
        }
        case BindKind::ToolChangeCurrent:
        case BindKind::ToolChangeTarget: {
            const int32_t v = bound_numeric_value(bind);
            if (v <= 0) { copy_field(buf, buf_size, "---", 3); return; }
            kernel::util::k_snprintf(buf, buf_size, "%sT%ld", prefix ? prefix : "",
                                     static_cast<long>(v));
            return;
        }
        case BindKind::ToolChangeCurrentPod: {
            const auto snap = cached_tool_change_snapshot();
            const char* text = snap.current_pod[0] ? snap.current_pod : "---";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ToolChangeCurrentLabel: {
            const auto snap = cached_tool_change_snapshot();
            const char* text = snap.current_label[0] ? snap.current_label : "";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ToolChangeTargetPod: {
            const auto snap = cached_tool_change_snapshot();
            const char* text = snap.target_pod[0] ? snap.target_pod : "---";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ToolChangeTargetLabel: {
            const auto snap = cached_tool_change_snapshot();
            const char* text = snap.target_label[0] ? snap.target_label : "";
            copy_field(buf, buf_size, text, strlen(text));
            return;
        }
        case BindKind::ToolChangeCurrentStation:
        case BindKind::ToolChangeTargetStation:
        case BindKind::ToolChangeStep:
        case BindKind::ToolChangeTotalSteps: {
            kernel::util::k_snprintf(buf, buf_size, "%s%ld", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
        }
        case BindKind::KlogTail: {
            // Pull the most recent N bytes from the klog ring directly into
            // the widget buffer. The fault dialog widget is sized at ~640
            // chars / ~8 lines on a 1080x1920 canvas — plenty of room to
            // surface the trip cause without dropping to CLI.
            const size_t cap = (buf_size > 1) ? buf_size - 1 : 0;
            const size_t n   = kernel::klog::tail(buf, cap);
            buf[n < buf_size ? n : buf_size - 1] = '\0';
            return;
        }
        case BindKind::PalletId0:
        case BindKind::PalletId1:
        case BindKind::PalletId2:
        case BindKind::PalletId3: {
            const size_t row = static_cast<size_t>(static_cast<int>(bind) -
                                                   static_cast<int>(BindKind::PalletId0));
            const auto* pl = ::machine::pallet::g_service.pallet(row);
            const char* id = pl ? pl->id : "-";
            kernel::util::k_snprintf(buf, buf_size, "%s%s", prefix ? prefix : "", id);
            return;
        }
        case BindKind::PalletStatus0:
        case BindKind::PalletStatus1:
        case BindKind::PalletStatus2:
        case BindKind::PalletStatus3: {
            const size_t row = static_cast<size_t>(static_cast<int>(bind) -
                                                   static_cast<int>(BindKind::PalletStatus0));
            const auto* pl = ::machine::pallet::g_service.pallet(row);
            const char* st = pl ? ::machine::pallet::Service::status_name(pl->status) : "-";
            kernel::util::k_snprintf(buf, buf_size, "%s%s", prefix ? prefix : "", st);
            return;
        }
        case BindKind::PalletProgram0:
        case BindKind::PalletProgram1:
        case BindKind::PalletProgram2:
        case BindKind::PalletProgram3: {
            const size_t row = static_cast<size_t>(static_cast<int>(bind) -
                                                   static_cast<int>(BindKind::PalletProgram0));
            const auto* pl = ::machine::pallet::g_service.pallet(row);
            const char* prog = (pl && pl->assigned_program[0]) ? pl->assigned_program : "-";
            kernel::util::k_snprintf(buf, buf_size, "%s%s", prefix ? prefix : "", prog);
            return;
        }
        case BindKind::SchedulerState: {
            const auto s = cnc::jobs::g_runtime.state();
            const char* name = "?";
            switch (s) {
                case cnc::jobs::SchedulerState::Idle:    name = "idle";    break;
                case cnc::jobs::SchedulerState::Running: name = "running"; break;
                case cnc::jobs::SchedulerState::Holding: name = "holding"; break;
                case cnc::jobs::SchedulerState::Stopped: name = "stopped"; break;
            }
            kernel::util::k_snprintf(buf, buf_size, "%s%s", prefix ? prefix : "", name);
            return;
        }
        case BindKind::SchedulerActiveJob: {
            const size_t idx = cnc::jobs::g_runtime.active_job();
            const auto* j = (idx == SIZE_MAX) ? nullptr : cnc::jobs::g_runtime.job(idx);
            const char* id = j ? j->id : "(none)";
            kernel::util::k_snprintf(buf, buf_size, "%s%s", prefix ? prefix : "", id);
            return;
        }
        case BindKind::TcpStatus: {
            // "TCP off" / "TCP head CB ch0" — the simplest one-line state
            // summary. Operator who needs more detail goes to CLI `tcp`.
            using cnc::interp::Runtime;
            const bool ch0 = cnc::interp::g_runtime.tcp_active(0);
            const bool ch1 = cnc::interp::g_runtime.tcp_active(1);
            if (!ch0 && !ch1) {
                kernel::util::k_snprintf(buf, buf_size, "%sTCP off", prefix ? prefix : "");
                return;
            }
            const char* mode  = (cnc::interp::g_runtime.tcp_mode()  == Runtime::TcpMode::Head) ? "head" : "tail";
            const char* order = (cnc::interp::g_runtime.tcp_order() == Runtime::TcpOrder::CB)  ? "CB"   : "BC";
            const char* who   = (ch0 && ch1) ? "both" : (ch0 ? "ch0" : "ch1");
            kernel::util::k_snprintf(buf, buf_size, "%sTCP %s %s %s",
                                     prefix ? prefix : "", mode, order, who);
            return;
        }
        default:
            kernel::util::k_snprintf(buf, buf_size, "%s%ld", prefix ? prefix : "",
                                     static_cast<long>(bound_numeric_value(bind)));
            return;
    }
}

const char* mode_text(kernel::ui::operator_api::Mode mode) {
    switch (mode) {
        case kernel::ui::operator_api::Mode::Running: return "MODE RUNNING";
        case kernel::ui::operator_api::Mode::Hold: return "MODE HOLD";
        case kernel::ui::operator_api::Mode::Homing: return "MODE HOMING";
        case kernel::ui::operator_api::Mode::Alarm: return "MODE ALARM";
        case kernel::ui::operator_api::Mode::Paused: return "MODE PAUSED";
        case kernel::ui::operator_api::Mode::Ready:
        default: return "MODE READY";
    }
}

const char* active_page_title() {
    if (g_active_page < 0 || static_cast<uint32_t>(g_active_page) >= g_page_count) return "";
    return g_pages[g_active_page].title[0] ? g_pages[g_active_page].title : g_pages[g_active_page].id;
}

int find_widget_index_by_id(const char* id) {
    if (!id || *id == '\0') return -1;
    for (uint32_t i = 0; i < g_widget_count; ++i) {
        if (strcmp(g_widgets[i].spec.id, id) == 0) return static_cast<int>(i);
    }
    return -1;
}

int find_page_index_by_id(const char* id) {
    if (!id || *id == '\0') return -1;
    for (uint32_t i = 0; i < g_page_count; ++i) {
        if (strcmp(g_pages[i].id, id) == 0) return static_cast<int>(i);
    }
    return -1;
}

bool page_has_duplicate_id(const char* id) {
    return id && *id && find_page_index_by_id(id) >= 0;
}

bool widget_has_duplicate_id(const char* id) {
    return id && *id && find_widget_index_by_id(id) >= 0;
}

bool page_accepts_widget(const WidgetSpec& spec) {
    return spec.type != WidgetType::Unknown;
}

bool add_widget_to_state(const WidgetSpec& spec, int page, uint32_t line_no) {
    if (!page_accepts_widget(spec)) {
        set_error(line_no, "widget record has unknown type");
        return false;
    }
    if (g_widget_count >= MAX_WIDGETS) {
        set_error(line_no, "widget limit exceeded");
        return false;
    }
    if (spec.id[0] != '\0' && widget_has_duplicate_id(spec.id)) {
        set_error(line_no, "duplicate widget id");
        return false;
    }
    g_widgets[g_widget_count].spec = spec;
    g_widgets[g_widget_count].page = page;
    g_widgets[g_widget_count].parent = -1;
    g_widgets[g_widget_count].child_align = Align::Left;
    if (page >= 0) ++g_pages[page].widget_count;
    ++g_widget_count;
    return true;
}

bool add_child_link(const char* parent_id, const char* widget_id, Align align, uint32_t line_no) {
    if (!parent_id || !*parent_id || !widget_id || !*widget_id) {
        set_error(line_no, "child record requires parent and widget");
        return false;
    }
    if (g_child_link_count >= MAX_CHILD_LINKS) {
        set_error(line_no, "child link limit exceeded");
        return false;
    }
    copy_field(g_child_links[g_child_link_count].parent_id, sizeof(g_child_links[g_child_link_count].parent_id),
               parent_id, strlen(parent_id));
    copy_field(g_child_links[g_child_link_count].widget_id, sizeof(g_child_links[g_child_link_count].widget_id),
               widget_id, strlen(widget_id));
    g_child_links[g_child_link_count].align = align;
    ++g_child_link_count;
    return true;
}

void format_prefixed_id(char* dst, size_t dst_size, const char* prefix, const char* suffix) {
    if (!dst || dst_size == 0) return;
    dst[0] = '\0';
    const char* safe_prefix = prefix ? prefix : "";
    const char* safe_suffix = suffix ? suffix : "";
    kernel::util::k_snprintf(dst, dst_size, "%s__%s", safe_prefix, safe_suffix);
}

bool is_widget_in_page_range(uint32_t idx, int page_idx) {
    if (page_idx < 0 || static_cast<uint32_t>(page_idx) >= g_page_count) return false;
    const uint32_t start = g_pages[page_idx].first_widget;
    const uint32_t end = start + g_pages[page_idx].widget_count;
    return idx >= start && idx < end;
}

bool remap_action_for_include(const char* source_page_id, const char* current_page_id, const ActionSpec& source, uint32_t line_no) {
    if (g_action_count >= MAX_ACTIONS) {
        set_error(line_no, "action limit exceeded");
        return false;
    }
    ActionSpec& action = g_actions[g_action_count];
    format_prefixed_id(action.widget_id, sizeof(action.widget_id), current_page_id, source.widget_id);
    copy_field(action.target, sizeof(action.target), source.target, strlen(source.target));
    if (strncmp(action.target, "goto:", 5) == 0 && strcmp(action.target + 5, source_page_id) == 0) {
        kernel::util::k_snprintf(action.target, sizeof(action.target), "goto:%s", current_page_id);
    }
    action.event = source.event;
    ++g_action_count;
    return true;
}

// Forward decl for the 5-arg form below; the legacy wrapper just calls it
// with no template args.
bool include_page_into_current(const char* source_id, int current_page,
                               uint32_t line_no,
                               const KeyValueField* args, uint32_t arg_count);

bool include_page_into_current(const char* source_id, int current_page, uint32_t line_no) {
    return include_page_into_current(source_id, current_page, line_no, nullptr, 0);
}

// B7: template arg substitution. Scans `buf` for `${name}` placeholders
// and replaces each with the corresponding value from `args`. Unmatched
// placeholders are kept as literals so a typo is visible at render time
// instead of silently expanding to empty. Substitution is in-place via a
// stack scratch buffer — buffers up to MAX_FIELD_LEN are handled.
void substitute_template_args(char* buf, size_t buf_size,
                              const KeyValueField* args, uint32_t arg_count) {
    if (!buf || buf_size == 0 || arg_count == 0) return;
    // Fast path — no placeholders. Freestanding libc has no strstr, so
    // walk the buffer manually.
    bool has_placeholder = false;
    for (size_t i = 0; buf[i]; ++i) {
        if (buf[i] == '$' && buf[i + 1] == '{') { has_placeholder = true; break; }
    }
    if (!has_placeholder) return;
    char tmp[MAX_FIELD_LEN];
    size_t out = 0;
    const size_t in_len = strlen(buf);
    for (size_t i = 0; i < in_len && out + 1 < sizeof(tmp);) {
        if (buf[i] == '$' && i + 1 < in_len && buf[i + 1] == '{') {
            size_t end = i + 2;
            while (end < in_len && buf[end] != '}') ++end;
            if (end < in_len && buf[end] == '}') {
                const size_t name_len = end - (i + 2);
                if (name_len > 0 && name_len < 32) {
                    char name[32];
                    memcpy(name, &buf[i + 2], name_len);
                    name[name_len] = '\0';
                    const char* val = nullptr;
                    for (uint32_t k = 0; k < arg_count; ++k) {
                        if (strcmp(args[k].key, name) == 0) {
                            val = args[k].value;
                            break;
                        }
                    }
                    if (val) {
                        const size_t vlen = strlen(val);
                        const size_t copy = (out + vlen + 1 < sizeof(tmp)) ? vlen : sizeof(tmp) - out - 1;
                        memcpy(&tmp[out], val, copy);
                        out += copy;
                        i = end + 1;
                        continue;
                    }
                }
            }
        }
        tmp[out++] = buf[i++];
    }
    tmp[out] = '\0';
    const size_t copy = (out < buf_size) ? out : buf_size - 1;
    memcpy(buf, tmp, copy);
    buf[copy] = '\0';
}

bool include_page_into_current(const char* source_id, int current_page, uint32_t line_no,
                               const KeyValueField* args, uint32_t arg_count) {
    if (!source_id || !*source_id) {
        set_error(line_no, "include record requires page");
        return false;
    }
    if (current_page < 0) {
        set_error(line_no, "include record requires an active page");
        return false;
    }
    const int source_page = find_page_index_by_id(source_id);
    if (source_page < 0) {
        set_error(line_no, "include references unknown page");
        return false;
    }
    g_pages[source_page].is_template = true;
    const char* current_page_id = g_pages[current_page].id;
    const uint32_t start = g_pages[source_page].first_widget;
    const uint32_t end = start + g_pages[source_page].widget_count;
    for (uint32_t i = start; i < end; ++i) {
        WidgetSpec cloned = g_widgets[i].spec;
        // B7: apply ${arg} substitution to every text-bearing field
        // BEFORE id-prefix remapping so an arg can drive the suffix half
        // of a widget id (e.g. include page=wcs_row arg=G54 with id=$arg
        // → current-page-prefix + "G54").
        if (arg_count > 0) {
            substitute_template_args(cloned.text,      sizeof(cloned.text),      args, arg_count);
            substitute_template_args(cloned.id,        sizeof(cloned.id),        args, arg_count);
            substitute_template_args(cloned.action,    sizeof(cloned.action),    args, arg_count);
            substitute_template_args(cloned.bind,      sizeof(cloned.bind),      args, arg_count);
            substitute_template_args(cloned.parent_id, sizeof(cloned.parent_id), args, arg_count);
            substitute_template_args(cloned.active_if, sizeof(cloned.active_if), args, arg_count);
        }
        if (cloned.id[0] != '\0') {
            char remapped[MAX_FIELD_LEN] = {};
            format_prefixed_id(remapped, sizeof(remapped), current_page_id, cloned.id);
            copy_field(cloned.id, sizeof(cloned.id), remapped, strlen(remapped));
        }
        if (cloned.parent_id[0] != '\0') {
            char remapped_parent[MAX_FIELD_LEN] = {};
            format_prefixed_id(remapped_parent, sizeof(remapped_parent), current_page_id, cloned.parent_id);
            copy_field(cloned.parent_id, sizeof(cloned.parent_id), remapped_parent, strlen(remapped_parent));
        }
        if (!add_widget_to_state(cloned, current_page, line_no)) return false;
    }
    const uint32_t action_count_before_include = g_action_count;
    for (uint32_t i = 0; i < action_count_before_include; ++i) {
        const int widget_idx = find_widget_index_by_id(g_actions[i].widget_id);
        if (widget_idx >= 0 && is_widget_in_page_range(static_cast<uint32_t>(widget_idx), source_page)) {
            if (!remap_action_for_include(source_id, current_page_id, g_actions[i], line_no)) return false;
        }
    }
    const uint32_t child_count_before_include = g_child_link_count;
    for (uint32_t i = 0; i < child_count_before_include; ++i) {
        const int widget_idx = find_widget_index_by_id(g_child_links[i].widget_id);
        if (widget_idx >= 0 && is_widget_in_page_range(static_cast<uint32_t>(widget_idx), source_page)) {
            char parent_id[MAX_FIELD_LEN] = {};
            char widget_id[MAX_FIELD_LEN] = {};
            format_prefixed_id(parent_id, sizeof(parent_id), current_page_id, g_child_links[i].parent_id);
            format_prefixed_id(widget_id, sizeof(widget_id), current_page_id, g_child_links[i].widget_id);
            if (!add_child_link(parent_id, widget_id, g_child_links[i].align, line_no)) return false;
        }
    }
    return true;
}

bool resolve_relationships(uint32_t line_no) {
    for (uint32_t i = 0; i < g_widget_count; ++i) {
        g_widgets[i].parent = -1;
        g_widgets[i].child_align = Align::Left;
        if (g_widgets[i].spec.parent_id[0] != '\0') {
            const int parent = find_widget_index_by_id(g_widgets[i].spec.parent_id);
            if (parent < 0) {
                set_error(line_no, "widget parent references unknown id");
                return false;
            }
            g_widgets[i].parent = parent;
        } else if (g_widgets[i].page >= 0 && g_pages[g_widgets[i].page].root != nullptr) {
            g_widgets[i].parent = find_widget_index_by_id(g_pages[g_widgets[i].page].id);
        }
    }
    for (uint32_t i = 0; i < g_child_link_count; ++i) {
        const int child_idx = find_widget_index_by_id(g_child_links[i].widget_id);
        const int parent_idx = find_widget_index_by_id(g_child_links[i].parent_id);
        if (child_idx < 0 || parent_idx < 0) {
            set_error(line_no, "child record references unknown widget");
            return false;
        }
        g_widgets[child_idx].parent = parent_idx;
        g_widgets[child_idx].child_align = g_child_links[i].align;
    }
    return true;
}

bool validate_actions(uint32_t line_no) {
    for (uint32_t i = 0; i < g_action_count; ++i) {
        if (find_widget_index_by_id(g_actions[i].widget_id) < 0) {
            set_error(line_no, "action references unknown widget");
            return false;
        }
        if (strncmp(g_actions[i].target, "goto:", 5) == 0 &&
            find_page_index_by_id(g_actions[i].target + 5) < 0) {
            set_error(line_no, "action target references unknown page");
            return false;
        }
    }
    return true;
}

// Caller holds g_state_lock (load_tsv does, for its whole rebuild).
void set_active_page_locked(int idx) {
    if (idx < 0 || static_cast<uint32_t>(idx) >= g_page_count) return;
    // Dialogs are toggled through show_dialog/hide_dialog only — never via
    // page navigation. Rejecting here prevents an accidental
    // `goto:<dialog_id>` from teleporting the operator into a modal with
    // no way out.
    if (g_pages[idx].is_dialog) return;
    cancel_held_jog();
    g_active_page = idx;
    for (uint32_t i = 0; i < g_page_count; ++i) {
        if (!g_pages[i].root) continue;
        if (g_pages[i].is_dialog) {
            // Dialogs keep their own visibility (managed by show_dialog).
            continue;
        }
        if (static_cast<int>(i) == g_active_page) g_pages[i].root->show();
        else g_pages[i].root->hide();
    }
    // Focus left behind on the page we just hid is dropped (its own
    // visible() flag stays true, so the old check never fired and Enter
    // could activate a control on a hidden page).
    if (g_focus_index >= 0 && !focus_reachable(static_cast<uint32_t>(g_focus_index))) {
        g_focus_index = -1;
    }
    if (g_root_widget) g_root_widget->mark_subtree_dirty();
}

void set_active_page(int idx) {
    StateGuard guard;
    set_active_page_locked(idx);
}

// A4: dialog Z-layer state. Only one dialog is active at a time; calling
// show_dialog with one already up replaces it. g_active_dialog == -1 when
// no dialog is showing. The state lives inside the anonymous namespace
// for TU-locality; the corresponding API entry points
// (show_dialog/hide_dialog/active_dialog_*) are defined at ui_builder
// namespace scope just below this anon block so the header declarations
// resolve unambiguously.
static int g_active_dialog = -1;

// C11: global text-scale boost. Added to each widget's spec_.text_scale
// at render time. Default 0 = unchanged. Operators with bifocals toggle
// via the `ui_scale` CLI verb. Overflow risk acknowledged: at boost=1
// every scale=1 label renders as scale=2 (16x32 glyphs) and may clip
// the widget's declared bounds. Readability over pixel-perfect layout.
// Plain uint32_t — read by the UI render thread, written by the cli thread.
// RV64 naturally-aligned 4-byte load/store is single-copy atomic.
static uint32_t g_text_scale_boost = 0;

uint32_t effective_text_scale(uint32_t spec_scale) {
    const uint32_t base = spec_scale > 0 ? spec_scale : 1u;
    return base + g_text_scale_boost;
}

// Focus rings are drawn inside the widget rect, so repainting the old and
// new holder is enough (this used to dirty every focusable on every tap).
void move_focus_to(int next) {
    if (next == g_focus_index) return;
    if (g_focus_index >= 0 && static_cast<uint32_t>(g_focus_index) < g_focusable_count &&
        g_focusables[g_focus_index]) {
        g_focusables[g_focus_index]->mark_dirty();
    }
    g_focus_index = next;
    if (next >= 0 && static_cast<uint32_t>(next) < g_focusable_count && g_focusables[next]) {
        g_focusables[next]->mark_dirty();
    }
}

void set_focus_widget(Widget* widget) {
    if (!widget) return;
    for (uint32_t i = 0; i < g_focusable_count; ++i) {
        if (g_focusables[i] == widget) {
            move_focus_to(static_cast<int>(i));
            return;
        }
    }
}

// On screen right now: its own flag, and on the active page — or, while a
// dialog is open, only the dialog's widgets.
bool focus_reachable(uint32_t i) {
    if (i >= g_focusable_count || !g_focusables[i] || !g_focusables[i]->visible()) return false;
    const int page = g_focus_pages[i];
    if (g_active_dialog >= 0) return page == g_active_dialog;
    return page < 0 || page == g_active_page;
}

bool is_focused(const Widget* widget) {
    return g_focus_index >= 0 &&
           static_cast<uint32_t>(g_focus_index) < g_focusable_count &&
           g_focusables[g_focus_index] == widget;
}

// target = jog:hold:<axis>:<sign> or jog:hold:sel:<sign>
void begin_held_jog(const Widget* owner, const char* target, uint32_t key) {
    namespace op = kernel::ui::operator_api;
    end_held_jog();
    const char* p = target + 9;
    if (strncmp(p, "sel:", 4) == 0) {
        g_held_jog.axis = op::machine_snapshot().selected_axis % 5u;
        p += 4;
    } else {
        const int raw = simple_atoi(p);
        g_held_jog.axis = raw >= 0 ? static_cast<uint32_t>(raw) % 5u : 0u;
        while (*p && *p != ':') ++p;
        if (*p == ':') ++p;
    }
    g_held_jog.sign  = simple_atoi(p);
    g_held_jog.owner = owner;
    g_held_jog.key   = key;
    g_held_jog.epoch = motion::g_motion.stop_epoch();
    g_held_jog.cancel.store(false, std::memory_order_relaxed);
    const auto result = op::start_continuous_jog(g_held_jog.axis, g_held_jog.sign, kJogHoldUs);
    g_held_jog.started = result == op::JogStart::Started;
    // Busy: the axis is still slowing from the last jog; service_held_jog()
    // retries while the button stays down.
    if (result != op::JogStart::Refused) g_held_jog.active.store(true, std::memory_order_release);
}

// Every UI tick and before every event.
void service_held_jog() {
    namespace op = kernel::ui::operator_api;
    if (!g_held_jog.active.load(std::memory_order_acquire)) return;
    if (g_held_jog.cancel.load(std::memory_order_acquire) ||
        g_held_jog.epoch != motion::g_motion.stop_epoch() ||
        (g_held_jog.key != 0 && !is_focused(g_held_jog.owner))) {
        end_held_jog();
        return;
    }
    if (g_held_jog.started) {
        // Ended by something else (deadman, move command): needs a new press.
        if (!op::keep_continuous_jog(g_held_jog.axis, kJogHoldUs)) {
            g_held_jog.active.store(false, std::memory_order_release);
        }
        return;
    }
    const auto result = op::start_continuous_jog(g_held_jog.axis, g_held_jog.sign, kJogHoldUs);
    g_held_jog.started = result == op::JogStart::Started;
    if (result == op::JogStart::Refused) g_held_jog.active.store(false, std::memory_order_release);
}

void track_held_jog(const UIEvent& event) {
    using kernel::ui::EventType;
    service_held_jog();
    if (!g_held_jog.active.load(std::memory_order_acquire)) return;
    const bool touch = g_held_jog.key == 0;
    if (event.type == EventType::TouchDown ||
        (touch && event.type == EventType::TouchUp) ||
        (touch && event.type == EventType::TouchMove &&
         !g_held_jog.owner->contains(event.touch.x, event.touch.y)) ||
        (!touch && event.type == EventType::KeyUp && event.key.keycode == g_held_jog.key)) {
        end_held_jog();
    }
}

bool is_jog_hold_target(const char* target) {
    return target && strncmp(target, "jog:hold:", 9) == 0;
}

// Targets that stop something act the moment they are pressed, whatever the
// button's hold= says: a stop must not wait for a release or a hold time.
// demo:hold is handled apart, as only engaging the hold is a stop.
bool is_stop_target(const char* target) {
    return target && (strcmp(target, "demo:estop") == 0 ||
                      strcmp(target, "ec:estop") == 0 ||
                      strcmp(target, "spindle:stop") == 0 ||
                      strcmp(target, "homing:abort") == 0 ||
                      strncmp(target, "jog:stop:", 9) == 0);
}

void advance_focus(int step) {
    if (g_focusable_count == 0) return;
    const int n = static_cast<int>(g_focusable_count);
    // From "no focus", Tab lands on the first reachable control and Up on
    // the last.
    int next = (g_focus_index < 0 || g_focus_index >= n) ? (step > 0 ? -1 : 0) : g_focus_index;
    for (int i = 0; i < n; ++i) {
        next = ((next + step) % n + n) % n;
        if (focus_reachable(static_cast<uint32_t>(next))) {
            move_focus_to(next);
            return;
        }
    }
    move_focus_to(-1);   // nothing focusable on this page
}

void run_action_target(const char* target) {
    // Whatever this changed must show on the next repaint, not a tick later.
    struct SnapInvalidate { ~SnapInvalidate() { snapcache::invalidate(); } } snap_invalidate;
    using namespace kernel::ui::operator_api;
    if (!target || *target == '\0') return;
    trace_click_delivery("[ui-click] action target=%s\n", target);
    if (strncmp(target, "goto:", 5) == 0) {
        // A machine with a tool changer has no use for the page that swaps by hand.
        const bool changer = strcmp(target + 5, "tool_change") == 0 && ::machine::toolchanger::g_service.present();
        set_active_page(find_page_index_by_id(changer ? "changer" : target + 5));
        return;
    }
    // A4: dialog Z-layer action targets.
    //   dialog:show:<id>  → show dialog `id` over the current page
    //   dialog:close      → hide whichever dialog is active
    if (strncmp(target, "dialog:show:", 12) == 0) {
        show_dialog(target + 12);
        return;
    }
    if (strcmp(target, "dialog:close") == 0) {
        hide_dialog();
        return;
    }
    if (strncmp(target, "page:", 5) == 0) {
        const char* page = target + 5;
        if (strcmp(page, "position") == 0) select_page(PageId::Position);
        else if (strcmp(page, "program") == 0) select_page(PageId::Program);
        else if (strcmp(page, "offsets") == 0) select_page(PageId::Offsets);
        else if (strcmp(page, "ethercat") == 0) select_page(PageId::EtherCAT);
        else if (strcmp(page, "alarms") == 0) select_page(PageId::Alarms);
        else if (strcmp(page, "setup") == 0) select_page(PageId::Setup);
        return;
    }
    if (strncmp(target, "program:", 8) == 0) {
        const char* command = target + 8;
        if (strcmp(command, "prev") == 0) select_prev_program();
        else if (strcmp(command, "next") == 0) select_next_program();
        else if (strcmp(command, "simulate") == 0) request_program_simulation();
        else if (strncmp(command, "select:", 7) == 0) {
            const int row = simple_atoi(command + 7);
            if (row >= 0) select_program(0, static_cast<size_t>(row));
        }
        return;
    }
    if (strncmp(target, "homing:", 7) == 0) {
        const char* command = target + 7;
        if (strncmp(command, "axis:", 5) == 0) {
            set_homing_axis(static_cast<uint32_t>(simple_atoi(command + 5)));
        } else if (strncmp(command, "method:", 7) == 0) {
            // homing:method:<id>:<name?>  — name is rendered in the wizard,
            // id is the CiA-402 method number passed to run_homing_sequence.
            const char* p = command + 7;
            const int32_t id = simple_atoi(p);
            const char* colon = nullptr;
            for (const char* q = p; *q; ++q) if (*q == ':') { colon = q; break; }
            const char* name = colon ? (colon + 1) : "Method";
            set_homing_method(id, name);
        } else if (strcmp(command, "start") == 0) {
            start_homing();
        } else if (strcmp(command, "abort") == 0) {
            abort_homing();
        }
        return;
    }
    if (strncmp(target, "probe:wizard:", 13) == 0) {
        // Guided probing wizard. Cycle selection tokens map to the
        // operator-facing ProbeCycleKind enum; transport tokens drive
        // the state machine in operator_api. probe_wizard_start checks
        // the EtherCAT deadline-fault latch internally.
        const char* command = target + 13;
        if (strncmp(command, "select:", 7) == 0) {
            const char* k = command + 7;
            ProbeCycleKind kind = ProbeCycleKind::None;
            if      (strcmp(k, "qualify") == 0) kind = ProbeCycleKind::Qualify;
            else if (strcmp(k, "z")       == 0) kind = ProbeCycleKind::ZSurface;
            else if (strcmp(k, "edgex")   == 0) kind = ProbeCycleKind::EdgeX;
            else if (strcmp(k, "edgey")   == 0) kind = ProbeCycleKind::EdgeY;
            else if (strcmp(k, "bore")    == 0) kind = ProbeCycleKind::BoreCenter;
            else if (strcmp(k, "pocket")  == 0) kind = ProbeCycleKind::Pocket3D;
            else if (strcmp(k, "sphere")  == 0) kind = ProbeCycleKind::Sphere;
            probe_wizard_select(kind);
        } else if (strcmp(command, "start")  == 0) probe_wizard_start();
        else if (strcmp(command, "abort")  == 0) probe_wizard_abort();
        else if (strcmp(command, "accept") == 0) probe_wizard_accept();
        else if (strcmp(command, "reject") == 0) probe_wizard_reject();
        return;
    }
    if (strncmp(target, "health:", 7) == 0) {
        kernel::ui::spindle_page::action(target + 7);
        return;
    }
    if (strncmp(target, "axes5:", 6) == 0) {
        kernel::ui::axes_page::action(target + 6);
        return;
    }
    if (strncmp(target, "measure:", 8) == 0) {
        kernel::ui::measure_page::action(target + 8);
        return;
    }
    if (strncmp(target, "gear:", 5) == 0) {
        kernel::ui::gear_page::action(target + 5);
        return;
    }
    if (strncmp(target, "tools:", 6) == 0) {
        kernel::ui::tool_pages::action(target + 6);
        return;
    }
    if (strncmp(target, "mcode:", 6) == 0) {
        kernel::ui::mcode_editor::action(target + 6);
        return;
    }
    if (strncmp(target, "macro:", 6) == 0) {
        const char* command = target + 6;
        if (strcmp(command, "prev") == 0) select_prev_macro();
        else if (strcmp(command, "next") == 0) select_next_macro();
        else if (strcmp(command, "run") == 0) run_selected_macro();
        else if (strcmp(command, "abort") == 0) abort_macro();
        else if (strncmp(command, "run:", 4) == 0) run_macro_by_name(command + 4);
        return;
    }
    if (strncmp(target, "setup:", 6) == 0) {
        const char* command = target + 6;
        if (strcmp(command, "save") == 0) save_setup();
        else if (strcmp(command, "load") == 0) load_setup();
        return;
    }
    // Lights-out scheduler controls — same verbs the CLI exposes via
    // job_run / job_pause / job_resume / job_skip / job_abort. Routed
    // directly to the runtime since the operator_api wrapper layer
    // doesn't add anything for these (the runtime is itself the
    // ground-truth state).
    if (strncmp(target, "jobs:", 5) == 0) {
        const char* command = target + 5;
        if      (strcmp(command, "run")    == 0) { if (!homing_active()) (void)cnc::jobs::g_runtime.start_scheduler(); }
        else if (strcmp(command, "pause")  == 0) (void)cnc::jobs::g_runtime.pause_scheduler();
        else if (strcmp(command, "resume") == 0) { if (!homing_active()) (void)cnc::jobs::g_runtime.resume_scheduler(); }
        else if (strcmp(command, "skip")   == 0) (void)cnc::jobs::g_runtime.skip_current();
        else if (strcmp(command, "abort")  == 0) (void)abort_job();
        return;
    }
    if (strncmp(target, "offset:work:", 12) == 0) {
        select_work_offset(static_cast<size_t>(simple_atoi(target + 12)));
        return;
    }
    if (strncmp(target, "offset:tool:", 12) == 0) {
        select_tool_offset(static_cast<size_t>(simple_atoi(target + 12)));
        return;
    }
    if (strncmp(target, "offset:nudge:", 13) == 0) {
        const auto offsets = offsets_snapshot();
        const size_t active = offsets.active_work;
        const char axis_name = target[13];
        const char* delta_str = target + 15;
        const float delta = simple_atof(delta_str) / 1000.0f;
        size_t axis = 0;
        if (axis_name == 'x' || axis_name == 'X') axis = 0;
        else if (axis_name == 'y' || axis_name == 'Y') axis = 1;
        else if (axis_name == 'z' || axis_name == 'Z') axis = 2;
        else if (axis_name == 'b' || axis_name == 'B' || axis_name == 'a' || axis_name == 'A') axis = 3;
        else return;
        if (axis < offsets.row_count) {
            const float current = static_cast<float>(offsets.rows[axis].work_offset) / 10000.0f;
            set_work_offset_axis(active, axis, current + delta);
        }
        return;
    }
    if (strcmp(target, "demo:cycle") == 0) toggle_cycle();
    else if (strcmp(target, "demo:hold") == 0) toggle_hold();
    else if (strcmp(target, "demo:reset") == 0) reset_alarm();
    else if (strcmp(target, "demo:home") == 0) home_selected();
    else if (strcmp(target, "demo:jog+") == 0) jog_axis_step(+1);
    else if (strcmp(target, "demo:jog-") == 0) jog_axis_step(-1);
    else if (strncmp(target, "jog:axis:", 9) == 0) {
        set_selected_axis(static_cast<uint32_t>(simple_atoi(target + 9)));
    }
    else if (strncmp(target, "jog:inc:", 8) == 0) {
        set_jog_increment(simple_atoi(target + 8));
    }
    // jog:hold:* is not here: it needs the release as well as the press, so
    // the button drives it (begin_held_jog).
    else if (strncmp(target, "jog:stop:", 9) == 0) {
        const int raw = simple_atoi(target + 9);
        stop_continuous_jog((raw >= 0) ? (static_cast<uint32_t>(raw) % 5u) : 0u);
    }
    else if (strcmp(target, "spindle:start") == 0) spindle_start();
    else if (strcmp(target, "spindle:stop") == 0) spindle_stop();
    else if (strcmp(target, "spindle:rev") == 0) {
        const auto s = spindle_status();
        spindle_set_rpm(-s.requested_rpm);
        spindle_start();
    }
    else if (strcmp(target, "mode:auto") == 0) set_operator_mode(OperatorMode::Auto);
    else if (strcmp(target, "mode:mdi") == 0) set_operator_mode(OperatorMode::MDI);
    else if (strcmp(target, "mode:jog") == 0) set_operator_mode(OperatorMode::Jog);
    else if (strcmp(target, "mode:setup") == 0) set_operator_mode(OperatorMode::Setup);
    else if (strcmp(target, "view:toolpath:toggle") == 0) toggle_view_toolpath();
    else if (strcmp(target, "view:toolpods:toggle") == 0) toggle_view_toolpods();
    else if (strcmp(target, "view:shade_cycle") == 0) view_cycle_shade_mode();
    else if (strcmp(target, "view:reset") == 0) view_reset_all_cameras();
    else if (strcmp(target, "view:zoom:in") == 0) view_zoom_all(0.85f);
    else if (strcmp(target, "view:zoom:out") == 0) view_zoom_all(1.18f);
    else if (strcmp(target, "ec:estop") == 0) emergency_stop("ethercat page");
    else if (strcmp(target, "ec:clear_fault") == 0) clear_ec_fault();
    else if (strcmp(target, "restart:confirm") == 0) {
        confirm_restart();
        if (!restart_review_pending()) hide_dialog();   // it stays while the line is being looked for
    }
    else if (strcmp(target, "restart:cancel") == 0) { cancel_restart(); hide_dialog(); }
    else if (strcmp(target, "restart:stopped") == 0) {
        if (request_restart_where_stopped()) (void)set_page("restart_confirm");
    }
    else if (strcmp(target, "optional_stop:toggle") == 0) toggle_optional_stop();
    else if (strcmp(target, "alarm:clear_history") == 0) clear_alarm_history();
    else if (strncmp(target, "alarm:ack:", 10) == 0) {
        const int row = simple_atoi(target + 10);
        if (row >= 0 && row < 4) {
            const auto snap = alarms_snapshot();
            if (static_cast<size_t>(row) < snap.active_count) {
                acknowledge_alarm(snap.active[row].id);
            }
        }
    }
    else if (strcmp(target, "demo:estop") == 0) emergency_stop("panel");
    else if (strncmp(target, "cal:", 4) == 0) {
        // Compensation page actions. Routes to operator_api wrappers
        // which apply the master deadline-fault gate before calling
        // motion::g_motion. PEC ADD POINT reads the buffered pending
        // pos/err set by the two input fields above the button.
        const char* command = target + 4;
        if (strncmp(command, "pec:axis:", 9) == 0) {
            cal_pec_select_axis(static_cast<uint32_t>(simple_atoi(command + 9)));
        } else if (strcmp(command, "pec:add") == 0) {
            cal_pec_commit_point();
        } else if (strcmp(command, "pec:clear") == 0) {
            cal_pec_clear();
        } else if (strcmp(command, "pec:enable:toggle") == 0) {
            cal_pec_set_enabled(!calibration_snapshot().pec_enabled);
        } else if (strcmp(command, "geom:enable:toggle") == 0) {
            cal_geom_set_enabled(!calibration_snapshot().geom_enabled);
        }
    }
    else if (strcmp(target, "mdi:submit") == 0) {
        if (!kernel::ui::operator_api::mode_allows_mdi()) return;
        const auto s = cnc::mdi::g_service.snapshot();
        cnc::mdi::g_service.submit(s.input);
    }
    else if (strcmp(target, "mdi:clear") == 0) cnc::mdi::g_service.clear();
    else if (strcmp(target, "mdi:abort") == 0) stop_motion("mdi aborted");
    // Network setup actions. dhcp:on/off flips hmi config; commit_static
    // pushes the operator's pending IP/gateway live; ping fires async at
    // the pending target. All gated on master deadline-fault inside
    // operator_api.
    else if (strcmp(target, "net:dhcp:on")  == 0) net_set_dhcp(true);
    else if (strcmp(target, "net:dhcp:off") == 0) net_set_dhcp(false);
    else if (strcmp(target, "net:commit_static") == 0) net_commit_static();
    else if (strcmp(target, "net:ping") == 0) net_request_ping();
    // Per-axis status sub-page mutators — operate on the SELECTED axis.
    else if (strcmp(target, "axis:detail:enable") == 0) axis_detail_enable();
    else if (strcmp(target, "axis:detail:disable") == 0) axis_detail_disable();
    else if (strcmp(target, "axis:detail:fault_reset") == 0) axis_detail_fault_reset();
    // Tool change wizard transport. start/abort/accept gate on
    // master-fault inside operator_api.
    else if (strcmp(target, "tc:start") == 0) tool_change_start();
    else if (strcmp(target, "tc:abort") == 0) tool_change_abort();
    else if (strcmp(target, "tc:accept") == 0) tool_change_accept();
}

bool commit_input_target(const char* target, const char* value_text, BindKind bind_hint) {
    // Whatever this changed must show on the next repaint, not a tick later.
    struct SnapInvalidate { ~SnapInvalidate() { snapcache::invalidate(); } } snap_invalidate;
    using namespace kernel::ui::operator_api;
    if (!value_text) return false;
    if (target && *target) {
        if (strncmp(target, "commit:offset:", 14) == 0) {
            const auto offsets = offsets_snapshot();
            const size_t active = offsets.active_work;
            size_t axis = 0;
            const char axis_name = target[14];
            if (axis_name == 'x' || axis_name == 'X') axis = 0;
            else if (axis_name == 'y' || axis_name == 'Y') axis = 1;
            else if (axis_name == 'z' || axis_name == 'Z') axis = 2;
            else if (axis_name == 'b' || axis_name == 'B' || axis_name == 'a' || axis_name == 'A') axis = 3;
            else return false;
            float value = simple_atof(value_text);
            if (axis == 3) {
                if (value < -360.0f) value = -360.0f;
                if (value > 360.0f) value = 360.0f;
            } else {
                if (value < -999.999f) value = -999.999f;
                if (value > 999.999f) value = 999.999f;
            }
            return set_work_offset_axis(active, axis, value);
        }
        if (strcmp(target, "commit:cal:pec:pos") == 0) {
            cal_pec_set_pending_pos(simple_atoi(value_text));
            return true;
        }
        if (strcmp(target, "commit:cal:pec:err") == 0) {
            cal_pec_set_pending_err(simple_atoi(value_text));
            return true;
        }
        if (strcmp(target, "commit:cal:geom:xy") == 0) {
            cal_geom_set("XY", simple_atoi(value_text));
            return true;
        }
        if (strcmp(target, "commit:cal:geom:xz") == 0) {
            cal_geom_set("XZ", simple_atoi(value_text));
            return true;
        }
        if (strcmp(target, "commit:cal:geom:yz") == 0) {
            cal_geom_set("YZ", simple_atoi(value_text));
            return true;
        }
        if (strcmp(target, "commit:tool:length") == 0 ||
            strcmp(target, "commit:tool:radius") == 0 ||
            strcmp(target, "commit:tool:wear") == 0) {
            const auto offsets = offsets_snapshot();
            const size_t active = offsets.active_tool;
            if (active >= offsets.tools.size()) return false;
            float length = offsets.tools[active].length;
            float radius = offsets.tools[active].radius;
            float wear = offsets.tools[active].wear;
            float value = simple_atof(value_text);
            if (strcmp(target, "commit:tool:length") == 0) {
                if (value < 0.0f) value = 0.0f;
                if (value > 999.999f) value = 999.999f;
                length = value;
            } else if (strcmp(target, "commit:tool:radius") == 0) {
                if (value < 0.0f) value = 0.0f;
                if (value > 250.000f) value = 250.000f;
                radius = value;
            } else {
                if (value < -25.000f) value = -25.000f;
                if (value > 25.000f) value = 25.000f;
                wear = value;
            }
            return set_tool_offset(active, length, radius, wear);
        }
    }

    if (bind_hint == BindKind::ProgramName) return select_program_by_name(value_text);
    if (bind_hint == BindKind::MdiInput) {
        cnc::mdi::g_service.set_input(value_text);
        if (!kernel::ui::operator_api::mode_allows_mdi()) return false;
        return cnc::mdi::g_service.submit(value_text);
    }
    if (target && *target && strcmp(target, "commit:restart:line") == 0) {
        const int32_t line_no = simple_atoi(value_text);
        if (line_no < 0) return false;
        const bool ok = restart_program_at_line(static_cast<size_t>(line_no));
        // Hop the operator straight to the confirm wizard so they see the
        // reconstructed state without manually navigating. Cycle Start on
        // the dashboard is gated until they tap CONFIRM.
        if (ok) (void)set_page("restart_confirm");
        return ok;
    }
    if (target && *target && strcmp(target, "commit:spindle:rpm") == 0) {
        // Bare-number entry only — sign carries direction. Operator must
        // tap START explicitly after committing the value to begin motion.
        spindle_set_rpm(simple_atoi(value_text));
        return true;
    }
    // Network setup: dotted-quad IP entry. simple_atoi can't parse "a.b.c.d"
    // so do it inline. Reject any text that doesn't end with three dots and
    // four numeric octets in 0..255.
    if (target && *target &&
        (strcmp(target, "commit:net:ip") == 0 ||
         strcmp(target, "commit:net:gateway") == 0 ||
         strcmp(target, "commit:net:ping_target") == 0)) {
        uint32_t parts[4] = {0, 0, 0, 0};
        size_t pi = 0;
        const char* p = value_text;
        while (*p && pi < 4) {
            uint32_t v = 0;
            bool any = false;
            while (*p >= '0' && *p <= '9') { v = v * 10 + static_cast<uint32_t>(*p - '0'); ++p; any = true; }
            if (!any || v > 255u) return false;
            parts[pi++] = v;
            if (*p == '.') ++p; else if (*p != '\0') return false;
        }
        if (pi != 4) return false;
        const uint32_t ip = (parts[0] << 24) | (parts[1] << 16) | (parts[2] << 8) | parts[3];
        if (strcmp(target, "commit:net:ip") == 0) net_set_pending_ip(ip);
        else if (strcmp(target, "commit:net:gateway") == 0) net_set_pending_gateway(ip);
        else net_set_pending_ping_target(ip);
        return true;
    }
    if (target && *target && strcmp(target, "commit:tc:target") == 0) {
        const int32_t v = simple_atoi(value_text);
        if (v <= 0) return false;
        tool_change_set_pending_target(static_cast<uint32_t>(v));
        return true;
    }
    return false;
}

bool is_numeric_bind(BindKind bind) {
    switch (bind) {
        case BindKind::WorkOffsetX:
        case BindKind::WorkOffsetY:
        case BindKind::WorkOffsetZ:
        case BindKind::WorkOffsetA:
        case BindKind::ToolLength:
        case BindKind::ToolRadius:
        case BindKind::ToolWear:
        case BindKind::CalPecPendingPos:
        case BindKind::CalPecPendingErr:
        case BindKind::CalGeomXy:
        case BindKind::CalGeomXz:
        case BindKind::CalGeomYz:
        case BindKind::SpindleRpm:
        case BindKind::ToolChangeTarget:
            return true;
        default:
            return false;
    }
}

bool contains_char(const char* s, char ch) {
    if (!s) return false;
    while (*s) {
        if (*s == ch) return true;
        ++s;
    }
    return false;
}

const char* helper_text_for_bind(BindKind bind) {
    switch (bind) {
        case BindKind::ProgramName: return "Enter program name, then press Enter";
        case BindKind::WorkOffsetX:
        case BindKind::WorkOffsetY:
        case BindKind::WorkOffsetZ: return "Range: -999.999 to 999.999 mm";
        case BindKind::WorkOffsetA: return "Range: -360.000 to 360.000 deg";
        case BindKind::ToolLength: return "Range: 0.000 to 999.999 mm";
        case BindKind::ToolRadius: return "Range: 0.000 to 250.000 mm";
        case BindKind::ToolWear: return "Range: -25.000 to 25.000 mm";
        case BindKind::CalPecPendingPos: return "Position in counts; Enter to buffer";
        case BindKind::CalPecPendingErr: return "Error in counts (actual - cmd)";
        case BindKind::CalGeomXy:
        case BindKind::CalGeomXz:
        case BindKind::CalGeomYz: return "Squareness in microradians";
        default: return "";
    }
}

// Sort the action index by widget_id (then by event). Insertion sort is fine
// at the scale we run (MAX_ACTIONS is small, parse-time-only).
static void build_action_index() {
    g_action_index_count = g_action_count;
    for (uint32_t i = 0; i < g_action_count; ++i) {
        g_action_index[i] = static_cast<uint16_t>(i);
    }
    for (uint32_t i = 1; i < g_action_index_count; ++i) {
        const uint16_t key = g_action_index[i];
        const ActionSpec& key_act = g_actions[key];
        uint32_t j = i;
        while (j > 0) {
            const ActionSpec& prev = g_actions[g_action_index[j - 1]];
            const int c = strcmp(prev.widget_id, key_act.widget_id);
            if (c < 0) break;
            if (c == 0 && static_cast<uint8_t>(prev.event)
                          <= static_cast<uint8_t>(key_act.event)) break;
            g_action_index[j] = g_action_index[j - 1];
            --j;
        }
        g_action_index[j] = key;
    }
}

const char* action_target_for_widget(const char* id, BuilderEvent event, const char* inline_action) {
    if (inline_action && *inline_action) return inline_action;
    // Pre-parse window: index isn't built yet. Fall back to linear scan so
    // anything that resolves actions during build_ui() (before
    // build_action_index() runs) still works.
    if (g_action_index_count == 0) {
        for (uint32_t i = 0; i < g_action_count; ++i) {
            if (g_actions[i].event == event && strcmp(g_actions[i].widget_id, id) == 0) {
                return g_actions[i].target;
            }
        }
        return nullptr;
    }
    // Binary search by widget_id, then linear walk over the (small) run of
    // actions sharing that widget_id to match the event.
    int32_t lo = 0;
    int32_t hi = static_cast<int32_t>(g_action_index_count) - 1;
    while (lo <= hi) {
        const int32_t mid = lo + (hi - lo) / 2;
        const ActionSpec& a = g_actions[g_action_index[mid]];
        const int c = strcmp(a.widget_id, id);
        if (c == 0) {
            // Walk left to the first match, then forward over the run.
            int32_t k = mid;
            while (k > 0 && strcmp(g_actions[g_action_index[k - 1]].widget_id, id) == 0) --k;
            for (; k < static_cast<int32_t>(g_action_index_count); ++k) {
                const ActionSpec& cand = g_actions[g_action_index[k]];
                if (strcmp(cand.widget_id, id) != 0) break;
                if (cand.event == event) return cand.target;
            }
            return nullptr;
        }
        if (c < 0) lo = mid + 1; else hi = mid - 1;
    }
    return nullptr;
}

inline Color shift_color(Color c, int32_t delta) noexcept {
    auto clamp_ch = [](int32_t v) -> uint8_t {
        if (v < 0) return 0;
        if (v > 255) return 255;
        return static_cast<uint8_t>(v);
    };
    return Color(clamp_ch(static_cast<int32_t>(c.r) + delta),
                 clamp_ch(static_cast<int32_t>(c.g) + delta),
                 clamp_ch(static_cast<int32_t>(c.b) + delta),
                 c.a);
}

class BuilderLabel final : public Widget {
public:
    explicit BuilderLabel(const WidgetSpec& spec)
        : Widget(spec.x, spec.y, spec.w > 0 ? static_cast<uint32_t>(spec.w) : 100U,
                 spec.h > 0 ? static_cast<uint32_t>(spec.h) : 24U),
          spec_(spec),
          fg_(to_color(spec.color, Color::White())),
          bg_(to_color(spec.bg_color, Color::Black())),
          bind_(parse_bind(spec.bind)) {
        // Labels honour active_if by swapping foreground to the design
        // system's fault red. Used by DRO digits to flag soft-limit
        // proximity. Same parser shape as BuilderButton — split on the
        // LAST colon so multi-segment bind tokens are preserved.
        if (spec.active_if[0] != '\0') {
            const char* colon = nullptr;
            for (const char* p = spec.active_if; *p; ++p) if (*p == ':') colon = p;
            if (colon) {
                char bind_buf[MAX_FIELD_LEN] = {};
                copy_field(bind_buf, sizeof(bind_buf), spec.active_if,
                           static_cast<size_t>(colon - spec.active_if));
                active_bind_ = parse_bind(bind_buf);
                active_value_ = simple_atoi(colon + 1);
            }
        }
    }

    // Resolve the current bind value into `out`. Returns the pointer the
    // caller should use as the text — either a const string from the
    // snapshot/special-case branch (in which case `out` is unused) or
    // `out` itself (filled by format_bind_value for the default branch).
    // Shared between render() (drawing) and poll_bind_dirty() (change
    // detection) so a future bind formatter shape change can't drift the
    // two paths apart.
    const char* compute_text(char* out, size_t out_size) const {
        if (bind_ == BindKind::None) return spec_.text;
        const auto snap = cached_machine_snapshot();
        switch (bind_) {
            case BindKind::Mode: return mode_text(snap.mode);
            case BindKind::Alarm:
                return snap.mode == kernel::ui::operator_api::Mode::Alarm || snap.program_alarm[0] ? "ALARM ACTIVE" : "ALARMS CLEAR";
            case BindKind::Prompt:
                if (snap.program_alarm[0]) {
                    copy_field(out, out_size, snap.program_alarm, strlen(snap.program_alarm));
                    return out;
                }
                if (snap.mode == kernel::ui::operator_api::Mode::Paused) return "M0: START GOES ON";
                return snap.mode == kernel::ui::operator_api::Mode::Running ? "CYCLE RUN IN PROGRESS" : "READY FOR COMMAND";
            case BindKind::PageName:        return active_page_title();
            case BindKind::ProgramName:     return kernel::ui::operator_api::selected_program_name();
            case BindKind::WorkName:        return cached_offsets_snapshot().workset_name;
            case BindKind::ToolName:        return cached_offsets_snapshot().tool_name;
            default:
                format_bind_value(bind_, out, out_size, "");
                return out;
        }
    }

    void render(Framebuffer& fb) override {
        if (!visible_) return;
        char buf[MAX_FIELD_LEN] = {};
        const char* text = compute_text(buf, sizeof(buf));
        Color fg = fg_;
        Color bg = bg_;
        Color border = spec_.border_color != kTransparent
            ? to_color(spec_.border_color, Color::LightGray())
            : Color(0, 0, 0, 0);
        const bool has_border = spec_.border_color != kTransparent;
        const bool has_bg = spec_.bg_color != kTransparent;

        if (active_bind_ != BindKind::None &&
            bound_numeric_value(active_bind_) == active_value_) {
            fg = Color(0xF8, 0x71, 0x71);
            if (has_border) border = Color(0xEF, 0x44, 0x44);
        }

        // Semantic state tones: keep alarm/mode/fault/link/ping readouts
        // visually consistent across every page regardless of static TSV fill.
        enum class Tone : uint8_t { None, Ok, Info, Warn, Fault, Muted };
        Tone tone = Tone::None;
        if (bind_ == BindKind::Alarm) {
            tone = (strcmp(text, "ALARM ACTIVE") == 0) ? Tone::Fault : Tone::Ok;
        } else if (bind_ == BindKind::AlarmActiveCount) {
            tone = !(text[0] == '0' && text[1] == '\0') ? Tone::Fault : Tone::Ok;
        } else if (bind_ == BindKind::Mode) {
            if (strcmp(text, "MODE ALARM") == 0) tone = Tone::Fault;
            else if (strcmp(text, "MODE HOLD") == 0 || strcmp(text, "MODE PAUSED") == 0) tone = Tone::Warn;
            else if (strcmp(text, "MODE RUNNING") == 0) tone = Tone::Ok;
            else if (strcmp(text, "MODE HOMING") == 0) tone = Tone::Info;
            else tone = Tone::Info;
        } else if (bind_ == BindKind::EcFault || bind_ == BindKind::EcDcFault ||
                   bind_ == BindKind::AxisDetailFault) {
            tone = (strcmp(text, "ok") == 0) ? Tone::Ok : Tone::Fault;
        } else if (bind_ == BindKind::NetLinkState) {
            if (strcmp(text, "UP") == 0) tone = Tone::Ok;
            else if (strcmp(text, "PROBING") == 0) tone = Tone::Warn;
            else tone = Tone::Fault;
        } else if (bind_ == BindKind::NetLastPingResult) {
            if (strcmp(text, "OK") == 0) tone = Tone::Ok;
            else if (strcmp(text, "---") == 0) tone = Tone::Muted;
            else tone = Tone::Fault;
        } else if (bind_ == BindKind::HomingState || bind_ == BindKind::ProbeWizardState) {
            if (strcmp(text, "FAULT") == 0) tone = Tone::Fault;
            else if (strcmp(text, "DONE") == 0 || strcmp(text, "INSPECT") == 0) tone = Tone::Ok;
            else if (strcmp(text, "IDLE") == 0) tone = Tone::Muted;
            else tone = Tone::Info;
        } else if (bind_ == BindKind::CalPecEnabled || bind_ == BindKind::CalGeomEnabled) {
            tone = (strcmp(text, "ON") == 0) ? Tone::Ok : Tone::Muted;
        } else if (bind_ == BindKind::NetDhcpState) {
            if (strcmp(text, "BOUND") == 0 || strcmp(text, "STATIC") == 0) tone = Tone::Ok;
            else if (strcmp(text, "DISCOVERING") == 0) tone = Tone::Warn;
            else if (strcmp(text, "TIMEOUT") == 0) tone = Tone::Fault;
            else tone = Tone::Muted;
        } else if (bind_ == BindKind::AxisDetailEnabled) {
            tone = (strcmp(text, "ENABLED") == 0) ? Tone::Ok : Tone::Muted;
        } else if (bind_ == BindKind::AxisDetailDrive) {
            if (strcmp(text, "ENABLED") == 0 || strcmp(text, "OP ENABLED") == 0) tone = Tone::Ok;
            else if (strcmp(text, "FAULT") == 0 || strcmp(text, "FAULT REACT") == 0 || strcmp(text, "QSTOP") == 0) tone = Tone::Fault;
            else if (strcmp(text, "DISABLED") == 0 || strcmp(text, "NOT READY") == 0) tone = Tone::Muted;
            else tone = Tone::Warn;
        } else if (bind_ == BindKind::SchedulerState) {
            if (strcmp(text, "running") == 0 || strcmp(text, "RUNNING") == 0) tone = Tone::Ok;
            else if (strcmp(text, "holding") == 0 || strcmp(text, "HOLDING") == 0 ||
                     strcmp(text, "paused") == 0 || strcmp(text, "PAUSED") == 0) tone = Tone::Warn;
            else if (strcmp(text, "stopped") == 0 || strcmp(text, "STOPPED") == 0) tone = Tone::Fault;
            else tone = Tone::Muted;
        } else if (bind_ == BindKind::ToolChangeState) {
            if (strcmp(text, "DONE") == 0) tone = Tone::Ok;
            else if (strcmp(text, "FAULTED") == 0 || strcmp(text, "FAULT") == 0) tone = Tone::Fault;
            else if (strcmp(text, "IDLE") == 0) tone = Tone::Muted;
            else tone = Tone::Warn;
        }

        if (tone != Tone::None) {
            const bool paint_badge = has_border || bind_ == BindKind::AlarmActiveCount;
            switch (tone) {
                case Tone::Ok:
                    fg = Color(0x86, 0xEF, 0xAC);
                    if (paint_badge) { bg = Color(0x06, 0x2C, 0x1A); border = Color(0x22, 0xC5, 0x5E); }
                    break;
                case Tone::Info:
                    fg = Color(0x7D, 0xD3, 0xFC);
                    if (paint_badge) { bg = Color(0x0A, 0x2E, 0x47); border = Color(0x0E, 0xA5, 0xE9); }
                    break;
                case Tone::Warn:
                    fg = Color(0xFD, 0xE6, 0x8A);
                    if (paint_badge) { bg = Color(0x3B, 0x1F, 0x06); border = Color(0xF5, 0x9E, 0x0B); }
                    break;
                case Tone::Fault:
                    fg = Color(0xFE, 0xCA, 0xCA);
                    if (paint_badge) { bg = Color(0x4C, 0x11, 0x11); border = Color(0xEF, 0x44, 0x44); }
                    break;
                case Tone::Muted:
                    fg = Color(0x94, 0xA3, 0xB8);
                    if (paint_badge) { bg = Color(0x0F, 0x17, 0x2A); border = Color(0x33, 0x41, 0x55); }
                    break;
                case Tone::None:
                    break;
            }
        }

        const uint32_t scale = effective_text_scale(spec_.text_scale);
        const uint32_t radius = (has_border && width_ >= 24 && height_ >= 24) ? 6u : 0u;
        if (radius > 0) {
            fb.fill_rounded_rect(x_, y_, width_, height_, radius, bg);
            const uint32_t bw = (scale >= 3 && height_ >= 56) ? 2u : 1u;
            // Recessed DRO / readout wells get a crisp 1px top inner shadow
            // and subtle bottom rim for authentic CNC instrument depth.
            const bool is_recessed_well = (bg.r <= 0x10 && bg.g <= 0x16 && bg.b <= 0x24);
            if (is_recessed_well && width_ > radius * 2 + 4 && height_ >= 24) {
                fb.fill_rect(x_ + static_cast<int32_t>(radius), y_ + static_cast<int32_t>(bw),
                             width_ - radius * 2, 1, Color(0x05, 0x08, 0x11));
                fb.fill_rect(x_ + static_cast<int32_t>(radius),
                             y_ + static_cast<int32_t>(height_) - static_cast<int32_t>(bw) - 1,
                             width_ - radius * 2, 1, shift_color(bg, 8));
            }
            fb.draw_rounded_rect(x_, y_, width_, height_, radius, border, bw);
        } else {
            if (has_bg || tone != Tone::None) fb.fill_rect(x_, y_, width_, height_, bg);
            if (has_border) fb.draw_rect(x_, y_, width_, height_, border, 1);
        }

        const bool has_nl = contains_char(text, '\n');
        const int32_t pad_x = has_border ? 12 : 0;
        const int32_t glyph_h = static_cast<int32_t>(16U * scale);
        const int32_t text_w = static_cast<int32_t>(strlen(text) * 8U * scale);
        const int32_t avail_w = static_cast<int32_t>(width_) - pad_x * 2;
        const bool auto_wrap = (!has_nl && height_ >= static_cast<uint32_t>(glyph_h * 3) &&
                                avail_w > 0 && text_w > avail_w);
        const bool is_multiline = (bind_ == BindKind::KlogTail) || has_nl || auto_wrap;
        int32_t draw_x = x_ + pad_x;
        int32_t draw_y = y_ + (is_multiline ? 10 : 0);

        if (!is_multiline) {
            if (spec_.align == Align::Center) {
                draw_x = x_ + static_cast<int32_t>(width_) / 2 - text_w / 2;
            } else if (spec_.align == Align::Right) {
                draw_x = x_ + static_cast<int32_t>(width_) - text_w - (has_border ? 14 : 4);
            }
            if (draw_x < x_ + (has_border ? 4 : 0)) draw_x = x_ + (has_border ? 4 : 0);
            if (static_cast<int32_t>(height_) > glyph_h) {
                draw_y = y_ + (static_cast<int32_t>(height_) - glyph_h) / 2;
            }
        }

        const int32_t inset = has_border ? 3 : 0;
        const uint32_t clip_w = width_ > static_cast<uint32_t>(inset * 2) ? width_ - static_cast<uint32_t>(inset * 2) : width_;
        const uint32_t clip_h = height_ > static_cast<uint32_t>(inset * 2) ? height_ - static_cast<uint32_t>(inset * 2) : height_;
        fb.draw_text_clipped(draw_x, draw_y, x_ + inset, y_ + inset, clip_w, clip_h,
                             text, fg, Color(0, 0, 0, 0), scale, is_multiline);
    }

    void poll_bind_dirty() override {
        // Static labels (no bind, no active_if) never change. The initial
        // dirty flag set in Widget's ctor renders them once, then they
        // stay clean for the rest of the page's lifetime.
        if (bind_ == BindKind::None && active_bind_ == BindKind::None) return;
        char buf[MAX_FIELD_LEN] = {};
        const char* text = compute_text(buf, sizeof(buf));
        const int8_t active_match = (active_bind_ != BindKind::None)
            ? static_cast<int8_t>(bound_numeric_value(active_bind_) == active_value_ ? 1 : 0)
            : static_cast<int8_t>(-1);
        // Compare text + active_if state against last poll. mark_dirty()
        // only when something actually changed.
        if (active_match != last_active_match_ ||
            kernel::util::kstrcmp(text, last_text_) != 0) {
            kernel::util::safe_strcpy(last_text_, text, sizeof(last_text_));
            last_active_match_ = active_match;
            mark_dirty();
        }
    }

private:
    WidgetSpec spec_;
    Color fg_;
    Color bg_;
    BindKind bind_;
    BindKind active_bind_ = BindKind::None;
    int32_t  active_value_ = 0;
    // Bind-change cache (see poll_bind_dirty).
    char    last_text_[MAX_FIELD_LEN]{};
    int8_t  last_active_match_ = -1;  // -1 = unknown, 0 = no, 1 = yes
};

static bool id_has_substr(const char* hay, const char* needle) {
    if (!hay || !needle || !*needle) return false;
    const size_t nlen = strlen(needle);
    for (size_t i = 0; hay[i]; ++i) {
        if (strncmp(hay + i, needle, nlen) == 0) return true;
    }
    return false;
}

static bool is_nav_or_tab_active(const char* widget_id, const char* target) {
    if (!target || strncmp(target, "goto:", 5) != 0) return false;
    const char* dst = target + 5;
    if (find_page_index_by_id(dst) == g_active_page) return true;
    if (g_active_page < 0 || static_cast<uint32_t>(g_active_page) >= g_page_count) return false;
    const char* cur = g_pages[g_active_page].id;
    // Bottom-nav group highlights: keep the parent nav tab lit on sub-pages.
    if (id_has_substr(widget_id, "nav_service") && strcmp(dst, "service") == 0) {
        return strcmp(cur, "ethercat") == 0 || strcmp(cur, "homing") == 0 ||
               strcmp(cur, "alarms") == 0 || strcmp(cur, "network") == 0 ||
               strcmp(cur, "pec") == 0 || strcmp(cur, "geometry") == 0 ||
               strcmp(cur, "sphere") == 0 || strcmp(cur, "straight") == 0 || strcmp(cur, "lean") == 0 || strcmp(cur, "lights_out") == 0 ||
               strcmp(cur, "probe") == 0 || strcmp(cur, "macros") == 0 ||
               strcmp(cur, "mcodes") == 0 || strcmp(cur, "spindle") == 0;
    }
    if (id_has_substr(widget_id, "nav_jog") && strcmp(dst, "jog") == 0) {
        return strcmp(cur, "axis_status") == 0;
    }
    if (id_has_substr(widget_id, "nav_offsets") && strcmp(dst, "offsets") == 0) {
        return strcmp(cur, "tool_change") == 0 || strcmp(cur, "tools") == 0 ||
               strcmp(cur, "changer") == 0 || strcmp(cur, "pockets") == 0 || strcmp(cur, "arm") == 0 || strcmp(cur, "millturn") == 0 ||
               strcmp(cur, "gear") == 0 || strcmp(cur, "hob") == 0 || strcmp(cur, "measure") == 0;
    }
    // Setup-tabs COMP group highlights across all three compensation pages.
    if (id_has_substr(widget_id, "stab_comp") && strcmp(dst, "pec") == 0) {
        return strcmp(cur, "geometry") == 0 || strcmp(cur, "sphere") == 0 || strcmp(cur, "straight") == 0 || strcmp(cur, "lean") == 0;
    }
    if (id_has_substr(widget_id, "ctab_sphere") && strcmp(dst, "sphere") == 0) return strcmp(cur, "straight") == 0 || strcmp(cur, "lean") == 0;
    return false;
}

class BuilderButton final : public kernel::ui::Button {
public:
    explicit BuilderButton(const WidgetSpec& spec)
        : kernel::ui::Button(spec.x, spec.y,
                             spec.w > 0 ? static_cast<uint32_t>(spec.w) : 120U,
                             spec.h > 0 ? static_cast<uint32_t>(spec.h) : 48U,
                             spec.text),
          spec_(spec),
          base_bg_(to_color(spec.bg_color != kTransparent ? spec.bg_color : spec.color, Color(64, 64, 64))),
          fg_(to_color(spec.color, Color::White())),
          bind_(parse_bind(spec.bind)) {
        // Dimmed variant (for goto: tabs on the current page — keeps the
        // "you are here" hint quiet).
        dim_bg_ = Color(base_bg_.r > 40 ? base_bg_.r - 40 : 0,
                        base_bg_.g > 40 ? base_bg_.g - 40 : 0,
                        base_bg_.b > 40 ? base_bg_.b - 40 : 0);
        // Brightened variant for active_if matches (operator "this is the
        // currently selected WCS / tool" hint — must be unmistakable).
        bright_bg_ = Color(static_cast<uint8_t>(base_bg_.r < 215 ? base_bg_.r + 40 : 255),
                           static_cast<uint8_t>(base_bg_.g < 215 ? base_bg_.g + 40 : 255),
                           static_cast<uint8_t>(base_bg_.b < 215 ? base_bg_.b + 40 : 255));
        set_colors(base_bg_, base_bg_, Color(base_bg_.r / 2, base_bg_.g / 2, base_bg_.b / 2), fg_);

        // Parse active_if = "<bind>:<int>". Split on the LAST colon so
        // multi-segment bind tokens (program:0:loaded, homing:method, etc.)
        // are preserved. A bind name with no colon-suffixed integer is rejected.
        if (spec.active_if[0] != '\0') {
            const char* colon = nullptr;
            for (const char* p = spec.active_if; *p; ++p) if (*p == ':') colon = p;
            if (colon) {
                char bind_buf[MAX_FIELD_LEN] = {};
                copy_field(bind_buf, sizeof(bind_buf), spec.active_if,
                           static_cast<size_t>(colon - spec.active_if));
                active_bind_ = parse_bind(bind_buf);
                active_value_ = simple_atoi(colon + 1);
            }
        }
    }

    bool active_if_matches() const {
        if (active_bind_ == BindKind::None) return false;
        return bound_numeric_value(active_bind_) == active_value_;
    }

    void poll_bind_dirty() override {
        // A button's visual state changes when: (a) its bound label text
        // changes, (b) active_if flips, (c) the active page changes
        // (affects the "you are here" highlight on goto: targets), or
        // (d) C12's post-click flash expires.
        // (d): if a flash deadline is set and now passes it, drop it
        //      and mark dirty so the bg paints back to normal.
        if (flash_deadline_ns_ != 0) {
            if (auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr) {
                if (timer->get_system_time_ns() >= flash_deadline_ns_) {
                    flash_deadline_ns_ = 0;
                    mark_dirty();
                }
            }
        }
        if (hold_start_ns_ != 0 && spec_.hold_ms > 0) {
            mark_dirty();
        }
        char label_buf[MAX_FIELD_LEN] = {};
        const char* label = spec_.text;
        if (bind_ != BindKind::None) {
            format_bind_value(bind_, label_buf, sizeof(label_buf), "");
            if (label_buf[0] != '\0') label = label_buf;
        }
        const int8_t active_match = (active_bind_ != BindKind::None)
            ? static_cast<int8_t>(active_if_matches() ? 1 : 0)
            : static_cast<int8_t>(-1);
        const char* target = action_target_for_widget(spec_.id, BuilderEvent::Click, spec_.action);
        const int8_t goto_self = (target && kernel::util::kstrncmp(target, "goto:", 5) == 0)
            ? static_cast<int8_t>(is_nav_or_tab_active(spec_.id, target) ? 1 : 0)
            : static_cast<int8_t>(-1);
        if (active_match != last_active_match_ || goto_self != last_goto_self_ ||
            kernel::util::kstrcmp(label, last_label_) != 0) {
            kernel::util::safe_strcpy(last_label_, label, sizeof(last_label_));
            last_active_match_ = active_match;
            last_goto_self_ = goto_self;
            mark_dirty();
        }
    }

    void render(Framebuffer& fb) override {
        Color bg = base_bg_;
        bool is_active = false;
        const char* target = action_target_for_widget(spec_.id, BuilderEvent::Click, spec_.action);
        const bool is_goto_active = is_nav_or_tab_active(spec_.id, target);
        const bool is_tab_like = id_has_substr(spec_.id, "nav_") ||
                                 id_has_substr(spec_.id, "stab_") ||
                                 id_has_substr(spec_.id, "ctab_");
        if (is_goto_active || active_if_matches()) {
            bg = is_tab_like ? Color(0x16, 0x2B, 0x4A) : bright_bg_;
            is_active = true;
        }
        if (hold_start_ns_ != 0) {
            bg = Color(245, 158, 11);
            is_active = true;
        } else if (flash_deadline_ns_ != 0) {
            bg = bright_bg_;
        }
        set_colors(bg, bg, Color(bg.r / 2, bg.g / 2, bg.b / 2), fg_);

        char label_buf[MAX_FIELD_LEN] = {};
        const char* label = spec_.text;
        if (bind_ != BindKind::None) {
            format_bind_value(bind_, label_buf, sizeof(label_buf), "");
            if (label_buf[0] != '\0') label = label_buf;
        }

        const uint32_t scale = effective_text_scale(spec_.text_scale);
        if (is_pressed()) bg = Color(bg.r / 2, bg.g / 2, bg.b / 2);

        Color outline = spec_.border_color != kTransparent
            ? to_color(spec_.border_color, bright_bg_)
            : Color(static_cast<uint8_t>(bg.r + (255 - bg.r) / 5),
                    static_cast<uint8_t>(bg.g + (255 - bg.g) / 5),
                    static_cast<uint8_t>(bg.b + (255 - bg.b) / 5));

        const uint32_t radius = (width_ >= 40 && height_ >= 32) ? (height_ >= 96 ? 8u : 6u) : 4u;
        // Tactile vertical gradient fill (subtle machined depth; inverted when pressed).
        const Color grad_top = is_pressed() ? shift_color(bg, -14) : shift_color(bg, 14);
        const Color grad_bot = is_pressed() ? shift_color(bg, 8)   : shift_color(bg, -12);
        fb.fill_rounded_rect_vgrad(x_, y_, width_, height_, radius, grad_top, grad_bot);

        // Crisp 1px top specular hairline + 1px bottom bevel shadow when unpressed.
        if (width_ > radius * 2 + 4 && height_ >= 32 && !is_pressed()) {
            fb.fill_rect(x_ + static_cast<int32_t>(radius), y_ + 1,
                         width_ - radius * 2, 1, shift_color(bg, 26));
            fb.fill_rect(x_ + static_cast<int32_t>(radius), y_ + static_cast<int32_t>(height_) - 2,
                         width_ - radius * 2, 1, shift_color(bg, -24));
        }

        if (is_active) {
            const Color active_accent = is_tab_like ? Color(0x38, 0xBD, 0xF8) : Color(0xE0, 0xF2, 0xFE);
            fb.draw_rounded_rect(x_, y_, width_, height_, radius, active_accent, 2);
            if (is_tab_like && width_ > 24 && height_ >= 36) {
                // Crisp top cyan indicator bar on active navigation / setup tabs.
                fb.fill_rect(x_ + 10, y_ + 2, width_ - 20, 4, Color(0x38, 0xBD, 0xF8));
            } else if (!is_tab_like && height_ >= 44 && width_ >= 100) {
                // Crisp left accent stripe on active selection tiles.
                fb.fill_rect(x_ + 3, y_ + 8, 4, height_ - 16, Color(0x38, 0xBD, 0xF8));
            }
        } else {
            fb.draw_rounded_rect(x_, y_, width_, height_, radius, outline, 1);
        }

        if (spec_.hold_ms > 0 && width_ > 32 && height_ >= 64 &&
            !is_stop_target(target) && !is_jog_hold_target(target)) {
            const int32_t bar_x = x_ + 16;
            const uint32_t bar_w = width_ - 32;
            const int32_t bar_y = y_ + static_cast<int32_t>(height_) - 10;
            if (hold_start_ns_ == 0) {
                // Amber hold-safety bar + crisp "HOLD 1.5s" hint on tall safety CTAs.
                fb.fill_rect(bar_x, bar_y, bar_w, 4, Color(0xFB, 0xBF, 0x24));
                if (height_ >= 120) {
                    char hint[24];
                    const int32_t secs = spec_.hold_ms / 1000;
                    const int32_t tenths = (spec_.hold_ms % 1000) / 100;
                    if (tenths > 0) {
                        kernel::util::k_snprintf(hint, sizeof(hint), "HOLD %ld.%lds",
                                                 static_cast<long>(secs), static_cast<long>(tenths));
                    } else {
                        kernel::util::k_snprintf(hint, sizeof(hint), "HOLD %lds",
                                                 static_cast<long>(secs));
                    }
                    const int32_t hw = static_cast<int32_t>(strlen(hint) * 8u);
                    const int32_t hx = x_ + static_cast<int32_t>(width_) / 2 - hw / 2;
                    fb.draw_text_clipped(hx, bar_y - 22, x_ + 6, y_ + 6,
                                         width_ - 12, height_ - 12,
                                         hint, Color(0xFD, 0xE6, 0x8A), Color(0, 0, 0, 0), 1, false);
                }
            } else {
                // Live elapsed-hold progress fill while operator holds the button.
                fb.fill_rect(bar_x, bar_y, bar_w, 6, Color(0x1E, 0x29, 0x3B));
                uint32_t fill_w = bar_w / 4u;
                if (auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr) {
                    const uint64_t elapsed_ns = timer->get_system_time_ns() - hold_start_ns_;
                    const uint64_t need_ns = static_cast<uint64_t>(spec_.hold_ms) * 1'000'000ULL;
                    fill_w = elapsed_ns >= need_ns
                        ? bar_w
                        : static_cast<uint32_t>((elapsed_ns * bar_w) / need_ns);
                }
                if (fill_w > 0) {
                    const Color prog_col = (fill_w >= bar_w) ? Color(0x22, 0xC5, 0x5E) : Color(0xFE, 0xF3, 0xC7);
                    fb.fill_rect(bar_x, bar_y, fill_w, 6, prog_col);
                }
            }
        }

        const Align align = spec_.align_explicit ? spec_.align : Align::Center;
        const int32_t text_w = static_cast<int32_t>(strlen(label) * 8U * scale);
        const int32_t text_h = static_cast<int32_t>(16U * scale);
        int32_t lx = x_ + static_cast<int32_t>(width_) / 2 - text_w / 2;
        if (align == Align::Left) lx = x_ + 16;
        else if (align == Align::Right) lx = x_ + static_cast<int32_t>(width_) - text_w - 16;
        if (lx < x_ + 6) lx = x_ + 6;
        const int32_t ly = y_ + static_cast<int32_t>(height_) / 2 - text_h / 2;
        const Color text_fg = (is_tab_like && is_active) ? Color(0xF0, 0xF9, 0xFF) : fg_;
        fb.draw_text_clipped(lx, ly, x_ + 4, y_ + 4,
                             width_ > 8 ? width_ - 8 : width_,
                             height_ > 8 ? height_ - 8 : height_,
                             label, text_fg, Color(0, 0, 0, 0), scale, false);

        if (is_focused(this) && width_ > 12 && height_ > 12) {
            fb.draw_rounded_rect(x_ + 4, y_ + 4, width_ - 8, height_ - 8,
                                 radius > 2 ? radius - 2 : 2u, Color(250, 204, 21), 2);
        }
    }

    bool on_event(const UIEvent& event) override {
        if (event.type == kernel::ui::EventType::TouchDown && contains(event.touch.x, event.touch.y)) {
            set_focus_widget(this);
            // D18: start the hold timer (any button — only matters if
            // spec_.hold_ms > 0). Use the platform timer if available;
            // boot-time touches before the timer is up are treated as
            // instant taps (hold_ms 0).
            if (auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr) {
                hold_start_ns_ = timer->get_system_time_ns();
            } else {
                hold_start_ns_ = 0;
            }
            press_fired_ = act_on_press(0);
            mark_dirty();
        }
        if (event.type == kernel::ui::EventType::TouchUp && press_fired_) {
            // Done at the press; the release must not act a second time.
            press_fired_ = false;
            hold_start_ns_ = 0;
            mark_dirty();
            return kernel::ui::Button::on_event(event);
        }
        if (event.type == kernel::ui::EventType::TouchMove && hold_start_ns_ != 0 &&
            !contains(event.touch.x, event.touch.y)) {
            // Slid off the button mid-hold — cancel.
            hold_start_ns_ = 0;
            mark_dirty();
        }
        const bool handled = kernel::ui::Button::on_event(event);
        if (handled && event.type == kernel::ui::EventType::TouchUp && contains(event.touch.x, event.touch.y)) {
            trace_click_delivery("[ui-click] widget=%s touch=(%ld,%ld)\n",
                                 spec_.id, nullptr,
                                 static_cast<long>(event.touch.x),
                                 static_cast<long>(event.touch.y));
            // D18: suppress the action if the operator released before
            // the configured hold_ms elapsed. zero hold_ms keeps the
            // single-tap behaviour unchanged.
            bool fire = true;
            uint64_t elapsed_ns = 0;
            auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
            if (hold_start_ns_ != 0 && timer) {
                elapsed_ns = timer->get_system_time_ns() - hold_start_ns_;
            }
            if (spec_.hold_ms > 0) {
                const uint64_t need_ns = static_cast<uint64_t>(spec_.hold_ms) * 1'000'000ULL;
                if (elapsed_ns < need_ns) fire = false;
            }
            hold_start_ns_ = 0;
            mark_dirty();
            if (fire) {
                // C12: 200 ms post-click flash.
                if (timer) flash_deadline_ns_ = timer->get_system_time_ns() + 200'000'000ULL;
                // D15: long-press routes to event=long_press when the hold
                // lasted ≥ 500 ms but didn't trip the D18 hold_ms gate.
                // Fires INSTEAD of (not in addition to) the click. Falls
                // back to Click when no long_press action is registered.
                const bool long_pressed = elapsed_ns >= 500'000'000ULL && spec_.hold_ms == 0;
                const char* target = nullptr;
                if (long_pressed) {
                    target = action_target_for_widget(spec_.id, BuilderEvent::LongPress, spec_.action);
                }
                if (!target) {
                    target = action_target_for_widget(spec_.id, BuilderEvent::Click, spec_.action);
                }
                if (target) run_action_target(target);
            }
        } else if (event.type == kernel::ui::EventType::TouchUp) {
            // Release outside the button cancels the hold visualisation.
            if (hold_start_ns_ != 0) { hold_start_ns_ = 0; mark_dirty(); }
        } else if (event.type == kernel::ui::EventType::KeyDown && is_focused(this) &&
                   (event.key.keycode == '\r' || event.key.keycode == ' ')) {
            if (act_on_press(event.key.keycode)) return true;
            // Keyboard "click". A hold_ms button (CONFIRM RESTART, E-STOP)
            // needs Enter/Space held for hold_ms, as a touch does; the
            // keyboard used to bypass the gate, so one stray Enter on a
            // focused CONFIRM RESTART restarted the program.
            if (spec_.hold_ms > 0) {
                auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
                if (timer && key_hold_ == 0) {
                    hold_start_ns_ = timer->get_system_time_ns();
                    key_hold_ = event.key.keycode;
                    mark_dirty();
                }
                return true;
            }
            if (const char* target = action_target_for_widget(spec_.id, BuilderEvent::Click, spec_.action)) {
                run_action_target(target);
            }
            return true;
        } else if (event.type == kernel::ui::EventType::KeyUp && key_hold_ != 0 &&
                   event.key.keycode == key_hold_) {
            auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
            const bool held = hold_start_ns_ != 0 && timer && is_focused(this) &&
                timer->get_system_time_ns() - hold_start_ns_ >=
                    static_cast<uint64_t>(spec_.hold_ms) * 1'000'000ULL;
            hold_start_ns_ = 0;
            key_hold_ = 0;
            mark_dirty();
            if (held) {
                if (timer) flash_deadline_ns_ = timer->get_system_time_ns() + 200'000'000ULL;
                if (const char* target = action_target_for_widget(spec_.id, BuilderEvent::Click, spec_.action)) {
                    run_action_target(target);
                }
            }
            return true;
        }
        return handled;
    }

private:
    // Stops and jogs act when the button goes down. Returns true if this
    // press was one of them. `key` is the keycode pressed, 0 for a touch.
    bool act_on_press(uint32_t key) {
        const char* target = action_target_for_widget(spec_.id, BuilderEvent::Click, spec_.action);
        if (is_jog_hold_target(target)) {
            begin_held_jog(this, target, key);
        } else if (is_stop_target(target)) {
            run_action_target(target);
        } else if (target && strcmp(target, "demo:hold") == 0) {
            // Already in hold: this is a RESUME, which waits for the release.
            if (!kernel::ui::operator_api::engage_hold()) return false;
            snapcache::invalidate();
        } else {
            return false;
        }
        if (auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr) {
            flash_deadline_ns_ = timer->get_system_time_ns() + 200'000'000ULL;
        }
        mark_dirty();
        return true;
    }

    WidgetSpec spec_;
    Color base_bg_;
    Color dim_bg_;
    Color bright_bg_;
    Color fg_;
    BindKind active_bind_ = BindKind::None;
    int32_t active_value_ = 0;
    BindKind bind_ = BindKind::None;
    // Bind-change cache (see poll_bind_dirty).
    char    last_label_[MAX_FIELD_LEN]{};
    int8_t  last_active_match_ = -1;
    int8_t  last_goto_self_ = -1;
    // D18: hold-to-confirm timer. 0 means "not currently held". Set on
    // TouchDown inside the button, cleared on TouchUp / TouchMove-off /
    // boot. Compared against spec_.hold_ms at release.
    uint64_t hold_start_ns_ = 0;
    // This touch already acted at the press (see act_on_press).
    bool press_fired_ = false;
    // Keycode ('\r' / ' ') holding a keyboard hold-to-confirm; 0 = none.
    uint32_t key_hold_ = 0;
    // C12: post-click flash deadline (ns since boot). When non-zero the
    // button renders with bright_bg_; poll_bind_dirty clears the field
    // and marks dirty once the deadline passes.
    uint64_t flash_deadline_ns_ = 0;
};

class BuilderPanel final : public Panel {
public:
    explicit BuilderPanel(const WidgetSpec& spec)
        : Panel(spec.x, spec.y,
                spec.w > 0 ? static_cast<uint32_t>(spec.w) : 320U,
                spec.h > 0 ? static_cast<uint32_t>(spec.h) : 240U,
                spec.text[0] ? spec.text : nullptr,
                to_color(spec.bg_color, Color::White()),
                to_color(spec.border_color, Color::Black()),
                to_color(spec.color, Color::Black())),
          panel_bg_(to_color(spec.bg_color, Color::White())),
          panel_border_(to_color(spec.border_color, Color::Black())),
          has_border_(spec.border_color != kTransparent),
          panel_title_(spec.text[0] ? spec.text : nullptr),
          panel_title_fg_(to_color(spec.color, Color::Black())) {}

    void render(Framebuffer& fb) override {
        if (!visible_) return;
        const bool is_full_width = (x_ == 0 && width_ >= kernel::ui::FB_WIDTH);
        const bool is_divider = (height_ <= 6 || width_ <= 6);
        if (is_divider) {
            fb.fill_rect(x_, y_, width_, height_, panel_bg_);
        } else if (is_full_width) {
            fb.fill_rect(x_, y_, width_, height_, panel_bg_);
            if (has_border_ && y_ > 0) {
                // Sleek 1px top hairline + subtle inner sheen on docked bottom bars (nav_root).
                fb.fill_rect(x_, y_, width_, 1, panel_border_);
                if (height_ > 2) {
                    fb.fill_rect(x_, y_ + 1, width_, 1, shift_color(panel_bg_, 8));
                }
            }
        } else {
            const bool is_modal = (height_ >= 1200 && width_ >= 900);
            const uint32_t radius = is_modal ? 10u : ((width_ >= 40 && height_ >= 40) ? 8u : 4u);
            fb.fill_rounded_rect(x_, y_, width_, height_, radius, panel_bg_);
            // Subtle 1px top inner sheen inside elevated card edge for machined depth.
            if (width_ > radius * 2 + 4 && height_ >= 24) {
                fb.fill_rect(x_ + static_cast<int32_t>(radius), y_ + (is_modal ? 2 : 1),
                             width_ - radius * 2, 1, shift_color(panel_bg_, 10));
            }
            if (has_border_) {
                const uint32_t bw = is_modal ? 2u : 1u;
                const Color bcol = is_modal ? Color(0x38, 0xBD, 0xF8) : panel_border_;
                fb.draw_rounded_rect(x_, y_, width_, height_, radius, bcol, bw);
            }
            if (panel_title_ && panel_title_[0]) {
                fb.draw_text_clipped(x_ + 20, y_ + 14, x_ + 12, y_ + 8,
                                     width_ > 24 ? width_ - 24 : width_, 36,
                                     panel_title_, panel_title_fg_, Color(0, 0, 0, 0), 2, false);
            }
        }
        Container::render(fb);
    }

private:
    Color panel_bg_;
    Color panel_border_;
    bool has_border_;
    const char* panel_title_;
    Color panel_title_fg_;
};

class BuilderContainer final : public Container {
public:
    explicit BuilderContainer(const WidgetSpec& spec)
        : Container(spec.x, spec.y,
                    spec.w > 0 ? static_cast<uint32_t>(spec.w) : 240U,
                    spec.h > 0 ? static_cast<uint32_t>(spec.h) : 180U),
          bg_(to_color(spec.bg_color, Color::Black())),
          border_(to_color(spec.border_color, Color::Black())),
          has_bg_(spec.bg_color != kTransparent),
          has_border_(spec.border_color != kTransparent) {}

    void render(Framebuffer& fb) override {
        if (!visible_) return;
        if (has_bg_) fb.fill_rect(x_, y_, width_, height_, bg_);
        if (has_border_) fb.draw_rect(x_, y_, width_, height_, border_, kUiLineWidth);
        Container::render(fb);
    }

private:
    Color bg_;
    Color border_;
    bool has_bg_;
    bool has_border_;
};

class BuilderProgress final : public kernel::ui::ProgressBar {
public:
    explicit BuilderProgress(const WidgetSpec& spec)
        : kernel::ui::ProgressBar(spec.x, spec.y,
                                  spec.w > 0 ? static_cast<uint32_t>(spec.w) : 100U,
                                  spec.h > 0 ? static_cast<uint32_t>(spec.h) : 20U),
          bind_(parse_bind(spec.bind)),
          bar_col_(to_color(spec.color, Color::Green())),
          bg_col_(to_color(spec.bg_color, Color::DarkGray())),
          max_u_(spec.max_val > 0 ? static_cast<uint32_t>(spec.max_val) : 100U),
          val_u_(spec.value > 0 ? static_cast<uint32_t>(spec.value) : 0U) {
        set_max(max_u_);
        set_value(val_u_);
        set_colors(bar_col_, bg_col_);
    }

    void render(Framebuffer& fb) override {
        if (!visible_) return;
        if (bind_ != BindKind::None) {
            int32_t v = bound_numeric_value(bind_);
            if (v < 0) v = 0;
            val_u_ = static_cast<uint32_t>(v);
            set_value(val_u_);
        }
        const uint32_t clamped = val_u_ > max_u_ ? max_u_ : val_u_;
        const uint32_t r = height_ >= 12 ? (height_ / 2u < 8u ? height_ / 2u : 8u) : 3u;
        fb.fill_rounded_rect(x_, y_, width_, height_, r, bg_col_);
        if (width_ > r * 2 + 4 && height_ >= 12) {
            fb.fill_rect(x_ + static_cast<int32_t>(r), y_ + 1, width_ - r * 2, 1, shift_color(bg_col_, -12));
        }
        fb.draw_rounded_rect(x_, y_, width_, height_, r, Color(0x33, 0x41, 0x55), 1);
        const uint32_t fill_w = max_u_ > 0 ? (clamped * width_) / max_u_ : 0u;
        if (fill_w >= 4) {
            fb.fill_rounded_rect_vgrad(x_, y_, fill_w, height_, r,
                                       shift_color(bar_col_, 18), shift_color(bar_col_, -14));
            if (fill_w > r * 2 + 4 && height_ >= 14) {
                fb.fill_rect(x_ + static_cast<int32_t>(r), y_ + 1,
                             fill_w - r * 2, 1, shift_color(bar_col_, 34));
            }
        } else if (fill_w > 0) {
            fb.fill_rect(x_, y_, fill_w, height_, bar_col_);
        }
    }

    void poll_bind_dirty() override {
        if (bind_ == BindKind::None) return;
        const int32_t v = bound_numeric_value(bind_);
        if (v != last_value_) {
            last_value_ = v;
            mark_dirty();
        }
    }

private:
    BindKind bind_;
    Color bar_col_;
    Color bg_col_;
    uint32_t max_u_;
    uint32_t val_u_;
    int32_t last_value_ = -2147483647 - 1;
};

class BuilderGraph final : public kernel::ui::BarGraph {
public:
    explicit BuilderGraph(const WidgetSpec& spec)
        : kernel::ui::BarGraph(spec.x, spec.y,
                               spec.w > 0 ? static_cast<uint32_t>(spec.w) : 240U,
                               spec.h > 0 ? static_cast<uint32_t>(spec.h) : 120U,
                               4U),
          bind_(parse_bind(spec.bind)) {
        set_max(spec.max_val > 0 ? static_cast<uint32_t>(spec.max_val) : 10000U);
    }

    void render(Framebuffer& fb) override {
        if (bind_ == BindKind::None || bind_ == BindKind::AxisX || bind_ == BindKind::AxisY ||
            bind_ == BindKind::AxisZ || bind_ == BindKind::AxisB || bind_ == BindKind::AxisC) {
            const auto snap = cached_machine_snapshot();
            set_value(0, snap.axis_pos[0] < 0 ? -snap.axis_pos[0] : snap.axis_pos[0]);
            set_value(1, snap.axis_pos[1] < 0 ? -snap.axis_pos[1] : snap.axis_pos[1]);
            set_value(2, snap.axis_pos[2] < 0 ? -snap.axis_pos[2] : snap.axis_pos[2]);
            set_value(3, snap.axis_pos[3] < 0 ? -snap.axis_pos[3] : snap.axis_pos[3]);
        } else {
            const int32_t v = bound_numeric_value(bind_);
            set_value(0, v < 0 ? -v : v);
            set_value(1, 0);
            set_value(2, 0);
            set_value(3, 0);
        }
        kernel::ui::BarGraph::render(fb);
    }

    void poll_bind_dirty() override {
        if (bind_ == BindKind::None) return;
        // For axis-bound bar graphs we track the snapshot's 4-axis vector;
        // for any single-bind graph we track the numeric value.
        if (bind_ == BindKind::AxisX || bind_ == BindKind::AxisY ||
            bind_ == BindKind::AxisZ || bind_ == BindKind::AxisB || bind_ == BindKind::AxisC) {
            const auto snap = cached_machine_snapshot();
            int32_t v[4] = {snap.axis_pos[0], snap.axis_pos[1], snap.axis_pos[2], snap.axis_pos[3]};
            for (int i = 0; i < 4; ++i) {
                if (v[i] != last_values_[i]) {
                    for (int j = 0; j < 4; ++j) last_values_[j] = v[j];
                    mark_dirty();
                    return;
                }
            }
        } else {
            const int32_t v = bound_numeric_value(bind_);
            if (v != last_values_[0]) {
                last_values_[0] = v;
                mark_dirty();
            }
        }
    }

private:
    BindKind bind_;
    int32_t  last_values_[4] = {-2147483647 - 1, -2147483647 - 1,
                                -2147483647 - 1, -2147483647 - 1};
};

// A chart of the calibration with a ball: bind=axes5:curve:<n> or axes5:space.
class BuilderAxesChart final : public Widget {
public:
    explicit BuilderAxesChart(const WidgetSpec& spec)
        : Widget(spec.x, spec.y, spec.w > 0 ? static_cast<uint32_t>(spec.w) : 480U, spec.h > 0 ? static_cast<uint32_t>(spec.h) : 220U),
          chart_(kernel::ui::axes_page::chart(axes5_bind(parse_bind(spec.bind)))) {}
    static bool wants(const WidgetSpec& spec) {
        const int at = axes5_bind(parse_bind(spec.bind));
        return at >= 0 && kernel::ui::axes_page::chart(at) >= 0;
    }
    void render(Framebuffer& fb) override {
        drawn_ = kernel::ui::axes_page::changes();
        kernel::ui::axes_page::draw(fb, chart_, x_, y_, width_, height_);
    }
    void poll_bind_dirty() override { if (kernel::ui::axes_page::changes() != drawn_) mark_dirty(); }

private:
    int chart_;
    uint32_t drawn_ = 0;
};

// The last hour of the spindle: bind=health:chart:<n>.
class BuilderHealthChart final : public Widget {
public:
    explicit BuilderHealthChart(const WidgetSpec& spec)
        : Widget(spec.x, spec.y, spec.w > 0 ? static_cast<uint32_t>(spec.w) : 480U, spec.h > 0 ? static_cast<uint32_t>(spec.h) : 220U), chart_(of(spec)) {}
    static bool wants(const WidgetSpec& spec) { return of(spec) >= 0; }
    void render(Framebuffer& fb) override {
        drawn_ = kernel::ui::spindle_page::changes();
        kernel::ui::spindle_page::draw(fb, chart_, x_, y_, width_, height_);
    }
    void poll_bind_dirty() override { if (kernel::ui::spindle_page::changes() != drawn_) mark_dirty(); }

private:
    static int of(const WidgetSpec& spec) {
        const int at = health_bind(parse_bind(spec.bind));
        return at >= 0 ? kernel::ui::spindle_page::chart(at) : -1;
    }
    int chart_;
    uint32_t drawn_ = 0;
};

class BuilderSlider final : public Widget {
public:
    explicit BuilderSlider(const WidgetSpec& spec)
        : Widget(spec.x, spec.y,
                 spec.w > 0 ? static_cast<uint32_t>(spec.w) : 180U,
                 spec.h > 0 ? static_cast<uint32_t>(spec.h) : 32U),
          spec_(spec),
          min_(spec.min_val),
          max_(spec.max_val > spec.min_val ? spec.max_val : spec.min_val + 100.0f),
          bind_(parse_bind(spec.bind)),
          value_(static_cast<int32_t>(spec.value)),
          hovered_(false),
          dragging_(false) {}

    void render(Framebuffer& fb) override {
        const Color track_bg = to_color(spec_.bg_color, Color(30, 41, 59));
        const Color fg = to_color(spec_.color, Color(14, 165, 233));
        if (!dragging_ && bind_ != BindKind::None) value_ = bound_numeric_value(bind_);
        // Clear full slider bounds into a dark pill well so knob motion never
        // leaves ghost trails on partial repaints.
        fb.fill_rounded_rect(x_, y_, width_, height_, 6, Color(0x0D, 0x15, 0x26));
        const uint32_t track_h = 10u;
        const int32_t track_y = y_ + static_cast<int32_t>((height_ > track_h ? height_ - track_h : 0u) / 2u);
        const int32_t pad = 10;
        const uint32_t track_w = width_ > static_cast<uint32_t>(pad * 2) ? width_ - static_cast<uint32_t>(pad * 2) : width_;
        fb.fill_rounded_rect(x_ + pad, track_y, track_w, track_h, 5, track_bg);
        fb.draw_rounded_rect(x_ + pad, track_y, track_w, track_h, 5, Color(0x1E, 0x29, 0x3B), 1);
        float ratio = (max_ > min_) ? ((static_cast<float>(value_) - min_) / (max_ - min_)) : 0.0f;
        if (ratio < 0.0f) ratio = 0.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        const uint32_t knob_w = 22u;
        const uint32_t knob_h = height_ > 8u ? height_ - 8u : height_;
        const int32_t knob_y = y_ + static_cast<int32_t>((height_ - knob_h) / 2u);
        const uint32_t travel = track_w > knob_w ? track_w - knob_w : 0u;
        const int32_t knob_x = x_ + pad + static_cast<int32_t>(ratio * static_cast<float>(travel));
        const uint32_t fill_w = static_cast<uint32_t>((knob_x - (x_ + pad)) + static_cast<int32_t>(knob_w / 2u));
        if (fill_w >= 4u) {
            fb.fill_rounded_rect_vgrad(x_ + pad, track_y, fill_w <= track_w ? fill_w : track_w, track_h, 5,
                                       shift_color(fg, 16), shift_color(fg, -14));
        }
        const Color knob = hovered_ && !dragging_ ? shift_color(fg, 28) : fg;
        fb.fill_rounded_rect_vgrad(knob_x, knob_y, knob_w, knob_h, 6,
                                   shift_color(knob, 22), shift_color(knob, -18));
        fb.draw_rounded_rect(knob_x, knob_y, knob_w, knob_h, 6, Color(0xF8, 0xFA, 0xFC), 1);
        if (knob_h > 14u) {
            fb.fill_rect(knob_x + static_cast<int32_t>(knob_w / 2u) - 1, knob_y + 7, 2, knob_h - 14u,
                         Color(0xF8, 0xFA, 0xFC));
        }
        if (is_focused(this)) {
            fb.draw_rounded_rect(x_ + 1, y_ + 1, width_ - 2, height_ - 2, 6, Color(250, 204, 21), 2);
        }
    }

    bool on_event(const UIEvent& event) override {
        if (event.type == kernel::ui::EventType::TouchDown && contains(event.touch.x, event.touch.y)) {
            set_focus_widget(this);
            dragging_ = true;
            hovered_ = true;
            update_from_x(event.touch.x);
            return true;
        }
        if (event.type == kernel::ui::EventType::TouchMove) {
            const bool next_hovered = contains(event.touch.x, event.touch.y);
            if (hovered_ != next_hovered) {
                hovered_ = next_hovered;
                mark_dirty();
            }
        }
        if (event.type == kernel::ui::EventType::TouchMove && dragging_) {
            update_from_x(event.touch.x);
            return true;
        }
        if (event.type == kernel::ui::EventType::TouchUp && dragging_) {
            dragging_ = false;
            hovered_ = contains(event.touch.x, event.touch.y);
            update_from_x(event.touch.x);
            return true;
        }
        if (event.type == kernel::ui::EventType::KeyDown && is_focused(this)) {
            if (event.key.keycode == 'a' || event.key.keycode == '[' || event.key.keycode == 0x1002U) {
                value_ -= 1;
                if (value_ < min_) value_ = static_cast<int32_t>(min_);
                mark_dirty();
                return true;
            }
            if (event.key.keycode == 'd' || event.key.keycode == ']' || event.key.keycode == 0x1003U) {
                value_ += 1;
                if (value_ > max_) value_ = static_cast<int32_t>(max_);
                mark_dirty();
                return true;
            }
        }
        return false;
    }

    void poll_bind_dirty() override {
        // Sliders being dragged manage their own dirty via update_from_x.
        // For a settled slider with a live bind, mark dirty only when the
        // bound value changes — feed/spindle overrides set from the CLI or
        // a peer override slider on another page.
        if (dragging_ || bind_ == BindKind::None) return;
        const int32_t v = bound_numeric_value(bind_);
        if (v != last_value_) {
            last_value_ = v;
            mark_dirty();
        }
    }

private:
    void update_from_x(int32_t x) {
        float ratio = 0.0f;
        if (width_ > 0) ratio = static_cast<float>(x - x_) / static_cast<float>(width_);
        if (ratio < 0.0f) ratio = 0.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        value_ = static_cast<int32_t>(min_ + (max_ - min_) * ratio);
        if (bind_ == BindKind::Feed) kernel::ui::operator_api::set_feed_override(value_);
        if (bind_ == BindKind::SpindleOverride) kernel::ui::operator_api::set_spindle_override(value_);
        mark_dirty();
        if (const char* target = action_target_for_widget(spec_.id, BuilderEvent::Change, spec_.action)) {
            run_action_target(target);
        }
    }

    WidgetSpec spec_;
    float min_;
    float max_;
    BindKind bind_;
    int32_t value_;
    bool hovered_;
    bool dragging_;
    int32_t last_value_ = -2147483647 - 1;
};

class BuilderInput final : public Widget {
public:
    explicit BuilderInput(const WidgetSpec& spec)
        : Widget(spec.x, spec.y,
                 spec.w > 0 ? static_cast<uint32_t>(spec.w) : 220U,
                 spec.h > 0 ? static_cast<uint32_t>(spec.h) : 44U),
          spec_(spec),
          bind_(parse_bind(spec.bind)),
          focused_(false) {
        copy_field(buffer_, sizeof(buffer_), spec.text, strlen(spec.text));
    }

    // C13: preserve the operator's unsubmitted typed text across focus
    // loss. The previous behaviour clobbered buffer_ with the bind value
    // on every render where !focused_, so a brief tap elsewhere wiped
    // the digits the operator had been keying in. edit_buffer_ shadows
    // buffer_ while the operator types; on focus loss the live bind
    // value renders again BUT edit_buffer_ stays — refocusing the
    // widget restores the typed text and the operator can finish the
    // commit. Successful commit (Enter) clears edit_buffer_.
    void stash_edit() {
        if (edit_dirty_) return;  // already stashed
        copy_field(edit_buffer_, sizeof(edit_buffer_), buffer_, strlen(buffer_));
        edit_dirty_ = true;
    }
    void restore_edit() {
        if (!edit_dirty_) return;
        copy_field(buffer_, sizeof(buffer_), edit_buffer_, strlen(edit_buffer_));
    }
    void clear_edit() {
        edit_buffer_[0] = '\0';
        edit_dirty_ = false;
    }

    // Editing starts on a tap OR on the first key after keyboard (Tab)
    // focus; before, Tab focus never set focused_, so render() overwrote
    // every typed character with the bound value. A resumed stash keeps
    // appending; otherwise the first character typed replaces the shown
    // value (typing 5 into "0.000" used to give "0.0005").
    void begin_edit() {
        if (focused_) return;
        focused_ = true;
        if (edit_dirty_) {
            restore_edit();
            typed_ = true;
            fresh_ = false;
        } else {
            typed_ = false;
            fresh_ = true;
        }
    }
    // Only a buffer the operator actually typed into is stashed (amber
    // "pending edit" border); tapping in and out used to flag one anyway.
    void end_edit() {
        if (!focused_) return;
        if (typed_) stash_edit();
        focused_ = false;
        typed_ = false;
        fresh_ = false;
    }
    void take_fresh() {
        if (fresh_) buffer_[0] = '\0';
        fresh_ = false;
        typed_ = true;
    }

    void tick_feedback() {
        if (feedback_ticks_ > 0) {
            --feedback_ticks_;
            mark_dirty();
        }
    }

    void poll_bind_dirty() override {
        // While focused, the buffer holds operator-typed text — value
        // changes from the bind source don't apply (the operator's edit
        // wins until commit/blur). Once unfocused, the bind value flows
        // back in via the render() refresh. Detect changes here so the
        // mark_dirty happens before render and we don't repaint when
        // nothing changed.
        if (focused_ && !is_focused(this)) {
            // Keyboard focus moved on (Tab / arrow) mid-edit.
            end_edit();
            mark_dirty();
        }
        if (focused_ || bind_ == BindKind::None) return;
        char fresh[MAX_FIELD_LEN] = {};
        format_bind_value(bind_, fresh, sizeof(fresh), "");
        if (kernel::util::kstrcmp(fresh, buffer_) != 0) {
            // Render() will re-format into buffer_ from the bind; we only
            // need the dirty signal.
            mark_dirty();
        }
    }

    void render(Framebuffer& fb) override {
        // C13: while unfocused, the displayed text is always the live bind
        // value — the operator can compare their pending edit (signalled
        // by the amber border) against the current bound state. Refocusing
        // swaps edit_buffer_ back into buffer_ via restore_edit().
        if (!focused_ && bind_ != BindKind::None) {
            format_bind_value(bind_, buffer_, sizeof(buffer_), "");
        }
        const Color bg = focused_ ? to_color(spec_.bg_color, Color(15, 23, 42)) : to_color(spec_.bg_color, Color(15, 23, 42));
        Color border = focused_ ? Color(56, 189, 248)
                                : (hovered_ ? Color(96, 165, 250) : to_color(spec_.border_color, Color(51, 65, 85)));
        if (!focused_ && edit_dirty_) {
            border = Color(245, 158, 11);
        }
        if (feedback_ticks_ > 0) {
            border = feedback_ok_ ? Color(34, 197, 94) : Color(239, 68, 68);
        }
        const Color fg = to_color(spec_.color, Color(248, 250, 252));
        const uint32_t radius = height_ >= 32 ? 6u : 4u;
        fb.fill_rounded_rect(x_, y_, width_, height_, radius, bg);
        // Recessed 1px top inner shadow inside editable field well.
        if (width_ > radius * 2 + 4 && height_ >= 24) {
            fb.fill_rect(x_ + static_cast<int32_t>(radius), y_ + (focused_ ? 2 : 1),
                         width_ - radius * 2, 1, Color(0x05, 0x08, 0x11));
        }
        fb.draw_rounded_rect(x_, y_, width_, height_, radius, border, focused_ ? 2u : 1u);
        const char* shown = buffer_[0] ? buffer_ : spec_.text;
        const uint32_t scale = effective_text_scale(spec_.text_scale > 1 ? spec_.text_scale : (height_ >= 56 ? 2u : 1u));
        const int32_t glyph_h = static_cast<int32_t>(16u * scale);
        const int32_t ty = static_cast<int32_t>(height_) > glyph_h
            ? y_ + (static_cast<int32_t>(height_) - glyph_h) / 2
            : y_ + 2;
        const uint32_t tw = fb.draw_text_clipped(
            x_ + 14, ty, x_ + 4, y_ + 2,
            width_ > 8 ? width_ - 8 : width_,
            height_ > 4 ? height_ - 4 : height_,
            shown, fg, Color(0, 0, 0, 0), scale, false);
        if (focused_) {
            const int32_t caret_x = x_ + 16 + static_cast<int32_t>(tw);
            if (caret_x + 3 < x_ + static_cast<int32_t>(width_) - 6) {
                fb.fill_rect(caret_x, ty, 3, static_cast<uint32_t>(glyph_h), Color(56, 189, 248));
            }
            const char* helper = helper_text_for_bind(bind_);
            if (helper && *helper && height_ >= 64) {
                fb.draw_text_clipped(x_ + 12, y_ + static_cast<int32_t>(height_) - 18,
                                     x_ + 6, y_ + 2, width_ - 12, height_ - 4,
                                     helper, Color(148, 163, 184), Color(0, 0, 0, 0), 1, false);
            }
        }
        // Clean single focus ring: cyan 2px border while actively editing,
        // amber/yellow Tab-focus ring only when keyboard-focused and not editing.
        if (!focused_ && is_focused(this) && width_ > 12 && height_ > 12) {
            fb.draw_rounded_rect(x_ + 3, y_ + 3, width_ - 6, height_ - 6,
                                 radius > 2 ? radius - 2 : 2u, Color(250, 204, 21), 2);
        }
    }

    bool on_event(const UIEvent& event) override {
        if (event.type == kernel::ui::EventType::TouchDown) {
            const bool inside = contains(event.touch.x, event.touch.y);
            hovered_ = inside;
            if (inside) {
                set_focus_widget(this);
                // C13: re-focus restores any pending edit so the operator
                // can resume the entry they were partway through.
                begin_edit();
            } else {
                // C13: losing focus without a commit (Enter) stashes the
                // typed buffer so the next render's bind-refresh doesn't
                // wipe it.
                end_edit();
            }
            mark_dirty();
            return inside;
        }
        if (event.type == kernel::ui::EventType::TouchMove) {
            const bool next_hovered = contains(event.touch.x, event.touch.y);
            if (hovered_ != next_hovered) {
                hovered_ = next_hovered;
                mark_dirty();
            }
        }
        if (event.type == kernel::ui::EventType::KeyDown && is_focused(this)) {
            const uint32_t key = event.key.keycode;
            begin_edit();
            size_t len = strlen(buffer_);
            if ((key == 8 || key == 127) && len > 0) {
                fresh_ = false;
                typed_ = true;
                buffer_[len - 1] = '\0';
                if (bind_ == BindKind::MdiInput) cnc::mdi::g_service.set_input(buffer_);
                mark_dirty();
                return true;
            }
            if (key == '\r') {
                bool ok = false;
                if (const char* target = action_target_for_widget(spec_.id, BuilderEvent::Change, spec_.action)) {
                    ok = commit_input_target(target, buffer_, bind_);
                } else {
                    ok = commit_input_target(nullptr, buffer_, bind_);
                }
                feedback_ok_ = ok;
                feedback_ticks_ = kInputFeedbackTicks;
                if (ok && bind_ != BindKind::None) {
                    format_bind_value(bind_, buffer_, sizeof(buffer_), "");
                }
                // C13: a successful commit discards the pending-edit
                // stash — the value is now live in the bind. A failed
                // commit keeps the stash so re-focusing restores the
                // (rejected) edit and the operator can fix it.
                if (ok) clear_edit();
                focused_ = false;
                typed_ = false;
                fresh_ = false;
                mark_dirty();
                return true;
            }
            const bool ip_by_action = spec_.action[0] != '\0' &&
                strncmp(spec_.action, "commit:net:", 11) == 0;
            if (ip_by_action) {
                const char ch = static_cast<char>(key);
                if ((key >= '0' && key <= '9') || ch == '.') {
                    take_fresh();
                    len = strlen(buffer_);
                    if (len + 1 < sizeof(buffer_)) {
                        buffer_[len] = ch;
                        buffer_[len + 1] = '\0';
                        mark_dirty();
                        return true;
                    }
                }
                feedback_ok_ = false;
                feedback_ticks_ = kInputFeedbackTicks / 2;
                mark_dirty();
                return true;
            }
            const bool numeric_by_action = spec_.action[0] != '\0' &&
                (strncmp(spec_.action, "commit:restart", 14) == 0 ||
                 strncmp(spec_.action, "commit:cal:", 11) == 0 ||
                 strncmp(spec_.action, "commit:spindle:", 15) == 0 ||
                 strncmp(spec_.action, "commit:tc:", 10) == 0);
            if (is_numeric_bind(bind_) || numeric_by_action) {
                const char ch = static_cast<char>(key);
                if ((key >= '0' && key <= '9') || ch == '.' || ch == '-' || ch == '+') {
                    take_fresh();
                    len = strlen(buffer_);
                }
                const bool has_dot = contains_char(buffer_, '.');
                const bool has_sign = buffer_[0] == '-' || buffer_[0] == '+';
                if (key >= '0' && key <= '9' && len + 1 < sizeof(buffer_)) {
                    buffer_[len] = ch;
                    buffer_[len + 1] = '\0';
                    mark_dirty();
                    return true;
                }
                if (ch == '.' && !has_dot && len + 1 < sizeof(buffer_)) {
                    buffer_[len] = ch;
                    buffer_[len + 1] = '\0';
                    mark_dirty();
                    return true;
                }
                if ((ch == '-' || ch == '+') && len == 0 && !has_sign && len + 1 < sizeof(buffer_)) {
                    buffer_[len] = ch;
                    buffer_[len + 1] = '\0';
                    mark_dirty();
                    return true;
                }
                feedback_ok_ = false;
                feedback_ticks_ = kInputFeedbackTicks / 2;
                mark_dirty();
                return true;
            }
            if ((bind_ == BindKind::ProgramName || bind_ == BindKind::MdiInput || spec_.action[0] != '\0') &&
                key >= 32 && key <= 126 && len + 1 < sizeof(buffer_)) {
                take_fresh();
                len = strlen(buffer_);
                char c = static_cast<char>(key);
                // G-code words are upper case; the interpreter only matches
                // 'G', 'X', ... so a lower-case MDI line silently did nothing.
                if (bind_ == BindKind::MdiInput && c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
                buffer_[len] = c;
                buffer_[len + 1] = '\0';
                if (bind_ == BindKind::MdiInput) cnc::mdi::g_service.set_input(buffer_);
                mark_dirty();
                return true;
            }
        }
        return false;
    }

private:
    WidgetSpec spec_;
    BindKind bind_;
    char buffer_[MAX_FIELD_LEN]{};
    // C13: stashed operator-typed text that survives focus loss.
    char edit_buffer_[MAX_FIELD_LEN]{};
    bool edit_dirty_ = false;
    bool focused_;
    bool typed_ = false;   // operator changed buffer_ during this edit
    bool fresh_ = false;   // next printable key replaces the shown value
    bool hovered_ = false;
    bool feedback_ok_ = false;
    uint32_t feedback_ticks_ = 0;
};

class BuilderImage final : public Widget {
public:
    // Orbit camera state per widget. Each GLES1 image widget has its own
    // view so operators can frame the Program page's toolpath preview and
    // the Machine View page's live scene differently. The camera orbits the
    // centre of the loaded machine's bounding box; `zoom` scales the
    // distance that just fits that box (1.0 = fit).
    struct Camera {
        float yaw = 0.0f;       // radians around world Z (0 = looking from -Y)
        float pitch = 0.5f;     // radians above the XY plane
        float zoom = 1.0f;      // multiple of the fit-the-machine distance
    };

    explicit BuilderImage(const WidgetSpec& spec)
        : Widget(spec.x, spec.y,
                 spec.w > 0 ? static_cast<uint32_t>(spec.w) : 160U,
                 spec.h > 0 ? static_cast<uint32_t>(spec.h) : 120U),
          spec_(spec) {
        // Clamp the widget's render size to the framebuffer so the pixel
        // strides stay consistent everywhere downstream — a TSV-supplied
        // 60000x60000 image could otherwise index far past the framebuffer.
        if (width_  > kernel::ui::FB_WIDTH)  set_size(kernel::ui::FB_WIDTH,  height_);
        if (height_ > kernel::ui::FB_HEIGHT) set_size(width_, kernel::ui::FB_HEIGHT);
        // Register for view:reset action targeting. Tiny static fan-out;
        // the builder resets g_gles1_widgets[] on every TSV reload via
        // reset_state, so no lifetime concern.
        if (g_gles1_widget_count < kMaxGles1Widgets) {
            g_gles1_widgets[g_gles1_widget_count++] = this;
        }
    }

    static void reset_all_cameras() {
        for (uint32_t i = 0; i < g_gles1_widget_count; ++i) {
            if (g_gles1_widgets[i]) g_gles1_widgets[i]->reset_camera();
        }
    }

    // Called from reset_state() on TSV reload — prior widget instances are
    // discarded along with the widget tree, so the static pointer table must
    // be cleared to avoid dangling refs.
    static void clear_registry() {
        for (uint32_t i = 0; i < kMaxGles1Widgets; ++i) g_gles1_widgets[i] = nullptr;
        g_gles1_widget_count = 0;
    }

    // load_tsv snapshots the registry with the other UI tables so a failed
    // reload can put the previous (still-live) widgets back.
    struct RegistrySave {
        BuilderImage* widgets[8];   // == kMaxGles1Widgets (declared below)
        uint32_t count;
    };
    static RegistrySave save_registry() {
        static_assert(kMaxGles1Widgets == 8, "RegistrySave::widgets size");
        RegistrySave s{};
        for (uint32_t i = 0; i < kMaxGles1Widgets; ++i) s.widgets[i] = g_gles1_widgets[i];
        s.count = g_gles1_widget_count;
        return s;
    }
    static void restore_registry(const RegistrySave& s) {
        for (uint32_t i = 0; i < kMaxGles1Widgets; ++i) g_gles1_widgets[i] = s.widgets[i];
        g_gles1_widget_count = s.count;
    }

    void reset_camera() {
        camera_ = Camera{};
        mark_dirty();
    }

    void poll_bind_dirty() override {
        // GLES1 widgets draw live machine state, but a machine-view render
        // walks the 5-axis STL mesh set (a few ms on TCG, `kin` reports it) and
        // re-rendering on every 100 ms UI tick burned core 0 with the machine
        // idle. Re-render when
        // the inputs the scene reads change (axis positions, pose overrides,
        // view toggles, program preview), plus a 1 s heartbeat for rarer
        // ones (toolpod stations, probe registry). Camera moves and pose
        // overrides mark_dirty() directly. Static images never repaint.
        if (kernel::util::kstrncmp(spec_.text, "gles1:", 6) != 0) return;
        uint32_t sig = 2166136261u;
        auto mix = [&](uint32_t v) { sig = (sig ^ v) * 16777619u; };
        for (size_t i = 0; i < motion::MAX_AXES; ++i) {
            mix(static_cast<uint32_t>(motion::g_motion.axis(i).actual_pos.load(std::memory_order_relaxed)));
        }
        mix(g_scene_generation);
        const auto snap = cached_machine_snapshot();
        mix((snap.view_toolpath ? 1u : 0u) | (snap.view_toolpods ? 2u : 0u));
        for (size_t ch = 0; ch < cnc::programs::MAX_CHANNELS; ++ch) {
            const gles1::Vec3f* pts = nullptr;
            mix(static_cast<uint32_t>(kernel::ui::operator_api::selected_program_preview(ch, pts)));
            mix(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pts)));
        }
        if (sig != last_scene_sig_ || ++ticks_since_render_ >= 10) {
            last_scene_sig_ = sig;
            ticks_since_render_ = 0;
            mark_dirty();
        }
    }

    void render(Framebuffer& fb) override {
        if (strncmp(spec_.text, "gles1:", 6) == 0) {
            render_gles_preview(fb);
            return;
        }

        const Color bg = to_color(spec_.bg_color, Color(40, 40, 40));
        const Color fg = to_color(spec_.color, Color::White());
        const Color border = hovered_ ? Color(255, 255, 255) : to_color(spec_.border_color, Color::LightGray());
        fb.fill_rect(x_, y_, width_, height_, bg);
        fb.draw_rect(x_, y_, width_, height_, border, kUiLineWidth);
        fb.draw_line(x_, y_, x_ + static_cast<int32_t>(width_), y_ + static_cast<int32_t>(height_), border);
        fb.draw_line(x_ + static_cast<int32_t>(width_), y_, x_, y_ + static_cast<int32_t>(height_), border);
        fb.draw_text(x_ + 8, y_ + static_cast<int32_t>(height_ / 2) - 8,
                     spec_.text[0] ? spec_.text : "image", fg, bg);
    }

    bool on_event(const UIEvent& event) override {
        const bool is_gles = strncmp(spec_.text, "gles1:", 6) == 0;
        if (event.type == kernel::ui::EventType::TouchDown &&
            contains(event.touch.x, event.touch.y)) {
            if (is_gles) {
                dragging_ = true;
                drag_x_ = event.touch.x;
                drag_y_ = event.touch.y;
                return true;
            }
        }
        if (event.type == kernel::ui::EventType::TouchUp && dragging_) {
            dragging_ = false;
            return true;
        }
        if (event.type == kernel::ui::EventType::TouchMove) {
            if (dragging_ && is_gles) {
                // Drag maps pixels to radians. ~200 px across the widget ~= 2π,
                // so 0.01 rad/px gives a full orbit in a single screen-wide
                // swipe — tuned for the 1040-wide machine_view viewport.
                const float dx = static_cast<float>(event.touch.x - drag_x_) * 0.008f;
                const float dy = static_cast<float>(event.touch.y - drag_y_) * 0.008f;
                camera_.yaw += dx;
                camera_.pitch += dy;
                // Clamp pitch just shy of poles to avoid gimbal flip in the
                // look-at matrix.
                const float kLimit = 1.553f;  // ~89°
                if (camera_.pitch > kLimit) camera_.pitch = kLimit;
                if (camera_.pitch < -kLimit) camera_.pitch = -kLimit;
                drag_x_ = event.touch.x;
                drag_y_ = event.touch.y;
                mark_dirty();
                return true;
            }
            const bool next_hovered = contains(event.touch.x, event.touch.y);
            if (hovered_ != next_hovered) {
                hovered_ = next_hovered;
                mark_dirty();
            }
        }
        // Keyboard zoom only when focused elsewhere isn't meaningful here;
        // handle +/- globally via the BuilderRoot for simplicity — see the
        // root key dispatcher.
        return false;
    }

    // Exposed so BuilderRoot (which owns keyboard focus) can nudge zoom on
    // the most-recently-interacted widget. Simpler than plumbing focus into
    // the GLES1 image widget itself.
    static void zoom_all(float factor) {
        for (uint32_t i = 0; i < g_gles1_widget_count; ++i) {
            if (!g_gles1_widgets[i]) continue;
            auto& c = g_gles1_widgets[i]->camera_;
            c.zoom *= factor;
            if (c.zoom < 0.1f) c.zoom = 0.1f;
            if (c.zoom > 10.0f) c.zoom = 10.0f;
            g_gles1_widgets[i]->mark_dirty();
        }
    }

    static void set_shade_mode(uint8_t mode) {
        const uint8_t clamped = mode <= static_cast<uint8_t>(ShadeMode::Wireframe) ? mode : 0u;
        g_shade_mode = static_cast<ShadeMode>(clamped);
        mark_all_dirty();
    }

    static uint8_t shade_mode() {
        return static_cast<uint8_t>(g_shade_mode);
    }

    static void cycle_shade_mode() {
        const uint8_t next = static_cast<uint8_t>((static_cast<uint8_t>(g_shade_mode) + 1u) % 3u);
        set_shade_mode(next);
    }

private:
    static constexpr uint32_t kMaxGles1Widgets = 8;
    static BuilderImage* g_gles1_widgets[kMaxGles1Widgets];
    static uint32_t g_gles1_widget_count;
    // Bumped whenever non-motion scene inputs change (pose overrides, shade mode).
    static uint32_t g_scene_generation;
    // Machine-view render stats for `kin` and viewport HUD (count, last wall time).
    static uint32_t g_render_count;
    static uint32_t g_last_render_us;
    static ShadeMode g_shade_mode;

    static machine::MachineModel& machine_model() {
        alignas(machine::MachineModel) static unsigned char storage[sizeof(machine::MachineModel)];
        static bool constructed = false;
        if (!constructed) {
            new (storage) machine::MachineModel{};
            constructed = true;
        }
        return *reinterpret_cast<machine::MachineModel*>(storage);
    }

    struct SimState {
        kinematic::KinematicChain chain{};
        kinematic::MachineType type = kinematic::MachineType::Custom;
        bool loaded = false;
        // World-space bounds of the machine at load time (mm), for framing
        // and studio floor grid placement.
        gles1::Vec3f center{0.0f, 0.0f, 0.0f};
        float radius = 500.0f;
        float floor_z = -500.0f;
        float floor_extent = 1200.0f;
        kinematic::ToolFrames frames{};
        // Pose-preview overrides by link name (see machine_view_set_override).
        struct Override { char link[16]; float value; };
        Override overrides[kinematic::MAX_AXES]{};
        size_t override_count = 0;
    };

    static SimState& sim_state() {
        alignas(SimState) static unsigned char storage[sizeof(SimState)];
        static bool constructed = false;
        if (!constructed) {
            new (storage) SimState{};
            constructed = true;
        }
        return *reinterpret_cast<SimState*>(storage);
    }

    static gles1::Renderer& preview_renderer() {
        alignas(gles1::Renderer) static unsigned char storage[sizeof(gles1::Renderer)];
        static bool constructed = false;
        if (!constructed) {
            new (storage) gles1::Renderer{};
            constructed = true;
        }
        return *reinterpret_cast<gles1::Renderer*>(storage);
    }

    gles1::FramebufferView bind_view(Framebuffer& fb) const {
        gles1::FramebufferView v{};
        // Clamp the view rectangle to the framebuffer. The gles1 renderer only
        // clips against v.width/v.height, not the real FB, so a widget whose
        // TSV-sourced x/y/w/h reach past the framebuffer (or a negative origin
        // that wraps when cast to unsigned) would write hundreds of KB outside
        // g_framebuffer_pixels. A fully off-screen or negative-origin widget
        // collapses to an empty view so nothing is drawn.
        if (x_ < 0 || y_ < 0 ||
            x_ >= static_cast<int32_t>(kernel::ui::FB_WIDTH) ||
            y_ >= static_cast<int32_t>(kernel::ui::FB_HEIGHT)) {
            return v;  // pixels=null, width=height=0
        }
        const uint32_t ox = static_cast<uint32_t>(x_);
        const uint32_t oy = static_cast<uint32_t>(y_);
        const uint32_t max_w = kernel::ui::FB_WIDTH  - ox;
        const uint32_t max_h = kernel::ui::FB_HEIGHT - oy;
        v.pixels = fb.data() + oy * kernel::ui::FB_WIDTH + ox;
        v.width  = width_  < max_w ? width_  : max_w;
        v.height = height_ < max_h ? height_ : max_h;
        v.stride_pixels = kernel::ui::FB_WIDTH;
        // Bind the static reusable .bss float Z-buffer when the widget rect
        // fits within kMaxDepthPixels (covers 1040x1260 mv_view and 420x630
        // program_preview). Tightly packed per widget (stride = width).
        const uint64_t pixel_count = static_cast<uint64_t>(v.width) * static_cast<uint64_t>(v.height);
        if (pixel_count > 0 && pixel_count <= kMaxDepthPixels) {
            v.depth = g_gles1_depth_buf;
            v.depth_stride_pixels = v.width;
        } else {
            v.depth = nullptr;
            v.depth_stride_pixels = 0;
        }
        return v;
    }

    static bool axis_is_live(size_t axis_idx) {
        if (axis_idx >= motion::MAX_AXES) return false;
        const auto& axis = motion::g_motion.axis(axis_idx);
        return axis.drive != nullptr ||
               axis.enabled ||
               axis.mode != motion::Mode::None ||
               axis.target_velocity != 0 ||
               axis.actual_pos.load(std::memory_order_relaxed) != 0;
    }

    static bool channel_has_live_axes(size_t channel_idx) {
        if (channel_idx >= motion::g_motion.channel_count()) return false;
        const auto& channel = motion::g_motion.channel(channel_idx);
        for (uint8_t i = 0; i < channel.axis_count; ++i) {
            if (axis_is_live(channel.axis_indices[i])) return true;
        }
        return false;
    }

    static kinematic::MachineType choose_machine_type() {
        if (channel_has_live_axes(1)) return kinematic::MachineType::MillTurn2Channel;
        if (axis_is_live(3)) return kinematic::MachineType::Mill5Axis;
        return kinematic::MachineType::Mill3Axis;
    }

    // True if any link's obj_file resolves under system/machine/.
    static bool chain_has_meshes(const kinematic::KinematicChain& chain) {
        for (size_t i = 0; i < chain.axis_count; ++i) {
            if (!chain.axes[i].obj_file[0]) continue;
            char path[64];
            kernel::util::k_snprintf(path, sizeof(path), "system/machine/%s", chain.axes[i].obj_file);
            const char* data = nullptr;
            size_t n = 0;
            if (kernel::vfs::lookup(path, data, n) && data && n > 0) return true;
        }
        return false;
    }

    static bool load_embedded_chain(kinematic::KinematicChain& chain, kinematic::MachineType type) {
        const char* start = nullptr;
        size_t len = 0;
        // Operator override: if the default-5axis chain AND its meshes are in the VFS
        // (the STLs ship on sdcard.img), prefer it over the built-in
        // Mill3/MillTurn templates regardless of the live motion-axis count,
        // so a customer can ship a 5-axis machine by dropping the chain +
        // STLs onto the card. The chain TSV itself is always embedded, so
        // without the meshes this used to render scattered placeholder
        // cubes instead of the template machine.
        if (kernel::vfs::lookup("system/machine/kinematic_default_5axis.tsv", start, len)
            && start && len > 0 && kinematic::load_chain_from_tsv(chain, start, len)
            && chain_has_meshes(chain)) {
            return true;
        }
        const char* path = nullptr;
        switch (type) {
            case kinematic::MachineType::MillTurn2Channel:
                path = "system/machine/kinematic_millturn.tsv"; break;
            case kinematic::MachineType::Mill3Axis:
                path = "system/machine/kinematic_mill3.tsv"; break;
            case kinematic::MachineType::Mill5Axis:
                path = "system/machine/kinematic_mill5.tsv"; break;
            default:
                return false;
        }
        if (!kernel::vfs::lookup(path, start, len) || !start || len == 0) return false;
        return kinematic::load_chain_from_tsv(chain, start, len);
    }

    static void ensure_sim_machine() {
        auto& sim = sim_state();
        const auto desired = choose_machine_type();
        if (sim.type == desired && sim.loaded && sim.chain.axis_count != 0) return;
        sim.chain = kinematic::KinematicChain{};
        sim.loaded = load_embedded_chain(sim.chain, desired);
        if (!sim.loaded) {
            kinematic::create_standard_machine(sim.chain, desired);
            sim.loaded = sim.chain.axis_count != 0;
        }
        sim.type = desired;
        // Refresh per-axis meshes for the freshly-loaded chain. Each axis
        // gets either an OBJ/STL blob from the registry (if `obj_file`
        // resolves) or a name-keyed primitive fallback so every axis
        // renders even when the kernel ships without authored meshes.
        // Free anything from the previous chain first to avoid leaks on
        // template switches.
        machine::destroy_machine_model(machine_model());
        (void)machine::populate_axis_meshes(machine_model(), sim.chain);
        sim.frames = kinematic::find_tool_frames(sim.chain);
        compute_scene_bounds(sim);
    }

    // Bounding sphere of every mesh at the chain's home pose. Runs once per
    // chain load.
    static void compute_scene_bounds(SimState& sim) {
        for (size_t i = 0; i < sim.chain.axis_count; ++i) {
            auto& ax = sim.chain.axes[i];
            ax.position = ax.travel_min > 0.0f ? ax.travel_min
                        : (ax.travel_max < 0.0f ? ax.travel_max : 0.0f);
        }
        kinematic::compute_forward_kinematics(sim.chain);
        gles1::Vec3f lo{1e30f, 1e30f, 1e30f};
        gles1::Vec3f hi{-1e30f, -1e30f, -1e30f};
        auto grow = [&](const gles1::Vec4f& p) {
            if (p.x < lo.x) lo.x = p.x;
            if (p.y < lo.y) lo.y = p.y;
            if (p.z < lo.z) lo.z = p.z;
            if (p.x > hi.x) hi.x = p.x;
            if (p.y > hi.y) hi.y = p.y;
            if (p.z > hi.z) hi.z = p.z;
        };
        const auto& model = machine_model();
        for (size_t i = 0; i < sim.chain.axis_count; ++i) {
            const auto* part = mesh_for_axis(model, sim.chain.axes[i], i);
            const gles1::Mat4 link = kinematic::get_link_transform(sim.chain, i);
            grow(gles1::multiply(link, gles1::Vec4f{0.0f, 0.0f, 0.0f, 1.0f}));
            if (!part) continue;
            const gles1::Mat4 m = gles1::multiply(kinematic::get_mesh_world_transform(sim.chain, i),
                gles1::make_translation(part->offset_x, part->offset_y, part->offset_z));
            for (size_t v = 0; v < part->vertex_count; ++v) {
                const auto& p = part->vertices[v].position;
                grow(gles1::multiply(m, gles1::Vec4f{p.x, p.y, p.z, 1.0f}));
            }
        }
        if (lo.x > hi.x) return;   // nothing to frame; keep the defaults
        sim.center = {(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
        const float dx = hi.x - lo.x, dy = hi.y - lo.y, dz = hi.z - lo.z;
        sim.radius = 0.5f * kernel::util::math::sqrt_approx(dx * dx + dy * dy + dz * dz);
        if (sim.radius < 50.0f) sim.radius = 50.0f;
        sim.floor_z = lo.z - 2.0f;
        const float horiz = dx > dy ? dx : dy;
        sim.floor_extent = horiz * 0.85f;
        if (sim.floor_extent < sim.radius * 1.15f) sim.floor_extent = sim.radius * 1.15f;
        if (sim.floor_extent < 400.0f) sim.floor_extent = 400.0f;
    }

    // Motion counts -> chain units (mm / deg), clamped to the link's travel.
    static float motion_to_scene_units(const kinematic::AxisConfig& axis_cfg, int32_t raw_pos) {
        float pos = static_cast<float>(raw_pos) / kinematic::kMotionCountsPerUnit;
        if (pos < axis_cfg.travel_min) pos = axis_cfg.travel_min;
        if (pos > axis_cfg.travel_max) pos = axis_cfg.travel_max;
        return pos;
    }

    static void sync_live_axes() {
        ensure_sim_machine();
        auto& sim = sim_state();
        for (size_t i = 0; i < sim.chain.axis_count; ++i) {
            sim.chain.axes[i].position = 0.0f;
        }
        for (size_t i = 0; i < sim.chain.axis_count; ++i) {
            auto& axis_cfg = sim.chain.axes[i];
            if (axis_cfg.motion_axis < 0 ||
                static_cast<size_t>(axis_cfg.motion_axis) >= motion::MAX_AXES) {
                continue;
            }
            const int32_t raw_pos =
                motion::g_motion.shown_position(static_cast<size_t>(axis_cfg.motion_axis));
            axis_cfg.position = motion_to_scene_units(axis_cfg, raw_pos);
        }
        for (size_t o = 0; o < sim.override_count; ++o) {
            const size_t i = kinematic::find_axis_by_name(sim.chain, sim.overrides[o].link);
            if (i < sim.chain.axis_count) sim.chain.axes[i].position = sim.overrides[o].value;
        }
        kinematic::compute_forward_kinematics(sim.chain);
    }

public:
    // Callers hold the UI state lock (the renderer reads the same state).
    static bool set_override(const char* link, float value) {
        ensure_sim_machine();
        auto& sim = sim_state();
        const size_t i = kinematic::find_axis_by_name(sim.chain, link);
        if (i >= sim.chain.axis_count) return false;
        const auto& ax = sim.chain.axes[i];
        if (value < ax.travel_min) value = ax.travel_min;
        if (value > ax.travel_max) value = ax.travel_max;
        size_t o = 0;
        while (o < sim.override_count && strcmp(sim.overrides[o].link, ax.name) != 0) ++o;
        if (o == sim.override_count) {
            if (sim.override_count >= kinematic::MAX_AXES) return false;
            kernel::util::safe_strcpy(sim.overrides[o].link, ax.name, sizeof(sim.overrides[o].link));
            ++sim.override_count;
        }
        sim.overrides[o].value = value;
        mark_all_dirty();
        return true;
    }

    static void clear_overrides() {
        sim_state().override_count = 0;
        mark_all_dirty();
    }

    static void dump(kernel::hal::UARTDriverOps* uart) {
        sync_live_axes();
        const auto& sim = sim_state();
        char line[160];
        for (size_t i = 0; i < sim.chain.axis_count; ++i) {
            const auto& ax = sim.chain.axes[i];
            const auto& w = kinematic::get_link_transform(sim.chain, i).m;
            bool overridden = false;
            for (size_t o = 0; o < sim.override_count; ++o) {
                if (strcmp(sim.overrides[o].link, ax.name) == 0) overridden = true;
            }
            kernel::util::k_snprintf(line, sizeof(line),
                "  %-10s %-6s parent=%-10s pos=%9.3f%s  origin=(%.1f, %.1f, %.1f)\n",
                ax.name,
                ax.type == kinematic::AxisType::Linear ? "linear" :
                ax.type == kinematic::AxisType::Rotary ? "rotary" : "fixed",
                ax.parent_index >= 0 ? sim.chain.axes[ax.parent_index].name : "-",
                static_cast<double>(ax.position), overridden ? "*" : " ",
                static_cast<double>(w[12]), static_cast<double>(w[13]), static_cast<double>(w[14]));
            uart->puts(line);
        }
        const auto pose = kinematic::compute_tool_pose(sim.chain, sim.frames);
        kernel::util::k_snprintf(line, sizeof(line),
            "  tool %s in %s frame: pos=(%.3f, %.3f, %.3f) axis=(%.4f, %.4f, %.4f)   (* = override)\n",
            sim.frames.tool_link >= 0 ? sim.chain.axes[sim.frames.tool_link].name : "?",
            sim.frames.work_link >= 0 ? sim.chain.axes[sim.frames.work_link].name : "?",
            static_cast<double>(pose.position.x), static_cast<double>(pose.position.y),
            static_cast<double>(pose.position.z), static_cast<double>(pose.axis.x),
            static_cast<double>(pose.axis.y), static_cast<double>(pose.axis.z));
        uart->puts(line);
        kernel::util::k_snprintf(line, sizeof(line), "  machine view: %u renders, last %u us; ui loop %u iterations\n",
                                 static_cast<unsigned>(g_render_count),
                                 static_cast<unsigned>(g_last_render_us),
                                 kernel::ui::ui_loop_iterations());
        uart->puts(line);
    }

private:
    static void mark_all_dirty() {
        ++g_scene_generation;
        for (uint32_t i = 0; i < g_gles1_widget_count; ++i) {
            if (g_gles1_widgets[i]) g_gles1_widgets[i]->mark_dirty();
        }
    }

    static const machine::MeshPart* mesh_for_axis(const machine::MachineModel& model,
                                                  const kinematic::AxisConfig& axis,
                                                  size_t axis_idx) {
        (void)axis;
        if (axis_idx < kinematic::MAX_AXES &&
            model.per_axis[axis_idx].vertex_count > 0 &&
            model.per_axis[axis_idx].vertices != nullptr) {
            return &model.per_axis[axis_idx];
        }
        return nullptr;
    }

    static gles1::Color4u8 wire_color_for_axis(const kinematic::AxisConfig& axis) {
        if (axis.channel == 1) return {251, 146, 60, 255};
        if (axis.type == kinematic::AxisType::Rotary) return {250, 204, 21, 255};
        if (strcmp(axis.name, "Z") == 0) return {196, 181, 253, 255};
        return {96, 165, 250, 255};
    }

    static gles1::Material make_material(gles1::Color4f amb, gles1::Color4f diff,
                                         gles1::Color4f spec, float shininess,
                                         float metallic, float rim_strength,
                                         gles1::Color4f rim_color) {
        gles1::Material m{};
        m.ambient = amb;
        m.diffuse = diff;
        m.specular = spec;
        m.shininess = shininess;
        m.metallic = metallic;
        m.rim_strength = rim_strength;
        m.rim_color = rim_color;
        return m;
    }

    // Industrial CNC per-part PBR-inspired Blinn-Phong material profiles.
    static gles1::Material material_for_axis(const kinematic::AxisConfig& axis) {
        if (strcmp(axis.name, "base") == 0) {
            // Heavy satin dark gunmetal cast iron bed.
            return make_material(
                {0.24f, 0.28f, 0.34f, 1.0f},
                {0.26f, 0.30f, 0.36f, 1.0f},
                {0.34f, 0.38f, 0.44f, 1.0f},
                24.0f, 0.35f, 0.18f, {0.55f, 0.72f, 0.95f, 1.0f});
        }
        if (strcmp(axis.name, "gantry") == 0 || strcmp(axis.name, "column") == 0 ||
            strcmp(axis.name, "headstock") == 0 || strcmp(axis.name, "tailstock") == 0) {
            // Powder-coated architectural dark slate cast iron frame/bridge.
            return make_material(
                {0.30f, 0.35f, 0.42f, 1.0f},
                {0.34f, 0.39f, 0.47f, 1.0f},
                {0.40f, 0.45f, 0.52f, 1.0f},
                28.0f, 0.42f, 0.22f, {0.60f, 0.78f, 1.0f, 1.0f});
        }
        if (strcmp(axis.name, "spindle") == 0) {
            // Polished stainless steel spindle cartridge with subtle cool rim accent.
            return make_material(
                {0.76f, 0.82f, 0.88f, 1.0f},
                {0.86f, 0.90f, 0.94f, 1.0f},
                {1.00f, 1.00f, 1.00f, 1.0f},
                96.0f, 0.90f, 0.36f, {0.55f, 0.88f, 1.0f, 1.0f});
        }
        if (strcmp(axis.name, "C") == 0) {
            // Bright brushed billet aluminum rotary platter / chuck.
            return make_material(
                {0.72f, 0.76f, 0.82f, 1.0f},
                {0.82f, 0.86f, 0.90f, 1.0f},
                {0.94f, 0.96f, 1.00f, 1.0f},
                72.0f, 0.82f, 0.32f, {0.88f, 0.94f, 1.0f, 1.0f});
        }
        if (strcmp(axis.name, "A") == 0 || strcmp(axis.name, "B") == 0 ||
            axis.type == kinematic::AxisType::Rotary) {
            if (axis.channel == 1) {
                // Warm satin bronze-titanium for channel-1 rotary head on mill-turn.
                return make_material(
                    {0.64f, 0.50f, 0.36f, 1.0f},
                    {0.76f, 0.60f, 0.44f, 1.0f},
                    {0.86f, 0.72f, 0.56f, 1.0f},
                    56.0f, 0.74f, 0.28f, {1.0f, 0.84f, 0.64f, 1.0f});
            }
            // Satin precision titanium-silver trunnion cradle.
            return make_material(
                {0.58f, 0.62f, 0.67f, 1.0f},
                {0.66f, 0.70f, 0.75f, 1.0f},
                {0.74f, 0.78f, 0.84f, 1.0f},
                56.0f, 0.72f, 0.30f, {0.80f, 0.88f, 1.0f, 1.0f});
        }
        if (strcmp(axis.name, "Z") == 0) {
            // Precision machined anodized steel-blue Z ram / headstock.
            return make_material(
                {0.34f, 0.44f, 0.58f, 1.0f},
                {0.40f, 0.50f, 0.65f, 1.0f},
                {0.60f, 0.68f, 0.78f, 1.0f},
                48.0f, 0.60f, 0.28f, {0.62f, 0.82f, 1.0f, 1.0f});
        }
        if (strcmp(axis.name, "X") == 0 || strcmp(axis.name, "Y") == 0) {
            // Machined anodized slate-steel linear slides / saddle.
            return make_material(
                {0.42f, 0.49f, 0.59f, 1.0f},
                {0.48f, 0.55f, 0.66f, 1.0f},
                {0.58f, 0.65f, 0.74f, 1.0f},
                42.0f, 0.56f, 0.25f, {0.66f, 0.84f, 1.0f, 1.0f});
        }
        // Generic machined steel fallback.
        return make_material(
            {0.46f, 0.52f, 0.60f, 1.0f},
            {0.54f, 0.60f, 0.68f, 1.0f},
            {0.58f, 0.64f, 0.72f, 1.0f},
            36.0f, 0.50f, 0.22f, {0.65f, 0.82f, 1.0f, 1.0f});
    }

    // Subtle CAD technical crease line tint paired with each industrial material
    // for ShadedEdges mode (lighter on dark cast iron, darker ink on bright metal).
    static gles1::Color4u8 crease_color_for_axis(const kinematic::AxisConfig& axis) {
        if (strcmp(axis.name, "base") == 0 || strcmp(axis.name, "gantry") == 0 ||
            strcmp(axis.name, "column") == 0 || strcmp(axis.name, "headstock") == 0 ||
            strcmp(axis.name, "tailstock") == 0) {
            return {86, 108, 138, 255};
        }
        if (strcmp(axis.name, "C") == 0 || strcmp(axis.name, "spindle") == 0 ||
            strcmp(axis.name, "A") == 0 || strcmp(axis.name, "B") == 0) {
            return {44, 56, 74, 255};
        }
        return {38, 52, 72, 255};
    }

    static gles1::Mat4 toolpod_station_transform(const ::machine::toolpods::Pod& pod,
                                                 const ::machine::toolpods::Station& station) {
        // Station machine_* are mm relative to the pod's machine_* anchor;
        // world is Z-up mm, so they map straight across. The 35 mm Z lift
        // keeps markers above the table rather than coplanar with it.
        return gles1::make_translation(pod.machine_x + station.machine_x,
                                       pod.machine_y + station.machine_y,
                                       35.0f + pod.machine_z + station.machine_z);
    }

    void render_toolpods(Framebuffer& fb, gles1::Renderer& renderer, ShadeMode shade) {
        const auto* marker = &machine::marker_mesh();
        const gles1::MeshView mv = machine::mesh_view(*marker);
        const gles1::Material active_mat = make_material(
            {0.18f, 0.68f, 0.40f, 1.0f},
            {0.24f, 0.84f, 0.48f, 1.0f},
            {0.65f, 0.96f, 0.78f, 1.0f},
            48.0f, 0.45f, 0.30f, {0.55f, 1.0f, 0.75f, 1.0f});
        const gles1::Material idle_mat = make_material(
            {0.42f, 0.48f, 0.56f, 1.0f},
            {0.52f, 0.58f, 0.66f, 1.0f},
            {0.58f, 0.64f, 0.72f, 1.0f},
            36.0f, 0.50f, 0.22f, {0.65f, 0.82f, 1.0f, 1.0f});

        for (size_t pod_idx = 0; pod_idx < ::machine::toolpods::g_service.pod_count(); ++pod_idx) {
            const auto* pod = ::machine::toolpods::g_service.pod(pod_idx);
            if (!pod) continue;
            for (size_t st_idx = 0; st_idx < pod->station_count; ++st_idx) {
                const auto& station = pod->stations[st_idx];
                const bool active = st_idx == pod->active_station;
                renderer.set_model_matrix(toolpod_station_transform(*pod, station));
                if (shade == ShadeMode::Wireframe) {
                    renderer.set_line_depth_test(false);
                    renderer.set_flat_color(active ? gles1::Color4u8{74, 222, 128, 255}
                                                   : gles1::Color4u8{148, 163, 184, 255});
                    renderer.draw_mesh_wireframe(mv);
                } else {
                    renderer.set_material(active ? active_mat : idle_mat);
                    renderer.draw_mesh_solid(mv);
                    if (shade == ShadeMode::ShadedEdges) {
                        renderer.set_line_depth_test(true, 0.00015f);
                        renderer.set_flat_color(active ? gles1::Color4u8{16, 72, 40, 255}
                                                       : gles1::Color4u8{38, 50, 68, 255});
                        renderer.draw_mesh_wireframe(mv);
                    }
                }
                if (active) {
                    char label[96];
                    kernel::util::k_snprintf(label, sizeof(label), "pod=%s st=%u virt=T%u",
                                             pod->id,
                                             static_cast<unsigned>(station.index),
                                             static_cast<unsigned>(station.virtual_tool));
                    fb.draw_text(x_ + 12, y_ + 78 + static_cast<int32_t>(pod_idx) * 18, label,
                                 Color(134, 239, 172), Color(15, 23, 42));
                }
            }
        }
    }

    void render_probe_calibration_overlay(Framebuffer& fb, gles1::Renderer& renderer) {
        float pocket_size = 0.0f;
        float pocket_depth = 0.0f;
        float center_x = 0.0f;
        float center_y = 0.0f;
        float floor_z = 0.0f;
        if (!::machine::g_registry.get_float("probe_pocket_nominal_mm", pocket_size) || pocket_size <= 0.0f) return;
        (void)::machine::g_registry.get_float("probe_pocket_depth_mm", pocket_depth);
        (void)::machine::g_registry.get_float("probe_center_x_mm", center_x);
        (void)::machine::g_registry.get_float("probe_center_y_mm", center_y);
        (void)::machine::g_registry.get_float("probe_floor_z_mm", floor_z);

        const float half = pocket_size * 0.5f;
        const float depth = pocket_depth > 0.0f ? -pocket_depth : floor_z;
        const float scale = 1.0f;   // registry values are mm, like the scene
        // Z-up world: pocket corners sit on the X-Y plane, depth is along Z.
        gles1::Vec3f pocket[5] = {
            {(-half) * scale, (-half) * scale, depth * scale},
            {( half) * scale, (-half) * scale, depth * scale},
            {( half) * scale, ( half) * scale, depth * scale},
            {(-half) * scale, ( half) * scale, depth * scale},
            {(-half) * scale, (-half) * scale, depth * scale},
        };
        gles1::Vec3f measured[5] = {
            {(center_x - half) * scale, (center_y - half) * scale, floor_z * scale},
            {(center_x + half) * scale, (center_y - half) * scale, floor_z * scale},
            {(center_x + half) * scale, (center_y + half) * scale, floor_z * scale},
            {(center_x - half) * scale, (center_y + half) * scale, floor_z * scale},
            {(center_x - half) * scale, (center_y - half) * scale, floor_z * scale},
        };
        renderer.set_model_matrix(work_frame());
        renderer.draw_polyline(pocket, 5, gles1::Color4u8{45, 212, 191, 255});
        renderer.draw_polyline(measured, 5, gles1::Color4u8{251, 191, 36, 255});
        fb.draw_text(x_ + 12, y_ + height_ - 42, "teal=nominal pocket  amber=probed datum", Color(148, 163, 184), Color(17, 24, 39));
    }

    // Program / probe overlays are in part coordinates: draw them in the
    // work link's frame so they sit on (and move with) the table. Without
    // work offsets wired in, program zero is the work link's origin — the
    // C-table centre on a trunnion machine, the world origin on a 3-axis.
    static gles1::Mat4 work_frame() {
        const auto& sim = sim_state();
        if (sim.frames.work_link < 0) return gles1::Mat4::identity();
        return kinematic::get_link_transform(sim.chain, static_cast<size_t>(sim.frames.work_link));
    }

    void render_live_machine(Framebuffer& fb, gles1::Renderer& renderer, bool overlay_program) {
        auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
        const uint64_t t0 = timer ? timer->get_system_time_ns() : 0;
        render_live_machine_scene(fb, renderer, overlay_program, t0);
        ++g_render_count;
        if (timer) g_last_render_us = static_cast<uint32_t>((timer->get_system_time_ns() - t0) / 1000u);
    }

    void render_live_machine_scene(Framebuffer& fb, gles1::Renderer& renderer,
                                   bool overlay_program, uint64_t start_ns) {
        using kernel::util::math::sincos_approx;
        sync_live_axes();
        auto& model = machine_model();
        auto& sim = sim_state();
        const bool dual_channel = sim.type == kinematic::MachineType::MillTurn2Channel;
        const ShadeMode shade = g_shade_mode;

        // Smooth dark studio vertical gradient + float Z-buffer clear.
        renderer.clear_gradient(0xFF0A1120U, 0xFF172236U);

        // Orbit the machine's bounding-sphere centre. The fit distance puts
        // the whole sphere inside the vertical FOV; `zoom` scales it. Yaw 0
        // puts the eye on -Y (SolidWorks Front); pitch lifts it above XY.
        constexpr float kFovY = 1.05f;
        float sh, ch;
        sincos_approx(kFovY * 0.5f, sh, ch);
        const float dist = sim.radius / sh * 1.05f * camera_.zoom;
        float sp, cp, sy, cy;
        sincos_approx(camera_.pitch, sp, cp);
        sincos_approx(camera_.yaw, sy, cy);
        const gles1::Vec3f center = sim.center;
        const gles1::Vec3f eye = {
            center.x + sy * cp * dist,
            center.y - cy * cp * dist,
            center.z + sp * dist,
        };
        const float z_near = dist * 0.02f;
        const float z_far = dist + sim.radius * 4.0f;
        renderer.set_projection_matrix(gles1::make_perspective(
            kFovY, static_cast<float>(width_) / static_cast<float>(height_ ? height_ : 1U), z_near, z_far));
        renderer.set_view_matrix(gles1::make_look_at(eye, center, {0.0f, 0.0f, 1.0f}));

        // Configure industrial three-point / hemisphere studio lighting
        // (world-space vectors pointing toward key/fill lights in Z-up CNC frame).
        gles1::StudioLighting studio{};
        studio.key_dir        = {0.55f, -0.45f, 0.70f};
        studio.key_color      = {1.00f, 0.97f, 0.92f, 1.0f};
        studio.key_intensity  = 1.05f;
        studio.fill_dir       = {-0.70f, 0.40f, 0.35f};
        studio.fill_color     = {0.55f, 0.72f, 0.95f, 1.0f};
        studio.fill_intensity = 0.45f;
        studio.sky_ambient    = {0.24f, 0.30f, 0.40f, 1.0f};
        studio.ground_ambient = {0.08f, 0.10f, 0.14f, 1.0f};
        studio.enabled        = true;
        renderer.set_studio_lighting(studio);
        renderer.set_cull_backfaces(true);
        renderer.set_two_sided_lighting(true);

        // Compute studio floor grid dimensions centered beneath the machine base.
        const float grid_step = sim.radius >= 600.0f ? 200.0f
                              : (sim.radius >= 250.0f ? 100.0f : 50.0f);
        const float grid_half =
            static_cast<float>(static_cast<int32_t>(sim.floor_extent / grid_step) + 1) * grid_step;
        const float grid_cx = static_cast<float>(static_cast<int32_t>(sim.center.x / grid_step)) * grid_step;
        const float grid_cy = static_cast<float>(static_cast<int32_t>(sim.center.y / grid_step)) * grid_step;
        const gles1::Mat4 grid_model = gles1::make_translation(grid_cx, grid_cy, 0.0f);
        const gles1::Color4u8 grid_major{58, 82, 118, 255};
        const gles1::Color4u8 grid_minor{30, 44, 68, 255};

        const auto view_snap = cached_machine_snapshot();

        if (shade == ShadeMode::Wireframe) {
            // Classic wireframe mode: floor grid underneath, then wireframe machine.
            renderer.set_line_depth_test(false);
            renderer.set_model_matrix(grid_model);
            renderer.draw_ground_grid(sim.floor_z, grid_half, grid_step, grid_major, grid_minor);

            for (size_t i = 0; i < sim.chain.axis_count; ++i) {
                const auto& axis = sim.chain.axes[i];
                const auto* part = mesh_for_axis(model, axis, i);
                if (!part) continue;
                const gles1::Mat4 local_part = gles1::make_translation(part->offset_x, part->offset_y, part->offset_z);
                renderer.set_model_matrix(gles1::multiply(kinematic::get_mesh_world_transform(sim.chain, i), local_part));
                renderer.set_flat_color(wire_color_for_axis(axis));
                renderer.draw_mesh_wireframe(machine::mesh_view(*part));
            }
            if (view_snap.view_toolpods) render_toolpods(fb, renderer, shade);
        } else {
            // Pass 1: Z-buffered studio-lit solid machine parts with per-role industrial materials.
            for (size_t i = 0; i < sim.chain.axis_count; ++i) {
                const auto& axis = sim.chain.axes[i];
                const auto* part = mesh_for_axis(model, axis, i);
                if (!part) continue;
                const gles1::Mat4 local_part = gles1::make_translation(part->offset_x, part->offset_y, part->offset_z);
                renderer.set_model_matrix(gles1::multiply(kinematic::get_mesh_world_transform(sim.chain, i), local_part));
                renderer.set_material(material_for_axis(axis));
                renderer.draw_mesh_solid(machine::mesh_view(*part));
            }

            // Solid shaded 3D toolpod station blocks (writes depth before floor/overlays).
            if (view_snap.view_toolpods) render_toolpods(fb, renderer, shade);

            // Subtle Z-tested studio floor grid beneath the machine base.
            renderer.set_line_depth_test(true, 0.0f);
            renderer.set_model_matrix(grid_model);
            renderer.draw_ground_grid(sim.floor_z, grid_half, grid_step, grid_major, grid_minor);

            // Pass 2 (ShadedEdges default): depth-occluded CAD crease edges so only
            // front-facing chamfers and contours appear cleanly over the shaded solids.
            if (shade == ShadeMode::ShadedEdges) {
                renderer.set_line_depth_test(true, 0.00015f);
                for (size_t i = 0; i < sim.chain.axis_count; ++i) {
                    const auto& axis = sim.chain.axes[i];
                    const auto* part = mesh_for_axis(model, axis, i);
                    if (!part) continue;
                    const gles1::Mat4 local_part = gles1::make_translation(part->offset_x, part->offset_y, part->offset_z);
                    renderer.set_model_matrix(gles1::multiply(kinematic::get_mesh_world_transform(sim.chain, i), local_part));
                    renderer.set_flat_color(crease_color_for_axis(axis));
                    renderer.draw_mesh_wireframe(machine::mesh_view(*part));
                }
            }
        }

        // Overlays (probe calibration & toolpaths) render cleanly on top of the
        // shaded machine with line depth testing disabled.
        renderer.set_line_depth_test(false);
        render_probe_calibration_overlay(fb, renderer);

        const bool draw_path = overlay_program || view_snap.view_toolpath;
        if (draw_path) {
            renderer.set_model_matrix(work_frame());
            for (size_t channel = 0; channel < cnc::programs::MAX_CHANNELS; ++channel) {
                const gles1::Vec3f* points = nullptr;
                const size_t count = kernel::ui::operator_api::selected_program_preview(channel, points);
                if (!points || count <= 1) continue;
                const gles1::Color4u8 color = channel == 0
                    ? gles1::Color4u8{56, 189, 248, 255}
                    : gles1::Color4u8{251, 146, 60, 255};
                renderer.draw_polyline(points, count, color);
            }
        }

        // Refresh render timing before HUD text so even frame #1 reports real ms.
        auto* timer = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
        const uint32_t elapsed_us = timer
            ? static_cast<uint32_t>((timer->get_system_time_ns() - start_ns) / 1000u)
            : g_last_render_us;

        fb.draw_text(x_ + 12, y_ + 12,
                     draw_path ? "LIVE MACHINE + TOOLPATH" : "LIVE MACHINE SIM",
                     Color(226, 232, 240), Color(10, 17, 32));
        if (dual_channel) {
            fb.draw_text(x_ + 12, y_ + 34, "ch0 mill / ch1 lathe", Color(251, 191, 36), Color(10, 17, 32));
            if (draw_path) {
                fb.draw_text(x_ + 12, y_ + 56, "blue=ch0 path  orange=ch1 path", Color(148, 163, 184), Color(10, 17, 32));
            }
        }

        // Compact HUD telemetry (active shade mode + RVV128/SCALAR + frame time ms).
        const char* mode_label =
            shade == ShadeMode::ShadedEdges ? "SHADED+EDGES" :
            shade == ShadeMode::Shaded      ? "SHADED" : "WIREFRAME";
        const char* accel_label = renderer.is_rvv_enabled() ? "RVV128" : "SCALAR";
        char hud[64];
        kernel::util::k_snprintf(hud, sizeof(hud), "%s | %s | %u ms",
                                 mode_label, accel_label,
                                 static_cast<unsigned>(elapsed_us / 1000u));
        fb.draw_text(x_ + 12, y_ + static_cast<int32_t>(height_) - 22,
                     hud, Color(148, 163, 184), Color(15, 23, 42));
    }

    void render_program_preview(Framebuffer& fb, gles1::Renderer& renderer) {
        render_live_machine(fb, renderer, true);
    }

    void render_gles_preview(Framebuffer& fb) {
        const Color bg = to_color(spec_.bg_color, Color(17, 24, 39));
        const Color border = hovered_ ? Color(226, 232, 240) : to_color(spec_.border_color, Color(148, 163, 184));

        auto& renderer = preview_renderer();
        renderer.bind_framebuffer(bind_view(fb));

        if (strcmp(spec_.text, "gles1:machine") == 0) {
            render_live_machine(fb, renderer, false);
        } else if (strcmp(spec_.text, "gles1:program") == 0) {
            render_program_preview(fb, renderer);
        } else {
            renderer.clear(0xFF111827U);
            fb.draw_text(x_ + 12, y_ + 12, "UNKNOWN GLES1 PREVIEW", Color::White(), bg);
        }
        fb.draw_rect(x_, y_, width_, height_, border, kUiLineWidth);
    }

    WidgetSpec spec_;
    bool hovered_ = false;
    bool dragging_ = false;
    int32_t drag_x_ = 0;
    int32_t drag_y_ = 0;
    Camera camera_{};
    uint32_t last_scene_sig_ = 0;
    uint32_t ticks_since_render_ = 0;
};

BuilderImage* BuilderImage::g_gles1_widgets[BuilderImage::kMaxGles1Widgets] = {};
uint32_t BuilderImage::g_gles1_widget_count = 0;
uint32_t BuilderImage::g_scene_generation = 0;
uint32_t BuilderImage::g_render_count = 0;
uint32_t BuilderImage::g_last_render_us = 0;
ShadeMode BuilderImage::g_shade_mode = ShadeMode::ShadedEdges;

void view_reset_all_cameras() { BuilderImage::reset_all_cameras(); }
void view_zoom_all(float factor) { BuilderImage::zoom_all(factor); }
void view_cycle_shade_mode() { BuilderImage::cycle_shade_mode(); }

class BuilderRoot final : public Container {
public:
    BuilderRoot() : Container(0, 0, kernel::ui::FB_WIDTH, kernel::ui::FB_HEIGHT) {}

    // A4: dialog Z-layer rendering. Override the default Container fan-out
    // so that:
    //   - When no dialog is active, pages render as usual (Container::render).
    //   - When a dialog is active, render any pending page redraws once
    //     (so the backdrop blends in their final state), paint a single
    //     translucent dim layer over the whole FB, then render the dialog.
    //   - Subsequent ticks while the dialog is up render *only* the dialog
    //     root. Page widgets keep their dirty flags but stay un-drawn
    //     under the backdrop. hide_dialog mark_subtree_dirty's the whole
    //     tree so they all redraw fresh on dialog close.
    void render(Framebuffer& fb) override {
        if (g_active_dialog < 0) {
            Container::render(fb);
            last_rendered_dialog_ = -1;
            return;
        }
        if (static_cast<uint32_t>(g_active_dialog) >= g_page_count) return;
        if (last_rendered_dialog_ != g_active_dialog) {
            // Dialog just shown. Drain any pending page redraws first so
            // the backdrop dims their settled state.
            Widget* dialog_root = g_pages[g_active_dialog].root;
            for (size_t i = 0; i < child_count_; ++i) {
                Widget* child = children_[i];
                if (!child || child == dialog_root) continue;
                if (!child->visible() || !child->needs_redraw()) continue;
                child->render(fb);
                child->clear_redraw();
            }
            // Translucent slate-900 with ~75 % opacity. Tuned so the page
            // underneath stays readable but the dialog clearly owns focus.
            fb.fill_rect_alpha(0, 0, kernel::ui::FB_WIDTH, kernel::ui::FB_HEIGHT,
                               Color(0x0F, 0x17, 0x2A, 0xC0));
            // Backdrop just covered everything below the dialog — force a
            // full redraw of the dialog body against the dimmed pixels.
            if (dialog_root) dialog_root->mark_subtree_dirty();
            last_rendered_dialog_ = g_active_dialog;
        }
        Widget* dialog_root = g_pages[g_active_dialog].root;
        if (dialog_root && dialog_root->visible()) {
            if (dialog_root->needs_redraw()) {
                dialog_root->render(fb);
                dialog_root->clear_redraw();
            } else if (dialog_root->subtree_dirty()) {
                dialog_root->render_dirty_children(fb);
            }
        }
    }

    // Partial updates (ScreenManager, root clean) must still honour the
    // dialog layer, so route them through render(): with no dialog it is the
    // plain dirty-descendant walk; with one, only the dialog repaints.
    void render_dirty_children(Framebuffer& fb) override { render(fb); }

    bool on_event(const UIEvent& event) override {
        track_held_jog(event);
        // Dialog active: dispatch to the dialog root first; if it doesn't
        // handle the event, stop (don't fall through to page widgets).
        // Modal semantics.
        if (g_active_dialog >= 0 && static_cast<uint32_t>(g_active_dialog) < g_page_count) {
            Widget* dialog_root = g_pages[g_active_dialog].root;
            if (dialog_root && dialog_root->visible()) {
                (void)dialog_root->on_event(event);
                // Modal: nothing — touches outside the dialog body or keys
                // the dialog didn't use — reaches the page underneath.
                // Keys used to fall through, so Enter could fire a
                // focused page button behind an open confirm dialog.
                if (event.type != kernel::ui::EventType::KeyDown ||
                    (event.key.keycode != '\t' && event.key.keycode != 0x1004U &&
                     event.key.keycode != 0x1001U)) {
                    return true;
                }
            }
        }
        if (event.type == kernel::ui::EventType::KeyDown) {
            if (event.key.keycode == '\t' || event.key.keycode == 0x1004U) {
                advance_focus(1);
                return true;
            }
            // Up arrow = previous focus. ('Q' used to do this too, which
            // would have eaten every Q typed into MDI once letters mapped
            // correctly.)
            if (event.key.keycode == 0x1001U) {
                advance_focus(-1);
                return true;
            }
            // The focused widget sees the key before the global viewport
            // shortcuts below: '0' and '-' used to reset / zoom the 3D view
            // instead of reaching a focused offset field, so zero and
            // negative values could not be typed.
            if (Container::on_event(event)) return true;
            // Global GLES1 viewport zoom — applies to all image widgets so
            // the active view frames appropriately whether the operator is
            // on machine_view, program, or probe.
            if (event.key.keycode == '+' || event.key.keycode == '=') {
                view_zoom_all(0.85f);
                return true;
            }
            if (event.key.keycode == '-' || event.key.keycode == '_') {
                view_zoom_all(1.18f);
                return true;
            }
            if (event.key.keycode == '0') {
                view_reset_all_cameras();
                return true;
            }
            return false;   // already offered to the widgets above
        }
        return Container::on_event(event);
    }

private:
    // Tracks which dialog (if any) was painted on the last render call.
    // Mismatch with g_active_dialog signals a transition — the backdrop
    // gets painted exactly once on the show edge and the dialog body is
    // forced to repaint against the new dimmed pixels.
    int last_rendered_dialog_ = -1;
};

// ---- Widget arena -----------------------------------------------------------
// Widgets live in their own arena, reset at the start of every tree build.
// They used to come from the never-freeing kernel bump heap, so each UI
// reload leaked the whole previous tree (~1.1 MB) and about four reloads
// hit heap_panic_oom — which safe-stops and halts the machine. Sized for
// the worst case (every slot holding the largest widget class), so a build
// can never run out.
template <typename... Ts> constexpr size_t max_sizeof() {
    size_t m = 0;
    ((m = sizeof(Ts) > m ? sizeof(Ts) : m), ...);
    return m;
}
constexpr size_t kWidgetSlotBytes =
    (max_sizeof<BuilderLabel, BuilderButton, BuilderContainer, BuilderPanel, BuilderSlider,
                BuilderInput, BuilderProgress, BuilderImage, BuilderGraph, BuilderAxesChart, BuilderHealthChart>() + 15u) & ~size_t{15};
constexpr size_t kUiArenaBytes = kWidgetSlotBytes * MAX_WIDGETS;
alignas(64) static unsigned char g_ui_arena[kUiArenaBytes];
static size_t g_ui_arena_used = 0;

// Only called by load_tsv with the state lock held, after the root has
// dropped every old child: nothing references the previous tree any more.
void reset_widget_arena() { g_ui_arena_used = 0; }
size_t widget_arena_used() { return g_ui_arena_used; }

template <typename T>
Widget* arena_new(const WidgetSpec& spec) {
    static_assert(alignof(T) <= 16, "arena hands out 16-byte aligned slots");
    const size_t sz = (sizeof(T) + 15u) & ~size_t{15};
    if (g_ui_arena_used + sz > kUiArenaBytes) return nullptr;   // unreachable by sizing
    void* p = g_ui_arena + g_ui_arena_used;
    g_ui_arena_used += sz;
    return new (p) T(spec);
}

Widget* create_widget(const WidgetSpec& spec, int page) {
    Widget* widget = nullptr;
    switch (spec.type) {
        case WidgetType::Label: widget = arena_new<BuilderLabel>(spec); break;
        case WidgetType::Button: widget = arena_new<BuilderButton>(spec); break;
        case WidgetType::Container: widget = arena_new<BuilderContainer>(spec); break;
        case WidgetType::Panel: widget = arena_new<BuilderPanel>(spec); break;
        case WidgetType::Slider: widget = arena_new<BuilderSlider>(spec); break;
        case WidgetType::Input: widget = arena_new<BuilderInput>(spec); break;
        case WidgetType::Progress: widget = arena_new<BuilderProgress>(spec); break;
        case WidgetType::Image: widget = arena_new<BuilderImage>(spec); break;
        case WidgetType::Graph: widget = BuilderAxesChart::wants(spec) ? arena_new<BuilderAxesChart>(spec) : BuilderHealthChart::wants(spec) ? arena_new<BuilderHealthChart>(spec) : arena_new<BuilderGraph>(spec); break;
        default: break;
    }
    if (widget && (spec.type == WidgetType::Button || spec.type == WidgetType::Slider || spec.type == WidgetType::Input)) {
        register_focusable(widget, spec.focus_order, page);
    }
    if (widget && spec.type == WidgetType::Input && g_input_count < MAX_WIDGETS) {
        g_inputs[g_input_count++] = static_cast<BuilderInput*>(widget);
    }
    return widget;
}

void apply_layout(int parent_idx) {
    if (parent_idx < 0 || static_cast<uint32_t>(parent_idx) >= g_widget_count) return;
    WidgetNode& parent = g_widgets[parent_idx];
    if (parent.spec.layout == LayoutType::None) return;

    LayoutBucket bucket{};
    bucket.parent = parent_idx;
    for (uint32_t i = 0; i < g_widget_count && bucket.count < MAX_LAYOUT_CHILDREN; ++i) {
        if (g_widgets[i].parent == parent_idx) {
            bucket.children[bucket.count++] = static_cast<int>(i);
        }
    }
    if (bucket.count == 0) return;

    // B8: per-container layout overrides. pad/gap default to the original
    // 16/12 px if the TSV doesn't set them; passing `pad=0` is honoured so
    // a container can pack flush against its bounds.
    const int32_t pad = parent.spec.layout_pad >= 0 ? parent.spec.layout_pad : 16;
    const int32_t gap = parent.spec.layout_gap > 0  ? parent.spec.layout_gap : 12;
    int32_t cursor_x = parent.spec.x + pad;
    int32_t cursor_y = parent.spec.y + pad + (parent.spec.type == WidgetType::Panel ? 24 : 0);
    const int32_t inner_w = parent.spec.w - pad * 2;
    const int32_t inner_h = parent.spec.h - pad * 2 - (parent.spec.type == WidgetType::Panel ? 24 : 0);

    if (parent.spec.layout == LayoutType::Vertical) {
        for (uint32_t i = 0; i < bucket.count; ++i) {
            WidgetNode& child_node = g_widgets[bucket.children[i]];
            WidgetSpec& child = child_node.spec;
            child.x = cursor_x;
            if (child.w <= 0) child.w = inner_w;
            if (child.h <= 0) child.h = (child.type == WidgetType::Button) ? 56 : 28;
            if (child_node.child_align == Align::Center) {
                child.x = cursor_x + (inner_w - child.w) / 2;
            } else if (child_node.child_align == Align::Right) {
                child.x = cursor_x + inner_w - child.w;
            }
            child.y = cursor_y;
            cursor_y += child.h + gap;
        }
    } else if (parent.spec.layout == LayoutType::Horizontal) {
        const int32_t slot_w = bucket.count > 0 ? (inner_w - static_cast<int32_t>((bucket.count - 1) * gap)) / static_cast<int32_t>(bucket.count) : inner_w;
        for (uint32_t i = 0; i < bucket.count; ++i) {
            WidgetSpec& child = g_widgets[bucket.children[i]].spec;
            child.x = cursor_x;
            child.y = cursor_y;
            if (child.w <= 0) child.w = slot_w;
            if (child.h <= 0) child.h = inner_h;
            cursor_x += child.w + gap;
        }
    } else if (parent.spec.layout == LayoutType::Grid) {
        // B8: honour `cols=N` / `rows=M` overrides. With neither set the
        // historical default of "2 cols, rows derived" kicks in. With cols
        // alone the row count is derived; with rows alone cols are derived;
        // with both set the explicit grid is used (extra children spill
        // outside the inner box, same as before).
        int32_t cols = parent.spec.layout_cols > 0
            ? parent.spec.layout_cols
            : (bucket.count > 1 ? 2 : 1);
        int32_t rows = parent.spec.layout_rows > 0
            ? parent.spec.layout_rows
            : static_cast<int32_t>((bucket.count + cols - 1) / cols);
        if (cols <= 0) cols = 1;
        if (rows <= 0) rows = 1;
        const int32_t cell_w = (inner_w - (cols - 1) * gap) / cols;
        const int32_t cell_h = (inner_h - (rows - 1) * gap) / rows;
        for (uint32_t i = 0; i < bucket.count; ++i) {
            WidgetSpec& child = g_widgets[bucket.children[i]].spec;
            const int32_t row = static_cast<int32_t>(i / cols);
            const int32_t col = static_cast<int32_t>(i % cols);
            child.x = cursor_x + col * (cell_w + gap);
            child.y = cursor_y + row * (cell_h + gap);
            if (child.w <= 0) child.w = cell_w;
            if (child.h <= 0) child.h = cell_h;
        }
    }
}

// ---- Reload safety ----------------------------------------------------------
// load_tsv parses straight into the live tables below. A reload from the HMI
// WebSocket / UDP upload or `ui_reload` that fails validation must leave the
// running UI untouched, so the tables are snapshotted first and put back on
// failure. Every validation failure happens before create_widget(), so the
// previous widget objects (never freed: bump heap) are still intact and the
// restored tables point at them again. Raw byte storage keeps the ~1.2 MB
// snapshot in .bss; a typed WidgetNode array would land in .data (+1 MB ELF).
template <typename T>
void snapshot_field(unsigned char*& p, T& value, bool save) {
    if (save) memcpy(p, static_cast<const void*>(&value), sizeof(T));
    else memcpy(static_cast<void*>(&value), p, sizeof(T));
    p += sizeof(T);
}

#define UI_TABLE_STATE(X)                                                      \
    X(g_widgets) X(g_widget_count) X(g_pages) X(g_page_count) X(g_actions)   \
    X(g_action_count) X(g_action_index) X(g_action_index_count)              \
    X(g_child_links) X(g_child_link_count) X(g_root_widget) X(g_active_page) \
    X(g_focusables) X(g_focus_orders) X(g_focus_pages) X(g_focusable_count)  \
    X(g_focus_index)                                                          \
    X(g_inputs) X(g_input_count) X(g_theme_tokens) X(g_theme_token_count)    \
    X(g_active_dialog)
#define UI_TABLE_SIZE(v) + sizeof(v)
constexpr size_t kTableSnapshotBytes = 0 UI_TABLE_STATE(UI_TABLE_SIZE);
#undef UI_TABLE_SIZE
alignas(16) static unsigned char g_table_snapshot[kTableSnapshotBytes];
static BuilderImage::RegistrySave g_registry_snapshot{};

void transfer_tables(bool save) {
    unsigned char* p = g_table_snapshot;
#define UI_TABLE_COPY(v) snapshot_field(p, v, save);
    UI_TABLE_STATE(UI_TABLE_COPY)
#undef UI_TABLE_COPY
    if (save) g_registry_snapshot = BuilderImage::save_registry();
    else BuilderImage::restore_registry(g_registry_snapshot);
}
#undef UI_TABLE_STATE

void reset_state() {
    cancel_held_jog();
    g_widget_count = 0;
    g_page_count = 0;
    g_action_count = 0;
    g_action_index_count = 0;
    g_child_link_count = 0;
    g_root_widget = nullptr;
    g_active_page = 0;
    g_focusable_count = 0;
    g_focus_index = -1;
    g_input_count = 0;
    g_theme_token_count = 0;
    BuilderImage::clear_registry();
    clear_error();
    memset(g_widgets, 0, sizeof(g_widgets));
    memset(g_pages, 0, sizeof(g_pages));
    memset(g_actions, 0, sizeof(g_actions));
    memset(g_child_links, 0, sizeof(g_child_links));
    memset(g_focus_orders, 0, sizeof(g_focus_orders));
    memset(g_inputs, 0, sizeof(g_inputs));
}

} // namespace

// A4: dialog Z-layer API. Definitions live at ui_builder namespace scope
// (matching the header declarations) so external callers — and set_page
// below — can call them unambiguously. They still reach into the anon-
// namespace state (g_active_dialog, g_pages, g_state_lock) via the
// enclosing-namespace promotion that the anon block provides.
int active_dialog_index() { return g_active_dialog; }

const char* active_dialog_id() {
    if (g_active_dialog < 0 || static_cast<uint32_t>(g_active_dialog) >= g_page_count) return "";
    return g_pages[g_active_dialog].id;
}

// C11: text-scale boost accessors.
uint32_t text_scale_boost() { return g_text_scale_boost; }
void set_text_scale_boost(uint32_t boost) {
    // Clamp to a sensible upper bound. scale=3 already renders 24x48 px
    // glyphs; +2 boost would push every widget's text past most page
    // panel widths. The CLI verb refuses higher values but a stray
    // caller still gets clamped here as a backstop.
    g_text_scale_boost = boost > 2 ? 2 : boost;
    if (g_root_widget) g_root_widget->mark_subtree_dirty();
}

// E21: introspection accessors for the cli `test ui` smoke harness.
uint32_t page_count() { return g_page_count; }

const char* page_id_at(uint32_t idx) {
    if (idx >= g_page_count) return "";
    return g_pages[idx].id;
}

bool page_is_dialog(uint32_t idx) {
    if (idx >= g_page_count) return false;
    return g_pages[idx].is_dialog;
}

void show_dialog(const char* id) {
    if (!id || !*id) return;
    int idx = find_page_index_by_id(id);
    if (idx < 0 || !g_pages[idx].is_dialog) return;
    StateGuard guard;
    cancel_held_jog();
    // Hide any other dialog that might still be shown (defensive — caller
    // shouldn't normally stack).
    for (uint32_t i = 0; i < g_page_count; ++i) {
        if (g_pages[i].is_dialog && g_pages[i].root && static_cast<int>(i) != idx) {
            g_pages[i].root->hide();
        }
    }
    g_active_dialog = idx;
    if (g_pages[idx].root) g_pages[idx].root->show();
    if (g_root_widget) g_root_widget->mark_subtree_dirty();
}

void hide_dialog() {
    StateGuard guard;
    if (g_active_dialog >= 0 && static_cast<uint32_t>(g_active_dialog) < g_page_count) {
        if (g_pages[g_active_dialog].root) g_pages[g_active_dialog].root->hide();
    }
    g_active_dialog = -1;
    // The backdrop covered every widget below it — force a full repaint of
    // the page that re-emerges underneath.
    if (g_root_widget) g_root_widget->mark_subtree_dirty();
}

WidgetSpec parse_widget(const char* record, size_t len) {
    WidgetSpec spec{};
    if (!record || len == 0 || *record == '#') return spec;

    const char* end = record + len;
    const char* type_end = record;
    while (type_end < end && *type_end != '\t' && *type_end != '\n') ++type_end;

    char type_buf[16] = {};
    const size_t type_len = static_cast<size_t>(type_end - record);
    if (type_len >= sizeof(type_buf)) return spec;
    memcpy(type_buf, record, type_len);
    type_buf[type_len] = '\0';
    if (parse_record_type(type_buf) != RecordType::Widget) return spec;
    spec.type = parse_type(type_buf);

    KeyValueField fields[24]{};
    const uint32_t field_count = parse_fields(record, len, fields, 24);
    for (uint32_t i = 0; i < field_count; ++i) {
        const char* key_buf = fields[i].key;
        const char* val_buf = fields[i].value;
        if (strcmp(key_buf, "id") == 0) copy_field(spec.id, sizeof(spec.id), val_buf, strlen(val_buf));
        else if (strcmp(key_buf, "text") == 0 || strcmp(key_buf, "title") == 0 || strcmp(key_buf, "src") == 0) {
            copy_field(spec.text, sizeof(spec.text), val_buf, strlen(val_buf));
        } else if (strcmp(key_buf, "parent") == 0) {
            copy_field(spec.parent_id, sizeof(spec.parent_id), val_buf, strlen(val_buf));
        } else if (strcmp(key_buf, "action") == 0) {
            copy_field(spec.action, sizeof(spec.action), val_buf, strlen(val_buf));
        } else if (strcmp(key_buf, "bind") == 0) {
            copy_field(spec.bind, sizeof(spec.bind), val_buf, strlen(val_buf));
        } else if (strcmp(key_buf, "focus") == 0) spec.focus_order = simple_atoi(val_buf);
        else if (strcmp(key_buf, "x") == 0) spec.x = simple_atoi(val_buf);
        else if (strcmp(key_buf, "y") == 0) spec.y = simple_atoi(val_buf);
        else if (strcmp(key_buf, "w") == 0) spec.w = simple_atoi(val_buf);
        else if (strcmp(key_buf, "h") == 0) spec.h = simple_atoi(val_buf);
        else if (strcmp(key_buf, "min") == 0) spec.min_val = simple_atof(val_buf);
        else if (strcmp(key_buf, "max") == 0) spec.max_val = simple_atof(val_buf);
        else if (strcmp(key_buf, "value") == 0) spec.value = simple_atof(val_buf);
        else if (strcmp(key_buf, "font") == 0 || strcmp(key_buf, "size") == 0) spec.font_size = parse_font_size(val_buf);
        else if (strcmp(key_buf, "color") == 0) spec.color = parse_color(val_buf);
        else if (strcmp(key_buf, "bg") == 0) spec.bg_color = parse_color(val_buf);
        else if (strcmp(key_buf, "border") == 0) spec.border_color = parse_color(val_buf);
        else if (strcmp(key_buf, "layout") == 0) spec.layout = parse_layout(val_buf);
        else if (strcmp(key_buf, "align") == 0) {
            spec.align = parse_align(val_buf);
            spec.align_explicit = true;
        }
        else if (strcmp(key_buf, "scale") == 0) {
            const int32_t n = simple_atoi(val_buf);
            spec.text_scale = n > 0 ? static_cast<uint32_t>(n) : 1U;
        }
        else if (strcmp(key_buf, "active_if") == 0) {
            copy_field(spec.active_if, sizeof(spec.active_if), val_buf, strlen(val_buf));
        }
        else if (strcmp(key_buf, "hold") == 0) {
            // D18: hold-to-confirm. Non-zero hold_ms makes the button
            // require a sustained touch >= N ms before lifting.
            const int32_t n = simple_atoi(val_buf);
            spec.hold_ms = n > 0 ? n : 0;
        }
        // B8: layout overrides on Container/Panel widgets.
        else if (strcmp(key_buf, "cols") == 0) {
            const int32_t n = simple_atoi(val_buf);
            spec.layout_cols = n > 0 ? n : 0;
        }
        else if (strcmp(key_buf, "rows") == 0) {
            const int32_t n = simple_atoi(val_buf);
            spec.layout_rows = n > 0 ? n : 0;
        }
        else if (strcmp(key_buf, "spacing") == 0 || strcmp(key_buf, "gap") == 0) {
            const int32_t n = simple_atoi(val_buf);
            spec.layout_gap = n >= 0 ? n : 0;
        }
        else if (strcmp(key_buf, "pad") == 0) {
            const int32_t n = simple_atoi(val_buf);
            spec.layout_pad = n >= 0 ? n : -1;
        }
    }
    return spec;
}

bool build_ui(const WidgetSpec* specs, uint32_t count) {
    reset_state();
    if (!specs || count == 0 || count > MAX_WIDGETS) return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (specs[i].type == WidgetType::Unknown) continue;
        if (!add_widget_to_state(specs[i], -1, 0)) return false;
    }
    if (!resolve_relationships(0)) return false;
    if (!validate_actions(0)) return false;
    build_action_index();
    for (uint32_t i = 0; i < g_widget_count; ++i) apply_layout(static_cast<int>(i));
    static BuilderRoot root;
    root.clear_children();
    reset_widget_arena();
    for (uint32_t i = 0; i < g_widget_count; ++i) g_widgets[i].widget = create_widget(g_widgets[i].spec, g_widgets[i].page);
    g_root_widget = &root;
    for (uint32_t i = 0; i < g_widget_count; ++i) {
        if (!g_widgets[i].widget) continue;
        if (g_widgets[i].parent >= 0) {
            auto* parent_widget = g_widgets[g_widgets[i].parent].widget;
            if (parent_widget) static_cast<Container*>(parent_widget)->add_child(g_widgets[i].widget);
        } else {
            root.add_child(g_widgets[i].widget);
        }
    }
    return true;
}

// Parses `buf` into the live tables and builds the widget tree. Caller holds
// g_state_lock and has snapshotted the tables (see load_tsv). `keep_page` is
// the page to stay on if the new UI still has it.
static bool load_tsv_unguarded(const char* buf, size_t len, const char* keep_page) {
    reset_state();
    if (!buf || len == 0) {
        set_error(0, "empty tsv");
        return false;
    }

    int current_page = -1;
    uint32_t line_no = 0;
    for (size_t offset = 0; offset < len;) {
        const char* line = buf + offset;
        const char* end = line;
        ++line_no;
        while (offset < len && *end != '\n') {
            ++end;
            ++offset;
        }
        if (offset < len && buf[offset] == '\n') ++offset;
        // Tolerate CRLF: a Windows checkout (core.autocrlf) or a card
        // edited on Windows hands us "\r\n" line ends. Without this a blank
        // line became a record of type "\r" and the whole UI failed to load.
        if (end > line && end[-1] == '\r') --end;
        const size_t line_len = static_cast<size_t>(end - line);
        if (line_len == 0 || *line == '#') continue;

        char type_buf[16] = {};
        const char* type_end = line;
        while (type_end < end && *type_end != '\t' && *type_end != '\n') ++type_end;
        const size_t type_len = static_cast<size_t>(type_end - line);
        if (type_len == 0 || type_len >= sizeof(type_buf)) {
            set_error(line_no, "invalid record type");
            return false;
        }
        memcpy(type_buf, line, type_len);
        type_buf[type_len] = '\0';

        const RecordType record_type = parse_record_type(type_buf);
        if (record_type == RecordType::Unknown) {
            char msg[64];
            kernel::util::k_snprintf(msg, sizeof(msg), "unknown record type '%s'", type_buf);
            set_error(line_no, msg);
            return false;
        }
        if (record_type == RecordType::Theme) {
            // C10: theme record. Every k=v pair on the line registers a
            // named color token. Subsequent widget records can reference
            // it as `bg=$key` / `color=$key` / `border=$key`.
            KeyValueField fields[32]{};
            const uint32_t field_count = parse_fields(line, line_len, fields, 32);
            for (uint32_t i = 0; i < field_count; ++i) {
                if (!fields[i].key[0]) continue;
                const uint32_t color = parse_color(fields[i].value);
                if (!set_theme_token(fields[i].key, color)) {
                    set_error(line_no, "theme token limit exceeded");
                    return false;
                }
            }
            continue;
        }
        if (record_type == RecordType::Page || record_type == RecordType::Dialog) {
            if (g_page_count >= MAX_PAGES) {
                set_error(line_no, "page limit exceeded");
                return false;
            }
            PageSpec& page = g_pages[g_page_count];
            page.first_widget = g_widget_count;
            page.widget_count = 0;
            page.is_dialog = (record_type == RecordType::Dialog);
            KeyValueField fields[8]{};
            const uint32_t field_count = parse_fields(line, line_len, fields, 8);
            if (const char* id = field_value(fields, field_count, "id")) {
                copy_field(page.id, sizeof(page.id), id, strlen(id));
            }
            if (const char* title = field_value(fields, field_count, "title")) {
                copy_field(page.title, sizeof(page.title), title, strlen(title));
            }
            if (page.id[0] == '\0') {
                set_error(line_no, "page record requires id");
                return false;
            }
            if (page_has_duplicate_id(page.id)) {
                set_error(line_no, "duplicate page id");
                return false;
            }
            current_page = static_cast<int>(g_page_count++);
            continue;
        }
        if (record_type == RecordType::Include) {
            // B7: bump the field count to 12 so an include can carry up to
            // 11 ${arg} bindings alongside the required `page=...`. Any
            // unused slot stays zero-initialised and gets skipped by
            // substitute_template_args.
            KeyValueField fields[12]{};
            const uint32_t field_count = parse_fields(line, line_len, fields, 12);
            if (!include_page_into_current(field_value(fields, field_count, "page"),
                                           current_page, line_no, fields, field_count)) {
                return false;
            }
            continue;
        }
        if (record_type == RecordType::Child) {
            KeyValueField fields[6]{};
            const uint32_t field_count = parse_fields(line, line_len, fields, 6);
            const char* parent = field_value(fields, field_count, "parent");
            const char* widget = field_value(fields, field_count, "widget");
            Align align = parse_align(field_value(fields, field_count, "align"));
            if (!add_child_link(parent, widget, align, line_no)) return false;
            continue;
        }
        if (record_type == RecordType::Action) {
            if (g_action_count >= MAX_ACTIONS) {
                set_error(line_no, "action limit exceeded");
                return false;
            }
            ActionSpec& action = g_actions[g_action_count];
            KeyValueField fields[8]{};
            const uint32_t field_count = parse_fields(line, line_len, fields, 8);
            if (const char* widget = field_value(fields, field_count, "widget")) {
                copy_field(action.widget_id, sizeof(action.widget_id), widget, strlen(widget));
            }
            if (const char* target = field_value(fields, field_count, "target")) {
                copy_field(action.target, sizeof(action.target), target, strlen(target));
            }
            action.event = parse_event(field_value(fields, field_count, "event"));
            if (action.widget_id[0] == '\0' || action.target[0] == '\0' || action.event == BuilderEvent::None) {
                set_error(line_no, "action record requires widget, event, and target");
                return false;
            }
            ++g_action_count;
            continue;
        }
        if (record_type == RecordType::Widget) {
            WidgetSpec spec = parse_widget(line, line_len);
            if (!add_widget_to_state(spec, current_page, line_no)) return false;
        }
    }

    if (g_widget_count == 0) {
        set_error(line_no, "tsv did not define any widgets");
        return false;
    }
    if (!resolve_relationships(line_no)) return false;
    if (!validate_actions(line_no)) return false;
    build_action_index();

    for (uint32_t i = 0; i < g_widget_count; ++i) apply_layout(static_cast<int>(i));

    // Point of no return: nothing below can fail. Detach the previous tree
    // from the (static) root first, then recycle its arena for the new one.
    static BuilderRoot root;
    root.clear_children();
    reset_widget_arena();
    for (uint32_t i = 0; i < g_widget_count; ++i) {
        g_widgets[i].widget = create_widget(g_widgets[i].spec, g_widgets[i].page);
        if (g_widgets[i].page >= 0 && g_widgets[i].parent < 0 &&
            (g_widgets[i].spec.type == WidgetType::Panel || g_widgets[i].spec.type == WidgetType::Container) &&
            g_pages[g_widgets[i].page].root == nullptr) {
            g_pages[g_widgets[i].page].root = g_widgets[i].widget;
            if (g_pages[g_widgets[i].page].id[0] == '\0') {
                copy_field(g_pages[g_widgets[i].page].id, sizeof(g_pages[g_widgets[i].page].id),
                           g_widgets[i].spec.id, strlen(g_widgets[i].spec.id));
            }
        }
    }

    for (uint32_t i = 0; i < g_widget_count; ++i) {
        if (g_widgets[i].page >= 0 && g_widgets[i].parent < 0 &&
            g_pages[g_widgets[i].page].root != nullptr &&
            g_pages[g_widgets[i].page].root != g_widgets[i].widget) {
            for (uint32_t j = 0; j < g_widget_count; ++j) {
                if (g_widgets[j].widget == g_pages[g_widgets[i].page].root) {
                    g_widgets[i].parent = static_cast<int>(j);
                    break;
                }
            }
        }
    }

    g_root_widget = &root;

    for (uint32_t i = 0; i < g_widget_count; ++i) {
        if (!g_widgets[i].widget) continue;
        if (g_widgets[i].parent >= 0) {
            auto* parent_widget = g_widgets[g_widgets[i].parent].widget;
            if (parent_widget) static_cast<Container*>(parent_widget)->add_child(g_widgets[i].widget);
        } else if (g_widgets[i].page < 0) {
            root.add_child(g_widgets[i].widget);
        }
    }

    for (uint32_t i = 0; i < g_page_count; ++i) {
        if (!g_pages[i].root) {
            for (uint32_t j = 0; j < g_widget_count; ++j) {
                if (g_widgets[j].page == static_cast<int>(i) && g_widgets[j].parent < 0) {
                    g_pages[i].root = g_widgets[j].widget;
                    break;
                }
            }
        }
        if (g_pages[i].root) root.add_child(g_pages[i].root);
    }

    // A4: hide every dialog root at boot. set_active_page leaves dialog
    // visibility alone (so a runtime show_dialog isn't undone by a peer
    // page switch), which means initial visibility must be set explicitly.
    for (uint32_t i = 0; i < g_page_count; ++i) {
        if (g_pages[i].is_dialog && g_pages[i].root) g_pages[i].root->hide();
    }
    g_active_dialog = -1;

    // Stay on the operator's page if the new UI still has it (live-preview
    // edits shouldn't bounce the view); otherwise the first regular
    // (non-dialog) page. A TSV that starts with a dialog falls through to
    // the first page.
    int start_page = -1;
    if (keep_page && *keep_page) {
        const int idx = find_page_index_by_id(keep_page);
        if (idx >= 0 && !g_pages[idx].is_dialog && !g_pages[idx].is_template) start_page = idx;
    }
    // Include-only template pages (bottom_nav) are skipped: booting onto one
    // showed the operator a blank screen with just the nav bar.
    for (uint32_t i = 0; start_page < 0 && i < g_page_count; ++i) {
        if (!g_pages[i].is_dialog && !g_pages[i].is_template) start_page = static_cast<int>(i);
    }
    for (uint32_t i = 0; start_page < 0 && i < g_page_count; ++i) {
        if (!g_pages[i].is_dialog) start_page = static_cast<int>(i);
    }
    if (start_page >= 0) set_active_page_locked(start_page);
    return g_root_widget != nullptr;
}

bool load_tsv(const char* buf, size_t len) {
    // Held for the whole rebuild: the UI thread (and CLI / HMI renders)
    // must never walk half-built tables.
    StateGuard guard;
    char keep_page[MAX_FIELD_LEN] = {};
    if (g_active_page >= 0 && static_cast<uint32_t>(g_active_page) < g_page_count) {
        copy_field(keep_page, sizeof(keep_page), g_pages[g_active_page].id,
                   strlen(g_pages[g_active_page].id));
    }
    transfer_tables(true);
    if (load_tsv_unguarded(buf, len, keep_page)) return true;
    // Rejected: put the previous UI back (g_last_error / line survive — they
    // are not part of the snapshot) and repaint it in full.
    transfer_tables(false);
    if (g_root_widget) g_root_widget->mark_subtree_dirty();
    return false;
}

Widget* root_widget() {
    return g_root_widget;
}

bool set_page(const char* page_id) {
    const int idx = find_page_index_by_id(page_id);
    if (idx < 0) return false;
    // CLI `ui_page <id>` accepts dialogs too — useful for screenshot
    // capture and for kernel-side testing. Regular pages route through
    // set_active_page; dialogs route through show_dialog so the modal
    // semantics (backdrop, page underneath frozen) still apply.
    if (g_pages[idx].is_dialog) {
        show_dialog(g_pages[idx].id);
    } else {
        // Closing any open dialog when navigating to a regular page keeps
        // the operator out of stuck-modal states from CLI navigation.
        if (g_active_dialog >= 0) hide_dialog();
        set_active_page(idx);
    }
    return true;
}

const char* active_page_id() {
    if (g_active_page < 0 || static_cast<uint32_t>(g_active_page) >= g_page_count) return "";
    return g_pages[g_active_page].id;
}

const char* last_error() {
    return g_last_error;
}

uint32_t last_error_line() {
    return g_last_error_line;
}

void lock_state() noexcept   { acquire_state_lock(); }
void unlock_state() noexcept { g_state_lock.release_general(); }

bool machine_view_set_override(const char* link, float value) {
    StateGuard guard;
    return BuilderImage::set_override(link, value);
}

bool keyboard_focus_active() {
    return g_focus_index >= 0 && focus_reachable(static_cast<uint32_t>(g_focus_index));
}

void clear_keyboard_focus() {
    StateGuard guard;
    move_focus_to(-1);
}

void machine_view_zoom(float factor) {
    StateGuard guard;
    view_zoom_all(factor);
}

void machine_view_set_shade_mode(uint8_t mode) {
    StateGuard guard;
    BuilderImage::set_shade_mode(mode);
}

uint8_t machine_view_shade_mode() {
    StateGuard guard;
    return BuilderImage::shade_mode();
}

void machine_view_clear_overrides() {
    StateGuard guard;
    BuilderImage::clear_overrides();
}

void machine_view_dump(kernel::hal::UARTDriverOps* uart) {
    if (!uart) return;
    StateGuard guard;
    BuilderImage::dump(uart);
}

bool widget_center(const char* id, int32_t& x, int32_t& y) {
    StateGuard guard;
    const int idx = id ? find_widget_index_by_id(id) : -1;
    if (idx < 0 || !g_widgets[idx].widget) return false;
    const Widget& w = *g_widgets[idx].widget;
    x = w.x() + static_cast<int32_t>(w.width() / 2);
    y = w.y() + static_cast<int32_t>(w.height() / 2);
    return true;
}

void tick() {
    cnc::mdi::g_service.tick();
    service_held_jog();
    // Same lock as render: tick walks the widget tree, which a CLI / HMI
    // render_ui_once on another thread may be walking too. (Nothing below
    // runs actions, so the non-recursive lock can't self-deadlock.)
    StateGuard guard;
    snapcache::invalidate();   // one fresh snapshot of each kind per tick
    for (uint32_t i = 0; i < g_input_count; ++i) {
        if (g_inputs[i]) g_inputs[i]->tick_feedback();
    }
    // Bind-driven dirty: each bound widget compares its current value
    // against an internal cache and calls mark_dirty() only when the
    // value changed. Container::poll_bind_dirty() descends into visible
    // children, so invisible pages don't pay for the walk. Replaces the
    // prior blanket mark_subtree_dirty() that forced every widget on
    // every page to re-render every 100 ms and defeated the present-skip
    // optimization in splash.cpp's main UI loop.
    if (g_root_widget) g_root_widget->poll_bind_dirty();
}

} // namespace ui_builder
