// SPDX-License-Identifier: MIT OR Apache-2.0
// UI Builder TSV specification. Web tool exports this format,
// kernel parses at boot to construct widget tree.
//
// Format: one record per line, tab-separated
//   type    key=value    key=value ...
//
// Widget types:
//   label      text=    x= y= w= h= color= font= size=
//   button     text=    x= y= w= h= color= bg= action=
//   container  id=     x= y= w= h= bg=
//   panel      id=     x= y= w= h= bg= border= title=
//   slider     min=    max= value= x= y= w= h= bind= focus=
//   input      x=     y= w= h= maxlen= bind= focus=
//   progress   x=     y= w= h= max= color= bg= bind=
//   image      src=    x= y= w= h=
//   graph      x=     y= w= h= type= bind= max=
//
// Layout:
//   panel/container ... layout=horizontal|vertical|grid
//                       [cols=N rows=M]   (grid: override the 2×N default)
//                       [spacing=N|gap=N] (override the 12 px inter-child gap)
//                       [pad=N]           (override the 16 px inner padding;
//                                          pad=0 packs children flush)
//   child     parent=    widget=   align=left|center|right
//
// Events:
//   action    widget=    event=click|timer|change  target=page
//
// Pages:
//   page      id=     title=
//   include   page=template_page  [arg1=value1 arg2=value2 ...]   (B7)
//
// Include args (B7):
//   Cloned widget fields scan for `${arg}` placeholders and substitute
//   the matching include-arg value. Unmatched placeholders stay literal
//   so a typo surfaces at render time instead of silently expanding to
//   empty. Substitution runs on text/id/action/bind/parent/active_if
//   BEFORE the per-include id prefix is applied, so `${arg}` can drive
//   widget ids too. Up to 11 args per include after the required `page=`.
//
// Useful extra fields:
//   align=left|center|right
//   bind=mode|alarm|prompt|cycle_progress|torque|feed|spindle|program_name|program_count|program_blocks|program_bytes|preview_points|work_name|tool_name|work_offset:x|work_offset:y|work_offset:z|work_offset:a|tool_length|tool_radius|tool_wear|axis:x|axis:y|axis:z|axis:a|macro_name|macro_active|macro_status|macro_step|macro_count|macro_message|probe_x|probe_y|probe_z|probe_done|probe_stylus|probe_center_x|probe_center_y|probe_size_x|probe_size_y|probe_shift_x|probe_shift_y|probe_shift_z|probe_sphere_ready|probe_sphere_points
//   action=page:position|page:program|page:offsets|page:ethercat|page:alarms|page:setup
//   action=demo:cycle|demo:hold|demo:reset|demo:home|demo:jog+|demo:jog-
//
// Colors: #RRGGBB or name (red, green, blue, black, white, etc)
//         or $token where token is defined by a top-level
//         `theme name=#hex name=#hex ...` record (C10).
// Font sizes: small=12, medium=16, large=24, xlarge=32
//
// Example:
// page	id=main	title=Main
// panel	id=main	x=0	y=0	w=540	h=1920	layout=vertical
//   button	text=Start	x=20	y=100	w=500	h=80	color=#2563eb	action=goto:run
//   button	text=Setup	x=20	y=200	w=500	h=80	color=#059669	action=goto:setup
//   label	text=miniOS	x=20	y=50	w=500	h=40	color=#6b7280	font=large
//   slider	min=0	max=100	value=50	x=20	y=400	w=500
//   progress	max=100	value=75	x=20	y=500	w=500
//
// Embedded via devices/embedded_ui.tsv - loaded at boot

#ifndef UI_BUILDER_TSV_HPP
#define UI_BUILDER_TSV_HPP

#include <cstdint>
#include <cstddef>

namespace kernel::hal { struct UARTDriverOps; }

namespace kernel::ui {
class Widget;
}

namespace ui_builder {

// embedded_ui.tsv has ~953 widgets / ~169 actions raw, and 20 pages each
// `include page=bottom_nav` — include_page_into_current clones bottom_nav's
// widgets and actions into every including page. As bottom_nav grew to
// host the D17 status strip (10 labels: alarms/mode/wcs/program/page),
// the working set climbed from ~1113 to ~1313 widgets and overran the
// previous MAX_WIDGETS=1280 cap — load_tsv aborted halfway through and
// every page rendered the blank-fallback. Bump to 1536 for headroom;
// add ~140 KB to .bss against the 128 MB image. The next time
// bottom_nav grows another row, raise here.
// 3072 since the page SPINDLE: 2560 were full, and one widget too many leaves the panel without any page.
constexpr uint32_t MAX_WIDGETS = 3072;
constexpr uint32_t MAX_PAGES = 40;
constexpr uint32_t MAX_ACTIONS = 768;
constexpr uint32_t MAX_CHILD_LINKS = 256;
constexpr uint32_t MAX_FIELD_LEN = 96;

// Widget types
enum class WidgetType : uint8_t {
    Unknown = 0,
    Label,
    Button,
    Container,
    Panel,
    Slider,
    Input,
    Progress,
    Image,
    Graph,
};

// Layout types
enum class LayoutType : uint8_t {
    None = 0,
    Horizontal,
    Vertical,
    Grid,
};

enum class Align : uint8_t {
    Left = 0,
    Center,
    Right,
};

// Event types
enum class EventType : uint8_t {
    None = 0,
    Click,
    Timer,
    Change,
    TouchDown,
    TouchUp,
};

// Parse state - built from TSV
struct WidgetSpec {
    WidgetType type = WidgetType::Unknown;
    int32_t x = 0;
    int32_t y = 0;
    int32_t w = 0;
    int32_t h = 0;
    LayoutType layout = LayoutType::None;
    Align align = Align::Left;
    bool align_explicit = false;
    uint32_t color = 0xFF000000;  // ARGB
    uint32_t bg_color = 0x00000000; // 0 => use widget default
    uint32_t border_color = 0x00000000;
    uint32_t font_size = 16;
    char text[MAX_FIELD_LEN] = {};
    char id[MAX_FIELD_LEN] = {};
    char action[MAX_FIELD_LEN] = {};
    char bind[MAX_FIELD_LEN] = {};
    char parent_id[MAX_FIELD_LEN] = {};
    char active_if[MAX_FIELD_LEN] = {};  // "<bind>:<int>" -> brighten bg when binder value matches
    int32_t focus_order = 0;
    float min_val = 0;
    float max_val = 100;
    float value = 0;
    uint32_t text_scale = 1;  // Label + Button: integer pixel scale for draw_text_scaled

    // B8: layout overrides for Container/Panel widgets that set layout=...
    // 0 means "use the default" so existing TSV keeps working unchanged.
    //   layout=grid    — cols default 2, rows derived from child count.
    //                    Set `cols=N rows=M` to override.
    //   layout=horizontal|vertical — `spacing=N` overrides the 12 px gap,
    //                    `pad=N` overrides the 16 px inner padding.
    int32_t layout_cols = 0;
    int32_t layout_rows = 0;
    int32_t layout_gap  = 0;
    int32_t layout_pad  = -1;  // negative sentinel: keep the default 16

    // D18: hold-to-confirm. 0 = single-tap fires the action (default,
    // unchanged). Non-zero = the operator must keep the touch on the
    // button for >= hold_ms milliseconds before lifting; a release
    // before then suppresses the action. Used for verbs that start or
    // discard something (restart, abort). Ignored for stop and jog targets,
    // which act on press. The button paints an amber overlay while held to
    // signal "keep holding".
    int32_t hold_ms = 0;
};

// Parse TSV record into WidgetSpec
WidgetSpec parse_widget(const char* record, size_t len);

// Build widget tree from specs - called at boot
bool build_ui(const WidgetSpec* specs, uint32_t count);
bool load_tsv(const char* buf, size_t len);
kernel::ui::Widget* root_widget();
bool set_page(const char* page_id);
const char* active_page_id();
const char* last_error();
uint32_t last_error_line();
void tick();

// Acquire/release the UI state lock. Held during set_active_page's
// show/hide cascade and across every whole-tree render (the UI loop and
// render_ui_once from the CLI / HMI threads), so two threads never walk the
// tree or the shared GLES preview state at once. Waiters yield rather than
// spin. Not recursive: never call set_page / show_dialog from render().
// When TSV hot-reload lands (rebuilding g_widgets / g_pages), extend this
// protection over the rebuild and any future tree-mutation entry points.
void lock_state() noexcept;
void unlock_state() noexcept;

// Keyboard focus: true while a control on the visible page/dialog holds
// focus (Tab, or a tap on a button/input). The input pump stops driving the
// virtual pointer from the keyboard while this holds, so Enter/Space act on
// the focused control only. Esc clears it.
bool keyboard_focus_active();
void clear_keyboard_focus();

// Machine-view pose preview. A per-link override (mm or deg, by chain link
// name) replaces the live motion position in the GLES machine view until it
// is cleared, so a pose can be inspected without drives. Setting returns
// false for an unknown link. The dump prints every link's position, the
// world origin and the tool pose.
bool machine_view_set_override(const char* link, float value);
void machine_view_clear_overrides();
void machine_view_dump(kernel::hal::UARTDriverOps* uart);
// Multiply every GLES view's zoom (1.0 = fit the machine; < 1 moves in).
void machine_view_zoom(float factor);

// 3D viewport shading mode for `gles1:machine` and `gles1:program`.
// ShadedEdges (default) renders Z-buffered studio-lit solids overlaid with
// depth-tested CAD crease edges; Shaded renders solids only; Wireframe
// renders the classic CAD wireframe.
enum class ShadeMode : uint8_t {
    ShadedEdges = 0,
    Shaded      = 1,
    Wireframe   = 2,
};
void    machine_view_set_shade_mode(uint8_t mode);
uint8_t machine_view_shade_mode();

// A4: dialog Z-layer API. Dialogs are declared in the TSV via `dialog
// id=foo title=...` (same shape as `page`) and behave as a modal layer
// above the active page. show_dialog(id) makes the dialog visible and
// causes BuilderRoot::render to paint a translucent backdrop over the
// page underneath; hide_dialog() removes the dialog and triggers a
// page re-render. Action targets `dialog:show:<id>` and `dialog:close`
// route through the same API. set_active_page refuses to switch into
// a dialog so an accidental `goto:<dialog_id>` can't trap the
// operator in a modal with no exit.
void show_dialog(const char* id);
void hide_dialog();
int  active_dialog_index();
const char* active_dialog_id();

// C11: text-scale boost. Adds a constant N (≥ 0) to every widget's
// `text_scale` at render time. 0 (default) keeps the legacy rendering.
// 1 bumps every label/button glyph up one step (8x16 → 16x32 → ...).
// Operators with poor vision toggle via the `ui_scale` CLI verb.
// Overflow risk acknowledged: widgets clip when their text outgrows the
// declared bounds. Trade-off documented inline.
uint32_t text_scale_boost();
void     set_text_scale_boost(uint32_t boost);

// E21: introspection for the bind-exercise smoke test in cli.cpp's
// `test ui` subtest. Iterates every TSV-declared page (including
// dialogs) and lets the test confirm set_page + render_ui_once
// succeeds for each one without crashing. Catches regressions like
// the axis_words[5] typo PR #20 fixed.
uint32_t    page_count();
const char* page_id_at(uint32_t idx);
bool        page_is_dialog(uint32_t idx);

// Screen centre of a widget, so `test stop` can press the real buttons
// through root_widget()->on_event().
bool        widget_center(const char* id, int32_t& x, int32_t& y);

}

#endif // UI_BUILDER_TSV_HPP
