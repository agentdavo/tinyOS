// SPDX-License-Identifier: MIT OR Apache-2.0
// Minimal fixed-function renderer scaffold for kernel bring-up.

#ifndef RENDER_GLES1_HPP
#define RENDER_GLES1_HPP

#include <cstddef>
#include <cstdint>

namespace render::gles1 {

struct Vec2f {
    float x;
    float y;
};

struct Vec3f {
    float x;
    float y;
    float z;
};

struct Vec4f {
    float x;
    float y;
    float z;
    float w;
};

struct Color4u8 {
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t a;
};

struct Color4f {
    float r;
    float g;
    float b;
    float a;
};

struct Mat4 {
    float m[16];

    static Mat4 identity();
};

struct Vertex {
    Vec3f position;
    Vec3f normal;
    Vec2f uv;
    Color4u8 color;
};

struct Material {
    Color4f ambient{0.2f, 0.2f, 0.2f, 1.0f};
    Color4f diffuse{0.8f, 0.8f, 0.8f, 1.0f};
    Color4f specular{0.0f, 0.0f, 0.0f, 1.0f};
    float shininess = 0.0f;
    float metallic = 0.0f;
    float rim_strength = 0.0f;
    Color4f rim_color{0.65f, 0.82f, 1.0f, 1.0f};
};

// Modern 3-point + hemisphere studio lighting rig.
// `key_dir` and `fill_dir` are world-space direction vectors pointing TOWARD
// each directional light (Z-up CNC convention: +X right, -Y front, +Z up).
// Transformed into eye space via `view_` once per `draw_mesh_solid` call;
// hemisphere ambient blends `ground_ambient` -> `sky_ambient` along world +Z.
struct StudioLighting {
    Vec3f   key_dir{0.55f, -0.45f, 0.70f};
    Color4f key_color{1.0f, 0.97f, 0.92f, 1.0f};
    float   key_intensity = 1.05f;
    Vec3f   fill_dir{-0.70f, 0.40f, 0.35f};
    Color4f fill_color{0.55f, 0.72f, 0.95f, 1.0f};
    float   fill_intensity = 0.45f;
    Color4f sky_ambient{0.24f, 0.30f, 0.40f, 1.0f};
    Color4f ground_ambient{0.08f, 0.10f, 0.14f, 1.0f};
    bool    enabled = false;
};

struct Light {
    Vec3f position{0.0f, 1.0f, 1.0f};
    Color4f ambient{0.2f, 0.2f, 0.2f, 1.0f};
    Color4f diffuse{0.8f, 0.8f, 0.8f, 1.0f};
    Color4f specular{0.5f, 0.5f, 0.5f, 1.0f};
};

struct MeshView {
    const Vertex* vertices = nullptr;
    size_t vertex_count = 0;
    const uint16_t* indices = nullptr;
    size_t index_count = 0;
    // Optional deduplicated feature-edge index pairs [v0, v1, ...].
    // When non-null, draw_mesh_wireframe draws these instead of all 3*tris
    // triangle edges, cutting line count by 2-5x and removing flat diagonals.
    const uint16_t* edges = nullptr;
    size_t edge_index_count = 0;
};

// Optional side-table so legacy 4-field MeshView callers automatically pick up
// deduplicated edge lists built by render::machine without changing call sites.
void register_mesh_edges(const uint16_t* indices, const uint16_t* edges, size_t edge_index_count) noexcept;
void unregister_mesh_edges(const uint16_t* indices) noexcept;
// Optional side-table for per-segment move modes (1=rapid/dashed, 2=linear, 3=arc)
// keyed by a Preview's points pointer so draw_polyline automatically styles rapids vs cuts.
void register_polyline_modes(const Vec3f* points, const uint8_t* modes, size_t count) noexcept;

struct FramebufferView {
    uint32_t* pixels = nullptr;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride_pixels = 0;
    // Optional depth buffer covering the same `width × height` sub-rect.
    // When non-null, draw_mesh_solid runs a per-pixel Z-test (less = closer
    // wins); when null the rasterizer falls back to last-writes-win behaviour.
    // depth_stride_pixels is independent from stride_pixels so callers can
    // back the depth with a tightly-packed widget-local buffer (stride=width)
    // instead of paying for a full-framebuffer-sized depth allocation.
    // Caller owns the storage; clear() resets it to the far-plane sentinel.
    float* depth = nullptr;
    uint32_t depth_stride_pixels = 0;
};

class Renderer {
public:
    void bind_framebuffer(FramebufferView fb);
    void clear(uint32_t argb);
    // Vertical smooth studio gradient clear (top_argb at y=0 -> bottom_argb at
    // y=height-1) plus depth clear to 1.0f when a depth buffer is attached.
    void clear_gradient(uint32_t top_argb, uint32_t bottom_argb);

    void set_model_matrix(const Mat4& mat);
    void set_view_matrix(const Mat4& mat);
    void set_projection_matrix(const Mat4& mat);
    void set_flat_color(Color4u8 color);

    void set_material(const Material& mat);
    void set_light(const Light& light);
    void set_studio_lighting(const StudioLighting& studio);
    void set_two_sided_lighting(bool enable);
    // When enabled and framebuffer_.depth != nullptr, line primitives
    // (draw_clip_segment / draw_mesh_wireframe / draw_ground_grid) interpolate
    // depth and reject pixels where (z01 - z_bias) > depth[x], leaving the
    // depth buffer unmodified so CAD crease edges overlay cleanly on solids.
    void set_line_depth_test(bool enable, float z_bias = 0.002f);

    // Toggle back-face culling. Front-face winding is fixed: world-space CCW
    // (the OBJ/STL convention). With the renderer's Y-flipped viewport this
    // maps to a positive screen-space edge_function; back-faces have
    // non-positive area and are skipped when culling is on. Default: on.
    void set_cull_backfaces(bool enable);

    bool draw_mesh_wireframe(const MeshView& mesh);
    bool draw_mesh_solid(const MeshView& mesh);
    bool draw_polyline(const Vec3f* points, size_t point_count, Color4u8 color);
    // Styled toolpath polyline: `modes[i]` gives the move type arriving at
    // `points[i]` (1=rapid/dashed, 2=linear feed, 3=arc feed; else feed_color).
    bool draw_polyline_modes(const Vec3f* points, const uint8_t* modes, size_t point_count,
                             Color4u8 rapid_color, Color4u8 feed_color, Color4u8 arc_color);
    // Draws an RGB XYZ coordinate triad at `origin` in current model space.
    bool draw_axes_triad(const Vec3f& origin, float length);
    // Draws a 12-edge wireframe axis-aligned bounding box in current model space.
    bool draw_bbox(const Vec3f& lo, const Vec3f& hi, Color4u8 color);
    // Draws an XY reference grid at `z = z_plane` spanning [-half_extent, +half_extent]
    // in current model space (set model = identity for world-space studio floor).
    bool draw_ground_grid(float z_plane, float half_extent, float step,
                          Color4u8 major_color, Color4u8 minor_color);

    // True when compiled with RISC-V Vector (__riscv_vector) acceleration.
    static bool is_rvv_enabled() noexcept;

private:
    struct ScreenPoint {
        int32_t x;
        int32_t y;
        float z;
        bool valid;
    };

    struct RasterVertex {
        float x;
        float y;
        float z;
        // 1 / clip-space w, for perspective-correct attribute
        // interpolation. Per-pixel attribute = (sum of w_i * attr_i *
        // inv_w_i) / (sum of w_i * inv_w_i), which recovers the
        // world-space-linear attribute across screen-space-non-linear
        // foreshortened triangles.
        float inv_w;
        Color4f color;
        bool valid;
    };

    // Clipper-stage vertex. Carries clip-space position + eye-space pos
    // and normal + base colour so Sutherland-Hodgman near-plane clip can
    // lerp every attribute along an edge before the screen-mapping +
    // shading stages run on the resulting (potentially split) triangles.
    struct ClipVertex {
        Vec4f   clip_pos;
        Vec3f   eye_pos;
        Vec3f   eye_normal;
        Color4f base_color;
        bool    valid;
    };

    FramebufferView framebuffer_{};
    Mat4 model_ = Mat4::identity();
    Mat4 view_ = Mat4::identity();
    Mat4 projection_ = Mat4::identity();
    Color4u8 flat_color_{0xff, 0xff, 0xff, 0xff};
    Material material_{};
    Light light_{};
    StudioLighting studio_{};
    Vec3f studio_eye_key_{0.55f, 0.45f, 0.70f};
    Vec3f studio_eye_fill_{-0.70f, -0.40f, 0.35f};
    Vec3f studio_eye_up_{0.0f, 1.0f, 0.0f};
    bool cull_backfaces_ = true;
    bool two_sided_lighting_ = false;
    bool line_depth_test_ = false;
    float line_z_bias_ = 0.002f;
    bool force_scalar_ = false;

    friend bool run_rvv_selftest(uint32_t* out_scalar_us, uint32_t* out_rvv_us,
                                 uint32_t* out_max_diff) noexcept;

    void prepare_studio_frame();
    void put_pixel(int32_t x, int32_t y, uint32_t argb);
    bool clip_line_2d(int32_t& x0, int32_t& y0, int32_t& x1, int32_t& y1) const;
    void draw_line(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t argb);
    void draw_line_dashed(int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                          uint32_t argb, int32_t dash_on = 6, int32_t dash_off = 4);
    void draw_line_depth(int32_t x0, int32_t y0, float z0,
                         int32_t x1, int32_t y1, float z1,
                         uint32_t argb, bool dashed = false,
                         int32_t dash_on = 6, int32_t dash_off = 4);
    bool draw_clip_segment(const Vec4f& c0, const Vec4f& c1, uint32_t argb, bool dashed = false);
    // World→clip transform with attribute capture; called per input
    // vertex BEFORE Sutherland-Hodgman near-plane clipping.
    ClipVertex transform_to_clip(const Mat4& model_view, const Mat4& mvp,
                                 const Vertex& vertex) const;
    // Clip→screen + Phong/Studio shading for a (possibly clip-lerp'd) vertex.
    RasterVertex shade_clipped(const ClipVertex& cv) const;
    // Interpolate two ClipVertex along a parametric t in [0, 1].
    static ClipVertex lerp_clip(const ClipVertex& a, const ClipVertex& b, float t) noexcept;
    bool rasterize_triangle_scalar(const RasterVertex& v0, const RasterVertex& v1,
                                   const RasterVertex& v2);
    bool rasterize_triangle(const RasterVertex& v0, const RasterVertex& v1, const RasterVertex& v2);
    static uint32_t pack_argb(Color4u8 color);
    static uint32_t pack_argb_f(Color4f color);
};

// Offscreen 128x128 multi-triangle Z-buffered parity + timing self-test
// comparing scalar reference vs active RVV path, plus matrix multiply parity.
// Returns true iff matrix parity holds and max per-channel pixel diff <= 2 LSB.
bool run_rvv_selftest(uint32_t* out_scalar_us = nullptr,
                      uint32_t* out_rvv_us = nullptr,
                      uint32_t* out_max_diff = nullptr) noexcept;

Mat4 multiply(const Mat4& a, const Mat4& b);
Vec4f multiply(const Mat4& m, const Vec4f& v);
Mat4 make_perspective(float fov_y_radians, float aspect, float z_near, float z_far);
Mat4 make_translation(float x, float y, float z);
Mat4 make_rotation_y(float radians);
Mat4 make_rotation_x(float radians);
Mat4 make_rotation_z(float radians);
Mat4 make_rotation_axis_angle(const Vec3f& axis, float radians);
Mat4 make_rotation_xyz_intrinsic_deg(float rx_deg, float ry_deg, float rz_deg);
Mat4 make_scale(float x, float y, float z);
Mat4 make_scale(float s);
Mat4 make_look_at(const Vec3f& eye, const Vec3f& center, const Vec3f& up);

} // namespace render::gles1

#endif
