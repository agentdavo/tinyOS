// SPDX-License-Identifier: MIT OR Apache-2.0
// GLES1.1 software renderer - fixed

#include "render/gles1.hpp"
#include "hal.hpp"
#include "util_math.hpp"
#include <cstdio>

#if defined(__riscv_vector) && defined(__riscv_v_intrinsic) && (__riscv_v_intrinsic >= 12000)
#define MINIOS_GLES_RVV 1
#include <riscv_vector.h>
static_assert(__riscv_v_min_vlen >= 128, "GLES1 RVV path requires VLEN >= 128");
#else
#define MINIOS_GLES_RVV 0
#endif

namespace render::gles1 {

static_assert(sizeof(Vec4f) == 16 && alignof(Vec4f) >= 4, "Vec4f must be 4 contiguous floats for RVV");
static_assert(sizeof(Vec3f) == 12 && alignof(Vec3f) >= 4, "Vec3f must be 3 contiguous floats for RVV");
static_assert(sizeof(Color4f) == 16 && alignof(Color4f) >= 4, "Color4f must be 4 contiguous floats for RVV");

namespace {

#define GLES_INLINE __attribute__((always_inline)) inline

using kernel::util::math::absf;
using kernel::util::math::minf;
using kernel::util::math::maxf;
using kernel::util::math::clampf;
using kernel::util::math::sin_approx;
using kernel::util::math::cos_approx;
using kernel::util::math::sincos_approx;
using kernel::util::math::rsqrt_approx;
using kernel::util::math::log2_approx;
using kernel::util::math::exp2_approx;
using kernel::util::math::pow_approx;
using kernel::util::math::kHalfPi;
using kernel::util::math::kDegToRad;

GLES_INLINE int32_t mini(int32_t a, int32_t b) { return a < b ? a : b; }
GLES_INLINE int32_t maxi(int32_t a, int32_t b) { return a > b ? a : b; }

GLES_INLINE float dot_v3v3(const Vec3f& a, const Vec3f& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

GLES_INLINE Vec3f normalize_v3_fast(Vec3f v) {
    float len_sq = v.x * v.x + v.y * v.y + v.z * v.z;
    if (len_sq > 1e-8f) {
        float inv_len = rsqrt_approx(len_sq);
        v.x *= inv_len;
        v.y *= inv_len;
        v.z *= inv_len;
    }
    return v;
}

GLES_INLINE Vec3f add_v3(const Vec3f& a, const Vec3f& b) {
    return Vec3f{a.x + b.x, a.y + b.y, a.z + b.z};
}

GLES_INLINE Vec3f sub_v3(const Vec3f& a, const Vec3f& b) {
    return Vec3f{a.x - b.x, a.y - b.y, a.z - b.z};
}

GLES_INLINE Vec3f mul_v3f(const Vec3f& v, float s) {
    return Vec3f{v.x * s, v.y * s, v.z * s};
}

GLES_INLINE Color4f mul_c4(const Color4f& a, const Color4f& b) {
    return Color4f{a.r * b.r, a.g * b.g, a.b * b.b, a.a * b.a};
}

GLES_INLINE Color4f add_c4(const Color4f& a, const Color4f& b) {
    return Color4f{a.r + b.r, a.g + b.g, a.b + b.b, a.a + b.a};
}

GLES_INLINE Color4f scale_c4(const Color4f& c, float s) {
    return Color4f{c.r * s, c.g * s, c.b * s, c.a * s};
}

GLES_INLINE float edge_function(float ax, float ay, float bx, float by, float px, float py) {
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

GLES_INLINE Vec3f cross_v3v3(const Vec3f& a, const Vec3f& b) {
    return Vec3f{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

struct RegisteredEdges {
    const uint16_t* indices = nullptr;
    const uint16_t* edges = nullptr;
    size_t edge_index_count = 0;
};
constexpr size_t kMaxRegisteredEdgeLists = 48;
RegisteredEdges g_registered_edges[kMaxRegisteredEdgeLists]{};

const RegisteredEdges* lookup_registered_edges(const uint16_t* indices) noexcept {
    if (!indices) return nullptr;
    for (const auto& r : g_registered_edges) {
        if (r.indices == indices && r.edges && r.edge_index_count >= 2) return &r;
    }
    return nullptr;
}

struct RegisteredPolylineModes {
    const Vec3f* points = nullptr;
    const uint8_t* modes = nullptr;
    size_t count = 0;
};
constexpr size_t kMaxRegisteredPolylines = 16;
RegisteredPolylineModes g_registered_polylines[kMaxRegisteredPolylines]{};

const RegisteredPolylineModes* lookup_polyline_modes(const Vec3f* points, size_t count) noexcept {
    if (!points) return nullptr;
    for (const auto& r : g_registered_polylines) {
        if (r.points == points && r.modes && r.count >= count) return &r;
    }
    return nullptr;
}

GLES_INLINE float soft_highlight_rolloff(float c) noexcept {
    if (c <= 0.0f) return 0.0f;
    if (c > 0.85f) {
        const float excess = c - 0.85f;
        c = 0.85f + (0.15f * excess) / (0.15f + excess);
    }
    return clampf(c, 0.0f, 1.0f);
}

__attribute__((noinline, optimize("no-tree-vectorize")))
void fill_u32_row_scalar(uint32_t* dst, uint32_t count, uint32_t value) noexcept {
    for (uint32_t x = 0; x < count; ++x) {
        dst[x] = value;
    }
}

__attribute__((noinline, optimize("no-tree-vectorize")))
void fill_f32_row_scalar(float* dst, uint32_t count, float value) noexcept {
    for (uint32_t x = 0; x < count; ++x) {
        dst[x] = value;
    }
}

void fill_u32_row(uint32_t* dst, uint32_t count, uint32_t value, bool force_scalar) noexcept {
#if MINIOS_GLES_RVV
    if (!force_scalar && count > 0) {
        // LMUL=8 at VLEN=128 fills 32 pixels (128 bytes) per vse32.v store,
        // with the splat hoisted outside the strip-mining loop (vta=1).
        const vuint32m8_t v = __riscv_vmv_v_x_u32m8(value, __riscv_vsetvlmax_e32m8());
        size_t rem = count;
        while (rem > 0) {
            const size_t vl = __riscv_vsetvl_e32m8(rem);
            __riscv_vse32_v_u32m8(dst, v, vl);
            dst += vl;
            rem -= vl;
        }
        return;
    }
#else
    (void)force_scalar;
#endif
    fill_u32_row_scalar(dst, count, value);
}

void fill_f32_row(float* dst, uint32_t count, float value, bool force_scalar) noexcept {
#if MINIOS_GLES_RVV
    if (!force_scalar && count > 0) {
        // LMUL=8 at VLEN=128 clears 32 depth floats (128 bytes) per store.
        const vfloat32m8_t v = __riscv_vfmv_v_f_f32m8(value, __riscv_vsetvlmax_e32m8());
        size_t rem = count;
        while (rem > 0) {
            const size_t vl = __riscv_vsetvl_e32m8(rem);
            __riscv_vse32_v_f32m8(dst, v, vl);
            dst += vl;
            rem -= vl;
        }
        return;
    }
#else
    (void)force_scalar;
#endif
    fill_f32_row_scalar(dst, count, value);
}

#if MINIOS_GLES_RVV
// Fast RVV 1.0 reciprocal (1/x) for positive x using vfrec7 + 1 Newton-Raphson
// FMA step: r1 = r0 * (2 - x * r0). Achieves ~14-bit precision (~0.02 LSB on
// 8-bit RGB) in 3 vector ops with pure vta=1/vma=1 policy.
GLES_INLINE vfloat32m2_t rvv_rcp_f32m2(vfloat32m2_t x, vfloat32m2_t v_two, size_t vl) noexcept {
    vfloat32m2_t r = __riscv_vfrec7_v_f32m2(x, vl);
    vfloat32m2_t err = __riscv_vfnmsac_vv_f32m2(v_two, x, r, vl);
    return __riscv_vfmul_vv_f32m2(r, err, vl);
}

// Fast RVV 1.0 inverse square root (1/sqrt(x)) for positive x using vfrsqrt7 +
// 1 Newton-Raphson step: r1 = r0 * (1.5 - 0.5 * x * r0 * r0).
GLES_INLINE vfloat32m2_t rvv_rsqrt_f32m2(vfloat32m2_t x, size_t vl) noexcept {
    vfloat32m2_t r = __riscv_vfrsqrt7_v_f32m2(x, vl);
    vfloat32m2_t half_x = __riscv_vfmul_vf_f32m2(x, 0.5f, vl);
    vfloat32m2_t r2 = __riscv_vfmul_vv_f32m2(r, r, vl);
    vfloat32m2_t v_15 = __riscv_vfmv_v_f_f32m2(1.5f, vl);
    return __riscv_vfmul_vv_f32m2(r, __riscv_vfnmsac_vv_f32m2(v_15, half_x, r2, vl), vl);
}

// Vectorized soft highlight rolloff (matching scalar soft_highlight_rolloff):
//   c <= 0    -> 0
//   c > 0.85  -> 0.85 + (0.15 * (c - 0.85)) / (0.15 + (c - 0.85))
GLES_INLINE vfloat32m2_t rvv_soft_rolloff_f32m2(vfloat32m2_t c, vfloat32m2_t v_two, size_t vl) noexcept {
    c = __riscv_vfmax_vf_f32m2(c, 0.0f, vl);
    vbool16_t hi = __riscv_vmfgt_vf_f32m2_b16(c, 0.85f, vl);
    if (__riscv_vcpop_m_b16(hi, vl) != 0) {
        vfloat32m2_t ex = __riscv_vfmax_vf_f32m2(__riscv_vfsub_vf_f32m2(c, 0.85f, vl), 0.0f, vl);
        vfloat32m2_t den = __riscv_vfadd_vf_f32m2(ex, 0.15f, vl);
        vfloat32m2_t inv_den = rvv_rcp_f32m2(den, v_two, vl);
        vfloat32m2_t rolled = __riscv_vfadd_vf_f32m2(
            __riscv_vfmul_vv_f32m2(__riscv_vfmul_vf_f32m2(ex, 0.15f, vl), inv_den, vl),
            0.85f, vl);
        c = __riscv_vmerge_vvm_f32m2(c, rolled, hi, vl);
    }
    return __riscv_vfmin_vf_f32m2(c, 1.0f, vl);
}
#endif

__attribute__((noinline, optimize("no-tree-vectorize")))
Mat4 multiply_mat4_scalar(const Mat4& a, const Mat4& b) noexcept {
    Mat4 out{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            out.m[j * 4 + i] =
                a.m[0 * 4 + i] * b.m[j * 4 + 0] +
                a.m[1 * 4 + i] * b.m[j * 4 + 1] +
                a.m[2 * 4 + i] * b.m[j * 4 + 2] +
                a.m[3 * 4 + i] * b.m[j * 4 + 3];
        }
    }
    return out;
}

__attribute__((noinline, optimize("no-tree-vectorize")))
Vec4f multiply_vec4_scalar(const Mat4& m, const Vec4f& v) noexcept {
    return Vec4f{
        m.m[0] * v.x + m.m[4] * v.y + m.m[8] * v.z + m.m[12] * v.w,
        m.m[1] * v.x + m.m[5] * v.y + m.m[9] * v.z + m.m[13] * v.w,
        m.m[2] * v.x + m.m[6] * v.y + m.m[10] * v.z + m.m[14] * v.w,
        m.m[3] * v.x + m.m[7] * v.y + m.m[11] * v.z + m.m[15] * v.w
    };
}

uint64_t read_timer_us() noexcept {
    auto* plat = kernel::hal::get_platform();
    auto* timer = plat ? plat->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_us() : 0ULL;
}

} // namespace

void register_polyline_modes(const Vec3f* points, const uint8_t* modes, size_t count) noexcept {
    if (!points || !modes || count < 2) return;
    RegisteredPolylineModes* free_slot = nullptr;
    for (auto& r : g_registered_polylines) {
        if (r.points == points) {
            r.modes = modes;
            r.count = count;
            return;
        }
        if (!free_slot && !r.points) free_slot = &r;
    }
    if (free_slot) {
        free_slot->points = points;
        free_slot->modes = modes;
        free_slot->count = count;
    }
}

void register_mesh_edges(const uint16_t* indices, const uint16_t* edges,
                         size_t edge_index_count) noexcept {
    if (!indices || !edges || edge_index_count < 2) return;
    RegisteredEdges* free_slot = nullptr;
    for (auto& r : g_registered_edges) {
        if (r.indices == indices) {
            r.edges = edges;
            r.edge_index_count = edge_index_count;
            return;
        }
        if (!free_slot && !r.indices) free_slot = &r;
    }
    if (free_slot) {
        free_slot->indices = indices;
        free_slot->edges = edges;
        free_slot->edge_index_count = edge_index_count;
    }
}

void unregister_mesh_edges(const uint16_t* indices) noexcept {
    if (!indices) return;
    for (auto& r : g_registered_edges) {
        if (r.indices == indices) {
            r = RegisteredEdges{};
            return;
        }
    }
}

Mat4 Mat4::identity() {
    Mat4 out{};
    out.m[0] = 1.0f; out.m[1] = 0.0f; out.m[2] = 0.0f; out.m[3] = 0.0f;
    out.m[4] = 0.0f; out.m[5] = 1.0f; out.m[6] = 0.0f; out.m[7] = 0.0f;
    out.m[8] = 0.0f; out.m[9] = 0.0f; out.m[10] = 1.0f; out.m[11] = 0.0f;
    out.m[12] = 0.0f; out.m[13] = 0.0f; out.m[14] = 0.0f; out.m[15] = 1.0f;
    return out;
}

// Column-major product A·B: element (row i, col j) lives at m[j*4 + i].
// Vectorized with RVV VLEN=128 (vfloat32m1_t, vl=4) column-vector FMA.
Mat4 multiply(const Mat4& a, const Mat4& b) {
#if MINIOS_GLES_RVV
    Mat4 out{};
    const size_t vl = __riscv_vsetvl_e32m1(4);
    const vfloat32m1_t c0 = __riscv_vle32_v_f32m1(&a.m[0], vl);
    const vfloat32m1_t c1 = __riscv_vle32_v_f32m1(&a.m[4], vl);
    const vfloat32m1_t c2 = __riscv_vle32_v_f32m1(&a.m[8], vl);
    const vfloat32m1_t c3 = __riscv_vle32_v_f32m1(&a.m[12], vl);
    for (int j = 0; j < 4; ++j) {
        const float* bj = &b.m[j * 4];
        vfloat32m1_t acc = __riscv_vfmul_vf_f32m1(c0, bj[0], vl);
        acc = __riscv_vfmacc_vf_f32m1(acc, bj[1], c1, vl);
        acc = __riscv_vfmacc_vf_f32m1(acc, bj[2], c2, vl);
        acc = __riscv_vfmacc_vf_f32m1(acc, bj[3], c3, vl);
        __riscv_vse32_v_f32m1(&out.m[j * 4], acc, vl);
    }
    return out;
#else
    return multiply_mat4_scalar(a, b);
#endif
}

Vec4f multiply(const Mat4& m, const Vec4f& v) {
#if MINIOS_GLES_RVV
    const size_t vl = __riscv_vsetvl_e32m1(4);
    const vfloat32m1_t c0 = __riscv_vle32_v_f32m1(&m.m[0], vl);
    const vfloat32m1_t c1 = __riscv_vle32_v_f32m1(&m.m[4], vl);
    const vfloat32m1_t c2 = __riscv_vle32_v_f32m1(&m.m[8], vl);
    const vfloat32m1_t c3 = __riscv_vle32_v_f32m1(&m.m[12], vl);
    vfloat32m1_t acc = __riscv_vfmul_vf_f32m1(c0, v.x, vl);
    acc = __riscv_vfmacc_vf_f32m1(acc, v.y, c1, vl);
    acc = __riscv_vfmacc_vf_f32m1(acc, v.z, c2, vl);
    acc = __riscv_vfmacc_vf_f32m1(acc, v.w, c3, vl);
    Vec4f out{};
    __riscv_vse32_v_f32m1(&out.x, acc, vl);
    return out;
#else
    return multiply_vec4_scalar(m, v);
#endif
}

Mat4 make_perspective(float fov_y_radians, float aspect, float z_near, float z_far) {
    const float half_fov = fov_y_radians * 0.5f;
    const float tan_half = sin_approx(half_fov) / cos_approx(half_fov);
    const float f = 1.0f / tan_half;
    const float range_inv = 1.0f / (z_near - z_far);

    Mat4 out = Mat4::identity();
    out.m[0] = f / aspect;
    out.m[5] = f;
    out.m[10] = (z_far + z_near) * range_inv;
    out.m[11] = -1.0f;
    out.m[14] = 2.0f * z_far * z_near * range_inv;
    out.m[15] = 0.0f;
    return out;
}

Mat4 make_translation(float x, float y, float z) {
    Mat4 out = Mat4::identity();
    out.m[12] = x;
    out.m[13] = y;
    out.m[14] = z;
    return out;
}

Mat4 make_rotation_y(float radians) {
    Mat4 out = Mat4::identity();
    float s, c;
    sincos_approx(radians, s, c);
    out.m[0] = c;  out.m[2] = -s;
    out.m[8] = s;  out.m[10] = c;
    return out;
}

Mat4 make_rotation_x(float radians) {
    Mat4 out = Mat4::identity();
    float s, c;
    sincos_approx(radians, s, c);
    out.m[5] = c;  out.m[6] = s;
    out.m[9] = -s; out.m[10] = c;
    return out;
}

Mat4 make_rotation_z(float radians) {
    Mat4 out = Mat4::identity();
    float s, c;
    sincos_approx(radians, s, c);
    out.m[0] = c;  out.m[1] = s;    // column 0 = ( c, s, 0)
    out.m[4] = -s; out.m[5] = c;    // column 1 = (-s, c, 0)
    return out;
}

Mat4 make_rotation_axis_angle(const Vec3f& axis, float radians) {
    // Rodrigues' formula. Falls back to identity for zero-length axes so
    // callers don't have to special-case Fixed/degenerate links.
    float len_sq = axis.x * axis.x + axis.y * axis.y + axis.z * axis.z;
    if (len_sq <= 1e-8f) return Mat4::identity();
    Vec3f n = normalize_v3_fast(axis);
    float s, c;
    sincos_approx(radians, s, c);
    const float t = 1.0f - c;
    const float x = n.x, y = n.y, z = n.z;
    Mat4 out = Mat4::identity();
    out.m[0]  = t * x * x + c;
    out.m[1]  = t * x * y + s * z;
    out.m[2]  = t * x * z - s * y;
    out.m[4]  = t * x * y - s * z;
    out.m[5]  = t * y * y + c;
    out.m[6]  = t * y * z + s * x;
    out.m[8]  = t * x * z + s * y;
    out.m[9]  = t * y * z - s * x;
    out.m[10] = t * z * z + c;
    return out;
}

Mat4 make_rotation_xyz_intrinsic_deg(float rx_deg, float ry_deg, float rz_deg) {
    const Mat4 rx = make_rotation_x(rx_deg * kDegToRad);
    const Mat4 ry = make_rotation_y(ry_deg * kDegToRad);
    const Mat4 rz = make_rotation_z(rz_deg * kDegToRad);
    return multiply(multiply(rx, ry), rz);
}

Mat4 make_scale(float x, float y, float z) {
    Mat4 out = Mat4::identity();
    out.m[0] = x;
    out.m[5] = y;
    out.m[10] = z;
    return out;
}

Mat4 make_scale(float s) {
    return make_scale(s, s, s);
}

Mat4 make_look_at(const Vec3f& eye, const Vec3f& center, const Vec3f& up) {
    Vec3f f = normalize_v3_fast(Vec3f{center.x - eye.x, center.y - eye.y, center.z - eye.z});
    Vec3f s = normalize_v3_fast(cross_v3v3(f, up));
    Vec3f u = cross_v3v3(s, f);

    // The camera basis goes in the ROWS (view = Rᵀ·T(-eye)); in column-major
    // storage row r of column c is m[c*4 + r].
    Mat4 out = Mat4::identity();
    out.m[0] = s.x;  out.m[4] = s.y;  out.m[8]  = s.z;
    out.m[1] = u.x;  out.m[5] = u.y;  out.m[9]  = u.z;
    out.m[2] = -f.x; out.m[6] = -f.y; out.m[10] = -f.z;
    out.m[12] = -dot_v3v3(s, eye);
    out.m[13] = -dot_v3v3(u, eye);
    out.m[14] = dot_v3v3(f, eye);
    return out;
}

void Renderer::bind_framebuffer(FramebufferView fb) {
    framebuffer_ = fb;
}

void Renderer::clear(uint32_t argb) {
    if (!framebuffer_.pixels || framebuffer_.stride_pixels == 0) return;
    // Clear row-by-row because FramebufferView may be a sub-rect (width <= stride).
    // RVV LMUL=4 fills 16 pixels/depth floats per store at VLEN=128.
    for (uint32_t y = 0; y < framebuffer_.height; ++y) {
        uint32_t* row = framebuffer_.pixels + y * framebuffer_.stride_pixels;
        fill_u32_row(row, framebuffer_.width, argb, force_scalar_);
        if (framebuffer_.depth) {
            float* drow = framebuffer_.depth + y * framebuffer_.depth_stride_pixels;
            fill_f32_row(drow, framebuffer_.width, 1.0f, force_scalar_);
        }
    }
}

void Renderer::clear_gradient(uint32_t top_argb, uint32_t bottom_argb) {
    if (!framebuffer_.pixels || framebuffer_.stride_pixels == 0) return;
    if (framebuffer_.height == 0 || framebuffer_.width == 0) return;

    const uint32_t denom = framebuffer_.height > 1u ? (framebuffer_.height - 1u) : 1u;
    const uint32_t half  = denom / 2u;
    const uint32_t ta = (top_argb >> 24) & 0xFFu;
    const uint32_t tr = (top_argb >> 16) & 0xFFu;
    const uint32_t tg = (top_argb >> 8)  & 0xFFu;
    const uint32_t tb =  top_argb        & 0xFFu;
    const uint32_t ba = (bottom_argb >> 24) & 0xFFu;
    const uint32_t br = (bottom_argb >> 16) & 0xFFu;
    const uint32_t bg = (bottom_argb >> 8)  & 0xFFu;
    const uint32_t bb =  bottom_argb        & 0xFFu;

    for (uint32_t y = 0; y < framebuffer_.height; ++y) {
        const uint32_t inv_y = denom - y;
        const uint32_t a = (ta * inv_y + ba * y + half) / denom;
        const uint32_t r = (tr * inv_y + br * y + half) / denom;
        const uint32_t g = (tg * inv_y + bg * y + half) / denom;
        const uint32_t b = (tb * inv_y + bb * y + half) / denom;
        const uint32_t row_argb = (a << 24) | (r << 16) | (g << 8) | b;

        uint32_t* row = framebuffer_.pixels + y * framebuffer_.stride_pixels;
        fill_u32_row(row, framebuffer_.width, row_argb, force_scalar_);
        if (framebuffer_.depth) {
            float* drow = framebuffer_.depth + y * framebuffer_.depth_stride_pixels;
            fill_f32_row(drow, framebuffer_.width, 1.0f, force_scalar_);
        }
    }
}

void Renderer::set_model_matrix(const Mat4& mat) { model_ = mat; }
void Renderer::set_view_matrix(const Mat4& mat) { view_ = mat; }
void Renderer::set_projection_matrix(const Mat4& mat) { projection_ = mat; }
void Renderer::set_flat_color(Color4u8 color) { flat_color_ = color; }
void Renderer::set_material(const Material& mat) { material_ = mat; }
void Renderer::set_light(const Light& light) { light_ = light; }
void Renderer::set_studio_lighting(const StudioLighting& studio) { studio_ = studio; }
void Renderer::set_two_sided_lighting(bool enable) { two_sided_lighting_ = enable; }
void Renderer::set_line_depth_test(bool enable, float z_bias) {
    line_depth_test_ = enable;
    line_z_bias_ = z_bias;
}
void Renderer::set_cull_backfaces(bool enable) { cull_backfaces_ = enable; }

bool Renderer::is_rvv_enabled() noexcept {
#if MINIOS_GLES_RVV
    return true;
#else
    return false;
#endif
}

void Renderer::prepare_studio_frame() {
    if (!studio_.enabled) return;
    const Vec4f k_eye = multiply(view_, Vec4f{studio_.key_dir.x, studio_.key_dir.y, studio_.key_dir.z, 0.0f});
    const Vec4f f_eye = multiply(view_, Vec4f{studio_.fill_dir.x, studio_.fill_dir.y, studio_.fill_dir.z, 0.0f});
    const Vec4f u_eye = multiply(view_, Vec4f{0.0f, 0.0f, 1.0f, 0.0f});

    studio_eye_key_ = normalize_v3_fast(Vec3f{k_eye.x, k_eye.y, k_eye.z});
    if (studio_eye_key_.x == 0.0f && studio_eye_key_.y == 0.0f && studio_eye_key_.z == 0.0f) {
        studio_eye_key_ = Vec3f{0.55f, 0.45f, 0.70f};
    }
    studio_eye_fill_ = normalize_v3_fast(Vec3f{f_eye.x, f_eye.y, f_eye.z});
    if (studio_eye_fill_.x == 0.0f && studio_eye_fill_.y == 0.0f && studio_eye_fill_.z == 0.0f) {
        studio_eye_fill_ = Vec3f{-0.70f, -0.40f, 0.35f};
    }
    studio_eye_up_ = normalize_v3_fast(Vec3f{u_eye.x, u_eye.y, u_eye.z});
    if (studio_eye_up_.x == 0.0f && studio_eye_up_.y == 0.0f && studio_eye_up_.z == 0.0f) {
        studio_eye_up_ = Vec3f{0.0f, 1.0f, 0.0f};
    }
}

void Renderer::put_pixel(int32_t x, int32_t y, uint32_t argb) {
    if (!framebuffer_.pixels) return;
    if (x < 0 || y < 0) return;
    if (static_cast<uint32_t>(x) >= framebuffer_.width ||
        static_cast<uint32_t>(y) >= framebuffer_.height) return;
    framebuffer_.pixels[static_cast<uint32_t>(y) * framebuffer_.stride_pixels + static_cast<uint32_t>(x)] = argb;
}

bool Renderer::clip_line_2d(int32_t& x0, int32_t& y0, int32_t& x1, int32_t& y1) const {
    if (framebuffer_.width == 0 || framebuffer_.height == 0) return false;
    const int32_t xmax = static_cast<int32_t>(framebuffer_.width) - 1;
    const int32_t ymax = static_cast<int32_t>(framebuffer_.height) - 1;

    auto outcode = [xmax, ymax](int32_t x, int32_t y) -> uint8_t {
        uint8_t c = 0;
        if (x < 0)    c |= 1u;
        if (x > xmax) c |= 2u;
        if (y < 0)    c |= 4u;
        if (y > ymax) c |= 8u;
        return c;
    };

    uint8_t c0 = outcode(x0, y0);
    uint8_t c1 = outcode(x1, y1);
    for (int iter = 0; iter < 8; ++iter) {
        if ((c0 | c1) == 0) return true;
        if ((c0 & c1) != 0) return false;
        const uint8_t out = c0 ? c0 : c1;
        int64_t x = 0;
        int64_t y = 0;
        const int64_t dx = static_cast<int64_t>(x1) - static_cast<int64_t>(x0);
        const int64_t dy = static_cast<int64_t>(y1) - static_cast<int64_t>(y0);
        if (out & 8u) {
            x = dy != 0 ? x0 + dx * (ymax - y0) / dy : x0;
            y = ymax;
        } else if (out & 4u) {
            x = dy != 0 ? x0 + dx * (0 - y0) / dy : x0;
            y = 0;
        } else if (out & 2u) {
            y = dx != 0 ? y0 + dy * (xmax - x0) / dx : y0;
            x = xmax;
        } else {
            y = dx != 0 ? y0 + dy * (0 - x0) / dx : y0;
            x = 0;
        }
        if (out == c0) {
            x0 = static_cast<int32_t>(x);
            y0 = static_cast<int32_t>(y);
            c0 = outcode(x0, y0);
        } else {
            x1 = static_cast<int32_t>(x);
            y1 = static_cast<int32_t>(y);
            c1 = outcode(x1, y1);
        }
    }
    return (c0 | c1) == 0;
}

void Renderer::draw_line(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t argb) {
    if (!clip_line_2d(x0, y0, x1, y1)) return;
    int32_t dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int32_t sx = x0 < x1 ? 1 : -1;
    int32_t dy = y1 > y0 ? -(y1 - y0) : -(y0 - y1);
    int32_t sy = y0 < y1 ? 1 : -1;
    int32_t err = dx + dy;
    uint32_t* const pixels = framebuffer_.pixels;
    const uint32_t stride = framebuffer_.stride_pixels;

    while (true) {
        pixels[static_cast<uint32_t>(y0) * stride + static_cast<uint32_t>(x0)] = argb;
        if (x0 == x1 && y0 == y1) break;
        int32_t e2 = err * 2;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void Renderer::draw_line_dashed(int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                                uint32_t argb, int32_t dash_on, int32_t dash_off) {
    if (!clip_line_2d(x0, y0, x1, y1)) return;
    const int32_t period = (dash_on > 0 ? dash_on : 1) + (dash_off > 0 ? dash_off : 0);
    int32_t dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int32_t sx = x0 < x1 ? 1 : -1;
    int32_t dy = y1 > y0 ? -(y1 - y0) : -(y0 - y1);
    int32_t sy = y0 < y1 ? 1 : -1;
    int32_t err = dx + dy;
    int32_t step = 0;
    uint32_t* const pixels = framebuffer_.pixels;
    const uint32_t stride = framebuffer_.stride_pixels;

    while (true) {
        if ((step % period) < dash_on) {
            pixels[static_cast<uint32_t>(y0) * stride + static_cast<uint32_t>(x0)] = argb;
        }
        ++step;
        if (x0 == x1 && y0 == y1) break;
        int32_t e2 = err * 2;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void Renderer::draw_line_depth(int32_t x0, int32_t y0, float z0,
                               int32_t x1, int32_t y1, float z1,
                               uint32_t argb, bool dashed,
                               int32_t dash_on, int32_t dash_off) {
    const int32_t period = (dash_on > 0 ? dash_on : 1) + (dash_off > 0 ? dash_off : 0);
    const int32_t dx = x1 > x0 ? x1 - x0 : x0 - x1;
    const int32_t sx = x0 < x1 ? 1 : -1;
    const int32_t dy = y1 > y0 ? -(y1 - y0) : -(y0 - y1);
    const int32_t sy = y0 < y1 ? 1 : -1;
    const int32_t steps = maxi(dx, -dy);
    const float dz = steps > 0 ? (z1 - z0) / static_cast<float>(steps) : 0.0f;
    const float bias = line_z_bias_;

    int32_t err = dx + dy;
    int32_t step = 0;
    uint32_t* const pixels = framebuffer_.pixels;
    const uint32_t stride = framebuffer_.stride_pixels;
    const float* const depth = framebuffer_.depth;
    const uint32_t dstride = framebuffer_.depth_stride_pixels;

    while (true) {
        if (!dashed || (step % period) < dash_on) {
            const float z_cur = z0 + dz * static_cast<float>(step);
            if (z_cur >= 0.0f && z_cur <= 1.0f) {
                const uint32_t uy = static_cast<uint32_t>(y0);
                const uint32_t ux = static_cast<uint32_t>(x0);
                if ((z_cur - bias) <= depth[uy * dstride + ux]) {
                    pixels[uy * stride + ux] = argb;
                }
            }
        }
        ++step;
        if (x0 == x1 && y0 == y1) break;
        const int32_t e2 = err * 2;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

bool Renderer::draw_clip_segment(const Vec4f& in0, const Vec4f& in1, uint32_t argb, bool dashed) {
    if (!framebuffer_.pixels || framebuffer_.width == 0 || framebuffer_.height == 0) return false;
    constexpr float kNearW = 0.001f;
    Vec4f a = in0;
    Vec4f b = in1;
    const bool a_bad = a.w <= kNearW;
    const bool b_bad = b.w <= kNearW;
    if (a_bad && b_bad) return false;
    if (a_bad) {
        const float t = (kNearW - a.w) / (b.w - a.w);
        a = {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
             a.z + (b.z - a.z) * t, kNearW};
    } else if (b_bad) {
        const float t = (kNearW - b.w) / (a.w - b.w);
        b = {b.x + (a.x - b.x) * t, b.y + (a.y - b.y) * t,
             b.z + (a.z - b.z) * t, kNearW};
    }
    const float ia = 1.0f / a.w;
    const float ib = 1.0f / b.w;
    const float ax = a.x * ia, ay = a.y * ia, az = a.z * ia;
    const float bx = b.x * ib, by = b.y * ib, bz = b.z * ib;
    // Trivial NDC reject (both endpoints outside the same frustum plane).
    if ((ax < -1.0f && bx < -1.0f) || (ax > 1.0f && bx > 1.0f) ||
        (ay < -1.0f && by < -1.0f) || (ay > 1.0f && by > 1.0f) ||
        (az < -1.0f && bz < -1.0f) || (az > 1.0f && bz > 1.0f)) {
        return false;
    }

    const float fw = static_cast<float>(framebuffer_.width);
    const float fh = static_cast<float>(framebuffer_.height);
    const float fx0 = (ax * 0.5f + 0.5f) * fw;
    const float fy0 = (1.0f - (ay * 0.5f + 0.5f)) * fh;
    const float fx1 = (bx * 0.5f + 0.5f) * fw;
    const float fy1 = (1.0f - (by * 0.5f + 0.5f)) * fh;
    const float z0  = az * 0.5f + 0.5f;
    const float z1  = bz * 0.5f + 0.5f;

    // Parametric Liang-Barsky 2D clip against [0, width-1] x [0, height-1]
    // so depth z01 interpolates cleanly to the clipped endpoints without
    // int32 overflow on near-clipped geometry.
    const float xmax = static_cast<float>(framebuffer_.width - 1u);
    const float ymax = static_cast<float>(framebuffer_.height - 1u);
    const float dx = fx1 - fx0;
    const float dy = fy1 - fy0;
    float t0 = 0.0f;
    float t1 = 1.0f;
    auto clip_edge = [&t0, &t1](float p, float q) -> bool {
        if (absf(p) < 1e-12f) return q >= 0.0f;
        const float r = q / p;
        if (p < 0.0f) {
            if (r > t1) return false;
            if (r > t0) t0 = r;
        } else {
            if (r < t0) return false;
            if (r < t1) t1 = r;
        }
        return true;
    };
    if (!clip_edge(-dx, fx0))        return false;
    if (!clip_edge( dx, xmax - fx0)) return false;
    if (!clip_edge(-dy, fy0))        return false;
    if (!clip_edge( dy, ymax - fy0)) return false;

    const int32_t max_xi = static_cast<int32_t>(framebuffer_.width - 1u);
    const int32_t max_yi = static_cast<int32_t>(framebuffer_.height - 1u);
    const int32_t x0 = maxi(0, mini(max_xi, static_cast<int32_t>(fx0 + dx * t0)));
    const int32_t y0 = maxi(0, mini(max_yi, static_cast<int32_t>(fy0 + dy * t0)));
    const int32_t x1 = maxi(0, mini(max_xi, static_cast<int32_t>(fx0 + dx * t1)));
    const int32_t y1 = maxi(0, mini(max_yi, static_cast<int32_t>(fy0 + dy * t1)));

    if (line_depth_test_ && framebuffer_.depth != nullptr) {
        const float cz0 = z0 + (z1 - z0) * t0;
        const float cz1 = z0 + (z1 - z0) * t1;
        draw_line_depth(x0, y0, cz0, x1, y1, cz1, argb, dashed);
    } else if (dashed) {
        draw_line_dashed(x0, y0, x1, y1, argb);
    } else {
        draw_line(x0, y0, x1, y1, argb);
    }
    return true;
}

bool Renderer::draw_mesh_wireframe(const MeshView& mesh) {
    if (!framebuffer_.pixels || !mesh.vertices || !mesh.indices) return false;
    if ((mesh.index_count % 3) != 0) return false;

    const Mat4 mvp = multiply(projection_, multiply(view_, model_));
    const uint32_t color = pack_argb(flat_color_);

    const uint16_t* edges = mesh.edges;
    size_t edge_index_count = mesh.edge_index_count;
    if (!edges) {
        if (const RegisteredEdges* reg = lookup_registered_edges(mesh.indices)) {
            edges = reg->edges;
            edge_index_count = reg->edge_index_count;
        }
    }

#if MINIOS_GLES_RVV
    // Batch-transform mesh vertices 8 at a time (LMUL=2 at VLEN=128) so shared
    // vertices across edges/triangles are transformed once instead of 2-6x.
    constexpr size_t kWireCacheMax = 2048;
    static Vec4f s_wire_clip[kWireCacheMax];
    const bool use_cache = !force_scalar_ && mesh.vertex_count > 0 && mesh.vertex_count <= kWireCacheMax;
    if (use_cache) {
        const ptrdiff_t vstride = static_cast<ptrdiff_t>(sizeof(Vertex));
        const ptrdiff_t cstride = static_cast<ptrdiff_t>(sizeof(Vec4f));
        for (size_t base = 0; base < mesh.vertex_count; ) {
            const size_t vl = __riscv_vsetvl_e32m2(mesh.vertex_count - base);
            const float* src = &mesh.vertices[base].position.x;
            const vfloat32m2_t vx = __riscv_vlse32_v_f32m2(src + 0, vstride, vl);
            const vfloat32m2_t vy = __riscv_vlse32_v_f32m2(src + 1, vstride, vl);
            const vfloat32m2_t vz = __riscv_vlse32_v_f32m2(src + 2, vstride, vl);

            vfloat32m2_t cx = __riscv_vfmv_v_f_f32m2(mvp.m[12], vl);
            cx = __riscv_vfmacc_vf_f32m2(cx, mvp.m[0], vx, vl);
            cx = __riscv_vfmacc_vf_f32m2(cx, mvp.m[4], vy, vl);
            cx = __riscv_vfmacc_vf_f32m2(cx, mvp.m[8], vz, vl);

            vfloat32m2_t cy = __riscv_vfmv_v_f_f32m2(mvp.m[13], vl);
            cy = __riscv_vfmacc_vf_f32m2(cy, mvp.m[1], vx, vl);
            cy = __riscv_vfmacc_vf_f32m2(cy, mvp.m[5], vy, vl);
            cy = __riscv_vfmacc_vf_f32m2(cy, mvp.m[9], vz, vl);

            vfloat32m2_t cz = __riscv_vfmv_v_f_f32m2(mvp.m[14], vl);
            cz = __riscv_vfmacc_vf_f32m2(cz, mvp.m[2], vx, vl);
            cz = __riscv_vfmacc_vf_f32m2(cz, mvp.m[6], vy, vl);
            cz = __riscv_vfmacc_vf_f32m2(cz, mvp.m[10], vz, vl);

            vfloat32m2_t cw = __riscv_vfmv_v_f_f32m2(mvp.m[15], vl);
            cw = __riscv_vfmacc_vf_f32m2(cw, mvp.m[3], vx, vl);
            cw = __riscv_vfmacc_vf_f32m2(cw, mvp.m[7], vy, vl);
            cw = __riscv_vfmacc_vf_f32m2(cw, mvp.m[11], vz, vl);

            float* dst = &s_wire_clip[base].x;
            __riscv_vsse32_v_f32m2(dst + 0, cstride, cx, vl);
            __riscv_vsse32_v_f32m2(dst + 1, cstride, cy, vl);
            __riscv_vsse32_v_f32m2(dst + 2, cstride, cz, vl);
            __riscv_vsse32_v_f32m2(dst + 3, cstride, cw, vl);
            base += vl;
        }
    }
#else
    constexpr bool use_cache = false;
#endif

    if (edges && edge_index_count >= 2) {
        for (size_t e = 0; e + 1 < edge_index_count; e += 2) {
            const uint16_t i0 = edges[e];
            const uint16_t i1 = edges[e + 1];
            if (i0 >= mesh.vertex_count || i1 >= mesh.vertex_count) continue;
#if MINIOS_GLES_RVV
            if (use_cache) {
                (void)draw_clip_segment(s_wire_clip[i0], s_wire_clip[i1], color, false);
                continue;
            }
#endif
            const Vec3f& v0 = mesh.vertices[i0].position;
            const Vec3f& v1 = mesh.vertices[i1].position;
            const Vec4f c0 = multiply(mvp, Vec4f{v0.x, v0.y, v0.z, 1.0f});
            const Vec4f c1 = multiply(mvp, Vec4f{v1.x, v1.y, v1.z, 1.0f});
            (void)draw_clip_segment(c0, c1, color, false);
        }
        return true;
    }

    const size_t tri_count = mesh.index_count / 3;
    for (size_t t = 0; t < tri_count; ++t) {
        const uint16_t i0 = mesh.indices[t * 3 + 0];
        const uint16_t i1 = mesh.indices[t * 3 + 1];
        const uint16_t i2 = mesh.indices[t * 3 + 2];
        if (i0 >= mesh.vertex_count || i1 >= mesh.vertex_count || i2 >= mesh.vertex_count) continue;

#if MINIOS_GLES_RVV
        if (use_cache) {
            (void)draw_clip_segment(s_wire_clip[i0], s_wire_clip[i1], color, false);
            (void)draw_clip_segment(s_wire_clip[i1], s_wire_clip[i2], color, false);
            (void)draw_clip_segment(s_wire_clip[i2], s_wire_clip[i0], color, false);
            continue;
        }
#endif
        const Vec3f& v0 = mesh.vertices[i0].position;
        const Vec3f& v1 = mesh.vertices[i1].position;
        const Vec3f& v2 = mesh.vertices[i2].position;

        const Vec4f c0 = multiply(mvp, Vec4f{v0.x, v0.y, v0.z, 1.0f});
        const Vec4f c1 = multiply(mvp, Vec4f{v1.x, v1.y, v1.z, 1.0f});
        const Vec4f c2 = multiply(mvp, Vec4f{v2.x, v2.y, v2.z, 1.0f});

        (void)draw_clip_segment(c0, c1, color, false);
        (void)draw_clip_segment(c1, c2, color, false);
        (void)draw_clip_segment(c2, c0, color, false);
    }
    return true;
}

bool Renderer::draw_mesh_solid(const MeshView& mesh) {
    if (!framebuffer_.pixels || !mesh.vertices || !mesh.indices) return false;
    if ((mesh.index_count % 3) != 0) return false;

    if (studio_.enabled) {
        prepare_studio_frame();
    }

    const Mat4 mv = force_scalar_ ? multiply_mat4_scalar(view_, model_) : multiply(view_, model_);
    const Mat4 mvp = force_scalar_ ? multiply_mat4_scalar(projection_, mv) : multiply(projection_, mv);

    constexpr float kNearW = 0.001f;
    const size_t tri_count = mesh.index_count / 3;
    size_t drawn = 0;

#if MINIOS_GLES_RVV
    // Batch vertex transform + studio lighting cache (LMUL=2 -> 8 verts/iter at
    // VLEN=128). Avoids re-transforming and re-shading shared vertices 3-6x per
    // mesh and keeps the hot unclipped triangle path completely cache-resident.
    constexpr size_t kSolidVertCacheMax = 2048;
    static ClipVertex   s_clip_cache[kSolidVertCacheMax];
    static RasterVertex s_rast_cache[kSolidVertCacheMax];
    const bool use_vert_cache = !force_scalar_ && mesh.vertex_count > 0 &&
                                mesh.vertex_count <= kSolidVertCacheMax;
    if (use_vert_cache) {
        const ptrdiff_t vstride = static_cast<ptrdiff_t>(sizeof(Vertex));
        const ptrdiff_t cstride = static_cast<ptrdiff_t>(sizeof(ClipVertex));
        const ptrdiff_t rstride = static_cast<ptrdiff_t>(sizeof(RasterVertex));
        const float half_w = 0.5f * static_cast<float>(framebuffer_.width);
        const float half_h = 0.5f * static_cast<float>(framebuffer_.height);
        const float metallic = clampf(material_.metallic, 0.0f, 1.0f);
        const float diffuse_scale = 1.0f - 0.30f * metallic;
        const float rim_str = maxf(0.0f, material_.rim_strength);
        const float spec_exp = maxf(1.0f, material_.shininess);
        const bool do_spec = material_.shininess > 0.0f;

        for (size_t base = 0; base < mesh.vertex_count; ) {
            const size_t vl = __riscv_vsetvl_e32m2(mesh.vertex_count - base);
            const vfloat32m2_t v_two = __riscv_vfmv_v_f_f32m2(2.0f, vl);
            const float* src_p = &mesh.vertices[base].position.x;
            const float* src_n = &mesh.vertices[base].normal.x;

            const vfloat32m2_t px = __riscv_vlse32_v_f32m2(src_p + 0, vstride, vl);
            const vfloat32m2_t py = __riscv_vlse32_v_f32m2(src_p + 1, vstride, vl);
            const vfloat32m2_t pz = __riscv_vlse32_v_f32m2(src_p + 2, vstride, vl);

            // clip_pos = mvp * (px, py, pz, 1)
            vfloat32m2_t cx = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmv_v_f_f32m2(mvp.m[12], vl), mvp.m[0], px, vl), mvp.m[4], py, vl), mvp.m[8], pz, vl);
            vfloat32m2_t cy = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmv_v_f_f32m2(mvp.m[13], vl), mvp.m[1], px, vl), mvp.m[5], py, vl), mvp.m[9], pz, vl);
            vfloat32m2_t cz = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmv_v_f_f32m2(mvp.m[14], vl), mvp.m[2], px, vl), mvp.m[6], py, vl), mvp.m[10], pz, vl);
            vfloat32m2_t cw = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmv_v_f_f32m2(mvp.m[15], vl), mvp.m[3], px, vl), mvp.m[7], py, vl), mvp.m[11], pz, vl);

            // eye_pos = mv * (px, py, pz, 1)
            vfloat32m2_t ex = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmv_v_f_f32m2(mv.m[12], vl), mv.m[0], px, vl), mv.m[4], py, vl), mv.m[8], pz, vl);
            vfloat32m2_t ey = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmv_v_f_f32m2(mv.m[13], vl), mv.m[1], px, vl), mv.m[5], py, vl), mv.m[9], pz, vl);
            vfloat32m2_t ez = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmv_v_f_f32m2(mv.m[14], vl), mv.m[2], px, vl), mv.m[6], py, vl), mv.m[10], pz, vl);

            // eye_normal = mv * (nx, ny, nz, 0)
            const vfloat32m2_t nx = __riscv_vlse32_v_f32m2(src_n + 0, vstride, vl);
            const vfloat32m2_t ny = __riscv_vlse32_v_f32m2(src_n + 1, vstride, vl);
            const vfloat32m2_t nz = __riscv_vlse32_v_f32m2(src_n + 2, vstride, vl);
            vfloat32m2_t enx = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmul_vf_f32m2(nx, mv.m[0], vl), mv.m[4], ny, vl), mv.m[8], nz, vl);
            vfloat32m2_t eny = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmul_vf_f32m2(nx, mv.m[1], vl), mv.m[5], ny, vl), mv.m[9], nz, vl);
            vfloat32m2_t enz = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                __riscv_vfmul_vf_f32m2(nx, mv.m[2], vl), mv.m[6], ny, vl), mv.m[10], nz, vl);

            // Store ClipVertex cache (needed only if a triangle clips near plane).
            float* dc = &s_clip_cache[base].clip_pos.x;
            __riscv_vsse32_v_f32m2(dc + 0, cstride, cx, vl);
            __riscv_vsse32_v_f32m2(dc + 1, cstride, cy, vl);
            __riscv_vsse32_v_f32m2(dc + 2, cstride, cz, vl);
            __riscv_vsse32_v_f32m2(dc + 3, cstride, cw, vl);
            float* de = &s_clip_cache[base].eye_pos.x;
            __riscv_vsse32_v_f32m2(de + 0, cstride, ex, vl);
            __riscv_vsse32_v_f32m2(de + 1, cstride, ey, vl);
            __riscv_vsse32_v_f32m2(de + 2, cstride, ez, vl);
            float* dn = &s_clip_cache[base].eye_normal.x;
            __riscv_vsse32_v_f32m2(dn + 0, cstride, enx, vl);
            __riscv_vsse32_v_f32m2(dn + 1, cstride, eny, vl);
            __riscv_vsse32_v_f32m2(dn + 2, cstride, enz, vl);

            // Unpack RGBA8 vertex colors to float [0,1] via strided u32 load.
            static_assert(offsetof(Vertex, color) % 4 == 0 && alignof(Vertex) >= 4,
                          "Vertex::color must be 4-byte aligned for vlse32");
            const vuint32m2_t col_u32 = __riscv_vlse32_v_u32m2(
                static_cast<const uint32_t*>(static_cast<const void*>(&mesh.vertices[base].color)),
                vstride, vl);
            const vfloat32m2_t cr_base = __riscv_vfmul_vf_f32m2(
                __riscv_vfcvt_f_xu_v_f32m2(__riscv_vand_vx_u32m2(col_u32, 0xFFu, vl), vl), 1.0f / 255.0f, vl);
            const vfloat32m2_t cg_base = __riscv_vfmul_vf_f32m2(
                __riscv_vfcvt_f_xu_v_f32m2(__riscv_vand_vx_u32m2(__riscv_vsrl_vx_u32m2(col_u32, 8, vl), 0xFFu, vl), vl), 1.0f / 255.0f, vl);
            const vfloat32m2_t cb_base = __riscv_vfmul_vf_f32m2(
                __riscv_vfcvt_f_xu_v_f32m2(__riscv_vand_vx_u32m2(__riscv_vsrl_vx_u32m2(col_u32, 16, vl), 0xFFu, vl), vl), 1.0f / 255.0f, vl);
            const vfloat32m2_t ca_base = __riscv_vfmul_vf_f32m2(
                __riscv_vfcvt_f_xu_v_f32m2(__riscv_vsrl_vx_u32m2(col_u32, 24, vl), vl), 1.0f / 255.0f, vl);

            float* db = &s_clip_cache[base].base_color.r;
            __riscv_vsse32_v_f32m2(db + 0, cstride, cr_base, vl);
            __riscv_vsse32_v_f32m2(db + 1, cstride, cg_base, vl);
            __riscv_vsse32_v_f32m2(db + 2, cstride, cb_base, vl);
            __riscv_vsse32_v_f32m2(db + 3, cstride, ca_base, vl);

            for (size_t k = 0; k < vl; ++k) {
                s_clip_cache[base + k].valid = true;
            }

            if (studio_.enabled) {
                // Vectorized viewport projection (8 verts/iter).
                const vfloat32m2_t cw_safe = __riscv_vfmax_vf_f32m2(cw, kNearW, vl);
                const vfloat32m2_t inv_w = rvv_rcp_f32m2(cw_safe, v_two, vl);
                const vfloat32m2_t sx = __riscv_vfmacc_vf_f32m2(
                    __riscv_vfmv_v_f_f32m2(half_w, vl), half_w, __riscv_vfmul_vv_f32m2(cx, inv_w, vl), vl);
                const vfloat32m2_t sy = __riscv_vfnmsac_vf_f32m2(
                    __riscv_vfmv_v_f_f32m2(half_h, vl), half_h, __riscv_vfmul_vv_f32m2(cy, inv_w, vl), vl);
                const vfloat32m2_t sz = __riscv_vfmul_vv_f32m2(cz, inv_w, vl);

                // Vectorized normal normalization (vfrsqrt7 + NR).
                vfloat32m2_t n_len2 = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
                    __riscv_vfmul_vv_f32m2(enx, enx, vl), eny, eny, vl), enz, enz, vl);
                const vbool16_t n_ok = __riscv_vmfgt_vf_f32m2_b16(n_len2, 1e-8f, vl);
                const vfloat32m2_t n_inv = rvv_rsqrt_f32m2(__riscv_vfmax_vf_f32m2(n_len2, 1e-8f, vl), vl);
                vfloat32m2_t nnx = __riscv_vfmerge_vfm_f32m2(__riscv_vfmul_vv_f32m2(enx, n_inv, vl), 0.0f, __riscv_vmnot_m_b16(n_ok, vl), vl);
                vfloat32m2_t nny = __riscv_vfmerge_vfm_f32m2(__riscv_vfmul_vv_f32m2(eny, n_inv, vl), 0.0f, __riscv_vmnot_m_b16(n_ok, vl), vl);
                vfloat32m2_t nnz = __riscv_vfmerge_vfm_f32m2(__riscv_vfmul_vv_f32m2(enz, n_inv, vl), 1.0f, __riscv_vmnot_m_b16(n_ok, vl), vl);

                // Vectorized view_dir = normalize(-eye_pos).
                vfloat32m2_t vx_e = __riscv_vfneg_v_f32m2(ex, vl);
                vfloat32m2_t vy_e = __riscv_vfneg_v_f32m2(ey, vl);
                vfloat32m2_t vz_e = __riscv_vfneg_v_f32m2(ez, vl);
                vfloat32m2_t v_len2 = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
                    __riscv_vfmul_vv_f32m2(vx_e, vx_e, vl), vy_e, vy_e, vl), vz_e, vz_e, vl);
                const vfloat32m2_t v_inv = rvv_rsqrt_f32m2(__riscv_vfmax_vf_f32m2(v_len2, 1e-8f, vl), vl);
                const vbool16_t v_bad = __riscv_vmfle_vf_f32m2_b16(v_len2, 1e-8f, vl);
                vx_e = __riscv_vmerge_vvm_f32m2(__riscv_vfmul_vv_f32m2(vx_e, v_inv, vl), vx_e, v_bad, vl);
                vy_e = __riscv_vmerge_vvm_f32m2(__riscv_vfmul_vv_f32m2(vy_e, v_inv, vl), vy_e, v_bad, vl);
                vz_e = __riscv_vmerge_vvm_f32m2(__riscv_vfmul_vv_f32m2(vz_e, v_inv, vl), vz_e, v_bad, vl);

                // Two-sided normal flip.
                vfloat32m2_t ndotv = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
                    __riscv_vfmul_vv_f32m2(nnx, vx_e, vl), nny, vy_e, vl), nnz, vz_e, vl);
                if (two_sided_lighting_) {
                    const vbool16_t flip = __riscv_vmflt_vf_f32m2_b16(ndotv, 0.0f, vl);
                    if (__riscv_vcpop_m_b16(flip, vl) != 0) {
                        nnx = __riscv_vmerge_vvm_f32m2(nnx, __riscv_vfneg_v_f32m2(nnx, vl), flip, vl);
                        nny = __riscv_vmerge_vvm_f32m2(nny, __riscv_vfneg_v_f32m2(nny, vl), flip, vl);
                        nnz = __riscv_vmerge_vvm_f32m2(nnz, __riscv_vfneg_v_f32m2(nnz, vl), flip, vl);
                        ndotv = __riscv_vfabs_v_f32m2(ndotv, vl);
                    }
                }

                // Hemisphere ambient (sky vs ground along world +Z up in eye space).
                vfloat32m2_t ndotup = __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                    __riscv_vfmul_vf_f32m2(nnx, studio_eye_up_.x, vl), studio_eye_up_.y, nny, vl), studio_eye_up_.z, nnz, vl);
                vfloat32m2_t hemi_t = __riscv_vfmin_vf_f32m2(__riscv_vfmax_vf_f32m2(
                    __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(0.5f, vl), 0.5f, ndotup, vl), 0.0f, vl), 1.0f, vl);
                vfloat32m2_t hr = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(studio_.ground_ambient.r, vl),
                    studio_.sky_ambient.r - studio_.ground_ambient.r, hemi_t, vl);
                vfloat32m2_t hg = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(studio_.ground_ambient.g, vl),
                    studio_.sky_ambient.g - studio_.ground_ambient.g, hemi_t, vl);
                vfloat32m2_t hb = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(studio_.ground_ambient.b, vl),
                    studio_.sky_ambient.b - studio_.ground_ambient.b, hemi_t, vl);

                // Key + fill directional diffuse.
                vfloat32m2_t ndotl_k = __riscv_vfmax_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                    __riscv_vfmul_vf_f32m2(nnx, studio_eye_key_.x, vl), studio_eye_key_.y, nny, vl), studio_eye_key_.z, nnz, vl), 0.0f, vl);
                vfloat32m2_t key_diff = __riscv_vfmul_vf_f32m2(ndotl_k, studio_.key_intensity * diffuse_scale, vl);

                vfloat32m2_t ndotl_f = __riscv_vfmax_vf_f32m2(__riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(
                    __riscv_vfmul_vf_f32m2(nnx, studio_eye_fill_.x, vl), studio_eye_fill_.y, nny, vl), studio_eye_fill_.z, nnz, vl), 0.0f, vl);
                vfloat32m2_t fill_diff = __riscv_vfmul_vf_f32m2(ndotl_f, studio_.fill_intensity * diffuse_scale, vl);

                // Blinn-Phong specular (vectorized half-vector + pow_approx on active lanes).
                vfloat32m2_t v_spec = __riscv_vfmv_v_f_f32m2(0.0f, vl);
                if (do_spec) {
                    const vbool16_t lit_k = __riscv_vmfgt_vf_f32m2_b16(ndotl_k, 0.0f, vl);
                    if (__riscv_vcpop_m_b16(lit_k, vl) != 0) {
                        vfloat32m2_t hx = __riscv_vfadd_vf_f32m2(vx_e, studio_eye_key_.x, vl);
                        vfloat32m2_t hy = __riscv_vfadd_vf_f32m2(vy_e, studio_eye_key_.y, vl);
                        vfloat32m2_t hz = __riscv_vfadd_vf_f32m2(vz_e, studio_eye_key_.z, vl);
                        vfloat32m2_t h_len2 = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
                            __riscv_vfmul_vv_f32m2(hx, hx, vl), hy, hy, vl), hz, hz, vl);
                        vfloat32m2_t h_inv = rvv_rsqrt_f32m2(__riscv_vfmax_vf_f32m2(h_len2, 1e-8f, vl), vl);
                        vfloat32m2_t ndoth = __riscv_vfmax_vf_f32m2(__riscv_vfmul_vv_f32m2(
                            __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
                                __riscv_vfmul_vv_f32m2(nnx, hx, vl), nny, hy, vl), nnz, hz, vl), h_inv, vl), 0.0f, vl);
                        alignas(16) float ndoth_arr[8];
                        alignas(16) float ndotlk_arr[8];
                        alignas(16) float spec_arr[8];
                        __riscv_vse32_v_f32m2(ndoth_arr, ndoth, vl);
                        __riscv_vse32_v_f32m2(ndotlk_arr, ndotl_k, vl);
                        for (size_t k = 0; k < vl; ++k) {
                            spec_arr[k] = (ndotlk_arr[k] > 0.0f && ndoth_arr[k] > 0.0f)
                                ? pow_approx(ndoth_arr[k], spec_exp) * studio_.key_intensity
                                : 0.0f;
                        }
                        v_spec = __riscv_vle32_v_f32m2(spec_arr, vl);
                    }
                }

                // Albedo & metallic specular tint.
                const vfloat32m2_t alb_r = __riscv_vfmul_vf_f32m2(cr_base, material_.diffuse.r, vl);
                const vfloat32m2_t alb_g = __riscv_vfmul_vf_f32m2(cg_base, material_.diffuse.g, vl);
                const vfloat32m2_t alb_b = __riscv_vfmul_vf_f32m2(cb_base, material_.diffuse.b, vl);
                const vfloat32m2_t alb_a = __riscv_vfmin_vf_f32m2(__riscv_vfmax_vf_f32m2(
                    __riscv_vfmul_vf_f32m2(ca_base, material_.diffuse.a, vl), 0.0f, vl), 1.0f, vl);

                // Fresnel rim.
                vfloat32m2_t fres = __riscv_vfrsub_vf_f32m2(
                    __riscv_vfmin_vf_f32m2(__riscv_vfmax_vf_f32m2(ndotv, 0.0f, vl), 1.0f, vl), 1.0f, vl);
                vfloat32m2_t rim = __riscv_vfmul_vf_f32m2(__riscv_vfmul_vv_f32m2(fres, fres, vl), rim_str, vl);

                // Final combined studio RGB + soft highlight rolloff.
                const float one_minus_m = 1.0f - metallic;
                vfloat32m2_t st_r = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(one_minus_m, vl), metallic, alb_r, vl);
                vfloat32m2_t st_g = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(one_minus_m, vl), metallic, alb_g, vl);
                vfloat32m2_t st_b = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(one_minus_m, vl), metallic, alb_b, vl);

                vfloat32m2_t lit_r = __riscv_vfmul_vv_f32m2(alb_r,
                    __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(hr, studio_.key_color.r, key_diff, vl), studio_.fill_color.r, fill_diff, vl), vl);
                lit_r = __riscv_vfmacc_vv_f32m2(lit_r, __riscv_vfmul_vf_f32m2(st_r, material_.specular.r * studio_.key_color.r, vl), v_spec, vl);
                lit_r = __riscv_vfmacc_vf_f32m2(lit_r, material_.rim_color.r, rim, vl);
                lit_r = rvv_soft_rolloff_f32m2(lit_r, v_two, vl);

                vfloat32m2_t lit_g = __riscv_vfmul_vv_f32m2(alb_g,
                    __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(hg, studio_.key_color.g, key_diff, vl), studio_.fill_color.g, fill_diff, vl), vl);
                lit_g = __riscv_vfmacc_vv_f32m2(lit_g, __riscv_vfmul_vf_f32m2(st_g, material_.specular.g * studio_.key_color.g, vl), v_spec, vl);
                lit_g = __riscv_vfmacc_vf_f32m2(lit_g, material_.rim_color.g, rim, vl);
                lit_g = rvv_soft_rolloff_f32m2(lit_g, v_two, vl);

                vfloat32m2_t lit_b = __riscv_vfmul_vv_f32m2(alb_b,
                    __riscv_vfmacc_vf_f32m2(__riscv_vfmacc_vf_f32m2(hb, studio_.key_color.b, key_diff, vl), studio_.fill_color.b, fill_diff, vl), vl);
                lit_b = __riscv_vfmacc_vv_f32m2(lit_b, __riscv_vfmul_vf_f32m2(st_b, material_.specular.b * studio_.key_color.b, vl), v_spec, vl);
                lit_b = __riscv_vfmacc_vf_f32m2(lit_b, material_.rim_color.b, rim, vl);
                lit_b = rvv_soft_rolloff_f32m2(lit_b, v_two, vl);

                float* dr = &s_rast_cache[base].x;
                __riscv_vsse32_v_f32m2(dr + 0, rstride, sx, vl);
                __riscv_vsse32_v_f32m2(dr + 1, rstride, sy, vl);
                __riscv_vsse32_v_f32m2(dr + 2, rstride, sz, vl);
                __riscv_vsse32_v_f32m2(dr + 3, rstride, inv_w, vl);
                float* drc = &s_rast_cache[base].color.r;
                __riscv_vsse32_v_f32m2(drc + 0, rstride, lit_r, vl);
                __riscv_vsse32_v_f32m2(drc + 1, rstride, lit_g, vl);
                __riscv_vsse32_v_f32m2(drc + 2, rstride, lit_b, vl);
                __riscv_vsse32_v_f32m2(drc + 3, rstride, alb_a, vl);
                for (size_t k = 0; k < vl; ++k) {
                    s_rast_cache[base + k].valid = (s_clip_cache[base + k].clip_pos.w > kNearW);
                }
            } else {
                for (size_t k = 0; k < vl; ++k) {
                    s_rast_cache[base + k] = shade_clipped(s_clip_cache[base + k]);
                }
            }
            base += vl;
        }
    }
#else
    constexpr bool use_vert_cache = false;
#endif

    for (size_t t = 0; t < tri_count; ++t) {
        const uint16_t i0 = mesh.indices[t * 3 + 0];
        const uint16_t i1 = mesh.indices[t * 3 + 1];
        const uint16_t i2 = mesh.indices[t * 3 + 2];
        if (i0 >= mesh.vertex_count || i1 >= mesh.vertex_count || i2 >= mesh.vertex_count) continue;

#if MINIOS_GLES_RVV
        if (use_vert_cache) {
            const ClipVertex& c0 = s_clip_cache[i0];
            const ClipVertex& c1 = s_clip_cache[i1];
            const ClipVertex& c2 = s_clip_cache[i2];
            const bool b0 = c0.clip_pos.w <= kNearW;
            const bool b1 = c1.clip_pos.w <= kNearW;
            const bool b2 = c2.clip_pos.w <= kNearW;
            if (!b0 && !b1 && !b2) {
                if (rasterize_triangle(s_rast_cache[i0], s_rast_cache[i1], s_rast_cache[i2])) ++drawn;
                continue;
            }
            if (b0 && b1 && b2) continue;
        }
#endif

        const ClipVertex c[3] = {
            transform_to_clip(mv, mvp, mesh.vertices[i0]),
            transform_to_clip(mv, mvp, mesh.vertices[i1]),
            transform_to_clip(mv, mvp, mesh.vertices[i2]),
        };
        const bool b[3] = {
            c[0].clip_pos.w <= kNearW,
            c[1].clip_pos.w <= kNearW,
            c[2].clip_pos.w <= kNearW,
        };
        const int behind = (b[0] ? 1 : 0) + (b[1] ? 1 : 0) + (b[2] ? 1 : 0);
        if (behind == 3) continue;

        // Sutherland-Hodgman near-plane clip (single plane: w >= kNearW).
        // 0 behind → emit the triangle as-is. 1 behind → split into two
        // tris (the two visible vertices plus two lerp points along the
        // edges to the behind vertex). 2 behind → emit one tri using the
        // single visible vertex plus two lerp points.
        ClipVertex out[6]{};
        size_t out_count = 0;
        if (behind == 0) {
            out[0] = c[0]; out[1] = c[1]; out[2] = c[2];
            out_count = 3;
        } else if (behind == 1) {
            // Find the behind vertex and the two in-front ones in order.
            size_t bidx = b[0] ? 0 : (b[1] ? 1 : 2);
            size_t in0 = (bidx + 1) % 3;
            size_t in1 = (bidx + 2) % 3;
            const auto& B = c[bidx];
            const auto& A0 = c[in0];
            const auto& A1 = c[in1];
            // Edge A0→B intersection: lerp parameter t where w = kNearW.
            // w(t) = A0.w + t*(B.w - A0.w) = kNearW → t = (kNearW - A0.w) / (B.w - A0.w).
            const float t0 = (kNearW - A0.clip_pos.w) / (B.clip_pos.w - A0.clip_pos.w);
            const float t1 = (kNearW - A1.clip_pos.w) / (B.clip_pos.w - A1.clip_pos.w);
            const ClipVertex L0 = lerp_clip(A0, B, t0);
            const ClipVertex L1 = lerp_clip(A1, B, t1);
            // Emit two triangles: A0 A1 L1, then A0 L1 L0. Wind order
            // preserves the original triangle's CCW.
            out[0] = A0; out[1] = A1; out[2] = L1;
            out[3] = A0; out[4] = L1; out[5] = L0;
            out_count = 6;
        } else { // behind == 2
            size_t iidx = b[0] ? (b[1] ? 2 : 1) : 0;
            size_t b0 = (iidx + 1) % 3;
            size_t b1 = (iidx + 2) % 3;
            const auto& A = c[iidx];
            const auto& B0 = c[b0];
            const auto& B1 = c[b1];
            const float t0 = (kNearW - A.clip_pos.w) / (B0.clip_pos.w - A.clip_pos.w);
            const float t1 = (kNearW - A.clip_pos.w) / (B1.clip_pos.w - A.clip_pos.w);
            out[0] = A;
            out[1] = lerp_clip(A, B0, t0);
            out[2] = lerp_clip(A, B1, t1);
            out_count = 3;
        }

        for (size_t v = 0; v + 2 < out_count + 1; v += 3) {
            const RasterVertex rv0 = shade_clipped(out[v + 0]);
            const RasterVertex rv1 = shade_clipped(out[v + 1]);
            const RasterVertex rv2 = shade_clipped(out[v + 2]);
            if (rasterize_triangle(rv0, rv1, rv2)) ++drawn;
        }
    }
    return drawn > 0;
}

bool Renderer::draw_polyline(const Vec3f* points, size_t point_count, Color4u8 color) {
    if (!framebuffer_.pixels || !points || point_count < 2) return false;
    if (const RegisteredPolylineModes* reg = lookup_polyline_modes(points, point_count)) {
        // Rapid (G0) = dashed amber, linear cut (G1) = caller color, arc (G2/G3) = emerald.
        return draw_polyline_modes(points, reg->modes, point_count,
                                   Color4u8{251, 191, 36, 255},
                                   color,
                                   Color4u8{52, 211, 153, 255});
    }
    const Mat4 mvp = multiply(projection_, multiply(view_, model_));
    const uint32_t argb = pack_argb(color);
    size_t drawn = 0;
    for (size_t i = 1; i < point_count; ++i) {
        const Vec4f a = multiply(mvp, Vec4f{points[i - 1].x, points[i - 1].y, points[i - 1].z, 1.0f});
        const Vec4f b = multiply(mvp, Vec4f{points[i].x, points[i].y, points[i].z, 1.0f});
        if (draw_clip_segment(a, b, argb, false)) ++drawn;
    }
    return drawn > 0;
}

bool Renderer::draw_polyline_modes(const Vec3f* points, const uint8_t* modes, size_t point_count,
                                   Color4u8 rapid_color, Color4u8 feed_color, Color4u8 arc_color) {
    if (!framebuffer_.pixels || !points || point_count < 2) return false;
    const Mat4 mvp = multiply(projection_, multiply(view_, model_));
    const uint32_t rapid_argb = pack_argb(rapid_color);
    const uint32_t feed_argb  = pack_argb(feed_color);
    const uint32_t arc_argb   = pack_argb(arc_color);
    size_t drawn = 0;
    for (size_t i = 1; i < point_count; ++i) {
        const uint8_t m = modes ? modes[i] : 2u;
        const bool is_rapid = (m == 1u);
        const uint32_t argb = is_rapid ? rapid_argb : (m == 3u ? arc_argb : feed_argb);
        const Vec4f a = multiply(mvp, Vec4f{points[i - 1].x, points[i - 1].y, points[i - 1].z, 1.0f});
        const Vec4f b = multiply(mvp, Vec4f{points[i].x, points[i].y, points[i].z, 1.0f});
        if (draw_clip_segment(a, b, argb, is_rapid)) ++drawn;
    }
    return drawn > 0;
}

bool Renderer::draw_axes_triad(const Vec3f& origin, float length) {
    if (!framebuffer_.pixels || !(length > 0.0f)) return false;
    const Mat4 mvp = multiply(projection_, multiply(view_, model_));
    const Vec4f o = multiply(mvp, Vec4f{origin.x, origin.y, origin.z, 1.0f});
    const Vec4f px = multiply(mvp, Vec4f{origin.x + length, origin.y, origin.z, 1.0f});
    const Vec4f py = multiply(mvp, Vec4f{origin.x, origin.y + length, origin.z, 1.0f});
    const Vec4f pz = multiply(mvp, Vec4f{origin.x, origin.y, origin.z + length, 1.0f});
    bool any = false;
    any |= draw_clip_segment(o, px, pack_argb({239, 68, 68, 255}), false);   // +X red
    any |= draw_clip_segment(o, py, pack_argb({34, 197, 94, 255}), false);   // +Y green
    any |= draw_clip_segment(o, pz, pack_argb({59, 130, 246, 255}), false);  // +Z blue
    return any;
}

bool Renderer::draw_bbox(const Vec3f& lo, const Vec3f& hi, Color4u8 color) {
    if (!framebuffer_.pixels) return false;
    const Mat4 mvp = multiply(projection_, multiply(view_, model_));
    const uint32_t argb = pack_argb(color);
    const Vec4f c[8] = {
        multiply(mvp, Vec4f{lo.x, lo.y, lo.z, 1.0f}),
        multiply(mvp, Vec4f{hi.x, lo.y, lo.z, 1.0f}),
        multiply(mvp, Vec4f{hi.x, hi.y, lo.z, 1.0f}),
        multiply(mvp, Vec4f{lo.x, hi.y, lo.z, 1.0f}),
        multiply(mvp, Vec4f{lo.x, lo.y, hi.z, 1.0f}),
        multiply(mvp, Vec4f{hi.x, lo.y, hi.z, 1.0f}),
        multiply(mvp, Vec4f{hi.x, hi.y, hi.z, 1.0f}),
        multiply(mvp, Vec4f{lo.x, hi.y, hi.z, 1.0f}),
    };
    static constexpr uint8_t kEdges[12][2] = {
        {0,1},{1,2},{2,3},{3,0},
        {4,5},{5,6},{6,7},{7,4},
        {0,4},{1,5},{2,6},{3,7},
    };
    bool any = false;
    for (const auto& e : kEdges) {
        any |= draw_clip_segment(c[e[0]], c[e[1]], argb, true);
    }
    return any;
}

bool Renderer::draw_ground_grid(float z_plane, float half_extent, float step,
                                Color4u8 major_color, Color4u8 minor_color) {
    if (!framebuffer_.pixels || !(half_extent > 0.0f) || !(step > 0.0f)) return false;

    int32_t half_lines = static_cast<int32_t>(half_extent / step + 0.001f);
    if (half_lines < 1) half_lines = 1;
    if (half_lines > 200) half_lines = 200;
    const float extent = static_cast<float>(half_lines) * step;

    const Mat4 mvp = multiply(projection_, multiply(view_, model_));
    const uint32_t major_argb = pack_argb(major_color);
    const uint32_t minor_argb = pack_argb(minor_color);

    bool any = false;
    // Pass 1: minor lines; Pass 2: major lines (every 5th + origin axes) on top.
    for (int pass = 0; pass < 2; ++pass) {
        const bool want_major = (pass == 1);
        const uint32_t argb = want_major ? major_argb : minor_argb;
        for (int32_t i = -half_lines; i <= half_lines; ++i) {
            const bool is_major = (i == 0) || ((i % 5) == 0);
            if (is_major != want_major) continue;
            const float coord = static_cast<float>(i) * step;

            const Vec4f y0 = multiply(mvp, Vec4f{coord, -extent, z_plane, 1.0f});
            const Vec4f y1 = multiply(mvp, Vec4f{coord,  extent, z_plane, 1.0f});
            any |= draw_clip_segment(y0, y1, argb, false);

            const Vec4f x0 = multiply(mvp, Vec4f{-extent, coord, z_plane, 1.0f});
            const Vec4f x1 = multiply(mvp, Vec4f{ extent, coord, z_plane, 1.0f});
            any |= draw_clip_segment(x0, x1, argb, false);
        }
    }
    return any;
}

Renderer::ClipVertex Renderer::transform_to_clip(const Mat4& model_view,
                                                 const Mat4& mvp,
                                                 const Vertex& vertex) const {
    ClipVertex out{};
    const Vec4f pos4{vertex.position.x, vertex.position.y, vertex.position.z, 1.0f};
    const Vec4f nrm4{vertex.normal.x, vertex.normal.y, vertex.normal.z, 0.0f};
    out.clip_pos = force_scalar_ ? multiply_vec4_scalar(mvp, pos4) : multiply(mvp, pos4);
    const Vec4f eye_pos4 = force_scalar_ ? multiply_vec4_scalar(model_view, pos4) : multiply(model_view, pos4);
    out.eye_pos = Vec3f{eye_pos4.x, eye_pos4.y, eye_pos4.z};
    const Vec4f eye_n4 = force_scalar_ ? multiply_vec4_scalar(model_view, nrm4) : multiply(model_view, nrm4);
    out.eye_normal = Vec3f{eye_n4.x, eye_n4.y, eye_n4.z};
    out.base_color = Color4f{
        static_cast<float>(vertex.color.r) * (1.0f / 255.0f),
        static_cast<float>(vertex.color.g) * (1.0f / 255.0f),
        static_cast<float>(vertex.color.b) * (1.0f / 255.0f),
        static_cast<float>(vertex.color.a) * (1.0f / 255.0f)
    };
    out.valid = true;
    return out;
}

Renderer::ClipVertex Renderer::lerp_clip(const ClipVertex& a, const ClipVertex& b,
                                         float t) noexcept {
    const float u = 1.0f - t;
    ClipVertex r{};
#if MINIOS_GLES_RVV
    const size_t vl4 = __riscv_vsetvl_e32m1(4);
    {
        vfloat32m1_t va = __riscv_vle32_v_f32m1(&a.clip_pos.x, vl4);
        vfloat32m1_t vb = __riscv_vle32_v_f32m1(&b.clip_pos.x, vl4);
        vfloat32m1_t vr = __riscv_vfmacc_vf_f32m1(__riscv_vfmul_vf_f32m1(va, u, vl4), t, vb, vl4);
        __riscv_vse32_v_f32m1(&r.clip_pos.x, vr, vl4);
    }
    {
        vfloat32m1_t va = __riscv_vle32_v_f32m1(&a.base_color.r, vl4);
        vfloat32m1_t vb = __riscv_vle32_v_f32m1(&b.base_color.r, vl4);
        vfloat32m1_t vr = __riscv_vfmacc_vf_f32m1(__riscv_vfmul_vf_f32m1(va, u, vl4), t, vb, vl4);
        __riscv_vse32_v_f32m1(&r.base_color.r, vr, vl4);
    }
    const size_t vl3 = __riscv_vsetvl_e32m1(3);
    {
        vfloat32m1_t va = __riscv_vle32_v_f32m1(&a.eye_pos.x, vl3);
        vfloat32m1_t vb = __riscv_vle32_v_f32m1(&b.eye_pos.x, vl3);
        vfloat32m1_t vr = __riscv_vfmacc_vf_f32m1(__riscv_vfmul_vf_f32m1(va, u, vl3), t, vb, vl3);
        __riscv_vse32_v_f32m1(&r.eye_pos.x, vr, vl3);
    }
    {
        vfloat32m1_t va = __riscv_vle32_v_f32m1(&a.eye_normal.x, vl3);
        vfloat32m1_t vb = __riscv_vle32_v_f32m1(&b.eye_normal.x, vl3);
        vfloat32m1_t vr = __riscv_vfmacc_vf_f32m1(__riscv_vfmul_vf_f32m1(va, u, vl3), t, vb, vl3);
        __riscv_vse32_v_f32m1(&r.eye_normal.x, vr, vl3);
    }
#else
    r.clip_pos.x = a.clip_pos.x * u + b.clip_pos.x * t;
    r.clip_pos.y = a.clip_pos.y * u + b.clip_pos.y * t;
    r.clip_pos.z = a.clip_pos.z * u + b.clip_pos.z * t;
    r.clip_pos.w = a.clip_pos.w * u + b.clip_pos.w * t;
    r.eye_pos.x  = a.eye_pos.x  * u + b.eye_pos.x  * t;
    r.eye_pos.y  = a.eye_pos.y  * u + b.eye_pos.y  * t;
    r.eye_pos.z  = a.eye_pos.z  * u + b.eye_pos.z  * t;
    r.eye_normal.x = a.eye_normal.x * u + b.eye_normal.x * t;
    r.eye_normal.y = a.eye_normal.y * u + b.eye_normal.y * t;
    r.eye_normal.z = a.eye_normal.z * u + b.eye_normal.z * t;
    r.base_color.r = a.base_color.r * u + b.base_color.r * t;
    r.base_color.g = a.base_color.g * u + b.base_color.g * t;
    r.base_color.b = a.base_color.b * u + b.base_color.b * t;
    r.base_color.a = a.base_color.a * u + b.base_color.a * t;
#endif
    r.valid = true;
    return r;
}

Renderer::RasterVertex Renderer::shade_clipped(const ClipVertex& cv) const {
    RasterVertex out{};
    out.valid = false;
    if (!cv.valid || cv.clip_pos.w <= 0.001f) return out;

    const float inv_w = 1.0f / cv.clip_pos.w;
    out.x = (cv.clip_pos.x * inv_w * 0.5f + 0.5f) * static_cast<float>(framebuffer_.width);
    out.y = (1.0f - (cv.clip_pos.y * inv_w * 0.5f + 0.5f)) * static_cast<float>(framebuffer_.height);
    out.z = cv.clip_pos.z * inv_w;
    out.inv_w = inv_w;

    Vec3f normal = normalize_v3_fast(cv.eye_normal);
    if (normal.x == 0.0f && normal.y == 0.0f && normal.z == 0.0f) {
        normal = Vec3f{0.0f, 0.0f, 1.0f};
    }
    const Vec3f view_dir = normalize_v3_fast(mul_v3f(cv.eye_pos, -1.0f));
    float ndotv = dot_v3v3(normal, view_dir);
    if (two_sided_lighting_ && ndotv < 0.0f) {
        normal = mul_v3f(normal, -1.0f);
        ndotv = -ndotv;
    }

    if (studio_.enabled) {
        const Color4f albedo{
            cv.base_color.r * material_.diffuse.r,
            cv.base_color.g * material_.diffuse.g,
            cv.base_color.b * material_.diffuse.b,
            clampf(cv.base_color.a * material_.diffuse.a, 0.0f, 1.0f)
        };
        const float metallic = clampf(material_.metallic, 0.0f, 1.0f);
        const float diffuse_scale = 1.0f - 0.30f * metallic;

        // Hemisphere ambient: sky_ambient (+Z up) <-> ground_ambient (-Z down).
        const float hemi_t = clampf(0.5f + 0.5f * dot_v3v3(normal, studio_eye_up_), 0.0f, 1.0f);
        const Color4f hemi_env{
            studio_.ground_ambient.r + (studio_.sky_ambient.r - studio_.ground_ambient.r) * hemi_t,
            studio_.ground_ambient.g + (studio_.sky_ambient.g - studio_.ground_ambient.g) * hemi_t,
            studio_.ground_ambient.b + (studio_.sky_ambient.b - studio_.ground_ambient.b) * hemi_t,
            1.0f
        };

        // Warm Key directional light (diffuse + metallic-tinted Blinn-Phong specular).
        const float ndotl_key = maxf(0.0f, dot_v3v3(normal, studio_eye_key_));
        const float key_diff = ndotl_key * studio_.key_intensity * diffuse_scale;

        float spec_factor = 0.0f;
        if (ndotl_key > 0.0f && material_.shininess > 0.0f) {
            const Vec3f half_dir = normalize_v3_fast(add_v3(studio_eye_key_, view_dir));
            const float ndoth = maxf(0.0f, dot_v3v3(normal, half_dir));
            spec_factor = pow_approx(ndoth, maxf(1.0f, material_.shininess)) * studio_.key_intensity;
        }
        const Color4f spec_tint{
            1.0f + (albedo.r - 1.0f) * metallic,
            1.0f + (albedo.g - 1.0f) * metallic,
            1.0f + (albedo.b - 1.0f) * metallic,
            1.0f
        };

        // Cool Fill directional light (diffuse depth for shadow sides).
        const float ndotl_fill = maxf(0.0f, dot_v3v3(normal, studio_eye_fill_));
        const float fill_diff = ndotl_fill * studio_.fill_intensity * diffuse_scale;

        // Fresnel rim highlight along grazing silhouettes.
        const float fresnel = 1.0f - clampf(ndotv, 0.0f, 1.0f);
        const float rim = fresnel * fresnel * maxf(0.0f, material_.rim_strength);

        const float lit_r =
            albedo.r * (hemi_env.r + studio_.key_color.r * key_diff + studio_.fill_color.r * fill_diff) +
            material_.specular.r * spec_tint.r * studio_.key_color.r * spec_factor +
            material_.rim_color.r * rim;
        const float lit_g =
            albedo.g * (hemi_env.g + studio_.key_color.g * key_diff + studio_.fill_color.g * fill_diff) +
            material_.specular.g * spec_tint.g * studio_.key_color.g * spec_factor +
            material_.rim_color.g * rim;
        const float lit_b =
            albedo.b * (hemi_env.b + studio_.key_color.b * key_diff + studio_.fill_color.b * fill_diff) +
            material_.specular.b * spec_tint.b * studio_.key_color.b * spec_factor +
            material_.rim_color.b * rim;

        out.color = Color4f{
            soft_highlight_rolloff(lit_r),
            soft_highlight_rolloff(lit_g),
            soft_highlight_rolloff(lit_b),
            albedo.a
        };
        out.valid = true;
        return out;
    }

    Vec3f light_dir = normalize_v3_fast(light_.position);
    light_dir = mul_v3f(light_dir, -1.0f);
    const Vec3f half_dir = normalize_v3_fast(add_v3(light_dir, view_dir));

    const float ndotl = maxf(0.0f, dot_v3v3(normal, light_dir));
    const float ndoth = maxf(0.0f, dot_v3v3(normal, half_dir));
    const float spec_power = material_.shininess > 1.0f
        ? material_.shininess * 0.25f
        : material_.shininess;
    const float specular = spec_power > 0.0f ? pow_approx(ndoth, spec_power) : 0.0f;

    Color4f lit = add_c4(
        mul_c4(cv.base_color, mul_c4(material_.ambient, light_.ambient)),
        add_c4(
            mul_c4(cv.base_color, scale_c4(mul_c4(material_.diffuse, light_.diffuse), ndotl)),
            scale_c4(mul_c4(material_.specular, light_.specular), specular)));
    lit.r = clampf(lit.r, 0.0f, 1.0f);
    lit.g = clampf(lit.g, 0.0f, 1.0f);
    lit.b = clampf(lit.b, 0.0f, 1.0f);
    lit.a = clampf(cv.base_color.a * material_.diffuse.a, 0.0f, 1.0f);
    out.color = lit;
    out.valid = true;
    return out;
}

namespace {

GLES_INLINE bool compute_scanline_span(float w0_row, float dw0_dx,
                                       float w1_row, float dw1_dx,
                                       float w2_row, float dw2_dx,
                                       int32_t min_x, int32_t span_max,
                                       int32_t& out_x_start, int32_t& out_x_end) noexcept {
    float t_lo = 0.0f;
    float t_hi = static_cast<float>(span_max);
    auto clip_edge = [&t_lo, &t_hi](float w_row, float dw_dx) noexcept -> bool {
        if (dw_dx > 1e-9f) {
            const float t_enter = -w_row / dw_dx;
            if (t_enter > t_lo) t_lo = t_enter;
        } else if (dw_dx < -1e-9f) {
            const float t_exit = -w_row / dw_dx;
            if (t_exit < t_hi) t_hi = t_exit;
        } else {
            if (w_row < -1e-6f) return false;
        }
        return t_lo <= t_hi + 1.0f;
    };
    if (!clip_edge(w0_row, dw0_dx)) return false;
    if (!clip_edge(w1_row, dw1_dx)) return false;
    if (!clip_edge(w2_row, dw2_dx)) return false;

    int32_t ix_lo = static_cast<int32_t>(t_lo) - 1;
    int32_t ix_hi = static_cast<int32_t>(t_hi) + 1;
    if (ix_lo < 0) ix_lo = 0;
    if (ix_hi > span_max) ix_hi = span_max;
    if (ix_lo > ix_hi) return false;
    out_x_start = min_x + ix_lo;
    out_x_end = min_x + ix_hi;
    return true;
}

} // namespace

__attribute__((noinline, optimize("no-tree-vectorize")))
bool Renderer::rasterize_triangle_scalar(const RasterVertex& v0, const RasterVertex& v1,
                                         const RasterVertex& v2) {
    if (!v0.valid || !v1.valid || !v2.valid) return false;

    const float area = edge_function(v0.x, v0.y, v1.x, v1.y, v2.x, v2.y);
    if (absf(area) < 0.001f) return false;
    if (cull_backfaces_ && area <= 0.0f) return false;

    const int32_t width = static_cast<int32_t>(framebuffer_.width);
    const int32_t height = static_cast<int32_t>(framebuffer_.height);
    if (width <= 0 || height <= 0) return false;

    const int32_t vx0 = static_cast<int32_t>(v0.x);
    const int32_t vy0 = static_cast<int32_t>(v0.y);
    const int32_t vx1 = static_cast<int32_t>(v1.x);
    const int32_t vy1 = static_cast<int32_t>(v1.y);
    const int32_t vx2 = static_cast<int32_t>(v2.x);
    const int32_t vy2 = static_cast<int32_t>(v2.y);

    const int32_t tri_min_x = mini(vx0, mini(vx1, vx2));
    const int32_t tri_min_y = mini(vy0, mini(vy1, vy2));
    const int32_t tri_max_x = maxi(vx0, maxi(vx1, vx2));
    const int32_t tri_max_y = maxi(vy0, maxi(vy1, vy2));
    if (tri_max_x < 0 || tri_min_x >= width) return false;
    if (tri_max_y < 0 || tri_min_y >= height) return false;

    const int32_t min_x = maxi(0, tri_min_x);
    const int32_t min_y = maxi(0, tri_min_y);
    const int32_t max_x = mini(width - 1, tri_max_x);
    const int32_t max_y = mini(height - 1, tri_max_y);
    const int32_t span_max = max_x - min_x;

    // inv_area carries the sign of area, so double-sided triangles (area < 0
    // when !cull_backfaces_) still satisfy w0,w1,w2 >= 0 inside the triangle.
    const float inv_area = 1.0f / area;
    const float dw0_dx = (v2.y - v1.y) * inv_area;
    const float dw0_dy = (v1.x - v2.x) * inv_area;
    const float dw1_dx = (v0.y - v2.y) * inv_area;
    const float dw1_dy = (v2.x - v0.x) * inv_area;
    const float dw2_dx = (v1.y - v0.y) * inv_area;
    const float dw2_dy = (v0.x - v1.x) * inv_area;

    const float px0 = static_cast<float>(min_x) + 0.5f;
    const float py0 = static_cast<float>(min_y) + 0.5f;
    const float w0_origin = edge_function(v1.x, v1.y, v2.x, v2.y, px0, py0) * inv_area;
    const float w1_origin = edge_function(v2.x, v2.y, v0.x, v0.y, px0, py0) * inv_area;
    const float w2_origin = edge_function(v0.x, v0.y, v1.x, v1.y, px0, py0) * inv_area;

    const float d0 = v0.z * 0.5f + 0.5f;
    const float d1 = v1.z * 0.5f + 0.5f;
    const float d2 = v2.z * 0.5f + 0.5f;
    const float d_origin = d0 * w0_origin + d1 * w1_origin + d2 * w2_origin;
    const float dd_dx    = d0 * dw0_dx    + d1 * dw1_dx    + d2 * dw2_dx;
    const float dd_dy    = d0 * dw0_dy    + d1 * dw1_dy    + d2 * dw2_dy;

    const float iw0 = v0.inv_w;
    const float iw1 = v1.inv_w;
    const float iw2 = v2.inv_w;
    const float iw_origin = iw0 * w0_origin + iw1 * w1_origin + iw2 * w2_origin;
    const float diw_dx    = iw0 * dw0_dx    + iw1 * dw1_dx    + iw2 * dw2_dx;
    const float diw_dy    = iw0 * dw0_dy    + iw1 * dw1_dy    + iw2 * dw2_dy;

    const float r0 = v0.color.r * iw0, r1 = v1.color.r * iw1, r2 = v2.color.r * iw2;
    const float g0 = v0.color.g * iw0, g1 = v1.color.g * iw1, g2 = v2.color.g * iw2;
    const float b0 = v0.color.b * iw0, b1 = v1.color.b * iw1, b2 = v2.color.b * iw2;

    const float r_origin = r0 * w0_origin + r1 * w1_origin + r2 * w2_origin;
    const float dr_dx    = r0 * dw0_dx    + r1 * dw1_dx    + r2 * dw2_dx;
    const float dr_dy    = r0 * dw0_dy    + r1 * dw1_dy    + r2 * dw2_dy;

    const float g_origin = g0 * w0_origin + g1 * w1_origin + g2 * w2_origin;
    const float dg_dx    = g0 * dw0_dx    + g1 * dw1_dx    + g2 * dw2_dx;
    const float dg_dy    = g0 * dw0_dy    + g1 * dw1_dy    + g2 * dw2_dy;

    const float b_origin = b0 * w0_origin + b1 * w1_origin + b2 * w2_origin;
    const float db_dx    = b0 * dw0_dx    + b1 * dw1_dx    + b2 * dw2_dx;
    const float db_dy    = b0 * dw0_dy    + b1 * dw1_dy    + b2 * dw2_dy;

    const uint32_t alpha_bits =
        static_cast<uint32_t>(clampf((v0.color.a + v1.color.a + v2.color.a) * 85.0f, 0.0f, 255.0f)) << 24;

    const bool depth_enabled = framebuffer_.depth != nullptr;
    const uint32_t color_stride = framebuffer_.stride_pixels;
    const uint32_t depth_stride = framebuffer_.depth_stride_pixels;

    for (int32_t y = min_y; y <= max_y; ++y) {
        const float fy = static_cast<float>(y - min_y);
        const float w0_row = w0_origin + fy * dw0_dy;
        const float w1_row = w1_origin + fy * dw1_dy;
        const float w2_row = w2_origin + fy * dw2_dy;

        int32_t x_start = min_x;
        int32_t x_end = max_x;
        if (!compute_scanline_span(w0_row, dw0_dx, w1_row, dw1_dx, w2_row, dw2_dx,
                                   min_x, span_max, x_start, x_end)) {
            continue;
        }

        const float d_row  = d_origin  + fy * dd_dy;
        const float iw_row = iw_origin + fy * diw_dy;
        const float r_row  = r_origin  + fy * dr_dy;
        const float g_row  = g_origin  + fy * dg_dy;
        const float b_row  = b_origin  + fy * db_dy;

        uint32_t* color_row = framebuffer_.pixels + static_cast<uint32_t>(y) * color_stride;
        float* depth_row = depth_enabled
            ? framebuffer_.depth + static_cast<uint32_t>(y) * depth_stride
            : nullptr;

        for (int32_t x = x_start; x <= x_end; ++x) {
            const float fx = static_cast<float>(x - min_x);
            const float w0 = w0_row + fx * dw0_dx;
            const float w1 = w1_row + fx * dw1_dx;
            const float w2 = w2_row + fx * dw2_dx;
            if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) continue;

            if (depth_enabled) {
                const float depth01 = d_row + fx * dd_dx;
                if (depth01 < 0.0f || depth01 > 1.0f) continue;
                if (depth01 >= depth_row[x]) continue;
                depth_row[x] = depth01;
            }

            const float iw_pix = iw_row + fx * diw_dx;
            const float w_pix  = (iw_pix > 1e-6f) ? (1.0f / iw_pix) : 0.0f;
            const float cr = clampf((r_row + fx * dr_dx) * w_pix, 0.0f, 1.0f) * 255.0f;
            const float cg = clampf((g_row + fx * dg_dx) * w_pix, 0.0f, 1.0f) * 255.0f;
            const float cb = clampf((b_row + fx * db_dx) * w_pix, 0.0f, 1.0f) * 255.0f;
            color_row[x] = alpha_bits |
                           (static_cast<uint32_t>(cr) << 16) |
                           (static_cast<uint32_t>(cg) << 8) |
                            static_cast<uint32_t>(cb);
        }
    }
    return true;
}

bool Renderer::rasterize_triangle(const RasterVertex& v0, const RasterVertex& v1,
                                  const RasterVertex& v2) {
#if MINIOS_GLES_RVV
    if (force_scalar_) {
        return rasterize_triangle_scalar(v0, v1, v2);
    }

    if (!v0.valid || !v1.valid || !v2.valid) return false;

    const float area = edge_function(v0.x, v0.y, v1.x, v1.y, v2.x, v2.y);
    if (absf(area) < 0.001f) return false;
    if (cull_backfaces_ && area <= 0.0f) return false;

    const int32_t width = static_cast<int32_t>(framebuffer_.width);
    const int32_t height = static_cast<int32_t>(framebuffer_.height);
    if (width <= 0 || height <= 0) return false;

    const int32_t vx0 = static_cast<int32_t>(v0.x);
    const int32_t vy0 = static_cast<int32_t>(v0.y);
    const int32_t vx1 = static_cast<int32_t>(v1.x);
    const int32_t vy1 = static_cast<int32_t>(v1.y);
    const int32_t vx2 = static_cast<int32_t>(v2.x);
    const int32_t vy2 = static_cast<int32_t>(v2.y);

    const int32_t tri_min_x = mini(vx0, mini(vx1, vx2));
    const int32_t tri_min_y = mini(vy0, mini(vy1, vy2));
    const int32_t tri_max_x = maxi(vx0, maxi(vx1, vx2));
    const int32_t tri_max_y = maxi(vy0, maxi(vy1, vy2));
    if (tri_max_x < 0 || tri_min_x >= width) return false;
    if (tri_max_y < 0 || tri_min_y >= height) return false;

    const int32_t min_x = maxi(0, tri_min_x);
    const int32_t min_y = maxi(0, tri_min_y);
    const int32_t max_x = mini(width - 1, tri_max_x);
    const int32_t max_y = mini(height - 1, tri_max_y);
    const int32_t span_max = max_x - min_x;

    const float inv_area = 1.0f / area;
    const float dw0_dx = (v2.y - v1.y) * inv_area;
    const float dw0_dy = (v1.x - v2.x) * inv_area;
    const float dw1_dx = (v0.y - v2.y) * inv_area;
    const float dw1_dy = (v2.x - v0.x) * inv_area;
    const float dw2_dx = (v1.y - v0.y) * inv_area;
    const float dw2_dy = (v0.x - v1.x) * inv_area;

    const float px0 = static_cast<float>(min_x) + 0.5f;
    const float py0 = static_cast<float>(min_y) + 0.5f;
    const float w0_origin = edge_function(v1.x, v1.y, v2.x, v2.y, px0, py0) * inv_area;
    const float w1_origin = edge_function(v2.x, v2.y, v0.x, v0.y, px0, py0) * inv_area;
    const float w2_origin = edge_function(v0.x, v0.y, v1.x, v1.y, px0, py0) * inv_area;

    const float d0 = v0.z * 0.5f + 0.5f;
    const float d1 = v1.z * 0.5f + 0.5f;
    const float d2 = v2.z * 0.5f + 0.5f;
    const float d_origin = d0 * w0_origin + d1 * w1_origin + d2 * w2_origin;
    const float dd_dx    = d0 * dw0_dx    + d1 * dw1_dx    + d2 * dw2_dx;
    const float dd_dy    = d0 * dw0_dy    + d1 * dw1_dy    + d2 * dw2_dy;

    const float iw0 = v0.inv_w;
    const float iw1 = v1.inv_w;
    const float iw2 = v2.inv_w;
    const float iw_origin = iw0 * w0_origin + iw1 * w1_origin + iw2 * w2_origin;
    const float diw_dx    = iw0 * dw0_dx    + iw1 * dw1_dx    + iw2 * dw2_dx;
    const float diw_dy    = iw0 * dw0_dy    + iw1 * dw1_dy    + iw2 * dw2_dy;

    const float r0 = v0.color.r * iw0, r1 = v1.color.r * iw1, r2 = v2.color.r * iw2;
    const float g0 = v0.color.g * iw0, g1 = v1.color.g * iw1, g2 = v2.color.g * iw2;
    const float b0 = v0.color.b * iw0, b1 = v1.color.b * iw1, b2 = v2.color.b * iw2;

    const float r_origin = r0 * w0_origin + r1 * w1_origin + r2 * w2_origin;
    const float dr_dx    = r0 * dw0_dx    + r1 * dw1_dx    + r2 * dw2_dx;
    const float dr_dy    = r0 * dw0_dy    + r1 * dw1_dy    + r2 * dw2_dy;

    const float g_origin = g0 * w0_origin + g1 * w1_origin + g2 * w2_origin;
    const float dg_dx    = g0 * dw0_dx    + g1 * dw1_dx    + g2 * dw2_dx;
    const float dg_dy    = g0 * dw0_dy    + g1 * dw1_dy    + g2 * dw2_dy;

    const float b_origin = b0 * w0_origin + b1 * w1_origin + b2 * w2_origin;
    const float db_dx    = b0 * dw0_dx    + b1 * dw1_dx    + b2 * dw2_dx;
    const float db_dy    = b0 * dw0_dy    + b1 * dw1_dy    + b2 * dw2_dy;

    const uint32_t alpha_bits =
        static_cast<uint32_t>(clampf((v0.color.a + v1.color.a + v2.color.a) * 85.0f, 0.0f, 255.0f)) << 24;

    const bool depth_enabled = framebuffer_.depth != nullptr;
    const uint32_t color_stride = framebuffer_.stride_pixels;
    const uint32_t depth_stride = framebuffer_.depth_stride_pixels;

    // LMUL=2 at VLEN=128 processes 8 pixels per vector instruction with pure
    // vta=1/vma=1 agnostic policies (zero _mu/_tu stalls) and vfrec7+NR rcp.
    static constexpr float kLaneOffsets[8] = {0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f};
    const size_t vl8 = __riscv_vsetvl_e32m2(8);
    const vfloat32m2_t v_lane = __riscv_vle32_v_f32m2(kLaneOffsets, vl8);
    const vfloat32m2_t v_two  = __riscv_vfmv_v_f_f32m2(2.0f, vl8);

    for (int32_t y = min_y; y <= max_y; ++y) {
        const float fy = static_cast<float>(y - min_y);
        const float w0_row = w0_origin + fy * dw0_dy;
        const float w1_row = w1_origin + fy * dw1_dy;
        const float w2_row = w2_origin + fy * dw2_dy;

        int32_t x_start = min_x;
        int32_t x_end = max_x;
        if (!compute_scanline_span(w0_row, dw0_dx, w1_row, dw1_dx, w2_row, dw2_dx,
                                   min_x, span_max, x_start, x_end)) {
            continue;
        }

        const float d_row  = d_origin  + fy * dd_dy;
        const float iw_row = iw_origin + fy * diw_dy;
        const float r_row  = r_origin  + fy * dr_dy;
        const float g_row  = g_origin  + fy * dg_dy;
        const float b_row  = b_origin  + fy * db_dy;

        uint32_t* color_row = framebuffer_.pixels + static_cast<uint32_t>(y) * color_stride;
        float* depth_row = depth_enabled
            ? framebuffer_.depth + static_cast<uint32_t>(y) * depth_stride
            : nullptr;

        for (int32_t x = x_start; x <= x_end; ) {
            const size_t rem = static_cast<size_t>(x_end - x + 1);
            const size_t vl = __riscv_vsetvl_e32m2(rem);
            const float fx = static_cast<float>(x - min_x);
            const vfloat32m2_t v_fx = __riscv_vfadd_vf_f32m2(v_lane, fx, vl);

            const vfloat32m2_t v_w0 = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(w0_row, vl), dw0_dx, v_fx, vl);
            const vfloat32m2_t v_w1 = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(w1_row, vl), dw1_dx, v_fx, vl);
            const vfloat32m2_t v_w2 = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(w2_row, vl), dw2_dx, v_fx, vl);

            vbool16_t m_cov = __riscv_vmfge_vf_f32m2_b16(v_w0, 0.0f, vl);
            m_cov = __riscv_vmand_mm_b16(m_cov, __riscv_vmfge_vf_f32m2_b16(v_w1, 0.0f, vl), vl);
            m_cov = __riscv_vmand_mm_b16(m_cov, __riscv_vmfge_vf_f32m2_b16(v_w2, 0.0f, vl), vl);

            if (__riscv_vcpop_m_b16(m_cov, vl) != 0) {
                bool write_pixels = true;
                if (depth_enabled) {
                    const vfloat32m2_t v_d = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(d_row, vl), dd_dx, v_fx, vl);
                    vbool16_t m_z = __riscv_vmfge_vf_f32m2_b16(v_d, 0.0f, vl);
                    m_z = __riscv_vmand_mm_b16(m_z, __riscv_vmfle_vf_f32m2_b16(v_d, 1.0f, vl), vl);
                    m_cov = __riscv_vmand_mm_b16(m_cov, m_z, vl);
                    const vfloat32m2_t v_zcur = __riscv_vle32_v_f32m2(depth_row + x, vl);
                    m_cov = __riscv_vmand_mm_b16(m_cov, __riscv_vmflt_vv_f32m2_b16(v_d, v_zcur, vl), vl);
                    if (__riscv_vcpop_m_b16(m_cov, vl) == 0) {
                        write_pixels = false;
                    } else {
                        __riscv_vse32_v_f32m2_m(m_cov, depth_row + x, v_d, vl);
                    }
                }

                if (write_pixels) {
                    const vfloat32m2_t v_iw = __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(iw_row, vl), diw_dx, v_fx, vl);
                    const vbool16_t m_iw_bad = __riscv_vmfle_vf_f32m2_b16(v_iw, 1e-6f, vl);
                    const vfloat32m2_t v_iw_safe = __riscv_vfmax_vf_f32m2(v_iw, 1e-6f, vl);
                    vfloat32m2_t v_wpix = rvv_rcp_f32m2(v_iw_safe, v_two, vl);
                    v_wpix = __riscv_vfmerge_vfm_f32m2(v_wpix, 0.0f, m_iw_bad, vl);

                    vfloat32m2_t v_r = __riscv_vfmul_vv_f32m2(
                        __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(r_row, vl), dr_dx, v_fx, vl), v_wpix, vl);
                    vfloat32m2_t v_g = __riscv_vfmul_vv_f32m2(
                        __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(g_row, vl), dg_dx, v_fx, vl), v_wpix, vl);
                    vfloat32m2_t v_b = __riscv_vfmul_vv_f32m2(
                        __riscv_vfmacc_vf_f32m2(__riscv_vfmv_v_f_f32m2(b_row, vl), db_dx, v_fx, vl), v_wpix, vl);

                    v_r = __riscv_vfmul_vf_f32m2(
                        __riscv_vfmin_vf_f32m2(__riscv_vfmax_vf_f32m2(v_r, 0.0f, vl), 1.0f, vl), 255.0f, vl);
                    v_g = __riscv_vfmul_vf_f32m2(
                        __riscv_vfmin_vf_f32m2(__riscv_vfmax_vf_f32m2(v_g, 0.0f, vl), 1.0f, vl), 255.0f, vl);
                    v_b = __riscv_vfmul_vf_f32m2(
                        __riscv_vfmin_vf_f32m2(__riscv_vfmax_vf_f32m2(v_b, 0.0f, vl), 1.0f, vl), 255.0f, vl);

                    const vuint32m2_t ur = __riscv_vfcvt_rtz_xu_f_v_u32m2(v_r, vl);
                    const vuint32m2_t ug = __riscv_vfcvt_rtz_xu_f_v_u32m2(v_g, vl);
                    const vuint32m2_t ub = __riscv_vfcvt_rtz_xu_f_v_u32m2(v_b, vl);

                    vuint32m2_t v_argb = __riscv_vor_vx_u32m2(ub, alpha_bits, vl);
                    v_argb = __riscv_vor_vv_u32m2(v_argb, __riscv_vsll_vx_u32m2(ug, 8, vl), vl);
                    v_argb = __riscv_vor_vv_u32m2(v_argb, __riscv_vsll_vx_u32m2(ur, 16, vl), vl);

                    __riscv_vse32_v_u32m2_m(m_cov, color_row + x, v_argb, vl);
                }
            }
            x += static_cast<int32_t>(vl);
        }
    }
    return true;
#else
    return rasterize_triangle_scalar(v0, v1, v2);
#endif
}

uint32_t Renderer::pack_argb(Color4u8 color) {
    return (static_cast<uint32_t>(color.a) << 24) |
           (static_cast<uint32_t>(color.r) << 16) |
           (static_cast<uint32_t>(color.g) << 8) |
            static_cast<uint32_t>(color.b);
}

uint32_t Renderer::pack_argb_f(Color4f color) {
    auto clamp01 = [](float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); };
    return (static_cast<uint32_t>(clamp01(color.a) * 255.0f) << 24) |
           (static_cast<uint32_t>(clamp01(color.r) * 255.0f) << 16) |
           (static_cast<uint32_t>(clamp01(color.g) * 255.0f) << 8) |
            static_cast<uint32_t>(clamp01(color.b) * 255.0f);
}

bool run_rvv_selftest(uint32_t* out_scalar_us, uint32_t* out_rvv_us,
                      uint32_t* out_max_diff) noexcept {
    constexpr uint32_t kW = 128;
    constexpr uint32_t kH = 128;
    constexpr size_t kPix = static_cast<size_t>(kW) * static_cast<size_t>(kH);
    // Static scratch buffers live in .bss (192 KB total) so we never blow a kernel stack.
    static uint32_t s_color_scalar[kPix];
    static uint32_t s_color_rvv[kPix];
    static float    s_depth_buf[kPix];

    // 1. Matrix multiply parity check (Mat4 * Mat4 and Mat4 * Vec4f).
    const Mat4 m_proj = make_perspective(1.05f, 1.0f, 0.2f, 50.0f);
    const Mat4 m_view = make_look_at(Vec3f{2.8f, -3.2f, 2.2f}, Vec3f{0.0f, 0.0f, 0.0f}, Vec3f{0.0f, 0.0f, 1.0f});
    const Mat4 m_rot  = make_rotation_xyz_intrinsic_deg(23.0f, -17.0f, 35.0f);
    const Mat4 m_tr   = make_translation(0.35f, -0.25f, 0.15f);
    const Mat4 m_a    = multiply(m_proj, m_view);
    const Mat4 m_b    = multiply(m_tr, m_rot);

    const Mat4 prod_active = multiply(m_a, m_b);
    const Mat4 prod_scalar = multiply_mat4_scalar(m_a, m_b);
    bool mat_ok = true;
    for (int i = 0; i < 16; ++i) {
        if (absf(prod_active.m[i] - prod_scalar.m[i]) > 1e-4f) {
            mat_ok = false;
        }
    }
    const Vec4f test_v{1.25f, -0.75f, 0.5f, 1.0f};
    const Vec4f mv_active = multiply(prod_active, test_v);
    const Vec4f mv_scalar = multiply_vec4_scalar(prod_scalar, test_v);
    if (absf(mv_active.x - mv_scalar.x) > 1e-4f ||
        absf(mv_active.y - mv_scalar.y) > 1e-4f ||
        absf(mv_active.z - mv_scalar.z) > 1e-4f ||
        absf(mv_active.w - mv_scalar.w) > 1e-4f) {
        mat_ok = false;
    }

    // 2. Build a 24-vertex, 12-triangle unit cube with outward CCW winding & crisp normals.
    static constexpr Vertex kCubeVerts[24] = {
        // +Z top
        {{-0.7f,-0.7f, 0.7f},{ 0, 0, 1},{0,0},{230,235,245,255}},
        {{ 0.7f,-0.7f, 0.7f},{ 0, 0, 1},{1,0},{210,225,245,255}},
        {{ 0.7f, 0.7f, 0.7f},{ 0, 0, 1},{1,1},{200,220,240,255}},
        {{-0.7f, 0.7f, 0.7f},{ 0, 0, 1},{0,1},{220,230,245,255}},
        // -Z bottom
        {{-0.7f, 0.7f,-0.7f},{ 0, 0,-1},{0,0},{180,190,205,255}},
        {{ 0.7f, 0.7f,-0.7f},{ 0, 0,-1},{1,0},{180,190,205,255}},
        {{ 0.7f,-0.7f,-0.7f},{ 0, 0,-1},{1,1},{180,190,205,255}},
        {{-0.7f,-0.7f,-0.7f},{ 0, 0,-1},{0,1},{180,190,205,255}},
        // -Y front
        {{-0.7f,-0.7f,-0.7f},{ 0,-1, 0},{0,0},{235,205,175,255}},
        {{ 0.7f,-0.7f,-0.7f},{ 0,-1, 0},{1,0},{245,215,185,255}},
        {{ 0.7f,-0.7f, 0.7f},{ 0,-1, 0},{1,1},{250,230,210,255}},
        {{-0.7f,-0.7f, 0.7f},{ 0,-1, 0},{0,1},{240,220,200,255}},
        // +Y back
        {{ 0.7f, 0.7f,-0.7f},{ 0, 1, 0},{0,0},{160,195,235,255}},
        {{-0.7f, 0.7f,-0.7f},{ 0, 1, 0},{1,0},{160,195,235,255}},
        {{-0.7f, 0.7f, 0.7f},{ 0, 1, 0},{1,1},{175,210,245,255}},
        {{ 0.7f, 0.7f, 0.7f},{ 0, 1, 0},{0,1},{175,210,245,255}},
        // +X right
        {{ 0.7f,-0.7f,-0.7f},{ 1, 0, 0},{0,0},{210,235,210,255}},
        {{ 0.7f, 0.7f,-0.7f},{ 1, 0, 0},{1,0},{195,225,205,255}},
        {{ 0.7f, 0.7f, 0.7f},{ 1, 0, 0},{1,1},{225,245,225,255}},
        {{ 0.7f,-0.7f, 0.7f},{ 1, 0, 0},{0,1},{235,250,235,255}},
        // -X left
        {{-0.7f, 0.7f,-0.7f},{-1, 0, 0},{0,0},{185,195,235,255}},
        {{-0.7f,-0.7f,-0.7f},{-1, 0, 0},{1,0},{185,195,235,255}},
        {{-0.7f,-0.7f, 0.7f},{-1, 0, 0},{1,1},{200,210,245,255}},
        {{-0.7f, 0.7f, 0.7f},{-1, 0, 0},{0,1},{200,210,245,255}},
    };
    static constexpr uint16_t kCubeIndices[36] = {
         0, 1, 2,  0, 2, 3,
         4, 5, 6,  4, 6, 7,
         8, 9,10,  8,10,11,
        12,13,14, 12,14,15,
        16,17,18, 16,18,19,
        20,21,22, 20,22,23,
    };
    const MeshView cube{kCubeVerts, 24, kCubeIndices, 36, nullptr, 0};

    StudioLighting studio{};
    studio.enabled = true;

    Material mat{};
    mat.diffuse = Color4f{0.82f, 0.86f, 0.92f, 1.0f};
    mat.specular = Color4f{0.55f, 0.58f, 0.65f, 1.0f};
    mat.shininess = 32.0f;
    mat.metallic = 0.65f;
    mat.rim_strength = 0.35f;

    const Mat4 model0 = Mat4::identity();
    const Mat4 model1 = multiply(make_translation(0.45f, -0.35f, 0.30f),
                                 make_rotation_xyz_intrinsic_deg(31.0f, 19.0f, 42.0f));
    const Mat4 model2 = multiply(make_translation(-0.50f, 0.30f, -0.20f),
                                 make_rotation_xyz_intrinsic_deg(-22.0f, 38.0f, -15.0f));

    auto render_scene = [&](uint32_t* color_dst, bool scalar_only) {
        Renderer r{};
        r.force_scalar_ = scalar_only;
        r.bind_framebuffer(FramebufferView{color_dst, kW, kH, kW, s_depth_buf, kW});
        r.set_projection_matrix(m_proj);
        r.set_view_matrix(m_view);
        r.set_studio_lighting(studio);
        r.set_two_sided_lighting(true);
        r.set_cull_backfaces(true);
        r.set_material(mat);

        r.clear_gradient(0xFF0A1120u, 0xFF172236u);
        r.set_model_matrix(model0);
        (void)r.draw_mesh_solid(cube);
        r.set_model_matrix(model1);
        (void)r.draw_mesh_solid(cube);
        r.set_model_matrix(model2);
        (void)r.draw_mesh_solid(cube);
    };

    const uint64_t t0 = read_timer_us();
    render_scene(s_color_scalar, true);
    const uint64_t t1 = read_timer_us();
    render_scene(s_color_rvv, false);
    const uint64_t t2 = read_timer_us();

    uint32_t max_diff = 0;
    size_t non_bg_pixels = 0;
    for (size_t i = 0; i < kPix; ++i) {
        const uint32_t p0 = s_color_scalar[i];
        const uint32_t p1 = s_color_rvv[i];
        if ((p1 & 0x00FFFFFFu) != 0x000A1120u && (p1 & 0x00FFFFFFu) != 0x00172236u) {
            ++non_bg_pixels;
        }
        for (int shift = 0; shift < 32; shift += 8) {
            const uint32_t c0 = (p0 >> shift) & 0xFFu;
            const uint32_t c1 = (p1 >> shift) & 0xFFu;
            const uint32_t d = c0 > c1 ? (c0 - c1) : (c1 - c0);
            if (d > max_diff) max_diff = d;
        }
    }

    if (out_scalar_us) *out_scalar_us = static_cast<uint32_t>(t1 - t0);
    if (out_rvv_us)    *out_rvv_us    = static_cast<uint32_t>(t2 - t1);
    if (out_max_diff)  *out_max_diff  = max_diff;

    return mat_ok && (non_bg_pixels > 500u) && (max_diff <= 2u);
}

} // namespace render::gles1
