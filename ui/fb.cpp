// SPDX-License-Identifier: MIT OR Apache-2.0
/**
 * @file fb.cpp
 * @brief RVV128-accelerated framebuffer implementation with scalar fallback.
 */

#include "fb.hpp"
#include "../hal.hpp"
#include "../util.hpp"
#include <cstring>
#include <new>

#if defined(__riscv_vector) && defined(__riscv_v_intrinsic) && (__riscv_v_intrinsic >= 12000)
#define MINIOS_FB_RVV 1
#include <riscv_vector.h>
static_assert(__riscv_v_min_vlen >= 128, "Framebuffer RVV path requires VLEN >= 128");
#else
#define MINIOS_FB_RVV 0
#endif

namespace kernel {
namespace ui {

namespace {

alignas(Framebuffer) static unsigned char g_framebuffer_obj_storage[sizeof(Framebuffer)];
static bool g_framebuffer_constructed = false;
alignas(64) static uint32_t g_framebuffer_pixels[FB_WIDTH * FB_HEIGHT];

inline constexpr uint32_t pack_pixel(Color c) noexcept {
    return (static_cast<uint32_t>(c.a) << 24) |
           (static_cast<uint32_t>(c.r) << 16) |
           (static_cast<uint32_t>(c.g) << 8)  |
           static_cast<uint32_t>(c.b);
}

inline uint32_t lerp_channel(uint8_t a, uint8_t b, uint32_t num, uint32_t denom) noexcept {
    return (static_cast<uint32_t>(a) * (denom - num) +
            static_cast<uint32_t>(b) * num +
            (denom >> 1)) / denom;
}

inline uint32_t lerp_color_row(Color top_c, Color bot_c, uint32_t row, uint32_t denom) noexcept {
    const uint32_t ca = lerp_channel(top_c.a, bot_c.a, row, denom);
    const uint32_t cr = lerp_channel(top_c.r, bot_c.r, row, denom);
    const uint32_t cg = lerp_channel(top_c.g, bot_c.g, row, denom);
    const uint32_t cb = lerp_channel(top_c.b, bot_c.b, row, denom);
    return (ca << 24) | (cr << 16) | (cg << 8) | cb;
}

// ---- Scalar reference kernels (no auto-vectorization for true parity/timing) ----

__attribute__((noinline, optimize("no-tree-vectorize")))
void fill_u32_span_scalar(uint32_t* dst, size_t count, uint32_t pixel) noexcept {
    for (size_t i = 0; i < count; ++i) {
        dst[i] = pixel;
    }
}

__attribute__((noinline, optimize("no-tree-vectorize")))
void copy_u32_span_scalar(uint32_t* dst, const uint32_t* src, size_t count) noexcept {
    for (size_t i = 0; i < count; ++i) {
        dst[i] = src[i];
    }
}

__attribute__((noinline, optimize("no-tree-vectorize")))
void blend_u32_span_scalar(uint32_t* dst, size_t count,
                           uint16_t inv_a, uint16_t r_pre, uint16_t g_pre, uint16_t b_pre) noexcept {
    for (size_t i = 0; i < count; ++i) {
        const uint32_t bg = dst[i];
        const uint16_t bgr = static_cast<uint16_t>((bg >> 16) & 0xFFu);
        const uint16_t bgg = static_cast<uint16_t>((bg >>  8) & 0xFFu);
        const uint16_t bgb = static_cast<uint16_t>((bg      ) & 0xFFu);
        const uint8_t outr = static_cast<uint8_t>((r_pre + bgr * inv_a) / 255u);
        const uint8_t outg = static_cast<uint8_t>((g_pre + bgg * inv_a) / 255u);
        const uint8_t outb = static_cast<uint8_t>((b_pre + bgb * inv_a) / 255u);
        dst[i] = (0xFFu << 24) | (static_cast<uint32_t>(outr) << 16) |
                 (static_cast<uint32_t>(outg) << 8) | static_cast<uint32_t>(outb);
    }
}

// Inline scalar fallback used inside RVV text paths for edge-clipped glyphs
// (keeps vector registers from being clobbered across a noinline call boundary).
inline void draw_glyph_clipped_inline(uint32_t* buf, const uint8_t* glyph,
                                      int32_t gx, int32_t gy,
                                      int32_t px0, int32_t py0, int32_t px1, int32_t py1,
                                      int32_t s, uint32_t fg_px, uint32_t bg_px, bool draw_bg) noexcept {
    for (int32_t gr = 0; gr < 16; ++gr) {
        const int32_t ry0 = gy + gr * s;
        const int32_t ry1 = ry0 + s;
        if (ry1 <= py0) continue;
        if (ry0 >= py1) break;
        const uint8_t bits = glyph[gr];
        if (bits == 0 && !draw_bg) continue;
        const int32_t sy0 = ry0 < py0 ? py0 : ry0;
        const int32_t sy1 = ry1 > py1 ? py1 : ry1;
        for (int32_t py = sy0; py < sy1; ++py) {
            uint32_t* row = &buf[static_cast<uint32_t>(py) * FB_WIDTH];
            for (int32_t gc = 0; gc < 8; ++gc) {
                const bool on = (bits & (0x80u >> gc)) != 0;
                if (!on && !draw_bg) continue;
                const int32_t rx0 = gx + gc * s;
                const int32_t rx1 = rx0 + s;
                if (rx1 <= px0) continue;
                if (rx0 >= px1) break;
                const int32_t sx0 = rx0 < px0 ? px0 : rx0;
                const int32_t sx1 = rx1 > px1 ? px1 : rx1;
                const uint32_t px_col = on ? fg_px : bg_px;
                for (int32_t px = sx0; px < sx1; ++px) {
                    row[px] = px_col;
                }
            }
        }
    }
}

__attribute__((noinline, optimize("no-tree-vectorize")))
void draw_glyph_clipped_scalar(uint32_t* buf, const uint8_t* glyph,
                               int32_t gx, int32_t gy,
                               int32_t px0, int32_t py0, int32_t px1, int32_t py1,
                               int32_t s, uint32_t fg_px, uint32_t bg_px, bool draw_bg) noexcept {
    draw_glyph_clipped_inline(buf, glyph, gx, gy, px0, py0, px1, py1, s, fg_px, bg_px, draw_bg);
}

// ---- RVV VLEN=128 vectorized kernels ----

#if MINIOS_FB_RVV

inline void fill_u32_span_rvv_vec(uint32_t* dst, size_t count, vuint32m8_t v) noexcept {
    size_t rem = count;
    while (rem > 0) {
        const size_t vl = __riscv_vsetvl_e32m8(rem);
        __riscv_vse32_v_u32m8(dst, v, vl);
        dst += vl;
        rem -= vl;
    }
}

// Exact src-over blend for 16 pixels (64 bytes) per iteration at VLEN=128.
// Uses the exact integer identity: for all x in [0..65025],
//   y = x + 1;  (y + (y >> 8)) >> 8  ==  x / 255
// with +1 pre-folded into v_pre (100% bit-exact to scalar division by 255).
inline void blend_u32_span_rvv_vec(uint32_t* dst, size_t count,
                                   uint8_t inv_a, vuint16m8_t v_pre) noexcept {
    uint8_t* p = reinterpret_cast<uint8_t*>(dst);
    size_t rem_bytes = count * 4u;
    while (rem_bytes > 0) {
        const size_t vl_b = __riscv_vsetvl_e8m4(rem_bytes);
        const vuint8m4_t bg = __riscv_vle8_v_u8m4(p, vl_b);
        vuint16m8_t acc = __riscv_vwmulu_vx_u16m8(bg, inv_a, vl_b);
        acc = __riscv_vadd_vv_u16m8(acc, v_pre, vl_b);
        const vuint16m8_t hi = __riscv_vsrl_vx_u16m8(acc, 8u, vl_b);
        acc = __riscv_vadd_vv_u16m8(acc, hi, vl_b);
        const vuint8m4_t narrowed = __riscv_vnsrl_wx_u8m4(acc, 8u, vl_b);
        const vuint32m4_t out32 = __riscv_vor_vx_u32m4(
            __riscv_vreinterpret_v_u8m4_u32m4(narrowed), 0xFF000000u, vl_b >> 2);
        __riscv_vse8_v_u8m4(p, __riscv_vreinterpret_v_u32m4_u8m4(out32), vl_b);
        p += vl_b;
        rem_bytes -= vl_b;
    }
}

alignas(16) static constexpr uint32_t kGlyphMask1[8] = {
    0x80u, 0x40u, 0x20u, 0x10u, 0x08u, 0x04u, 0x02u, 0x01u
};
alignas(16) static constexpr uint32_t kGlyphMask2[16] = {
    0x80u, 0x80u, 0x40u, 0x40u, 0x20u, 0x20u, 0x10u, 0x10u,
    0x08u, 0x08u, 0x04u, 0x04u, 0x02u, 0x02u, 0x01u, 0x01u
};
alignas(16) static constexpr uint32_t kGlyphMask3[24] = {
    0x80u, 0x80u, 0x80u, 0x40u, 0x40u, 0x40u, 0x20u, 0x20u, 0x20u,
    0x10u, 0x10u, 0x10u, 0x08u, 0x08u, 0x08u, 0x04u, 0x04u, 0x04u,
    0x02u, 0x02u, 0x02u, 0x01u, 0x01u, 0x01u
};

inline void draw_glyph_unclipped_s1_rvv(uint32_t* buf, const uint8_t* glyph,
                                        int32_t gx, int32_t gy,
                                        uint32_t fg_px, bool draw_bg,
                                        vuint32m2_t v_mask, vuint32m2_t v_fg,
                                        vuint32m2_t v_bg) noexcept {
    uint32_t* row = &buf[static_cast<uint32_t>(gy) * FB_WIDTH + static_cast<uint32_t>(gx)];
    for (int32_t gr = 0; gr < 16; ++gr) {
        const uint8_t bits = glyph[gr];
        if (bits == 0) {
            if (draw_bg) __riscv_vse32_v_u32m2(row, v_bg, 8);
        } else {
            const vbool16_t m = __riscv_vmsne_vx_u32m2_b16(
                __riscv_vand_vx_u32m2(v_mask, bits, 8), 0u, 8);
            if (draw_bg) {
                __riscv_vse32_v_u32m2(row, __riscv_vmerge_vxm_u32m2(v_bg, fg_px, m, 8), 8);
            } else {
                __riscv_vse32_v_u32m2_m(m, row, v_fg, 8);
            }
        }
        row += FB_WIDTH;
    }
}

inline void draw_glyph_unclipped_s2_rvv(uint32_t* buf, const uint8_t* glyph,
                                        int32_t gx, int32_t gy,
                                        uint32_t fg_px, bool draw_bg,
                                        vuint32m4_t v_mask, vuint32m4_t v_fg,
                                        vuint32m4_t v_bg) noexcept {
    uint32_t* row = &buf[static_cast<uint32_t>(gy) * FB_WIDTH + static_cast<uint32_t>(gx)];
    for (int32_t gr = 0; gr < 16; ++gr) {
        const uint8_t bits = glyph[gr];
        if (bits == 0) {
            if (draw_bg) {
                __riscv_vse32_v_u32m4(row, v_bg, 16);
                __riscv_vse32_v_u32m4(row + FB_WIDTH, v_bg, 16);
            }
        } else {
            const vbool8_t m = __riscv_vmsne_vx_u32m4_b8(
                __riscv_vand_vx_u32m4(v_mask, bits, 16), 0u, 16);
            if (draw_bg) {
                const vuint32m4_t px = __riscv_vmerge_vxm_u32m4(v_bg, fg_px, m, 16);
                __riscv_vse32_v_u32m4(row, px, 16);
                __riscv_vse32_v_u32m4(row + FB_WIDTH, px, 16);
            } else {
                __riscv_vse32_v_u32m4_m(m, row, v_fg, 16);
                __riscv_vse32_v_u32m4_m(m, row + FB_WIDTH, v_fg, 16);
            }
        }
        row += FB_WIDTH * 2u;
    }
}

inline void draw_glyph_unclipped_s3_rvv(uint32_t* buf, const uint8_t* glyph,
                                        int32_t gx, int32_t gy,
                                        uint32_t fg_px, uint32_t bg_px, bool draw_bg,
                                        vuint32m8_t v_mask) noexcept {
    uint32_t* row = &buf[static_cast<uint32_t>(gy) * FB_WIDTH + static_cast<uint32_t>(gx)];
    if (draw_bg) {
        const vuint32m8_t v_bg = __riscv_vmv_v_x_u32m8(bg_px, 24);
        for (int32_t gr = 0; gr < 16; ++gr) {
            const uint8_t bits = glyph[gr];
            if (bits == 0) {
                __riscv_vse32_v_u32m8(row, v_bg, 24);
                __riscv_vse32_v_u32m8(row + FB_WIDTH, v_bg, 24);
                __riscv_vse32_v_u32m8(row + FB_WIDTH * 2u, v_bg, 24);
            } else {
                const vbool4_t m = __riscv_vmsne_vx_u32m8_b4(
                    __riscv_vand_vx_u32m8(v_mask, bits, 24), 0u, 24);
                const vuint32m8_t px = __riscv_vmerge_vxm_u32m8(v_bg, fg_px, m, 24);
                __riscv_vse32_v_u32m8(row, px, 24);
                __riscv_vse32_v_u32m8(row + FB_WIDTH, px, 24);
                __riscv_vse32_v_u32m8(row + FB_WIDTH * 2u, px, 24);
            }
            row += FB_WIDTH * 3u;
        }
    } else {
        const vuint32m8_t v_fg = __riscv_vmv_v_x_u32m8(fg_px, 24);
        for (int32_t gr = 0; gr < 16; ++gr) {
            const uint8_t bits = glyph[gr];
            if (bits != 0) {
                const vbool4_t m = __riscv_vmsne_vx_u32m8_b4(
                    __riscv_vand_vx_u32m8(v_mask, bits, 24), 0u, 24);
                __riscv_vse32_v_u32m8_m(m, row, v_fg, 24);
                __riscv_vse32_v_u32m8_m(m, row + FB_WIDTH, v_fg, 24);
                __riscv_vse32_v_u32m8_m(m, row + FB_WIDTH * 2u, v_fg, 24);
            }
            row += FB_WIDTH * 3u;
        }
    }
}

#endif // MINIOS_FB_RVV

inline void fill_u32_span(uint32_t* dst, size_t count, uint32_t pixel, bool force_scalar) noexcept {
#if MINIOS_FB_RVV
    if (!force_scalar && count > 0) {
        const vuint32m8_t v = __riscv_vmv_v_x_u32m8(pixel, __riscv_vsetvlmax_e32m8());
        fill_u32_span_rvv_vec(dst, count, v);
        return;
    }
#else
    (void)force_scalar;
#endif
    fill_u32_span_scalar(dst, count, pixel);
}

inline void copy_u32_span(uint32_t* dst, const uint32_t* src, size_t count, bool force_scalar) noexcept {
#if MINIOS_FB_RVV
    if (!force_scalar && count > 0) {
        size_t rem = count;
        while (rem > 0) {
            const size_t vl = __riscv_vsetvl_e32m8(rem);
            const vuint32m8_t v = __riscv_vle32_v_u32m8(src, vl);
            __riscv_vse32_v_u32m8(dst, v, vl);
            src += vl;
            dst += vl;
            rem -= vl;
        }
        return;
    }
#else
    (void)force_scalar;
#endif
    copy_u32_span_scalar(dst, src, count);
}

inline uint32_t rounded_corner_inset(uint32_t row, uint32_t h, uint32_t r) noexcept {
    if (r == 0 || h == 0) return 0;
    uint32_t dy = 0;
    if (row < r) {
        dy = row;
    } else if (row + r >= h) {
        dy = (h - 1u) - row;
    } else {
        return 0;
    }
    const int32_t r2 = static_cast<int32_t>(2u * r);
    const int32_t cdy = r2 - static_cast<int32_t>(2u * dy + 1u);
    const int32_t rad_sq = r2 * r2;
    const int32_t cdy_sq = cdy * cdy;
    uint32_t inset = 0;
    while (inset < r) {
        const int32_t cdx = r2 - static_cast<int32_t>(2u * inset + 1u);
        if (cdx * cdx + cdy_sq <= rad_sq) break;
        ++inset;
    }
    return inset;
}

inline void fill_span_clipped(uint32_t* buf, int32_t y, int32_t x0, int32_t x1,
                              uint32_t pixel, bool force_scalar) noexcept {
    if (y < 0 || y >= static_cast<int32_t>(FB_HEIGHT)) return;
    if (x0 < 0) x0 = 0;
    if (x1 > static_cast<int32_t>(FB_WIDTH)) x1 = static_cast<int32_t>(FB_WIDTH);
    if (x0 >= x1) return;
    uint32_t* dst = &buf[static_cast<uint32_t>(y) * FB_WIDTH + static_cast<uint32_t>(x0)];
    fill_u32_span(dst, static_cast<size_t>(x1 - x0), pixel, force_scalar);
}

#if MINIOS_FB_RVV
inline void fill_span_clipped_rvv(uint32_t* buf, int32_t y, int32_t x0, int32_t x1,
                                  vuint32m8_t v_pixel) noexcept {
    if (y < 0 || y >= static_cast<int32_t>(FB_HEIGHT)) return;
    if (x0 < 0) x0 = 0;
    if (x1 > static_cast<int32_t>(FB_WIDTH)) x1 = static_cast<int32_t>(FB_WIDTH);
    if (x0 >= x1) return;
    uint32_t* dst = &buf[static_cast<uint32_t>(y) * FB_WIDTH + static_cast<uint32_t>(x0)];
    fill_u32_span_rvv_vec(dst, static_cast<size_t>(x1 - x0), v_pixel);
}
#endif

uint64_t read_timer_us() noexcept {
    auto* plat = kernel::hal::get_platform();
    auto* timer = plat ? plat->get_timer_ops() : nullptr;
    return timer ? timer->get_system_time_us() : 0ULL;
}

} // namespace

// 8x16 industrial CNC bitmap font, ASCII 32-126:
// - Capitals & digits on rows 0-12, x-height rows 4-12, descenders 13-15.
// - Strict 1px right sidebearing (bit 0 == 0 on every printable glyph except '_')
//   so adjacent glyphs (M/W/V/4/0) never collide at any scale.
// - Operator-critical shapes: crisp slim-slashed 0 (distinct from O/8 at scale=1..3),
//   flagged+serifed 1 (distinct from I/l), clean angled 7, smooth-tapered V,
//   crisp double-V W, balanced 8, clear '+' cross and '/' '\' slashes.
const uint8_t Framebuffer::font_8x16[95][16] = {
    // Space (32)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    // ! (33)
    {0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x00,0x00,0x18,0x18,0x00,0x00,0x00},
    // " (34)
    {0x66,0x66,0x66,0x66,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    // # (35)
    {0x00,0x24,0x24,0x7E,0x7E,0x24,0x24,0x7E,0x7E,0x24,0x24,0x00,0x00,0x00,0x00,0x00},
    // $ (36)
    {0x18,0x3E,0x66,0x60,0x60,0x3C,0x1E,0x06,0x06,0x66,0x7C,0x18,0x18,0x00,0x00,0x00},
    // % (37)
    {0x00,0x62,0x66,0x0C,0x0C,0x18,0x18,0x30,0x30,0x66,0x46,0x00,0x00,0x00,0x00,0x00},
    // & (38)
    {0x38,0x6C,0x6C,0x38,0x30,0x7A,0x6E,0x66,0x66,0x6E,0x3A,0x00,0x00,0x00,0x00,0x00},
    // ' (39)
    {0x18,0x18,0x18,0x30,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    // ( (40)
    {0x0C,0x18,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x18,0x0C,0x00,0x00,0x00},
    // ) (41)
    {0x30,0x18,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x18,0x30,0x00,0x00,0x00},
    // * (42)
    {0x00,0x00,0x00,0x00,0x66,0x3C,0x7E,0x3C,0x66,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    // + (43)
    {0x00,0x00,0x00,0x18,0x18,0x18,0x7E,0x7E,0x18,0x18,0x18,0x00,0x00,0x00,0x00,0x00},
    // , (44)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x30,0x00,0x00,0x00},
    // - (45)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x7E,0x7E,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    // . (46)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00,0x00,0x00},
    // / (47)
    {0x06,0x06,0x0C,0x0C,0x0C,0x18,0x18,0x18,0x30,0x30,0x30,0x60,0x60,0x00,0x00,0x00},
    // 0 (48) — crisp slim diagonal slash, unmistakable vs O and 8
    {0x3C,0x7E,0x66,0x66,0x66,0x6E,0x76,0x66,0x66,0x66,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // 1 (49) — clean top flag + 2-row base serif
    {0x18,0x38,0x78,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x7E,0x7E,0x00,0x00,0x00},
    // 2 (50)
    {0x3C,0x7E,0x66,0x06,0x06,0x0C,0x18,0x30,0x60,0x60,0x60,0x7E,0x7E,0x00,0x00,0x00},
    // 3 (51)
    {0x3C,0x7E,0x66,0x06,0x06,0x1C,0x1C,0x06,0x06,0x06,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // 4 (52) — strict 6px width (bits 6..1, bit 0 == 0)
    {0x0C,0x1C,0x3C,0x6C,0x6C,0x6C,0x6C,0x7E,0x7E,0x0C,0x0C,0x0C,0x0C,0x00,0x00,0x00},
    // 5 (53)
    {0x7E,0x7E,0x60,0x60,0x7C,0x7E,0x06,0x06,0x06,0x06,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // 6 (54)
    {0x3C,0x7C,0x60,0x60,0x7C,0x7E,0x66,0x66,0x66,0x66,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // 7 (55) — crisp 2-row top bar + smooth angled stem
    {0x7E,0x7E,0x06,0x0C,0x0C,0x18,0x18,0x18,0x30,0x30,0x30,0x30,0x30,0x00,0x00,0x00},
    // 8 (56) — symmetric upper & lower bowls
    {0x3C,0x7E,0x66,0x66,0x66,0x3C,0x3C,0x66,0x66,0x66,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // 9 (57)
    {0x3C,0x7E,0x66,0x66,0x66,0x66,0x7E,0x3E,0x06,0x06,0x06,0x3E,0x3C,0x00,0x00,0x00},
    // : (58)
    {0x00,0x00,0x00,0x00,0x18,0x18,0x00,0x00,0x00,0x00,0x18,0x18,0x00,0x00,0x00,0x00},
    // ; (59)
    {0x00,0x00,0x00,0x00,0x18,0x18,0x00,0x00,0x00,0x00,0x18,0x18,0x30,0x00,0x00,0x00},
    // < (60)
    {0x00,0x00,0x06,0x0C,0x18,0x30,0x60,0x30,0x18,0x0C,0x06,0x00,0x00,0x00,0x00,0x00},
    // = (61)
    {0x00,0x00,0x00,0x00,0x7E,0x7E,0x00,0x00,0x7E,0x7E,0x00,0x00,0x00,0x00,0x00,0x00},
    // > (62)
    {0x00,0x00,0x60,0x30,0x18,0x0C,0x06,0x0C,0x18,0x30,0x60,0x00,0x00,0x00,0x00,0x00},
    // ? (63)
    {0x3C,0x7E,0x66,0x06,0x0C,0x18,0x18,0x18,0x00,0x00,0x00,0x18,0x18,0x00,0x00,0x00},
    // @ (64)
    {0x3C,0x66,0x66,0x6E,0x6A,0x6A,0x6A,0x6E,0x60,0x60,0x62,0x3E,0x00,0x00,0x00,0x00},
    // A (65)
    {0x3C,0x7E,0x66,0x66,0x66,0x66,0x7E,0x7E,0x66,0x66,0x66,0x66,0x66,0x00,0x00,0x00},
    // B (66)
    {0x7C,0x7E,0x66,0x66,0x66,0x7C,0x7C,0x66,0x66,0x66,0x66,0x7E,0x7C,0x00,0x00,0x00},
    // C (67)
    {0x3C,0x7E,0x66,0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // D (68)
    {0x78,0x7C,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x7C,0x78,0x00,0x00,0x00},
    // E (69)
    {0x7E,0x7E,0x60,0x60,0x60,0x7C,0x7C,0x60,0x60,0x60,0x60,0x7E,0x7E,0x00,0x00,0x00},
    // F (70)
    {0x7E,0x7E,0x60,0x60,0x60,0x7C,0x7C,0x60,0x60,0x60,0x60,0x60,0x60,0x00,0x00,0x00},
    // G (71)
    {0x3C,0x7E,0x66,0x60,0x60,0x60,0x6E,0x6E,0x66,0x66,0x66,0x7E,0x3E,0x00,0x00,0x00},
    // H (72)
    {0x66,0x66,0x66,0x66,0x66,0x7E,0x7E,0x66,0x66,0x66,0x66,0x66,0x66,0x00,0x00,0x00},
    // I (73)
    {0x3C,0x3C,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x3C,0x3C,0x00,0x00,0x00},
    // J (74)
    {0x1E,0x1E,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x6C,0x6C,0x7C,0x38,0x00,0x00,0x00},
    // K (75)
    {0x66,0x66,0x6C,0x6C,0x78,0x70,0x70,0x78,0x6C,0x6C,0x66,0x66,0x66,0x00,0x00,0x00},
    // L (76)
    {0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x7E,0x7E,0x00,0x00,0x00},
    // M (77) — crisp center V apex, bit 0 == 0
    {0xC6,0xEE,0xFE,0xFE,0xD6,0xD6,0xD6,0xC6,0xC6,0xC6,0xC6,0xC6,0xC6,0x00,0x00,0x00},
    // N (78)
    {0x66,0x76,0x76,0x7E,0x7E,0x6E,0x6E,0x66,0x66,0x66,0x66,0x66,0x66,0x00,0x00,0x00},
    // O (79) — completely open oval, distinct from slashed 0
    {0x3C,0x7E,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // P (80)
    {0x7C,0x7E,0x66,0x66,0x66,0x7E,0x7C,0x60,0x60,0x60,0x60,0x60,0x60,0x00,0x00,0x00},
    // Q (81)
    {0x3C,0x7E,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x6E,0x7E,0x3E,0x06,0x00,0x00},
    // R (82)
    {0x7C,0x7E,0x66,0x66,0x66,0x7E,0x7C,0x6C,0x6C,0x66,0x66,0x66,0x66,0x00,0x00,0x00},
    // S (83)
    {0x3C,0x7E,0x66,0x60,0x60,0x3C,0x3C,0x06,0x06,0x06,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // T (84)
    {0x7E,0x7E,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x00,0x00,0x00},
    // U (85)
    {0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x7E,0x3C,0x00,0x00,0x00},
    // V (86) — smooth symmetric taper rows 0..12, bit 0 == 0
    {0xC6,0xC6,0xC6,0xC6,0x6C,0x6C,0x6C,0x6C,0x38,0x38,0x38,0x38,0x10,0x00,0x00,0x00},
    // W (87) — balanced double-V with clean center notch, bit 0 == 0
    {0xC6,0xC6,0xC6,0xC6,0xC6,0xD6,0xD6,0xD6,0xD6,0xD6,0xEE,0x6C,0x6C,0x00,0x00,0x00},
    // X (88)
    {0x66,0x66,0x66,0x3C,0x3C,0x18,0x18,0x18,0x3C,0x3C,0x66,0x66,0x66,0x00,0x00,0x00},
    // Y (89)
    {0x66,0x66,0x66,0x66,0x3C,0x3C,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x00,0x00,0x00},
    // Z (90)
    {0x7E,0x7E,0x06,0x0C,0x0C,0x18,0x18,0x30,0x30,0x60,0x60,0x7E,0x7E,0x00,0x00,0x00},
    // [ (91)
    {0x3C,0x3C,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x3C,0x3C,0x00,0x00,0x00},
    // backslash (92)
    {0x60,0x60,0x30,0x30,0x30,0x18,0x18,0x18,0x0C,0x0C,0x0C,0x06,0x06,0x00,0x00,0x00},
    // ] (93)
    {0x3C,0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x3C,0x00,0x00,0x00},
    // ^ (94)
    {0x18,0x3C,0x66,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    // _ (95)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF,0x00},
    // ` (96)
    {0x30,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    // a (97)
    {0x00,0x00,0x00,0x00,0x3C,0x06,0x06,0x3E,0x66,0x66,0x66,0x66,0x3E,0x00,0x00,0x00},
    // b (98)
    {0x60,0x60,0x60,0x60,0x7C,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x7C,0x00,0x00,0x00},
    // c (99)
    {0x00,0x00,0x00,0x00,0x3C,0x66,0x60,0x60,0x60,0x60,0x60,0x66,0x3C,0x00,0x00,0x00},
    // d (100)
    {0x06,0x06,0x06,0x06,0x3E,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x3E,0x00,0x00,0x00},
    // e (101)
    {0x00,0x00,0x00,0x00,0x3C,0x66,0x66,0x7E,0x60,0x60,0x60,0x66,0x3C,0x00,0x00,0x00},
    // f (102)
    {0x1C,0x30,0x30,0x30,0x7C,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x00,0x00,0x00},
    // g (103)
    {0x00,0x00,0x00,0x00,0x3E,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x3E,0x06,0x66,0x3C},
    // h (104)
    {0x60,0x60,0x60,0x60,0x7C,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x00,0x00,0x00},
    // i (105)
    {0x00,0x18,0x18,0x00,0x38,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x3C,0x00,0x00,0x00},
    // j (106)
    {0x00,0x0C,0x0C,0x00,0x1C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x0C,0x6C,0x38},
    // k (107)
    {0x60,0x60,0x60,0x60,0x66,0x6C,0x78,0x70,0x78,0x6C,0x6C,0x66,0x66,0x00,0x00,0x00},
    // l (108)
    {0x38,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x3C,0x00,0x00,0x00},
    // m (109)
    {0x00,0x00,0x00,0x00,0xEC,0xFE,0xD6,0xD6,0xD6,0xD6,0xD6,0xD6,0xD6,0x00,0x00,0x00},
    // n (110)
    {0x00,0x00,0x00,0x00,0x7C,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x00,0x00,0x00},
    // o (111)
    {0x00,0x00,0x00,0x00,0x3C,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x3C,0x00,0x00,0x00},
    // p (112)
    {0x00,0x00,0x00,0x00,0x7C,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x7C,0x60,0x60,0x60},
    // q (113)
    {0x00,0x00,0x00,0x00,0x3E,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x3E,0x06,0x06,0x06},
    // r (114)
    {0x00,0x00,0x00,0x00,0x6E,0x78,0x70,0x60,0x60,0x60,0x60,0x60,0x60,0x00,0x00,0x00},
    // s (115)
    {0x00,0x00,0x00,0x00,0x3E,0x60,0x60,0x60,0x3C,0x06,0x06,0x06,0x7C,0x00,0x00,0x00},
    // t (116)
    {0x00,0x30,0x30,0x30,0x7C,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x1C,0x00,0x00,0x00},
    // u (117)
    {0x00,0x00,0x00,0x00,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x3E,0x00,0x00,0x00},
    // v (118) — smooth taper
    {0x00,0x00,0x00,0x00,0x66,0x66,0x66,0x66,0x66,0x3C,0x3C,0x18,0x18,0x00,0x00,0x00},
    // w (119) — clean double-V, bit 0 == 0
    {0x00,0x00,0x00,0x00,0xC6,0xC6,0xC6,0xC6,0xD6,0xD6,0xEE,0x6C,0x6C,0x00,0x00,0x00},
    // x (120)
    {0x00,0x00,0x00,0x00,0x66,0x66,0x3C,0x3C,0x18,0x3C,0x3C,0x66,0x66,0x00,0x00,0x00},
    // y (121)
    {0x00,0x00,0x00,0x00,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x66,0x3E,0x06,0x0C,0x78},
    // z (122)
    {0x00,0x00,0x00,0x00,0x7E,0x06,0x0C,0x18,0x18,0x30,0x60,0x60,0x7E,0x00,0x00,0x00},
    // { (123)
    {0x0E,0x18,0x18,0x18,0x18,0x30,0x60,0x30,0x18,0x18,0x18,0x18,0x0E,0x00,0x00,0x00},
    // | (124)
    {0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x00,0x00,0x00},
    // } (125)
    {0x70,0x18,0x18,0x18,0x18,0x0C,0x06,0x0C,0x18,0x18,0x18,0x18,0x70,0x00,0x00,0x00},
    // ~ (126) — bit 0 == 0
    {0x00,0x00,0x00,0x00,0x32,0x7E,0x4C,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
};

bool Framebuffer::is_rvv_enabled() noexcept {
    return MINIOS_FB_RVV != 0;
}

Framebuffer::Framebuffer()
    : buffer_(nullptr)
    , dirty_(true)
    , force_scalar_(false) {
    buffer_ = g_framebuffer_pixels;
    clear(Color::Black());
}

Framebuffer::~Framebuffer() {
    buffer_ = nullptr;
}

void Framebuffer::clear(Color c) {
    const uint32_t pixel = pack_pixel(c);
    fill_u32_span(buffer_, static_cast<size_t>(FB_WIDTH) * FB_HEIGHT, pixel, force_scalar_);
    mark_dirty_rect(0, 0, FB_WIDTH, FB_HEIGHT);
}

void Framebuffer::set_pixel(int32_t x, int32_t y, Color c) {
    if (x < 0 || x >= static_cast<int32_t>(FB_WIDTH) || y < 0 || y >= static_cast<int32_t>(FB_HEIGHT)) return;
    buffer_[pixel_index(x, y)] = pack_pixel(c);
    mark_dirty_rect(x, y, 1, 1);
}

Color Framebuffer::get_pixel(int32_t x, int32_t y) const {
    if (x < 0 || x >= static_cast<int32_t>(FB_WIDTH) || y < 0 || y >= static_cast<int32_t>(FB_HEIGHT)) return Color::Black();
    const uint32_t p = buffer_[pixel_index(x, y)];
    return Color(static_cast<uint8_t>((p >> 16) & 0xFFu),
                 static_cast<uint8_t>((p >> 8) & 0xFFu),
                 static_cast<uint8_t>(p & 0xFFu),
                 static_cast<uint8_t>((p >> 24) & 0xFFu));
}

void Framebuffer::mark_dirty_rect(int32_t x, int32_t y, uint32_t w, uint32_t h) {
    if (x < 0) { if (static_cast<uint32_t>(-x) >= w) return; w -= static_cast<uint32_t>(-x); x = 0; }
    if (y < 0) { if (static_cast<uint32_t>(-y) >= h) return; h -= static_cast<uint32_t>(-y); y = 0; }
    if (static_cast<uint32_t>(x) >= FB_WIDTH || static_cast<uint32_t>(y) >= FB_HEIGHT) return;
    const uint32_t max_w = FB_WIDTH - static_cast<uint32_t>(x);
    const uint32_t max_h = FB_HEIGHT - static_cast<uint32_t>(y);
    if (w > max_w) w = max_w;
    if (h > max_h) h = max_h;
    if (w == 0 || h == 0) return;
    const uint32_t ux = static_cast<uint32_t>(x);
    const uint32_t uy = static_cast<uint32_t>(y);
    if (!dirty_ || damage_w_ == 0 || damage_h_ == 0) {
        damage_x_ = ux;
        damage_y_ = uy;
        damage_w_ = w;
        damage_h_ = h;
    } else {
        const uint32_t x1_existing = damage_x_ + damage_w_;
        const uint32_t y1_existing = damage_y_ + damage_h_;
        const uint32_t x1_new      = ux + w;
        const uint32_t y1_new      = uy + h;
        const uint32_t union_x  = ux < damage_x_ ? ux : damage_x_;
        const uint32_t union_y  = uy < damage_y_ ? uy : damage_y_;
        const uint32_t union_x1 = x1_existing > x1_new ? x1_existing : x1_new;
        const uint32_t union_y1 = y1_existing > y1_new ? y1_existing : y1_new;
        damage_x_ = union_x;
        damage_y_ = union_y;
        damage_w_ = union_x1 - union_x;
        damage_h_ = union_y1 - union_y;
    }
    dirty_ = true;
}

void Framebuffer::fill_rect(int32_t x, int32_t y, uint32_t w, uint32_t h, Color c) {
    if (x < 0) { if (static_cast<uint32_t>(-x) >= w) return; w -= static_cast<uint32_t>(-x); x = 0; }
    if (y < 0) { if (static_cast<uint32_t>(-y) >= h) return; h -= static_cast<uint32_t>(-y); y = 0; }
    if (static_cast<uint32_t>(x) >= FB_WIDTH || static_cast<uint32_t>(y) >= FB_HEIGHT) return;
    const uint32_t max_w = FB_WIDTH - static_cast<uint32_t>(x);
    const uint32_t max_h = FB_HEIGHT - static_cast<uint32_t>(y);
    if (w > max_w) w = max_w;
    if (h > max_h) h = max_h;
    if (w == 0 || h == 0) return;

    const uint32_t pixel = pack_pixel(c);
    if (x == 0 && w == FB_WIDTH) {
        fill_u32_span(&buffer_[static_cast<uint32_t>(y) * FB_WIDTH],
                      static_cast<size_t>(FB_WIDTH) * h, pixel, force_scalar_);
    } else {
#if MINIOS_FB_RVV
        if (!force_scalar_) {
            const vuint32m8_t v = __riscv_vmv_v_x_u32m8(pixel, __riscv_vsetvlmax_e32m8());
            uint32_t* row_ptr = &buffer_[static_cast<uint32_t>(y) * FB_WIDTH + static_cast<uint32_t>(x)];
            for (uint32_t row = 0; row < h; ++row) {
                fill_u32_span_rvv_vec(row_ptr, w, v);
                row_ptr += FB_WIDTH;
            }
        } else
#endif
        {
            uint32_t* row_ptr = &buffer_[static_cast<uint32_t>(y) * FB_WIDTH + static_cast<uint32_t>(x)];
            for (uint32_t row = 0; row < h; ++row) {
                fill_u32_span_scalar(row_ptr, w, pixel);
                row_ptr += FB_WIDTH;
            }
        }
    }
    mark_dirty_rect(x, y, w, h);
}

void Framebuffer::fill_rect_vgrad(int32_t x, int32_t y, uint32_t w, uint32_t h,
                                  Color top_c, Color bot_c) {
    if (w == 0 || h == 0) return;
    if (h == 1 || pack_pixel(top_c) == pack_pixel(bot_c)) {
        fill_rect(x, y, w, h, top_c);
        return;
    }
    const int32_t orig_y = y;
    const uint32_t orig_h = h;
    if (x < 0) { if (static_cast<uint32_t>(-x) >= w) return; w -= static_cast<uint32_t>(-x); x = 0; }
    if (y < 0) { if (static_cast<uint32_t>(-y) >= h) return; h -= static_cast<uint32_t>(-y); y = 0; }
    if (static_cast<uint32_t>(x) >= FB_WIDTH || static_cast<uint32_t>(y) >= FB_HEIGHT) return;
    const uint32_t max_w = FB_WIDTH - static_cast<uint32_t>(x);
    const uint32_t max_h = FB_HEIGHT - static_cast<uint32_t>(y);
    if (w > max_w) w = max_w;
    if (h > max_h) h = max_h;
    if (w == 0 || h == 0) return;

    const uint32_t denom = orig_h - 1u;
    const uint32_t row_off = static_cast<uint32_t>(y - orig_y);
    uint32_t* row_ptr = &buffer_[static_cast<uint32_t>(y) * FB_WIDTH + static_cast<uint32_t>(x)];
    for (uint32_t row = 0; row < h; ++row) {
        const uint32_t px = lerp_color_row(top_c, bot_c, row_off + row, denom);
        fill_u32_span(row_ptr, w, px, force_scalar_);
        row_ptr += FB_WIDTH;
    }
    mark_dirty_rect(x, y, w, h);
}

void Framebuffer::fill_rect_alpha(int32_t x, int32_t y, uint32_t w, uint32_t h, Color c) {
    if (c.a == 255) { fill_rect(x, y, w, h, c); return; }
    if (c.a == 0)   return;
    if (x < 0) { if (static_cast<uint32_t>(-x) >= w) return; w -= static_cast<uint32_t>(-x); x = 0; }
    if (y < 0) { if (static_cast<uint32_t>(-y) >= h) return; h -= static_cast<uint32_t>(-y); y = 0; }
    if (static_cast<uint32_t>(x) >= FB_WIDTH || static_cast<uint32_t>(y) >= FB_HEIGHT) return;
    const uint32_t max_w = FB_WIDTH - static_cast<uint32_t>(x);
    const uint32_t max_h = FB_HEIGHT - static_cast<uint32_t>(y);
    if (w > max_w) w = max_w;
    if (h > max_h) h = max_h;
    if (w == 0 || h == 0) return;

    const uint16_t a     = c.a;
    const uint16_t inv_a = static_cast<uint16_t>(255u - a);
    const uint16_t r_pre = static_cast<uint16_t>(static_cast<uint16_t>(c.r) * a);
    const uint16_t g_pre = static_cast<uint16_t>(static_cast<uint16_t>(c.g) * a);
    const uint16_t b_pre = static_cast<uint16_t>(static_cast<uint16_t>(c.b) * a);

#if MINIOS_FB_RVV
    if (!force_scalar_) {
        const uint64_t pre64 =
            static_cast<uint64_t>(b_pre + 1u) |
            (static_cast<uint64_t>(g_pre + 1u) << 16) |
            (static_cast<uint64_t>(r_pre + 1u) << 32);
        const vuint16m8_t v_pre = __riscv_vreinterpret_v_u64m8_u16m8(
            __riscv_vmv_v_x_u64m8(pre64, __riscv_vsetvlmax_e64m8()));
        const uint8_t inv_a_u8 = static_cast<uint8_t>(inv_a);
        if (x == 0 && w == FB_WIDTH) {
            blend_u32_span_rvv_vec(&buffer_[static_cast<uint32_t>(y) * FB_WIDTH],
                                   static_cast<size_t>(FB_WIDTH) * h, inv_a_u8, v_pre);
        } else {
            uint32_t* row_ptr = &buffer_[static_cast<uint32_t>(y) * FB_WIDTH + static_cast<uint32_t>(x)];
            for (uint32_t row = 0; row < h; ++row) {
                blend_u32_span_rvv_vec(row_ptr, w, inv_a_u8, v_pre);
                row_ptr += FB_WIDTH;
            }
        }
    } else
#endif
    {
        if (x == 0 && w == FB_WIDTH) {
            blend_u32_span_scalar(&buffer_[static_cast<uint32_t>(y) * FB_WIDTH],
                                  static_cast<size_t>(FB_WIDTH) * h,
                                  inv_a, r_pre, g_pre, b_pre);
        } else {
            uint32_t* row_ptr = &buffer_[static_cast<uint32_t>(y) * FB_WIDTH + static_cast<uint32_t>(x)];
            for (uint32_t row = 0; row < h; ++row) {
                blend_u32_span_scalar(row_ptr, w, inv_a, r_pre, g_pre, b_pre);
                row_ptr += FB_WIDTH;
            }
        }
    }
    mark_dirty_rect(x, y, w, h);
}

void Framebuffer::draw_rect(int32_t x, int32_t y, uint32_t w, uint32_t h, Color c, uint32_t line_width) {
    if (w == 0 || h == 0 || line_width == 0) return;
    if (line_width * 2u >= w || line_width * 2u >= h) {
        fill_rect(x, y, w, h, c);
        return;
    }
    // Top
    fill_rect(x, y, w, line_width, c);
    // Bottom
    fill_rect(x, y + static_cast<int32_t>(h - line_width), w, line_width, c);
    // Left
    fill_rect(x, y + static_cast<int32_t>(line_width), line_width, h - 2u * line_width, c);
    // Right
    fill_rect(x + static_cast<int32_t>(w - line_width), y + static_cast<int32_t>(line_width),
              line_width, h - 2u * line_width, c);
}

void Framebuffer::fill_rounded_rect(int32_t x, int32_t y, uint32_t w, uint32_t h,
                                    uint32_t radius, Color c) {
    if (w == 0 || h == 0) return;
    uint32_t r = radius;
    if (r > w / 2u) r = w / 2u;
    if (r > h / 2u) r = h / 2u;
    if (r <= 1u) {
        fill_rect(x, y, w, h, c);
        return;
    }
    const uint32_t pixel = pack_pixel(c);
#if MINIOS_FB_RVV
    if (!force_scalar_) {
        const vuint32m8_t v = __riscv_vmv_v_x_u32m8(pixel, __riscv_vsetvlmax_e32m8());
        // Top and bottom rounded corner bands (reusing symmetric inset).
        for (uint32_t row = 0; row < r; ++row) {
            const uint32_t inset = rounded_corner_inset(row, h, r);
            const int32_t rx0 = x + static_cast<int32_t>(inset);
            const int32_t rx1 = x + static_cast<int32_t>(w - inset);
            fill_span_clipped_rvv(buffer_, y + static_cast<int32_t>(row), rx0, rx1, v);
            const uint32_t bot_row = (h - 1u) - row;
            if (bot_row != row) {
                fill_span_clipped_rvv(buffer_, y + static_cast<int32_t>(bot_row), rx0, rx1, v);
            }
        }
        // Straight interior scanlines (inset == 0).
        const int32_t mid_y0 = y + static_cast<int32_t>(r);
        const int32_t mid_y1 = y + static_cast<int32_t>(h - r);
        const int32_t cy0 = mid_y0 < 0 ? 0 : mid_y0;
        const int32_t cy1 = mid_y1 > static_cast<int32_t>(FB_HEIGHT) ? static_cast<int32_t>(FB_HEIGHT) : mid_y1;
        const int32_t cx0 = x < 0 ? 0 : x;
        const int32_t cx1 = (x + static_cast<int32_t>(w)) > static_cast<int32_t>(FB_WIDTH)
            ? static_cast<int32_t>(FB_WIDTH) : (x + static_cast<int32_t>(w));
        if (cy0 < cy1 && cx0 < cx1) {
            const size_t span_w = static_cast<size_t>(cx1 - cx0);
            uint32_t* row_ptr = &buffer_[static_cast<uint32_t>(cy0) * FB_WIDTH + static_cast<uint32_t>(cx0)];
            for (int32_t py = cy0; py < cy1; ++py) {
                fill_u32_span_rvv_vec(row_ptr, span_w, v);
                row_ptr += FB_WIDTH;
            }
        }
        mark_dirty_rect(x, y, w, h);
        return;
    }
#endif
    for (uint32_t row = 0; row < h; ++row) {
        const uint32_t inset = rounded_corner_inset(row, h, r);
        const int32_t rx0 = x + static_cast<int32_t>(inset);
        const int32_t rx1 = x + static_cast<int32_t>(w - inset);
        fill_span_clipped(buffer_, y + static_cast<int32_t>(row), rx0, rx1, pixel, true);
    }
    mark_dirty_rect(x, y, w, h);
}

void Framebuffer::fill_rounded_rect_vgrad(int32_t x, int32_t y, uint32_t w, uint32_t h,
                                          uint32_t radius, Color top_c, Color bot_c) {
    if (w == 0 || h == 0) return;
    if (h == 1 || pack_pixel(top_c) == pack_pixel(bot_c)) {
        fill_rounded_rect(x, y, w, h, radius, top_c);
        return;
    }
    uint32_t r = radius;
    if (r > w / 2u) r = w / 2u;
    if (r > h / 2u) r = h / 2u;
    if (r <= 1u) {
        fill_rect_vgrad(x, y, w, h, top_c, bot_c);
        return;
    }
    const uint32_t denom = h - 1u;
    for (uint32_t row = 0; row < h; ++row) {
        const int32_t py = y + static_cast<int32_t>(row);
        if (py < 0 || py >= static_cast<int32_t>(FB_HEIGHT)) continue;
        const uint32_t inset = (row < r || row + r >= h) ? rounded_corner_inset(row, h, r) : 0u;
        const int32_t rx0 = x + static_cast<int32_t>(inset);
        const int32_t rx1 = x + static_cast<int32_t>(w - inset);
        const uint32_t px = lerp_color_row(top_c, bot_c, row, denom);
        fill_span_clipped(buffer_, py, rx0, rx1, px, force_scalar_);
    }
    mark_dirty_rect(x, y, w, h);
}

void Framebuffer::draw_rounded_rect(int32_t x, int32_t y, uint32_t w, uint32_t h,
                                    uint32_t radius, Color c, uint32_t line_width) {
    if (w == 0 || h == 0 || line_width == 0) return;
    uint32_t r = radius;
    if (r > w / 2u) r = w / 2u;
    if (r > h / 2u) r = h / 2u;
    if (r <= 1u) {
        draw_rect(x, y, w, h, c, line_width);
        return;
    }
    if (line_width * 2u >= w || line_width * 2u >= h) {
        fill_rounded_rect(x, y, w, h, r, c);
        return;
    }
    const uint32_t pixel = pack_pixel(c);
    const uint32_t inner_h = h - 2u * line_width;
    const uint32_t inner_r = r > line_width ? (r - line_width) : 0u;

#if MINIOS_FB_RVV
    if (!force_scalar_) {
        const vuint32m8_t v_px = __riscv_vmv_v_x_u32m8(pixel, __riscv_vsetvlmax_e32m8());
        for (uint32_t row = 0; row < h; ++row) {
            const int32_t py = y + static_cast<int32_t>(row);
            if (py < 0 || py >= static_cast<int32_t>(FB_HEIGHT)) continue;
            const uint32_t out_in = (row < r || row + r >= h) ? rounded_corner_inset(row, h, r) : 0u;
            if (row < line_width || row >= h - line_width) {
                fill_span_clipped_rvv(buffer_, py,
                                      x + static_cast<int32_t>(out_in),
                                      x + static_cast<int32_t>(w - out_in), v_px);
            } else {
                uint32_t in_in = line_width + rounded_corner_inset(row - line_width, inner_h, inner_r);
                if (in_in < out_in + line_width) in_in = out_in + line_width;
                if (in_in * 2u >= w) {
                    fill_span_clipped_rvv(buffer_, py,
                                          x + static_cast<int32_t>(out_in),
                                          x + static_cast<int32_t>(w - out_in), v_px);
                } else {
                    fill_span_clipped_rvv(buffer_, py,
                                          x + static_cast<int32_t>(out_in),
                                          x + static_cast<int32_t>(in_in), v_px);
                    fill_span_clipped_rvv(buffer_, py,
                                          x + static_cast<int32_t>(w - in_in),
                                          x + static_cast<int32_t>(w - out_in), v_px);
                }
            }
        }
        mark_dirty_rect(x, y, w, h);
        return;
    }
#endif

    for (uint32_t row = 0; row < h; ++row) {
        const int32_t py = y + static_cast<int32_t>(row);
        if (py < 0 || py >= static_cast<int32_t>(FB_HEIGHT)) continue;
        const uint32_t out_in = (row < r || row + r >= h) ? rounded_corner_inset(row, h, r) : 0u;
        if (row < line_width || row >= h - line_width) {
            fill_span_clipped(buffer_, py,
                              x + static_cast<int32_t>(out_in),
                              x + static_cast<int32_t>(w - out_in), pixel, true);
        } else {
            uint32_t in_in = line_width + rounded_corner_inset(row - line_width, inner_h, inner_r);
            if (in_in < out_in + line_width) in_in = out_in + line_width;
            if (in_in * 2u >= w) {
                fill_span_clipped(buffer_, py,
                                  x + static_cast<int32_t>(out_in),
                                  x + static_cast<int32_t>(w - out_in), pixel, true);
            } else {
                fill_span_clipped(buffer_, py,
                                  x + static_cast<int32_t>(out_in),
                                  x + static_cast<int32_t>(in_in), pixel, true);
                fill_span_clipped(buffer_, py,
                                  x + static_cast<int32_t>(w - in_in),
                                  x + static_cast<int32_t>(w - out_in), pixel, true);
            }
        }
    }
    mark_dirty_rect(x, y, w, h);
}

void Framebuffer::draw_line(int32_t x0, int32_t y0, int32_t x1, int32_t y1, Color c) {
    int32_t dx = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
    int32_t dy = (y1 >= y0) ? (y1 - y0) : (y0 - y1);
    int32_t sx = (x0 < x1) ? 1 : -1;
    int32_t sy = (y0 < y1) ? 1 : -1;
    int32_t err = dx - dy;

    while (true) {
        set_pixel(x0, y0, c);
        if (x0 == x1 && y0 == y1) break;
        int32_t e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx) { err += dx; y0 += sy; }
    }
}

void Framebuffer::draw_circle(int32_t cx, int32_t cy, int32_t radius, Color c, bool filled) {
    int32_t x = radius;
    int32_t y = 0;
    int32_t err = 0;
    const uint32_t pixel = pack_pixel(c);

    while (x >= y) {
        if (filled) {
            fill_span_clipped(buffer_, cy + y, cx - x, cx + x + 1, pixel, force_scalar_);
            fill_span_clipped(buffer_, cy + x, cx - y, cx + y + 1, pixel, force_scalar_);
            fill_span_clipped(buffer_, cy - y, cx - x, cx + x + 1, pixel, force_scalar_);
            fill_span_clipped(buffer_, cy - x, cx - y, cx + y + 1, pixel, force_scalar_);
        } else {
            set_pixel(cx + x, cy + y, c);
            set_pixel(cx + y, cy + x, c);
            set_pixel(cx - x, cy + y, c);
            set_pixel(cx - y, cy + x, c);
            set_pixel(cx + x, cy - y, c);
            set_pixel(cx + y, cy - x, c);
            set_pixel(cx - x, cy - y, c);
            set_pixel(cx - y, cy - x, c);
        }

        y++;
        err += 1 + 2 * y;
        if (2 * (err - x) + 1 > 0) {
            x--;
            err += 1 + 2 * (x + 1);
        }
    }
    if (filled && radius >= 0) {
        mark_dirty_rect(cx - radius, cy - radius,
                        static_cast<uint32_t>(radius * 2 + 1),
                        static_cast<uint32_t>(radius * 2 + 1));
    }
}

uint32_t Framebuffer::draw_text(int32_t x, int32_t y, const char* text, Color fg, Color bg) {
    return draw_text_scaled(x, y, text, fg, bg, 1);
}

uint32_t Framebuffer::draw_text_scaled(int32_t x, int32_t y, const char* text,
                                       Color fg, Color bg, uint32_t scale) {
    if (!text) return 0;
    if (scale == 0) scale = 1;
    const int32_t s = static_cast<int32_t>(scale);
    uint32_t glyphs = 0;
    for (const char* p = text; *p; ++p) {
        const uint8_t ch = static_cast<uint8_t>(*p);
        if (ch >= 32 && ch <= 126) ++glyphs;
    }
    const int32_t gw = 8 * s;
    const int32_t gh = 16 * s;
    const int32_t width = static_cast<int32_t>(glyphs) * gw;
    const int32_t x0 = x < 0 ? 0 : x;
    const int32_t y0 = y < 0 ? 0 : y;
    const int32_t x1 = x + width > static_cast<int32_t>(FB_WIDTH) ? static_cast<int32_t>(FB_WIDTH) : x + width;
    const int32_t y1 = y + gh > static_cast<int32_t>(FB_HEIGHT) ? static_cast<int32_t>(FB_HEIGHT) : y + gh;
    if (x0 >= x1 || y0 >= y1) return static_cast<uint32_t>(width);

    const uint32_t fg_px = pack_pixel(fg);
    const uint32_t bg_px = pack_pixel(bg);

#if MINIOS_FB_RVV
    if (!force_scalar_ && y >= y0 && y + gh <= y1 && (scale >= 1 && scale <= 3)) {
        int32_t gx = x;
        if (scale == 1) {
            const vuint32m2_t v_m1  = __riscv_vle32_v_u32m2(kGlyphMask1, 8);
            const vuint32m2_t v_fg1 = __riscv_vmv_v_x_u32m2(fg_px, 8);
            const vuint32m2_t v_bg1 = __riscv_vmv_v_x_u32m2(bg_px, 8);
            for (const char* p = text; *p; ++p) {
                const uint8_t ch = static_cast<uint8_t>(*p);
                if (ch < 32 || ch > 126) continue;
                if (gx + gw > x0 && gx < x1) {
                    const uint8_t* glyph = font_8x16[ch - 32];
                    if (gx >= x0 && gx + gw <= x1) {
                        draw_glyph_unclipped_s1_rvv(buffer_, glyph, gx, y, fg_px, true, v_m1, v_fg1, v_bg1);
                    } else {
                        draw_glyph_clipped_inline(buffer_, glyph, gx, y,
                                                  gx < x0 ? x0 : gx, y0, gx + gw > x1 ? x1 : gx + gw, y1,
                                                  1, fg_px, bg_px, true);
                    }
                }
                gx += gw;
            }
        } else if (scale == 2) {
            const vuint32m4_t v_m2  = __riscv_vle32_v_u32m4(kGlyphMask2, 16);
            const vuint32m4_t v_fg2 = __riscv_vmv_v_x_u32m4(fg_px, 16);
            const vuint32m4_t v_bg2 = __riscv_vmv_v_x_u32m4(bg_px, 16);
            for (const char* p = text; *p; ++p) {
                const uint8_t ch = static_cast<uint8_t>(*p);
                if (ch < 32 || ch > 126) continue;
                if (gx + gw > x0 && gx < x1) {
                    const uint8_t* glyph = font_8x16[ch - 32];
                    if (gx >= x0 && gx + gw <= x1) {
                        draw_glyph_unclipped_s2_rvv(buffer_, glyph, gx, y, fg_px, true, v_m2, v_fg2, v_bg2);
                    } else {
                        draw_glyph_clipped_inline(buffer_, glyph, gx, y,
                                                  gx < x0 ? x0 : gx, y0, gx + gw > x1 ? x1 : gx + gw, y1,
                                                  2, fg_px, bg_px, true);
                    }
                }
                gx += gw;
            }
        } else {
            const vuint32m8_t v_m3 = __riscv_vle32_v_u32m8(kGlyphMask3, 24);
            for (const char* p = text; *p; ++p) {
                const uint8_t ch = static_cast<uint8_t>(*p);
                if (ch < 32 || ch > 126) continue;
                if (gx + gw > x0 && gx < x1) {
                    const uint8_t* glyph = font_8x16[ch - 32];
                    if (gx >= x0 && gx + gw <= x1) {
                        draw_glyph_unclipped_s3_rvv(buffer_, glyph, gx, y, fg_px, bg_px, true, v_m3);
                    } else {
                        draw_glyph_clipped_inline(buffer_, glyph, gx, y,
                                                  gx < x0 ? x0 : gx, y0, gx + gw > x1 ? x1 : gx + gw, y1,
                                                  3, fg_px, bg_px, true);
                    }
                }
                gx += gw;
            }
        }
        mark_dirty_rect(x0, y0, static_cast<uint32_t>(x1 - x0), static_cast<uint32_t>(y1 - y0));
        return static_cast<uint32_t>(width);
    }
#endif

    int32_t gx = x;
    for (const char* p = text; *p; ++p) {
        const uint8_t ch = static_cast<uint8_t>(*p);
        if (ch < 32 || ch > 126) continue;
        if (gx + gw > x0 && gx < x1) {
            const uint8_t* glyph = font_8x16[ch - 32];
            const int32_t cx0 = gx < x0 ? x0 : gx;
            const int32_t cx1 = gx + gw > x1 ? x1 : gx + gw;
            draw_glyph_clipped_scalar(buffer_, glyph, gx, y, cx0, y0, cx1, y1,
                                      s, fg_px, bg_px, true);
        }
        gx += gw;
    }
    mark_dirty_rect(x0, y0, static_cast<uint32_t>(x1 - x0), static_cast<uint32_t>(y1 - y0));
    return static_cast<uint32_t>(width);
}

uint32_t Framebuffer::draw_text_clipped(int32_t x, int32_t y,
                                        int32_t clip_x, int32_t clip_y, uint32_t clip_w, uint32_t clip_h,
                                        const char* text, Color fg, Color bg,
                                        uint32_t scale, bool multiline) {
    if (!text || clip_w == 0 || clip_h == 0) return 0;
    if (scale == 0) scale = 1;
    const int32_t s = static_cast<int32_t>(scale);
    const int32_t gw = 8 * s;
    const int32_t gh = 16 * s;
    const int32_t line_step = gh + (scale == 1 ? 4 : 6);

    int32_t cx_lo = clip_x < 0 ? 0 : clip_x;
    int32_t cy_lo = clip_y < 0 ? 0 : clip_y;
    int32_t cx_hi = clip_x + static_cast<int32_t>(clip_w);
    int32_t cy_hi = clip_y + static_cast<int32_t>(clip_h);
    if (cx_hi > static_cast<int32_t>(FB_WIDTH)) cx_hi = static_cast<int32_t>(FB_WIDTH);
    if (cy_hi > static_cast<int32_t>(FB_HEIGHT)) cy_hi = static_cast<int32_t>(FB_HEIGHT);
    if (cx_lo >= cx_hi || cy_lo >= cy_hi) return 0;

    const uint32_t fg_px = pack_pixel(fg);
    const bool draw_bg = bg.a != 0;
    const uint32_t bg_px = pack_pixel(bg);

    int32_t gx = x;
    int32_t gy = y;
    int32_t max_w = 0;
    int32_t dirty_x0 = cx_hi, dirty_y0 = cy_hi, dirty_x1 = cx_lo, dirty_y1 = cy_lo;

    auto walk_text = [&](auto&& emit_glyph) {
        for (const char* p = text; *p; ++p) {
            const uint8_t ch = static_cast<uint8_t>(*p);
            if (ch == '\r') continue;
            if (ch == '\n') {
                if (multiline) {
                    gx = x;
                    gy += line_step;
                    if (gy >= cy_hi) break;
                }
                continue;
            }
            if (ch < 32 || ch > 126) continue;
            if (multiline && gx + gw > cx_hi && gx > x) {
                gx = x;
                gy += line_step;
                if (gy >= cy_hi) break;
            }
            if (gx + gw > cx_lo && gx < cx_hi && gy + gh > cy_lo && gy < cy_hi) {
                const uint8_t* glyph = font_8x16[ch - 32];
                const int32_t px0 = gx < cx_lo ? cx_lo : gx;
                const int32_t px1 = gx + gw > cx_hi ? cx_hi : gx + gw;
                const int32_t py0 = gy < cy_lo ? cy_lo : gy;
                const int32_t py1 = gy + gh > cy_hi ? cy_hi : gy + gh;
                emit_glyph(glyph, gx, gy, px0, py0, px1, py1);
                if (px0 < dirty_x0) dirty_x0 = px0;
                if (py0 < dirty_y0) dirty_y0 = py0;
                if (px1 > dirty_x1) dirty_x1 = px1;
                if (py1 > dirty_y1) dirty_y1 = py1;
            }
            gx += gw;
            if (gx - x > max_w) max_w = gx - x;
        }
    };

#if MINIOS_FB_RVV
    if (!force_scalar_ && scale == 1) {
        const vuint32m2_t v_m1  = __riscv_vle32_v_u32m2(kGlyphMask1, 8);
        const vuint32m2_t v_fg1 = __riscv_vmv_v_x_u32m2(fg_px, 8);
        const vuint32m2_t v_bg1 = __riscv_vmv_v_x_u32m2(bg_px, 8);
        walk_text([&](const uint8_t* glyph, int32_t lgx, int32_t lgy,
                      int32_t px0, int32_t py0, int32_t px1, int32_t py1) {
            if (px0 == lgx && px1 == lgx + gw && py0 == lgy && py1 == lgy + gh) {
                draw_glyph_unclipped_s1_rvv(buffer_, glyph, lgx, lgy, fg_px, draw_bg, v_m1, v_fg1, v_bg1);
            } else {
                draw_glyph_clipped_inline(buffer_, glyph, lgx, lgy, px0, py0, px1, py1, 1, fg_px, bg_px, draw_bg);
            }
        });
    } else if (!force_scalar_ && scale == 2) {
        const vuint32m4_t v_m2  = __riscv_vle32_v_u32m4(kGlyphMask2, 16);
        const vuint32m4_t v_fg2 = __riscv_vmv_v_x_u32m4(fg_px, 16);
        const vuint32m4_t v_bg2 = __riscv_vmv_v_x_u32m4(bg_px, 16);
        walk_text([&](const uint8_t* glyph, int32_t lgx, int32_t lgy,
                      int32_t px0, int32_t py0, int32_t px1, int32_t py1) {
            if (px0 == lgx && px1 == lgx + gw && py0 == lgy && py1 == lgy + gh) {
                draw_glyph_unclipped_s2_rvv(buffer_, glyph, lgx, lgy, fg_px, draw_bg, v_m2, v_fg2, v_bg2);
            } else {
                draw_glyph_clipped_inline(buffer_, glyph, lgx, lgy, px0, py0, px1, py1, 2, fg_px, bg_px, draw_bg);
            }
        });
    } else if (!force_scalar_ && scale == 3) {
        const vuint32m8_t v_m3 = __riscv_vle32_v_u32m8(kGlyphMask3, 24);
        walk_text([&](const uint8_t* glyph, int32_t lgx, int32_t lgy,
                      int32_t px0, int32_t py0, int32_t px1, int32_t py1) {
            if (px0 == lgx && px1 == lgx + gw && py0 == lgy && py1 == lgy + gh) {
                draw_glyph_unclipped_s3_rvv(buffer_, glyph, lgx, lgy, fg_px, bg_px, draw_bg, v_m3);
            } else {
                draw_glyph_clipped_inline(buffer_, glyph, lgx, lgy, px0, py0, px1, py1, 3, fg_px, bg_px, draw_bg);
            }
        });
    } else
#endif
    {
        walk_text([&](const uint8_t* glyph, int32_t lgx, int32_t lgy,
                      int32_t px0, int32_t py0, int32_t px1, int32_t py1) {
            draw_glyph_clipped_scalar(buffer_, glyph, lgx, lgy, px0, py0, px1, py1, s, fg_px, bg_px, draw_bg);
        });
    }

    if (dirty_x0 < dirty_x1 && dirty_y0 < dirty_y1) {
        mark_dirty_rect(dirty_x0, dirty_y0,
                        static_cast<uint32_t>(dirty_x1 - dirty_x0),
                        static_cast<uint32_t>(dirty_y1 - dirty_y0));
    }
    return static_cast<uint32_t>(max_w);
}

void Framebuffer::blit(int32_t dx, int32_t dy, const uint32_t* src,
                       uint32_t sw, uint32_t sh, uint32_t src_stride) {
    if (!src || sw == 0 || sh == 0) return;

    uint32_t src_x0 = 0;
    uint32_t src_y0 = 0;
    int32_t dst_x0 = dx;
    int32_t dst_y0 = dy;
    uint32_t copy_w = sw;
    uint32_t copy_h = sh;

    if (dst_x0 < 0) {
        const uint32_t skip = static_cast<uint32_t>(-dst_x0);
        if (skip >= copy_w) return;
        src_x0 += skip;
        copy_w -= skip;
        dst_x0 = 0;
    }
    if (dst_y0 < 0) {
        const uint32_t skip = static_cast<uint32_t>(-dst_y0);
        if (skip >= copy_h) return;
        src_y0 += skip;
        copy_h -= skip;
        dst_y0 = 0;
    }
    if (static_cast<uint32_t>(dst_x0) >= FB_WIDTH || static_cast<uint32_t>(dst_y0) >= FB_HEIGHT) {
        return;
    }
    const uint32_t max_w = FB_WIDTH - static_cast<uint32_t>(dst_x0);
    const uint32_t max_h = FB_HEIGHT - static_cast<uint32_t>(dst_y0);
    if (copy_w > max_w) copy_w = max_w;
    if (copy_h > max_h) copy_h = max_h;
    if (copy_w == 0 || copy_h == 0) return;

    uint32_t* dst_row = &buffer_[static_cast<uint32_t>(dst_y0) * FB_WIDTH + static_cast<uint32_t>(dst_x0)];
    const uint32_t* src_row = &src[static_cast<size_t>(src_y0) * src_stride + src_x0];
    for (uint32_t row = 0; row < copy_h; ++row) {
        copy_u32_span(dst_row, src_row, copy_w, force_scalar_);
        dst_row += FB_WIDTH;
        src_row += src_stride;
    }
    mark_dirty_rect(dst_x0, dst_y0, copy_w, copy_h);
}

void Framebuffer::screenshot(uint32_t* out_buffer) const {
    if (!out_buffer || !buffer_) return;
    copy_u32_span(out_buffer, buffer_, static_cast<size_t>(FB_WIDTH) * FB_HEIGHT, force_scalar_);
}

size_t Framebuffer::save_ppm(const char* filename) const {
    (void)filename;
    return 0;
}

Framebuffer& framebuffer() {
    if (!g_framebuffer_constructed) {
        new (g_framebuffer_obj_storage) Framebuffer();
        g_framebuffer_constructed = true;
    }
    return *static_cast<Framebuffer*>(static_cast<void*>(g_framebuffer_obj_storage));
}

bool run_fb_rvv_selftest(uint32_t* out_scalar_us, uint32_t* out_rvv_us,
                         uint32_t* out_mismatches) noexcept {
    // 1080 x 128 offscreen strips live in .bss (~1.6 MiB total) so the live
    // display framebuffer is untouched and kernel stack usage stays tiny.
    constexpr uint32_t kTestH = 128u;
    constexpr size_t kTestPixels = static_cast<size_t>(FB_WIDTH) * kTestH;
    alignas(64) static uint32_t s_buf_scalar[kTestPixels];
    alignas(64) static uint32_t s_buf_rvv[kTestPixels];
    alignas(64) static uint32_t s_copy_scalar[kTestPixels];
    alignas(64) static uint32_t s_copy_rvv[kTestPixels];
    alignas(64) static uint32_t s_blit_src[64u * 48u];

    // Deterministic gradient+checkerboard source texture for blit parity.
    for (uint32_t y = 0; y < 48u; ++y) {
        for (uint32_t x = 0; x < 64u; ++x) {
            const uint8_t r = static_cast<uint8_t>((x * 4u) & 0xFFu);
            const uint8_t g = static_cast<uint8_t>((y * 5u) & 0xFFu);
            const uint8_t b = static_cast<uint8_t>(((x ^ y) * 7u) & 0xFFu);
            s_blit_src[y * 64u + x] = pack_pixel(Color(r, g, b, 255));
        }
    }

    auto run_workload = [&](uint32_t* target_buf, uint32_t* copy_out, bool scalar_only) {
        Framebuffer fb(target_buf);
        fb.set_force_scalar(scalar_only);

        // Repeat 4 passes so timer resolution cleanly measures scalar vs RVV128.
        for (uint32_t pass = 0; pass < 4u; ++pass) {
            // 1. Full-width fill (exercises contiguous clear/fill_rect LMUL=8 path).
            fb.fill_rect(0, 0, FB_WIDTH, kTestH, Color(0x08, 0x0D, 0x18));

            // 2. Unaligned / odd-width solid rects (tests head/tail vl strip-mining).
            fb.fill_rect(7, 4, 1, 10, Color(0x38, 0xBD, 0xF8));
            fb.fill_rect(13, 4, 31, 12, Color(0x1E, 0x29, 0x3B));
            fb.fill_rect(51, 4, 33, 12, Color(0x22, 0xC5, 0x5E));

            // 3. Elevated panel + vertical gradient buttons + rounded borders.
            fb.fill_rounded_rect(20, 8, 1040, 112, 8, Color(0x11, 0x18, 0x27));
            fb.draw_rounded_rect(20, 8, 1040, 112, 8, Color(0x2D, 0x3B, 0x50), 2);
            fb.fill_rounded_rect_vgrad(40, 20, 260, 88, 8, Color(0x23, 0x8E, 0x4B), Color(0x09, 0x74, 0x31));
            fb.fill_rounded_rect_vgrad(320, 20, 237, 88, 6, Color(0xC2, 0x61, 0x17), Color(0xA8, 0x47, 0x00));
            fb.draw_rounded_rect(320, 20, 237, 88, 6, Color(0x38, 0xBD, 0xF8), 2);
            fb.fill_rect_vgrad(580, 20, 180, 88, Color(0x1D, 0x4E, 0xD8), Color(0x0F, 0x2A, 0x78));

            // 4. Blit with both normal and clipped edges.
            fb.blit(780, 22, s_blit_src, 64, 48, 64);
            fb.blit(1050, 22, s_blit_src, 64, 48, 64);
            fb.blit(-10, 74, s_blit_src, 64, 48, 64);

            // 5. Text at scales 1, 2, 3 (opaque + transparent + clipped).
            fb.draw_text_scaled(56, 36, "START 0123456789", Color(0xF8, 0xFA, 0xFC), Color(0x15, 0x80, 0x3D), 1);
            fb.draw_text_clipped(336, 44, 326, 24, 220, 76, "XYZBC 185.000", Color(0xFE, 0xF3, 0xC7), Color(0, 0, 0, 0), 2, false);
            fb.draw_text_clipped(590, 32, 584, 24, 172, 80, "0178VWM", Color(0xF8, 0xFA, 0xFC), Color(0, 0, 0, 0), 3, false);

            // 6. Alpha-blended modal backdrop (full-width + partial odd width).
            fb.fill_rect_alpha(0, 0, FB_WIDTH, kTestH, Color(0x0F, 0x17, 0x2A, 0xC0));
            fb.fill_rect_alpha(33, 19, 317, 73, Color(0x38, 0xBD, 0xF8, 0x55));

            // 7. Full strip copy (same kernel used by screenshot()).
            copy_u32_span(copy_out, target_buf, kTestPixels, scalar_only);
        }
    };

    const uint64_t t0 = read_timer_us();
    run_workload(s_buf_scalar, s_copy_scalar, true);
    const uint64_t t1 = read_timer_us();
    run_workload(s_buf_rvv, s_copy_rvv, false);
    const uint64_t t2 = read_timer_us();

    uint32_t mismatches = 0;
    for (size_t i = 0; i < kTestPixels; ++i) {
        if (s_buf_scalar[i] != s_buf_rvv[i]) ++mismatches;
        if (s_copy_scalar[i] != s_copy_rvv[i]) ++mismatches;
    }

    if (out_scalar_us)  *out_scalar_us  = static_cast<uint32_t>(t1 - t0);
    if (out_rvv_us)     *out_rvv_us     = static_cast<uint32_t>(t2 - t1);
    if (out_mismatches) *out_mismatches = mismatches;
    return mismatches == 0;
}

} // namespace ui
} // namespace kernel
