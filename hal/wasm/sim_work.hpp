// SPDX-License-Identifier: MIT OR Apache-2.0
// The workpiece as the probe of the browser machine feels it: a block, a disc or a
// ring on the table, and what the page has cut out of it. The page keeps the shape
// (machines/sim_stock.js) and hands it over when the probe wakes up.
//
// Heights alone would place a wall to a quarter of a millimetre. So every node near
// the edge of a cut also has its distance from that edge, plus where metal is left;
// between a node with minus and one with plus the wall is found to about a micrometre.
#pragma once

#include "util_math.hpp"

#include <cstddef>
#include <cstdint>

namespace hal::wasm {

class Work {
public:
    static constexpr size_t NODES = 103'041;                 // 321 x 321
    enum Kind : int32_t { None = 0, Box, Disc };

    Kind   kind = None;
    double a = 0.0, b = 0.0;                                 // half sides, or the radius
    double top = 0.0, bore = 0.0;
    double x = 0.0, y = 0.0, turn = 0.0;                     // how it stands on the table; radians
    // A ball on a stem beside the work, to calibrate the axes with: its centre, both radii,
    // and the square block that carries it: half its width and how high it is.
    struct { double r = 0.0, x = 0.0, y = 0.0, z = 0.0, stem = 0.0, half = 0.0, high = 0.0, turn = 0.0; } ball;
    // Box: nu x nv nodes over the whole block. Disc: the middle, then nu circles of nv.
    int32_t nu = 0, nv = 0;
    float  height[NODES]{};
    float  edge[NODES]{};

    // A ball of radius r with its centre at tx, ty, tz over the middle of the table.
    bool touches(double tx, double ty, double tz, double r) const noexcept {
        if (tz <= r && tx * tx + ty * ty < 170.0 * 170.0) return true;               // the table
        if (ball.r > 0.0) {
            const double dx = tx - ball.x, dy = ty - ball.y, dz = tz - ball.z, flat = dx * dx + dy * dy;
            if (flat + dz * dz <= (ball.r + r) * (ball.r + r) || (dz < 0.0 && flat <= (ball.stem + r) * (ball.stem + r))) return true;
            if (tz - r < ball.high) {
                double sn = 0.0, cs = 1.0;
                kernel::util::math::sincos_d(ball.turn, sn, cs);
                const double ox = beside(dx * cs + dy * sn, ball.half), oy = beside(dy * cs - dx * sn, ball.half);
                if (near(root(ox * ox + oy * oy), tz - ball.high, r)) return true;
            }
        }
        if (kind == None || tz - r > top) return false;
        double sn = 0.0, cs = 1.0;
        kernel::util::math::sincos_d(turn, sn, cs);
        const double dx = tx - x, dy = ty - y, px = dx * cs + dy * sn, py = dy * cs - dx * sn;
        const double d = root(px * px + py * py);
        double qx = px, qy = py;                                                    // the nearest place of the outline
        if (kind == Box) { qx = px < -a ? -a : px > a ? a : px; qy = py < -b ? -b : py > b ? b : py; }
        else if (d > a) { qx = px * a / d; qy = py * a / d; }
        if (bore > 0.0 && d < bore) return near(bore - d, tz - top, r);
        const double h = floor_at(qx, qy), out = root((px - qx) * (px - qx) + (py - qy) * (py - qy));
        if (h > 0.0 && near(out, tz - h, r)) return true;
        return nu > 0 && walls(px, py, tz, r);
    }

private:
    struct Node { double x, y, e1x, e1y, s1, s2; size_t at; bool there; };           // e2 is e1 turned left

    static double beside(double v, double half) noexcept { v = v < 0.0 ? -v : v; return v > half ? v - half : 0.0; }
    static double root(double v) noexcept { return kernel::util::math::sqrt_d(v); }
    static bool near(double flat, double above, double r) noexcept {
        if (above < 0.0) above = 0.0;
        return flat * flat + above * above <= r * r;
    }
    Node node(int32_t i, int32_t j) const noexcept {
        if (kind == Box) {
            const double s1 = 2.0 * a / (nu - 1), s2 = 2.0 * b / (nv - 1);
            const bool there = i >= 0 && j >= 0 && i < nu && j < nv;
            return {i * s1 - a, j * s2 - b, 1.0, 0.0, s1, s2, there ? static_cast<size_t>(j) * static_cast<size_t>(nu) + static_cast<size_t>(i) : 0, there};
        }
        // i: the circle, j: along it.
        const double s = a / nu, r = i * s, full = 2.0 * kernel::util::math::kPiD;
        double sn = 0.0, cs = 1.0;
        kernel::util::math::sincos_d(j * full / nv, sn, cs);
        const int32_t k = ((j % nv) + nv) % nv;
        const bool there = i >= 0 && i <= nu;
        return {r * cs, r * sn, cs, sn, s, r * full / nv, there && i > 0 ? static_cast<size_t>(1 + (i - 1) * nv + k) : 0, there};
    }
    // The lowest of the nodes round a place: over a flat face, the face.
    double floor_at(double qx, double qy) const noexcept {
        if (nu <= 0) return top;
        double u = 0.0, v = 0.0;
        if (kind == Box) { u = (qx + a) * (nu - 1) / (2.0 * a); v = (qy + b) * (nv - 1) / (2.0 * b); }
        else {
            u = root(qx * qx + qy * qy) * nu / a;
            v = kernel::util::math::atan2_d(qy, qx) * nv / (2.0 * kernel::util::math::kPiD);
        }
        const int32_t i = whole(u), j = whole(v);
        double least = 1e9;
        for (int32_t k = 0; k < 4; ++k) {
            const Node n = node(i + (k & 1), j + (k >> 1));
            if (n.there && height[n.at] < least) least = height[n.at];
        }
        return least > 1e8 ? 0.0 : least;
    }
    static int32_t whole(double v) noexcept { const int32_t i = static_cast<int32_t>(v); return v < i ? i - 1 : i; }

    double slope(int32_t i, int32_t j, int32_t di, int32_t dj, double s) const noexcept {
        const Node m = node(i - di, j - dj), p = node(i + di, j + dj), o = node(i, j);
        const double at = edge[o.at], lo = m.there ? edge[m.at] : 1e3, hi = p.there ? edge[p.at] : 1e3;
        const bool l = lo > -kBand && lo < kBand, h = hi > -kBand && hi < kBand;
        return l && h ? (hi - lo) / (2.0 * s) : h ? (hi - at) / s : l ? (at - lo) / s : 0.0;
    }
    bool walls(double px, double py, double tz, double r) const noexcept {
        int32_t i0, i1, j0, j1;
        if (kind == Box) {
            const double s1 = 2.0 * a / (nu - 1), s2 = 2.0 * b / (nv - 1);
            i0 = whole((px - r + a) / s1); i1 = whole((px + r + a) / s1) + 1; j0 = whole((py - r + b) / s2); j1 = whole((py + r + b) / s2) + 1;
        } else {
            const double d = root(px * px + py * py), s = a / nu;
            i0 = whole((d - r) / s); i1 = whole((d + r) / s) + 1;
            if (i0 < 1) i0 = 1;
            const double mid = kernel::util::math::atan2_d(py, px), half = d > r * 1.05 ? 1.6 * r / d : kernel::util::math::kPiD;
            const double per = nv / (2.0 * kernel::util::math::kPiD);
            j0 = whole((mid - half) * per); j1 = whole((mid + half) * per) + 1;
        }
        for (int32_t i = i0; i <= i1; ++i) for (int32_t j = j0; j <= j1; ++j) {
            const Node n = node(i, j);
            if (!n.there) continue;
            for (int32_t way = 0; way < 2; ++way) {
                const int32_t di = way == 0 ? 1 : 0, dj = 1 - di;
                const Node o = node(i + di, j + dj);
                if (!o.there) continue;
                const double hn = height[n.at], ho = height[o.at];
                if (hn - ho < 0.02 && ho - hn < 0.02) continue;
                const double hi = hn > ho ? hn : ho;
                if (tz - hi >= r) continue;
                const double en = edge[n.at], eo = edge[o.at];
                // The lower one was cut, so it is inside. A node right on the wall may be
                // on either side of it by a hair.
                const double in = hn < ho ? en : eo, up = hn < ho ? eo : en;
                const bool known = in < kHair && up > -kHair && up > in && in > -kBand && up < kBand;
                double f = known ? en / (en - eo) : 0.5;
                f = f < 0.0 ? 0.0 : f > 1.0 ? 1.0 : f;
                const double qx = n.x + (o.x - n.x) * f - px, qy = n.y + (o.y - n.y) * f - py;
                double flat = root(qx * qx + qy * qy);
                if (known) {
                    // Square to the wall, not to the nearest of its nodes.
                    const int32_t ii = f < 0.5 ? i : i + di, jj = f < 0.5 ? j : j + dj;
                    const Node m = f < 0.5 ? n : o;
                    const double g1 = slope(ii, jj, 1, 0, m.s1), g2 = slope(ii, jj, 0, 1, m.s2);
                    const double gx = g1 * m.e1x - g2 * m.e1y, gy = g1 * m.e1y + g2 * m.e1x, g = root(gx * gx + gy * gy);
                    if (g > 0.5) {
                        const double along = (qx * gx + qy * gy) / g, beside = flat * flat - along * along;
                        if (beside < 0.09) flat = along < 0.0 ? -along : along;
                    }
                }
                if (near(flat, tz - hi, r)) return true;
            }
        }
        return false;
    }
    static constexpr double kBand = 1.2;
    static constexpr double kHair = 0.005;
};

} // namespace hal::wasm
