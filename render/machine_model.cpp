// SPDX-License-Identifier: MIT OR Apache-2.0

#include "render/machine_model.hpp"

#include "render/obj_importer.hpp"
#include "render/obj_registry.hpp"
#include "render/stl_importer.hpp"

#include "miniOS.hpp"
#include "util.hpp"
#include "util_math.hpp"

#include <cstring>
#include <new>

namespace render::machine {

namespace {

constexpr size_t MAX_CUBE_VERTICES = 24;
constexpr size_t MAX_CUBE_INDICES = 36;

using kernel::util::math::cos_approx;
using kernel::util::math::sin_approx;

void* alloc_aligned(size_t size) {
    void* ptr = ::operator new(size);
    return ptr;
}

} // namespace

void create_cube(MeshPart& part, float width, float height, float depth, gles1::Color4u8 color) {
    const float w = width * 0.5f;
    const float h = height * 0.5f;
    const float d = depth * 0.5f;

    part.vertex_count = 24;
    part.index_count = 36;
    part.color = color;

    part.vertices = static_cast<gles1::Vertex*>(alloc_aligned(part.vertex_count * sizeof(gles1::Vertex)));
    part.indices = static_cast<uint16_t*>(alloc_aligned(part.index_count * sizeof(uint16_t)));

    gles1::Vertex* v = part.vertices;
    uint16_t* idx = part.indices;

    gles1::Vec3f positions[8] = {
        {-w, -h, -d}, {w, -h, -d}, {w, h, -d}, {-w, h, -d},
        {-w, -h,  d}, {w, -h,  d}, {w, h,  d}, {-w, h,  d}
    };

    gles1::Vec3f normals[6] = {
        {0, 0, -1},  // face 0: z = -d (bottom)
        {0, 0,  1},  // face 1: z = +d (top)
        {0, -1, 0},  // face 2: y = -h (front)
        {0,  1, 0},  // face 3: y = +h (back)
        {-1, 0, 0},  // face 4: x = -w (left)
        { 1, 0, 0}   // face 5: x = +w (right)
    };

    // Outward CCW winding matching each face's outward unit normal.
    uint16_t faces[6][4] = {
        {0, 3, 2, 1},  // z = -d -> (0, 0, -1)
        {4, 5, 6, 7},  // z = +d -> (0, 0, +1)
        {0, 1, 5, 4},  // y = -h -> (0, -1, 0)
        {3, 7, 6, 2},  // y = +h -> (0, +1, 0)
        {0, 4, 7, 3},  // x = -w -> (-1, 0, 0)
        {1, 2, 6, 5}   // x = +w -> (+1, 0, 0)
    };

    for (int face = 0; face < 6; ++face) {
        uint16_t base = face * 4;
        v[base + 0] = {positions[faces[face][0]], normals[face], {0, 0}, color};
        v[base + 1] = {positions[faces[face][1]], normals[face], {1, 0}, color};
        v[base + 2] = {positions[faces[face][2]], normals[face], {1, 1}, color};
        v[base + 3] = {positions[faces[face][3]], normals[face], {0, 1}, color};

        uint16_t i = face * 6;
        idx[i + 0] = base + 0; idx[i + 1] = base + 1; idx[i + 2] = base + 2;
        idx[i + 3] = base + 0; idx[i + 4] = base + 2; idx[i + 5] = base + 3;
    }

    // 12 clean cube perimeter edges (using face 0 = z-min, face 1 = z-max vertices).
    // Face 0: {0,3,2,1} -> v[0]=pos[0], v[1]=pos[3], v[2]=pos[2], v[3]=pos[1]
    // Face 1: {4,5,6,7} -> v[4]=pos[4], v[5]=pos[5], v[6]=pos[6], v[7]=pos[7]
    part.edge_index_count = 24;
    part.edges = static_cast<uint16_t*>(alloc_aligned(part.edge_index_count * sizeof(uint16_t)));
    static constexpr uint16_t kCubeEdges[24] = {
        0, 1,  1, 2,  2, 3,  3, 0,   // bottom ring
        4, 5,  5, 6,  6, 7,  7, 4,   // top ring
        0, 4,  3, 5,  2, 6,  1, 7,   // 4 verticals
    };
    std::memcpy(part.edges, kCubeEdges, sizeof(kCubeEdges));
    gles1::register_mesh_edges(part.indices, part.edges, part.edge_index_count);
}

void create_cylinder(MeshPart& part, float radius, float height, int segments, gles1::Color4u8 color) {
    if (segments < 3) segments = 3;
    if (segments > 32) segments = 32;

    // 4 rings (bottom/top smooth side rings + bottom/top crisp cap rings) + 2 cap centers.
    part.vertex_count = static_cast<size_t>(segments * 4 + 2);
    // 4 triangles per segment (top cap + bottom cap + 2 sides) × 3 indices.
    part.index_count = static_cast<size_t>(segments * 12);
    part.color = color;

    part.vertices = static_cast<gles1::Vertex*>(alloc_aligned(part.vertex_count * sizeof(gles1::Vertex)));
    part.indices = static_cast<uint16_t*>(alloc_aligned(part.index_count * sizeof(uint16_t)));

    const float half_h = height * 0.5f;

    for (int i = 0; i < segments; ++i) {
        float angle = (static_cast<float>(i) / static_cast<float>(segments)) * 6.28318530718f;
        float nx = cos_approx(angle);
        float ny = sin_approx(angle);
        float c = radius * nx;
        float s = radius * ny;

        gles1::Vec3f normal = {nx, ny, 0.0f};

        // Axis along Z (the world is Z-up; a spindle hangs along Z).
        part.vertices[i]                = {{c, s, -half_h}, normal,       {0, 0}, color};
        part.vertices[i + segments]     = {{c, s,  half_h}, normal,       {0, 1}, color};
        part.vertices[i + segments * 2] = {{c, s, -half_h}, {0, 0, -1},   {0, 0}, color};
        part.vertices[i + segments * 3] = {{c, s,  half_h}, {0, 0,  1},   {0, 1}, color};
    }

    const uint16_t bot_center = static_cast<uint16_t>(segments * 4);
    const uint16_t top_center = static_cast<uint16_t>(segments * 4 + 1);
    part.vertices[bot_center] = {{0, 0, -half_h}, {0, 0, -1}, {0.5f, 0.5f}, color};
    part.vertices[top_center] = {{0, 0,  half_h}, {0, 0,  1}, {0.5f, 0.5f}, color};

    uint16_t idx = 0;
    for (int i = 0; i < segments; ++i) {
        int next = (i + 1) % segments;
        // Bottom cap: outward -Z (CCW viewed from -Z).
        part.indices[idx++] = static_cast<uint16_t>(segments * 2 + next);
        part.indices[idx++] = static_cast<uint16_t>(segments * 2 + i);
        part.indices[idx++] = bot_center;

        // Top cap: outward +Z (CCW viewed from +Z).
        part.indices[idx++] = static_cast<uint16_t>(segments * 3 + i);
        part.indices[idx++] = static_cast<uint16_t>(segments * 3 + next);
        part.indices[idx++] = top_center;

        // Side quad: outward radial (CCW viewed from outside).
        part.indices[idx++] = static_cast<uint16_t>(i);
        part.indices[idx++] = static_cast<uint16_t>(next);
        part.indices[idx++] = static_cast<uint16_t>(segments + next);

        part.indices[idx++] = static_cast<uint16_t>(i);
        part.indices[idx++] = static_cast<uint16_t>(segments + next);
        part.indices[idx++] = static_cast<uint16_t>(segments + i);
    }

    // Clean cylinder wireframe: bottom ring, top ring, and vertical ribs
    // (skipping radial cap spokes and side-quad diagonals).
    part.edge_index_count = static_cast<size_t>(segments * 6);
    part.edges = static_cast<uint16_t*>(alloc_aligned(part.edge_index_count * sizeof(uint16_t)));
    uint16_t eidx = 0;
    for (int i = 0; i < segments; ++i) {
        const int next = (i + 1) % segments;
        part.edges[eidx++] = static_cast<uint16_t>(i);
        part.edges[eidx++] = static_cast<uint16_t>(next);
        part.edges[eidx++] = static_cast<uint16_t>(segments + i);
        part.edges[eidx++] = static_cast<uint16_t>(segments + next);
        part.edges[eidx++] = static_cast<uint16_t>(i);
        part.edges[eidx++] = static_cast<uint16_t>(segments + i);
    }
    gles1::register_mesh_edges(part.indices, part.edges, part.edge_index_count);
}

namespace {

// Name-keyed primitive defaults so a chain whose `obj_file` references
// don't resolve still renders something recognisable (X/Y/Z servo blocks,
// spindle cylinder, A/B/C rotary pivots / tables). Millimetres, Z up, like
// the chains: cubes are x/y/z extents, cylinders radius/height along Z, and
// the offset lifts the block along Z off its joint origin.
struct AxisPrimitiveSpec {
    const char* axis_name;       // Match against AxisConfig::name.
    bool is_cylinder;
    float a, b, c;               // Cube: x/y/z size. Cylinder: radius/height/(unused).
    int segments;                // Cylinder only.
    gles1::Color4u8 color;
    float offset_x, offset_y, offset_z;
};

// Clean white vertices so per-part GLES1 Material controls the exact industrial
// diffuse/specular shading without muddying or double-tinting.
constexpr AxisPrimitiveSpec kAxisPrimitives[] = {
    {"base",    false, 200.0f, 150.0f, 30.0f,  0,  {255, 255, 255, 255},  0.0f, 0.0f,  0.0f},
    {"X",       false, 120.0f, 30.0f,  15.0f,  0,  {255, 255, 255, 255},  0.0f, 0.0f, 30.0f},
    {"Y",       false, 30.0f,  100.0f, 15.0f,  0,  {255, 255, 255, 255},  0.0f, 0.0f, 30.0f},
    {"Z",       false, 25.0f,  25.0f,  60.0f,  0,  {255, 255, 255, 255},  0.0f, 0.0f, 50.0f},
    {"spindle", true,  12.0f,  30.0f,  0.0f,  16,  {255, 255, 255, 255},  0.0f, 0.0f, 80.0f},
    {"C",       false, 80.0f,  60.0f,  5.0f,   0,  {255, 255, 255, 255},  0.0f, 0.0f, 40.0f},
    {"A",       false, 28.0f,  28.0f,  28.0f,  0,  {255, 255, 255, 255},  0.0f, 0.0f, 52.0f},
    {"B",       false, 28.0f,  28.0f,  28.0f,  0,  {255, 255, 255, 255},  0.0f, 0.0f, 52.0f},
};

// Generic fallback for any axis whose name isn't in the spec table.
constexpr gles1::Color4u8 kGenericFallbackColor = {255, 255, 255, 255};

bool axis_name_eq(const char* a, const char* b) {
    if (!a || !b) return false;
    while (*a && *b) {
        if (*a != *b) return false;
        ++a; ++b;
    }
    return *a == *b;
}

bool generate_primitive_for_axis(MeshPart& part, const kinematic::AxisConfig& axis) {
    // "none" mesh hint (used by base / dress slots) intentionally renders
    // nothing — caller leaves the slot empty.
    if (axis_name_eq(axis.mesh, "none")) return false;
    for (const auto& spec : kAxisPrimitives) {
        if (!axis_name_eq(axis.name, spec.axis_name)) continue;
        if (spec.is_cylinder) {
            create_cylinder(part, spec.a, spec.b, spec.segments, spec.color);
        } else {
            create_cube(part, spec.a, spec.b, spec.c, spec.color);
        }
        part.offset_x = spec.offset_x;
        part.offset_y = spec.offset_y;
        part.offset_z = spec.offset_z;
        return true;
    }
    // Generic small cube for unknown axis names. Keeps the chain renderable
    // while making it obvious that the spec table needs an entry.
    create_cube(part, 30.0f, 30.0f, 15.0f, kGenericFallbackColor);
    return true;
}

} // namespace

namespace {

// Clean bright white vertex color for imported meshes so per-part GLES1
// Material::diffuse / ambient controls the exact industrial color without
// muddying or double-tinting.
constexpr gles1::Color4u8 kImportedMeshColor = {255, 255, 255, 255};

// Extension sniff on the source filename so the same buffer pool can feed
// the OBJ or ASCII-STL parser depending on what the axis references. An
// empty / unrecognised name falls through to OBJ parsing to preserve the
// pre-STL behaviour.
enum class MeshFormat { Obj, StlAscii };

MeshFormat format_for_name(const char* name) {
    if (!name) return MeshFormat::Obj;
    const size_t n = std::strlen(name);
    auto ends_with_ci = [&](const char* suffix) {
        const size_t s = std::strlen(suffix);
        if (n < s) return false;
        for (size_t i = 0; i < s; ++i) {
            char a = name[n - s + i];
            char b = suffix[i];
            if (a >= 'A' && a <= 'Z') a = static_cast<char>(a + 32);
            if (b >= 'A' && b <= 'Z') b = static_cast<char>(b + 32);
            if (a != b) return false;
        }
        return true;
    };
    if (ends_with_ci(".stl")) return MeshFormat::StlAscii;
    return MeshFormat::Obj;
}

// Import limits for machine meshes. Much larger than the OBJ importer's
// defaults: complex multi-part CAD STLs can carry several thousand facets,
// welding down to ~12,800 vertices and ~20,400 indices. With the old
// 4,096 / 8,192 limits large parts failed with CapacityExceeded and silently
// fell back to placeholder boxes. Vertex indices are uint16 (< 65,535).
constexpr size_t kMeshMaxVertices = 16384;
constexpr size_t kMeshMaxIndices  = 32768;
constexpr size_t kWeldTableSize   = 32768;  // power of two > kMeshMaxVertices
constexpr size_t kEdgeTableSize   = 32768;  // power of two > max unique edges (~1.5 * tris)
constexpr size_t kMeshMaxEdgeIdx  = 32768;  // max edge endpoint indices (16384 edges)

struct EdgeSlot {
    uint16_t v0;
    uint16_t v1;
    int8_t nx;
    int8_t ny;
    int8_t nz;
    uint8_t state;  // 0=empty, 1=boundary, 2=crease, 3=coplanar-interior
};

// Import scratch: the importer writes into these kernel-lifetime buffers,
// then the result is copied into an exactly-sized block. Previously every
// mesh permanently took a max-size block (~164 KiB) from the bump heap,
// whatever its real size. Lazy-initialised once; never freed (the kernel
// heap is a bump allocator).
struct ScratchArena {
    gles1::Vec3f* positions = nullptr;
    gles1::Vec3f* normals = nullptr;
    gles1::Vec2f* uvs = nullptr;
    gles1::Vertex* vertices = nullptr;
    uint16_t* indices = nullptr;
    uint16_t* weld = nullptr;
    EdgeSlot* edge_table = nullptr;
    uint16_t* edges = nullptr;
};

ScratchArena& global_scratch() {
    static ScratchArena s{};
    if (!s.positions) {
        const obj::ImportLimits limits{};
        s.positions = static_cast<gles1::Vec3f*>(
            ::operator new(limits.max_positions * sizeof(gles1::Vec3f)));
        s.normals = static_cast<gles1::Vec3f*>(
            ::operator new(limits.max_normals * sizeof(gles1::Vec3f)));
        s.uvs = static_cast<gles1::Vec2f*>(
            ::operator new(limits.max_uvs * sizeof(gles1::Vec2f)));
        s.vertices = static_cast<gles1::Vertex*>(
            ::operator new(kMeshMaxVertices * sizeof(gles1::Vertex)));
        s.indices = static_cast<uint16_t*>(::operator new(kMeshMaxIndices * sizeof(uint16_t)));
        s.weld = static_cast<uint16_t*>(::operator new(kWeldTableSize * sizeof(uint16_t)));
        s.edge_table = static_cast<EdgeSlot*>(::operator new(kEdgeTableSize * sizeof(EdgeSlot)));
        s.edges = static_cast<uint16_t*>(::operator new(kMeshMaxEdgeIdx * sizeof(uint16_t)));
    }
    return s;
}

inline uint32_t canon_f32_bits(float f) noexcept {
    if (f == 0.0f) return 0u;  // unify -0.0f and +0.0f
    uint32_t u = 0;
    std::memcpy(&u, &f, sizeof(u));
    return u;
}

inline void pos_key(const gles1::Vec3f& p, uint32_t out[3]) noexcept {
    out[0] = canon_f32_bits(p.x);
    out[1] = canon_f32_bits(p.y);
    out[2] = canon_f32_bits(p.z);
}

inline bool key_less(const uint32_t a[3], const uint32_t b[3]) noexcept {
    if (a[0] != b[0]) return a[0] < b[0];
    if (a[1] != b[1]) return a[1] < b[1];
    return a[2] < b[2];
}

inline bool key_eq(const uint32_t a[3], const uint32_t b[3]) noexcept {
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}

// Build deduplicated CAD feature edges into `scratch.edges`. Suppresses
// coplanar interior diagonals (adjacent face normals within ~5.6 deg) while
// keeping boundary edges and sharp/curved creases once each.
size_t build_feature_edges(const gles1::Vertex* verts, size_t vert_count,
                           const uint16_t* indices, size_t index_count,
                           ScratchArena& scratch) noexcept {
    if (!verts || !indices || index_count < 3 || !scratch.edge_table || !scratch.edges) return 0;
    std::memset(scratch.edge_table, 0, kEdgeTableSize * sizeof(EdgeSlot));

    constexpr size_t kMask = kEdgeTableSize - 1;
    const size_t tri_count = index_count / 3;
    size_t used_slots = 0;

    for (size_t t = 0; t < tri_count; ++t) {
        const uint16_t tri[3] = {indices[t * 3 + 0], indices[t * 3 + 1], indices[t * 3 + 2]};
        if (tri[0] >= vert_count || tri[1] >= vert_count || tri[2] >= vert_count) continue;
        const gles1::Vec3f& p0 = verts[tri[0]].position;
        const gles1::Vec3f& p1 = verts[tri[1]].position;
        const gles1::Vec3f& p2 = verts[tri[2]].position;
        const float ux = p1.x - p0.x, uy = p1.y - p0.y, uz = p1.z - p0.z;
        const float vx = p2.x - p0.x, vy = p2.y - p0.y, vz = p2.z - p0.z;
        float fnx = uy * vz - uz * vy;
        float fny = uz * vx - ux * vz;
        float fnz = ux * vy - uy * vx;
        const float len2 = fnx * fnx + fny * fny + fnz * fnz;
        if (!(len2 > 1e-12f)) continue;
        const float inv = kernel::util::math::rsqrt_approx(len2);
        fnx *= inv; fny *= inv; fnz *= inv;
        const int8_t qnx = static_cast<int8_t>(kernel::util::math::clampf(fnx * 127.0f, -127.0f, 127.0f));
        const int8_t qny = static_cast<int8_t>(kernel::util::math::clampf(fny * 127.0f, -127.0f, 127.0f));
        const int8_t qnz = static_cast<int8_t>(kernel::util::math::clampf(fnz * 127.0f, -127.0f, 127.0f));

        for (int e = 0; e < 3; ++e) {
            uint16_t a = tri[e];
            uint16_t b = tri[(e + 1) % 3];
            uint32_t ka[3], kb[3];
            pos_key(verts[a].position, ka);
            pos_key(verts[b].position, kb);
            if (key_eq(ka, kb)) continue;
            if (key_less(kb, ka)) {
                const uint16_t tmp = a; a = b; b = tmp;
                for (int c = 0; c < 3; ++c) { const uint32_t tk = ka[c]; ka[c] = kb[c]; kb[c] = tk; }
            }
            uint32_t h = 2166136261u;
            for (int c = 0; c < 3; ++c) { h ^= ka[c]; h *= 16777619u; h ^= h >> 16; }
            for (int c = 0; c < 3; ++c) { h ^= kb[c]; h *= 16777619u; h ^= h >> 16; }
            h ^= h >> 16;
            h *= 0x85ebca6bu;
            h ^= h >> 13;
            h *= 0xc2b2ae35u;
            h ^= h >> 16;

            bool placed = false;
            for (size_t probe = 0; probe < 128; ++probe) {
                EdgeSlot& slot = scratch.edge_table[(h + probe) & kMask];
                if (slot.state == 0) {
                    if (used_slots + 1 >= (kEdgeTableSize * 7) / 8) return 0;  // table saturated -> fallback
                    slot.v0 = a;
                    slot.v1 = b;
                    slot.nx = qnx;
                    slot.ny = qny;
                    slot.nz = qnz;
                    slot.state = 1;
                    ++used_slots;
                    placed = true;
                    break;
                }
                uint32_t sa[3], sb[3];
                pos_key(verts[slot.v0].position, sa);
                pos_key(verts[slot.v1].position, sb);
                if (key_eq(sa, ka) && key_eq(sb, kb)) {
                    const int32_t dot =
                        static_cast<int32_t>(slot.nx) * static_cast<int32_t>(qnx) +
                        static_cast<int32_t>(slot.ny) * static_cast<int32_t>(qny) +
                        static_cast<int32_t>(slot.nz) * static_cast<int32_t>(qnz);
                    // 127*127 = 16129. cos(25 deg) ~= 0.9063 -> 14618.
                    // Suppresses coplanar diagonals and smooth cylinder facets
                    // while keeping crisp CAD corners, bevels, and end-caps.
                    if (dot >= 14618) {
                        if (slot.state == 1) slot.state = 3;  // smooth/coplanar interior
                    } else {
                        slot.state = 2;  // crisp CAD crease / feature edge
                    }
                    placed = true;
                    break;
                }
            }
            if (!placed) return 0;  // probe cap hit -> fallback cleanly
        }
    }

    size_t out_count = 0;
    for (size_t i = 0; i < kEdgeTableSize; ++i) {
        const EdgeSlot& slot = scratch.edge_table[i];
        if (slot.state == 1 || slot.state == 2) {
            if (out_count + 2 > kMeshMaxEdgeIdx) return 0;
            scratch.edges[out_count++] = slot.v0;
            scratch.edges[out_count++] = slot.v1;
        }
    }
    return out_count;
}

// Persistent block: vertices, indices, and optional feature edges share one
// exactly-sized allocation [vertices ... | indices ... | edges ...].
void* allocate_mesh_block(size_t vertex_count, size_t index_count, size_t edge_index_count,
                          gles1::Vertex*& vertices_out, uint16_t*& indices_out,
                          uint16_t*& edges_out) {
    const size_t verts_size = vertex_count * sizeof(gles1::Vertex);
    const size_t idx_size = index_count * sizeof(uint16_t);
    const size_t edge_size = edge_index_count * sizeof(uint16_t);
    void* block = ::operator new(verts_size + idx_size + edge_size);
    vertices_out = static_cast<gles1::Vertex*>(block);
    indices_out = reinterpret_cast<uint16_t*>(vertices_out + vertex_count);
    edges_out = edge_index_count > 0 ? (indices_out + index_count) : nullptr;
    return block;
}

// Imported meshes are immutable, so cache them by (name, source buffer):
// switching machine templates re-runs populate_axis_meshes, and with a
// never-freeing bump heap every re-import used to leak the whole mesh set.
// A changed source buffer (new VFS contents) is a cache miss.
struct CachedMesh {
    char name[32];
    const char* src;
    size_t src_len;
    MeshPart part;
};
constexpr size_t kMeshCacheSize = 16;
CachedMesh g_mesh_cache[kMeshCacheSize];
size_t g_mesh_cache_count = 0;

const CachedMesh* find_cached(const char* name, const char* src, size_t len) {
    for (size_t i = 0; i < g_mesh_cache_count; ++i) {
        const CachedMesh& c = g_mesh_cache[i];
        if (c.src == src && c.src_len == len && std::strcmp(c.name, name) == 0) return &c;
    }
    return nullptr;
}

bool is_cached_part(const MeshPart& p) {
    for (size_t i = 0; i < g_mesh_cache_count; ++i) {
        if (g_mesh_cache[i].part.vertices == p.vertices) return true;
    }
    return false;
}

// Populate a MeshPart from a parsed OBJ or STL. Returns false on import
// failure (caller leaves the MeshPart zeroed so the render path falls back
// to the programmatic slot).
bool import_mesh_into_meshpart(MeshPart& part, const char* name, const char* text,
                               size_t text_len, MeshFormat format, gles1::Color4u8 color) {
    if (const CachedMesh* hit = find_cached(name, text, text_len)) {
        part = hit->part;
        return true;
    }

    obj::ImportLimits limits{};
    limits.max_vertices = kMeshMaxVertices;
    limits.max_indices = kMeshMaxIndices;
    ScratchArena& scratch = global_scratch();

    obj::ImportedMesh mesh{};
    mesh.positions = scratch.positions;
    mesh.normals = scratch.normals;
    mesh.uvs = scratch.uvs;
    mesh.vertices = scratch.vertices;
    mesh.indices = scratch.indices;
    mesh.weld_table = scratch.weld;
    mesh.weld_table_size = kWeldTableSize;

    obj::ImportReport report;
    if (format == MeshFormat::StlAscii) {
        // stl::parse auto-dispatches ASCII vs binary by checking whether the
        // buffer's size matches the binary record formula. Binary STL is the
        // dominant CAD-export flavour, so the .stl extension shouldn't pin
        // the parser to ASCII only.
        report = stl::parse(text, text_len, limits, mesh);
    } else {
        report = obj::ObjImporter::parse(text, text_len, limits, mesh);
    }
    if (report.status != obj::ImportStatus::Ok || mesh.vertex_count == 0 ||
        mesh.index_count == 0) {
        return false;
    }

    const size_t edge_index_count = build_feature_edges(
        mesh.vertices, mesh.vertex_count, mesh.indices, mesh.index_count, scratch);

    gles1::Vertex* vertices = nullptr;
    uint16_t* indices = nullptr;
    uint16_t* edges = nullptr;
    (void)allocate_mesh_block(mesh.vertex_count, mesh.index_count, edge_index_count,
                              vertices, indices, edges);
    std::memcpy(vertices, mesh.vertices, mesh.vertex_count * sizeof(gles1::Vertex));
    std::memcpy(indices, mesh.indices, mesh.index_count * sizeof(uint16_t));
    if (edges && edge_index_count > 0) {
        std::memcpy(edges, scratch.edges, edge_index_count * sizeof(uint16_t));
        gles1::register_mesh_edges(indices, edges, edge_index_count);
    }
    // Back-paint vertex colours so the flat-colour render path uses the
    // axis's chosen tint. ObjImporter leaves vertex.color untouched; we own
    // it here.
    for (size_t i = 0; i < mesh.vertex_count; ++i) vertices[i].color = color;

    part = MeshPart{};
    part.vertices = vertices;
    part.vertex_count = mesh.vertex_count;
    part.indices = indices;
    part.index_count = mesh.index_count;
    part.edges = edges;
    part.edge_index_count = edge_index_count;
    part.color = color;

    if (g_mesh_cache_count < kMeshCacheSize) {
        CachedMesh& c = g_mesh_cache[g_mesh_cache_count++];
        size_t i = 0;
        for (; name[i] && i + 1 < sizeof(c.name); ++i) c.name[i] = name[i];
        c.name[i] = '\0';
        c.src = text;
        c.src_len = text_len;
        c.part = part;
    }
    return true;
}

} // namespace

size_t populate_axis_meshes(MachineModel& model, const kinematic::KinematicChain& chain) {
    size_t populated = 0;
    for (size_t i = 0; i < chain.axis_count && i < kinematic::MAX_AXES; ++i) {
        const auto& axis = chain.axes[i];
        // OBJ / STL takes precedence — the machine editor or VFS authored
        // mesh wins over the built-in primitive. apply once per chain
        // reload; the destroy step happens in destroy_machine_model.
        bool ok = false;
        if (axis.obj_file[0] != '\0') {
            const char* data = nullptr;
            size_t size = 0;
            if (obj::lookup(axis.obj_file, data, size)) {
                const MeshFormat fmt = format_for_name(axis.obj_file);
                ok = import_mesh_into_meshpart(model.per_axis[i], axis.obj_file, data, size,
                                               fmt, kImportedMeshColor);
            }
        }
        if (axis.obj_file[0] != '\0') {
            // One line per authored mesh so a missing/oversized file is
            // visible instead of silently rendering a placeholder box.
            char msg[128];
            if (ok) {
                kernel::util::k_snprintf(msg, sizeof(msg),
                                         "[machine] %s: %s (%zu verts, %zu tris, %zu edges)\n",
                                         axis.name, axis.obj_file, model.per_axis[i].vertex_count,
                                         model.per_axis[i].index_count / 3,
                                         model.per_axis[i].edge_index_count / 2);
            } else {
                kernel::util::k_snprintf(msg, sizeof(msg),
                                         "[machine] %s: %s not loaded -> placeholder primitive\n",
                                         axis.name, axis.obj_file);
            }
            if (kernel::g_platform && kernel::g_platform->get_uart_ops()) {
                kernel::g_platform->get_uart_ops()->puts(msg);
            }
        }
        if (!ok) {
            ok = generate_primitive_for_axis(model.per_axis[i], axis);
        }
        if (ok) ++populated;
    }
    return populated;
}

const MeshPart& marker_mesh() {
    alignas(MeshPart) static unsigned char storage[sizeof(MeshPart)];
    static bool constructed = false;
    if (!constructed) {
        auto* m = new (storage) MeshPart{};
        // 28 mm cube — clean white vertices so per-marker GLES1 Material
        // renders crisp active-emerald / inactive-slate toolpod blocks.
        create_cube(*m, 28.0f, 28.0f, 28.0f, {255, 255, 255, 255});   // mm
        constructed = true;
    }
    return *reinterpret_cast<const MeshPart*>(storage);
}

void destroy_machine_model(MachineModel& model) {
    // Two MeshPart memory layouts coexist:
    //  - create_cube / create_cylinder allocate vertices and indices as two
    //    separate ::operator new blocks (the primitive path).
    //  - import_mesh_into_meshpart bundles them into one block, vertices
    //    first followed by indices contiguously (the OBJ/STL arena path).
    // Detect by checking whether `indices` lies inside the vertices block;
    // if so, freeing vertices reclaims both. If not, free each separately.
    auto free_part = [](MeshPart& p) {
        if (!p.vertices) return;
        // Imported meshes are owned by the cache and shared across reloads.
        if (is_cached_part(p)) { p = MeshPart{}; return; }
        gles1::unregister_mesh_edges(p.indices);
        const auto* verts_end = reinterpret_cast<const uint8_t*>(
            p.vertices + p.vertex_count);
        const auto* idx_start = reinterpret_cast<const uint8_t*>(p.indices);
        const bool indices_share_block =
            idx_start >= reinterpret_cast<const uint8_t*>(p.vertices) &&
            idx_start <= verts_end;
        const auto* idx_end = p.indices
            ? reinterpret_cast<const uint8_t*>(p.indices + p.index_count) : nullptr;
        const auto* edge_start = reinterpret_cast<const uint8_t*>(p.edges);
        const bool edges_share_block =
            indices_share_block && idx_end &&
            edge_start >= idx_end &&
            edge_start <= idx_end + sizeof(uint16_t);
        ::operator delete(p.vertices);
        if (!indices_share_block && p.indices) ::operator delete(p.indices);
        if (!edges_share_block && p.edges) ::operator delete(p.edges);
        p = MeshPart{};
    };

    for (size_t i = 0; i < kinematic::MAX_AXES; ++i) free_part(model.per_axis[i]);

    model = {};
}

} // namespace render::machine
