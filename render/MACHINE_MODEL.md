# Machine model: kinematics, meshes and the live machine view

How a machine is described, loaded, posed and drawn inside miniOS, and what
is and isn't fit for simulation yet. Companion to `machines/README.md`, which
covers authoring chains in the browser editor.

## Data flow

```mermaid
flowchart LR
  subgraph Authoring
    TSV["machines/kinematic_*.tsv<br/>(chain: links, axes, limits,<br/>mesh refs; mm/deg, Z up)"]
    MESH["machines/*.STL, devices/demo_*.obj|stl"]
    TOPO["devices/embedded_topology.tsv<br/>(servo -> motion axis)"]
    PODS["embedded_toolpods.tsv"]
  end
  subgraph Boot
    EMB[".incbin defaults<br/>devices/embedded_*.S"]
    SD["sdcard.img (FAT32)<br/>scripts/mkimg.py"]
    VFS["kernel::vfs<br/>SD entries SHADOW embedded"]
  end
  subgraph Runtime
    CHAIN["render::kinematic::KinematicChain<br/>load_chain_from_tsv (validated)"]
    MODEL["render::machine::MachineModel<br/>STL/OBJ import, weld, cache"]
    MOTION["motion::g_motion<br/>axis[i].actual_pos (counts)"]
    FK["compute_forward_kinematics<br/>world = parent x T(off) x T/R(q)"]
    IK["find_tool_frames / compute_tool_pose<br/>solve_ik (DLS, analytic J)"]
    VIEW["BuilderImage gles1:machine<br/>auto-framed orbit camera"]
    GL["render::gles1 wireframe<br/>P x V x M (column-major)"]
  end
  TSV --> EMB & SD
  MESH --> SD
  MESH -. demo only .-> EMB
  EMB --> VFS
  SD --> VFS
  VFS --> CHAIN
  VFS --> MODEL
  TOPO --> MOTION
  MOTION -- "counts / 100 (kMotionCountsPerUnit)<br/>clamped to travel" --> FK
  KIN["CLI kin &lt;link&gt; &lt;v&gt;<br/>(pose override)"] --> FK
  CHAIN --> FK --> VIEW
  MODEL --> VIEW
  FK --> IK
  PODS --> VIEW
  PROG["cnc::programs preview<br/>(program mm)"] -- "drawn in work-link frame" --> VIEW
  VIEW --> GL
```

1. **Authoring.** A chain TSV row is one link:
   `name,type,parent,dir,off,min,max,mesh,channel,motion_axis[,obj_file[,mesh_off,mesh_rot[,mesh_scale]]]`
   (14/15/21/22 columns; the header line fixes the count). A link's joint
   frame is `parent.world × T(off) × (T(dir·q) | R(dir, q))`, and its mesh
   sits at `T(mesh_off)·R(mesh_rot)·S(mesh_scale)` inside that frame. A
   rotary therefore turns about its own origin: put `off` on the axis and
   (if a third-party STL is in machine-origin coordinates) move it back with
   `mesh_off`. The built-in templates (`mill3`, `mill5`, `millturn`) and the
   default portal-trunnion STL machine (`default-5axis`) are all generated from
   `scripts/machine_defs.py` by `scripts/gen_machines.py`, meshes included.
2. **Boot.** The four chain TSVs, the template meshes, the toolpods TSV and
   the demo meshes are `.incbin`'d. `sdcard.img` carries the `default-5axis`
   STLs plus copies of the rest, and **anything on the card replaces the
   embedded copy of the same path**.
   A stale card silently overrides a new kernel, so CI now checks that
   `sdcard.img` equals `python3 scripts/mkimg.py` output.
3. **Load.** The machine view picks the `default-5axis` chain when its STL
   meshes are present, otherwise millturn / mill5 / mill3 by which motion axes
   are live. STL/OBJ parts are welded into exact-size blocks from a
   once-allocated scratch arena and cached by name (the heap is a never-freeing
   bump allocator).
4. **Pose.** Each UI tick, `sync_live_axes` maps `actual_pos` counts to
   mm/deg, clamps to travel, applies any `kin` overrides and runs FK.
5. **Draw.** The camera orbits the machine's bounding sphere (computed once
   per load). Toolpath and probe overlays are drawn in the work link's frame,
   so they sit on and move with the table. The widget repaints when
   positions, overrides, view toggles or the program preview change, plus a
   1 s heartbeat.

## Conventions

| Quantity | Unit / convention |
|---|---|
| Chain, meshes, overlays, toolpods | millimetres, Z up, right-handed |
| Rotary positions | degrees, right-hand rule about the normalised `dir` |
| Motion → chain | `actual_pos / kinematic::kMotionCountsPerUnit` (100 counts per mm or deg, the interpreter's scale) |
| Matrices | column-major, `m[col*4+row]`, column vectors: `P·V·M`, `T·R·S` |
| Tool pose | tool link origin + its +Z, expressed in the work link frame |
| Tool / work link | `spindle` (else `Z`); the deepest link off the tool path |
| Axis sign (ISO 841) | letters are tool motion relative to the part: links that move the part (table X/Y, trunnion A, rotary C, lathe C) have `dir` negated |

## Tools

- `test kin` (included in `test all`) checks the matrix conventions and that
  the parser rejects malformed chains (7 cases, plus an over-long line and
  exponent parsing). Then, for every shipped chain: linear steps move a link
  by exactly the step, rotary steps keep descendants' distance to the joint,
  +360° restores every transform, and 24 random FK→IK→FK round trips must
  converge (<2 µm, <2e-5 axis error).
- `kin` dumps the live chain (positions, link origins, tool pose, render
  count/time, UI loop count). `kin <link> <mm|deg>` poses a link without
  drives, `kin clear` returns to motion, and `kin zoom <f>` scales the camera.
- `python3 scripts/mkimg.py` rebuilds `sdcard.img` reproducibly (pure Python;
  `scripts/mkimg.sh` wraps it).

## Findings

Ordered by value for simulation. **Fixed** items landed with this note.

### Fixed

1. **Machine view was always blank.** `gles1::multiply` returned (A·B)ᵀ and
   `make_look_at` put the camera basis in columns, so every MVP was
   transposed and the target sat behind the eye. `make_rotation_z` was also
   transposed (−θ).
2. **`rsqrt_approx` diverged away from 1** (1/v seed): a 10 mm vector
   normalised to length 0.22. Now a bit-trick seed plus 3 Newton steps.
3. **No single unit system.** Early mill3/millturn offsets were in metres on a
   Y-up axis while travels and STLs were mm, primitives were ~100 mm "units",
   toolpods/probe were ×0.01 and the toolpath was raw mm. Everything is now
   mm/Z-up, with one counts→mm constant, and the camera auto-frames.
4. **Original open-source `default-5axis` STL model.** Replaced third-party
   trunnion STL files with a procedurally generated portal-gantry A/C trunnion
   machining centre (`machines/kinematic_default_5axis.tsv` +
   `machines/default-5axis-*.stl`) with true ISO 841 work-side negation,
   link-local joint frames, and a dedicated `spindle` nose link.
5. **Concurrent renders corrupted meshes.** The CLI (`ui_page`, `ui_dump`,
   `test ui`) and the UI thread rendered the tree at the same time; the
   machine-view import ran twice over the shared scratch arena. Every
   whole-tree render now holds the UI state lock, whose waiters yield.
6. **Bound widgets never repainted on their own.** `Container::render` only
   descended into dirty children, so a leaf's `mark_dirty()` was lost until
   a page switch. The DRO and machine view were effectively frozen outside
   CLI-forced renders. Clean containers now pass repaints down to their
   dirty descendants, and the root does a partial (no-clear) update.
7. **Machine view re-rendered on every UI tick** even when idle. It is now
   gated on a scene signature plus a 1 s heartbeat. It costs 20–50 ms per
   frame on TCG; the old "~1 s" figure came from the deleted per-frame depth
   buffer.
8. **Parser robustness.** Parents must precede children (no cycles; FK is
   one forward pass), names must be unique, types known, directions non-zero
   (and normalised), `min ≤ max`, channel and motion_axis in range, and a
   >255-char line is rejected instead of being split into two rows. Floats
   accept `+` and exponents. Seven duplicated float parsers became one
   (`kernel::util::parse_float[_at]`).
9. **Meshes.** STL vertices are welded (hash on position+normal), zero
   normals are recomputed, non-finite facets are skipped, capacity is checked, parts go into
   exact-size blocks and are cached across reloads. The unused 5.2 MB depth
   buffer per widget is gone.
10. **CRLF checkouts** broke the embedded UI TSV (`"\r"` record type). The
    loader now tolerates CR, `.gitattributes` pins the embedded inputs to LF,
    and `mkimg.py` normalises the text files it writes to the card.
11. **Without an SD card,** an SD-only STL chain rendered scattered
    placeholder cubes. `default-5axis` is now chosen only when its STL meshes
    resolve.
12. **Dead code removed:** `render/benchmark.*`, `obj::entries/entry_count`,
    and six unused kinematic API functions. The editor round-trip test now
    runs in CI.
13. **Templates were serial stacks.** mill3/millturn (and the built-in mill5
    fallback) hung every axis off the tool side (`base → X → Y → Z → …`), so
    nothing moved the part and the work link was the root; millturn carried
    the lathe C on the mill Z ram, against the `main_spindle` binding. They
    are now real machines — a VMC, an A/C trunnion and a lathe with a B-axis
    head — with the part-side axes negated per ISO 841, meshes modelled in
    their link frames, a `kinematic_mill5.tsv`, and one generator for the
    TSVs, meshes, kernel fallbacks and editor templates. `test kin` covers
    all four chains (mill3 work=X; mill5 and millturn work=C; 24/24 IK).
14. **IK stalled near singularities.** When a rotary lines up with the tool
    axis (A≈0 on an A/C trunnion, B≈±90 on the mill-turn head) its Jacobian
    column is tiny, and damping every joint by the *largest* JᵀJ diagonal
    froze it. `solve_ik` now damps each joint by its own diagonal (Marquardt)
    with a 128-iteration default, converging reliably across all four shipped
    chains (`mill3`, `mill5`, `millturn`, `default-5axis`).

### Deferred (recommended order)

1. **Counts per unit disagree.** The interpreter uses 100 counts/mm, while the
   DRO/offset bindings in `ui/` divide by 1000. `motion::Axis::counts_per_unit`
   exists but nothing uses it. Pick one per-axis scale (from topology/device
   data) and route the interpreter, UI and `kMotionCountsPerUnit` through it.
2. **One letter↔axis map.** `cnc/interpreter` now supports syncing its axis
   map from the active `KinematicChain`, falling back to topology and default
   order. Moving the canonical axis table into the machine registry remains a
   clean follow-up for multi-channel mill-turn setups.
3. **Closed loop in simulation.** `motion::Kernel` now ships with `sim_mode`
   enabled for unbound axes (`drive == nullptr`) so G-code drives the 3D view
   end to end.
4. **5-axis/TCP math in `cnc/`** now fixes head/tail signs, G43.4 H loading,
   G91/rotary-only moves, and optionally delegates linear offsets to
   `render::kinematic::solve_tcp_linear` on the loaded chain.
5. **Tool length and envelope.** `default-5axis` ships a dedicated `spindle`
   nose link; H-offset on the tool frame and per-link AABB collision checks
   remain next steps.
6. **Machine selection is heuristic** (`choose_machine_type` by live
   axes). Make it an explicit registry/TSV setting.
7. **Toolpath placement with work offsets.** `cnc/programs.cpp` preview now
   applies active G54–G59 WCS + G92 offsets in the work link frame (the C-table
   centre on `default-5axis`).
8. **Renderer cost.** Shared/coplanar triangle edges are now deduplicated into
   a CAD feature-edge list per mesh (cutting wireframe line draws by >50%).
10. **Rendering from non-UI threads.** `render_ui_once` from the CLI/HMI is
    now serialised but still renders on the caller's thread; long term, have
    them request a frame from the UI thread instead.
11. **Heap.** Bump allocation still leaks on chain-template switches that
    load new meshes, and parts are limited to 65,535 vertices (uint16
    indices) and a 16k-vertex import scratch.
