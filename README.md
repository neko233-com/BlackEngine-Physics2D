# BlackEngine-Physics2D

Teachy-grade, gameplay-first 2D rigid body physics for BlackEngine. Pure Wang,
no engine dependency, no allocations in the hot loop except contact records.

Target: Angry-Birds-class feel. Birds, pigs, planks, crates, ramps, seesaws,
ground — nothing more. If you need soft bodies, cloth or joints with motors,
that is a different library.

## What it does

- **Two shapes**: circle, oriented box (rotation is real, not axis-aligned).
- **Sequential-impulse solver** with Coulomb friction and restitution.
- **Vertex-derived manifolds** (2 points on a flat contact) so stacks actually
  stack instead of rocking on a single contact point.
- **Split position correction** with penetration slop — no sinking, no
  Baumgarte energy injection.
- **Displacement-based sleeping**: resting piles cost nothing after ~0.6 s.
- **Sweep-and-prune broadphase** on X, stable insertion sort, deterministic.
- **Full rigid body rotation** with per-shape inertia (disc: ½mr², box: m(w²+h²)/12).
- **Fixed timestep + accumulator**: identical physics at 30 / 60 / 144 fps.
- **Game queries**: raycast, point pick, AABB query, radial explosion, kinetic
  energy probe, impact speed per contact (hit strength for sound/VFX).
- **Distance joints** (rope / slingshot anchor / pendulum).
- **Ballistics helpers**: `PredictArc` for aim preview, `AimAt` for the exact
  launch velocity to hit a target, `SlingshotVelocity` for pull-and-release.
- **Level helpers**: `SpawnStack`, `SpawnPyramid`.

## Quick start

```wang
import "BlackEngine-Physics2D/src/Lib.wang" as phys;

fn main() {
    let w = phys.NewWorld();          // gravity (0, -9.81), Y up
    w.AddGround(0.0, 50.0);           // top surface at y = 0

    let pig = w.AddCircle(6.0, 3.0, 0.4, 2.0);
    w.SetBodyRestitution(pig, 0.3);
    let bird = w.AddCircle(-8.0, 3.0, 0.35, 1.5);

    let v = phys.SlingshotVelocity(-8.0, 3.0, -10.0, 2.5, 9.0, 2.0);
    w.SetVelocity(bird, v.Get(0), v.Get(1));

    var t = 0;
    while (t < 240) {
        w.Step(1.0 / 60.0);           // accumulator inside
        t += 1;
    }

    Io.Println("pig at " + ToString(w.PosX(pig)) + ", " + ToString(w.PosY(pig)));
}
```

Bodies are addressed by an integer id. A `Body` reference cannot leave the
world (Wang rejects escaping borrows), so reads and writes go through the world:

```wang
w.PosX(id); w.PosY(id); w.VelX(id); w.VelY(id); w.AngleOf(id); w.SpeedOf(id);
w.SetVelocity(id, vx, vy); w.SetPosition(id, x, y); w.ApplyImpulseTo(id, ix, iy);
w.SetBodyFriction(id, 0.9); w.SetBodyRestitution(id, 0.6); w.IsSleeping(id);
```

## Contacts as gameplay data

Every step rebuilds the contact list. `Impact` is the closing speed at first
touch — use it to pick a smash sound, spawn dust, or score damage:

```wang
var i = 0;
while (i < w.ContactCount()) {
    let c = w.ContactAt(i);
    if (c.Impact > 6.0) { PlayCrash(c.PX, c.PY); }
    i += 1;
}
```

## Engine connector (`src/Adapter.wang`)

| Function | Output |
| --- | --- |
| `PackTransforms(w)` | 5 floats per body: `x,y,angle,awake,static`, index == body id |
| `PackVelocities(w)` | 3 floats per body: `vx,vy,angVel` |
| `PackImpacts(w, minImpact)` | contacts harder than the threshold: `A,B,nx,ny,depth,impact` |

## Measured cost (AOT, Apple silicon, `bench/Bench.wang`)

60 Hz fixed step, 8 solver iterations, 300 steps per scene:

| scene | bodies | live contacts | ms/step |
| --- | --- | --- | --- |
| pyramid, 10 rows | 56 | 93 | 0.17 |
| pyramid, 12 rows | 79 | 200 | 0.30 |
| 40x8 crate wall, settling | 321 | 1,244 | 1.75 |
| 40x8 crate wall, all spinning | 321 | 1,215 | 1.71 |
| 900 mixed circles/boxes | 901 | 2,631 | 5.84 |

A real Angry-Birds level is 80–150 bodies, i.e. **0.2–0.5 ms per step** — 3% of
a 60 fps frame. Deep piles (>12 boxes) stabilise but do not sleep, because the
solver has no warm starting yet; that is the known 0.1.0 limitation.

Reproduce:

```
wang build-bin -o /tmp/bp bench/Bench.wang && /tmp/bp/blackengine-physics2d
```

## Tuning knobs (`pub let`, import and override at the call site)

| constant | default | meaning |
| --- | --- | --- |
| `SLOP` | 0.005 | penetration allowed before correction |
| `CORRECTION` | 0.35 | fraction of penetration fixed per step |
| `REST_THRESHOLD` | 0.6 | closing speed below which bouncing is suppressed |
| `SLEEP_TIME` | 0.6 | seconds of stillness before sleeping |
| `SLEEP_MOVE` | 0.08 | travel over that window that still counts as still |
| `WAKE_SPEED` | 0.6 | neighbour speed that wakes a sleeper |
| `MAX_SPEED` / `MAX_ANGVEL` | 120 / 40 | tunnelling guards |

Per-world: `w.Iterations`, `w.FixedDt`, `w.MaxSubSteps`, `w.SleepEnabled`.

## Tests

```
wang test      # 21 tests: free fall, rest, bounce, stack, friction, statics,
               # rotated OBB contact, raycast hit/miss, queries, explosion,
               # impact reporting, joints, ballistics, slingshot, pyramid,
               # frame-rate independence, deterministic replay, removal
```

## Wang gotchas this library had to respect

- Function parameters are read-only borrows: mutation must happen through
  `self`, so impulses go through `Body.ContactImpulse(...)` rather than a free
  helper that writes two bodies.
- A list element cannot be returned out of an owning receiver
  (`E_BORROW_ESCAPE`) — hence id-based accessors instead of handing out `Body`.
- `let` cannot be reassigned; every mutable local is `var`.
- `Math.Cos/Sin` dominate broadphase if called per contact; poses cache
  `CA`/`SA` on the body instead.

## License

MIT.

## Networking / determinism

`src/Net.wang` mirrors the 3D layer: `Snapshot(w)` / `Restore(w, snap)` with 8
values per body (`x, y, angle, vx, vy, angVel, sleeping, sleepTimer`),
`StateHash(w)` on a 1e-4 grid, `CmdQueue` with `PushImpulse` / `PushHit` and
`ApplyAt(w, step)`, and `Resim(w, snap, cmds, from, to)`.

Same contract as 3D: fixed `dt`, stable body ids, no wall clock or RNG in the
step, stable contact order.

One extra caveat specific to 2D: the solver calls `Math.Sin/Cos` every step to
refresh each body's rotation cache, so arm64 native and wasm can differ in the
last bits. If you need bit-exact cross-platform play, store `cos/sin` and rotate
incrementally instead of re-deriving the angle -- the hook for that is the
rotation cache in `src/Lib.wang`. Until then: same binary, same platform,
reproducible; `StateHash` tells you the moment two peers disagree.


## Spatial index, AOI and broadphase choice

`src/Spatial.wang` and `src/AOI.wang` are what make a musou-style crowd affordable:
a uniform grid with half-neighbourhood pairing, a loose quadtree, and an AOI
service with incremental enter/leave diffing.

- `Grid2D` — rebuilt each step, CSR layout (counting sort, two passes). Every body
  registers in the **single cell of its centroid**, and `Build` grows the cell so
  it is at least the largest non-giant extent; `Pairs()` then only scans a
  **half neighbourhood** (own cell `j > i`, plus right, up-left, up, up-right),
  so a pair can only come from one cell pair and needs no dedupe. Bodies with
  `extent > 8 x cell` (ground, walls) go to a `Big` list and are paired
  explicitly: Big against every small it touches, Big against Big once.
- `QuadTree2D` — loose quadtree over fat AABBs, `QueryRect` / `QueryCircle` /
  `Nearest(x, y, k)` for ranged gameplay queries (taunt radius, chain lightning,
  nearest-enemy targeting).
- `AOI2D` — entities plus observers. `UpdateViewer` keeps `Visible / Enter / Leave`
  via two stamp arrays, so a tick costs O(visible), not O(entities log entities);
  `LodOf(v, id, near, far)` returns 2/1/0 for near/far/culled rendering.

`src/Lib.wang` exposes the broadphase as an opt-in:

```wang
w.SetBroadphase(p.BROAD_GRID);   // default is BROAD_SAP
w.SetBroadphaseCell(1.0);        // 0 or negative = auto from scene extents
```

Grid is **not** the default on purpose: it reorders contacts, which changes the
lockstep result of `Net.wang`. Switching is a deterministic decision, so set it
once at match start and it stays identical on every peer.

Measured, AOT, Apple silicon, `bench/Spatial.wang` (`wang build-bin`):

| scene | result |
| --- | --- |
| 10k units, r 0.5, 1 m spacing | 10201 cells, build 2 ms, pairs 5 ms, 39402 pair tests |
| 50k units, same spacing | 50624 cells, build 9 ms, pairs 15 ms, 198659 pair tests |
| 10k units, sparse (10 m) | build 1 ms, pairs 2 ms |
| quadtree 10k inserts | 10 ms; 1000 rect queries 10 ms (47410 hits) |
| AOI 10k entities x 200 viewers, r 20 m | index 1 ms, first tick 14 ms, steady 16 ms, avg visible 1099 |
| AOI 50k entities x 200 viewers, r 20 m | index 3 ms, first tick 14 ms, steady 17 ms, avg visible 1220 |

Read the AOI row as "per visible entity, not per entity": cost is
`viewers x visible`. A radius that covers the whole level (everyone sees
everyone) is the worst case by construction, and that is what the 3D bench shows
explicitly. Do not compare `ContactCount()` between SAP and grid on the same
scene — box-box produces a two-point manifold and visit order differs; compare the
pair set instead (the test suite does exactly that).

## Engine integration (`src/Adapter.wang`)

The engine never reaches into `World` internals: `Adapter` hands it flat
`List<float64>` buffers plus scalar counters. Beside the transform / velocity /
impact packers it exposes the spatial layer, so a renderer and a gameplay system
can both be driven from the same world:

| entry | shape | use |
| --- | --- | --- |
| `ApplyBroadphase(w, kind, cell)` | - | pick SAP (`0`) or grid (`1`) from gameplay config; `cell <= 0` derives the cell from scene extents |
| `PackAOI(ao, viewer, near, far)` | `id, lod` pairs (`STRIDE_AOI_VIEW = 2`) | one viewer's visible set with its LOD band, ready for the renderer |
| `PackRange(...)` | ids (`STRIDE_RANGE = 1`), id-sorted | gameplay range answers: taunt radius, chain lightning, "first N in range" |
| `AoiViewCount(buf)` / `RangeCount(buf)` | int | element counts for the two buffers above |

`PackRange` is id-sorted on purpose: a networked skill that picks "the first N in
range" then picks the same N on every peer.

One broadphase detail worth knowing when you pick a small explicit cell: a giant
(ground, wall) is not registered in any cell, and small bodies are bucketed by
their centroid. A giant's scan is therefore widened by the largest small-body
extent (`Pad` cells) - without that widening a box hovering half a cell above the
floor pairs with nothing and drops straight through. Both suites keep it as a
regression case (`ExplicitCellBoxDoesNotFallThrough*`), and the fixed result is
bit-identical to SAP in that scene.
