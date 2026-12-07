# Collision Shape LOD (Level of Detail)

The `CollisionLODManager` (`Jolt/Physics/Collision/LOD/CollisionLODManager.h`) swaps the
collision shape of managed bodies between a chain of authored shapes ordered from fine
(tier `0`, used up close) to coarse (last chain shape, used far away). It is designed for the
case where many distant objects keep an expensive detailed collision shape (high-poly mesh,
many-vertex convex hull) even though their screen footprint is tiny.

The feature is opt-in and entirely non-invasive: the library and all existing tests work
unchanged when no manager is attached.

## The table

The structural core is a flat, contiguous table of `CollisionLODEntry` rows, exposed through
`CollisionLODManager::GetTable()`. Every managed object has exactly one row containing the
four required pieces of state:

| Field | Meaning |
| --- | --- |
| `mBodyID` | The object (body id). |
| `mDistanceTier` | The distance tier currently committed on the body (index into the registration shape chain). |
| `mCurrentShape` | The shape currently installed on the body (the chain shape of `mDistanceTier`, optionally wrapped in a `ScaledShape`). |
| `mSwitchTime` | LOD clock time (seconds) of the most recent shape installation (tier switch or scale refresh). |

Each row additionally caches the per-evaluation working data (`mDistance`,
`mEffectiveDistance`, `mSpeed`, `mDesiredTier`, flags, switch count) and the chain/scale.
A `BodyID`-indexed side table (`mEntryIndexByBodyIndex`) maps ids to rows in O(1) while also
validating the BodyID sequence number, so a recycled body index cannot alias a stale row.

The table is evaluated once per physics step. Either call `CollisionLODManager::Update(...)`
yourself once per `PhysicsSystem::Update`, or attach the manager with
`PhysicsSystem::SetCollisionLODManager(&manager)`; `PhysicsSystem::Update` then calls
`Update` at the very start of the step (after broad-phase `FrameSync`, before the job graph
and before all bodies are locked), at a quiescent point where the previous step's jobs have
all completed.

## Quick start

```cpp
#include <Jolt/Physics/Collision/LOD/CollisionLODManager.h>

// Shared shape chain: fine detailed shape -> simplified proxy.
RefConst<Shape> fine   = new ConvexHullShape(...);
RefConst<Shape> medium = CollisionLODShapeFactory::MakeBoundsBox(fine);   // bounding box proxy
RefConst<Shape> coarse = CollisionLODShapeFactory::MakeEnclosingSphere(fine);

CollisionLODSettings settings;
settings.mTierDistances  = { 10.0f, 25.0f, 50.0f }; // boundaries between tiers (meters)
settings.mHysteresisDistance = 1.0f;                // dead band per boundary
settings.mMinTierDwellTime   = 0.25f;               // debounce
settings.mVelocityDistanceBias = 0.05f;             // fast objects use coarser tiers
settings.mReferencePosition = camera_position;       // observer / camera

CollisionLODManager lod(settings);

CollisionLODRegistration reg;
reg.mBodyID    = body->GetID();
reg.mLODShapes = { fine, medium, coarse };
lod.RegisterBody(physicsSystem, reg);

// Option A: drive it manually once per frame, before PhysicsSystem::Update:
lod.Update(physicsSystem, deltaTime);
physicsSystem.Update(deltaTime, 1, tempAllocator, jobSystem);

// Option B: let PhysicsSystem drive it:
physicsSystem.SetCollisionLODManager(&lod);
```

The manager does not take ownership of the `PhysicsSystem`; detach it
(`SetCollisionLODManager(nullptr)`) or destroy the manager before the system.

## Per-step decision pipeline

`Update` performs three passes:

1. **Contact refresh** (`RefreshContactFlags`): one pass over the previous step's finalized
   contact cache (`ContactConstraintManager::GetContactingBodyIDs`) sets the
   `ECollisionLODFlagInContact` flag on rows that participate in at least one manifold.
   Cost is O(number of contact pairs), independent of the number of LOD objects.
2. **Classification hot loop** (`EvaluateTable` / `EvaluateEntry`): a contiguous scan of the
   table. For each row it reads the body center-of-mass position and linear velocity, computes
   the distance to the reference point (or a user `DistanceFunction`), applies the velocity
   bias and runs the hysteresis state machine plus dwell bookkeeping. This loop performs no
   allocations and no collision queries and is the path covered by the 10 000-object performance
   gate (see below).
3. **Commit** (`CommitEntry`): only rows whose desired tier differs (or whose scale changed)
   enter the rare switch path: dwell check, contact policy, containment analysis, penetration
   guard query and finally `BodyInterface::SetShape`.

### Distance, velocity and tiers

`mTierDistances[i]` is the nominal boundary between tier `i` (finer) and tier `i + 1`
(coarser). The classified distance is

```
dEffective = distance(body COM, mReferencePosition)
           + min(|linear velocity| * mVelocityDistanceBias, mMaxVelocityDistanceBias)
```

The velocity term is a "motion blur" bias: a fast object at close range is classified as if
farther away because motion hides geometric detail. Set `mVelocityDistanceBias = 0` for
distance-only selection. A custom `SetDistanceFunction` can replace the reference-point
metric (e.g. distance to a player anchor or to the nearest camera frustum).

### Boundary jitter: hysteresis + dwell

Each boundary is a Schmitt trigger with margin `mHysteresisDistance`:

- coarsening `i -> i+1` requires `dEffective >= mTierDistances[i] + mHysteresisDistance`;
- refining `i+1 -> i` requires `dEffective <= mTierDistances[i] - mHysteresisDistance`.

Because the decision is driven from the currently committed tier, a distance oscillating inside
the dead band cannot toggle the tier. On top of spatial hysteresis,
`mMinTierDwellTime` forces a tier to be held for a minimum time before another switch is
committed. Both mechanisms are covered by `LODTable_BoundaryJitterDoesNotToggle` and
`LODTable_MinDwellTimeDebounces`.

### Contact protection

When `mDeferCoarsenWhileInContact` is enabled (default), a coarsen request for a body with
the `InContact` flag is deferred and counted in
`CollisionLODStats::mDeferredByContact`; the body keeps its fine shape until the contacts are
gone. Refining (coarse -> fine) is always allowed because it restores detail. The contact
signal is the previous simulation step's contact cache, i.e. one frame old, which is the
correct pre-step input for an LOD decision. Covered by `LOD_ContactDefersCoarsen`.

### Penetration protection at switch time

Before committing any tier switch (and any scale refresh), the manager runs a narrow-phase
overlap query of the **candidate** shape against the world
(`NarrowPhaseQuery::CollideShape` with an `IgnoreSingleBodyFilter` for the managed body). The
candidate pose is computed to exactly match what `Body::SetShapeInternal` will produce: the
body keeps the shape-origin world position fixed and shifts the center-of-mass position by the
COM difference between the old and new installed shapes. A custom collector rejects the
switch when any hit penetrates deeper than `mGuardPenetrationTolerance` (default 1 cm, the
normal solver contact skin). A rejected switch keeps the current shape/tier and is retried on
later steps; `mBlockedByPenetration` and `mGuardChecks` record the attempts. Covered by
`LOD_PenetrationGuardBlocksAndRetries` and `LOD_ScaleGrowthGuardReverts`.

### Simplified shape that does not contain the fine shape

The manager never assumes a proxy is a superset. For every attempted transition it compares
the scaled local bounding boxes of the two chain tiers in the shared body-local space
(`BoundsContain`). When the coarse bounds do not provably contain the fine bounds, the row
gets the `ECollisionLODFlagNonContaining` flag, the switch is counted in
`mNonContainingSwitches`, and the penetration guard is enforced even if
`mPenetrationGuardEnabled` is off (`mGuardNonContainingAlways`). The actual overlap query is
the geometric truth check for both directions (a larger containing proxy that would
penetrate neighbors is blocked; a smaller non-containing proxy in free space switches fine).
Covered by `LOD_NonContainingProxyDetectedAndGuarded`.

### Object scaling

Body scale is not a body transform in Jolt; scaling is expressed with a `ScaledShape`
decorator. The registration carries `mScale`, which is applied to every chain shape by
wrapping the selected shape in a `ScaledShape` whenever the scale is non-unit, so scale is
preserved across tier switches. Scale can be changed at runtime with
`SetBodyScale(bodyID, scale)`; the current tier is re-wrapped on the next `Update` through the
same penetration guard (a scale growth that would overlap a neighbor is rejected and the
previous scale is retained). At registration the manager adopts the scale of an existing
`ScaledShape` on the body, and each evaluation detects an external `ScaledShape` replacement
whose inner shape is the current chain base and adopts its scale while keeping the table's
`mCurrentShape` truthful. As with any `ScaledShape`, each chain shape must support the scale
(e.g. `SphereShape` requires uniform scale; use box/convex proxies for non-uniform scaling).
Covered by `LOD_ScalePreservedAcrossTiersAndChanges`, `LOD_NonUniformScaleOnBox`,
`LOD_ExternalScaleChangeAdopted` and `LOD_ScaleGrowthGuardReverts`.

## Statistics

`CollisionLODManager::GetStats()` returns a `CollisionLODStats` counters snapshot:

- evaluation volume: `mUpdateCount`, `mEvaluatedEntries`, `mLastEvaluationTimeMs`,
  `mMaxEvaluationTimeMs`;
- switches: `mTierSwitches`, `mCoarsenSwitches`, `mRefineSwitches`, `mScaleRefreshes`,
  `mNonContainingSwitches`;
- protection: `mGuardChecks`, `mBlockedByPenetration`, `mDeferredByContact`,
  `mDeferredByDwell`;
- health: `mMissingBodyEvaluations`.

`ResetStats()` zeroes the counters. Per-row `mSwitchCount` and flags are available through
the table for per-object diagnostics.

## Performance gate

`UnitTests/Physics/CollisionLODTests.cpp` contains `LOD_Performance_10000Objects`, which
registers 10 000 bodies with a two-shape chain and times the classification loop
(`EvaluateTable`, the contiguous table scan that performs the LOD decision). Measured on a
16-core Linux machine with g++ 15:

- Release (`-O3 -DNDEBUG -flto`): best ~0.025 ms for 10 000 rows (gate: `< 1.0 ms`, enforced
  by `CHECK` in non-debug builds);
- Debug (`-O0`, assertions enabled): best ~0.6-0.7 ms.

The expensive narrow-phase guard runs only for rows that actually request a tier change
(typically a handful per frame after the hysteresis/dwell filters), and contact refresh is a
single pass over contact pairs. Registration allocates the chain/table storage once; the
steady-state decision loop allocates nothing.

## Threading and lifecycle

The manager is intended to be driven from the main thread at the quiescent point of
`PhysicsSystem::Update` (the automatic hook provides exactly that). It is not thread-safe for
concurrent registration/update; do not register or unregister bodies from worker threads while
`Update` is running. Shape installation goes through the locking `BodyInterface` and the guard
through the locking `NarrowPhaseQuery`, so the rare switch path is safe with respect to body
mutexes; the hot read loop accesses `BodyManager` directly, which is valid at the hook point
because no body locks are held and all previous jobs have joined.
