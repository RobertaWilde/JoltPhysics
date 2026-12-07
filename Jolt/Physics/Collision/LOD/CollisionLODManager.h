// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <functional>

#include <Jolt/Physics/Collision/LOD/CollisionLODSettings.h>

JPH_NAMESPACE_BEGIN

class PhysicsSystem;
class Body;

/// One row of the collision-shape LOD table.
///
/// This is the structural core of the feature: every managed object has exactly one row that
/// records the four required pieces of state - the object (@p mBodyID), its current distance
/// tier (@p mDistanceTier), the shape currently installed on the body (@p mCurrentShape) and the
/// time of the last shape switch (@p mSwitchTime). CollisionLODManager::Update() evaluates every
/// row once per physics step and commits guarded tier switches.
struct CollisionLODEntry
{
	/// @name Table columns (object - distance tier - current shape - switch time)
	/// @{

	/// The managed object (body id).
	BodyID						mBodyID;

	/// Distance tier currently committed on the body. 0 is the finest chain shape, larger indices
	/// are progressively simpler shapes (index into CollisionLODRegistration::mLODShapes).
	uint8						mDistanceTier = 0;

	/// The shape currently installed on the body. This is always mLODShapes[mDistanceTier],
	/// optionally wrapped in a ScaledShape when mScale is non-unit.
	RefConst<Shape>			mCurrentShape;

	/// LOD clock time (seconds) of the most recent committed shape installation (tier switch or
	/// scale refresh). Compare against CollisionLODManager::GetTime().
	float						mSwitchTime = 0.0f;

	/// @}

	/// Ordered LOD shape chain supplied at registration (finest -> coarsest), in body-local space.
	Array<RefConst<Shape>>		mLODShapes;

	/// Scale applied to every chain shape. Always matches the scale wrapped into mCurrentShape.
	Vec3						mScale = Vec3::sOne();

	/// Requested scale from SetBodyScale / external ScaledShape detection, pending reinstall.
	Vec3						mPendingScale = Vec3::sOne();

	/// Whether mPendingScale differs from mScale and a scale refresh is required.
	bool						mScaleDirty = false;

	/// Flags from ECollisionLODEntryFlags.
	uint16						mFlags = ECollisionLODFlagNone;

	/// Raw distance from the body to the reference point this evaluation (meters).
	float						mDistance = 0.0f;

	/// Classified distance including the velocity bias and hysteresis input (meters).
	float						mEffectiveDistance = 0.0f;

	/// Linear speed of the body this evaluation (m/s).
	float						mSpeed = 0.0f;

	/// Tier selected by the hysteresis classifier this evaluation (may differ from mDistanceTier
	/// while the switch is waiting for dwell / contact / penetration guard).
	uint8						mDesiredTier = 0;

	/// LOD clock time of the last committed tier switch, used by the minimum dwell debounce.
	float						mLastTierSwitchTime = -1.0e30f;

	/// Number of tier switches committed for this object since registration.
	uint32						mSwitchCount = 0;
};

/// Manages collision-shape level-of-detail switching for a set of bodies.
///
/// Usage:
/// 1. Create a CollisionLODManager (optionally with CollisionLODSettings).
/// 2. Register bodies with an ordered fine-to-coarse shape chain (CollisionLODRegistration).
///    Helper builders CollisionLODShapeFactory::MakeBoundsBox / MakeEnclosingSphere can generate
///    proxy shapes from the detailed shape.
/// 3. Call Update(physicsSystem, deltaTime) once per PhysicsSystem::Update (or attach the manager
///    with PhysicsSystem::SetCollisionLODManager so the hook calls it automatically).
///
/// The classification hot loop is a contiguous O(n) table scan with no allocations and no
/// collision queries; only rows that actually change tier run the (rare) penetration guard query
/// and shape installation. For 10 000 objects the classification loop stays well below 1 ms in
/// optimized builds.
class JPH_EXPORT CollisionLODManager : public NonCopyable
{
public:
	JPH_OVERRIDE_NEW_DELETE

	/// Distance provider callback. Return the distance used for tier classification for a body.
	/// When unset the manager measures the distance from the body center of mass to
	/// CollisionLODSettings::mReferencePosition.
	using DistanceFunction = std::function<float(const Body &)>;

	/// Construct with default settings.
								CollisionLODManager() = default;

	/// Construct with explicit settings.
	explicit					CollisionLODManager(const CollisionLODSettings &inSettings) : mSettings(inSettings) { }

	/// Replace the settings. Takes effect on the next Update.
	void						SetSettings(const CollisionLODSettings &inSettings) { mSettings = inSettings; }
	const CollisionLODSettings &GetSettings() const							{ return mSettings; }

	/// Register a body with its LOD shape chain.
	/// The body must exist in @p inSystem and must not be registered twice. The tier-0 chain
	/// shape is installed (with the registration scale applied), normalizing the body shape.
	/// Returns false (and leaves the table unchanged) on invalid input / unknown / duplicate body.
	bool						RegisterBody(PhysicsSystem &inSystem, const CollisionLODRegistration &inRegistration);

	/// Remove a body's table row. The body's current shape is left untouched.
	bool						UnregisterBody(BodyID inBodyID);

	/// Remove all table rows. Body shapes are left untouched.
	void						Clear();

	/// Change the scale of a managed object (object scaling edge case). The current tier shape
	/// is re-wrapped with the new scale on the next Update, through the penetration guard when
	/// the guard is enabled.
	void						SetBodyScale(BodyID inBodyID, Vec3Arg inScale);

	/// Get the scale currently applied to a managed body. Returns false if not registered.
	bool						GetBodyScale(BodyID inBodyID, Vec3 &outScale) const;

	/// Set the reference point (e.g. camera position) for distance measurements.
	void						SetReferencePosition(RVec3Arg inPosition) { mSettings.mReferencePosition = inPosition; }
	RVec3						GetReferencePosition() const							{ return mSettings.mReferencePosition; }

	/// Install a custom distance function (e.g. distance to camera or to a player anchor).
	void						SetDistanceFunction(DistanceFunction inFunction)		{ mDistanceFunction = std::move(inFunction); }

	/// Evaluate the whole table once: refresh contact flags, classify every row with hysteresis
	/// and velocity bias, then commit guarded switches / scale refreshes. Must be called once per
	/// physics step from the main thread at a quiescent point (the automatic PhysicsSystem hook
	/// calls it at the start of PhysicsSystem::Update before bodies are locked).
	void						Update(PhysicsSystem &inSystem, float inDeltaTime);

	/// Run only the classification hot loop (contact refresh and commits are skipped). This is
	/// the measured "LOD decision" path: O(number of rows), no allocations, no queries.
	void						EvaluateTable(PhysicsSystem &inSystem, float inDeltaTime);

	/// The required object -> tier -> current shape -> switch time table.
	const Array<CollisionLODEntry> &GetTable() const							{ return mEntries; }

	/// Find a table row by body id (nullptr if not registered).
	const CollisionLODEntry *	FindEntry(BodyID inBodyID) const;

	/// Accumulated switching / guard statistics.
	const CollisionLODStats &	GetStats() const									{ return mStats; }

	/// Reset all statistics counters and evaluation timings.
	void						ResetStats()										{ mStats = CollisionLODStats(); }

	/// LOD clock in seconds, advanced by the delta time passed to Update/EvaluateTable.
	float						GetTime() const										{ return mTime; }

private:
	/// Build the shape to install for a tier: the chain shape, wrapped in ScaledShape when the
	/// entry scale is non-unit. Returns nullptr for an invalid tier.
	RefConst<Shape>				MakeInstalledShape(const CollisionLODEntry &inEntry, uint8 inTier) const;

	/// Find the table index for a BodyID using the direct BodyID-index side table, validating
	/// the sequence number stored in the row. Returns -1 when not registered.
	int32						FindEntryIndex(BodyID inBodyID) const;

	/// Ensure the BodyID-index -> table-index side table can address @p inMaxBodyIndex.
	void						EnsureIndexTable(uint32 inMaxBodyIndex);

	/// Refresh the per-row InContact flags from the previous step's contact cache.
	void						RefreshContactFlags(PhysicsSystem &inSystem);

	/// Classify one row: read body state, compute distance/speed, run the hysteresis state machine
	/// and advance the LOD clock bookkeeping.
	void						EvaluateEntry(PhysicsSystem &inSystem, CollisionLODEntry &ioEntry, float inDeltaTime);

	/// Detect an external scale change on the body's current ScaledShape and queue a refresh.
	void						DetectExternalScaleChange(const Body &inBody, CollisionLODEntry &ioEntry);

	/// Commit a pending tier switch or scale refresh for one row, applying contact policy and the
	/// penetration guard.
	void						CommitEntry(PhysicsSystem &inSystem, CollisionLODEntry &ioEntry);

	/// Narrow-phase overlap test of @p inCandidate at the pose it would have immediately after
	/// replacing the body shape (COM preservation mirrors Body::SetShapeInternal). Returns true
	/// when the candidate penetrates another body deeper than the configured tolerance.
	bool						CandidatePenetrates(PhysicsSystem &inSystem, const CollisionLODEntry &inEntry, const Shape *inCandidate) const;

	/// Conservative bounds containment test between two chain tiers in the shared local space.
	/// Returns true when @p inCoarse bounds (scaled) contain @p inFine bounds (scaled).
	bool						BoundsContain(const CollisionLODEntry &inEntry, uint8 inFineTier, uint8 inCoarseTier) const;

	CollisionLODSettings		mSettings;
	Array<CollisionLODEntry>	mEntries;

	/// Side table indexed by BodyID::GetIndex() storing the mEntries index + 1 (0 = absent).
	/// Direct indexing keeps the 10k-row hot loop and contact marking allocation/hash free.
	Array<int32>				mEntryIndexByBodyIndex;

	CollisionLODStats			mStats;
	float						mTime = 0.0f;
	DistanceFunction			mDistanceFunction;

	/// Scratch buffer for contact body ids, reused across Updates.
	Array<BodyID>				mContactBodyIDs;
};

JPH_NAMESPACE_END
