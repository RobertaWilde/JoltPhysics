// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Core/Array.h>
#include <Jolt/Core/Reference.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

JPH_NAMESPACE_BEGIN

class Body;

/// Flags describing the runtime state of a single row in the CollisionLODManager table.
enum ECollisionLODEntryFlags : uint16
{
	ECollisionLODFlagNone				= 0,

	/// The body had at least one contact manifold in the last finalized simulation step.
	ECollisionLODFlagInContact			= 1 << 0,

	/// The current coarse shape's world/local bounds do not provably contain the finer shape's bounds.
	ECollisionLODFlagNonContaining		= 1 << 1,

	/// The BodyID registered for this row no longer exists in the PhysicsSystem.
	ECollisionLODFlagBodyMissing		= 1 << 2,

	/// The classifier wants a different tier but the switch has not been committed yet
	/// (waiting for dwell, contact policy or the penetration guard).
	ECollisionLODFlagPendingSwitch		= 1 << 3,

	/// The per-entry scale was adopted from an external ScaledShape or changed through SetBodyScale.
	ECollisionLODFlagScaleManaged		= 1 << 4,
};

inline ECollisionLODEntryFlags operator | (ECollisionLODEntryFlags inLHS, ECollisionLODEntryFlags inRHS)
{
	return static_cast<ECollisionLODEntryFlags>(static_cast<uint16>(inLHS) | static_cast<uint16>(inRHS));
}

inline ECollisionLODEntryFlags & operator |= (ECollisionLODEntryFlags &ioLHS, ECollisionLODEntryFlags inRHS)
{
	ioLHS = ioLHS | inRHS;
	return ioLHS;
}

inline ECollisionLODEntryFlags operator & (ECollisionLODEntryFlags inLHS, ECollisionLODEntryFlags inRHS)
{
	return static_cast<ECollisionLODEntryFlags>(static_cast<uint16>(inLHS) & static_cast<uint16>(inRHS));
}

/// Counters for CollisionLODManager. All counters are monotonic until ResetStats() is called.
struct CollisionLODStats
{
	/// Number of Update() calls processed.
	uint64					mUpdateCount = 0;

	/// Number of table rows evaluated (entries * Update calls that ran the classification loop).
	uint64					mEvaluatedEntries = 0;

	/// Number of tier switches actually committed (shape installed on a body).
	uint64					mTierSwitches = 0;

	/// Committed switches towards a coarser (simpler) tier.
	uint64					mCoarsenSwitches = 0;

	/// Committed switches towards a finer (more detailed) tier.
	uint64					mRefineSwitches = 0;

	/// Shape reinstalls caused by an object scale change (same tier).
	uint64					mScaleRefreshes = 0;

	/// Penetration guard overlap queries executed before committing a switch.
	uint64					mGuardChecks = 0;

	/// Switch attempts vetoed because the candidate shape would overlap another body.
	uint64					mBlockedByPenetration = 0;

	/// Coarsen attempts deferred because the body is currently in contact.
	uint64					mDeferredByContact = 0;

	/// Switch attempts that were still inside the minimum dwell time (counted per evaluation).
	uint64					mDeferredByDwell = 0;

	/// Number of evaluations that found the registered body missing.
	uint64					mMissingBodyEvaluations = 0;

	/// Number of committed switches where the simplified bounds did not contain the fine bounds.
	uint64					mNonContainingSwitches = 0;

	/// Wall time in milliseconds spent in the classification hot loop of the last Update.
	float					mLastEvaluationTimeMs = 0.0f;

	/// Maximum wall time in milliseconds spent in the classification hot loop seen so far.
	float					mMaxEvaluationTimeMs = 0.0f;
};

/// Global configuration for CollisionLODManager.
///
/// Tiers are ordered from finest (tier 0, index 0 in the shape chain) to coarsest
/// (last chain shape). @p mTierDistances has one nominal boundary per transition:
/// mTierDistances[i] separates tier i from tier i + 1. Boundaries must be strictly
/// increasing and are measured in world units from the reference point (e.g. the camera).
///
/// Hysteresis makes the classifier a Schmitt trigger around every boundary:
/// - coarsening i -> i+1 requires effective distance >= mTierDistances[i] + mHysteresisDistance
/// - refining i+1 -> i requires effective distance <= mTierDistances[i] - mHysteresisDistance
/// This prevents rapid toggling when the distance jitters around a boundary.
struct CollisionLODSettings
{
	/// Nominal distance boundaries between consecutive tiers (meters). The default configures
	/// four tiers: fine < 10 m, medium < 25 m, coarse < 50 m, cull-quality beyond.
	Array<float>			mTierDistances = { 10.0f, 25.0f, 50.0f };

	/// Hysteresis margin on each side of every boundary (meters). 0 disables hysteresis.
	float					mHysteresisDistance = 1.0f;

	/// Minimum time (seconds) a body stays in a tier before another tier switch is allowed.
	/// Debounces distance/velocity noise on top of the spatial hysteresis.
	float					mMinTierDwellTime = 0.25f;

	/// Velocity influence on the classified distance: dEffective = d + |v| * mVelocityDistanceBias,
	/// clamped by mMaxVelocityDistanceBias. Fast objects are treated as farther away because
	/// motion hides geometric detail. Set to 0 to select tiers by distance only.
	float					mVelocityDistanceBias = 0.05f;

	/// Maximum velocity distance bias added by the speed term (meters).
	float					mMaxVelocityDistanceBias = 10.0f;

	/// Reference point for distance measurements (typically the camera / observer position).
	RVec3					mReferencePosition = RVec3::sZero();

	/// When true, a body that had contacts in the last simulation step is not allowed to
	/// coarsen (fine -> coarse) until the contacts are gone. Refining is always considered.
	bool					mDeferCoarsenWhileInContact = true;

	/// Run a narrow-phase overlap query for the candidate shape before every committed switch.
	/// The switch is rejected when the candidate overlaps another body deeper than
	/// mGuardPenetrationTolerance (penetration protection at switch time).
	bool					mPenetrationGuardEnabled = true;

	/// Overlap depth (meters) tolerated by the penetration guard; shallower contacts are treated
	/// as the normal solver contact skin.
	float					mGuardPenetrationTolerance = 0.01f;

	/// Refresh the per-body contact flags from the previous step's contact cache once per Update.
	/// Disable if you drive contact policy yourself or do not need the contact edge protection.
	bool					mContactScanEnabled = true;

	/// When a simplified shape's bounds do not contain the current fine shape's bounds, the
	/// penetration guard is enforced even if mPenetrationGuardEnabled is false.
	bool					mGuardNonContainingAlways = true;
};

/// Registration of one object with the LOD table.
struct CollisionLODRegistration
{
	/// Body to manage. Must already exist in the PhysicsSystem.
	BodyID					mBodyID;

	/// Ordered LOD shape chain, index 0 = finest (the shape the object uses up close) and the
	/// last entry = most simplified. All shapes are authored in the same body-local space and
	/// are scaled by mScale when installed. The array must contain at least one shape.
	Array<RefConst<Shape>>	mLODShapes;

	/// Local scale applied to every chain shape. Non-unit scales are applied by wrapping the
	/// selected chain shape in a ScaledShape, so object scaling is preserved across LOD switches.
	/// As with any ScaledShape, each chain shape must support the scale (e.g. spheres require a
	/// uniform scale; use box/convex proxies for non-uniform object scaling).
	Vec3					mScale = Vec3::sOne();

	/// Adopt the scale of the body's current shape when it is a ScaledShape at registration.
	bool					mAdoptCurrentScale = true;
};

/// Factory helpers that build simple proxy LOD shapes from the local bounding box of an existing
/// detailed shape. The proxies are centered at the local origin, which matches all built-in
/// primitives (box/sphere/capsule/cylinder) and centered convex hulls; for shapes whose geometry
/// is offset from the local origin, supply an explicitly authored chain (or a decorated proxy).
/// The helpers are meant as the coarse end of a CollisionLODRegistration chain.
namespace CollisionLODShapeFactory
{
	/// Build a sphere enclosing the local bounding box of @p inFineShape (radius = half the
	/// bounding box diagonal; valid when the bounding box is centered at the local origin).
	JPH_EXPORT RefConst<Shape>	MakeEnclosingSphere(const Shape *inFineShape);

	/// Build a box matching the local bounding box extents of @p inFineShape (centered at origin).
	JPH_EXPORT RefConst<Shape>	MakeBoundsBox(const Shape *inFineShape);

	/// Build a sphere with the radius of the largest bounding-box half extent. Smaller than the
	/// enclosing sphere for elongated objects; does not guarantee containment of the fine shape.
	JPH_EXPORT RefConst<Shape>	MakeAxisSphere(const Shape *inFineShape);
}

JPH_NAMESPACE_END
