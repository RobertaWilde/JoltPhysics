// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/LOD/CollisionLODManager.h>

#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Body/MotionProperties.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollector.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Geometry/AABox.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <chrono>
#include <cmath>
JPH_SUPPRESS_WARNINGS_STD_END

JPH_NAMESPACE_BEGIN

namespace
{

/// Collector that reports blocked when any hit penetrates deeper than the tolerance.
class PenetrationGuardCollector final : public CollideShapeCollector
{
public:
	explicit					PenetrationGuardCollector(float inPenetrationTolerance) : mPenetrationTolerance(inPenetrationTolerance) { }

	virtual void				AddHit(const CollideShapeResult &inResult) override
	{
		if (inResult.mPenetrationDepth > mPenetrationTolerance)
		{
			mBlocked = true;
			ForceEarlyOut();
		}
	}

	bool						mBlocked = false;

private:
	float						mPenetrationTolerance;
};

bool							Vec3IsOne(Vec3Arg inV)
{
	return abs(inV.GetX() - 1.0f) < 1.0e-6f
		&& abs(inV.GetY() - 1.0f) < 1.0e-6f
		&& abs(inV.GetZ() - 1.0f) < 1.0e-6f;
}

bool							Vec3Equal(Vec3Arg inA, Vec3Arg inB, float inEpsilon = 1.0e-5f)
{
	return abs(inA.GetX() - inB.GetX()) <= inEpsilon
		&& abs(inA.GetY() - inB.GetY()) <= inEpsilon
		&& abs(inA.GetZ() - inB.GetZ()) <= inEpsilon;
}

} // unnamed namespace

namespace CollisionLODShapeFactory
{

RefConst<Shape>					MakeEnclosingSphere(const Shape *inFineShape)
{
	JPH_ASSERT(inFineShape != nullptr);
	AABox bounds = inFineShape->GetLocalBounds();
	Vec3 center = bounds.GetCenter();
	float radius = (bounds.mMax - center).Length();
	return new SphereShape(max(radius, 1.0e-4f));
}

RefConst<Shape>					MakeBoundsBox(const Shape *inFineShape)
{
	JPH_ASSERT(inFineShape != nullptr);
	AABox bounds = inFineShape->GetLocalBounds();
	return new BoxShape(bounds.GetExtent() * 0.5f);
}

RefConst<Shape>					MakeAxisSphere(const Shape *inFineShape)
{
	JPH_ASSERT(inFineShape != nullptr);
	AABox bounds = inFineShape->GetLocalBounds();
	Vec3 extent = bounds.GetExtent() * 0.5f;
	return new SphereShape(max(extent.ReduceMax(), 1.0e-4f));
}

} // namespace CollisionLODShapeFactory

bool CollisionLODManager::RegisterBody(PhysicsSystem &inSystem, const CollisionLODRegistration &inRegistration)
{
	// Validate the registration.
	if (inRegistration.mBodyID.IsInvalid() || inRegistration.mLODShapes.empty())
		return false;

	for (const RefConst<Shape> &shape : inRegistration.mLODShapes)
		if (shape == nullptr)
			return false;

	// The body must exist.
	Body *body = inSystem.GetBodyManager().TryGetBody(inRegistration.mBodyID);
	if (body == nullptr)
		return false;

	// Reject duplicate registration.
	if (FindEntryIndex(inRegistration.mBodyID) >= 0)
		return false;

	EnsureIndexTable(inSystem.GetMaxBodies());

	CollisionLODEntry entry;
	entry.mBodyID = inRegistration.mBodyID;
	entry.mLODShapes = inRegistration.mLODShapes;
	entry.mScale = inRegistration.mScale;
	entry.mPendingScale = inRegistration.mScale;

	// Adopt the scale of an existing ScaledShape so a scaled object keeps its scale.
	if (inRegistration.mAdoptCurrentScale)
	{
		const Shape *current = body->GetShape();
		if (current->GetSubType() == EShapeSubType::Scaled)
		{
			const ScaledShape *scaled = static_cast<const ScaledShape *>(current);
			entry.mScale = scaled->GetScale();
			entry.mPendingScale = entry.mScale;
			entry.mFlags |= ECollisionLODFlagScaleManaged;
		}
	}

	// Install the finest chain shape (with scale) so the table's current shape is the live shape.
	RefConst<Shape> initial_shape = MakeInstalledShape(entry, 0);
	if (initial_shape == nullptr)
		return false;

	entry.mCurrentShape = initial_shape;
	entry.mDistanceTier = 0;
	entry.mDesiredTier = 0;
	entry.mSwitchTime = mTime;
	entry.mLastTierSwitchTime = -1.0e30f;

	uint32 body_index = inRegistration.mBodyID.GetIndex();
	int32 entry_index = static_cast<int32>(mEntries.size());
	mEntries.push_back(std::move(entry));
	mEntryIndexByBodyIndex[body_index] = entry_index + 1;

	// Normalize the body shape through the locking interface (no-op when it already matches).
	inSystem.GetBodyInterface().SetShape(inRegistration.mBodyID, initial_shape, true, EActivation::DontActivate);

	return true;
}

bool CollisionLODManager::UnregisterBody(BodyID inBodyID)
{
	int32 index = FindEntryIndex(inBodyID);
	if (index < 0)
		return false;

	uint32 body_index = inBodyID.GetIndex();

	// Swap-remove the row and fix the side table mapping of the moved row.
	int32 last = static_cast<int32>(mEntries.size()) - 1;
	if (index != last)
	{
		mEntries[index] = std::move(mEntries[last]);
		uint32 moved_index = mEntries[index].mBodyID.GetIndex();
		if (moved_index < mEntryIndexByBodyIndex.size())
			mEntryIndexByBodyIndex[moved_index] = index + 1;
	}
	mEntries.pop_back();

	if (body_index < mEntryIndexByBodyIndex.size())
		mEntryIndexByBodyIndex[body_index] = 0;

	return true;
}

void CollisionLODManager::Clear()
{
	mEntries.clear();
	mEntryIndexByBodyIndex.clear();
	mContactBodyIDs.clear();
}

void CollisionLODManager::SetBodyScale(BodyID inBodyID, Vec3Arg inScale)
{
	int32 index = FindEntryIndex(inBodyID);
	if (index < 0)
		return;

	CollisionLODEntry &entry = mEntries[index];
	entry.mPendingScale = inScale;
	entry.mScaleDirty = !Vec3Equal(entry.mScale, inScale);
	entry.mFlags |= ECollisionLODFlagScaleManaged;
}

bool CollisionLODManager::GetBodyScale(BodyID inBodyID, Vec3 &outScale) const
{
	int32 index = FindEntryIndex(inBodyID);
	if (index < 0)
		return false;

	outScale = mEntries[index].mScale;
	return true;
}

RefConst<Shape> CollisionLODManager::MakeInstalledShape(const CollisionLODEntry &inEntry, uint8 inTier) const
{
	if (inTier >= inEntry.mLODShapes.size())
		return nullptr;

	const Shape *base = inEntry.mLODShapes[inTier];
	if (base == nullptr)
		return nullptr;

	if (Vec3IsOne(inEntry.mScale))
		return RefConst<Shape>(base);

	return new ScaledShape(base, inEntry.mScale);
}

int CollisionLODManager::FindEntryIndex(BodyID inBodyID) const
{
	uint32 body_index = inBodyID.GetIndex();
	if (body_index >= mEntryIndexByBodyIndex.size())
		return -1;

	int stored = mEntryIndexByBodyIndex[body_index];
	if (stored == 0)
		return -1;

	int index = stored - 1;
	if (index < 0 || static_cast<uint32>(index) >= mEntries.size())
		return -1;

	// Validate the sequence number so a recycled BodyID cannot alias a stale row.
	if (mEntries[index].mBodyID != inBodyID)
		return -1;

	return index;
}

const CollisionLODEntry *CollisionLODManager::FindEntry(BodyID inBodyID) const
{
	int index = FindEntryIndex(inBodyID);
	return index >= 0 ? &mEntries[index] : nullptr;
}

void CollisionLODManager::EnsureIndexTable(uint32 inMaxBodyIndex)
{
	uint32 required = inMaxBodyIndex + 1;
	if (mEntryIndexByBodyIndex.size() < required)
		mEntryIndexByBodyIndex.resize(required, 0);
}

void CollisionLODManager::RefreshContactFlags(PhysicsSystem &inSystem)
{
	// Clear the previous step's flags first.
	for (CollisionLODEntry &entry : mEntries)
		entry.mFlags &= static_cast<uint16>(~ECollisionLODFlagInContact);

	if (!mSettings.mContactScanEnabled || mEntries.empty())
		return;

	// One pass over the finalized contact cache; O(number of contact body pairs).
	mContactBodyIDs.clear();
	inSystem.GetContactingBodyIDs(mContactBodyIDs);

	for (BodyID id : mContactBodyIDs)
	{
		int index = FindEntryIndex(id);
		if (index >= 0)
			mEntries[index].mFlags |= ECollisionLODFlagInContact;
	}
}

void CollisionLODManager::EvaluateTable(PhysicsSystem &inSystem, float inDeltaTime)
{
	JPH_PROFILE_FUNCTION();

	mTime += max(0.0f, inDeltaTime);

	// Time only the contiguous classification scan: this is the 10k-objects <= 1 ms gate.
	auto start = std::chrono::steady_clock::now();

	for (CollisionLODEntry &entry : mEntries)
		EvaluateEntry(inSystem, entry, inDeltaTime);

	auto end = std::chrono::steady_clock::now();
	float elapsed_ms = std::chrono::duration<float, std::milli>(end - start).count();
	mStats.mLastEvaluationTimeMs = elapsed_ms;
	mStats.mMaxEvaluationTimeMs = max(mStats.mMaxEvaluationTimeMs, elapsed_ms);
	mStats.mEvaluatedEntries += mEntries.size();
}

void CollisionLODManager::EvaluateEntry(PhysicsSystem &inSystem, CollisionLODEntry &ioEntry, float inDeltaTime)
{
	Body *body = inSystem.GetBodyManager().TryGetBody(ioEntry.mBodyID);
	if (body == nullptr)
	{
		ioEntry.mFlags |= ECollisionLODFlagBodyMissing;
		mStats.mMissingBodyEvaluations++;
		return;
	}
	ioEntry.mFlags &= static_cast<uint16>(~ECollisionLODFlagBodyMissing);

	// Detect external scaling (e.g. the game replaced the shape with a ScaledShape).
	DetectExternalScaleChange(*body, ioEntry);

	// Distance to the reference point (camera / observer).
	float distance;
	if (mDistanceFunction != nullptr)
	{
		distance = mDistanceFunction(*body);
	}
	else
	{
		RVec3 com = body->GetCenterOfMassPosition();
		distance = static_cast<float>((com - mSettings.mReferencePosition).Length());
	}
	ioEntry.mDistance = max(0.0f, distance);

	// Velocity bias: fast objects may use a coarser shape (motion hides detail).
	float speed = 0.0f;
	if (const MotionProperties *motion = body->GetMotionPropertiesUnchecked())
		speed = motion->GetLinearVelocity().Length();
	ioEntry.mSpeed = speed;

	float bias = min(speed * mSettings.mVelocityDistanceBias, mSettings.mMaxVelocityDistanceBias);
	float effective_distance = max(0.0f, ioEntry.mDistance + bias);
	ioEntry.mEffectiveDistance = effective_distance;

	uint8 max_tier = static_cast<uint8>(ioEntry.mLODShapes.size() - 1);
	uint8 desired = ioEntry.mDistanceTier;
	const Array<float> &boundaries = mSettings.mTierDistances;
	float hysteresis = max(0.0f, mSettings.mHysteresisDistance);

	// Hysteresis state machine driven from the currently committed tier. The asymmetric
	// thresholds mean a distance jitter inside the dead band around a boundary cannot move
	// the tier: coarsening needs the upper threshold, refining needs the lower one.
	{
		// Coarsen: cross boundaries upwards only beyond the upper hysteresis threshold.
		uint8 tier = ioEntry.mDistanceTier;
		while (tier < max_tier && tier < static_cast<uint8>(boundaries.size()))
		{
			float threshold = boundaries[tier] + hysteresis;
			if (effective_distance >= threshold)
				++tier;
			else
				break;
		}
		desired = tier;

		// Refine: cross boundaries downwards only below the lower hysteresis threshold.
		if (desired == ioEntry.mDistanceTier)
		{
			tier = ioEntry.mDistanceTier;
			while (tier > 0)
			{
				uint8 boundary_index = static_cast<uint8>(tier - 1);
				if (boundary_index >= boundaries.size())
					break;
				float threshold = boundaries[boundary_index] - hysteresis;
				if (effective_distance <= threshold)
					--tier;
				else
					break;
			}
			desired = tier;
		}
	}

	ioEntry.mDesiredTier = desired;

	// Pending flag for inspection / statistics.
	if (desired != ioEntry.mDistanceTier)
		ioEntry.mFlags |= ECollisionLODFlagPendingSwitch;
	else
		ioEntry.mFlags &= static_cast<uint16>(~ECollisionLODFlagPendingSwitch);

	(void)inDeltaTime; // Time is advanced by EvaluateTable/Update; dt is accepted for future per-step use.
}

void CollisionLODManager::DetectExternalScaleChange(const Body &inBody, CollisionLODEntry &ioEntry)
{
	const Shape *current = inBody.GetShape();
	if (current == nullptr || current->GetSubType() != EShapeSubType::Scaled)
		return;

	const ScaledShape *scaled = static_cast<const ScaledShape *>(current);
	Vec3 external_scale = scaled->GetScale();

	// Only adopt when the wrapped inner shape is the chain shape of the current tier, i.e. the
	// scaling was applied to the LOD shape we manage. Nested/arbitrary user shapes are left alone.
	const Shape *expected_base = ioEntry.mLODShapes[ioEntry.mDistanceTier].GetPtr();
	if (scaled->GetInnerShape() != expected_base)
		return;

	if (!Vec3Equal(ioEntry.mScale, external_scale))
	{
		ioEntry.mScale = external_scale;
		ioEntry.mPendingScale = external_scale;
		ioEntry.mScaleDirty = false; // The body already carries the requested scale.
		ioEntry.mFlags |= ECollisionLODFlagScaleManaged;

		// Keep the required table columns truthful: the body now carries the external shape.
		ioEntry.mCurrentShape = inBody.GetShape();
		ioEntry.mSwitchTime = mTime;
	}
}

bool CollisionLODManager::BoundsContain(const CollisionLODEntry &inEntry, uint8 inFineTier, uint8 inCoarseTier) const
{
	if (inFineTier >= inEntry.mLODShapes.size() || inCoarseTier >= inEntry.mLODShapes.size())
		return false;

	AABox fine_bounds = inEntry.mLODShapes[inFineTier]->GetLocalBounds().Scaled(inEntry.mScale);
	AABox coarse_bounds = inEntry.mLODShapes[inCoarseTier]->GetLocalBounds().Scaled(inEntry.mScale);

	// Small epsilon to avoid flagging floating point rounding as non-containment.
	AABox padded = coarse_bounds;
	padded.mMin -= Vec3::sReplicate(1.0e-4f);
	padded.mMax += Vec3::sReplicate(1.0e-4f);
	return padded.Contains(fine_bounds);
}

bool CollisionLODManager::CandidatePenetrates(PhysicsSystem &inSystem, const CollisionLODEntry &inEntry, const Shape *inCandidate) const
{
	Body *body = inSystem.GetBodyManager().TryGetBody(inEntry.mBodyID);
	if (body == nullptr)
	{
		// Cannot verify; fail safe by treating the candidate as blocked.
		return true;
	}

	// Compute the candidate pose exactly as Body::SetShapeInternal would after the swap: the body
	// keeps the shape-origin world position fixed and shifts the center-of-mass position by the
	// COM difference between the old and new installed shapes.
	Vec3 old_com = inEntry.mCurrentShape != nullptr ? inEntry.mCurrentShape->GetCenterOfMass() : body->GetShape()->GetCenterOfMass();
	Vec3 new_com = inCandidate->GetCenterOfMass();
	RVec3 new_com_world = body->GetCenterOfMassPosition() + body->GetRotation() * (new_com - old_com);
	RMat44 candidate_transform = RMat44::sRotationTranslation(body->GetRotation(), new_com_world);

	CollideShapeSettings settings;
	settings.mMaxSeparationDistance = 0.0f;
	settings.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;

	PenetrationGuardCollector collector(mSettings.mGuardPenetrationTolerance);
	IgnoreSingleBodyFilter self_filter(inEntry.mBodyID);

	// Base offset near the candidate keeps float precision high far from the origin.
	RVec3 base_offset = candidate_transform.GetTranslation();

	inSystem.GetNarrowPhaseQuery().CollideShape(
		inCandidate,
		Vec3::sOne(),
		candidate_transform,
		settings,
		base_offset,
		collector,
		BroadPhaseLayerFilter(),
		ObjectLayerFilter(),
		self_filter);

	return collector.mBlocked;
}

void CollisionLODManager::CommitEntry(PhysicsSystem &inSystem, CollisionLODEntry &ioEntry)
{
	// Scale refresh first (same tier).
	if (ioEntry.mScaleDirty)
	{
		ioEntry.mScale = ioEntry.mPendingScale;
		RefConst<Shape> scaled_shape = MakeInstalledShape(ioEntry, ioEntry.mDistanceTier);
		if (scaled_shape == nullptr)
		{
			ioEntry.mScaleDirty = false;
			return;
		}

		bool guard_needed = mSettings.mPenetrationGuardEnabled;
		if (guard_needed && CandidatePenetrates(inSystem, ioEntry, scaled_shape))
		{
			mStats.mBlockedByPenetration++;
			// Revert to the scale of the shape currently installed on the body.
			if (ioEntry.mCurrentShape != nullptr && ioEntry.mCurrentShape->GetSubType() == EShapeSubType::Scaled)
				ioEntry.mScale = static_cast<const ScaledShape *>(ioEntry.mCurrentShape.GetPtr())->GetScale();
			else
				ioEntry.mScale = Vec3::sOne();
			ioEntry.mPendingScale = ioEntry.mScale;
			ioEntry.mScaleDirty = false;
			return;
		}

		inSystem.GetBodyInterface().SetShape(ioEntry.mBodyID, scaled_shape, true, EActivation::DontActivate);
		ioEntry.mCurrentShape = scaled_shape;
		ioEntry.mSwitchTime = mTime;
		ioEntry.mScaleDirty = false;
		mStats.mScaleRefreshes++;
		return;
	}

	if (ioEntry.mDesiredTier == ioEntry.mDistanceTier)
		return;

	uint8 target_tier = ioEntry.mDesiredTier;
	bool coarsening = target_tier > ioEntry.mDistanceTier;

	// Minimum dwell debounce.
	if (mTime - ioEntry.mLastTierSwitchTime < mSettings.mMinTierDwellTime)
	{
		mStats.mDeferredByDwell++;
		return;
	}

	// Contact protection: never coarsen a body that is currently in contact (its contact manifold
	// would be invalidated / the simplified proxy could change the contact surface). Refining is
	// allowed because it restores detail.
	if (coarsening && mSettings.mDeferCoarsenWhileInContact && (ioEntry.mFlags & ECollisionLODFlagInContact) != 0)
	{
		mStats.mDeferredByContact++;
		return;
	}

	RefConst<Shape> candidate = MakeInstalledShape(ioEntry, target_tier);
	if (candidate == nullptr)
		return;

	// Containment analysis: explicitly detect the "simplified shape cannot enclose the fine shape"
	// case instead of assuming a bounding proxy is a superset.
	bool contained = BoundsContain(ioEntry, ioEntry.mDistanceTier, target_tier);
	if (contained)
		ioEntry.mFlags &= static_cast<uint16>(~ECollisionLODFlagNonContaining);
	else
		ioEntry.mFlags |= ECollisionLODFlagNonContaining;

	// Penetration protection at switch time. The guard is mandatory for non-containing proxies.
	bool guard_enabled = mSettings.mPenetrationGuardEnabled || (mSettings.mGuardNonContainingAlways && !contained);
	if (guard_enabled)
	{
		mStats.mGuardChecks++;
		if (CandidatePenetrates(inSystem, ioEntry, candidate))
		{
			mStats.mBlockedByPenetration++;
			return;
		}
	}

	// Commit the switch.
	inSystem.GetBodyInterface().SetShape(ioEntry.mBodyID, candidate, true, EActivation::DontActivate);

	ioEntry.mCurrentShape = candidate;
	ioEntry.mDistanceTier = target_tier;
	ioEntry.mDesiredTier = target_tier;
	ioEntry.mSwitchTime = mTime;
	ioEntry.mLastTierSwitchTime = mTime;
	ioEntry.mSwitchCount++;
	ioEntry.mFlags &= static_cast<uint16>(~ECollisionLODFlagPendingSwitch);

	mStats.mTierSwitches++;
	if (coarsening)
	{
		mStats.mCoarsenSwitches++;
		if (!contained)
			mStats.mNonContainingSwitches++;
	}
	else
	{
		mStats.mRefineSwitches++;
	}
}

void CollisionLODManager::Update(PhysicsSystem &inSystem, float inDeltaTime)
{
	JPH_PROFILE_FUNCTION();

	mStats.mUpdateCount++;

	RefreshContactFlags(inSystem);
	EvaluateTable(inSystem, inDeltaTime);

	// Commit in a separate pass so all rows see the same classification snapshot.
	for (CollisionLODEntry &entry : mEntries)
		CommitEntry(inSystem, entry);
}

JPH_NAMESPACE_END
