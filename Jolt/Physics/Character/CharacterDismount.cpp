// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Physics/Character/CharacterDismount.h>

#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>

#include <cmath>

JPH_NAMESPACE_BEGIN

namespace
{

// Convert a world position to the float vector math used by the analytic placement.
// In a single precision build RVec3 is Vec3 so this is a copy; in double precision it rounds.
inline Vec3 sToVec3(RVec3Arg inValue)
{
	return static_cast<Vec3>(inValue);
}

bool sIsBlocker(const CharacterDismountSettings &inSettings, BodyID inBodyID)
{
	for (const BodyID &blocker : inSettings.mBlockerBodyIDs)
		if (blocker == inBodyID)
			return true;
	return false;
}

} // namespace

CharacterDismountResult CharacterDismountSolver::Resolve(const CharacterDismountSettings &inSettings,
														const BroadPhaseLayerFilter &inBroadPhaseLayerFilter,
														const ObjectLayerFilter &inObjectLayerFilter,
														const BodyFilter &inBodyFilter) const
{
	CharacterDismountResult result;

	// Normalize the up vector so all angle and projection math is well defined.
	Vec3 up = inSettings.mUp;
	if (!up.IsNormalized())
		up = up.NormalizedOr(Vec3::sAxisY());

	const float cos_max_slope = Cos(inSettings.mMaxSlopeAngle);
	const float skin = max(0.0f, inSettings.mSkinWidth);
	const float radius = max(0.0f, inSettings.mCharacterRadius);

	// The probe shape is the character capsule when the caller provided it; otherwise build a
	// default capsule. The fallback shape is kept alive for the duration of this call.
	RefConst<CapsuleShape> fallback_shape;
	const Shape *probe_shape = inSettings.mCharacterShape;
	if (probe_shape == nullptr)
	{
		fallback_shape = new CapsuleShape(max(0.0f, inSettings.mCharacterCylinderHalfHeight), radius);
		probe_shape = fallback_shape.GetPtr();
	}

	// Orient the capsule axis (shape local Y) along the character up.
	Quat probe_rotation = Quat::sFromTo(Vec3::sAxisY(), up);

	// Directions are stored in a fixed order. When the caller did not provide any, use +X so the
	// solver still has a well defined single candidate.
	StaticArray<Vec3, CharacterDismountSettings::cMaxDirections> directions;
	for (const Vec3 &direction : inSettings.mExitDirections)
		directions.push_back(direction);
	if (directions.empty())
		directions.push_back(Vec3::sAxisX());

	// Distance offsets default to a single zero offset when the list is empty.
	StaticArray<float, CharacterDismountSettings::cMaxDistanceOffsets> distance_offsets;
	for (float offset : inSettings.mDistanceOffsets)
		distance_offsets.push_back(offset);
	if (distance_offsets.empty())
		distance_offsets.push_back(0.0f);

	ShapeCastSettings cast_settings;
	cast_settings.SetBackFaceMode(EBackFaceMode::CollideWithBackFaces);
	cast_settings.mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
	cast_settings.mUseShrunkenShapeAndConvexRadius = true;

	for (const Vec3 &raw_direction : directions)
	{
		// Project the exit hint onto the plane perpendicular to up so the candidate column is
		// purely horizontal relative to the character frame.
		Vec3 direction = raw_direction - up * raw_direction.Dot(up);
		if (direction.LengthSq() < 1.0e-10f)
		{
			Vec3 fallback = Vec3::sAxisX() - up * Vec3::sAxisX().Dot(up);
			if (fallback.LengthSq() < 1.0e-10f)
				fallback = Vec3::sAxisZ() - up * Vec3::sAxisZ().Dot(up);
			direction = fallback.Normalized();
		}
		else
		{
			direction = direction.Normalized();
		}

		for (float distance_offset : distance_offsets)
		{
			const float distance = inSettings.mExitDistance + distance_offset;
			if (distance < 0.0f)
				continue;

			CharacterDismountCandidateRecord record;
			record.mDirection = direction;
			record.mDistance = distance;

			// Candidate column point at the seat height.
			Vec3 column_vec = sToVec3(inSettings.mSeatPosition) + direction * distance;
			RVec3 column = RVec3(column_vec);
			record.mColumnPosition = column;

			// Start the capsule with its root (shape origin, which is the feet for the standard
			// bottom-at-origin character shape) mProbeStartHeight above the column point and sweep
			// it down along -up by mProbeLength.
			Vec3 start_root_vec = column_vec + up * inSettings.mProbeStartHeight;
			RMat44 start_world_transform = RMat44::sRotationTranslation(probe_rotation, RVec3(start_root_vec));
			Vec3 cast_direction = -up * inSettings.mProbeLength;
			RShapeCast shape_cast = RShapeCast::sFromWorldTransform(probe_shape, Vec3::sOne(), start_world_transform, cast_direction);

			ClosestHitCollisionCollector<CastShapeCollector> collector;
			mSystem.GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3::sZero(), collector,
													 inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter);

			if (!collector.HadHit())
			{
				record.mRejectReason = ECharacterDismountRejectReason::NoGroundHit;
				result.mCandidates.push_back(record);
				continue;
			}

			const ShapeCastResult &hit = collector.mHit;
			record.mHitBodyID = hit.mBodyID2;
			record.mHitSubShapeID = hit.mSubShapeID2;

			// Fraction == 0 means the capsule starts intersecting geometry.
			if (hit.mFraction <= 0.0f)
			{
				record.mRejectReason = ECharacterDismountRejectReason::InitialOverlap;
				result.mCandidates.push_back(record);
				continue;
			}

			// Contact point and normal on the hit surface (base offset is zero so these are world space).
			Vec3 ground_vec = hit.mContactPointOn2;
			RVec3 ground = RVec3(ground_vec);
			record.mGroundPosition = ground;

			Vec3 normal = -hit.mPenetrationAxis.NormalizedOr(Vec3::sZero());
			if (normal.IsNearZero())
				normal = up;
			if (normal.Dot(up) < 0.0f)
				normal = -normal;
			record.mGroundNormal = normal;

			float cos_slope = Clamp(normal.Dot(up), -1.0f, 1.0f);
			float slope_angle = std::acos(cos_slope);
			record.mSlopeAngle = slope_angle;

			// Landing on the vehicle itself or another registered blocker is not a dismount spot.
			if (sIsBlocker(inSettings, hit.mBodyID2))
			{
				record.mRejectReason = ECharacterDismountRejectReason::BlockedBody;
				result.mCandidates.push_back(record);
				continue;
			}

			// Walkability check against the character's maximum slope angle.
			if (cos_slope < cos_max_slope)
			{
				record.mRejectReason = ECharacterDismountRejectReason::SurfaceTooSteep;
				result.mCandidates.push_back(record);
				continue;
			}

			// Slope-aware placement.
			//
			// The character shape is authored with its bottom at the root origin and its lower
			// sphere center at root + up * radius. For the contact plane through R with normal n,
			// exact capsule contact plus skin clearance g requires:
			//     n . (F + up * r - R) = r + g
			// With F constrained to the candidate column F = Q + up * delta this gives:
			//     delta = (r * (1 - n.up) + g - n . (Q - R)) / (n . up)
			// Placing the root at the raw probe contact (delta chosen to reach R) leaves the
			// capsule intersecting the slope by r * (1 - cos(angle)); physics depenetration then
			// pops the character out, which is the reported bounce / ground-stuck failure.
			float numerator = radius * (1.0f - cos_slope) + skin - normal.Dot(column_vec - ground_vec);
			float delta = numerator / cos_slope;

			Vec3 position_vec = column_vec + up * delta;
			if (!std::isfinite(delta) || !std::isfinite(position_vec.GetX()) || !std::isfinite(position_vec.GetY()) || !std::isfinite(position_vec.GetZ())
				|| delta < -inSettings.mProbeLength - inSettings.mProbeStartHeight || delta > inSettings.mProbeStartHeight + radius * 4.0f + 1.0f)
			{
				record.mRejectReason = ECharacterDismountRejectReason::InvalidPlacement;
				result.mCandidates.push_back(record);
				continue;
			}

			RVec3 position = RVec3(position_vec);
			record.mPlacementOffset = delta;
			record.mPosition = position;
			record.mAccepted = true;
			record.mRejectReason = ECharacterDismountRejectReason::None;

			result.mCandidates.push_back(record);
			result.mSucceeded = true;
			result.mAcceptedCandidate = result.mCandidates.size() - 1;
			result.mGroundBodyID = hit.mBodyID2;
			result.mPosition = position;
			result.mGroundPosition = ground;
			result.mGroundNormal = normal;
			result.mSlopeAngle = slope_angle;
			result.mClearance = skin;

			// Convert the inherited vehicle/character velocity into a safe outgoing velocity:
			// remove the component pointing into the surface so the first physics frame cannot
			// drive the capsule into the slope and trigger a depenetration pop.
			Vec3 safe_velocity = inSettings.mIncomingVelocity;
			if (inSettings.mRemoveIntoGroundVelocity)
			{
				float normal_speed = safe_velocity.Dot(normal);
				if (normal_speed < 0.0f)
					safe_velocity -= normal * normal_speed;
			}
			if (inSettings.mMaxOutgoingSpeed > 0.0f)
			{
				float speed = safe_velocity.Length();
				if (speed > inSettings.mMaxOutgoingSpeed)
					safe_velocity *= inSettings.mMaxOutgoingSpeed / speed;
			}
			result.mVelocity = safe_velocity;

			return result;
		}
	}

	return result;
}

JPH_NAMESPACE_END
