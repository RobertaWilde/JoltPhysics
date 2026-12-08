// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Math/Real.h>
#include <Jolt/Core/StaticArray.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <Jolt/Math/Math.h>

JPH_NAMESPACE_BEGIN

class PhysicsSystem;
class Shape;

/// Why a candidate exit spot was rejected.
enum class ECharacterDismountRejectReason : uint8
{
	None = 0,				///< Candidate was accepted
	NoGroundHit,			///< The downward probe did not hit anything
	InitialOverlap,			///< The probe started inside geometry
	SurfaceTooSteep,		///< The surface normal is steeper than mMaxSlopeAngle
	BlockedBody,			///< The first hit is one of mBlockerBodyIDs (the vehicle or an occupied spot)
	InvalidPlacement,		///< The analytic placement produced a non-finite or out-of-range pose
};

/// Record of a single candidate exit spot that was evaluated.
///
/// The records form the deterministic decision trail of CharacterDismountSolver::Resolve:
/// every candidate is evaluated in a fixed order and each record stores the direction, distance,
/// the surface that was found, its slope and the resulting character pose (or the reason it was
/// rejected). The same inputs always produce the same sequence of records.
struct CharacterDismountCandidateRecord
{
	Vec3								mDirection { Vec3::sAxisX() };	///< Normalized horizontal exit direction that was probed
	float								mDistance = 0.0f;				///< Horizontal distance from the seat anchor to the probe column (m)
	RVec3								mColumnPosition { RVec3::sZero() }; ///< Candidate column point at the seat height
	BodyID								mHitBodyID;						///< Body that was hit by the probe (invalid when there was no hit)
	SubShapeID							mHitSubShapeID;					///< Sub shape that was hit
	RVec3								mGroundPosition { RVec3::sZero() }; ///< Contact point on the surface
	Vec3								mGroundNormal { Vec3::sAxisY() };	///< Surface normal oriented towards the character up
	float								mSlopeAngle = 0.0f;				///< Angle between the surface normal and mUp (radians)
	float								mPlacementOffset = 0.0f;			///< Offset along mUp from the column point to the solved character root
	RVec3								mPosition { RVec3::sZero() };	///< Solved character root (feet) position for this candidate
	bool								mAccepted = false;				///< True when this candidate is a valid walkable landing spot
	ECharacterDismountRejectReason		mRejectReason = ECharacterDismountRejectReason::NoGroundHit;
};

/// Input to CharacterDismountSolver::Resolve.
///
/// The character is modeled as an upright capsule whose shape is authored with its bottom at the
/// character origin (the same convention as CharacterVirtual, e.g. a CapsuleShape wrapped in a
/// RotatedTranslatedShape that lifts it by half the cylinder height plus the radius). mCharacterRadius
/// is the capsule radius and is used for the slope-aware placement correction.
struct CharacterDismountSettings
{
	JPH_OVERRIDE_NEW_DELETE

	static constexpr uint				cMaxDirections = 4;				///< Max number of ordered exit directions
	static constexpr uint				cMaxDistanceOffsets = 3;			///< Max extra distances tried per direction
	static constexpr uint				cMaxBlockerBodies = 8;			///< Max number of bodies that block a candidate (vehicle parts etc.)
	static constexpr uint				cMaxCandidates = cMaxDirections * cMaxDistanceOffsets;

	/// World position of the seat / mount anchor. Only its height relative to the probe matters and
	/// the candidate columns are built by offsetting this point along the exit directions.
	RVec3								mSeatPosition { RVec3(0, 1.0f, 0) };

	/// Ordered, deterministic list of preferred exit directions in world space (e.g. the vehicle's
	/// right vector followed by its left vector). Each direction is projected onto the plane
	/// perpendicular to mUp and normalized before use. The first valid candidate wins.
	StaticArray<Vec3, cMaxDirections>	mExitDirections;

	/// Base horizontal distance from mSeatPosition to a candidate column along an exit direction
	/// (typically vehicle half width + character radius + a small margin).
	float								mExitDistance = 1.3f;

	/// Extra distances added to mExitDistance for each direction when the closer column is blocked
	/// (e.g. still over the vehicle). Tried in order. An empty list is treated as a single zero offset.
	StaticArray<float, cMaxDistanceOffsets> mDistanceOffsets;

	/// Bodies that the character must not land on (the vehicle body and its parts). A probe whose
	/// first hit is one of these bodies rejects the candidate so the search moves outward/sideways.
	StaticArray<BodyID, cMaxBlockerBodies> mBlockerBodyIDs;

	/// Character up vector (must be unit length); usually Vec3::sAxisY().
	Vec3								mUp { Vec3::sAxisY() };

	/// Maximum slope angle the character can walk on (radians). Surfaces steeper than this reject
	/// the candidate.
	float								mMaxSlopeAngle = DegreesToRadians(50.0f);

	/// Extra normal clearance kept between the capsule and the surface at the solved pose (m).
	/// This is the skin that prevents the initial pose from penetrating the slope.
	float								mSkinWidth = 0.02f;

	/// Height of the probe capsule root (shape origin / feet) start above the candidate column
	/// point along mUp (m). The capsule starts this high and is swept down by mProbeLength.
	float								mProbeStartHeight = 2.5f;

	/// Downward probe length along -mUp (m). Must cover the distance from the start to the ground.
	float								mProbeLength = 5.0f;

	/// Capsule radius used by the slope correction.
	float								mCharacterRadius = 0.3f;

	/// Half height of the cylinder part of the capsule (only used to build a fallback probe shape
	/// when mCharacterShape is null).
	float								mCharacterCylinderHalfHeight = 0.55f;

	/// The character shape used for the probe cast. Usually the same bottom-at-origin capsule shape
	/// that is configured on the CharacterVirtual. Non-owning: it must outlive the Resolve call.
	/// When null a default capsule is created from mCharacterRadius / mCharacterCylinderHalfHeight.
	const Shape *						mCharacterShape = nullptr;

	/// Current velocity of the character / vehicle at the dismount instant (m/s). It is converted
	/// into a safe outgoing velocity by removing the component that points into the landing surface.
	Vec3								mIncomingVelocity { Vec3::sZero() };

	/// When true, the outgoing velocity has its negative surface-normal component removed so the
	/// character is not driven into the ground on the first frame.
	bool								mRemoveIntoGroundVelocity = true;

	/// When > 0, the outgoing velocity magnitude is clamped to this value (m/s). 0 disables clamping.
	float								mMaxOutgoingSpeed = 0.0f;
};

/// Result of CharacterDismountSolver::Resolve.
struct CharacterDismountResult
{
	JPH_OVERRIDE_NEW_DELETE

	/// True when at least one candidate was a valid walkable landing spot.
	bool								mSucceeded = false;

	/// Index into mCandidates of the accepted candidate (invalid when mSucceeded is false).
	uint								mAcceptedCandidate = 0;

	/// Body ID of the accepted landing surface.
	BodyID								mGroundBodyID;

	/// Character root (feet) world position to hand to CharacterVirtual::SetPosition / the body interface.
	RVec3								mPosition { RVec3::sZero() };

	/// Safe outgoing velocity for the character after the dismount.
	Vec3								mVelocity { Vec3::sZero() };

	/// Contact point on the accepted surface.
	RVec3								mGroundPosition { RVec3::sZero() };

	/// Normal of the accepted surface, oriented towards the character up.
	Vec3								mGroundNormal { Vec3::sAxisY() };

	/// Slope angle of the accepted surface in radians.
	float								mSlopeAngle = 0.0f;

	/// Requested skin clearance at the accepted pose (m).
	float								mClearance = 0.0f;

	/// Deterministic decision trail, in evaluation order.
	StaticArray<CharacterDismountCandidateRecord, CharacterDismountSettings::cMaxCandidates> mCandidates;
};

/// Finds a safe, walkable landing pose for a character leaving a vehicle (or any moving platform).
///
/// The solver is a pure query-driven decision: for each candidate exit column it performs a
/// single downward capsule shape cast along the character up axis. The cast returns the exact
/// contact normal and surface point, and the upright capsule is then placed with an analytic
/// slope-aware correction. On a slope a naive vertical placement (feet at the raw probe hit
/// point) makes the capsule intersect the surface by r * (1 - cos(slope angle)); the physics
/// depenetration then resolves that penetration with a pop (the reported "bounce into the air"
/// / "stuck in the ground" failure). The correction places the capsule on the contact plane
/// with a small skin, so no depenetration impulse is generated.
///
/// The candidate order is fixed, there is no randomness and no iteration over unordered containers,
/// so repeated calls with the same inputs return bit-identical results (no drift across repeated
/// mount/dismount cycles). The success path performs exactly one capsule cast plus cheap
/// arithmetic and record bookkeeping, keeping the decision cost within a small factor of a
/// single naive downward capsule check.
class JPH_EXPORT CharacterDismountSolver
{
public:
	JPH_OVERRIDE_NEW_DELETE

	/// Construct the solver bound to a physics system. The system is only used for collision queries.
	explicit							CharacterDismountSolver(PhysicsSystem &inSystem) : mSystem(inSystem) { }

	/// Evaluate all candidates and return the first valid landing spot.
	///
	/// @param inSettings Description of the seat anchor, exit directions, character capsule and limits.
	/// @param inBroadPhaseLayerFilter Broad phase layer filter for the probe cast (default: accept all).
	/// @param inObjectLayerFilter Object layer filter for the probe cast (default: accept all).
	/// @param inBodyFilter Body filter for the probe cast (default: accept all).
	CharacterDismountResult				Resolve(const CharacterDismountSettings &inSettings,
												 const BroadPhaseLayerFilter &inBroadPhaseLayerFilter = BroadPhaseLayerFilter(),
												 const ObjectLayerFilter &inObjectLayerFilter = ObjectLayerFilter(),
												 const BodyFilter &inBodyFilter = BodyFilter()) const;

private:
	PhysicsSystem &						mSystem;
};

JPH_NAMESPACE_END
