// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>

JPH_NAMESPACE_BEGIN

class StateRecorder;

/// Result of a rest determination.
enum class ERestDecision : uint8
{
	Moving,						///< The character is moving (or cannot be proven to be at rest)
	Resting,					///< The character is supported and is at rest
	Invalid,					///< The input contained non-finite values; the rest anchor was cleared
};

/// Reason for a rest decision. Every decision stores one reason so callers can explain why a
/// character was kept in place, allowed to move, or why the input was rejected.
enum class ERestReason : uint8
{
	None,						///< No decision was made
	RestingOnWalkableGround,	///< Supported by walkable ground with no intentional motion
	InvalidInput,				///< A velocity, position, friction, mass or delta time contained NaN/INF
	NotSupported,				///< The character has no supporting contact
	GroundNormalInvalid,		///< The supporting normal is degenerate
	SlopeTooSteep,				///< The supporting surface is steeper than the configured limit
	UserIntent,					///< The caller asked for movement (walking, jumping, ...)
	ExternalImpulse,			///< An external impulse would visibly move the character
	AngularMotion,				///< Angular velocity is above the rest tolerance
	ResidualMotion,				///< The character still moves relative to the ground after removing gravity and input
	InsufficientFriction,		///< Static friction is too low to hold the character on the slope
	AnchorDeviation,			///< The character moved away from the rest anchor by more than the allowed tolerance
	GroundChanged,				///< The supporting body or normal changed significantly
	PenetrationRecovery,		///< Active contacts still require penetration recovery
};

/// Configuration for CharacterRestDetector.
///
/// The detector is a small, allocation-free O(1) decision. It does not perform collision queries;
/// the caller supplies the already determined support state. This makes it usable directly from
/// any physics step and keeps its cost well below character collision and movement.
struct CharacterRestSettings
{
	JPH_OVERRIDE_NEW_DELETE

	/// Relative speed below which the character is considered stationary. The residual velocity is
	/// measured after removing ground velocity, gravity velocity and caller supplied input velocity.
	float						mVelocityTolerance = 0.02f;

	/// Angular speed below which a character is considered stationary (rad/s).
	float						mAngularVelocityTolerance = 0.05f;

	/// An impulse whose equivalent center-of-mass velocity exceeds this value wakes the character.
	float						mImpulseVelocityTolerance = 0.02f;

	/// Maximum distance the character may drift from its rest anchor before the rest state is
	/// rejected. Keeping this bounded prevents large penetration corrections from being undone.
	float						mMaxAnchorDeviation = 0.05f;

	/// Cos(angle) threshold for considering two consecutive ground normals the same surface.
	float						mGroundNormalContinuityCos = 0.95f;

	/// When true, the detector additionally requires Coulomb static friction to hold the character
	/// on the slope. Character controllers normally use implicit foot friction, so this is disabled
	/// by default; rigid-body based callers can enable it.
	bool						mRequireStaticFriction = false;

	/// Friction values are clamped to this magnitude so INF/ridiculously large coefficients are safe.
	float						mMaxFriction = 1.0e6f;
};

/// Inputs for one rest determination.
///
/// The caller supplies the exact vectors used by its controller. For example, for a
/// CharacterVirtual the intended velocity is:
///   mUserVelocity = desiredVelocity - groundVelocity - gravity * deltaTime
/// so gravity-only creeping is classified as unintentional and can be cancelled. mLinearVelocity
/// is the actual velocity before collision response, mExternalImpulse is the impulse that was
/// applied since the previous determination (zero if unknown).
struct CharacterRestInput
{
	JPH_OVERRIDE_NEW_DELETE

	/// World space linear velocity before the current movement solve.
	Vec3						mLinearVelocity = Vec3::sZero();

	/// World space angular velocity of the character (zero for CharacterVirtual).
	Vec3						mAngularVelocity = Vec3::sZero();

	/// World space velocity of the supporting surface at the character.
	Vec3						mGroundVelocity = Vec3::sZero();

	/// Velocity added by gravity during this step (gravity * deltaTime). May be zero if the caller
	/// already folded gravity into a different term.
	Vec3						mGravityVelocity = Vec3::sZero();

	/// Velocity requested by gameplay input this step (walking, jumping, ...). Excludes ground and
	/// gravity motion.
	Vec3						mUserVelocity = Vec3::sZero();

	/// External impulse applied since the previous determination (kg m/s).
	Vec3						mExternalImpulse = Vec3::sZero();

	/// Supporting surface normal, pointing towards the character.
	Vec3						mGroundNormal = Vec3::sAxisY();

	/// Character up direction.
	Vec3						mUp = Vec3::sAxisY();

	/// Cosine of the maximum walkable slope angle. Values >= 0.9999 disable the slope check, matching
	/// CharacterBase::SetMaxSlopeAngle.
	float						mCosMaxSlopeAngle = Cos(DegreesToRadians(50.0f));

	/// World position of the character root / feet.
	RVec3						mPosition = RVec3::sZero();

	/// Physics step duration.
	float						mDeltaTime = 1.0f / 60.0f;

	/// Character mass in kg. Zero is valid and means that impulses cannot be converted to a finite
	/// velocity; any non-zero impulse then wakes the character.
	float						mMass = 1.0f;

	/// Combined / ground friction coefficient. INF is accepted and clamped.
	float						mFriction = 1.0f;

	/// True when the character is supported by walkable ground (CharacterVirtual: OnGround).
	bool						mIsSupported = false;

	/// True when an active contact still penetrates beyond the character collision tolerance. Rest is
	/// rejected so the normal penetration recovery can resolve the overlap before the character is held.
	bool						mHasPenetratingContact = false;

	/// Supporting body and sub shape, used to detect surface changes.
	BodyID						mGroundBodyID;
	SubShapeID					mGroundSubShapeID;
};

/// Fixed-size persistent state for one character.
///
/// The state contains one anchor and a bounded diagnostic history. It never allocates and its size
/// is independent of how long the character runs.
struct CharacterRestState
{
	JPH_OVERRIDE_NEW_DELETE

	/// Maximum number of diagnostic history entries kept per character.
	static constexpr uint32		cMaxHistoryEntries = 8;

	struct HistoryEntry
	{
		ERestReason				mReason = ERestReason::None;
		Vec3					mResidualVelocity = Vec3::sZero();
		float					mDeltaTime = 0.0f;
	};

	/// Whether the character was resting on the last determination.
	bool						mResting = false;

	/// Rest anchor. While resting the caller snaps back to this position (moved by ground velocity).
	bool						mAnchorValid = false;
	RVec3						mAnchorPosition = RVec3::sZero();
	Vec3						mAnchorGroundVelocity = Vec3::sZero();
	Vec3						mAnchorGroundNormal = Vec3::sAxisY();
	BodyID						mAnchorBodyID;
	SubShapeID					mAnchorSubShapeID;

	/// Saturating counters, safe to run for an unbounded amount of time.
	uint32						mRestFrameCount = 0;
	uint32						mDecisionCount = 0;

	/// Ring buffer of the most recent decisions (diagnostic only, never grows).
	HistoryEntry				mHistory[cMaxHistoryEntries];
	uint32						mHistoryNext = 0;
	uint32						mHistoryCount = 0;

	/// Reset all persistent state.
	void						Clear();

	/// Number of diagnostic entries currently stored (always <= cMaxHistoryEntries).
	uint32						GetHistorySize() const								{ return mHistoryCount; }

	/// Saving / restoring state for replay.
	void						SaveState(StateRecorder &inStream) const;
	void						RestoreState(StateRecorder &inStream);
};

/// Result of CharacterRestDetector::Detect.
struct CharacterRestResult
{
	JPH_OVERRIDE_NEW_DELETE

	ERestDecision				mDecision = ERestDecision::Moving;
	ERestReason				mReason = ERestReason::None;
	bool						mIsResting = false;

	/// Velocity the caller should use for this step. When resting this equals ground velocity, so
	/// characters on moving platforms keep following the platform.
	Vec3						mCorrectedVelocity = Vec3::sZero();
	Vec3						mCorrectedAngularVelocity = Vec3::sZero();

	/// Position the caller should hold while resting. It is the anchor advanced by ground velocity
	/// for this step. When not resting this is the input position.
	RVec3						mHoldPosition = RVec3::sZero();

	/// Explanation/diagnostic values.
	Vec3						mResidualVelocity = Vec3::sZero();
	float						mResidualSpeed = 0.0f;
	float						mUserSpeed = 0.0f;
	float						mImpulseSpeed = 0.0f;
	float						mSlopeAngle = 0.0f;
	float						mEffectiveFriction = 0.0f;
	float						mRequiredFriction = 0.0f;
	bool						mFrictionSufficient = true;
	bool						mFrictionSaturated = false;
	bool						mZeroMass = false;
	uint32						mRestFrameCount = 0;
	uint32						mHistoryEntryCount = 0;
};

/// Allocation-free rest determination for character controllers.
///
/// CharacterRestDetector separates intentional movement from incidental slope creep:
/// - gravity and ground motion are removed from the measured velocity,
/// - gameplay input and external impulses reject rest,
/// - supported walkable ground with only residual/creep motion is declared resting,
/// - the caller gets a corrected velocity and a hold position.
///
/// Detect() is const and has no global mutable state. It only writes to the caller supplied
/// CharacterRestState. Use one state per character (the CharacterVirtual integration does this), and
/// the detector can be called concurrently from multiple physics worker threads.
class JPH_EXPORT CharacterRestDetector
{
public:
	JPH_OVERRIDE_NEW_DELETE

	/// Constructor
								CharacterRestDetector() = default;
	explicit					CharacterRestDetector(const CharacterRestSettings &inSettings) : mSettings(inSettings) { }

	/// Replace settings. Configure before sharing the detector between threads.
	void						SetSettings(const CharacterRestSettings &inSettings)	{ mSettings = inSettings; }
	const CharacterRestSettings &GetSettings() const								{ return mSettings; }

	/// Determine whether the character is at rest and update its fixed-size state.
	/// @param inInput Current character and support state.
	/// @param ioState Persistent state for this character. May be shared across calls but not across threads.
	/// @return Decision, corrected velocity and diagnostic information.
	CharacterRestResult		Detect(const CharacterRestInput &inInput, CharacterRestState &ioState) const;

	/// Stateless convenience overload. It uses a temporary state so no anchor is carried between
	/// calls. Useful for custom integrations that manage their own anchor.
	static CharacterRestResult	Evaluate(const CharacterRestInput &inInput, const CharacterRestSettings &inSettings);

	/// Clear a character's persistent state.
	void						Reset(CharacterRestState &ioState) const						{ ioState.Clear(); }

	/// Debug strings for decisions and reasons.
	static const char *			sDecisionToString(ERestDecision inDecision);
	static const char *			sReasonToString(ERestReason inReason);

private:
	CharacterRestSettings		mSettings;
};

JPH_NAMESPACE_END
