// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Character/CharacterRestDetector.h>
#include <Jolt/Physics/StateRecorder.h>
#include <Jolt/Core/Core.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <cmath>
JPH_SUPPRESS_WARNINGS_STD_END

JPH_NAMESPACE_BEGIN

static inline bool sIsFinite(float inValue)
{
	return isfinite(inValue);
}

static inline bool sIsFiniteDouble(double inValue)
{
	return isfinite(inValue);
}

static inline bool sIsFinite(Vec3Arg inValue)
{
	return sIsFinite(inValue.GetX()) && sIsFinite(inValue.GetY()) && sIsFinite(inValue.GetZ());
}

static inline bool sIsFiniteR(RVec3Arg inValue)
{
	return sIsFiniteDouble(double(inValue.GetX())) && sIsFiniteDouble(double(inValue.GetY())) && sIsFiniteDouble(double(inValue.GetZ()));
}

static inline void sSaturatingIncrement(uint32 &ioValue)
{
	if (ioValue != UINT32_MAX)
		++ioValue;
}

static void sPushHistory(CharacterRestState &ioState, ERestReason inReason, Vec3Arg inResidualVelocity, float inDeltaTime)
{
	CharacterRestState::HistoryEntry &entry = ioState.mHistory[ioState.mHistoryNext];
	entry.mReason = inReason;
	entry.mResidualVelocity = inResidualVelocity;
	entry.mDeltaTime = inDeltaTime;
	ioState.mHistoryNext = (ioState.mHistoryNext + 1) % CharacterRestState::cMaxHistoryEntries;
	if (ioState.mHistoryCount < CharacterRestState::cMaxHistoryEntries)
		++ioState.mHistoryCount;
}

void CharacterRestState::Clear()
{
	mResting = false;
	mAnchorValid = false;
	mAnchorPosition = RVec3::sZero();
	mAnchorGroundVelocity = Vec3::sZero();
	mAnchorGroundNormal = Vec3::sAxisY();
	mAnchorBodyID = BodyID();
	mAnchorSubShapeID = SubShapeID();
	mRestFrameCount = 0;
	mDecisionCount = 0;
	mHistoryNext = 0;
	mHistoryCount = 0;
	for (HistoryEntry &entry : mHistory)
	{
		entry.mReason = ERestReason::None;
		entry.mResidualVelocity = Vec3::sZero();
		entry.mDeltaTime = 0.0f;
	}
}

void CharacterRestState::SaveState(StateRecorder &inStream) const
{
	inStream.Write(mResting);
	inStream.Write(mAnchorValid);
	inStream.Write(mAnchorPosition);
	inStream.Write(mAnchorGroundVelocity);
	inStream.Write(mAnchorGroundNormal);
	inStream.Write(mAnchorBodyID);
	inStream.Write(mAnchorSubShapeID);
	inStream.Write(mRestFrameCount);
	inStream.Write(mDecisionCount);
}

void CharacterRestState::RestoreState(StateRecorder &inStream)
{
	inStream.Read(mResting);
	inStream.Read(mAnchorValid);
	inStream.Read(mAnchorPosition);
	inStream.Read(mAnchorGroundVelocity);
	inStream.Read(mAnchorGroundNormal);
	inStream.Read(mAnchorBodyID);
	inStream.Read(mAnchorSubShapeID);
	inStream.Read(mRestFrameCount);
	inStream.Read(mDecisionCount);

	// Diagnostic history is intentionally not serialized and stays bounded.
	mHistoryNext = 0;
	mHistoryCount = 0;
	for (HistoryEntry &entry : mHistory)
	{
		entry.mReason = ERestReason::None;
		entry.mResidualVelocity = Vec3::sZero();
		entry.mDeltaTime = 0.0f;
	}
}

CharacterRestResult CharacterRestDetector::Detect(const CharacterRestInput &inInput, CharacterRestState &ioState) const
{
	CharacterRestResult result;
	result.mCorrectedVelocity = inInput.mLinearVelocity;
	result.mCorrectedAngularVelocity = inInput.mAngularVelocity;
	result.mHoldPosition = inInput.mPosition;

	// Reject all non-finite inputs before touching the persistent state. This keeps NaN velocities
	// and infinite coefficients from reaching the movement solver or corrupting the anchor.
	bool valid = sIsFinite(inInput.mLinearVelocity)
		&& sIsFinite(inInput.mAngularVelocity)
		&& sIsFinite(inInput.mGroundVelocity)
		&& sIsFinite(inInput.mGravityVelocity)
		&& sIsFinite(inInput.mUserVelocity)
		&& sIsFinite(inInput.mExternalImpulse)
		&& sIsFinite(inInput.mGroundNormal)
		&& sIsFinite(inInput.mUp)
		&& sIsFiniteR(inInput.mPosition)
		&& sIsFinite(inInput.mDeltaTime)
		&& inInput.mDeltaTime > 0.0f
		&& sIsFinite(inInput.mMass)
		&& inInput.mMass >= 0.0f
		&& !std::isnan(inInput.mFriction)
		&& inInput.mFriction >= 0.0f
		&& sIsFinite(inInput.mCosMaxSlopeAngle);

	if (!valid)
	{
		ioState.Clear();
		sPushHistory(ioState, ERestReason::InvalidInput, Vec3::sZero(), sIsFinite(inInput.mDeltaTime)? inInput.mDeltaTime : 0.0f);
		sSaturatingIncrement(ioState.mDecisionCount);

		result.mDecision = ERestDecision::Invalid;
		result.mReason = ERestReason::InvalidInput;
		result.mCorrectedVelocity = Vec3::sZero();
		result.mCorrectedAngularVelocity = Vec3::sZero();
		result.mEffectiveFriction = 0.0f;
		result.mZeroMass = inInput.mMass == 0.0f;
		result.mHistoryEntryCount = ioState.mHistoryCount;
		return result;
	}

	sSaturatingIncrement(ioState.mDecisionCount);

	// Define a helper for all "not resting" exits. Unsupported characters are rejected before
	// touching the ground normal because an in-air character usually has a zero normal.
	auto move = [&ioState, &result, &inInput](ERestReason inReason) {
		ioState.mResting = false;
		ioState.mAnchorValid = false;
		ioState.mRestFrameCount = 0;
		sPushHistory(ioState, inReason, result.mResidualVelocity, inInput.mDeltaTime);
		result.mDecision = ERestDecision::Moving;
		result.mReason = inReason;
		result.mHistoryEntryCount = ioState.mHistoryCount;
		return result;
	};

	if (!inInput.mIsSupported)
		return move(ERestReason::NotSupported);

	if (inInput.mHasPenetratingContact)
		return move(ERestReason::PenetrationRecovery);

	// Validate the support frame. CharacterVirtual and normal physics contacts already provide unit
	// vectors, so only normalize when the caller supplied a length that is visibly off.
	float up_len_sq = inInput.mUp.LengthSq();
	if (up_len_sq < 1.0e-12f)
	{
		ioState.mResting = false;
		ioState.mAnchorValid = false;
		ioState.mRestFrameCount = 0;
		sPushHistory(ioState, ERestReason::InvalidInput, Vec3::sZero(), inInput.mDeltaTime);
		result.mDecision = ERestDecision::Invalid;
		result.mReason = ERestReason::InvalidInput;
		result.mCorrectedVelocity = Vec3::sZero();
		result.mCorrectedAngularVelocity = Vec3::sZero();
		result.mHistoryEntryCount = ioState.mHistoryCount;
		return result;
	}
	Vec3 up = (up_len_sq >= 0.9999f && up_len_sq <= 1.0001f)? inInput.mUp : inInput.mUp / Sqrt(up_len_sq);

	float normal_len_sq = inInput.mGroundNormal.LengthSq();
	if (normal_len_sq < 1.0e-12f)
	{
		ioState.mResting = false;
		ioState.mAnchorValid = false;
		ioState.mRestFrameCount = 0;
		sPushHistory(ioState, ERestReason::GroundNormalInvalid, Vec3::sZero(), inInput.mDeltaTime);
		result.mDecision = ERestDecision::Moving;
		result.mReason = ERestReason::GroundNormalInvalid;
		result.mHistoryEntryCount = ioState.mHistoryCount;
		return result;
	}
	Vec3 ground_normal = (normal_len_sq >= 0.9999f && normal_len_sq <= 1.0001f)? inInput.mGroundNormal : inInput.mGroundNormal / Sqrt(normal_len_sq);
	float normal_dot_up = ground_normal.Dot(up);
	result.mSlopeAngle = normal_dot_up >= 1.0f? 0.0f : ACos(Clamp(normal_dot_up, -1.0f, 1.0f));

	// Clamp friction. INF is a legal "extremely sticky" coefficient, but everything downstream
	// uses the finite cap so static friction never overflows.
	float effective_friction = inInput.mFriction;
	bool friction_saturated = false;
	if (std::isinf(effective_friction) || effective_friction > mSettings.mMaxFriction)
	{
		effective_friction = mSettings.mMaxFriction;
		friction_saturated = true;
	}
	result.mEffectiveFriction = effective_friction;
	result.mFrictionSaturated = friction_saturated;

	// Convert external impulse to a velocity so a zero-mass character remains well defined. Use the
	// squared magnitude for the hot path so a zero impulse costs no square root.
	result.mZeroMass = inInput.mMass == 0.0f;
	float impulse_len_sq = inInput.mExternalImpulse.LengthSq();
	float wake_impulse_sq = Square(mSettings.mImpulseVelocityTolerance * (inInput.mMass > 0.0f? inInput.mMass : 1.0f));
	if (inInput.mMass > 0.0f)
		result.mImpulseSpeed = impulse_len_sq > 0.0f? Sqrt(impulse_len_sq) / inInput.mMass : 0.0f;
	else
		result.mImpulseSpeed = impulse_len_sq > 0.0f? FLT_MAX : 0.0f;

	if (inInput.mCosMaxSlopeAngle < 0.9999f && normal_dot_up < inInput.mCosMaxSlopeAngle)
		return move(ERestReason::SlopeTooSteep);

	if (inInput.mMass > 0.0f? impulse_len_sq > wake_impulse_sq : impulse_len_sq > 0.0f)
		return move(ERestReason::ExternalImpulse);

	// Intentional movement always wins over rest. This is what keeps walking, stair stepping and
	// jumping feel identical to the previous implementation.
	float user_speed_sq = inInput.mUserVelocity.LengthSq();
	result.mUserSpeed = user_speed_sq > 0.0f? Sqrt(user_speed_sq) : 0.0f;
	if (user_speed_sq > Square(mSettings.mVelocityTolerance))
		return move(ERestReason::UserIntent);

	if (inInput.mAngularVelocity.LengthSq() > Square(mSettings.mAngularVelocityTolerance))
		return move(ERestReason::AngularMotion);

	// Residual motion is what remains after removing ground motion, gravity and explicit input.
	// A pure gravity slope projection therefore becomes zero and is treated as rest, while a real
	// impulse, teleport or controller oscillation remains visible here.
	result.mResidualVelocity = inInput.mLinearVelocity - inInput.mGroundVelocity - inInput.mGravityVelocity - inInput.mUserVelocity;
	float residual_speed_sq = result.mResidualVelocity.LengthSq();
	result.mResidualSpeed = residual_speed_sq > 0.0f? Sqrt(residual_speed_sq) : 0.0f;
	if (residual_speed_sq > Square(mSettings.mVelocityTolerance))
		return move(ERestReason::ResidualMotion);

	// Optional Coulomb check for rigid-body based callers. Character controllers use implicit
	// foot friction, so this is off by default and 5/15/30 degree slopes still rest.
	if (mSettings.mRequireStaticFriction && normal_dot_up > 1.0e-6f)
	{
		float tangent_len = Sqrt(max(0.0f, 1.0f - Square(normal_dot_up)));
		result.mRequiredFriction = tangent_len / normal_dot_up;
		result.mFrictionSufficient = effective_friction + 1.0e-6f >= result.mRequiredFriction;
	}
	else if (mSettings.mRequireStaticFriction)
	{
		result.mRequiredFriction = FLT_MAX;
		result.mFrictionSufficient = false;
	}
	if (mSettings.mRequireStaticFriction && !result.mFrictionSufficient)
		return move(ERestReason::InsufficientFriction);

	// Continue the existing anchor if the surface stayed compatible. The anchor is advanced by the
	// ground velocity so characters on moving platforms follow them instead of being frozen in world
	// space.
	RVec3 hold_position = inInput.mPosition;
	if (ioState.mAnchorValid
		&& ioState.mAnchorBodyID == inInput.mGroundBodyID
		&& ioState.mAnchorGroundNormal.Dot(ground_normal) >= mSettings.mGroundNormalContinuityCos)
	{
		hold_position = ioState.mAnchorPosition + RVec3(inInput.mGroundVelocity * inInput.mDeltaTime);
		Vec3 deviation = Vec3(inInput.mPosition - hold_position);
		if (deviation.LengthSq() > Square(mSettings.mMaxAnchorDeviation))
			return move(ERestReason::AnchorDeviation);
	}
	else
	{
		// New support or a significantly changed normal: establish a fresh anchor at the current
		// position. This also handles walking between adjacent triangles without waking the player.
		ioState.mAnchorValid = true;
		ioState.mAnchorPosition = inInput.mPosition;
		ioState.mAnchorGroundNormal = ground_normal;
		ioState.mAnchorBodyID = inInput.mGroundBodyID;
		ioState.mAnchorSubShapeID = inInput.mGroundSubShapeID;
		ioState.mRestFrameCount = 0;
	}

	ioState.mAnchorPosition = hold_position;
	ioState.mAnchorGroundVelocity = inInput.mGroundVelocity;

	ioState.mResting = true;
	sSaturatingIncrement(ioState.mRestFrameCount);

	result.mDecision = ERestDecision::Resting;
	result.mReason = ERestReason::RestingOnWalkableGround;
	result.mIsResting = true;
	result.mCorrectedVelocity = inInput.mGroundVelocity;
	result.mCorrectedAngularVelocity = Vec3::sZero();
	result.mHoldPosition = hold_position;
	result.mRestFrameCount = ioState.mRestFrameCount;

	sPushHistory(ioState, result.mReason, result.mResidualVelocity, inInput.mDeltaTime);
	result.mHistoryEntryCount = ioState.mHistoryCount;
	return result;
}

CharacterRestResult CharacterRestDetector::Evaluate(const CharacterRestInput &inInput, const CharacterRestSettings &inSettings)
{
	CharacterRestDetector detector(inSettings);
	CharacterRestState state;
	return detector.Detect(inInput, state);
}

const char *CharacterRestDetector::sDecisionToString(ERestDecision inDecision)
{
	switch (inDecision)
	{
	case ERestDecision::Moving:		return "Moving";
	case ERestDecision::Resting:	return "Resting";
	case ERestDecision::Invalid:	return "Invalid";
	}

	JPH_ASSERT(false);
	return "Unknown";
}

const char *CharacterRestDetector::sReasonToString(ERestReason inReason)
{
	switch (inReason)
	{
	case ERestReason::None:						return "None";
	case ERestReason::RestingOnWalkableGround:	return "RestingOnWalkableGround";
	case ERestReason::InvalidInput:				return "InvalidInput";
	case ERestReason::NotSupported:				return "NotSupported";
	case ERestReason::GroundNormalInvalid:		return "GroundNormalInvalid";
	case ERestReason::SlopeTooSteep:			return "SlopeTooSteep";
	case ERestReason::UserIntent:				return "UserIntent";
	case ERestReason::ExternalImpulse:			return "ExternalImpulse";
	case ERestReason::AngularMotion:			return "AngularMotion";
	case ERestReason::ResidualMotion:			return "ResidualMotion";
	case ERestReason::InsufficientFriction:		return "InsufficientFriction";
	case ERestReason::AnchorDeviation:			return "AnchorDeviation";
	case ERestReason::GroundChanged:			return "GroundChanged";
	case ERestReason::PenetrationRecovery:		return "PenetrationRecovery";
	}

	JPH_ASSERT(false);
	return "Unknown";
}

JPH_NAMESPACE_END
