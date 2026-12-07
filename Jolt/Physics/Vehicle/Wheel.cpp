// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Vehicle/Wheel.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/ObjectStream/TypeDeclarations.h>

JPH_NAMESPACE_BEGIN

JPH_IMPLEMENT_SERIALIZABLE_VIRTUAL(WheelSettings)
{
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionForcePoint)
	JPH_ADD_ATTRIBUTE(WheelSettings, mPosition)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionDirection)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSteeringAxis)
	JPH_ADD_ATTRIBUTE(WheelSettings, mWheelForward)
	JPH_ADD_ATTRIBUTE(WheelSettings, mWheelUp)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionMinLength)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionMaxLength)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionPreloadLength)
	JPH_ADD_ENUM_ATTRIBUTE_WITH_ALIAS(WheelSettings, mSuspensionSpring.mMode, "mSuspensionSpringMode")
	JPH_ADD_ATTRIBUTE_WITH_ALIAS(WheelSettings, mSuspensionSpring.mFrequency, "mSuspensionFrequency") // Renaming attributes to stay compatible with old versions of the library
	JPH_ADD_ATTRIBUTE_WITH_ALIAS(WheelSettings, mSuspensionSpring.mDamping, "mSuspensionDamping")
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionDampingLimitFactor)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionMaxContactTorqueImpulse)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionSelfExcitationVelocityThreshold)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionSelfExcitationAmplitudeThreshold)
	JPH_ADD_ATTRIBUTE(WheelSettings, mSuspensionSelfExcitationReversals)
	JPH_ADD_ATTRIBUTE(WheelSettings, mRadius)
	JPH_ADD_ATTRIBUTE(WheelSettings, mWidth)
	JPH_ADD_ATTRIBUTE(WheelSettings, mEnableSuspensionForcePoint)
}

void WheelSettings::SaveBinaryState(StreamOut &inStream) const
{
	inStream.Write(mSuspensionForcePoint);
	inStream.Write(mPosition);
	inStream.Write(mSuspensionDirection);
	inStream.Write(mSteeringAxis);
	inStream.Write(mWheelForward);
	inStream.Write(mWheelUp);
	inStream.Write(mSuspensionMinLength);
	inStream.Write(mSuspensionMaxLength);
	inStream.Write(mSuspensionPreloadLength);
	mSuspensionSpring.SaveBinaryState(inStream);
	inStream.Write(mSuspensionDampingLimitFactor);
	inStream.Write(mSuspensionMaxContactTorqueImpulse);
	inStream.Write(mSuspensionSelfExcitationVelocityThreshold);
	inStream.Write(mSuspensionSelfExcitationAmplitudeThreshold);
	inStream.Write(mSuspensionSelfExcitationReversals);
	inStream.Write(mRadius);
	inStream.Write(mWidth);
	inStream.Write(mEnableSuspensionForcePoint);
}

void WheelSettings::RestoreBinaryState(StreamIn &inStream)
{
	inStream.Read(mSuspensionForcePoint);
	inStream.Read(mPosition);
	inStream.Read(mSuspensionDirection);
	inStream.Read(mSteeringAxis);
	inStream.Read(mWheelForward);
	inStream.Read(mWheelUp);
	inStream.Read(mSuspensionMinLength);
	inStream.Read(mSuspensionMaxLength);
	inStream.Read(mSuspensionPreloadLength);
	mSuspensionSpring.RestoreBinaryState(inStream);
	inStream.Read(mSuspensionDampingLimitFactor);
	inStream.Read(mSuspensionMaxContactTorqueImpulse);
	inStream.Read(mSuspensionSelfExcitationVelocityThreshold);
	inStream.Read(mSuspensionSelfExcitationAmplitudeThreshold);
	inStream.Read(mSuspensionSelfExcitationReversals);
	inStream.Read(mRadius);
	inStream.Read(mWidth);
	inStream.Read(mEnableSuspensionForcePoint);
}

Wheel::Wheel(const WheelSettings &inSettings) :
	mSettings(&inSettings),
	mSuspensionLength(inSettings.mSuspensionMaxLength),
	mPreviousSuspensionLength(inSettings.mSuspensionMaxLength),
	mOscillationMinLength(inSettings.mSuspensionMaxLength),
	mOscillationMaxLength(inSettings.mSuspensionMaxLength)
{
	JPH_ASSERT(inSettings.mSuspensionDirection.IsNormalized());
	JPH_ASSERT(inSettings.mSteeringAxis.IsNormalized());
	JPH_ASSERT(inSettings.mWheelForward.IsNormalized());
	JPH_ASSERT(inSettings.mWheelUp.IsNormalized());
	JPH_ASSERT(inSettings.mSuspensionMinLength >= 0.0f);
	JPH_ASSERT(inSettings.mSuspensionMaxLength >= inSettings.mSuspensionMinLength);
	JPH_ASSERT(inSettings.mSuspensionPreloadLength >= 0.0f);
	JPH_ASSERT(inSettings.mSuspensionSpring.mFrequency > 0.0f);
	JPH_ASSERT(inSettings.mSuspensionSpring.mDamping >= 0.0f);
	JPH_ASSERT(inSettings.mRadius > 0.0f);
	JPH_ASSERT(inSettings.mWidth >= 0.0f);
	mSuspensionState.mSuspensionLength = inSettings.mSuspensionMaxLength;
}

void Wheel::UpdateSuspensionState(float inDeltaTime, bool inAtMinLength)
{
	WheelSuspensionState &state = mSuspensionState;

	const bool has_contact = mContactBody != nullptr;
	const float inv_delta_time = inDeltaTime > 0.0f? 1.0f / inDeltaTime : 0.0f;
	const float velocity = has_contact? (mPreviousSuspensionLength - mSuspensionLength) * inv_delta_time : 0.0f;

	state.mSuspensionLength = mSuspensionLength;
	state.mSuspensionVelocity = velocity;
	state.mHasContact = has_contact;
	state.mAtMinLength = inAtMinLength;
	state.mDamping = mSuspensionDamping;
	state.mDampingLimit = mSuspensionDampingLimit;
	if (has_contact)
	{
		state.mSuspensionForce = (mSuspensionPart.GetTotalLambda() + mSuspensionMaxUpPart.GetTotalLambda()) * inv_delta_time;
		state.mDampingForce = -mSuspensionDamping * velocity;
	}
	else
	{
		state.mSuspensionForce = 0.0f;
		state.mDampingForce = 0.0f;
	}

	if (!has_contact || inAtMinLength)
	{
		// Airborne wheels and wheels that are pressed against the hard stop cannot self-excite the spring
		state.mSelfExcitationCount = 0;
		state.mSelfExcited = false;
		mOscillationMinLength = mOscillationMaxLength = mSuspensionLength;
		mPreviousSuspensionVelocity = 0.0f;
		mSuspensionSlowSteps = 0;
	}
	else
	{
		// Track the length range since the last velocity reversal to reject low amplitude numerical jitter
		mOscillationMinLength = min(mOscillationMinLength, mSuspensionLength);
		mOscillationMaxLength = max(mOscillationMaxLength, mSuspensionLength);

		const float velocity_threshold = mSettings->mSuspensionSelfExcitationVelocityThreshold;
		const bool fast_enough = abs(velocity) >= velocity_threshold;
		const bool reversed =
			fast_enough
			&& ((mPreviousSuspensionVelocity > velocity_threshold && velocity <= -velocity_threshold)
				|| (mPreviousSuspensionVelocity < -velocity_threshold && velocity >= velocity_threshold));

		if (reversed)
		{
			if (mOscillationMaxLength - mOscillationMinLength >= mSettings->mSuspensionSelfExcitationAmplitudeThreshold)
			{
				// Saturate the counter, this only happens if a wheel keeps oscillating for a very long time
				if (state.mSelfExcitationCount < 0xffffffffu)
					++state.mSelfExcitationCount;
			}
			else
				state.mSelfExcitationCount = 0;

			mOscillationMinLength = mOscillationMaxLength = mSuspensionLength;
			mSuspensionSlowSteps = 0;
		}
		else if (!fast_enough)
		{
			// Only forget old reversals after the suspension has been quiet for a while. The velocity is
			// naturally below the threshold around each oscillation extremum, so decaying every step would
			// prevent sustained oscillations from ever being detected.
			if (++mSuspensionSlowSteps >= 20 && state.mSelfExcitationCount > 0)
			{
				state.mSelfExcitationCount = 0;
				mOscillationMinLength = mOscillationMaxLength = mSuspensionLength;
				mSuspensionSlowSteps = 0;
			}
		}
		else
			mSuspensionSlowSteps = 0;

		state.mSelfExcited = mSettings->mSuspensionSelfExcitationReversals > 0 && state.mSelfExcitationCount >= mSettings->mSuspensionSelfExcitationReversals;

		// Remember the last significant direction. The velocity may cross zero over multiple
		// steps at low simulation frequencies, so only sampling every step would miss reversals.
		if (fast_enough)
			mPreviousSuspensionVelocity = velocity;
	}

	mPreviousSuspensionLength = mSuspensionLength;
}

bool Wheel::SolveLongitudinalConstraintPart(const VehicleConstraint &inConstraint, float inMinImpulse, float inMaxImpulse)
{
	return mLongitudinalPart.SolveVelocityConstraint(*inConstraint.GetVehicleBody(), *mContactBody, -mContactLongitudinal, inMinImpulse, inMaxImpulse);
}

bool Wheel::SolveLateralConstraintPart(const VehicleConstraint &inConstraint, float inMinImpulse, float inMaxImpulse)
{
	return mLateralPart.SolveVelocityConstraint(*inConstraint.GetVehicleBody(), *mContactBody, -mContactLateral, inMinImpulse, inMaxImpulse);
}

JPH_NAMESPACE_END
