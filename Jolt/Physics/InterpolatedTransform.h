// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Math/Real.h>
#include <Jolt/Math/Quat.h>

JPH_NAMESPACE_BEGIN

/// Stores the previous and current physics transform of a body or character and produces an
/// interpolated render transform.
///
/// When the physics is updated at a fixed frequency (see FixedTimestepUpdater) but the scene is
/// rendered at a different, variable frequency, drawing the raw physics transform makes the
/// character appear to jitter at high frame rates (the transform only changes on a physics step).
/// The render transform is therefore interpolated between the transform before and after the most
/// recent step using the interpolation alpha reported by FixedTimestepUpdater.
///
/// Usage per rendered frame:
/// - Before every fixed physics step, call Shift() so the current transform becomes the previous
///   one.
/// - After the physics step, update the current transform (or let the object's body interface read
///   it back).
/// - When drawing, call GetInterpolatedPosition / GetInterpolatedRotation with the alpha from
///   FixedTimestepUpdater::GetInterpolationAlpha.
class JPH_EXPORT InterpolatedTransform
{
public:
	JPH_OVERRIDE_NEW_DELETE

	/// Construct with both transforms at the same initial pose.
	explicit					InterpolatedTransform(RVec3Arg inPosition = RVec3::sZero(), QuatArg inRotation = Quat::sIdentity()) :
		mPreviousPosition(inPosition),
		mCurrentPosition(inPosition),
		mPreviousRotation(inRotation),
		mCurrentRotation(inRotation)
	{
	}

	/// Move the current transform into the previous transform slot. Call this before a fixed physics
	/// step so both slots bracket the upcoming step.
	void						Shift()
	{
		mPreviousPosition = mCurrentPosition;
		mPreviousRotation = mCurrentRotation;
	}

	/// Update the current transform. Call this after a fixed physics step with the new pose of the
	/// body or character.
	void						SetCurrent(RVec3Arg inPosition, QuatArg inRotation)
	{
		mCurrentPosition = inPosition;
		mCurrentRotation = inRotation;
	}

	/// Teleport: set both slots to the same pose so interpolation does not sweep across the world.
	void						Reset(RVec3Arg inPosition, QuatArg inRotation)
	{
		mPreviousPosition = inPosition;
		mCurrentPosition = inPosition;
		mPreviousRotation = inRotation;
		mCurrentRotation = inRotation;
	}

	RVec3						GetPreviousPosition() const
	{
		return mPreviousPosition;
	}

	RVec3						GetCurrentPosition() const
	{
		return mCurrentPosition;
	}

	Quat						GetPreviousRotation() const
	{
		return mPreviousRotation;
	}

	Quat						GetCurrentRotation() const
	{
		return mCurrentRotation;
	}

	/// Interpolated position for the given alpha in [0, 1] (see
	/// FixedTimestepUpdater::GetInterpolationAlpha).
	RVec3						GetInterpolatedPosition(float inAlpha) const
	{
		Real alpha = Real(inAlpha);
		return mPreviousPosition + (mCurrentPosition - mPreviousPosition) * alpha;
	}

	/// Interpolated rotation for the given alpha in [0, 1]. A normalized linear interpolation is
	/// used: it is cheap and, because consecutive physics steps differ by only a small rotation,
	/// visually indistinguishable from slerp. The shortest arc is taken by flipping the previous
	/// rotation when the quaternion dot product is negative.
	Quat						GetInterpolatedRotation(float inAlpha) const
	{
		Quat previous = mPreviousRotation;
		if (previous.GetXYZW().Dot(mCurrentRotation.GetXYZW()) < 0.0f)
			previous = -previous;

		return (previous * (1.0f - inAlpha) + mCurrentRotation * inAlpha).Normalized();
	}

private:
	RVec3						mPreviousPosition;
	RVec3						mCurrentPosition;
	Quat						mPreviousRotation;
	Quat						mCurrentRotation;
};

JPH_NAMESPACE_END
