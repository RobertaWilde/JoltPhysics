// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Core/Core.h>

JPH_NAMESPACE_BEGIN

/// Drives a simulation at a fixed time step from a variable frame rate.
///
/// Typical game engines call the physics update once per rendered frame and pass the measured
/// frame delta time straight to PhysicsSystem::Update / CharacterVirtual::ExtendedUpdate. Because
/// the collision tolerances of the physics are expressed in absolute distances, a large delta time
/// (e.g. 1 / 30 s) moves bodies further per step and lets them sink into the floor, while a small
/// delta time (e.g. 1 / 144 s) produces visible jitter when the render pose is not interpolated.
///
/// This class implements the canonical accumulator pattern:
/// - Every rendered frame contributes its (clamped) delta time to a double precision accumulator.
/// - The simulation is advanced in a fixed number of fixed length steps, independent of the frame
///   rate, so contacts are resolved identically at 30 Hz and 144 Hz.
/// - The number of steps per frame is capped to keep the per frame physics work inside a budget
///   and to avoid the spiral of death after a long stall.
/// - The leftover fraction of the accumulator is exposed as an interpolation alpha in [0, 1],
///   allowing the render pose to be interpolated between the previous and the current physics
///   state, removing high frame rate jitter.
/// - The accumulator is kept in double precision and is rebased after every frame, so running for
///   long periods does not accumulate floating point error.
/// - Non finite, negative or extremely large frame delta times are sanitized, so frame time spikes
///   can never produce a division by zero, an infinite loop or a huge amount of steps.
class JPH_EXPORT FixedTimestepUpdater
{
public:
	JPH_OVERRIDE_NEW_DELETE

	/// Settings for FixedTimestepUpdater.
	struct Settings
	{
		/// Fixed simulation frequency in Hz. The simulation is always advanced with
		/// 1 / mUpdateFrequency seconds per step. 60 Hz is a good default for character physics.
		float					mUpdateFrequency = 60.0f;

		/// Maximum number of fixed steps that may be executed during a single rendered frame.
		/// This bounds the per frame CPU cost. If a frame takes so long that more steps would be
		/// needed, the excess time is dropped (simulated time slows down briefly) instead of
		/// spiraling into ever longer frames. Use CalculateMaxStepsForBudget to derive this from a
		/// measured per step cost and a frame time budget.
		uint					mMaxStepsPerFrame = 5;

		/// Maximum frame delta time in seconds that is accepted. Frame delta times above this
		/// value are clamped (e.g. after a breakpoint or a stalled GPU). Must be positive.
		float					mMaxFrameDeltaTime = 0.25f;

		/// Check that the settings are valid.
		bool					IsValid() const
		{
			return isfinite(mUpdateFrequency) && mUpdateFrequency > 0.0f
				&& mMaxStepsPerFrame > 0
				&& isfinite(mMaxFrameDeltaTime) && mMaxFrameDeltaTime > 0.0f;
		}
	};

	/// Runtime statistics, useful for profiling and for verifying the frame budget.
	struct Stats
	{
		uint					mStepsExecuted = 0;			///< Number of fixed steps executed during the last frame.
		uint					mStepsDropped = 0;			///< Number of steps that were skipped to stay within mMaxStepsPerFrame.
		float					mFrameDeltaTime = 0.0f;		///< Sanitized frame delta time that was consumed by the last frame.
		float					mInterpolationAlpha = 0.0f;	///< Interpolation alpha in [0, 1] after the last frame.
		uint64					mTotalSteps = 0;			///< Total number of fixed steps executed since construction / Reset.
		double					mTotalSimulatedTime = 0.0;	///< Total simulated time in seconds since construction / Reset.
	};

	/// Constructor.
	explicit					FixedTimestepUpdater(const Settings &inSettings) :
		mSettings(inSettings)
	{
		JPH_ASSERT(inSettings.IsValid());
	}

	/// Reset all accumulated state. The settings are kept.
	void						Reset()
	{
		mAccumulator = 0.0;
		mAlpha = 0.0f;
		mStats = Stats();
	}

	/// Get the fixed step duration in seconds (1 / frequency).
	float						GetStepDeltaTime() const
	{
		return 1.0f / mSettings.mUpdateFrequency;
	}

	/// Get the current interpolation alpha in [0, 1].
	/// 0 means the rendered pose should equal the state before the most recent step,
	/// 1 means the state after the most recent step. Use this to interpolate between the
	/// previous and the current physics state when rendering.
	float						GetInterpolationAlpha() const
	{
		return mAlpha;
	}

	/// Get the runtime statistics.
	const Stats &				GetStats() const
	{
		return mStats;
	}

	const Settings &			GetSettings() const
	{
		return mSettings;
	}

	/// Derive a mMaxStepsPerFrame value from a measured per step cost and a frame time budget.
	/// @param inStepCostSeconds Measured wall clock cost of a single physics step.
	/// @param inFrameBudgetSeconds Maximum wall clock time that may be spent on physics per frame
	/// (e.g. 0.004 for a 4 ms budget).
	/// @return The number of steps that fit in the budget, at least 1.
	static uint					CalculateMaxStepsForBudget(float inStepCostSeconds, float inFrameBudgetSeconds)
	{
		JPH_ASSERT(isfinite(inStepCostSeconds) && inStepCostSeconds > 0.0f);
		JPH_ASSERT(isfinite(inFrameBudgetSeconds) && inFrameBudgetSeconds > 0.0f);

		uint steps = uint(inFrameBudgetSeconds / inStepCostSeconds);
		return steps > 0? steps : 1;
	}

	/// Advance the simulation by one rendered frame.
	/// @param inFrameDeltaTime Measured frame delta time in seconds. Non finite and negative
	/// values are treated as 0, values above mMaxFrameDeltaTime are clamped.
	/// @param inStepCallback Callable invoked once per fixed step with the fixed step delta time
	/// (1 / mUpdateFrequency). It should advance both the PhysicsSystem and any
	/// CharacterVirtual objects so they stay in sync.
	template <class StepCallback>
	void						Update(float inFrameDeltaTime, StepCallback &&inStepCallback)
	{
		// Sanitize the frame delta time: NaN / inf / negative values are treated as 0 so a bad
		// timer can never cause an infinite amount of steps or a negative accumulator.
		float frame_delta_time = isfinite(inFrameDeltaTime) && inFrameDeltaTime > 0.0f? inFrameDeltaTime : 0.0f;

		// Clamp long stalls (breakpoint, stalled GPU, suspended process) so the game cannot be
		// asked to simulate a huge amount of time in one frame.
		if (frame_delta_time > mSettings.mMaxFrameDeltaTime)
			frame_delta_time = mSettings.mMaxFrameDeltaTime;

		mAccumulator += double(frame_delta_time);

		const double step_delta_time = 1.0 / double(mSettings.mUpdateFrequency);

		// Calculate how many fixed steps fit into the accumulated time.
		uint desired_steps = uint(mAccumulator / step_delta_time);

		// Cap the amount of work per frame to stay inside the frame budget.
		uint steps = desired_steps <= mSettings.mMaxStepsPerFrame? desired_steps : mSettings.mMaxStepsPerFrame;
		uint dropped = desired_steps - steps;

		for (uint i = 0; i < steps; ++i)
			inStepCallback(GetStepDeltaTime());

		// Remove the simulated time from the accumulator. Dropped time is removed as well so the
		// backlog cannot grow indefinitely (the simulation briefly slows down instead).
		mAccumulator -= double(desired_steps) * step_delta_time;

		// Guard against rounding error pushing the accumulator outside of a single step.
		if (mAccumulator < 0.0 || mAccumulator >= step_delta_time)
			mAccumulator = 0.0;

		// The remaining fraction is the render interpolation alpha.
		mAlpha = float(mAccumulator / step_delta_time);
		if (mAlpha < 0.0f)
			mAlpha = 0.0f;
		else if (mAlpha > 1.0f)
			mAlpha = 1.0f;

		mStats.mStepsExecuted = steps;
		mStats.mStepsDropped = dropped;
		mStats.mFrameDeltaTime = frame_delta_time;
		mStats.mInterpolationAlpha = mAlpha;
		mStats.mTotalSteps += uint64(steps);
		mStats.mTotalSimulatedTime += double(steps) * step_delta_time;
	}

private:
	Settings					mSettings;
	double						mAccumulator = 0.0;
	float						mAlpha = 0.0f;
	Stats						mStats;
};

JPH_NAMESPACE_END
