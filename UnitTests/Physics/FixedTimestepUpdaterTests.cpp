// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include <Jolt/Physics/FixedTimestepUpdater.h>
#include <Jolt/Physics/InterpolatedTransform.h>

TEST_SUITE("FixedTimestepUpdaterTests")
{
	// Helper that records the step delta times passed to the callback
	struct StepRecorder
	{
		void					operator () (float inStepDeltaTime)
		{
			mSteps.push_back(inStepDeltaTime);
		}

		Array<float>			mSteps;
	};

	TEST_CASE("TestFixedStepIsFrameRateIndependent")
	{
		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 60.0f;
		settings.mMaxStepsPerFrame = 10;
		FixedTimestepUpdater updater(settings);

		// Drive the updater at 30 Hz: every frame is 2 fixed steps
		StepRecorder recorder_30;
		for (int frame = 0; frame < 60; ++frame)
			updater.Update(1.0f / 30.0f, [&recorder_30](float inDt) { recorder_30(inDt); });

		// Drive the updater at 144 Hz: frames alternate between 0 and 1 steps, but over the same
		// amount of simulated time the same number of fixed steps is produced
		FixedTimestepUpdater updater_144(settings);
		StepRecorder recorder_144;
		for (int frame = 0; frame < 288; ++frame) // 288 / 144 = 2 seconds of wall clock time
			updater_144.Update(1.0f / 144.0f, [&recorder_144](float inDt) { recorder_144(inDt); });

		// 2 seconds at 60 Hz = 120 fixed steps for both frame rates
		CHECK(recorder_30.mSteps.size() == 120);
		CHECK(recorder_144.mSteps.size() == 120);

		// Every callback receives the identical fixed step delta time, regardless of frame rate
		for (float dt : recorder_30.mSteps)
			CHECK_APPROX_EQUAL(dt, 1.0f / 60.0f);
		for (float dt : recorder_144.mSteps)
			CHECK_APPROX_EQUAL(dt, 1.0f / 60.0f);

		CHECK(updater.GetStats().mTotalSteps == 120);
		CHECK(updater_144.GetStats().mTotalSteps == 120);
	}

	TEST_CASE("TestInterpolationAlphaIsInUnitRange")
	{
		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 60.0f;
		settings.mMaxStepsPerFrame = 10;
		FixedTimestepUpdater updater(settings);

		// An irregular sequence of frame times must always produce an alpha in [0, 1]
		const float frame_times[] = { 0.0123f, 0.0201f, 0.0047f, 0.0331f, 0.0001f, 0.0167f, 0.05f };
		for (float frame_time : frame_times)
		{
			updater.Update(frame_time, [](float) { });
			float alpha = updater.GetInterpolationAlpha();
			CHECK(alpha >= 0.0f);
			CHECK(alpha <= 1.0f);
		}
	}

	TEST_CASE("TestMaxStepsPerFrameCapsWorkload")
	{
		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 60.0f;
		settings.mMaxStepsPerFrame = 3;
		FixedTimestepUpdater updater(settings);

		StepRecorder recorder;

		// A frame of 100 ms would normally need 6 steps, but the cap limits it to 3 and reports the
		// dropped steps
		updater.Update(0.1f, [&recorder](float inDt) { recorder(inDt); });
		CHECK(recorder.mSteps.size() == 3);
		CHECK(updater.GetStats().mStepsExecuted == 3);
		CHECK(updater.GetStats().mStepsDropped == 3);

		// The backlog was discarded, so the next normal frame does not inherit a huge debt
		recorder.mSteps.clear();
		updater.Update(1.0f / 60.0f, [&recorder](float inDt) { recorder(inDt); });
		CHECK(recorder.mSteps.size() <= 1);
		CHECK(updater.GetStats().mStepsDropped == 0);
	}

	TEST_CASE("TestFrameDeltaTimeIsClamped")
	{
		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 60.0f;
		settings.mMaxStepsPerFrame = 100;
		settings.mMaxFrameDeltaTime = 0.25f;
		FixedTimestepUpdater updater(settings);

		StepRecorder recorder;

		// A 10 second stall is clamped to 250 ms = 15 steps, never 600 steps
		updater.Update(10.0f, [&recorder](float inDt) { recorder(inDt); });
		CHECK(updater.GetStats().mFrameDeltaTime == 0.25f);
		CHECK(recorder.mSteps.size() == 15);
	}

	TEST_CASE("TestNonFiniteAndNegativeFrameTimeDoesNotCrash")
	{
		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 60.0f;
		settings.mMaxStepsPerFrame = 5;
		FixedTimestepUpdater updater(settings);

		StepRecorder recorder;

		// NaN, infinity and negative times must all be treated as zero time
		updater.Update(numeric_limits<float>::quiet_NaN(), [&recorder](float inDt) { recorder(inDt); });
		updater.Update(numeric_limits<float>::infinity(), [&recorder](float inDt) { recorder(inDt); });
		updater.Update(-1.0f, [&recorder](float inDt) { recorder(inDt); });
		updater.Update(0.0f, [&recorder](float inDt) { recorder(inDt); });

		CHECK(recorder.mSteps.empty());
		CHECK(updater.GetStats().mTotalSteps == 0);
		CHECK(updater.GetInterpolationAlpha() == 0.0f);

		// The updater still works normally after the bad inputs
		updater.Update(1.0f / 60.0f, [&recorder](float inDt) { recorder(inDt); });
		CHECK(recorder.mSteps.size() == 1);
	}

	TEST_CASE("TestNoAccumulatedErrorAfterTenMinutes")
	{
		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 120.0f;
		settings.mMaxStepsPerFrame = 10;
		FixedTimestepUpdater updater(settings);

		// Simulate 10 minutes of 60 Hz rendering with slightly varying frame times
		const float frame_times[] = { 1.0f / 59.7f, 1.0f / 60.3f, 1.0f / 60.0f, 1.0f / 61.1f };
		const uint frame_count = 60 * 60 * 10;
		double wall_clock_time = 0.0;
		for (uint frame = 0; frame < frame_count; ++frame)
		{
			float frame_time = frame_times[frame % 4];
			wall_clock_time += double(frame_time);
			updater.Update(frame_time, [](float) { });
		}

		// The simulated time stays within a single fixed step of the wall clock time that was fed
		// in: the double precision accumulator never drifts and the alpha always remains in range
		CHECK(updater.GetInterpolationAlpha() >= 0.0f);
		CHECK(updater.GetInterpolationAlpha() <= 1.0f);

		double error = abs(updater.GetStats().mTotalSimulatedTime - wall_clock_time);
		CHECK(error <= 1.0 / double(settings.mUpdateFrequency));
	}

	TEST_CASE("TestCalculateMaxStepsForBudget")
	{
		// A 1.2 ms step and a 4 ms frame budget allow 3 steps
		CHECK(FixedTimestepUpdater::CalculateMaxStepsForBudget(0.0012f, 0.004f) == 3);

		// The result is never less than 1 even when a single step exceeds the budget
		CHECK(FixedTimestepUpdater::CalculateMaxStepsForBudget(0.01f, 0.004f) == 1);
	}

	TEST_CASE("TestInterpolatedTransform")
	{
		InterpolatedTransform transform(RVec3(0, 0, 0), Quat::sIdentity());

		transform.Shift();
		transform.SetCurrent(RVec3(10, 0, 0), Quat::sIdentity());

		// Alpha 0 and 1 reproduce the bracketing physics states exactly
		CHECK(transform.GetInterpolatedPosition(0.0f) == RVec3(0, 0, 0));
		CHECK(transform.GetInterpolatedPosition(1.0f) == RVec3(10, 0, 0));

		// Midway gives the halfway position
		RVec3 mid = transform.GetInterpolatedPosition(0.5f);
		CHECK_APPROX_EQUAL(float(mid.GetX()), 5.0f);

		// The interpolated rotation stays normalized for every alpha
		for (float alpha = 0.0f; alpha <= 1.0f; alpha += 0.1f)
			CHECK(transform.GetInterpolatedRotation(alpha).IsNormalized());

		// Reset snaps both slots so a teleport does not get interpolated across the map
		transform.Reset(RVec3(100, 0, 0), Quat::sIdentity());
		CHECK(transform.GetInterpolatedPosition(0.0f) == RVec3(100, 0, 0));
		CHECK(transform.GetInterpolatedPosition(1.0f) == RVec3(100, 0, 0));
	}
}
