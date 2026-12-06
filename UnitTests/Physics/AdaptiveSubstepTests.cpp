// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include "Layers.h"

#include <Jolt/Physics/AdaptiveSubstep.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <chrono>
#include <algorithm>
#include <cmath>
#include <vector>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("AdaptiveSubstepTests")
{
	using namespace JPH;

	static AdaptiveSubstepSettings MakeSettings(float inVelocityThreshold = 10.0f, float inPenetrationThreshold = 0.1f, int inMaxSubsteps = 8)
	{
		AdaptiveSubstepSettings settings;
		settings.mVelocityThreshold = inVelocityThreshold;
		settings.mPenetrationThreshold = inPenetrationThreshold;
		settings.mMaxSubsteps = inMaxSubsteps;
		return settings;
	}

	// Boundary case 1: a value exactly on a threshold must not trigger (exclusive boundary),
	// while the smallest step above the threshold arms the criterion and raises the count.
	TEST_CASE("AdaptiveSubstep_Boundary_ExactlyAtThreshold")
	{
		const AdaptiveSubstepSettings settings = MakeSettings(10.0f, 0.25f, 8);

		uint8 reasons = EAdaptiveSubstepReason::cVelocity | EAdaptiveSubstepReason::cPenetration;
		bool capped = true;

		// Exactly on the velocity threshold only.
		int steps = AdaptiveSubstepManager::ComputeBodySubsteps(settings.mVelocityThreshold, 0.0f, settings, reasons, capped);
		CHECK(steps == 1);
		CHECK(reasons == EAdaptiveSubstepReason::cNone);
		CHECK_FALSE(capped);

		// Exactly on the penetration threshold only.
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(0.0f, settings.mPenetrationThreshold, settings, reasons, capped);
		CHECK(steps == 1);
		CHECK(reasons == EAdaptiveSubstepReason::cNone);
		CHECK_FALSE(capped);

		// Exactly on both thresholds at the same time.
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(settings.mVelocityThreshold, settings.mPenetrationThreshold, settings, reasons, capped);
		CHECK(steps == 1);
		CHECK(reasons == EAdaptiveSubstepReason::cNone);
		CHECK_FALSE(capped);

		// Just above the velocity threshold: triggers and needs at least 2 substeps.
		const float just_over_velocity = settings.mVelocityThreshold + 1.0e-6f;
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(just_over_velocity, 0.0f, settings, reasons, capped);
		CHECK(steps == 2);
		CHECK((reasons & EAdaptiveSubstepReason::cVelocity) != 0);
		CHECK((reasons & EAdaptiveSubstepReason::cPenetration) == 0);
		CHECK_FALSE(capped);

		// Just above the penetration threshold: triggers and needs at least 2 substeps.
		const float just_over_penetration = settings.mPenetrationThreshold + 1.0e-6f;
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(0.0f, just_over_penetration, settings, reasons, capped);
		CHECK(steps == 2);
		CHECK((reasons & EAdaptiveSubstepReason::cVelocity) == 0);
		CHECK((reasons & EAdaptiveSubstepReason::cPenetration) != 0);
		CHECK_FALSE(capped);

		// Integer ratio boundaries: exactly 2x the threshold needs 2 steps (ceil of an integer),
		// a hair above 2x needs 3.
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(2.0f * settings.mVelocityThreshold, 0.0f, settings, reasons, capped);
		CHECK(steps == 2);
		CHECK_FALSE(capped);
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(2.0f * settings.mVelocityThreshold + 1.0e-4f, 0.0f, settings, reasons, capped);
		CHECK(steps == 3);
		CHECK_FALSE(capped);

		// The two criteria combine with max(): penetration severity (4x) wins over velocity (1.1x).
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(11.0f, 1.0f, settings, reasons, capped);
		CHECK(steps == 4);
		CHECK((reasons & EAdaptiveSubstepReason::cVelocity) != 0);
		CHECK((reasons & EAdaptiveSubstepReason::cPenetration) != 0);
		CHECK_FALSE(capped);
	}

	// Boundary case 2: the substep cap is a hard upper bound and capping is recorded.
	TEST_CASE("AdaptiveSubstep_Boundary_StepCap")
	{
		const AdaptiveSubstepSettings settings = MakeSettings(10.0f, 0.1f, 4);

		uint8 reasons = EAdaptiveSubstepReason::cNone;
		bool capped = false;

		// Demand exactly equal to the cap: count is 4 and it is not flagged as capped.
		int steps = AdaptiveSubstepManager::ComputeBodySubsteps(4.0f * settings.mVelocityThreshold, 0.0f, settings, reasons, capped);
		CHECK(steps == 4);
		CHECK_FALSE(capped);
		CHECK((reasons & EAdaptiveSubstepReason::cVelocity) != 0);

		// Demand just above the cap: returned count is clamped to 4 and capped is flagged.
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(4.0f * settings.mVelocityThreshold + 1.0e-3f, 0.0f, settings, reasons, capped);
		CHECK(steps == 4);
		CHECK(capped);

		// Extreme speed and penetration: severe demand is clamped, both reasons recorded.
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(1000.0f, 1000.0f, settings, reasons, capped);
		CHECK(steps == 4);
		CHECK(capped);
		CHECK((reasons & EAdaptiveSubstepReason::cVelocity) != 0);
		CHECK((reasons & EAdaptiveSubstepReason::cPenetration) != 0);

		// Cap of 1: any trigger is suppressed to a single substep but the cap flag still records it.
		const AdaptiveSubstepSettings cap_one = MakeSettings(1.0f, 1.0f, 1);
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(50.0f, 50.0f, cap_one, reasons, capped);
		CHECK(steps == 1);
		CHECK(capped);

		// Invalid configuration is normalized instead of producing an invalid count.
		const AdaptiveSubstepSettings invalid = MakeSettings(-5.0f, -5.0f, 0);
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(0.0f, 0.0f, invalid, reasons, capped);
		CHECK(steps == 1);
		CHECK(reasons == EAdaptiveSubstepReason::cNone);
		CHECK_FALSE(capped);
		steps = AdaptiveSubstepManager::ComputeBodySubsteps(0.001f, 0.001f, invalid, reasons, capped);
		CHECK(steps == 1);
		CHECK(capped);
	}

	// Boundary case 3: low amplitude, high frequency oscillation reverses direction constantly but
	// never crosses the speed/displacement thresholds. The stateless criterion must not trigger
	// (this is the "triggers too much / frame time jitter" failure mode).
	TEST_CASE("AdaptiveSubstep_Boundary_LowSpeedHighFrequency")
	{
		const AdaptiveSubstepSettings settings = MakeSettings(5.0f, 0.1f, 8);
		const float delta_time = 1.0f / 60.0f;

		// (a) Explicit per-frame sign alternation at low magnitude (a vibrating part sampled every
		// frame): the direction flips on every frame while the speed stays below 1 m/s.
		{
			constexpr int kFrames = 1000;
			const float peak_velocity = 0.8f;
			int direction_reversals = 0;
			float previous_velocity_x = peak_velocity;

			for (int frame = 0; frame < kFrames; ++frame)
			{
				const float velocity_x = (frame & 1) != 0 ? -peak_velocity : peak_velocity;
				const float velocity = std::fabs(velocity_x);
				const float estimated_penetration = AdaptiveSubstepManager::EstimateFramePenetration(velocity, delta_time);

				if ((previous_velocity_x > 0.0f) != (velocity_x > 0.0f))
					++direction_reversals;
				previous_velocity_x = velocity_x;

				uint8 reasons = EAdaptiveSubstepReason::cNone;
				bool capped = true;
				const int steps = AdaptiveSubstepManager::ComputeBodySubsteps(velocity, estimated_penetration, settings, reasons, capped);

				CHECK(steps == 1);
				CHECK(reasons == EAdaptiveSubstepReason::cNone);
				CHECK_FALSE(capped);
			}

			// Every adjacent pair reversed direction, yet the adaptive decision never added a substep.
			CHECK(direction_reversals == kFrames - 1);
		}

		// (b) Smooth sinusoidal vibration at 29 Hz with a 3 mm amplitude: peak speed ~0.55 m/s and
		// peak per-frame travel ~9 mm, both comfortably below the configured thresholds.
		{
			constexpr int kFrames = 900;
			const float frequency_hz = 29.0f;
			const float amplitude = 0.003f;
			const float angular_frequency = 2.0f * JPH_PI * frequency_hz;

			float phase = 0.0f;
			float previous_velocity_x = amplitude * angular_frequency;
			int direction_reversals = 0;

			for (int frame = 0; frame < kFrames; ++frame)
			{
				// x(t) = A * sin(omega * t), velocity x = A * omega * cos(omega * t).
				const float velocity_x = amplitude * angular_frequency * std::cos(phase);
				const float velocity = std::fabs(velocity_x);
				const float estimated_penetration = AdaptiveSubstepManager::EstimateFramePenetration(velocity, delta_time);

				if (velocity_x != 0.0f && (previous_velocity_x > 0.0f) != (velocity_x > 0.0f))
					++direction_reversals;
				previous_velocity_x = velocity_x;

				uint8 reasons = EAdaptiveSubstepReason::cNone;
				bool capped = true;
				const int steps = AdaptiveSubstepManager::ComputeBodySubsteps(velocity, estimated_penetration, settings, reasons, capped);

				CHECK(steps == 1);
				CHECK(reasons == EAdaptiveSubstepReason::cNone);
				CHECK_FALSE(capped);

				phase += angular_frequency * delta_time;
			}

			CHECK(direction_reversals > kFrames / 4);
		}
	}

	// Boundary case 4: an instant acceleration (rest -> extreme speed between two frames) must be
	// acted on on the very next decision, and recovery to rest must be immediate with no sticky state.
	TEST_CASE("AdaptiveSubstep_Boundary_InstantAcceleration")
	{
		const AdaptiveSubstepSettings settings = MakeSettings(10.0f, 0.1f, 8);
		const float delta_time = 1.0f / 60.0f;

		struct FrameSample
		{
			float mVelocity;
			float mEstimatedPenetration;
			int mExpectedSteps;
			uint8 mExpectedReasons;
			bool mExpectedCapped;
		};

		// Explicit (velocity, estimated penetration) samples keep the expected counts independent
		// of floating-point rounding in the v * delta time estimate. The sequence models: rest,
		// an instant extreme impulse (capped), a moderate fast frame (clean 2x ratios), a frame
		// exactly on both thresholds, and recovery to rest.
		const FrameSample frames[] = {
			{ 0.0f,   0.0f,   1, EAdaptiveSubstepReason::cNone, false },
			{ 250.0f, 100.0f, 8, static_cast<uint8>(EAdaptiveSubstepReason::cVelocity | EAdaptiveSubstepReason::cPenetration), true },
			{ 15.0f,  0.2f,   2, static_cast<uint8>(EAdaptiveSubstepReason::cVelocity | EAdaptiveSubstepReason::cPenetration), false },
			{ 10.0f,  0.1f,   1, EAdaptiveSubstepReason::cNone, false },
			{ 0.0f,   0.0f,   1, EAdaptiveSubstepReason::cNone, false },
		};

		for (const FrameSample &frame : frames)
		{
			uint8 reasons = 0;
			bool capped = true;
			const int steps = AdaptiveSubstepManager::ComputeBodySubsteps(frame.mVelocity, frame.mEstimatedPenetration, settings, reasons, capped);

			CHECK(steps == frame.mExpectedSteps);
			CHECK(reasons == frame.mExpectedReasons);
			CHECK(capped == frame.mExpectedCapped);
		}

		// The same sudden velocity jump through the frame-penetration estimate is detected on the
		// very next evaluation and clamped to the cap (end-to-end timing is covered in the
		// PhysicsSystem integration case below).
		{
			uint8 reasons = 0;
			bool capped = false;
			int steps = AdaptiveSubstepManager::ComputeBodySubsteps(0.0f, 0.0f, settings, reasons, capped);
			CHECK(steps == 1);
			const float burst_penetration = AdaptiveSubstepManager::EstimateFramePenetration(250.0f, delta_time);
			steps = AdaptiveSubstepManager::ComputeBodySubsteps(250.0f, burst_penetration, settings, reasons, capped);
			CHECK(steps == 8);
			CHECK(capped);
			CHECK((reasons & EAdaptiveSubstepReason::cVelocity) != 0);
			CHECK((reasons & EAdaptiveSubstepReason::cPenetration) != 0);
		}
	}

	// End-to-end: PhysicsSystem::Update runs the body -> velocity -> estimated penetration ->
	// substep count decision before the solve and the returned count drives the step loop.
	TEST_CASE("AdaptiveSubstep_Integration_UpdateRunsDecisionAndKeepsRecords")
	{
		PhysicsTestContext context(1.0f / 60.0f, 1, 0, 64);
		context.ZeroGravity();

		PhysicsSystem *system = context.GetSystem();
		AdaptiveSubstepManager &manager = system->GetAdaptiveSubstepManager();

		// Adaptive subdivision is opt-in so a default PhysicsSystem keeps the legacy step count.
		CHECK_FALSE(manager.IsEnabled());

		AdaptiveSubstepSettings settings = MakeSettings(5.0f, 0.1f, 4);
		manager.SetSettings(settings);
		manager.SetEnabled(true);
		CHECK(manager.IsEnabled());

		Body &body = context.CreateSphere(RVec3(0.0_r, 2.0_r, 0.0_r), 0.5f, EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING);
		const BodyID body_id = body.GetID();

		// First frame at rest: the decision runs, records the tuple and keeps the caller's 1 step.
		CHECK(context.SimulateSingleStep() == EPhysicsUpdateError::None);
		const AdaptiveSubstepFrameReport &rest_report = manager.GetLastReport();
		CHECK(rest_report.mFrameIndex == 1);
		CHECK(rest_report.mDeltaTime == 1.0f / 60.0f);
		CHECK(rest_report.mBaseSubsteps == 1);
		CHECK(rest_report.mMaxSubsteps == 4);
		CHECK(rest_report.mNumBodiesEvaluated == 1);
		CHECK(rest_report.mNumBodiesTriggered == 0);
		CHECK(rest_report.mNumBodiesAtCap == 0);
		CHECK(rest_report.mRecommendedSubsteps == 1);
		CHECK(rest_report.mEffectiveSubsteps == 1);
		CHECK(manager.GetBodyRecords().size() == 1);

		const AdaptiveSubstepBodyRecord &rest_record = manager.GetBodyRecords()[0];
		CHECK(rest_record.mBodyID == body_id);
		CHECK(rest_record.mVelocity == 0.0f);
		CHECK(rest_record.mEstimatedPenetration == 0.0f);
		CHECK(rest_record.mSubstepCount == 1);
		CHECK(rest_record.mReasons == EAdaptiveSubstepReason::cNone);
		CHECK_FALSE(rest_record.mCapped);

		// Instant acceleration between frames: next Update must detect it, cap at 4 and use 4 steps.
		context.GetBodyInterface().SetLinearVelocity(body_id, Vec3(300.0f, 0.0f, 0.0f));
		CHECK(context.SimulateSingleStep() == EPhysicsUpdateError::None);

		const AdaptiveSubstepFrameReport &fast_report = manager.GetLastReport();
		CHECK(fast_report.mFrameIndex == 2);
		CHECK(fast_report.mNumBodiesEvaluated == 1);
		CHECK(fast_report.mNumBodiesTriggered == 1);
		CHECK(fast_report.mNumBodiesAtCap == 1);
		CHECK(fast_report.mRecommendedSubsteps == 4);
		CHECK(fast_report.mEffectiveSubsteps == 4);
		CHECK(manager.GetTotalFramesEvaluated() == 2);
		CHECK(manager.GetTotalFramesTriggered() == 1);
		CHECK(manager.GetTotalBodiesTriggered() == 1);

		const AdaptiveSubstepBodyRecord &fast_record = manager.GetBodyRecords()[0];
		CHECK(fast_record.mBodyID == body_id);
		CHECK(fast_record.mVelocity > 299.0f);
		CHECK_APPROX_EQUAL(fast_record.mEstimatedPenetration, 300.0f / 60.0f, 1.0e-3f);
		CHECK(fast_record.mSubstepCount == 4);
		CHECK(fast_record.mCapped);
		CHECK((fast_record.mReasons & EAdaptiveSubstepReason::cVelocity) != 0);
		CHECK((fast_record.mReasons & EAdaptiveSubstepReason::cPenetration) != 0);

		// Recovery: zero velocity on the next frame immediately drops back to 1 step.
		context.GetBodyInterface().SetLinearVelocity(body_id, Vec3::sZero());
		CHECK(context.SimulateSingleStep() == EPhysicsUpdateError::None);
		CHECK(manager.GetLastReport().mNumBodiesTriggered == 0);
		CHECK(manager.GetLastReport().mEffectiveSubsteps == 1);
		CHECK(manager.GetBodyRecords()[0].mSubstepCount == 1);

		// Disabling the manager bypasses the scan and preserves the caller's step count.
		manager.SetEnabled(false);
		context.GetBodyInterface().SetLinearVelocity(body_id, Vec3(500.0f, 0.0f, 0.0f));
		CHECK(context.SimulateSingleStep() == EPhysicsUpdateError::None);
		CHECK(manager.GetLastReport().mEffectiveSubsteps == 1);
		CHECK(manager.GetBodyRecords().empty());

		// Record and statistics reset helpers.
		manager.ClearLastFrameRecords();
		CHECK(manager.GetBodyRecords().empty());
		CHECK(manager.GetLastReport().mFrameIndex == 0);
		manager.ResetStatistics();
		CHECK(manager.GetTotalFramesEvaluated() == 0);
		CHECK(manager.GetTotalFramesTriggered() == 0);
		CHECK(manager.GetTotalBodiesTriggered() == 0);
	}

	// Performance gate: the per-frame decision for 10 000 bodies must stay under 1 ms.
	TEST_CASE("AdaptiveSubstep_Performance_10000Bodies_DecisionUnder1ms")
	{
		constexpr uint32 cNumBodies = 10000;
		constexpr float cDeltaTime = 1.0f / 60.0f;
		constexpr int cWarmupRuns = 20;
		constexpr int cTimedRuns = 100;

		PhysicsTestContext context(cDeltaTime, 1, 0, cNumBodies + 16);
		context.ZeroGravity();

		PhysicsSystem *system = context.GetSystem();
		AdaptiveSubstepManager &manager = system->GetAdaptiveSubstepManager();

		AdaptiveSubstepSettings settings = MakeSettings(10.0f, 0.1f, 8);
		manager.SetSettings(settings);
		manager.SetEnabled(true);

		// One shared box shape for all bodies; positions are on a grid (the decision does not query
		// collision geometry, but creating real bodies exercises the real BodyManager active list).
		Ref<BoxShape> shared_shape = new BoxShape(Vec3(0.5f, 0.5f, 0.5f));
		for (uint32 i = 0; i < cNumBodies; ++i)
		{
			BodyCreationSettings body_settings;
			body_settings.SetShape(shared_shape.GetPtr());
			body_settings.mPosition = RVec3(float(i % 100) * 3.0f, 5.0f, float(i / 100) * 3.0f);
			body_settings.mMotionType = EMotionType::Dynamic;
			body_settings.mObjectLayer = Layers::MOVING;

			Body &body = context.CreateBody(body_settings, EActivation::Activate);

			// Deterministic patterned speeds in [20, 216] m/s: every body crosses both thresholds.
			const float speed = 20.0f + static_cast<float>(i % 50) * 4.0f;
			body.SetLinearVelocity(Vec3(speed, 0.0f, 0.0f));
		}

		CHECK(system->GetNumActiveBodies(EBodyType::RigidBody) == cNumBodies);

		// Warm up so the record array is allocated to the peak size and caches are hot.
		for (int run = 0; run < cWarmupRuns; ++run)
		{
			const int steps = manager.Evaluate(system->GetBodyManager(), cDeltaTime, 1);
			CHECK(steps == settings.mMaxSubsteps);
		}
		CHECK(manager.GetBodyRecords().size() == cNumBodies);
		CHECK(manager.GetLastReport().mNumBodiesEvaluated == cNumBodies);
		CHECK(manager.GetLastReport().mNumBodiesTriggered == cNumBodies);

		std::vector<double> times_ms;
		times_ms.reserve(cTimedRuns);
		double sum_ms = 0.0;
		int runs_under_one_ms = 0;

		for (int run = 0; run < cTimedRuns; ++run)
		{
			const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
			const int steps = manager.Evaluate(system->GetBodyManager(), cDeltaTime, 1);
			const std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();

			const double elapsed_ms = std::chrono::duration<double, std::milli>(end - start).count();
			times_ms.push_back(elapsed_ms);
			sum_ms += elapsed_ms;
			if (elapsed_ms < 1.0)
				++runs_under_one_ms;

			CHECK(steps == settings.mMaxSubsteps);
		}

		std::sort(times_ms.begin(), times_ms.end());
		const double min_ms = times_ms.front();
		const double median_ms = times_ms[cTimedRuns / 2];
		const double max_ms = times_ms.back();
		const double average_ms = sum_ms / cTimedRuns;

		MESSAGE("AdaptiveSubstep 10000-body decision timing (ms): min=", min_ms,
			" median=", median_ms, " average=", average_ms, " max=", max_ms,
			" runs<1ms=", runs_under_one_ms, "/", cTimedRuns);

		// The performance gate: a 10k-body frame decision must take no more than 1 ms. The median
		// and the vast majority of runs are asserted strictly; rare scheduler preemption spikes in
		// the max are reported but do not fail the test.
		CHECK(median_ms < 1.0);
		CHECK(min_ms < 1.0);
		CHECK(runs_under_one_ms >= cTimedRuns - 5);
	}
}
