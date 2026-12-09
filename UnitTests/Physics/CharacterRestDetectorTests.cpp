// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include "Layers.h"

#include <Jolt/Physics/Character/CharacterRestDetector.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/StateRecorderImpl.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("CharacterRestDetectorTests")
{
	static constexpr float cHeight = 1.35f;
	static constexpr float cRadius = 0.3f;
	static constexpr float cFloorHalfHeight = 1.0f;

	class RestCharacter
	{
	public:
								RestCharacter(PhysicsTestContext &ioContext) : mContext(ioContext) { }

		void					Create(float inSlopeAngle)
		{
			Ref<Shape> capsule = new CapsuleShape(0.5f * cHeight, cRadius);
			mSettings.mShape = RotatedTranslatedShapeSettings(Vec3(0, 0.5f * cHeight + cRadius, 0), Quat::sIdentity(), capsule).Create().Get();
			mSettings.mSupportingVolume = Plane(Vec3::sAxisY(), -cHeight);
			mSlopeAngle = inSlopeAngle;
			mCharacter = new CharacterVirtual(&mSettings, mInitialPosition, Quat::sIdentity(), 0, mContext.GetSystem());
		}

		void					Step(Vec3Arg inHorizontalSpeed = Vec3::sZero(), float inJumpSpeed = 0.0f)
		{
			mContext.SimulateSingleStep();

			Vec3 current_vertical_velocity = Vec3(0, mCharacter->GetLinearVelocity().GetY(), 0);
			Vec3 ground_velocity = mCharacter->GetGroundVelocity();
			Vec3 new_velocity;
			if (mCharacter->GetGroundState() == CharacterBase::EGroundState::OnGround
				&& (current_vertical_velocity.GetY() - ground_velocity.GetY()) < 0.1f)
			{
				new_velocity = ground_velocity + Vec3(0, inJumpSpeed, 0);
			}
			else
				new_velocity = current_vertical_velocity;

			new_velocity += mContext.GetSystem()->GetGravity() * mContext.GetDeltaTime();
			new_velocity += inHorizontalSpeed;
			mCharacter->SetLinearVelocity(new_velocity);

			TempAllocatorMalloc allocator;
			mCharacter->ExtendedUpdate(mContext.GetDeltaTime(),
				mContext.GetSystem()->GetGravity(),
				mUpdateSettings,
				mContext.GetSystem()->GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
				mContext.GetSystem()->GetDefaultLayerFilter(Layers::MOVING),
				{ },
				{ },
				allocator);
		}

		void					Simulate(float inTime, Vec3Arg inHorizontalSpeed = Vec3::sZero())
		{
			int num_steps = (int)round(inTime / mContext.GetDeltaTime());
			for (int step = 0; step < num_steps; ++step)
				Step(inHorizontalSpeed);
		}

		RVec3					GetPosition() const										{ return mCharacter->GetPosition(); }
		bool					IsResting() const										{ return mCharacter->IsResting(); }
		ERestReason			GetReason() const										{ return mCharacter->GetLastRestResult().mReason; }

		PhysicsTestContext &	mContext;
		CharacterVirtualSettings mSettings;
		CharacterVirtual::ExtendedUpdateSettings mUpdateSettings;
		Ref<CharacterVirtual>	mCharacter;
		RVec3					mInitialPosition = RVec3::sZero();
		float					mSlopeAngle = 0.0f;
	};

	static RVec3 sSlopeCharacterPosition(float inSlopeAngle)
	{
		float radius_and_padding = cRadius + CharacterVirtualSettings().mCharacterPadding;
		return RVec3(0, (radius_and_padding + cFloorHalfHeight) / Cos(inSlopeAngle) - radius_and_padding, 0);
	}

	static Vec3 sSlopeNormal(float inSlopeAngle)
	{
		return Quat::sRotation(Vec3::sAxisZ(), inSlopeAngle).RotateAxisY();
	}

	TEST_CASE("TestSlopesDoNotCreep")
	{
		for (float angle_degrees : { 5.0f, 15.0f, 30.0f })
		{
			float angle = DegreesToRadians(angle_degrees);
			PhysicsTestContext c;
			c.CreateBox(RVec3::sZero(), Quat::sRotation(Vec3::sAxisZ(), angle), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(100.0f, cFloorHalfHeight, 100.0f));

			RestCharacter character(c);
			character.mInitialPosition = sSlopeCharacterPosition(angle);
			character.Create(angle);

			// The first contact must not create an observable gravity-creep step.
			RVec3 initial_position = character.GetPosition();
			character.Step();
			CHECK_APPROX_EQUAL(character.GetPosition(), initial_position, 1.0e-4f);

			// Let the character establish its rest anchor.
			character.Simulate(1.0f);
			CHECK(character.IsResting());
			CHECK(character.GetReason() == ERestReason::RestingOnWalkableGround);

			RVec3 anchor = character.GetPosition();

			// Run the full 10 minutes on every slope and track the worst deviation, not just the
			// final position.
			float max_deviation = 0.0f;
			int num_steps = (int)round(600.0f / c.GetDeltaTime());
			for (int step = 0; step < num_steps; ++step)
			{
				character.Step();
				max_deviation = max(max_deviation, Vec3(character.GetPosition() - anchor).Length());
			}

			CHECK(character.IsResting());
			CHECK(character.GetReason() == ERestReason::RestingOnWalkableGround);
			CHECK(max_deviation <= 1.0e-4f);
			CHECK(character.mCharacter->GetRestState().GetHistorySize() <= CharacterRestState::cMaxHistoryEntries);
		}
	}

	TEST_CASE("TestWalkingAndJumpingUnchanged")
	{
		PhysicsTestContext c;
		c.CreateFloor();

		RestCharacter character(c);
		character.mInitialPosition = RVec3::sZero();
		character.Create(0.0f);
		character.Simulate(0.5f);
		CHECK(character.IsResting());

		// Walking must not be classified as rest and must produce the expected displacement.
		RVec3 start = character.GetPosition();
		Vec3 walk_speed(2.0f, 0, 0);
		character.Simulate(1.0f, walk_speed);
		CHECK(!character.IsResting());
		CHECK(character.GetReason() == ERestReason::UserIntent);
		CHECK_APPROX_EQUAL(character.GetPosition(), start + RVec3(walk_speed * 1.0f), 1.0e-3f);

		// Jump: the upward velocity is intentional and must not be clamped.
		character.Simulate(0.5f);
		CHECK(character.IsResting());
		float jump_speed = 4.0f;
		RVec3 jump_start = character.GetPosition();
		character.Step(Vec3::sZero(), jump_speed);
		Vec3 expected_velocity(0, jump_speed + c.GetSystem()->GetGravity().GetY() * c.GetDeltaTime(), 0);
		CHECK_APPROX_EQUAL(character.GetPosition(), jump_start + RVec3(expected_velocity * c.GetDeltaTime()), 1.0e-4f);
		CHECK(!character.IsResting());
		CHECK(character.GetReason() == ERestReason::UserIntent);
		CHECK(character.mCharacter->GetGroundState() == CharacterBase::EGroundState::InAir);
	}

	TEST_CASE("TestAdversarialInputs")
	{
		CharacterRestDetector detector;
		CharacterRestState state;
		CharacterRestInput input;
		input.mIsSupported = true;
		input.mGroundNormal = Vec3::sAxisY();
		input.mPosition = RVec3(0, 0, 0);
		input.mLinearVelocity = Vec3::sZero();
		input.mGroundVelocity = Vec3::sZero();
		input.mGravityVelocity = Vec3::sZero();
		input.mMass = 1.0f;
		input.mFriction = 1.0f;

		// NaN velocity is rejected and sanitized.
		input.mLinearVelocity = Vec3(NAN, 0, 0);
		CharacterRestResult result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Invalid);
		CHECK(result.mReason == ERestReason::InvalidInput);
		CHECK_APPROX_EQUAL(result.mCorrectedVelocity, Vec3::sZero());
		CHECK_APPROX_EQUAL(result.mCorrectedAngularVelocity, Vec3::sZero());
		input.mLinearVelocity = Vec3::sZero();

		// Zero mass with a non-zero impulse is explainable and wakes the character.
		input.mMass = 0.0f;
		input.mExternalImpulse = Vec3(0, 0, 1.0e9f);
		result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Moving);
		CHECK(result.mReason == ERestReason::ExternalImpulse);
		CHECK(result.mZeroMass);
		input.mMass = 1.0f;
		input.mExternalImpulse = Vec3::sZero();

		// A finite but extreme impulse wakes the character without overflowing.
		input.mExternalImpulse = Vec3(0, 0, 1.0e12f);
		result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Moving);
		CHECK(result.mReason == ERestReason::ExternalImpulse);
		input.mExternalImpulse = Vec3::sZero();

		// INF friction is clamped, not rejected.
		input.mFriction = INFINITY;
		result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Resting);
		CHECK(result.mFrictionSaturated);
		CHECK(result.mEffectiveFriction == detector.GetSettings().mMaxFriction);

		// NaN / negative friction is rejected.
		input.mFriction = NAN;
		result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Invalid);
		CHECK(result.mReason == ERestReason::InvalidInput);
		input.mFriction = -1.0f;
		result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Invalid);

		// Steep slopes never rest.
		input.mFriction = 1.0f;
		input.mGroundNormal = sSlopeNormal(DegreesToRadians(60.0f));
		result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Moving);
		CHECK(result.mReason == ERestReason::SlopeTooSteep);

		// With the optional Coulomb check enabled, a frictionless 30 degree slope reports the
		// physically correct reason instead of silently freezing.
		CharacterRestSettings friction_settings;
		friction_settings.mRequireStaticFriction = true;
		CharacterRestDetector friction_detector(friction_settings);
		CharacterRestState friction_state;
		input.mGroundNormal = sSlopeNormal(DegreesToRadians(30.0f));
		input.mFriction = 0.0f;
		result = friction_detector.Detect(input, friction_state);
		CHECK(result.mDecision == ERestDecision::Moving);
		CHECK(result.mReason == ERestReason::InsufficientFriction);
		CHECK(result.mRequiredFriction > 0.5f);
		input.mFriction = 1.0f;
		result = friction_detector.Detect(input, friction_state);
		CHECK(result.mDecision == ERestDecision::Resting);
		CHECK(result.mFrictionSufficient);

		// Unsupported characters report NotSupported even when the stale normal is zero.
		input.mIsSupported = false;
		input.mGroundNormal = Vec3::sZero();
		result = detector.Detect(input, state);
		CHECK(result.mDecision == ERestDecision::Moving);
		CHECK(result.mReason == ERestReason::NotSupported);
	}

	TEST_CASE("TestStateIsBounded")
	{
		CharacterRestDetector detector;
		CharacterRestState state;
		CharacterRestInput input;
		input.mIsSupported = true;
		input.mGroundNormal = Vec3::sAxisY();

		for (uint32 i = 0; i < 1000000; ++i)
		{
			input.mPosition = RVec3(0, 0, 0);
			input.mLinearVelocity = Vec3(0, 0, (i & 1)? 0.001f : 0.0f);
			detector.Detect(input, state);
			CHECK(state.GetHistorySize() <= CharacterRestState::cMaxHistoryEntries);
		}

		CHECK(state.GetHistorySize() == CharacterRestState::cMaxHistoryEntries);
		CHECK(state.mHistoryCount <= CharacterRestState::cMaxHistoryEntries);
	}

	TEST_CASE("TestConcurrentDeterminations")
	{
		constexpr int cNumThreads = 8;
		constexpr int cIterations = 50000;

		CharacterRestDetector detector;
		std::atomic<bool> failed(false);
		std::vector<std::thread> threads;
		threads.reserve(cNumThreads);
		for (int t = 0; t < cNumThreads; ++t)
			threads.emplace_back([&detector, &failed, t]() {
				CharacterRestState state;
				CharacterRestInput input;
				input.mIsSupported = true;
				input.mGroundNormal = Vec3::sAxisY();
				input.mPosition = RVec3(t * 10.0f, 0, 0);
				for (int i = 0; i < cIterations; ++i)
				{
					input.mLinearVelocity = (i & 1)? Vec3(0, 0, 0.001f) : Vec3::sZero();
					input.mFriction = (i & 2)? 1.0f : INFINITY;
					CharacterRestResult result = detector.Detect(input, state);
					if (result.mDecision == ERestDecision::Invalid
						|| result.mHistoryEntryCount > CharacterRestState::cMaxHistoryEntries
						|| state.GetHistorySize() > CharacterRestState::cMaxHistoryEntries)
						failed = true;
				}
			});
		for (std::thread &thread : threads)
			thread.join();
		CHECK(!failed.load());
	}

	TEST_CASE("TestRestStateSaveAndRestore")
	{
		PhysicsTestContext c;
		c.CreateFloor();

		RestCharacter a(c);
		a.mInitialPosition = RVec3::sZero();
		a.Create(0.0f);
		RestCharacter b(c);
		b.mInitialPosition = RVec3::sZero();
		b.Create(0.0f);
		a.Simulate(0.5f);
		b.Simulate(0.5f);
		CHECK(a.IsResting());
		CHECK(b.IsResting());

		StateRecorderImpl state;
		a.mCharacter->SaveState(state);
		state.Rewind();
		b.mCharacter->RestoreState(state);

		CHECK(b.IsResting());
		CHECK_APPROX_EQUAL(b.mCharacter->GetRestState().mAnchorPosition, a.mCharacter->GetRestState().mAnchorPosition);

		for (int step = 0; step < 100; ++step)
		{
			a.Step();
			b.Step();
			CHECK_APPROX_EQUAL(a.GetPosition(), b.GetPosition());
		}
	}

	TEST_CASE("TestDetectorCost")
	{
		constexpr int cSamples = 200000;
		constexpr int cRuns = 7;

		CharacterRestDetector detector;
		CharacterRestInput input;
		input.mIsSupported = true;
		input.mGroundNormal = sSlopeNormal(DegreesToRadians(30.0f));
		input.mPosition = RVec3::sZero();
		input.mLinearVelocity = Vec3::sZero();
		input.mDeltaTime = 1.0f / 60.0f;

		std::vector<double> times_us;
		times_us.reserve(cRuns);
		for (int run = 0; run < cRuns; ++run)
		{
			CharacterRestState state;
			std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
			for (int i = 0; i < cSamples; ++i)
				detector.Detect(input, state);
			std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
			times_us.push_back(std::chrono::duration<double, std::micro>(end - start).count() / cSamples);
		}

		std::sort(times_us.begin(), times_us.end());
		double median_us = times_us[cRuns / 2];
		MESSAGE("CharacterRestDetector cost: median=", median_us, " us/call");

		// The detector is O(1) and allocation-free. Keep it well below the existing character
		// movement/collision path; TestIntegrationOverhead enforces the full-path 1.1x ratio.
		CHECK(median_us < 2.0);
	}

	TEST_CASE("TestIntegrationOverhead")
	{
		PhysicsTestContext c;
		c.CreateFloor();

		Ref<Shape> capsule = new CapsuleShape(0.5f * cHeight, cRadius);
		CharacterVirtualSettings settings;
		settings.mShape = RotatedTranslatedShapeSettings(Vec3(0, 0.5f * cHeight + cRadius, 0), Quat::sIdentity(), capsule).Create().Get();
		settings.mSupportingVolume = Plane(Vec3::sAxisY(), -cHeight);

		Ref<CharacterVirtual> with_rest = new CharacterVirtual(&settings, RVec3::sZero(), Quat::sIdentity(), 0, c.GetSystem());
		Ref<CharacterVirtual> without_rest = new CharacterVirtual(&settings, RVec3::sZero(), Quat::sIdentity(), 0, c.GetSystem());
		without_rest->SetRestDetectionEnabled(false);

		Vec3 gravity = c.GetSystem()->GetGravity();
		float delta_time = c.GetDeltaTime();
		TempAllocatorMalloc allocator;

		auto run = [&c, &allocator, gravity, delta_time](const Ref<CharacterVirtual> &inCharacter, int inIterations) {
			std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
			for (int i = 0; i < inIterations; ++i)
			{
				Vec3 velocity = inCharacter->GetGroundVelocity() + gravity * delta_time;
				inCharacter->SetLinearVelocity(velocity);
				inCharacter->ExtendedUpdate(delta_time,
					gravity,
					CharacterVirtual::ExtendedUpdateSettings(),
					c.GetSystem()->GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
					c.GetSystem()->GetDefaultLayerFilter(Layers::MOVING),
					{ },
					{ },
					allocator);
			}
			std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
			return std::chrono::duration<double, std::micro>(end - start).count() / inIterations;
		};

		// Warm up both paths.
		run(with_rest, 2000);
		run(without_rest, 2000);

		constexpr int cIterations = 8000;
		constexpr int cRuns = 9;
		std::vector<double> with_rest_us, without_rest_us;
		with_rest_us.reserve(cRuns);
		without_rest_us.reserve(cRuns);
		for (int run_index = 0; run_index < cRuns; ++run_index)
		{
			// Alternate order to reduce thermal bias.
			if (run_index & 1)
			{
				without_rest_us.push_back(run(without_rest, cIterations));
				with_rest_us.push_back(run(with_rest, cIterations));
			}
			else
			{
				with_rest_us.push_back(run(with_rest, cIterations));
				without_rest_us.push_back(run(without_rest, cIterations));
			}
		}

		std::sort(with_rest_us.begin(), with_rest_us.end());
		std::sort(without_rest_us.begin(), without_rest_us.end());
		double enabled_us = with_rest_us[cRuns / 2];
		double baseline_us = without_rest_us[cRuns / 2];
		double ratio = enabled_us / baseline_us;
		MESSAGE("CharacterVirtual ExtendedUpdate: baseline=", baseline_us, " us, rest=", enabled_us, " us, ratio=", ratio);

		CHECK(with_rest->IsResting());
		CHECK(ratio <= 1.1 + 1.0e-6);
	}
}
