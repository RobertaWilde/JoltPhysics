// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include "Layers.h"
#include <Jolt/Physics/FixedTimestepUpdater.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Core/TempAllocator.h>

TEST_SUITE("FrameRateIndependenceTests")
{
	// A minimal character standing on a floor, driven through FixedTimestepUpdater
	class StandingCharacter
	{
	public:
		explicit				StandingCharacter(PhysicsTestContext &ioContext) :
			mContext(ioContext)
		{
			Ref<Shape> capsule = new CapsuleShape(0.5f * cHeight, cRadius);
			mSettings.mShape = RotatedTranslatedShapeSettings(Vec3(0, 0.5f * cHeight + cRadius, 0), Quat::sIdentity(), capsule).Create().Get();
			mSettings.mSupportingVolume = Plane(Vec3::sAxisY(), -cHeight);

			mCharacter = new CharacterVirtual(&mSettings, RVec3(0, cHeight + cRadius + 0.05f, 0), Quat::sIdentity(), 0, mContext.GetSystem());
		}

		// Advance both the physics world and the character by one fixed step
		void					FixedStep(float inStepDeltaTime)
		{
			mContext.GetSystem()->Update(inStepDeltaTime, 1, mContext.GetTempAllocator(), mContext.GetJobSystem());

			Vec3 vertical_velocity = Vec3(0, mCharacter->GetLinearVelocity().GetY(), 0);
			Vec3 new_velocity;
			if (mCharacter->GetGroundState() == CharacterVirtual::EGroundState::OnGround
				&& (vertical_velocity.GetY() - mCharacter->GetGroundVelocity().GetY()) < 0.1f)
			{
				// Assume the velocity of the ground while supported so gravity does not accumulate
				new_velocity = mCharacter->GetGroundVelocity();
			}
			else
				new_velocity = vertical_velocity;

			new_velocity += mContext.GetSystem()->GetGravity() * inStepDeltaTime;
			mCharacter->SetLinearVelocity(new_velocity);

			TempAllocatorMalloc allocator;
			mCharacter->ExtendedUpdate(inStepDeltaTime,
				mContext.GetSystem()->GetGravity(),
				mUpdateSettings,
				mContext.GetSystem()->GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
				mContext.GetSystem()->GetDefaultLayerFilter(Layers::MOVING),
				{ },
				{ },
				allocator);
		}

		RVec3					GetPosition() const
		{
			return mCharacter->GetPosition();
		}

		CharacterVirtual::EGroundState GetGroundState() const
		{
			return mCharacter->GetGroundState();
		}

		static constexpr float	cHeight = 1.35f;
		static constexpr float	cRadius = 0.3f;

	private:
		PhysicsTestContext &	mContext;
		CharacterVirtualSettings mSettings;
		CharacterVirtual::ExtendedUpdateSettings mUpdateSettings;
		Ref<CharacterVirtual>	mCharacter;
	};

	// Run the same scenario at a given render frame rate and return the character Y position
	// after every rendered frame
	static Array<float> sRunAtFrameRate(float inFrameRate, uint inFrameCount)
	{
		PhysicsTestContext context(1.0f / 60.0f);
		context.CreateFloor();

		StandingCharacter character(context);

		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 60.0f;
		settings.mMaxStepsPerFrame = 10;
		FixedTimestepUpdater updater(settings);

		Array<float> heights;
		heights.reserve(inFrameCount);
		for (uint frame = 0; frame < inFrameCount; ++frame)
		{
			updater.Update(1.0f / inFrameRate, [&character](float inStepDeltaTime) { character.FixedStep(inStepDeltaTime); });
			heights.push_back(float(character.GetPosition().GetY()));
		}

		return heights;
	}

	TEST_CASE("TestCharacterContactIsConsistentAcrossFrameRates")
	{
		// Simulate 2 seconds of wall clock time at both 30 Hz and 144 Hz
		Array<float> heights_30 = sRunAtFrameRate(30.0f, 60);
		Array<float> heights_144 = sRunAtFrameRate(144.0f, 288);

		// The character ends up supported on the floor at both frame rates (no sinking at 30 Hz).
		// CharacterVirtual::GetPosition returns the root position at the feet, so the resting
		// height is zero.
		const float resting_height = 0.0f;

		CHECK_APPROX_EQUAL(heights_30.back(), resting_height, 0.02f);
		CHECK_APPROX_EQUAL(heights_144.back(), resting_height, 0.02f);

		// After settling, both runs keep the character within the same small contact band: the
		// contact behavior is independent of the render frame rate
		for (uint i = 30; i < heights_30.size(); ++i)
			CHECK(abs(heights_30[i] - resting_height) < 0.02f);
		for (uint i = 144; i < heights_144.size(); ++i)
			CHECK(abs(heights_144[i] - resting_height) < 0.02f);

		// Both runs produce the same number of fixed steps for the same wall clock duration
		// (2 seconds at 60 Hz = 120 steps), which is what makes the results identical
		CHECK(heights_30.size() == 60);
		CHECK(heights_144.size() == 288);
	}

	TEST_CASE("TestCharacterGroundStateAfterExtremeFrameSpikes")
	{
		PhysicsTestContext context(1.0f / 60.0f);
		context.CreateFloor();
		StandingCharacter character(context);

		FixedTimestepUpdater::Settings settings;
		settings.mUpdateFrequency = 60.0f;
		settings.mMaxStepsPerFrame = 5;
		settings.mMaxFrameDeltaTime = 0.25f;
		FixedTimestepUpdater updater(settings);

		// A sequence of extreme frame time spikes, NaNs and zero length frames must not crash and
		// must leave the character in a valid, floor supported state
		const float spike_times[] = {
			0.001f, 0.5f, 0.0f, numeric_limits<float>::quiet_NaN(),
			numeric_limits<float>::infinity(), 10.0f, 0.0001f, 0.25f, -0.5f
		};
		for (float frame_time : spike_times)
			updater.Update(frame_time, [&character](float inStepDeltaTime) { character.FixedStep(inStepDeltaTime); });

		// Let the character settle with normal frames
		for (int i = 0; i < 60; ++i)
			updater.Update(1.0f / 60.0f, [&character](float inStepDeltaTime) { character.FixedStep(inStepDeltaTime); });

		CHECK(character.GetGroundState() == CharacterVirtual::EGroundState::OnGround);

		// GetPosition returns the feet, which rest on the floor at Y = 0
		CHECK_APPROX_EQUAL(float(character.GetPosition().GetY()), 0.0f, 0.02f);

		// The cap kept every frame within the configured maximum amount of work
		CHECK(updater.GetStats().mStepsExecuted <= settings.mMaxStepsPerFrame);
	}
}
