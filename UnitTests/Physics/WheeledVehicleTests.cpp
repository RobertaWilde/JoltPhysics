// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include "Layers.h"

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <chrono>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("WheeledVehicleTests")
{
	enum
	{
		FL_WHEEL,
		FR_WHEEL,
		BL_WHEEL,
		BR_WHEEL
	};

	// Simplified vehicle settings
	struct VehicleSettings
	{
		RVec3		mPosition { 0, 2, 0 };
		bool		mUseCastSphere = true;
		float		mWheelRadius = 0.3f;
		float		mWheelWidth = 0.1f;
		float		mHalfVehicleLength = 2.0f;
		float		mHalfVehicleWidth = 0.9f;
		float		mHalfVehicleHeight = 0.2f;
		float		mWheelOffsetHorizontal = 1.4f;
		float		mWheelOffsetVertical = 0.18f;
		float		mSuspensionMinLength = 0.3f;
		float		mSuspensionMaxLength = 0.5f;
		float		mSuspensionFrequency = 1.5f;
		float		mSuspensionDampingRatio = 0.5f;
		float		mSuspensionDampingLimitFactor = 2.0f;
		float		mSuspensionMaxContactTorqueImpulse = 500.0f;
		float		mSelfExcitationVelocityThreshold = 0.1f;
		float		mSelfExcitationAmplitudeThreshold = 0.01f;
		uint32		mSelfExcitationReversals = 3;
		float		mMaxSteeringAngle = DegreesToRadians(30);
		bool		mFourWheelDrive = false;
		float		mFrontBackLimitedSlipRatio = 1.4f;
		float		mLeftRightLimitedSlipRatio = 1.4f;
		bool		mAntiRollbar = true;
	};

	// Helper function to create a vehicle
	static VehicleConstraint *AddVehicle(PhysicsTestContext &inContext, VehicleSettings &inSettings)
	{
		// Create vehicle body
		RefConst<Shape> car_shape = OffsetCenterOfMassShapeSettings(Vec3(0, -inSettings.mHalfVehicleHeight, 0), new BoxShape(Vec3(inSettings.mHalfVehicleWidth, inSettings.mHalfVehicleHeight, inSettings.mHalfVehicleLength))).Create().Get();
		BodyCreationSettings car_body_settings(car_shape, inSettings.mPosition, Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING);
		car_body_settings.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
		car_body_settings.mMassPropertiesOverride.mMass = 1500.0f;
		Body *car_body = inContext.GetBodyInterface().CreateBody(car_body_settings);
		inContext.GetBodyInterface().AddBody(car_body->GetID(), EActivation::Activate);

		// Create vehicle constraint
		VehicleConstraintSettings vehicle;
		vehicle.mDrawConstraintSize = 0.1f;
		vehicle.mMaxPitchRollAngle = DegreesToRadians(60.0f);

		// Wheels
		WheelSettingsWV *fl = new WheelSettingsWV;
		fl->mPosition = Vec3(inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, inSettings.mWheelOffsetHorizontal);
		fl->mMaxSteerAngle = inSettings.mMaxSteeringAngle;
		fl->mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		WheelSettingsWV *fr = new WheelSettingsWV;
		fr->mPosition = Vec3(-inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, inSettings.mWheelOffsetHorizontal);
		fr->mMaxSteerAngle = inSettings.mMaxSteeringAngle;
		fr->mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		WheelSettingsWV *bl = new WheelSettingsWV;
		bl->mPosition = Vec3(inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, -inSettings.mWheelOffsetHorizontal);
		bl->mMaxSteerAngle = 0.0f;

		WheelSettingsWV *br = new WheelSettingsWV;
		br->mPosition = Vec3(-inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, -inSettings.mWheelOffsetHorizontal);
		br->mMaxSteerAngle = 0.0f;

		vehicle.mWheels.resize(4);
		vehicle.mWheels[FL_WHEEL] = fl;
		vehicle.mWheels[FR_WHEEL] = fr;
		vehicle.mWheels[BL_WHEEL] = bl;
		vehicle.mWheels[BR_WHEEL] = br;

		for (WheelSettings *w : vehicle.mWheels)
		{
			w->mRadius = inSettings.mWheelRadius;
			w->mWidth = inSettings.mWheelWidth;
			w->mSuspensionMinLength = inSettings.mSuspensionMinLength;
			w->mSuspensionMaxLength = inSettings.mSuspensionMaxLength;
			w->mSuspensionSpring.mFrequency = inSettings.mSuspensionFrequency;
			w->mSuspensionSpring.mDamping = inSettings.mSuspensionDampingRatio;
			w->mSuspensionDampingLimitFactor = inSettings.mSuspensionDampingLimitFactor;
			w->mSuspensionMaxContactTorqueImpulse = inSettings.mSuspensionMaxContactTorqueImpulse;
			w->mSuspensionSelfExcitationVelocityThreshold = inSettings.mSelfExcitationVelocityThreshold;
			w->mSuspensionSelfExcitationAmplitudeThreshold = inSettings.mSelfExcitationAmplitudeThreshold;
			w->mSuspensionSelfExcitationReversals = inSettings.mSelfExcitationReversals;
		}

		WheeledVehicleControllerSettings *controller = new WheeledVehicleControllerSettings;
		vehicle.mController = controller;

		// Differential
		controller->mDifferentials.resize(inSettings.mFourWheelDrive? 2 : 1);
		controller->mDifferentials[0].mLeftWheel = FL_WHEEL;
		controller->mDifferentials[0].mRightWheel = FR_WHEEL;
		controller->mDifferentials[0].mLimitedSlipRatio = inSettings.mLeftRightLimitedSlipRatio;
		controller->mDifferentialLimitedSlipRatio = inSettings.mFrontBackLimitedSlipRatio;
		if (inSettings.mFourWheelDrive)
		{
			controller->mDifferentials[1].mLeftWheel = BL_WHEEL;
			controller->mDifferentials[1].mRightWheel = BR_WHEEL;
			controller->mDifferentials[1].mLimitedSlipRatio = inSettings.mLeftRightLimitedSlipRatio;

			// Split engine torque
			controller->mDifferentials[0].mEngineTorqueRatio = controller->mDifferentials[1].mEngineTorqueRatio = 0.5f;
		}

		// Anti rollbars
		if (inSettings.mAntiRollbar)
		{
			vehicle.mAntiRollBars.resize(2);
			vehicle.mAntiRollBars[0].mLeftWheel = FL_WHEEL;
			vehicle.mAntiRollBars[0].mRightWheel = FR_WHEEL;
			vehicle.mAntiRollBars[1].mLeftWheel = BL_WHEEL;
			vehicle.mAntiRollBars[1].mRightWheel = BR_WHEEL;
		}

		// Create the constraint
		VehicleConstraint *constraint = new VehicleConstraint(*car_body, vehicle);

		// Create collision tester
		RefConst<VehicleCollisionTester> tester;
		if (inSettings.mUseCastSphere)
			tester = new VehicleCollisionTesterCastSphere(Layers::MOVING, 0.5f * inSettings.mWheelWidth);
		else
			tester = new VehicleCollisionTesterRay(Layers::MOVING);
		constraint->SetVehicleCollisionTester(tester);

		// Add to the world
		inContext.GetSystem()->AddConstraint(constraint);
		inContext.GetSystem()->AddStepListener(constraint);
		return constraint;
	}

	static void CheckOnGround(VehicleConstraint *inConstraint, const VehicleSettings &inSettings, const BodyID &inGroundID)
	{
		// Between min and max suspension length
		RVec3 pos = inConstraint->GetVehicleBody()->GetPosition();
		CHECK(pos.GetY() > inSettings.mSuspensionMinLength + inSettings.mWheelOffsetVertical + inSettings.mHalfVehicleHeight);
		CHECK(pos.GetY() < inSettings.mSuspensionMaxLength + inSettings.mWheelOffsetVertical + inSettings.mHalfVehicleHeight);

		// Wheels touching ground
		for (const Wheel *w : inConstraint->GetWheels())
			CHECK(w->GetContactBodyID() == inGroundID);
	}

	TEST_CASE("TestBasicWheeledVehicle")
	{
		PhysicsTestContext c;
		BodyID floor_id = c.CreateFloor().GetID();

		VehicleSettings settings;
		VehicleConstraint *constraint = AddVehicle(c, settings);
		Body *body = constraint->GetVehicleBody();
		WheeledVehicleController *controller = static_cast<WheeledVehicleController *>(constraint->GetController());

		// Should start at specified position
		CHECK_APPROX_EQUAL(body->GetPosition(), settings.mPosition);

		// After 1 step we should not be at ground yet
		c.SimulateSingleStep();
		for (const Wheel *w : constraint->GetWheels())
			CHECK(w->GetContactBodyID().IsInvalid());
		CHECK(controller->GetTransmission().GetCurrentGear() == 0);

		// After 1 second we should be on ground but not moving horizontally
		c.Simulate(1.0f);
		CheckOnGround(constraint, settings, floor_id);
		RVec3 pos1 = body->GetPosition();
		CHECK_APPROX_EQUAL(pos1.GetX(), 0); // Not moving horizontally
		CHECK_APPROX_EQUAL(pos1.GetZ(), 0);
		CHECK(controller->GetTransmission().GetCurrentGear() == 0);

		// Start driving forward
		controller->SetDriverInput(1.0f, 0.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body->GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		RVec3 pos2 = body->GetPosition();
		CHECK_APPROX_EQUAL(pos2.GetX(), 0, 1.0e-2_r); // Not moving left/right
		CHECK(pos2.GetZ() > pos1.GetZ() + 1.0f); // Moving in Z direction
		Vec3 vel = body->GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel.GetX(), 0, 2.0e-2f); // Not moving left/right
		CHECK(vel.GetZ() > 1.0f); // Moving in Z direction
		CHECK(controller->GetTransmission().GetCurrentGear() > 0);

		// Brake
		controller->SetDriverInput(0.0f, 0.0f, 1.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body->GetID());
		c.Simulate(5.0f);
		CheckOnGround(constraint, settings, floor_id);
		CHECK(!body->IsActive()); // Car should have gone to sleep
		RVec3 pos3 = body->GetPosition();
		CHECK_APPROX_EQUAL(pos3.GetX(), 0, 2.0e-2_r); // Not moving left/right
		CHECK(pos3.GetZ() > pos2.GetZ() + 1.0f); // Moving in Z direction while braking
		vel = body->GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3::sZero(), 1.0e-3f); // Not moving

		// Start driving backwards
		controller->SetDriverInput(-1.0f, 0.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body->GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		RVec3 pos4 = body->GetPosition();
		CHECK_APPROX_EQUAL(pos4.GetX(), 0, 3.0e-2_r); // Not moving left/right
		CHECK(pos4.GetZ() < pos3.GetZ() - 1.0f); // Moving in -Z direction
		vel = body->GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel.GetX(), 0, 5.0e-2f); // Not moving left/right
		CHECK(vel.GetZ() < -1.0f); // Moving in -Z direction
		CHECK(controller->GetTransmission().GetCurrentGear() < 0);

		// Brake
		controller->SetDriverInput(0.0f, 0.0f, 1.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body->GetID());
		c.Simulate(5.0f);
		CheckOnGround(constraint, settings, floor_id);
		CHECK(!body->IsActive()); // Car should have gone to sleep
		RVec3 pos5 = body->GetPosition();
		CHECK_APPROX_EQUAL(pos5.GetX(), 0, 7.0e-2_r); // Not moving left/right
		CHECK(pos5.GetZ() < pos4.GetZ() - 1.0f); // Moving in -Z direction while braking
		vel = body->GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3::sZero(), 1.0e-3f); // Not moving

		// Turn right
		controller->SetDriverInput(1.0f, 1.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body->GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		Vec3 omega = body->GetAngularVelocity();
		CHECK(omega.GetY() < -0.4f); // Rotating right
		CHECK(controller->GetTransmission().GetCurrentGear() > 0);

		// Hand brake
		controller->SetDriverInput(0.0f, 0.0f, 0.0f, 1.0f);
		c.GetBodyInterface().ActivateBody(body->GetID());
		c.Simulate(7.0f);
		CheckOnGround(constraint, settings, floor_id);
		CHECK(!body->IsActive()); // Car should have gone to sleep
		vel = body->GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3::sZero(), 1.0e-3f); // Not moving

		// Turn left
		controller->SetDriverInput(1.0f, -1.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body->GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		omega = body->GetAngularVelocity();
		CHECK(omega.GetY() > 0.4f); // Rotating left
		CHECK(controller->GetTransmission().GetCurrentGear() > 0);
	}

	TEST_CASE("TestLSDifferential")
	{
		struct Test
		{
			RVec3	mBlockPosition;		// Location of the box under the vehicle
			bool	mFourWheelDrive;	// 4WD or not
			float	mFBLSRatio;			// Limited slip ratio front-back
			float	mLRLSRatio;			// Limited slip ratio left-right
			bool	mFLHasContactPre;	// Which wheels should be in contact with the ground prior to the test
			bool	mFRHasContactPre;
			bool	mBLHasContactPre;
			bool	mBRHasContactPre;
			bool	mShouldMove;		// If the vehicle should be able to drive off the block
		};

		Test tests[] = {
			// Block Position,			4WD,	FBSlip,		LRSlip		FLPre,	FRPre,	BLPre,	BRPre,	ShouldMove
			{ RVec3(1, 0.5f, 0),		true,	FLT_MAX,	FLT_MAX,	false,	true,	false,	true,	false	},		// Block left, no limited slip -> vehicle can't move
			{ RVec3(1, 0.5f, 0),		true,	1.4f,		FLT_MAX,	false,	true,	false,	true,	false	},		// Block left, only FB limited slip -> vehicle can't move
			{ RVec3(1, 0.5f, 0),		true,	1.4f,		1.4f,		false,	true,	false,	true,	true	},		// Block left, limited slip -> vehicle drives off
			{ RVec3(-1, 0.5f, 0),		true,	FLT_MAX,	FLT_MAX,	true,	false,	true,	false,	false	},		// Block right, no limited slip -> vehicle can't move
			{ RVec3(-1, 0.5f, 0),		true,	1.4f,		FLT_MAX,	true,	false,	true,	false,	false	},		// Block right, only FB limited slip -> vehicle can't move
			{ RVec3(-1, 0.5f, 0),		true,	1.4f,		1.4f,		true,	false,	true,	false,	true	},		// Block right, limited slip -> vehicle drives off
			{ RVec3(0, 0.5f, 1.5f),		true,	FLT_MAX,	FLT_MAX,	false,	false,	true,	true,	false	},		// Block front, no limited slip -> vehicle can't move
			{ RVec3(0, 0.5f, 1.5f),		true,	1.4f,		FLT_MAX,	false,	false,	true,	true,	true	},		// Block front, only FB limited slip -> vehicle drives off
			{ RVec3(0, 0.5f, 1.5f),		true,	1.4f,		1.4f,		false,	false,	true,	true,	true	},		// Block front, limited slip -> vehicle drives off
			{ RVec3(0, 0.5f, 1.5f),		false,	1.4f,		1.4f,		false,	false,	true,	true,	false	},		// Block front, limited slip, 2WD -> vehicle can't move
			{ RVec3(0, 0.5f, -1.5f),	true,	FLT_MAX,	FLT_MAX,	true,	true,	false,	false,	false	},		// Block back, no limited slip -> vehicle can't move
			{ RVec3(0, 0.5f, -1.5f),	true,	1.4f,		FLT_MAX,	true,	true,	false,	false,	true	},		// Block back, only FB limited slip -> vehicle drives off
			{ RVec3(0, 0.5f, -1.5f),	true,	1.4f,		1.4f,		true,	true,	false,	false,	true	},		// Block back, limited slip -> vehicle drives off
			{ RVec3(0, 0.5f, -1.5f),	false,	1.4f,		1.4f,		true,	true,	false,	false,	true	},		// Block back, limited slip, 2WD -> vehicle drives off
		};

		for (Test &t : tests)
		{
			PhysicsTestContext c;
			BodyID floor_id = c.CreateFloor().GetID();

			// Box under left side of the vehicle, left wheels won't be touching the ground
			Body &box = c.CreateBox(t.mBlockPosition, Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3::sReplicate(0.5f));
			box.SetFriction(1.0f);

			// Create vehicle
			VehicleSettings settings;
			settings.mFourWheelDrive = t.mFourWheelDrive;
			settings.mFrontBackLimitedSlipRatio = t.mFBLSRatio;
			settings.mLeftRightLimitedSlipRatio = t.mLRLSRatio;

			VehicleConstraint *constraint = AddVehicle(c, settings);
			Body *body = constraint->GetVehicleBody();
			WheeledVehicleController *controller = static_cast<WheeledVehicleController *>(constraint->GetController());

			// Give the wheels extra grip
			controller->SetTireMaxImpulseCallback(
				[](uint, float &outLongitudinalImpulse, float &outLateralImpulse, float inSuspensionImpulse, float inLongitudinalFriction, float inLateralFriction, float, float, float)
				{
					outLongitudinalImpulse = 10.0f * inLongitudinalFriction * inSuspensionImpulse;
					outLateralImpulse = inLateralFriction * inSuspensionImpulse;
				});

			// Simulate till vehicle rests on block
			bool vehicle_on_floor = false;
			for (float time = 0; time < 2.0f; time += c.GetDeltaTime())
			{
				c.SimulateSingleStep();

				// Check pre condition
				if ((constraint->GetWheel(FL_WHEEL)->GetContactBodyID() == (t.mFLHasContactPre? floor_id : BodyID()))
					&& (constraint->GetWheel(FR_WHEEL)->GetContactBodyID() == (t.mFRHasContactPre? floor_id : BodyID()))
					&& (constraint->GetWheel(BL_WHEEL)->GetContactBodyID() == (t.mBLHasContactPre? floor_id : BodyID()))
					&& (constraint->GetWheel(BR_WHEEL)->GetContactBodyID() == (t.mBRHasContactPre? floor_id : BodyID())))
				{
					vehicle_on_floor = true;
					break;
				}
			}
			CHECK(vehicle_on_floor);
			CHECK_APPROX_EQUAL(body->GetPosition().GetZ(), 0, 0.03_r);

			// Start driving
			controller->SetDriverInput(1.0f, 0, 0, 0);
			c.GetBodyInterface().ActivateBody(body->GetID());
			c.Simulate(2.0f);

			// Check if vehicle had traction
			if (t.mShouldMove)
				CHECK(body->GetPosition().GetZ() > 0.5f);
			else
				CHECK_APPROX_EQUAL(body->GetPosition().GetZ(), 0, 0.06_r);
		}
	}

	TEST_CASE("TestSuspensionStabilityStateRecord")
	{
		PhysicsTestContext c;
		c.CreateFloor();

		VehicleSettings settings;
		settings.mPosition = RVec3(0, 0.8f, 0);
		VehicleConstraint *constraint = AddVehicle(c, settings);

		c.Simulate(1.0f);
		for (const Wheel *w : constraint->GetWheels())
		{
			const WheelSuspensionState &state = w->GetSuspensionState();
			CHECK(state.mHasContact);
			CHECK(state.mSuspensionLength >= settings.mSuspensionMinLength - 1.0e-3f);
			CHECK(state.mSuspensionLength <= settings.mSuspensionMaxLength + 1.0e-3f);
			CHECK_APPROX_EQUAL(state.mSuspensionLength, w->GetSuspensionLength());
			CHECK(state.mSuspensionForce > 0.0f);
			CHECK(state.mDamping > 0.0f);
			CHECK(state.mDamping <= state.mDampingLimit + 1.0e-3f);
			CHECK(!state.mSelfExcited);
		}

		// The record must follow the simulation state every step
		c.SimulateSingleStep();
		for (const Wheel *w : constraint->GetWheels())
			CHECK_APPROX_EQUAL(w->GetSuspensionState().mSuspensionLength, w->GetSuspensionLength());
	}

	TEST_CASE("TestSuspensionDampingLimit")
	{
		PhysicsTestContext c;
		c.CreateFloor();

		VehicleSettings settings;
		settings.mPosition = RVec3(0, 0.8f, 0);
		settings.mSuspensionDampingLimitFactor = 0.01f;
		VehicleConstraint *constraint = AddVehicle(c, settings);

		c.Simulate(0.2f);
		for (const Wheel *w : constraint->GetWheels())
		{
			const WheelSuspensionState &state = w->GetSuspensionState();
			CHECK(state.mDamping > 0.0f);
			CHECK(state.mDampingLimit > 0.0f);
			CHECK(state.mDamping <= state.mDampingLimit + 1.0e-3f);
			CHECK_APPROX_EQUAL(state.mDamping, state.mDampingLimit, 1.0e-2f);
		}
	}

	TEST_CASE("TestSuspensionContactTorqueLimit")
	{
		PhysicsTestContext c;
		c.CreateFloor();

		VehicleSettings settings;
		settings.mPosition = RVec3(0, 0.8f, 0);
		settings.mSuspensionMaxContactTorqueImpulse = 0.02f;
		VehicleConstraint *constraint = AddVehicle(c, settings);

		c.SimulateSingleStep();
		for (const Wheel *w : constraint->GetWheels())
		{
			CHECK(w->GetMaxSuspensionContactImpulse() < 1.0f);
			CHECK(w->GetSuspensionLambda() <= w->GetMaxSuspensionContactImpulse() + 1.0e-4f);
		}
	}

	TEST_CASE("TestSuspensionAirborneAndBottomedOut")
	{
		// Wheel is in the air
		{
			PhysicsTestContext c;
			c.CreateFloor();

			VehicleSettings settings;
			settings.mPosition = RVec3(0, 5, 0);
			VehicleConstraint *constraint = AddVehicle(c, settings);

			c.SimulateSingleStep();
			for (const Wheel *w : constraint->GetWheels())
			{
				const WheelSuspensionState &state = w->GetSuspensionState();
				CHECK(!state.mHasContact);
				CHECK_APPROX_EQUAL(state.mSuspensionLength, settings.mSuspensionMaxLength);
				CHECK_APPROX_EQUAL(state.mSuspensionForce, 0.0f);
				CHECK_APPROX_EQUAL(state.mDamping, 0.0f);
				CHECK(!state.mSelfExcited);
				CHECK(state.mSelfExcitationCount == 0);
			}
		}

		// Suspension is pressed against the hard stop
		{
			PhysicsTestContext c;
			c.CreateFloor();

			VehicleSettings settings;
			settings.mPosition = RVec3(0, 0.4f, 0);
			VehicleConstraint *constraint = AddVehicle(c, settings);

			c.SimulateSingleStep();
			bool found_bottomed_out = false;
			for (const Wheel *w : constraint->GetWheels())
			{
				const WheelSuspensionState &state = w->GetSuspensionState();
				if (state.mHasContact && state.mSuspensionLength <= settings.mSuspensionMinLength)
				{
					found_bottomed_out = true;
					CHECK(state.mAtMinLength);
					CHECK(w->HasHitHardPoint());
					CHECK(!state.mSelfExcited);
				}
			}
			CHECK(found_bottomed_out);
		}
	}

	TEST_CASE("TestSuspensionAbruptSlopeChange")
	{
		PhysicsTestContext c;

		// Large static box that we can rotate to change the slope in one step
		Body &floor = c.CreateBox(RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(50, 1, 50));

		VehicleSettings settings;
		settings.mPosition = RVec3(0, 0.8f, 0);
		VehicleConstraint *constraint = AddVehicle(c, settings);

		c.Simulate(1.0f);
		for (const Wheel *w : constraint->GetWheels())
			CHECK(!w->GetSuspensionState().mSelfExcited);

		// Change the slope from 0 to 15 degrees in a single step
		c.GetBodyInterface().SetRotation(floor.GetID(), Quat::sRotation(Vec3::sAxisZ(), DegreesToRadians(15.0f)), EActivation::Activate);
		c.SimulateSingleStep();
		for (const Wheel *w : constraint->GetWheels())
			CHECK(!w->GetSuspensionState().mSelfExcited);

		// A single transient must not be reported as a sustained self-excited oscillation
		c.Simulate(1.0f);
		for (const Wheel *w : constraint->GetWheels())
			CHECK(!w->GetSuspensionState().mSelfExcited);
	}

	TEST_CASE("TestSuspensionStationaryMicroJitter")
	{
		PhysicsTestContext c;
		c.CreateFloor();

		VehicleSettings settings;
		settings.mPosition = RVec3(0, 0.8f, 0);
		VehicleConstraint *constraint = AddVehicle(c, settings);

		// Let the vehicle come to rest
		c.Simulate(5.0f);

		float min_length = FLT_MAX, max_length = -FLT_MAX;
		for (int step = 0; step < 60; ++step)
		{
			c.SimulateSingleStep();
			for (const Wheel *w : constraint->GetWheels())
			{
				const WheelSuspensionState &state = w->GetSuspensionState();
				CHECK(!state.mSelfExcited);
				min_length = min(min_length, state.mSuspensionLength);
				max_length = max(max_length, state.mSuspensionLength);
			}
		}

		// Tiny numerical movement is below the detection amplitude
		CHECK(max_length - min_length < settings.mSelfExcitationAmplitudeThreshold);
	}

	TEST_CASE("TestSuspensionOscillationDetection")
	{
		PhysicsTestContext c;

		Body &platform = c.CreateBox(RVec3(0, -0.98f, 0), Quat::sIdentity(), EMotionType::Kinematic, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(10, 1, 10), EActivation::Activate);

		VehicleSettings settings;
		settings.mPosition = RVec3(0, 0.8f, 0);
		VehicleConstraint *constraint = AddVehicle(c, settings);

		c.Simulate(1.0f);

		// Drive the platform up and down to force a sustained suspension oscillation
		const float amplitude = 0.04f;
		const float frequency = 2.0f;
		const int num_steps = int(2.0f / c.GetDeltaTime());
		bool detected = false;
		for (int step = 0; step < num_steps; ++step)
		{
			float time = step * c.GetDeltaTime();
			RVec3 position(0, -0.98f + amplitude * sin(2.0f * JPH_PI * frequency * time), 0);
			c.GetBodyInterface().MoveKinematic(platform.GetID(), position, Quat::sIdentity(), c.GetDeltaTime());
			c.SimulateSingleStep();
			for (const Wheel *w : constraint->GetWheels())
				detected |= w->GetSuspensionState().mSelfExcited;
		}
		CHECK(detected);

		// Stop exciting the platform and verify that the detector clears again
		c.GetBodyInterface().MoveKinematic(platform.GetID(), RVec3(0, -0.98f, 0), Quat::sIdentity(), c.GetDeltaTime());
		c.Simulate(2.0f);
		for (const Wheel *w : constraint->GetWheels())
			CHECK(!w->GetSuspensionState().mSelfExcited);
	}

	TEST_CASE("TestSuspensionPerformance100Vehicles")
	{
		PhysicsTestContext c(1.0f / 60.0f, 1, 0, 1024, 4096, 1024);
		c.CreateFloor();

		Array<VehicleConstraint *> constraints;
		const int cNumVehicles = 100;
		const int cGridSize = 10;
		const float cSpacing = 6.0f;
		constraints.reserve(cNumVehicles);
		for (int i = 0; i < cNumVehicles; ++i)
		{
			VehicleSettings settings;
			settings.mPosition = RVec3(float(i % cGridSize) * cSpacing - 0.5f * (cGridSize - 1) * cSpacing, 0.8f, float(i / cGridSize) * cSpacing - 0.5f * (cGridSize - 1) * cSpacing);
			constraints.push_back(AddVehicle(c, settings));
		}

		// Settle the vehicles
		c.Simulate(0.5f);

		// Wake up all vehicles so that we measure the full suspension solve
		for (VehicleConstraint *constraint : constraints)
			c.GetBodyInterface().ActivateBody(constraint->GetVehicleBody()->GetID());

		// Warm up
		for (int step = 0; step < 3; ++step)
			c.SimulateSingleStep();

		const int cNumTimedSteps = 7;
		auto start = std::chrono::high_resolution_clock::now();
		for (int step = 0; step < cNumTimedSteps; ++step)
			c.SimulateSingleStep();
		auto end = std::chrono::high_resolution_clock::now();
		double ms_per_step = std::chrono::duration<double, std::milli>(end - start).count() / cNumTimedSteps;

#ifndef JPH_DEBUG
		CHECK(ms_per_step < 2.0);
#else
		(void)ms_per_step;
#endif
	}
}
