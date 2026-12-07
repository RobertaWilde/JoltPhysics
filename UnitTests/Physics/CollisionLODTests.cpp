// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include "Layers.h"

#include <Jolt/Physics/Collision/LOD/CollisionLODManager.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <chrono>
#include <algorithm>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("CollisionLODTests")
{
	using namespace JPH;

	static CollisionLODSettings MakeSettings()
	{
		CollisionLODSettings settings;
		settings.mTierDistances = { 10.0f }; // Two tiers, nominal boundary at 10 m.
		settings.mHysteresisDistance = 1.0f; // Coarsen at >= 11, refine at <= 9.
		settings.mMinTierDwellTime = 0.0f;
		settings.mVelocityDistanceBias = 0.0f; // Distance-only by default.
		settings.mMaxVelocityDistanceBias = 10.0f;
		settings.mPenetrationGuardEnabled = true;
		settings.mGuardPenetrationTolerance = 0.01f;
		settings.mDeferCoarsenWhileInContact = true;
		settings.mContactScanEnabled = true;
		return settings;
	}

	static BodyID CreateStaticBox(PhysicsTestContext &ioContext, const Shape *inShape, RVec3Arg inPosition, ObjectLayer inLayer = Layers::NON_MOVING)
	{
		BodyCreationSettings settings(inShape, inPosition, Quat::sIdentity(), EMotionType::Static, inLayer);
		return ioContext.CreateBody(settings, EActivation::DontActivate).GetID();
	}

	static void RegisterChain(CollisionLODManager &ioLOD, PhysicsSystem &ioSystem, BodyID inBodyID, Array<RefConst<Shape>> inChain, bool inAdoptScale = true)
	{
		CollisionLODRegistration registration;
		registration.mBodyID = inBodyID;
		registration.mLODShapes = std::move(inChain);
		registration.mAdoptCurrentScale = inAdoptScale;
		CHECK(ioLOD.RegisterBody(ioSystem, registration));
	}

	static void CheckVec3Approx(const Vec3 &inActual, const Vec3 &inExpected, float inTolerance = 1.0e-4f)
	{
		CHECK_APPROX_EQUAL(inActual.GetX(), inExpected.GetX(), inTolerance);
		CHECK_APPROX_EQUAL(inActual.GetY(), inExpected.GetY(), inTolerance);
		CHECK_APPROX_EQUAL(inActual.GetZ(), inExpected.GetZ(), inTolerance);
	}

	static void RemoveBodyAndDestroy(PhysicsTestContext &ioContext, BodyID inBodyID)
	{
		ioContext.GetBodyInterface().RemoveBody(inBodyID);
		ioContext.GetBodyInterface().DestroyBody(inBodyID);
	}

	// The table must expose the object / distance tier / current shape / switch time columns
	// and switch tiers by distance with asymmetric hysteresis thresholds.
	TEST_CASE("LODTable_StructureAndDistanceSwitching")
	{
		PhysicsTestContext context;
		CollisionLODManager lod(MakeSettings());

		RefConst<Shape> fine = new BoxShape(Vec3(1.0f, 1.0f, 1.0f));
		RefConst<Shape> coarse = new SphereShape(1.0f);
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3(0, 0, 0));
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		const CollisionLODEntry *row = lod.FindEntry(body_id);
		CHECK(row != nullptr);
		if (row == nullptr)
			return;

		// Required table columns are populated at registration.
		CHECK(row->mBodyID == body_id);
		CHECK(row->mDistanceTier == 0);
		CHECK(row->mCurrentShape.GetPtr() == fine.GetPtr());
		CHECK(row->mSwitchTime == 0.0f);
		CHECK(lod.GetTable().size() == 1);

		// Close range: stays on the fine shape.
		lod.SetReferencePosition(RVec3(0, 0, 5));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK(row->mDistanceTier == 0);
		CHECK(context.GetBodyInterface().GetShape(body_id).GetPtr() == fine.GetPtr());
		CHECK(lod.GetStats().mTierSwitches == 0);

		// Beyond the upper hysteresis threshold (10 + 1 = 11): switch to the coarse shape.
		lod.SetReferencePosition(RVec3(0, 0, 12));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK(row->mDistanceTier == 1);
		CHECK(row->mCurrentShape.GetPtr() == coarse.GetPtr());
		CHECK(row->mSwitchTime > 0.0f);
		CHECK(row->mSwitchCount == 1);
		CHECK(context.GetBodyInterface().GetShape(body_id).GetPtr() == coarse.GetPtr());
		CHECK(lod.GetStats().mCoarsenSwitches == 1);
		CHECK(lod.GetStats().mTierSwitches == 1);

		// Distance jitter inside the dead band on the coarse side (9 .. 11): no refine.
		for (float distance : { 9.5f, 10.0f, 10.5f, 11.0f })
		{
			lod.SetReferencePosition(RVec3(0, 0, distance));
			lod.Update(*context.GetSystem(), 1.0f / 60.0f);
			CHECK(row->mDistanceTier == 1);
		}
		CHECK(lod.GetStats().mTierSwitches == 1);

		// Crossing the lower hysteresis threshold (10 - 1 = 9): switch back to fine.
		lod.SetReferencePosition(RVec3(0, 0, 8));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK(row->mDistanceTier == 0);
		CHECK(row->mCurrentShape.GetPtr() == fine.GetPtr());
		CHECK(context.GetBodyInterface().GetShape(body_id).GetPtr() == fine.GetPtr());
		CHECK(lod.GetStats().mRefineSwitches == 1);
		CHECK(lod.GetStats().mTierSwitches == 2);
	}

	// Rapid distance oscillation around a boundary must not cause switching (hysteresis).
	TEST_CASE("LODTable_BoundaryJitterDoesNotToggle")
	{
		PhysicsTestContext context;
		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 2.0f; // Coarsen >= 12, refine <= 8.
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(1.0f));
		RefConst<Shape> coarse = new SphereShape(1.0f);
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		auto set_distance = [&](float inDistance)
		{
			lod.SetReferencePosition(RVec3(0, 0, inDistance));
			lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		};

		// Oscillate between 8.5 and 11.5 around the 10 m boundary: inside the dead band.
		for (int i = 0; i < 120; ++i)
			set_distance(i % 2 == 0 ? 8.5f : 11.5f);
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 0);
		CHECK(lod.GetStats().mTierSwitches == 0);

		// Leave the dead band upwards: exactly one coarsen.
		set_distance(12.0f);
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 1);
		CHECK(lod.GetStats().mTierSwitches == 1);

		// Oscillate inside the dead band again on the coarse side.
		for (int i = 0; i < 120; ++i)
			set_distance(i % 2 == 0 ? 8.5f : 11.5f);
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 1);
		CHECK(lod.GetStats().mTierSwitches == 1);

		// Leave the dead band downwards: one refine.
		set_distance(8.0f);
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 0);
		CHECK(lod.GetStats().mTierSwitches == 2);
	}

	// Minimum dwell time debounces switch requests even when the threshold is crossed.
	TEST_CASE("LODTable_MinDwellTimeDebounces")
	{
		PhysicsTestContext context;
		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 0.0f;
		settings.mMinTierDwellTime = 1.0f;
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(1.0f));
		RefConst<Shape> coarse = new SphereShape(1.0f);
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		lod.SetReferencePosition(RVec3(0, 0, 12));
		lod.Update(*context.GetSystem(), 0.1f);
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 1);

		// Immediately cross back inside the refine threshold; dwell blocks the switch.
		lod.SetReferencePosition(RVec3(0, 0, 8));
		lod.Update(*context.GetSystem(), 0.1f);
		const CollisionLODEntry *row = lod.FindEntry(body_id);
		CHECK(row->mDistanceTier == 1);
		CHECK(lod.GetStats().mDeferredByDwell >= 1);

		// Keep the refined target and advance the clock past the dwell time.
		for (int i = 0; i < 20 && row->mDistanceTier != 0; ++i)
			lod.Update(*context.GetSystem(), 0.1f);
		CHECK(row->mDistanceTier == 0);
		CHECK(lod.GetStats().mRefineSwitches == 1);
	}

	// A body in contact must not be coarsened; once the contact is gone the switch proceeds.
	TEST_CASE("LOD_ContactDefersCoarsen")
	{
		PhysicsTestContext context;
		Body &floor = context.CreateFloor();
		BodyID floor_id = floor.GetID();

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(0.5f));
		BodyCreationSettings box_settings(fine.GetPtr(), RVec3(0, 0.55f, 0), Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING);
		box_settings.mAllowSleeping = false;
		Body &box = context.CreateBody(box_settings, EActivation::Activate);
		BodyID body_id = box.GetID();

		// Settle onto the floor so the contact cache contains a persistent manifold.
		context.Simulate(0.5f);

		CollisionLODManager lod(MakeSettings());
		RefConst<Shape> coarse = new BoxShape(Vec3::sReplicate(0.5f)); // Same-size proxy, contains the fine bounds.
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		// First evaluation refreshes contact flags from the previous simulation step.
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		const CollisionLODEntry *row = lod.FindEntry(body_id);
		CHECK((row->mFlags & ECollisionLODFlagInContact) != 0);

		// Far away: classifier asks for the coarse tier but the contact guard defers it.
		lod.SetReferencePosition(RVec3(0, 0, 100));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK(row->mDistanceTier == 0);
		CHECK(context.GetBodyInterface().GetShape(body_id).GetPtr() == fine.GetPtr());
		CHECK(lod.GetStats().mDeferredByContact >= 1);
		CHECK(lod.GetStats().mTierSwitches == 0);
		CHECK(lod.GetStats().mGuardChecks == 0); // Contact policy vetoes before the guard query.

		// Remove the floor and step so the contact cache no longer reports a contact.
		RemoveBodyAndDestroy(context, floor_id);
		context.Simulate(0.2f);

		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK((row->mFlags & ECollisionLODFlagInContact) == 0);
		CHECK(row->mDistanceTier == 1);
		CHECK(context.GetBodyInterface().GetShape(body_id).GetPtr() == coarse.GetPtr());
		CHECK(lod.GetStats().mTierSwitches == 1);
	}

	// Switching to a proxy that would overlap another body is rejected by the penetration guard.
	TEST_CASE("LOD_PenetrationGuardBlocksAndRetries")
	{
		PhysicsTestContext context;
		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 0.0f;
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3(1.0f, 1.0f, 1.0f));
		RefConst<Shape> coarse = new BoxShape(Vec3(2.0f, 2.0f, 2.0f)); // Larger proxy.
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());

		// Blocker overlaps the coarse footprint (x in [1,2]) but only touches the fine box at x=1.
		RefConst<Shape> blocker_shape = new BoxShape(Vec3(0.5f, 0.5f, 0.5f));
		BodyID blocker_id = CreateStaticBox(context, blocker_shape.GetPtr(), RVec3(1.5f, 0, 0));

		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });
		lod.SetReferencePosition(RVec3(0, 0, 100));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);

		const CollisionLODEntry *row = lod.FindEntry(body_id);
		CHECK(row->mDistanceTier == 0);
		CHECK(context.GetBodyInterface().GetShape(body_id).GetPtr() == fine.GetPtr());
		CHECK(lod.GetStats().mGuardChecks >= 1);
		CHECK(lod.GetStats().mBlockedByPenetration >= 1);

		// Remove the blocker; the next evaluation retries and the guard now passes.
		RemoveBodyAndDestroy(context, blocker_id);
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK(row->mDistanceTier == 1);
		CHECK(context.GetBodyInterface().GetShape(body_id).GetPtr() == coarse.GetPtr());
		CHECK(lod.GetStats().mTierSwitches == 1);
	}

	// A simplified proxy that does not bound-contain the fine shape is detected and still guarded.
	TEST_CASE("LOD_NonContainingProxyDetectedAndGuarded")
	{
		PhysicsTestContext context;
		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 0.0f;
		settings.mPenetrationGuardEnabled = false; // Global guard off...
		settings.mGuardNonContainingAlways = true; // ...but non-containing proxies force the guard.
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3(1.0f, 1.0f, 1.0f));
		RefConst<Shape> tiny = new SphereShape(0.4f); // Bounds +/-0.4 cannot contain the +/-1 box.
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, tiny });

		lod.SetReferencePosition(RVec3(0, 0, 100));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);

		const CollisionLODEntry *row = lod.FindEntry(body_id);
		CHECK(row->mDistanceTier == 1);
		CHECK((row->mFlags & ECollisionLODFlagNonContaining) != 0);
		CHECK(lod.GetStats().mNonContainingSwitches == 1);
		CHECK(lod.GetStats().mGuardChecks == 1);
		CHECK(context.GetBodyInterface().GetShape(body_id)->GetSubType() == EShapeSubType::Sphere);
	}

	// Object scale is preserved across tier switches and explicit scale changes re-wrap shapes.
	TEST_CASE("LOD_ScalePreservedAcrossTiersAndChanges")
	{
		PhysicsTestContext context;
		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 0.0f;
		CollisionLODManager lod(settings);

		RefConst<Shape> fine_base = new BoxShape(Vec3(1.0f, 1.0f, 1.0f));
		RefConst<Shape> coarse_base = new SphereShape(1.0f); // Uniform scale is valid for spheres.
		RefConst<Shape> initial_scaled = new ScaledShape(fine_base.GetPtr(), Vec3(2.0f, 2.0f, 2.0f));
		BodyID body_id = CreateStaticBox(context, initial_scaled.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine_base, coarse_base });

		// The registration adopted the scale of the existing ScaledShape.
		RefConst<Shape> shape0 = context.GetBodyInterface().GetShape(body_id);
		CHECK(shape0->GetSubType() == EShapeSubType::Scaled);
		const ScaledShape *scaled0 = static_cast<const ScaledShape *>(shape0.GetPtr());
		CheckVec3Approx(scaled0->GetScale(), Vec3(2.0f, 2.0f, 2.0f));
		CHECK(scaled0->GetInnerShape() == fine_base.GetPtr());

		// Switching to the coarse tier keeps the scale and wraps the coarse shape.
		lod.SetReferencePosition(RVec3(0, 0, 100));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		RefConst<Shape> shape1 = context.GetBodyInterface().GetShape(body_id);
		CHECK(shape1->GetSubType() == EShapeSubType::Scaled);
		const ScaledShape *scaled1 = static_cast<const ScaledShape *>(shape1.GetPtr());
		CheckVec3Approx(scaled1->GetScale(), Vec3(2.0f, 2.0f, 2.0f));
		CHECK(scaled1->GetInnerShape() == coarse_base.GetPtr());
		CHECK_APPROX_EQUAL(shape1->GetLocalBounds().mMax.GetX(), 2.0f, 1.0e-5f);

		// Explicit uniform object scaling re-wraps the current (sphere) tier.
		lod.SetBodyScale(body_id, Vec3(3.0f, 3.0f, 3.0f));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		RefConst<Shape> shape2 = context.GetBodyInterface().GetShape(body_id);
		CHECK(shape2->GetSubType() == EShapeSubType::Scaled);
		const ScaledShape *scaled2 = static_cast<const ScaledShape *>(shape2.GetPtr());
		CheckVec3Approx(scaled2->GetScale(), Vec3(3.0f, 3.0f, 3.0f));
		CHECK(lod.GetStats().mScaleRefreshes == 1);
		Vec3 tracked_scale;
		CHECK(lod.GetBodyScale(body_id, tracked_scale));
		CheckVec3Approx(tracked_scale, Vec3(3.0f, 3.0f, 3.0f));
	}

	// Non-uniform object scaling is applied to scale-capable (box) LOD shapes.
	TEST_CASE("LOD_NonUniformScaleOnBox")
	{
		PhysicsTestContext context;
		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 0.0f;
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3(1.0f, 1.0f, 1.0f));
		RefConst<Shape> coarse = new BoxShape(Vec3(1.0f, 1.0f, 1.0f));
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		lod.SetBodyScale(body_id, Vec3(3.0f, 1.0f, 1.0f));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);

		RefConst<Shape> shape = context.GetBodyInterface().GetShape(body_id);
		CHECK(shape->GetSubType() == EShapeSubType::Scaled);
		const ScaledShape *scaled = static_cast<const ScaledShape *>(shape.GetPtr());
		CheckVec3Approx(scaled->GetScale(), Vec3(3.0f, 1.0f, 1.0f));
		CheckVec3Approx(shape->GetLocalBounds().mMax, Vec3(3.0f, 1.0f, 1.0f));
		CHECK(lod.GetStats().mScaleRefreshes == 1);
	}

	// An external ScaledShape replacement using the managed chain base is adopted by the table.
	TEST_CASE("LOD_ExternalScaleChangeAdopted")
	{
		PhysicsTestContext context;
		CollisionLODManager lod(MakeSettings());

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(1.0f));
		RefConst<Shape> coarse = new SphereShape(1.0f);
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		RefConst<Shape> externally_scaled = new ScaledShape(fine.GetPtr(), Vec3(4.0f, 4.0f, 4.0f));
		context.GetBodyInterface().SetShape(body_id, externally_scaled.GetPtr(), true, EActivation::DontActivate);

		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		const CollisionLODEntry *row = lod.FindEntry(body_id);
		CheckVec3Approx(row->mScale, Vec3(4.0f, 4.0f, 4.0f));
		CHECK(row->mCurrentShape.GetPtr() == externally_scaled.GetPtr());
	}

	// A scale growth that would cause penetration is rejected and the previous scale is kept.
	TEST_CASE("LOD_ScaleGrowthGuardReverts")
	{
		PhysicsTestContext context;
		CollisionLODManager lod(MakeSettings());

		RefConst<Shape> fine = new BoxShape(Vec3(1.0f, 1.0f, 1.0f));
		RefConst<Shape> coarse = new SphereShape(1.0f);
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());

		RefConst<Shape> blocker_shape = new BoxShape(Vec3(0.5f, 0.5f, 0.5f));
		BodyID blocker_id = CreateStaticBox(context, blocker_shape.GetPtr(), RVec3(1.5f, 0, 0));

		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		// Growing the fine box to half-extent 5 would swallow the blocker.
		lod.SetBodyScale(body_id, Vec3(5.0f, 5.0f, 5.0f));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);

		CHECK(lod.GetStats().mBlockedByPenetration >= 1);
		CHECK(context.GetBodyInterface().GetShape(body_id)->GetSubType() == EShapeSubType::Box);
		Vec3 scale;
		CHECK(lod.GetBodyScale(body_id, scale));
		CheckVec3Approx(scale, Vec3::sOne());

		RemoveBodyAndDestroy(context, blocker_id);
	}

	// Velocity adds a distance bias so fast close objects use a coarser tier.
	TEST_CASE("LOD_VelocityBiasSelectsCoarserTier")
	{
		PhysicsTestContext context;
		context.ZeroGravity();

		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 0.0f;
		settings.mVelocityDistanceBias = 0.5f; // 30 m/s * 0.5 s = 15 m, clamped to 10 m.
		settings.mMaxVelocityDistanceBias = 10.0f;
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(0.5f));
		RefConst<Shape> coarse = new SphereShape(0.5f);
		Body &body = context.CreateBox(RVec3::sZero(), Quat::sIdentity(), EMotionType::Dynamic, EMotionQuality::Discrete, Layers::MOVING, Vec3::sReplicate(0.5f), EActivation::Activate);
		BodyID body_id = body.GetID();
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		context.GetBodyInterface().SetLinearVelocity(body_id, Vec3(0.0f, 0.0f, 30.0f));

		// Geometrically close (5 m) but fast: effective distance 5 + 10 = 15 > boundary 10.
		lod.SetReferencePosition(RVec3(0, 0, 5));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 1);

		// Stopping removes the bias and the classifier refines again.
		context.GetBodyInterface().SetLinearVelocity(body_id, Vec3::sZero());
		lod.Update(*context.GetSystem(), 1.0f / 60.0f);
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 0);
	}

	// Attaching the manager to PhysicsSystem drives the table evaluation from Update every step.
	TEST_CASE("LOD_PhysicsSystemHookEvaluatesEveryStep")
	{
		PhysicsTestContext context(1.0f / 60.0f, 1, 0, 1024, 4096, 1024);
		CollisionLODSettings settings = MakeSettings();
		settings.mHysteresisDistance = 0.0f;
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(1.0f));
		RefConst<Shape> coarse = new SphereShape(1.0f);
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });

		context.GetSystem()->SetCollisionLODManager(&lod);
		lod.SetReferencePosition(RVec3(0, 0, 50));

		// A single PhysicsSystem::Update must run the LOD evaluation and commit the switch.
		context.SimulateSingleStep();
		CHECK(lod.FindEntry(body_id)->mDistanceTier == 1);
		CHECK(lod.GetStats().mTierSwitches == 1);
		CHECK(lod.GetStats().mUpdateCount == 1);

		context.GetSystem()->SetCollisionLODManager(nullptr);
	}

	// Unregister removes the row; a body that disappears is reported but does not crash the scan.
	TEST_CASE("LOD_UnregisterAndMissingBody")
	{
		PhysicsTestContext context;
		CollisionLODManager lod(MakeSettings());

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(1.0f));
		RefConst<Shape> coarse = new SphereShape(1.0f);
		BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
		RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });
		CHECK(lod.UnregisterBody(body_id));
		CHECK(lod.FindEntry(body_id) == nullptr);
		CHECK_FALSE(lod.UnregisterBody(body_id));

		BodyID gone_id = CreateStaticBox(context, fine.GetPtr(), RVec3(5, 0, 0));
		RegisterChain(lod, *context.GetSystem(), gone_id, { fine, coarse });
		RemoveBodyAndDestroy(context, gone_id);

		lod.SetReferencePosition(RVec3(0, 0, 100));
		lod.Update(*context.GetSystem(), 1.0f / 60.0f); // Must not crash.
		CHECK(lod.GetStats().mMissingBodyEvaluations >= 1);
		CHECK(lod.FindEntry(gone_id) != nullptr); // Row stays so the user can unregister it.
	}

	// Performance gate: classifying 10 000 rows must take <= 1 ms in optimized builds.
	TEST_CASE("LOD_Performance_10000Objects")
	{
		constexpr uint32 cObjectCount = 10000;
		PhysicsTestContext context(1.0f / 60.0f, 1, 0, cObjectCount + 64, 65536, 16384);

		CollisionLODSettings settings;
		settings.mTierDistances = { 10.0f, 25.0f, 50.0f };
		settings.mHysteresisDistance = 1.0f;
		settings.mMinTierDwellTime = 0.25f;
		settings.mVelocityDistanceBias = 0.0f;
		settings.mContactScanEnabled = false; // Measure the decision loop itself.
		CollisionLODManager lod(settings);

		RefConst<Shape> fine = new BoxShape(Vec3::sReplicate(0.5f));
		RefConst<Shape> coarse = new SphereShape(0.5f);

		for (uint32 i = 0; i < cObjectCount; ++i)
		{
			BodyID body_id = CreateStaticBox(context, fine.GetPtr(), RVec3::sZero());
			RegisterChain(lod, *context.GetSystem(), body_id, { fine, coarse });
		}
		CHECK(lod.GetTable().size() == cObjectCount);

		// All objects are close to the reference, so the classifier stays on tier 0 (no switches,
		// no guard queries in the timed path).
		lod.SetReferencePosition(RVec3(0, 0, 5));

		for (int i = 0; i < 5; ++i)
			lod.EvaluateTable(*context.GetSystem(), 1.0f / 60.0f);

		double best_ms = 1.0e9;
		for (int i = 0; i < 30; ++i)
		{
			auto start = std::chrono::steady_clock::now();
			lod.EvaluateTable(*context.GetSystem(), 1.0f / 60.0f);
			auto end = std::chrono::steady_clock::now();
			best_ms = std::min(best_ms, std::chrono::duration<double, std::milli>(end - start).count());
		}

		MESSAGE("CollisionLOD decision for 10000 objects best=" << best_ms
			<< " ms, manager-reported last=" << lod.GetStats().mLastEvaluationTimeMs << " ms");

#ifdef JPH_DEBUG
		// Debug builds are -O0 with assertions; only enforce a loose regression sanity bound.
		CHECK(best_ms < 25.0);
#else
		CHECK(best_ms < 1.0);
#endif
	}
}
