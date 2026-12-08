// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include "Layers.h"

#include <Jolt/Physics/Character/CharacterDismount.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("CharacterDismountTests")
{
	// Character capsule dimensions. The runtime shape is a CapsuleShape wrapped so that its
	// bottom sits at the character root (the CharacterVirtual convention).
	static constexpr float cRadius = 0.3f;
	static constexpr float cCylinderHalfHeight = 0.55f;
	static constexpr float cSkin = 0.02f;
	static constexpr float cMaxWalkSlope = DegreesToRadians(60.0f);
	static constexpr float cDt = 1.0f / 60.0f;
	static constexpr float cExitDistance = 1.35f; // vehicle half width 0.9 + radius 0.3 + margin

	// Build the standard scene: a huge rotated box forming a slope plus a static box representing
	// the vehicle aligned to the slope (long axis along the slope gradient X, exit sides along Z).
	struct SceneInfo
	{
		BodyID								mRampID;
		BodyID								mVehicleID;
		RVec3								mSeatPosition { RVec3::sZero() };
		Vec3								mExitSide { Vec3::sAxisZ() };
		Vec3								mOppositeSide { -Vec3::sAxisZ() };
		Quat								mSlopeRotation { Quat::sIdentity() };
		float								mAngleDegrees = 0.0f;
	};

	static Ref<Shape> MakeCharacterShape()
	{
		return new RotatedTranslatedShape(Vec3(0, cCylinderHalfHeight + cRadius, 0), Quat::sIdentity(), new CapsuleShape(cCylinderHalfHeight, cRadius));
	}

	static SceneInfo BuildSlopeScene(PhysicsTestContext &ioContext, float inAngleDegrees)
	{
		const float angle = DegreesToRadians(inAngleDegrees);
		const Quat rotation = Quat::sRotation(Vec3::sAxisZ(), angle);
		const Vec3 normal = rotation.RotateAxisY();

		// Slope: thin huge box, its local top face plane is n . x = 0.5.
		Body &ramp = ioContext.CreateBox(RVec3::sZero(), rotation, EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, Vec3(30.0f, 0.5f, 30.0f));

		// Vehicle: half extents (length along gradient X, height Y, width Z). Positioned so its
		// bottom face lies exactly on the ramp plane.
		const Vec3 vehicle_half_extent(1.8f, 0.35f, 0.9f);
		const RVec3 vehicle_position = RVec3(normal * (0.5f + vehicle_half_extent.GetY()));
		Body &vehicle = ioContext.CreateBox(vehicle_position, rotation, EMotionType::Static, EMotionQuality::Discrete, Layers::NON_MOVING, vehicle_half_extent);

		// Driver seat: slightly above the vehicle body center in vehicle local space.
		const RVec3 seat_position = vehicle_position + RVec3(rotation * Vec3(0.0f, 0.1f, 0.0f));

		SceneInfo scene;
		scene.mRampID = ramp.GetID();
		scene.mVehicleID = vehicle.GetID();
		scene.mSeatPosition = seat_position;
		scene.mSlopeRotation = rotation;
		scene.mAngleDegrees = inAngleDegrees;
		return scene;
	}

	static CharacterDismountSettings MakeSettings(const SceneInfo &inScene, const Shape *inShape, Vec3Arg inIncomingVelocity = Vec3::sZero(), float inMaxSlopeDegrees = 60.0f, bool inBothSides = true)
	{
		CharacterDismountSettings settings;
		settings.mSeatPosition = inScene.mSeatPosition;
		settings.mExitDirections.push_back(inScene.mExitSide);
		if (inBothSides)
			settings.mExitDirections.push_back(inScene.mOppositeSide);
		settings.mExitDistance = cExitDistance;
		settings.mDistanceOffsets.clear();
		settings.mDistanceOffsets.push_back(0.0f);
		settings.mBlockerBodyIDs.push_back(inScene.mVehicleID);
		settings.mMaxSlopeAngle = DegreesToRadians(inMaxSlopeDegrees);
		settings.mSkinWidth = cSkin;
		settings.mCharacterRadius = cRadius;
		settings.mCharacterShape = inShape;
		settings.mIncomingVelocity = inIncomingVelocity;
		return settings;
	}

	// Independent acceptance oracle for one dismount result:
	//  - the solver succeeded and reports a real surface;
	//  - the surface is walkable for the configured slope limit;
	//  - the placed capsule does not penetrate the reported plane beyond tolerance (the root-cause
	//    check for the "stuck in ground" failure) and is not floating far above it;
	//  - the outgoing velocity has no component into the surface (the root-cause check for the
	//    "bounced into the air" failure).
	static bool ValidateLanding(const CharacterDismountResult &inResult, float inMaxSlopeAngle, std::string &outReason)
	{
		if (!inResult.mSucceeded)
		{
			outReason = "solver reported no valid landing spot";
			return false;
		}
		if (inResult.mGroundBodyID.IsInvalid())
		{
			outReason = "no ground body reported";
			return false;
		}
		if (inResult.mSlopeAngle > inMaxSlopeAngle + 1.0e-4f)
		{
			std::ostringstream stream;
			stream << "slope angle " << inResult.mSlopeAngle * 180.0 / JPH_PI << " exceeds limit";
			outReason = stream.str();
			return false;
		}

		const Vec3 normal = inResult.mGroundNormal;
		const Vec3 root = static_cast<Vec3>(inResult.mPosition);
		const Vec3 ground = static_cast<Vec3>(inResult.mGroundPosition);

		// Lower sphere center of the bottom-at-origin capsule is root + up * radius.
		const float normal_gap = normal.Dot(root + Vec3::sAxisY() * cRadius - ground) - cRadius;
		if (normal_gap < -1.0e-3f)
		{
			std::ostringstream stream;
			stream << "capsule penetrates surface by " << -normal_gap << " m";
			outReason = stream.str();
			return false;
		}
		if (normal_gap > cSkin + 0.05f)
		{
			std::ostringstream stream;
			stream << "capsule floats " << normal_gap << " m above surface";
			outReason = stream.str();
			return false;
		}

		if (inResult.mVelocity.Dot(normal) < -1.0e-4f)
		{
			outReason = "outgoing velocity points into the ground";
			return false;
		}
		return true;
	}

	// Contact listener that removes sliding velocity while the character is in contact (no player
	// input), matching the settle pattern used by CharacterVirtualTests.
	struct SettleListener : public CharacterContactListener
	{
		virtual void OnContactSolve(const CharacterVirtual *, const BodyID &, const SubShapeID &, RVec3Arg, Vec3Arg, Vec3Arg, const PhysicsMaterial *, Vec3Arg, Vec3 &ioNewCharacterVelocity) override
		{
			ioNewCharacterVelocity = Vec3::sZero();
		}
	};

	static void SettleCharacter(PhysicsTestContext &ioContext, CharacterVirtual &ioCharacter, int inSteps, bool inKillSlide = true)
	{
		SettleListener listener;
		if (inKillSlide)
			ioCharacter.SetListener(&listener);

		TempAllocatorMalloc allocator;
		for (int step = 0; step < inSteps; ++step)
		{
			Vec3 velocity = ioCharacter.GetLinearVelocity() + ioContext.GetSystem()->GetGravity() * cDt;
			ioCharacter.SetLinearVelocity(velocity);
			ioCharacter.Update(cDt, ioContext.GetSystem()->GetGravity(),
							  ioContext.GetSystem()->GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
							  ioContext.GetSystem()->GetDefaultLayerFilter(Layers::MOVING),
							  BodyFilter(), ShapeFilter(), allocator);
		}

		ioCharacter.SetListener(nullptr);
	}

	// ---------------------------------------------------------------------------------------------
	// Acceptance 1: every slope angle and every speed lands on a walkable surface, zero failures.
	// ---------------------------------------------------------------------------------------------
	TEST_CASE("TestDismountSlopeSpeedMatrix")
	{
		const float angles_degrees[] = { 0.0f, 5.0f, 10.0f, 15.0f, 20.0f, 30.0f, 40.0f, 50.0f };
		const float speeds[] = { 0.0f, 1.0f, 5.0f, 15.0f, 30.0f };

		Ref<Shape> character_shape = MakeCharacterShape();
		int total_cases = 0;
		int failure_count = 0;
		std::vector<std::string> failures;

		for (float angle_degrees : angles_degrees)
		{
			PhysicsTestContext context;
			SceneInfo scene = BuildSlopeScene(context, angle_degrees);
			CharacterDismountSolver solver(*context.GetSystem());

			// Zero speed baseline; geometry-only placement must not depend on velocity.
			CharacterDismountSettings baseline_settings = MakeSettings(scene, character_shape.GetPtr());
			CharacterDismountResult baseline = solver.Resolve(baseline_settings);
			std::string reason;
			CHECK(ValidateLanding(baseline, cMaxWalkSlope, reason));
			CHECK(baseline.mAcceptedCandidate == 0); // preferred +Z side at base distance succeeds first
			const RVec3 baseline_position = baseline.mPosition;
			++total_cases;
			if (!baseline.mSucceeded || !ValidateLanding(baseline, cMaxWalkSlope, reason))
			{
				++failure_count;
				failures.push_back("angle " + std::to_string(angle_degrees) + " speed 0: " + reason);
			}

			// Slope tangent along the gradient (vehicle long axis / local X).
			const Vec3 slope_tangent = scene.mSlopeRotation.RotateAxisX();

			for (float speed : speeds)
			{
				for (int direction_sign : { -1, 1 })
				{
					const Vec3 velocity = slope_tangent * (speed * static_cast<float>(direction_sign));
					CharacterDismountSettings settings = MakeSettings(scene, character_shape.GetPtr(), velocity);
					CharacterDismountResult result = solver.Resolve(settings);

					std::string case_reason;
					const bool ok = ValidateLanding(result, cMaxWalkSlope, case_reason);
					++total_cases;
					if (!ok)
					{
						++failure_count;
						std::ostringstream stream;
						stream << "angle " << angle_degrees << " speed " << speed << " sign " << direction_sign << ": " << case_reason;
						failures.push_back(stream.str());
					}

					// Speed must only affect the outgoing velocity, never the geometric landing point.
					CHECK_APPROX_EQUAL(result.mPosition, baseline_position, 1.0e-10_r);
					CHECK(result.mVelocity.Dot(result.mGroundNormal) >= -1.0e-4f);

					// The decision trail records the accepted candidate with all required fields.
					CHECK(!result.mCandidates.empty());
					const CharacterDismountCandidateRecord &accepted = result.mCandidates[result.mAcceptedCandidate];
					CHECK(accepted.mAccepted);
					CHECK(accepted.mRejectReason == ECharacterDismountRejectReason::None);
					CHECK(accepted.mHitBodyID == result.mGroundBodyID);
					CHECK(accepted.mSlopeAngle >= 0.0f);
					CHECK(accepted.mSlopeAngle <= cMaxWalkSlope + 1.0e-4f);
				}
			}
		}

		MESSAGE("Dismount slope/speed matrix: " << total_cases << " cases, " << failure_count << " failures");
		for (const std::string &failure : failures)
			MESSAGE(failure.c_str());
		CHECK(total_cases == 88);
		CHECK(failure_count == 0);
	}

	// ---------------------------------------------------------------------------------------------
	// End-to-end check: place a real CharacterVirtual at the solved pose and step it.
	// It must become supported by the slope and never pop upward or sink through the surface.
	// ---------------------------------------------------------------------------------------------
	TEST_CASE("TestDismountEndToEndCharacter")
	{
		const float angles_degrees[] = { 0.0f, 15.0f, 35.0f, 50.0f };
		Ref<Shape> character_shape = MakeCharacterShape();

		for (float angle_degrees : angles_degrees)
		{
			PhysicsTestContext context;
			SceneInfo scene = BuildSlopeScene(context, angle_degrees);
			CharacterDismountSolver solver(*context.GetSystem());

			CharacterDismountSettings settings = MakeSettings(scene, character_shape.GetPtr());
			CharacterDismountResult result = solver.Resolve(settings);
			CHECK(result.mSucceeded);

			CharacterVirtualSettings character_settings;
			character_settings.mShape = character_shape;
			character_settings.mMaxSlopeAngle = cMaxWalkSlope;
			character_settings.mCharacterPadding = cSkin;
			CharacterVirtual character(&character_settings, result.mPosition, Quat::sIdentity(), 0, context.GetSystem());

			// Settle for half a second with gravity and no player input.
			SettleCharacter(context, character, 30);

			CHECK(character.IsSupported());
			CHECK(character.GetGroundState() != CharacterBase::EGroundState::InAir);

			// No launch: the character root must not end up materially above the solved spot.
			CHECK(character.GetPosition().GetY() <= result.mPosition.GetY() + 0.25_r);

			// It stays on the same slope body (or the ramp), not embedded in the vehicle.
			CHECK(character.GetGroundBodyID() != scene.mVehicleID);
		}

		// High speed dismount along the slope: the safe outgoing velocity must not launch the character.
		{
			PhysicsTestContext context;
				SceneInfo scene = BuildSlopeScene(context, 20.0f);
			CharacterDismountSolver solver(*context.GetSystem());
			const Vec3 tangent = scene.mSlopeRotation.RotateAxisX();
			// Vehicle moving down the gradient: velocity is exactly tangent to the slope, so the
			// solver keeps the full speed while removing any into-ground normal component.
			CharacterDismountSettings settings = MakeSettings(scene, character_shape.GetPtr(), -tangent * 30.0f);
			CharacterDismountResult result = solver.Resolve(settings);
			CHECK(result.mSucceeded);
			CHECK_APPROX_EQUAL(result.mVelocity.Length(), 30.0f, 1.0e-3f); // tangent projection preserves speed
			CHECK(result.mVelocity.Dot(result.mGroundNormal) >= -1.0e-4f);

			CharacterVirtualSettings character_settings;
			character_settings.mShape = character_shape;
			character_settings.mMaxSlopeAngle = cMaxWalkSlope;
			character_settings.mCharacterPadding = cSkin;
			CharacterVirtual character(&character_settings, result.mPosition, Quat::sIdentity(), 0, context.GetSystem());
			character.SetLinearVelocity(result.mVelocity);

			TempAllocatorMalloc allocator;
			float max_y = character.GetPosition().GetY();
			for (int step = 0; step < 10; ++step)
			{
				Vec3 velocity = character.GetLinearVelocity() + context.GetSystem()->GetGravity() * cDt;
				character.SetLinearVelocity(velocity);
				character.Update(cDt, context.GetSystem()->GetGravity(),
								 context.GetSystem()->GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
								 context.GetSystem()->GetDefaultLayerFilter(Layers::MOVING),
								 BodyFilter(), ShapeFilter(), allocator);
				max_y = max(max_y, character.GetPosition().GetY());
			}
			CHECK(character.IsSupported());
			// Downhill travel only decreases the root height; a depenetration pop would spike it.
			CHECK(max_y <= result.mPosition.GetY() + 0.1_r);
		}
	}

	// ---------------------------------------------------------------------------------------------
	// Acceptance 3: 1000 consecutive mount/dismount cycles return the identical landing point.
	// ---------------------------------------------------------------------------------------------
	TEST_CASE("TestDismount1000CyclesNoDrift")
	{
		PhysicsTestContext context;
		SceneInfo scene = BuildSlopeScene(context, 20.0f);
		CharacterDismountSolver solver(*context.GetSystem());
		Ref<Shape> character_shape = MakeCharacterShape();

		CharacterDismountSettings settings;
		settings.mSeatPosition = scene.mSeatPosition;
		settings.mExitDirections.push_back(scene.mExitSide); // deterministic preferred side only
		settings.mExitDistance = cExitDistance;
		settings.mDistanceOffsets.clear();
		settings.mDistanceOffsets.push_back(0.0f);
		settings.mBlockerBodyIDs.push_back(scene.mVehicleID);
		settings.mMaxSlopeAngle = cMaxWalkSlope;
		settings.mSkinWidth = cSkin;
		settings.mCharacterRadius = cRadius;
		settings.mCharacterShape = character_shape.GetPtr();

		CharacterVirtualSettings character_settings;
		character_settings.mShape = character_shape;
		character_settings.mMaxSlopeAngle = cMaxWalkSlope;
		character_settings.mCharacterPadding = cSkin;
		CharacterVirtual character(&character_settings, scene.mSeatPosition, Quat::sIdentity(), 0, context.GetSystem());

		constexpr int cNumCycles = 1000;
		CharacterDismountResult first_result = solver.Resolve(settings);
		CHECK(first_result.mSucceeded);
		const RVec3 first_position = first_result.mPosition;
		const Vec3 first_normal = first_result.mGroundNormal;
		float max_position_delta = 0.0f;
		int success_count = 0;

		for (int cycle = 0; cycle < cNumCycles; ++cycle)
		{
			// Mount: the character is attached to the seat again.
			character.SetPosition(scene.mSeatPosition);

			// Dismount: run the decision and hand the pose to the character.
			CharacterDismountResult result = solver.Resolve(settings);
			if (result.mSucceeded)
				++success_count;

			// Bit exact repeatability of the landing point and normal.
			CHECK(result.mPosition.GetX() == first_position.GetX());
			CHECK(result.mPosition.GetY() == first_position.GetY());
			CHECK(result.mPosition.GetZ() == first_position.GetZ());
			CHECK(result.mGroundNormal.GetX() == first_normal.GetX());
			CHECK(result.mGroundNormal.GetY() == first_normal.GetY());
			CHECK(result.mGroundNormal.GetZ() == first_normal.GetZ());

			const float delta = static_cast<Vec3>(result.mPosition - first_position).Length();
			max_position_delta = max(max_position_delta, delta);

			character.SetPosition(result.mPosition);
			character.SetLinearVelocity(Vec3::sZero());
		}

		MESSAGE("1000 mount/dismount cycles: successes=" << success_count << ", max landing drift=" << max_position_delta << " m");
		CHECK(success_count == cNumCycles);
		CHECK(max_position_delta == 0.0f);

		// After the thousandth dismount the character still settles on the slope.
		SettleCharacter(context, character, 20);
		CHECK(character.IsSupported());
	}

	// ---------------------------------------------------------------------------------------------
	// Fallback: a candidate column that starts over the vehicle is rejected (BlockedBody) and the
	// solver retries at a larger distance until it finds the open ground beside the vehicle.
	// ---------------------------------------------------------------------------------------------
	TEST_CASE("TestDismountCandidateFallback")
	{
		PhysicsTestContext context;
		SceneInfo scene = BuildSlopeScene(context, 20.0f);
		CharacterDismountSolver solver(*context.GetSystem());
		Ref<Shape> character_shape = MakeCharacterShape();

		CharacterDismountSettings settings;
		settings.mSeatPosition = scene.mSeatPosition;
		settings.mExitDirections.push_back(scene.mExitSide); // one side only
		settings.mExitDistance = 0.5f; // column starts inside the vehicle footprint
		settings.mDistanceOffsets.clear();
		settings.mDistanceOffsets.push_back(0.0f);	// 0.5 m: over the vehicle -> blocked
		settings.mDistanceOffsets.push_back(0.9f);	// 1.4 m: clear of the vehicle -> ground
		settings.mDistanceOffsets.push_back(1.6f);	// 2.1 m: further out
		settings.mBlockerBodyIDs.push_back(scene.mVehicleID);
		settings.mMaxSlopeAngle = cMaxWalkSlope;
		settings.mSkinWidth = cSkin;
		settings.mCharacterRadius = cRadius;
		settings.mCharacterShape = character_shape.GetPtr();

		CharacterDismountResult result = solver.Resolve(settings);
		CHECK(result.mSucceeded);
		CHECK(result.mAcceptedCandidate == 1);
		CHECK(result.mCandidates.size() == 2);
		CHECK(result.mCandidates[0].mRejectReason == ECharacterDismountRejectReason::BlockedBody);
		CHECK(result.mCandidates[0].mHitBodyID == scene.mVehicleID);
		CHECK(result.mCandidates[1].mAccepted);
		CHECK(result.mCandidates[1].mRejectReason == ECharacterDismountRejectReason::None);
		CHECK(result.mGroundBodyID != scene.mVehicleID);

		std::string reason;
		CHECK(ValidateLanding(result, cMaxWalkSlope, reason));
	}

	// ---------------------------------------------------------------------------------------------
	// Boundary: a slope steeper than the character can walk must never produce a landing pose;
	// every candidate is recorded as SurfaceTooSteep and the solver reports failure honestly.
	// ---------------------------------------------------------------------------------------------
	TEST_CASE("TestDismountSteepSlopeRejected")
	{
		PhysicsTestContext context;
		SceneInfo scene = BuildSlopeScene(context, 70.0f);
		CharacterDismountSolver solver(*context.GetSystem());
		Ref<Shape> character_shape = MakeCharacterShape();

		CharacterDismountSettings settings = MakeSettings(scene, character_shape.GetPtr(), Vec3::sZero(), 50.0f);
		CharacterDismountResult result = solver.Resolve(settings);

		CHECK(!result.mSucceeded);
		CHECK(result.mAcceptedCandidate == 0); // sentinel stays 0 but mSucceeded is false
		CHECK(result.mPosition == RVec3::sZero());
		CHECK(!result.mCandidates.empty());
		for (const CharacterDismountCandidateRecord &candidate : result.mCandidates)
		{
			CHECK(!candidate.mAccepted);
			CHECK(candidate.mRejectReason == ECharacterDismountRejectReason::SurfaceTooSteep);
			CHECK(candidate.mSlopeAngle > DegreesToRadians(50.0f));
		}
	}

	// ---------------------------------------------------------------------------------------------
	// Performance: the new decision must cost at most 1.1x the naive same-query-class dismount
	// check (one capsule cast + direct placement). Best-of-rounds timing in optimized builds.
	// ---------------------------------------------------------------------------------------------
	struct LegacyRayResult
	{
		bool								mHit = false;
		RVec3								mPosition { RVec3::sZero() };
	};

	static LegacyRayResult LegacyRayDismount(PhysicsSystem &inSystem, const SceneInfo &inScene, float inDistance)
	{
		const Vec3 up = Vec3::sAxisY();
		const Vec3 column = static_cast<Vec3>(inScene.mSeatPosition) + inScene.mExitSide * inDistance;
		const Vec3 origin = column + up * 2.5f;
		const Vec3 direction = -up * 5.0f;
		RRayCast ray(RVec3(origin), direction);
		RayCastResult hit;
		const bool has_hit = inSystem.GetNarrowPhaseQuery().CastRay(ray, hit);
		if (!has_hit)
			return LegacyRayResult();
		return LegacyRayResult { true, RVec3(origin + direction * hit.mFraction) };
	}

	static RVec3 LegacyCastDismount(PhysicsSystem &inSystem, const Shape *inShape, const SceneInfo &inScene, float inDistance)
	{
		const Vec3 up = Vec3::sAxisY();
		const Vec3 column = static_cast<Vec3>(inScene.mSeatPosition) + inScene.mExitSide * inDistance;
		const Vec3 start_root = column + up * 2.5f;
		const Quat rotation = Quat::sFromTo(Vec3::sAxisY(), up);
		const RMat44 world_transform = RMat44::sRotationTranslation(rotation, RVec3(start_root));
		const Vec3 direction = -up * 5.0f;
		RShapeCast shape_cast = RShapeCast::sFromWorldTransform(inShape, Vec3::sOne(), world_transform, direction);
		ShapeCastSettings cast_settings;
		cast_settings.SetBackFaceMode(EBackFaceMode::CollideWithBackFaces);
		cast_settings.mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
		cast_settings.mUseShrunkenShapeAndConvexRadius = true;
		ClosestHitCollisionCollector<CastShapeCollector> collector;
		inSystem.GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3::sZero(), collector);
		if (!collector.HadHit())
			return RVec3::sNaN();
		return RVec3(start_root + direction * collector.mHit.mFraction);
	}

	template <class TFunction>
	static double BenchmarkBestMilliseconds(TFunction &&inFunction, int inIterations, int inRounds)
	{
		double best_ms = 1.0e100;
		for (int round = 0; round < inRounds; ++round)
		{
			const auto start = std::chrono::high_resolution_clock::now();
			for (int iteration = 0; iteration < inIterations; ++iteration)
				inFunction();
			const auto end = std::chrono::high_resolution_clock::now();
			const double elapsed_ms = std::chrono::duration<double, std::milli>(end - start).count();
			best_ms = min(best_ms, elapsed_ms);
		}
		return best_ms;
	}

	TEST_CASE("TestDismountPerformanceBudget")
	{
		PhysicsTestContext context(1.0f / 60.0f, 1, 0, 1024, 4096, 1024);
		SceneInfo scene = BuildSlopeScene(context, 15.0f);
		CharacterDismountSolver solver(*context.GetSystem());
		Ref<Shape> character_shape = MakeCharacterShape();
		CharacterDismountSettings settings = MakeSettings(scene, character_shape.GetPtr());
		settings.mDistanceOffsets.clear();
		settings.mDistanceOffsets.push_back(0.0f); // success on the first candidate

		// Warm up all code paths and caches.
		double sink = 0.0;
		for (int i = 0; i < 2000; ++i)
		{
			CharacterDismountResult warm = solver.Resolve(settings);
			sink += static_cast<Vec3>(warm.mPosition).GetY();
			LegacyRayResult ray_warm = LegacyRayDismount(*context.GetSystem(), scene, cExitDistance);
			sink += static_cast<Vec3>(ray_warm.mPosition).GetY();
			sink += static_cast<Vec3>(LegacyCastDismount(*context.GetSystem(), character_shape.GetPtr(), scene, cExitDistance)).GetY();
		}
		CHECK(isfinite(sink));

#ifdef JPH_DEBUG
		MESSAGE("Debug build: timing gate skipped (optimized builds enforce the 1.1x budget)");
		for (int i = 0; i < 200; ++i)
		{
			CharacterDismountResult result = solver.Resolve(settings);
			CHECK(result.mSucceeded);
		}
#else
		constexpr int cIterations = 20000;
		constexpr int cRounds = 7;

		const double new_ms = BenchmarkBestMilliseconds([&]()
		{
			CharacterDismountResult result = solver.Resolve(settings);
			sink += static_cast<Vec3>(result.mPosition).GetY();
		}, cIterations, cRounds);

		const double ray_ms = BenchmarkBestMilliseconds([&]()
		{
			LegacyRayResult result = LegacyRayDismount(*context.GetSystem(), scene, cExitDistance);
			sink += static_cast<Vec3>(result.mPosition).GetY();
		}, cIterations, cRounds);

		const double cast_ms = BenchmarkBestMilliseconds([&]()
		{
			RVec3 position = LegacyCastDismount(*context.GetSystem(), character_shape.GetPtr(), scene, cExitDistance);
			sink += static_cast<Vec3>(position).GetY();
		}, cIterations, cRounds);

		const double ratio_vs_ray = new_ms / ray_ms;
		const double ratio_vs_cast = new_ms / cast_ms;
		MESSAGE("Dismount decision best-of-" << cRounds << " for " << cIterations << " calls: new=" << new_ms
				<< " ms, legacyRay=" << ray_ms << " ms (ratio " << ratio_vs_ray << "), legacyCast=" << cast_ms
				<< " ms (ratio " << ratio_vs_cast << ")");
		CHECK(isfinite(sink));

		// The new decision adds deterministic candidate bookkeeping and slope correction around the
		// same single capsule cast as the naive check; it must stay within the 1.1x budget.
		CHECK(ratio_vs_cast <= 1.10);
#endif
	}
}
