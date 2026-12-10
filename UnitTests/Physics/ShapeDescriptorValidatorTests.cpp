// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "PhysicsTestContext.h"
#include <Jolt/Physics/Collision/Shape/ShapeDescriptorValidator.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Core/StreamWrapper.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <atomic>
#include <sstream>
#include <thread>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("ShapeDescriptorValidatorTests")
{
	using Validator = ShapeDescriptorValidator;
	using EResult = Validator::EResult;
	using EMode = Validator::EMode;

	TEST_CASE("TestSizeCategories")
	{
		// A valid box
		BoxShapeSettings valid(Vec3(0.5f, 1.0f, 2.0f));
		CHECK(Validator::Validate(valid).IsValid());

		// Zero sized dimensions are rejected in strict mode but are allowed by the legacy physics creation path
		BoxShapeSettings zero(Vec3::sZero());
		CHECK(Validator::Validate(zero).GetResult() == EResult::InvalidSizeZero);
		CHECK(Validator::Validate(zero, EMode::Physics).IsValid());

		// Negative sized dimensions are never accepted
		BoxShapeSettings negative(Vec3(-1.0f, 1.0f, 1.0f));
		CHECK(Validator::Validate(negative).GetResult() == EResult::InvalidSizeNegative);
		CHECK(Validator::Validate(negative, EMode::Physics).GetResult() == EResult::InvalidSizeNegative);

		// An extreme aspect ratio is an authoring error in strict mode
		BoxShapeSettings aspect(Vec3(1.0e-5f, 1.0f, 1.0f));
		CHECK(Validator::Validate(aspect).GetResult() == EResult::InvalidAspectRatio);
		CHECK(Validator::Validate(aspect, EMode::Physics).IsValid());

		// A non-finite value must never reach shape construction
		SphereShapeSettings nan(numeric_limits<float>::quiet_NaN());
		CHECK(Validator::Validate(nan).GetResult() == EResult::InvalidSizeNonFinite);
		CHECK(Validator::Validate(nan, EMode::Physics).GetResult() == EResult::InvalidSizeNonFinite);
	}

	TEST_CASE("TestDeeplyNestedCompound")
	{
		Ref<ShapeSettings> current = new BoxShapeSettings(Vec3::sOne());
		for (uint i = 0; i < Validator::cMaxDepth + 2; ++i)
		{
			Ref<StaticCompoundShapeSettings> compound = new StaticCompoundShapeSettings();
			compound->AddShape(Vec3::sZero(), Quat::sIdentity(), current);
			current = compound;
		}

		CHECK(Validator::Validate(*current).GetResult() == EResult::InvalidDepth);
	}

	TEST_CASE("TestMalformedSerializedShape")
	{
		{
			// Invalid shape type id must be rejected before indexing the shape registry
			ostringstream stream;
			StreamOutWrapper out(stream);
			out.Write(uint8(0xff));

			istringstream in_stream(stream.str());
			StreamInWrapper in(in_stream);
			Shape::ShapeResult result = Shape::sRestoreFromBinaryState(in);
			CHECK(result.HasError());
		}

		{
			// A parent that references itself as a child must be rejected as a cycle
			ostringstream stream;
			StreamOutWrapper out(stream);
			out.Write(uint32(0));										// Shape ID
			out.Write(EShapeSubType::StaticCompound);					// Shape type
			out.Write(uint64(0));										// User data
			out.Write(Vec3::sZero());									// Center of mass
			out.Write(Vec3::sZero());									// Local bounds min
			out.Write(Vec3::sZero());									// Local bounds max
			out.Write(0.0f);											// Inner radius
			out.Write(uint32(1));										// Number of compound sub shapes
			out.Write(uint32(0));										// Sub shape user data
			out.Write(Float3(0, 0, 0));									// Sub shape position
			out.Write(Float3(0, 0, 0));									// Sub shape rotation
			out.Write(uint32(1));										// Number of children
			out.Write(uint32(0));										// Child ID (points back to parent)

			istringstream in_stream(stream.str());
			StreamInWrapper in(in_stream);
			Shape::IDToShapeMap shape_map;
			Shape::IDToMaterialMap material_map;
			Shape::ShapeResult result = Shape::sRestoreWithChildren(in, shape_map, material_map);
			CHECK(result.HasError());
		}

		{
			// A child count that does not match the compound shape data must be rejected
			ostringstream stream;
			StreamOutWrapper out(stream);
			out.Write(uint32(0));										// Shape ID
			out.Write(EShapeSubType::StaticCompound);					// Shape type
			out.Write(uint64(0));										// User data
			out.Write(Vec3::sZero());									// Center of mass
			out.Write(Vec3::sZero());									// Local bounds min
			out.Write(Vec3::sZero());									// Local bounds max
			out.Write(0.0f);											// Inner radius
			out.Write(uint32(1));										// Number of compound sub shapes
			out.Write(uint32(0));										// Sub shape user data
			out.Write(Float3(0, 0, 0));									// Sub shape position
			out.Write(Float3(0, 0, 0));									// Sub shape rotation
			out.Write(uint32(2));										// Incorrect number of children

			istringstream in_stream(stream.str());
			StreamInWrapper in(in_stream);
			Shape::IDToShapeMap shape_map;
			Shape::IDToMaterialMap material_map;
			Shape::ShapeResult result = Shape::sRestoreWithChildren(in, shape_map, material_map);
			CHECK(result.HasError());
		}
	}

	TEST_CASE("TestPhysicsCreationRejectsNaN")
	{
		PhysicsTestContext c;

		BodyCreationSettings settings(new BoxShapeSettings(Vec3(numeric_limits<float>::quiet_NaN(), 1.0f, 1.0f)), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, Layers::NON_MOVING);
		Body *body = c.GetSystem()->GetBodyInterface().CreateBody(settings);
		CHECK(body == nullptr);
	}

	TEST_CASE("TestConcurrentCreate")
	{
		Ref<BoxShapeSettings> settings = new BoxShapeSettings(Vec3(1.0f, 2.0f, 3.0f));

		constexpr int cNumThreads = 8;
		constexpr int cNumIterations = 200;
		std::atomic<bool> start { false };
		std::atomic<int> errors { 0 };
		std::atomic<uintptr_t> first_shape { 0 };
		Array<std::thread> threads;
		threads.reserve(cNumThreads);
		for (int t = 0; t < cNumThreads; ++t)
			threads.emplace_back([&settings, &start, &errors, &first_shape]
			{
				while (!start.load(memory_order_acquire))
					std::this_thread::yield();

				for (int i = 0; i < cNumIterations; ++i)
				{
					Shape::ShapeResult result = settings->Create();
					if (!result.IsValid())
					{
						errors.fetch_add(1, memory_order_relaxed);
						continue;
					}

					uintptr_t expected = 0;
					uintptr_t actual = uintptr_t(result.Get().GetPtr());
					if (first_shape.compare_exchange_strong(expected, actual, memory_order_acq_rel))
					{
						// The first thread installed the expected pointer
					}
					else if (expected != actual)
						errors.fetch_add(1, memory_order_relaxed);
				}
			});

		start.store(true, memory_order_release);
		for (std::thread &thread : threads)
			thread.join();

		CHECK(errors.load() == 0);
	}
}
