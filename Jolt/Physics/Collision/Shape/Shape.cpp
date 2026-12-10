// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/ShapeDescriptorValidator.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/Collision/PhysicsMaterial.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Core/StreamUtils.h>
#include <Jolt/Core/UnorderedSet.h>
#include <Jolt/ObjectStream/TypeDeclarations.h>

JPH_NAMESPACE_BEGIN

JPH_IMPLEMENT_SERIALIZABLE_ABSTRACT_BASE(ShapeSettings)
{
	JPH_ADD_BASE_CLASS(ShapeSettings, SerializableObject)

	JPH_ADD_ATTRIBUTE(ShapeSettings, mUserData)
}

#ifdef JPH_DEBUG_RENDERER
bool Shape::sDrawSubmergedVolumes = false;
#endif // JPH_DEBUG_RENDERER

ShapeFunctions ShapeFunctions::sRegistry[NumSubShapeTypes];

const Shape *Shape::GetLeafShape([[maybe_unused]] const SubShapeID &inSubShapeID, SubShapeID &outRemainder) const
{
	outRemainder = inSubShapeID;
	return this;
}

TransformedShape Shape::GetSubShapeTransformedShape(const SubShapeID &inSubShapeID, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, SubShapeID &outRemainder) const
{
	// We have reached the leaf shape so there is no remainder
	outRemainder = SubShapeID();

	// Just return the transformed shape for this shape
	TransformedShape ts(RVec3(inPositionCOM), inRotation, this, BodyID());
	ts.SetShapeScale(inScale);
	return ts;
}

void Shape::CollectTransformedShapes(const AABox &inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, const SubShapeIDCreator &inSubShapeIDCreator, TransformedShapeCollector &ioCollector, const ShapeFilter &inShapeFilter) const
{
	// Test shape filter
	if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
		return;

	TransformedShape ts(RVec3(inPositionCOM), inRotation, this, TransformedShape::sGetBodyID(ioCollector.GetContext()), inSubShapeIDCreator);
	ts.SetShapeScale(inScale);
	ioCollector.AddHit(ts);
}

void Shape::TransformShape(Mat44Arg inCenterOfMassTransform, TransformedShapeCollector &ioCollector) const
{
	Vec3 scale;
	Mat44 transform = inCenterOfMassTransform.Decompose(scale);
	TransformedShape ts(RVec3(transform.GetTranslation()), transform.GetQuaternion(), this, BodyID(), SubShapeIDCreator());
	ts.SetShapeScale(MakeScaleValid(scale));
	ioCollector.AddHit(ts);
}

void Shape::SaveBinaryState(StreamOut &inStream) const
{
	inStream.Write(mShapeSubType);
	inStream.Write(mUserData);
}

void Shape::RestoreBinaryState(StreamIn &inStream)
{
	// Type hash read by sRestoreFromBinaryState
	inStream.Read(mUserData);
}

Shape::ShapeResult Shape::sRestoreFromBinaryState(StreamIn &inStream)
{
	ShapeResult result;

	// Read the type of the shape
	uint8 shape_sub_type_value;
	inStream.Read(shape_sub_type_value);
	if (inStream.IsEOF() || inStream.IsFailed())
	{
		result.SetError("Failed to read type id");
		return result;
	}

	// Never index the shape registry with data that came from the stream
	if (shape_sub_type_value >= NumSubShapeTypes)
	{
		result.SetError("Invalid shape type id");
		return result;
	}
	EShapeSubType shape_sub_type = static_cast<EShapeSubType>(shape_sub_type_value);

	// Construct and read the data of the shape
	ShapeFunctions &functions = ShapeFunctions::sGet(shape_sub_type);
	if (functions.mConstruct == nullptr)
	{
		result.SetError("Shape type is not registered");
		return result;
	}
	Ref<Shape> shape = functions.mConstruct();
	shape->RestoreBinaryState(inStream);
	if (inStream.IsEOF() || inStream.IsFailed())
	{
		result.SetError("Failed to restore shape");
		return result;
	}

	result.Set(shape);
	return result;
}

namespace {

static constexpr uint cMaxRestoreNodes = ShapeDescriptorValidator::cMaxNodes;
static constexpr uint cMaxRestoreChildren = ShapeDescriptorValidator::cMaxNodes;

static uint sGetExpectedSubShapeCount(const Shape &inShape)
{
	switch (inShape.GetType())
	{
	case EShapeType::Compound:
		return static_cast<const CompoundShape &>(inShape).GetNumSubShapes();

	case EShapeType::Decorated:
		return 1;

	case EShapeType::User1:
	case EShapeType::User2:
	case EShapeType::User3:
	case EShapeType::User4:
		return ~uint(0);

	default:
		return 0;
	}
}

static bool sIsMaterialCountValid(EShapeSubType inSubType, uint inNumMaterials)
{
	switch (inSubType)
	{
	case EShapeSubType::Sphere:
	case EShapeSubType::Box:
	case EShapeSubType::Triangle:
	case EShapeSubType::Capsule:
	case EShapeSubType::TaperedCapsule:
	case EShapeSubType::Cylinder:
	case EShapeSubType::ConvexHull:
	case EShapeSubType::TaperedCylinder:
	case EShapeSubType::Plane:
		return inNumMaterials == 1;

	case EShapeSubType::Mesh:
	case EShapeSubType::HeightField:
		return true;

	case EShapeSubType::User1:
	case EShapeSubType::User2:
	case EShapeSubType::User3:
	case EShapeSubType::User4:
	case EShapeSubType::User5:
	case EShapeSubType::User6:
	case EShapeSubType::User7:
	case EShapeSubType::User8:
	case EShapeSubType::UserConvex1:
	case EShapeSubType::UserConvex2:
	case EShapeSubType::UserConvex3:
	case EShapeSubType::UserConvex4:
	case EShapeSubType::UserConvex5:
	case EShapeSubType::UserConvex6:
	case EShapeSubType::UserConvex7:
	case EShapeSubType::UserConvex8:
		return true;

	default:
		return inNumMaterials == 0;
	}
}

static Shape::ShapeResult sRestoreWithChildrenInternal(StreamIn &inStream, Shape::IDToShapeMap &ioShapeMap, Shape::IDToMaterialMap &ioMaterialMap, uint inDepth, uint &ioNodes, uint32 *ioShapeStack)
{
	Shape::ShapeResult result;

	if (inDepth > ShapeDescriptorValidator::cMaxDepth)
	{
		result.SetError("Shape hierarchy is too deep");
		return result;
	}

	// Read ID of this shape
	uint32 shape_id;
	inStream.Read(shape_id);
	if (inStream.IsEOF() || inStream.IsFailed())
	{
		result.SetError("Failed to read shape id");
		return result;
	}

	// Check nullptr shape
	if (shape_id == ~uint32(0))
	{
		result.Set(nullptr);
		return result;
	}

	// A reference to one of our parents would create a cycle and can make later recursive walks overflow
	for (uint i = 0; i < inDepth; ++i)
		if (ioShapeStack[i] == shape_id)
		{
			result.SetError("Cyclic shape hierarchy");
			return result;
		}

	// Check if we already read this shape
	if (shape_id < ioShapeMap.size())
	{
		result.Set(ioShapeMap[shape_id]);
		return result;
	}

	// The serialized ID must be the next ID, otherwise the child arrays cannot be mapped deterministically
	if (shape_id != ioShapeMap.size())
	{
		result.SetError("Invalid shape id");
		return result;
	}

	if (ioNodes >= cMaxRestoreNodes)
	{
		result.SetError("Shape hierarchy exceeds the restore budget");
		return result;
	}
	++ioNodes;

	// Read the shape
	result = Shape::sRestoreFromBinaryState(inStream);
	if (result.HasError())
		return result;
	if (result.Get() == nullptr)
	{
		result.SetError("Failed to restore shape");
		return result;
	}
	ioShapeMap.push_back(result.Get());
	ioShapeStack[inDepth] = shape_id;

	// Read the sub shapes
	uint32 len;
	inStream.Read(len);
	if (inStream.IsEOF() || inStream.IsFailed())
	{
		result.SetError("Failed to read stream");
		return result;
	}
	if (len > cMaxRestoreChildren)
	{
		result.SetError("Too many sub shapes");
		return result;
	}

	uint expected_len = sGetExpectedSubShapeCount(*result.Get());
	if (expected_len != ~uint(0) && len != expected_len)
	{
		result.SetError("Sub shape count does not match shape type");
		return result;
	}

	ShapeList sub_shapes;
	sub_shapes.reserve(len);
	for (uint32 i = 0; i < len; ++i)
	{
		Shape::ShapeResult sub_shape_result = sRestoreWithChildrenInternal(inStream, ioShapeMap, ioMaterialMap, inDepth + 1, ioNodes, ioShapeStack);
		if (sub_shape_result.HasError())
			return sub_shape_result;
		if (sub_shape_result.Get() == nullptr)
		{
			result.SetError("Null sub shape");
			return result;
		}
		sub_shapes.push_back(sub_shape_result.Get());
	}
	result.Get()->RestoreSubShapeState(sub_shapes.data(), (uint)sub_shapes.size());

	// Read the materials
	Result mlresult = StreamUtils::RestoreObjectArray<PhysicsMaterialList>(inStream, ioMaterialMap);
	if (mlresult.HasError())
	{
		result.SetError(mlresult.GetError());
		return result;
	}
	const PhysicsMaterialList &materials = mlresult.Get();
	if (!sIsMaterialCountValid(result.Get()->GetSubType(), (uint)materials.size()))
	{
		result.SetError("Material count does not match shape type");
		return result;
	}
	result.Get()->RestoreMaterialState(materials.data(), (uint)materials.size());

	// Catch malformed cached values before the shape is returned to the physics system
	ShapeValidationResult validation = ShapeDescriptorValidator::Validate(*result.Get(), ShapeValidationMode::Physics);
	if (validation.HasError())
	{
		result.SetError(validation.GetError());
		return result;
	}

	return result;
}

} // namespace

void Shape::SaveWithChildren(StreamOut &inStream, ShapeToIDMap &ioShapeMap, MaterialToIDMap &ioMaterialMap) const
{
	ShapeToIDMap::const_iterator shape_id_iter = ioShapeMap.find(this);
	if (shape_id_iter == ioShapeMap.end())
	{
		// Write shape ID of this shape
		uint32 shape_id = ioShapeMap.size();
		ioShapeMap[this] = shape_id;
		inStream.Write(shape_id);

		// Write the shape itself
		SaveBinaryState(inStream);

		// Write the ID's of all sub shapes
		ShapeList sub_shapes;
		SaveSubShapeState(sub_shapes);
		inStream.Write(uint32(sub_shapes.size()));
		for (const Shape *shape : sub_shapes)
		{
			if (shape == nullptr)
				inStream.Write(~uint32(0));
			else
				shape->SaveWithChildren(inStream, ioShapeMap, ioMaterialMap);
		}

		// Write the materials
		PhysicsMaterialList materials;
		SaveMaterialState(materials);
		StreamUtils::SaveObjectArray(inStream, materials, &ioMaterialMap);
	}
	else
	{
		// Known shape, just write the ID
		inStream.Write(shape_id_iter->second);
	}
}

Shape::ShapeResult Shape::sRestoreWithChildren(StreamIn &inStream, IDToShapeMap &ioShapeMap, IDToMaterialMap &ioMaterialMap)
{
	uint32 shape_stack[ShapeDescriptorValidator::cMaxDepth + 1];
	uint nodes = 0;
	return sRestoreWithChildrenInternal(inStream, ioShapeMap, ioMaterialMap, 0, nodes, shape_stack);
}

Shape::Stats Shape::GetStatsRecursive(VisitedShapes &ioVisitedShapes) const
{
	Stats stats = GetStats();

	// If shape is already visited, don't count its size again
	if (!ioVisitedShapes.insert(this).second)
		stats.mSizeBytes = 0;

	return stats;
}

bool Shape::IsValidScale(Vec3Arg inScale) const
{
	return !ScaleHelpers::IsZeroScale(inScale);
}

Vec3 Shape::MakeScaleValid(Vec3Arg inScale) const
{
	return ScaleHelpers::MakeNonZeroScale(inScale);
}

Shape::ShapeResult Shape::ScaleShape(Vec3Arg inScale) const
{
	const Vec3 unit_scale = Vec3::sOne();

	if (inScale.IsNearZero())
	{
		ShapeResult result;
		result.SetError("Can't use zero scale!");
		return result;
	}

	// First test if we can just wrap this shape in a scaled shape
	if (IsValidScale(inScale))
	{
		// Test if the scale is near unit
		ShapeResult result;
		if (inScale.IsClose(unit_scale))
			result.Set(const_cast<Shape *>(this));
		else
			result.Set(new ScaledShape(this, inScale));
		return result;
	}

	// Collect the leaf shapes and their transforms
	struct Collector : TransformedShapeCollector
	{
		virtual void				AddHit(const ResultType &inResult) override
		{
			mShapes.push_back(inResult);
		}

		Array<TransformedShape>		mShapes;
	};
	Collector collector;
	TransformShape(Mat44::sScale(inScale) * Mat44::sTranslation(GetCenterOfMass()), collector);

	// Construct a compound shape
	StaticCompoundShapeSettings compound;
	compound.mSubShapes.reserve(collector.mShapes.size());
	for (const TransformedShape &ts : collector.mShapes)
	{
		const Shape *shape = ts.mShape;

		// Construct a scaled shape if scale is not unit
		Vec3 scale = ts.GetShapeScale();
		if (!scale.IsClose(unit_scale))
			shape = new ScaledShape(shape, scale);

		// Add the shape
		compound.AddShape(Vec3(ts.mShapePositionCOM) - ts.mShapeRotation * shape->GetCenterOfMass(), ts.mShapeRotation, shape);
	}

	return compound.Create();
}

void Shape::sCollidePointUsingRayCast(const Shape &inShape, Vec3Arg inPoint, const SubShapeIDCreator &inSubShapeIDCreator, CollidePointCollector &ioCollector, const ShapeFilter &inShapeFilter)
{
	// First test if we're inside our bounding box
	AABox bounds = inShape.GetLocalBounds();
	if (bounds.Contains(inPoint))
	{
		// A collector that just counts the number of hits
		class HitCountCollector : public CastRayCollector
		{
		public:
			virtual void	AddHit(const RayCastResult &inResult) override
			{
				// Store the last sub shape ID so that we can provide something to our outer hit collector
				mSubShapeID = inResult.mSubShapeID2;

				++mHitCount;
			}

			int				mHitCount = 0;
			SubShapeID		mSubShapeID;
		};
		HitCountCollector collector;

		// Configure the raycast
		RayCastSettings settings;
		settings.SetBackFaceMode(EBackFaceMode::CollideWithBackFaces);

		// Cast a ray that's 10% longer than the height of our bounding box
		inShape.CastRay(RayCast { inPoint, 1.1f * bounds.GetSize().GetY() * Vec3::sAxisY() }, settings, inSubShapeIDCreator, collector, inShapeFilter);

		// Odd amount of hits means inside
		if ((collector.mHitCount & 1) == 1)
			ioCollector.AddHit({ TransformedShape::sGetBodyID(ioCollector.GetContext()), collector.mSubShapeID });
	}
}

JPH_NAMESPACE_END
