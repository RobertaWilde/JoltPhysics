// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/Shape/ShapeDescriptorValidator.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/Shape/ScaleHelpers.h>

JPH_NAMESPACE_BEGIN

using EResult = ShapeDescriptorValidator::EResult;
using EMode = ShapeDescriptorValidator::EMode;

static bool sIsFinite(float inValue)
{
	return isfinite(inValue);
}

static bool sIsFinite(Vec3Arg inValue)
{
	return sIsFinite(inValue.GetX()) && sIsFinite(inValue.GetY()) && sIsFinite(inValue.GetZ());
}

static bool sIsFinite(QuatArg inValue)
{
	return sIsFinite(inValue.GetX()) && sIsFinite(inValue.GetY()) && sIsFinite(inValue.GetZ()) && sIsFinite(inValue.GetW());
}

static EResult sCheckPositive(float inValue, EMode inMode, bool inAllowZeroInPhysics)
{
	if (!sIsFinite(inValue))
		return EResult::InvalidSizeNonFinite;
	if (inValue < 0.0f)
		return EResult::InvalidSizeNegative;
	if (inValue == 0.0f && !(inMode == EMode::Physics && inAllowZeroInPhysics))
		return EResult::InvalidSizeZero;
	return EResult::Valid;
}

static EResult sCheckNonNegative(float inValue)
{
	if (!sIsFinite(inValue))
		return EResult::InvalidSizeNonFinite;
	if (inValue < 0.0f)
		return EResult::InvalidSizeNegative;
	return EResult::Valid;
}

static EResult sCheckExtents(Vec3Arg inExtents, EMode inMode)
{
	if (!sIsFinite(inExtents))
		return EResult::InvalidSizeNonFinite;

	if (inExtents.GetX() < 0.0f || inExtents.GetY() < 0.0f || inExtents.GetZ() < 0.0f)
		return EResult::InvalidSizeNegative;

	if (inExtents.GetX() == 0.0f || inExtents.GetY() == 0.0f || inExtents.GetZ() == 0.0f)
		return inMode == EMode::Physics? EResult::Valid : EResult::InvalidSizeZero;

	if (inMode == EMode::Strict)
	{
		float smallest = inExtents.ReduceMin();
		float largest = inExtents.ReduceMax();
		if (largest / smallest > ShapeDescriptorValidator::cMaxAspectRatio)
			return EResult::InvalidAspectRatio;
	}

	return EResult::Valid;
}

static EResult sCheckRotation(QuatArg inRotation)
{
	if (!sIsFinite(inRotation))
		return EResult::InvalidSizeNonFinite;
	if (!inRotation.IsNormalized(1.0e-3f))
		return EResult::InvalidRotation;
	return EResult::Valid;
}

static EResult sCheckNonFinite(Vec3Arg inValue)
{
	return sIsFinite(inValue)? EResult::Valid : EResult::InvalidSizeNonFinite;
}

static EResult sConsumeNode(uint &ioNodes)
{
	if (ioNodes >= ShapeDescriptorValidator::cMaxNodes)
		return EResult::InvalidComplexity;
	++ioNodes;
	return EResult::Valid;
}

static EResult sVisitSettings(const ShapeSettings &inSettings, EMode inMode, uint inDepth, uint &ioNodes);
static EResult sVisitShape(const Shape &inShape, EMode inMode, uint inDepth, uint &ioNodes);

static EResult sVisitChildSettings(const ShapeSettings *inSettings, EMode inMode, uint inDepth, uint &ioNodes)
{
	if (inSettings == nullptr)
		return EResult::InvalidCompound;
	return sVisitSettings(*inSettings, inMode, inDepth, ioNodes);
}

static EResult sVisitChildShape(const Shape *inShape, EMode inMode, uint inDepth, uint &ioNodes)
{
	if (inShape == nullptr)
		return EResult::InvalidCompound;
	return sVisitShape(*inShape, inMode, inDepth, ioNodes);
}

static EResult sValidateTriangle(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, float inConvexRadius, EMode inMode)
{
	if (!sIsFinite(inV1) || !sIsFinite(inV2) || !sIsFinite(inV3))
		return EResult::InvalidSizeNonFinite;

	EResult radius_result = sCheckNonNegative(inConvexRadius);
	if (radius_result != EResult::Valid)
		return radius_result;

	Vec3 edge1 = inV2 - inV1;
	Vec3 edge2 = inV3 - inV1;
	Vec3 normal = edge1.Cross(edge2);
	if (!sIsFinite(normal))
		return EResult::InvalidSizeNonFinite;
	if (normal.LengthSq() <= 0.0f)
		return EResult::InvalidSizeZero;

	if (inMode == EMode::Strict)
	{
		float min_edge = min(edge1.Length(), min(edge2.Length(), (inV3 - inV2).Length()));
		float max_edge = max(edge1.Length(), max(edge2.Length(), (inV3 - inV2).Length()));
		if (min_edge <= 0.0f)
			return EResult::InvalidSizeZero;
		if (!sIsFinite(min_edge) || !sIsFinite(max_edge))
			return EResult::InvalidSizeNonFinite;
		if (max_edge / min_edge > ShapeDescriptorValidator::cMaxAspectRatio)
			return EResult::InvalidAspectRatio;
	}

	return EResult::Valid;
}

static EResult sValidateCompound(const CompoundShapeSettings &inSettings, EMode inMode, uint inDepth, uint &ioNodes, bool inRequireSubShapes)
{
	if (inRequireSubShapes && inSettings.mSubShapes.empty())
		return EResult::InvalidCompound;
	if (inSettings.mSubShapes.size() > ShapeDescriptorValidator::cMaxNodes)
		return EResult::InvalidComplexity;

	for (const CompoundShapeSettings::SubShapeSettings &sub_shape : inSettings.mSubShapes)
	{
		if (sub_shape.mShape == nullptr && sub_shape.mShapePtr == nullptr)
			return EResult::InvalidCompound;

		EResult result = sCheckNonFinite(sub_shape.mPosition);
		if (result != EResult::Valid)
			return result;

		result = sCheckRotation(sub_shape.mRotation);
		if (result != EResult::Valid)
			return result;

		if (sub_shape.mShapePtr != nullptr)
			result = sVisitChildShape(sub_shape.mShapePtr, inMode, inDepth + 1, ioNodes);
		else
			result = sVisitChildSettings(sub_shape.mShape, inMode, inDepth + 1, ioNodes);
		if (result != EResult::Valid)
			return result;
	}

	return EResult::Valid;
}

static EResult sVisitSettings(const ShapeSettings &inSettings, EMode inMode, uint inDepth, uint &ioNodes)
{
	if (inDepth > ShapeDescriptorValidator::cMaxDepth)
		return EResult::InvalidDepth;

	EResult node_result = sConsumeNode(ioNodes);
	if (node_result != EResult::Valid)
		return node_result;

	switch (inSettings.GetSubType())
	{
	case EShapeSubType::Sphere:
		{
			const SphereShapeSettings &settings = static_cast<const SphereShapeSettings &>(inSettings);
			return sCheckPositive(settings.mRadius, inMode, false);
		}

	case EShapeSubType::Box:
		{
			const BoxShapeSettings &settings = static_cast<const BoxShapeSettings &>(inSettings);
			EResult result = sCheckExtents(settings.mHalfExtent, inMode);
			return result != EResult::Valid? result : sCheckNonNegative(settings.mConvexRadius);
		}

	case EShapeSubType::Triangle:
		{
			const TriangleShapeSettings &settings = static_cast<const TriangleShapeSettings &>(inSettings);
			return sValidateTriangle(settings.mV1, settings.mV2, settings.mV3, settings.mConvexRadius, inMode);
		}

	case EShapeSubType::Capsule:
		{
			const CapsuleShapeSettings &settings = static_cast<const CapsuleShapeSettings &>(inSettings);
			EResult result = sCheckPositive(settings.mRadius, inMode, false);
			if (result != EResult::Valid)
				return result;
			result = sCheckNonNegative(settings.mHalfHeightOfCylinder);
			if (result != EResult::Valid)
				return result;
			Vec3 extents(settings.mRadius, settings.mHalfHeightOfCylinder + settings.mRadius, settings.mRadius);
			return sCheckExtents(extents, inMode);
		}

	case EShapeSubType::TaperedCapsule:
		{
			const TaperedCapsuleShapeSettings &settings = static_cast<const TaperedCapsuleShapeSettings &>(inSettings);
			EResult result = sCheckPositive(settings.mTopRadius, inMode, false);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(settings.mBottomRadius, inMode, false);
			if (result != EResult::Valid)
				return result;
			result = sCheckNonNegative(settings.mHalfHeightOfTaperedCylinder);
			if (result != EResult::Valid)
				return result;
			Vec3 extents(max(settings.mTopRadius, settings.mBottomRadius), settings.mHalfHeightOfTaperedCylinder + max(settings.mTopRadius, settings.mBottomRadius), max(settings.mTopRadius, settings.mBottomRadius));
			return sCheckExtents(extents, inMode);
		}

	case EShapeSubType::Cylinder:
		{
			const CylinderShapeSettings &settings = static_cast<const CylinderShapeSettings &>(inSettings);
			EResult result = sCheckPositive(settings.mHalfHeight, inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(settings.mRadius, inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckNonNegative(settings.mConvexRadius);
			if (result != EResult::Valid)
				return result;
			Vec3 extents(settings.mRadius, settings.mHalfHeight, settings.mRadius);
			return sCheckExtents(extents, inMode);
		}

	case EShapeSubType::TaperedCylinder:
		{
			const TaperedCylinderShapeSettings &settings = static_cast<const TaperedCylinderShapeSettings &>(inSettings);
			EResult result = sCheckPositive(settings.mHalfHeight, inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(settings.mTopRadius, inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(settings.mBottomRadius, inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckNonNegative(settings.mConvexRadius);
			if (result != EResult::Valid)
				return result;
			Vec3 extents(max(settings.mTopRadius, settings.mBottomRadius), settings.mHalfHeight, max(settings.mTopRadius, settings.mBottomRadius));
			return sCheckExtents(extents, inMode);
		}

	case EShapeSubType::ConvexHull:
		{
			const ConvexHullShapeSettings &settings = static_cast<const ConvexHullShapeSettings &>(inSettings);
			if (settings.mPoints.empty())
				return EResult::InvalidSizeZero;
			if (settings.mPoints.size() > ShapeDescriptorValidator::cMaxNodes)
				return EResult::InvalidComplexity;
			if (!sIsFinite(settings.mMaxConvexRadius) || !sIsFinite(settings.mMaxErrorConvexRadius) || !sIsFinite(settings.mHullTolerance))
				return EResult::InvalidSizeNonFinite;
			if (settings.mMaxConvexRadius < 0.0f || settings.mMaxErrorConvexRadius < 0.0f || settings.mHullTolerance <= 0.0f)
				return EResult::InvalidSizeNegative;

			Vec3 bound_min = Vec3::sReplicate(FLT_MAX);
			Vec3 bound_max = Vec3::sReplicate(-FLT_MAX);
			for (Vec3Arg point : settings.mPoints)
			{
				if (!sIsFinite(point))
					return EResult::InvalidSizeNonFinite;
				bound_min = Vec3::sMin(bound_min, point);
				bound_max = Vec3::sMax(bound_max, point);
			}
			return sCheckExtents(bound_max - bound_min, inMode);
		}

	case EShapeSubType::StaticCompound:
		{
			const StaticCompoundShapeSettings &settings = static_cast<const StaticCompoundShapeSettings &>(inSettings);
			return sValidateCompound(settings, inMode, inDepth, ioNodes, inMode == EMode::Strict || settings.mSubShapes.size() > 1);
		}

	case EShapeSubType::MutableCompound:
		{
			const MutableCompoundShapeSettings &settings = static_cast<const MutableCompoundShapeSettings &>(inSettings);
			return sValidateCompound(settings, inMode, inDepth, ioNodes, inMode == EMode::Strict);
		}

	case EShapeSubType::RotatedTranslated:
		{
			const RotatedTranslatedShapeSettings &settings = static_cast<const RotatedTranslatedShapeSettings &>(inSettings);
			EResult result = sCheckNonFinite(settings.mPosition);
			if (result != EResult::Valid)
				return result;
			result = sCheckRotation(settings.mRotation);
			if (result != EResult::Valid)
				return result;
			if (settings.mInnerShapePtr != nullptr)
				return sVisitChildShape(settings.mInnerShapePtr, inMode, inDepth + 1, ioNodes);
			return sVisitChildSettings(settings.mInnerShape, inMode, inDepth + 1, ioNodes);
		}

	case EShapeSubType::Scaled:
		{
			const ScaledShapeSettings &settings = static_cast<const ScaledShapeSettings &>(inSettings);
			if (!sIsFinite(settings.mScale))
				return EResult::InvalidSizeNonFinite;
			if (ScaleHelpers::IsZeroScale(settings.mScale))
				return EResult::InvalidSizeZero;
			if (inMode == EMode::Strict)
			{
				Vec3 abs_scale = settings.mScale.Abs();
				float smallest = abs_scale.ReduceMin();
				float largest = abs_scale.ReduceMax();
				if (largest / smallest > ShapeDescriptorValidator::cMaxAspectRatio)
					return EResult::InvalidAspectRatio;
			}
			if (settings.mInnerShapePtr != nullptr)
				return sVisitChildShape(settings.mInnerShapePtr, inMode, inDepth + 1, ioNodes);
			return sVisitChildSettings(settings.mInnerShape, inMode, inDepth + 1, ioNodes);
		}

	case EShapeSubType::OffsetCenterOfMass:
		{
			const OffsetCenterOfMassShapeSettings &settings = static_cast<const OffsetCenterOfMassShapeSettings &>(inSettings);
			EResult result = sCheckNonFinite(settings.mOffset);
			if (result != EResult::Valid)
				return result;
			if (settings.mInnerShapePtr != nullptr)
				return sVisitChildShape(settings.mInnerShapePtr, inMode, inDepth + 1, ioNodes);
			return sVisitChildSettings(settings.mInnerShape, inMode, inDepth + 1, ioNodes);
		}

	case EShapeSubType::Mesh:
		{
			const MeshShapeSettings &settings = static_cast<const MeshShapeSettings &>(inSettings);
			if (settings.mIndexedTriangles.empty())
				return EResult::InvalidSizeZero;
			if (settings.mIndexedTriangles.size() > ShapeDescriptorValidator::cMaxNodes || settings.mTriangleVertices.size() > ShapeDescriptorValidator::cMaxNodes)
				return EResult::InvalidComplexity;
			if (!sIsFinite(settings.mActiveEdgeCosThresholdAngle) || settings.mMaxTrianglesPerLeaf < 1 || settings.mMaxTrianglesPerLeaf > 8)
				return EResult::InvalidSerializedState;
			if (settings.mMaterials.size() > 256)
				return EResult::InvalidComplexity;

			for (const Float3 &vertex : settings.mTriangleVertices)
				if (!sIsFinite(Vec3(vertex)))
					return EResult::InvalidSizeNonFinite;

			for (const IndexedTriangle &triangle : settings.mIndexedTriangles)
			{
				for (uint32 index : triangle.mIdx)
					if (index >= settings.mTriangleVertices.size())
						return EResult::InvalidSerializedState;
				if (triangle.IsDegenerate(settings.mTriangleVertices))
					return EResult::InvalidSizeZero;
				if (triangle.mMaterialIndex >= settings.mMaterials.size() && triangle.mMaterialIndex != 0)
					return EResult::InvalidSerializedState;
			}
			return EResult::Valid;
		}

	case EShapeSubType::HeightField:
		{
			const HeightFieldShapeSettings &settings = static_cast<const HeightFieldShapeSettings &>(inSettings);
			if (!sIsFinite(settings.mOffset) || !sIsFinite(settings.mScale) || !sIsFinite(settings.mMinHeightValue) || !sIsFinite(settings.mMaxHeightValue) || !sIsFinite(settings.mActiveEdgeCosThresholdAngle))
				return EResult::InvalidSizeNonFinite;
			if (settings.mSampleCount == 0 || settings.mScale.GetX() <= 0.0f || settings.mScale.GetZ() <= 0.0f)
				return EResult::InvalidSizeZero;
			if (settings.mBlockSize < 2 || settings.mBlockSize > 8 || settings.mBitsPerSample < 1 || settings.mBitsPerSample > HeightFieldShapeConstants::cMaxBitsPerSample)
				return EResult::InvalidSerializedState;
			if (settings.mSampleCount > 8u * (1u << HeightFieldShapeConstants::cNumBitsXY))
				return EResult::InvalidComplexity;

			uint64 sample_count = uint64(settings.mSampleCount);
			uint64 required_samples = sample_count * sample_count;
			if (settings.mHeightSamples.size() < required_samples)
				return EResult::InvalidSerializedState;
			for (float height : settings.mHeightSamples)
				if (!sIsFinite(height) && height != HeightFieldShapeConstants::cNoCollisionValue)
					return EResult::InvalidSizeNonFinite;

			if (settings.mMaterials.size() > 256)
				return EResult::InvalidComplexity;
			if (!settings.mMaterials.empty() && settings.mMaterialIndices.size() < (sample_count - 1) * (sample_count - 1))
				return EResult::InvalidSerializedState;
			for (uint8 material : settings.mMaterialIndices)
				if (material >= settings.mMaterials.size())
					return EResult::InvalidSerializedState;

			if (inMode == EMode::Strict)
			{
				float x_size = float(settings.mSampleCount - 1) * settings.mScale.GetX();
				float z_size = float(settings.mSampleCount - 1) * settings.mScale.GetZ();
				float smallest = min(x_size, z_size);
				float largest = max(x_size, z_size);
				if (largest / smallest > ShapeDescriptorValidator::cMaxAspectRatio)
					return EResult::InvalidAspectRatio;
			}
			return EResult::Valid;
		}

	case EShapeSubType::Plane:
		{
			const PlaneShapeSettings &settings = static_cast<const PlaneShapeSettings &>(inSettings);
			if (!sIsFinite(settings.mPlane.GetNormal()) || !sIsFinite(settings.mPlane.GetConstant()) || !sIsFinite(settings.mHalfExtent))
				return EResult::InvalidSizeNonFinite;
			if (!settings.mPlane.GetNormal().IsNormalized())
				return EResult::InvalidRotation;
			return sCheckPositive(settings.mHalfExtent, inMode, false);
		}

	case EShapeSubType::Empty:
		{
			const EmptyShapeSettings &settings = static_cast<const EmptyShapeSettings &>(inSettings);
			return sCheckNonFinite(settings.mCenterOfMass);
		}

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
		// User shapes own their descriptor validation.
		return EResult::Valid;

	default:
		return EResult::InvalidShapeType;
	}
}

static EResult sVisitShape(const Shape &inShape, EMode inMode, uint inDepth, uint &ioNodes)
{
	if (inDepth > ShapeDescriptorValidator::cMaxDepth)
		return EResult::InvalidDepth;

	EResult node_result = sConsumeNode(ioNodes);
	if (node_result != EResult::Valid)
		return node_result;

	const char *internal_error = nullptr;
	if (!inShape.IsValid(internal_error))
		return EResult::InvalidSerializedState;

	switch (inShape.GetSubType())
	{
	case EShapeSubType::Sphere:
		return sCheckPositive(static_cast<const SphereShape &>(inShape).GetRadius(), inMode, false);

	case EShapeSubType::Box:
		{
			const BoxShape &shape = static_cast<const BoxShape &>(inShape);
			EResult result = sCheckExtents(shape.GetHalfExtent(), inMode);
			return result != EResult::Valid? result : sCheckNonNegative(shape.GetConvexRadius());
		}

	case EShapeSubType::Triangle:
		{
			const TriangleShape &shape = static_cast<const TriangleShape &>(inShape);
			return sValidateTriangle(shape.GetVertex1(), shape.GetVertex2(), shape.GetVertex3(), shape.GetConvexRadius(), inMode);
		}

	case EShapeSubType::Capsule:
		{
			const CapsuleShape &shape = static_cast<const CapsuleShape &>(inShape);
			EResult result = sCheckPositive(shape.GetRadius(), inMode, false);
			if (result != EResult::Valid)
				return result;
			result = sCheckNonNegative(shape.GetHalfHeightOfCylinder());
			if (result != EResult::Valid)
				return result;
			Vec3 extents(shape.GetRadius(), shape.GetHalfHeightOfCylinder() + shape.GetRadius(), shape.GetRadius());
			return sCheckExtents(extents, inMode);
		}

	case EShapeSubType::TaperedCapsule:
		{
			const TaperedCapsuleShape &shape = static_cast<const TaperedCapsuleShape &>(inShape);
			EResult result = sCheckPositive(shape.GetTopRadius(), inMode, false);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(shape.GetBottomRadius(), inMode, false);
			if (result != EResult::Valid)
				return result;
			return sCheckNonNegative(shape.GetHalfHeight());
		}

	case EShapeSubType::Cylinder:
		{
			const CylinderShape &shape = static_cast<const CylinderShape &>(inShape);
			EResult result = sCheckPositive(shape.GetHalfHeight(), inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(shape.GetRadius(), inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckNonNegative(shape.GetConvexRadius());
			if (result != EResult::Valid)
				return result;
			Vec3 extents(shape.GetRadius(), shape.GetHalfHeight(), shape.GetRadius());
			return sCheckExtents(extents, inMode);
		}

	case EShapeSubType::TaperedCylinder:
		{
			const TaperedCylinderShape &shape = static_cast<const TaperedCylinderShape &>(inShape);
			EResult result = sCheckPositive(shape.GetHalfHeight(), inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(shape.GetTopRadius(), inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckPositive(shape.GetBottomRadius(), inMode, true);
			if (result != EResult::Valid)
				return result;
			result = sCheckNonNegative(shape.GetConvexRadius());
			if (result != EResult::Valid)
				return result;
			Vec3 extents(max(shape.GetTopRadius(), shape.GetBottomRadius()), shape.GetHalfHeight(), max(shape.GetTopRadius(), shape.GetBottomRadius()));
			return sCheckExtents(extents, inMode);
		}

	case EShapeSubType::ConvexHull:
		{
			const ConvexHullShape &shape = static_cast<const ConvexHullShape &>(inShape);
			EResult result = sCheckNonNegative(shape.GetConvexRadius());
			if (result != EResult::Valid)
				return result;
			if (shape.GetNumPoints() == 0)
				return EResult::InvalidSizeZero;
			Vec3 bound_min = Vec3::sReplicate(FLT_MAX);
			Vec3 bound_max = Vec3::sReplicate(-FLT_MAX);
			for (uint i = 0; i < shape.GetNumPoints(); ++i)
			{
				Vec3 point = shape.GetPoint(i);
				if (!sIsFinite(point))
					return EResult::InvalidSizeNonFinite;
				bound_min = Vec3::sMin(bound_min, point);
				bound_max = Vec3::sMax(bound_max, point);
			}
			return sCheckExtents(bound_max - bound_min, inMode);
		}

	case EShapeSubType::StaticCompound:
	case EShapeSubType::MutableCompound:
		{
			const CompoundShape &shape = static_cast<const CompoundShape &>(inShape);
			if (shape.GetNumSubShapes() == 0)
				return inMode == EMode::Physics && inShape.GetSubType() == EShapeSubType::MutableCompound? EResult::Valid : EResult::InvalidCompound;
			if (shape.GetNumSubShapes() > ShapeDescriptorValidator::cMaxNodes)
				return EResult::InvalidComplexity;

			for (uint i = 0; i < shape.GetNumSubShapes(); ++i)
			{
				const CompoundShape::SubShape &sub_shape = shape.GetSubShape(i);
				if (sub_shape.mShape == nullptr)
					return EResult::InvalidCompound;
				EResult result = sCheckNonFinite(sub_shape.GetPositionCOM());
				if (result != EResult::Valid)
					return result;
				result = sCheckRotation(sub_shape.GetRotation());
				if (result != EResult::Valid)
					return result;
				result = sVisitShape(*sub_shape.mShape, inMode, inDepth + 1, ioNodes);
				if (result != EResult::Valid)
					return result;
			}
			return EResult::Valid;
		}

	case EShapeSubType::RotatedTranslated:
		{
			const RotatedTranslatedShape &shape = static_cast<const RotatedTranslatedShape &>(inShape);
			EResult result = sCheckNonFinite(shape.GetPosition());
			if (result != EResult::Valid)
				return result;
			result = sCheckRotation(shape.GetRotation());
			if (result != EResult::Valid)
				return result;
			return sVisitShape(*shape.GetInnerShape(), inMode, inDepth + 1, ioNodes);
		}

	case EShapeSubType::Scaled:
		{
			const ScaledShape &shape = static_cast<const ScaledShape &>(inShape);
			if (!sIsFinite(shape.GetScale()))
				return EResult::InvalidSizeNonFinite;
			if (ScaleHelpers::IsZeroScale(shape.GetScale()))
				return EResult::InvalidSizeZero;
			return sVisitShape(*shape.GetInnerShape(), inMode, inDepth + 1, ioNodes);
		}

	case EShapeSubType::OffsetCenterOfMass:
		{
			const OffsetCenterOfMassShape &shape = static_cast<const OffsetCenterOfMassShape &>(inShape);
			EResult result = sCheckNonFinite(shape.GetOffset());
			if (result != EResult::Valid)
				return result;
			return sVisitShape(*shape.GetInnerShape(), inMode, inDepth + 1, ioNodes);
		}

	case EShapeSubType::Plane:
		{
			const PlaneShape &shape = static_cast<const PlaneShape &>(inShape);
			if (!sIsFinite(shape.GetPlane().GetNormal()) || !sIsFinite(shape.GetPlane().GetConstant()) || !sIsFinite(shape.GetHalfExtent()))
				return EResult::InvalidSizeNonFinite;
			if (!shape.GetPlane().GetNormal().IsNormalized())
				return EResult::InvalidRotation;
			return sCheckPositive(shape.GetHalfExtent(), inMode, false);
		}

	case EShapeSubType::Empty:
		{
			const EmptyShape &shape = static_cast<const EmptyShape &>(inShape);
			return sCheckNonFinite(shape.GetCenterOfMass());
		}

	case EShapeSubType::Mesh:
	case EShapeSubType::HeightField:
	case EShapeSubType::SoftBody:
		// Internal mesh / height field buffers cannot be inspected safely through the generic Shape interface.
		// Their restore routines are hardened separately and they are checked for finite bounds by the body creation path.
		return EResult::Valid;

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
		return EResult::Valid;

	default:
		return EResult::InvalidShapeType;
	}
}

ShapeDescriptorValidator::ValidationResult ShapeDescriptorValidator::Validate(const ShapeSettings &inSettings, EMode inMode)
{
	uint nodes = 0;
	return sVisitSettings(inSettings, inMode, 0, nodes);
}

ShapeDescriptorValidator::ValidationResult ShapeDescriptorValidator::Validate(const Shape &inShape, EMode inMode)
{
	uint nodes = 0;
	EResult result = sVisitShape(inShape, inMode, 0, nodes);

	// The generic validator calls GetLocalBounds for shapes that do not expose their dimensions directly. This
	// catches malformed cached bounds (for example NaN values injected into a serialized compound). Mesh, height
	// field and soft body shapes are excluded because their bounds are decoded from internal buffers.
	EShapeSubType sub_type = inShape.GetSubType();
	if (result == EResult::Valid
		&& (sub_type == EShapeSubType::StaticCompound || sub_type == EShapeSubType::MutableCompound || sub_type == EShapeSubType::RotatedTranslated || sub_type == EShapeSubType::Scaled || sub_type == EShapeSubType::OffsetCenterOfMass || sub_type == EShapeSubType::Plane || sub_type == EShapeSubType::Empty))
	{
		AABox bounds = inShape.GetLocalBounds();
		if (!sIsFinite(bounds.mMin) || !sIsFinite(bounds.mMax) || !bounds.IsValid())
			result = EResult::InvalidSerializedState;
	}

	return result;
}

const char *ShapeDescriptorValidator::sGetError(EResult inResult)
{
	switch (inResult)
	{
	case EResult::Valid:
		return "Shape descriptor is valid";
	case EResult::InvalidNullShape:
		return "Shape descriptor is null";
	case EResult::InvalidShapeType:
		return "Shape descriptor has an invalid sub type";
	case EResult::InvalidSizeZero:
		return "Shape descriptor contains a zero sized dimension";
	case EResult::InvalidSizeNegative:
		return "Shape descriptor contains a negative sized dimension";
	case EResult::InvalidSizeNonFinite:
		return "Shape descriptor contains a non-finite value";
	case EResult::InvalidAspectRatio:
		return "Shape descriptor aspect ratio exceeds the configured limit";
	case EResult::InvalidRotation:
		return "Shape descriptor contains an invalid rotation";
	case EResult::InvalidCompound:
		return "Shape descriptor contains an invalid compound child";
	case EResult::InvalidDepth:
		return "Shape descriptor hierarchy is too deep";
	case EResult::InvalidComplexity:
		return "Shape descriptor hierarchy exceeds the validation budget";
	case EResult::InvalidSerializedState:
		return "Shape descriptor contains malformed serialized data";
	}
	return "Unknown shape descriptor validation error";
}

JPH_NAMESPACE_END
