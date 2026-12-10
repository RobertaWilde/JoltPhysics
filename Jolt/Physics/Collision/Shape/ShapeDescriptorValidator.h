// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Collision/Shape/Shape.h>

JPH_NAMESPACE_BEGIN

/// Validates serializable shape descriptors and runtime shapes before they are handed to the physics system.
///
/// Validation uses a fixed-size recursive walk with a hard depth and node budget. It does not allocate temporary
/// containers and therefore has a bounded temporary memory footprint regardless of the shape hierarchy size.
class JPH_EXPORT ShapeDescriptorValidator
{
public:
	/// Validation result codes. The first four size related results intentionally distinguish the common authoring
	/// errors (zero, negative and extreme aspect ratio) from general malformed data.
	enum class EResult : uint8
	{
		Valid,
		InvalidNullShape,
		InvalidShapeType,
		InvalidSizeZero,
		InvalidSizeNegative,
		InvalidSizeNonFinite,
		InvalidAspectRatio,
		InvalidRotation,
		InvalidCompound,
		InvalidDepth,
		InvalidComplexity,
		InvalidSerializedState,
	};

	/// In strict mode zero sized dimensions and extreme aspect ratios are rejected. In physics mode the existing
	/// Jolt behavior for intentionally zero sized boxes / cylinders is preserved, while all crash prone inputs
	/// (non-finite values, negative dimensions, invalid types, excessive nesting and malformed data) are rejected.
	enum class EMode : uint8
	{
		Strict,
		Physics,
	};

	/// Result of a validation operation. Errors are represented by static strings, so obtaining a result never allocates.
	struct [[nodiscard]] ValidationResult
	{
		constexpr			ValidationResult(EResult inResult = EResult::InvalidNullShape) : mResult(inResult) { }

		constexpr bool		IsValid() const											{ return mResult == EResult::Valid; }
		constexpr bool		HasError() const										{ return mResult != EResult::Valid; }
		constexpr EResult	GetResult() const										{ return mResult; }
		const char *		GetError() const										{ return sGetError(mResult); }
		explicit constexpr	operator bool() const									{ return IsValid(); }

		EResult				mResult;
	};

	/// Maximum shape hierarchy depth accepted by the validator.
	static constexpr uint		cMaxDepth = 64;

	/// Maximum number of shape nodes visited in one validation pass.
	static constexpr uint		cMaxNodes = 1 << 20;

	/// Maximum ratio between the largest and smallest extent of a volumetric primitive in strict mode.
	static constexpr float		cMaxAspectRatio = 1.0e4f;

	/// Validate a serializable shape descriptor. Strict mode is the default.
	static ValidationResult	Validate(const ShapeSettings &inSettings, EMode inMode = EMode::Strict);
	static ValidationResult	sValidate(const ShapeSettings &inSettings, EMode inMode = EMode::Strict)	{ return Validate(inSettings, inMode); }

	/// Validate an already constructed runtime shape.
	static ValidationResult	Validate(const Shape &inShape, EMode inMode = EMode::Strict);
	static ValidationResult	sValidate(const Shape &inShape, EMode inMode = EMode::Strict)		{ return Validate(inShape, inMode); }

	/// Get a static, human readable error string for a result code.
	static const char *		sGetError(EResult inResult);
};

using ShapeValidationResult = ShapeDescriptorValidator::ValidationResult;
using ShapeValidationCode = ShapeDescriptorValidator::EResult;
using ShapeValidationMode = ShapeDescriptorValidator::EMode;

/// Convenience aliases for code that prefers a shorter component name.
using ShapeValidator = ShapeDescriptorValidator;

JPH_NAMESPACE_END
