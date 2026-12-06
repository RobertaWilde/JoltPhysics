// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Jolt.h>

#include <Jolt/Physics/AdaptiveSubstep.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Core/Profiler.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <chrono>
#include <cmath>
JPH_SUPPRESS_WARNINGS_STD_END

JPH_NAMESPACE_BEGIN

int AdaptiveSubstepManager::ComputeBodySubsteps(float inVelocity, float inEstimatedPenetration, const AdaptiveSubstepSettings &inSettings, uint8 &outReasons, bool &outCapped)
{
	const float velocity_threshold = max(0.0f, inSettings.mVelocityThreshold);
	const float penetration_threshold = max(0.0f, inSettings.mPenetrationThreshold);
	const int max_substeps = max(1, inSettings.mMaxSubsteps);

	outReasons = EAdaptiveSubstepReason::cNone;
	outCapped = false;

	// Number of substeps needed so that the value per substep no longer exceeds the threshold.
	// Returns max_substeps + 1 when the demand is beyond the cap so the caller can detect capping
	// without converting an infinite/huge float to an int.
	auto severity_steps = [max_substeps](float inValue, float inThreshold) -> int
	{
		// Strict comparison: a value exactly on the threshold does not trigger. The ! comparison
		// also yields false for NaN samples.
		if (!(inValue > inThreshold))
			return 1;

		if (inThreshold <= 0.0f || !std::isfinite(inValue))
			return max_substeps + 1;

		const float ratio = inValue / inThreshold;
		if (!std::isfinite(ratio) || ratio > static_cast<float>(max_substeps))
			return max_substeps + 1;

		return max(1, static_cast<int>(std::ceil(ratio)));
	};

	int required = 1;

	if (inVelocity > velocity_threshold)
	{
		outReasons = static_cast<uint8>(outReasons | EAdaptiveSubstepReason::cVelocity);
		required = max(required, severity_steps(inVelocity, velocity_threshold));
	}

	if (inEstimatedPenetration > penetration_threshold)
	{
		outReasons = static_cast<uint8>(outReasons | EAdaptiveSubstepReason::cPenetration);
		required = max(required, severity_steps(inEstimatedPenetration, penetration_threshold));
	}

	if (required > max_substeps)
	{
		outCapped = true;
		return max_substeps;
	}

	return required;
}

void AdaptiveSubstepManager::ClearLastFrameRecords()
{
	mBodyRecords.clear();
	mLastReport = AdaptiveSubstepFrameReport();
}

void AdaptiveSubstepManager::ResetStatistics()
{
	mTotalFrames = 0;
	mTotalTriggeredFrames = 0;
	mTotalBodiesTriggered = 0;
}

int AdaptiveSubstepManager::Evaluate(const BodyManager &inBodyManager, float inDeltaTime, int inBaseCollisionSteps)
{
	JPH_PROFILE_FUNCTION();

	const std::chrono::steady_clock::time_point start_time = std::chrono::steady_clock::now();

	++mTotalFrames;

	AdaptiveSubstepFrameReport report;
	report.mFrameIndex = mTotalFrames;
	report.mDeltaTime = inDeltaTime;
	report.mBaseSubsteps = max(1, inBaseCollisionSteps);
	report.mMaxSubsteps = max(1, mSettings.mMaxSubsteps);

	// Disabled or zero time step: keep the caller's step count and do not scan bodies.
	if (!mEnabled || inDeltaTime <= 0.0f)
	{
		mBodyRecords.clear();
		report.mEffectiveSubsteps = report.mBaseSubsteps;
		mLastReport = report;
		return report.mEffectiveSubsteps;
	}

	const uint32 num_bodies = inBodyManager.GetNumActiveBodies(EBodyType::RigidBody);
	const BodyID *active_bodies = inBodyManager.GetActiveBodiesUnsafe(EBodyType::RigidBody);

	// Reuse the backing storage across frames: after the first frame this is a pure overwrite.
	mBodyRecords.resize(num_bodies);

	int recommended_substeps = 1;
	uint32 num_triggered = 0;
	uint32 num_at_cap = 0;

	for (uint32 body_index = 0; body_index < num_bodies; ++body_index)
	{
		const BodyID body_id = active_bodies[body_index];
		const Body &body = inBodyManager.GetBody(body_id);

		// Tuple fields: object identity, current velocity, estimated frame penetration.
		const float velocity = body.GetLinearVelocity().Length();
		const float estimated_penetration = EstimateFramePenetration(velocity, inDeltaTime);

		uint8 reasons = EAdaptiveSubstepReason::cNone;
		bool capped = false;
		const int substep_count = ComputeBodySubsteps(velocity, estimated_penetration, mSettings, reasons, capped);

		AdaptiveSubstepBodyRecord &record = mBodyRecords[body_index];
		record.mBodyID = body_id;
		record.mVelocity = velocity;
		record.mEstimatedPenetration = estimated_penetration;
		record.mSubstepCount = substep_count;
		record.mReasons = reasons;
		record.mCapped = capped;

		if (substep_count > 1)
		{
			++num_triggered;
			++mTotalBodiesTriggered;
			recommended_substeps = max(recommended_substeps, substep_count);
		}

		if (capped)
			++num_at_cap;
	}

	report.mNumBodiesEvaluated = num_bodies;
	report.mNumBodiesTriggered = num_triggered;
	report.mNumBodiesAtCap = num_at_cap;
	report.mRecommendedSubsteps = recommended_substeps;
	report.mEffectiveSubsteps = max(report.mBaseSubsteps, recommended_substeps);

	if (recommended_substeps > 1)
		++mTotalTriggeredFrames;

	const std::chrono::steady_clock::time_point end_time = std::chrono::steady_clock::now();
	report.mDecisionTimeMs = std::chrono::duration<double, std::milli>(end_time - start_time).count();

	mLastReport = report;

	return report.mEffectiveSubsteps;
}

JPH_NAMESPACE_END
