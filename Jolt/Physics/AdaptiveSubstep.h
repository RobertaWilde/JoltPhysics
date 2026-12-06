// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Core/Array.h>
#include <Jolt/Physics/Body/BodyID.h>

JPH_NAMESPACE_BEGIN

class BodyManager;

/// Trigger reasons for an adaptive substep decision (bit mask)
namespace EAdaptiveSubstepReason
{
	constexpr uint8 cNone = 0;					///< No criterion was crossed, the body keeps 1 substep
	constexpr uint8 cVelocity = 1 << 0;			///< Linear speed exceeded AdaptiveSubstepSettings::mVelocityThreshold
	constexpr uint8 cPenetration = 1 << 1;		///< Estimated penetration exceeded AdaptiveSubstepSettings::mPenetrationThreshold
}

/// Configuration for the adaptive substep decision.
///
/// Before every PhysicsSystem::Update solve the AdaptiveSubstepManager scans the active rigid
/// bodies and decides how many collision substeps the frame needs. For every body it builds the
/// tuple (body, velocity, estimated penetration, substep count). A body is subdivided when its
/// linear velocity is strictly above mVelocityThreshold and/or its estimated per-frame
/// penetration (velocity * delta time, i.e. the swept distance that could tunnel through thin
/// geometry) is strictly above mPenetrationThreshold. The requested count grows with the
/// severity ratio and is clamped to mMaxSubsteps so a single extreme body can never cause
/// unbounded frame time / frame time jitter.
struct AdaptiveSubstepSettings
{
	JPH_OVERRIDE_NEW_DELETE

	/// Linear speed threshold in m/s. Bodies moving strictly faster than this arm the velocity
	/// criterion. A body moving exactly at the threshold does not trigger (exclusive boundary).
	float		mVelocityThreshold = 10.0f;

	/// Estimated penetration threshold in meters. The estimated penetration is the distance the
	/// body would travel during the whole frame at its current velocity
	/// (velocity * inDeltaTime). A value exactly at the threshold does not trigger (exclusive
	/// boundary).
	float		mPenetrationThreshold = 0.1f;

	/// Hard upper bound on the number of substeps the adaptive decision may request for a body and
	/// for the frame recommendation. Must be >= 1; values below 1 are treated as 1.
	int			mMaxSubsteps = 8;
};

/// Per-body decision record: the required "object - velocity - estimated penetration - substep
/// count" tuple plus the trigger reason and cap flag.
struct AdaptiveSubstepBodyRecord
{
	/// The body this record belongs to
	BodyID		mBodyID;

	/// Magnitude of the body's linear velocity at decision time (m/s)
	float		mVelocity = 0.0f;

	/// Estimated penetration / swept travel for the frame (m)
	float		mEstimatedPenetration = 0.0f;

	/// Number of collision substeps required for this body (1 = no adaptive subdivision),
	/// clamped to [1, AdaptiveSubstepSettings::mMaxSubsteps]
	int			mSubstepCount = 1;

	/// Bit mask of EAdaptiveSubstepReason values explaining the decision
	uint8		mReasons = EAdaptiveSubstepReason::cNone;

	/// True when the unclamped severity demand exceeded mMaxSubsteps and the count was capped
	bool		mCapped = false;
};

/// Frame level trigger record produced by one AdaptiveSubstepManager::Evaluate call.
struct AdaptiveSubstepFrameReport
{
	/// Monotonically increasing frame index (starts at 1)
	uint64		mFrameIndex = 0;

	/// Frame delta time used for the penetration estimate (seconds)
	float		mDeltaTime = 0.0f;

	/// Collision steps requested by the caller of PhysicsSystem::Update
	int			mBaseSubsteps = 1;

	/// Configured cap in effect for this frame
	int			mMaxSubsteps = 1;

	/// Largest per-body substep count requested by the criteria (capped at mMaxSubsteps)
	int			mRecommendedSubsteps = 1;

	/// Number of collision steps actually used by the solve: max(mBaseSubsteps, mRecommendedSubsteps)
	int			mEffectiveSubsteps = 1;

	/// Number of active rigid bodies scanned
	uint32		mNumBodiesEvaluated = 0;

	/// Number of bodies that requested more than one substep
	uint32		mNumBodiesTriggered = 0;

	/// Number of bodies whose requested count reached the cap
	uint32		mNumBodiesAtCap = 0;

	/// Wall time spent in the scan in milliseconds (diagnostic only)
	double		mDecisionTimeMs = 0.0;
};

/// Per-frame adaptive substep decision and trigger record store.
///
/// The PhysicsSystem owns an instance and calls Evaluate() at the start of every Update, after
/// all bodies are locked and before the collision/integration job graph is built. The decision
/// is a single linear scan of the active rigid body list with O(n) cost and no allocations after
/// the record array has grown to the peak body count: scanning 10 000 bodies takes well below 1 ms.
///
/// Adaptive subdivision is opt-in: call SetEnabled(true) (and optionally SetSettings()) on
/// PhysicsSystem::GetAdaptiveSubstepManager(). When disabled Evaluate() returns the caller's
/// collision step count unchanged, so existing simulations keep their exact step count and output.
///
/// The policy is stateless between frames (it only reads the current velocities and delta time),
/// so a sudden acceleration is acted on immediately and low-speed high-frequency oscillation
/// does not accumulate any hysteresis that would cause over-triggering.
class JPH_EXPORT AdaptiveSubstepManager
{
public:
	/// Run the per-frame decision over all active rigid bodies.
	/// Returns the number of collision steps the physics step loop should use for this frame:
	/// max(inBaseCollisionSteps, the capped adaptive recommendation). The last frame's report and
	/// per-body records are stored and can be inspected through GetLastReport / GetBodyRecords.
	int								Evaluate(const BodyManager &inBodyManager, float inDeltaTime, int inBaseCollisionSteps);

	/// Enable or disable adaptive subdivision. When disabled Evaluate() returns
	/// inBaseCollisionSteps unchanged, clears the per-body records and records an empty report.
	/// The per-frame Evaluate() call from PhysicsSystem::Update still happens.
	void							SetEnabled(bool inEnabled)						{ mEnabled = inEnabled; }
	bool							IsEnabled() const								{ return mEnabled; }

	/// Replace the decision settings (thresholds and cap)
	void							SetSettings(const AdaptiveSubstepSettings &inSettings) { mSettings = inSettings; }
	const AdaptiveSubstepSettings &	GetSettings() const								{ return mSettings; }

	/// Report of the most recent Evaluate() call
	const AdaptiveSubstepFrameReport &	GetLastReport() const						{ return mLastReport; }

	/// Per-body records of the most recent Evaluate() call (one entry per active rigid body)
	const Array<AdaptiveSubstepBodyRecord> &	GetBodyRecords() const				{ return mBodyRecords; }

	/// Cumulative statistics since construction or ResetStatistics()
	uint64							GetTotalFramesEvaluated() const					{ return mTotalFrames; }
	uint64							GetTotalFramesTriggered() const					{ return mTotalTriggeredFrames; }
	uint64							GetTotalBodiesTriggered() const					{ return mTotalBodiesTriggered; }

	/// Clear the last frame's body records and report
	void							ClearLastFrameRecords();

	/// Reset the cumulative trigger statistics
	void							ResetStatistics();

	/// Pure decision for a single body sample. Computes the required substep count from the
	/// velocity and estimated penetration using inSettings. outReasons receives the trigger bit
	/// mask and outCapped is set when the unclamped demand exceeded the cap. This is the exact
	/// function used by Evaluate() and is exposed for unit tests and custom samplers.
	static int						ComputeBodySubsteps(float inVelocity, float inEstimatedPenetration, const AdaptiveSubstepSettings &inSettings, uint8 &outReasons, bool &outCapped);

	/// Estimate the penetration / swept distance of a body for one frame: velocity * delta time
	static inline float				EstimateFramePenetration(float inVelocity, float inDeltaTime) { return inVelocity * inDeltaTime; }

private:
	AdaptiveSubstepSettings			mSettings;
	bool							mEnabled = false; ///< Opt-in; disabled by default to preserve legacy Update behavior
	Array<AdaptiveSubstepBodyRecord>	mBodyRecords;
	AdaptiveSubstepFrameReport		mLastReport;
	uint64							mTotalFrames = 0;
	uint64							mTotalTriggeredFrames = 0;
	uint64							mTotalBodiesTriggered = 0;
};

JPH_NAMESPACE_END
