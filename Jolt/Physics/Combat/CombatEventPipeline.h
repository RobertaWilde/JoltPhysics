// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Core/Array.h>
#include <Jolt/Core/Mutex.h>
#include <Jolt/Core/NonCopyable.h>
#include <Jolt/Core/UnorderedMap.h>

JPH_NAMESPACE_BEGIN

/// The three observable parts of a hit.
///
/// The pipeline commits them in dependency order rather than in the order in which independent
/// presentation systems happen to be scheduled.
enum class ECombatEventKind : uint8
{
	DamageNumber,			///< Authoritative damage result and the floating damage number
	Death,					///< Authoritative transition of a target to the dead state
	HitEffect,				///< Cosmetic hit effect, only committed after the hit settled
};

/// Result of one damage settlement attempt.
enum class ECombatResolutionStatus : uint8
{
	Accepted,				///< Damage was applied and the ordered event group was committed
	InvalidTarget,			///< The target ID is not registered
	InvalidDamage,			///< The requested damage is not a positive integer
	TargetDead,				///< The target is already dead and cannot receive another hit
};

/// Structural or settlement inconsistency detected by CombatEventPipeline::VerifyEventSequence.
enum class ECombatOrderViolation : uint8
{
	None,					///< The sequence is ordered and consistent
	NonContiguousSequence,	///< Global event sequence numbers do not increase by one
	EmptyResolution,		///< A resolution has no events
	UnknownResolution,		///< An event references a resolution that is not present
	DuplicateLogicalOrder,	///< Two events in one resolution claim the same logical position
	InvalidKindOrder,		///< Events are not in DamageNumber -> Death -> HitEffect order
	MissingDamage,			///< A committed resolution does not contain its damage event
	DeathWithoutLethalDamage, ///< A death event exists although the damage did not reach zero health
	InconsistentHealth,		///< Event health values do not form the settlement chain
	FinalStateMismatch,	///< The last event for a target differs from the authoritative target state
};

/// Configuration for CombatEventPipeline.
struct CombatEventPipelineSettings
{
	JPH_OVERRIDE_NEW_DELETE

	/// When true, a successful non-lethal hit commits a HitEffect after its damage event.
	bool mEmitHitEffectOnNonLethal = true;

	/// When true, a lethal hit commits a HitEffect after the damage and death events.
	bool mEmitHitEffectOnLethal = true;
};

/// Authoritative health state owned by the pipeline.
struct CombatTargetState
{
	JPH_OVERRIDE_NEW_DELETE

	uint64					mTargetID = 0;
	int64					mMaxHealth = 100;
	int64					mHealth = 100;
	uint64					mRevision = 0;
	bool					mAlive = true;
};

/// One concurrent or immediate hit request.
struct CombatDamageRequest
{
	JPH_OVERRIDE_NEW_DELETE

	uint64					mTargetID = 0;
	uint64					mSourceID = 0;

	/// Optional caller correlation ID. Zero causes the pipeline to use the resolution ID.
	uint64					mCorrelationID = 0;

	/// Positive damage requested by the gameplay system.
	int64					mDamage = 1;

	/// Whether the caller wants the cosmetic hit effect for this successful settlement.
	bool					mRequestHitEffect = true;
};

/// A fully ordered event ready for the UI, VFX and death systems.
struct CombatEvent
{
	JPH_OVERRIDE_NEW_DELETE

	/// Monotonic position in the global commit stream.
	uint64					mGlobalSequence = 0;

	/// Groups all events produced by one damage settlement.
	uint64					mResolutionID = 0;

	/// Caller correlation, or the resolution ID when no correlation was supplied.
	uint64					mCorrelationID = 0;

	/// FIFO ingestion sequence for requests submitted through the pending queue.
	uint64					mTriggerSequence = 0;

	uint64					mTargetID = 0;
	uint64					mSourceID = 0;
	ECombatEventKind		mKind = ECombatEventKind::DamageNumber;

	/// Position inside one resolution: 0 damage, 1 death, 2 hit effect.
	uint8					mLogicalOrder = 0;

	/// Damage requested by the hit.
	int64					mRequestedDamage = 0;

	/// Health actually removed by this settlement (clamped at zero).
	int64					mAppliedDamage = 0;

	int64					mHealthBefore = 0;
	int64					mHealthAfter = 0;
	int64					mMaxHealth = 0;
	bool					mAliveAfter = true;
	uint64					mTargetRevision = 0;
};

/// The committed result of resolving one damage request.
struct CombatResolution
{
	JPH_OVERRIDE_NEW_DELETE

	ECombatResolutionStatus	mStatus = ECombatResolutionStatus::InvalidTarget;
	uint64					mResolutionID = 0;
	uint64					mCorrelationID = 0;
	uint64					mTriggerSequence = 0;
	uint64					mTargetID = 0;
	uint64					mSourceID = 0;
	int64					mMaxHealth = 0;
	int64					mRequestedDamage = 0;
	int64					mAppliedDamage = 0;
	int64					mHealthBefore = 0;
	int64					mHealthAfter = 0;
	bool					mKilled = false;
	uint64					mTargetRevision = 0;

	/// Events in their canonical commit order.
	Array<CombatEvent>		mEvents;
};

/// Result of checking an event stream against ordering and settlement rules.
struct CombatOrderReport
{
	JPH_OVERRIDE_NEW_DELETE

	bool					mValid = false;
	ECombatOrderViolation	mViolation = ECombatOrderViolation::None;
	uint64					mFirstBadGlobalSequence = 0;
	uint64					mEventCount = 0;
	uint64					mResolutionCount = 0;
};

/// Snapshot of pipeline counters.
struct CombatPipelineStats
{
	JPH_OVERRIDE_NEW_DELETE

	uint64					mRegisteredTargets = 0;
	uint64					mAcceptedResolutions = 0;
	uint64					mRejectedRequests = 0;
	uint64					mEmittedEvents = 0;
	uint64					mPendingRequests = 0;
	uint64					mPendingEvents = 0;
};

/// Pending request stored by EnqueueDamageRequest.
struct CombatPendingDamageRequest
{
	JPH_OVERRIDE_NEW_DELETE

	CombatDamageRequest		mRequest;
	uint64					mTriggerSequence = 0;
};

/// Thread-safe combat settlement and ordered event commit pipeline.
///
/// Every damage request is settled under one pipeline lock. The authoritative health update and
/// all events for that resolution are appended as one indivisible group, so concurrent producers
/// cannot interleave effect, damage-number and death records. Presentation systems drain the event
/// stream after the simulation or frame and therefore never observe a speculative effect for a
/// rejected hit.
class JPH_EXPORT CombatEventPipeline : public NonCopyable
{
public:
	JPH_OVERRIDE_NEW_DELETE

							CombatEventPipeline() = default;
	explicit				CombatEventPipeline(const CombatEventPipelineSettings &inSettings) : mSettings(inSettings) { }

	/// Register a target with full health. Returns false for an invalid ID, non-positive health or a duplicate ID.
	bool					RegisterTarget(uint64 inTargetID, int64 inMaxHealth);

	/// Register a target with an explicit current health. Health is clamped to [0, max].
	bool					RegisterTargetWithHealth(uint64 inTargetID, int64 inMaxHealth, int64 inHealth);

	/// Remove a target and its authoritative state.
	bool					UnregisterTarget(uint64 inTargetID);

	/// Copy the current authoritative target state.
	bool					GetTargetState(uint64 inTargetID, CombatTargetState &outState) const;

	/// Resolve a hit immediately. This is safe to call concurrently from physics or gameplay threads.
	CombatResolution		ResolveDamage(const CombatDamageRequest &inRequest);

	/// Append a concurrent trigger to the FIFO request queue and return its ingestion sequence.
	uint64					EnqueueDamageRequest(const CombatDamageRequest &inRequest);

	/// Process all requests currently waiting in the FIFO queue in ingestion order.
	uint32					ProcessPendingRequests();

	/// Remove and return all committed events in global sequence order.
	Array<CombatEvent>		DrainEvents();

	/// Number of committed events not yet drained.
	uint32					GetPendingEventCount() const;

	/// Number of damage requests waiting for ProcessPendingRequests.
	uint32					GetPendingRequestCount() const;

	/// Return counters without copying the event stream.
	CombatPipelineStats		GetStats() const;

	/// Clear targets, queues, events and counters.
	void					Clear();

	/// Check canonical order, group continuity and health chains inside an event stream.
	static CombatOrderReport	VerifyEventSequence(const Array<CombatEvent> &inEvents);

	/// Check the same structural rules and compare the last event for every target with current health.
	CombatOrderReport		VerifyAgainstFinalSettlement(const Array<CombatEvent> &inEvents) const;

	/// Logical commit rank for an event kind.
	static uint8			GetLogicalOrder(ECombatEventKind inKind);

private:
	CombatResolution		ResolveDamageLocked(const CombatDamageRequest &inRequest, uint64 inTriggerSequence);
	CombatEvent				MakeEventLocked(const CombatResolution &inResolution, ECombatEventKind inKind, uint8 inLogicalOrder, const CombatTargetState &inTarget);
	void					AppendEventLocked(CombatResolution &ioResolution, ECombatEventKind inKind, uint8 inLogicalOrder, const CombatTargetState &inTarget);

	CombatEventPipelineSettings	mSettings;
	mutable Mutex				mLock;
	UnorderedMap<uint64, CombatTargetState> mTargets;
	Array<CombatPendingDamageRequest> mPendingRequests;
	Array<CombatEvent>			mEvents;
	uint64						mNextResolutionID = 1;
	uint64						mNextGlobalSequence = 1;
	uint64						mNextTriggerSequence = 1;
	uint64						mAcceptedResolutions = 0;
	uint64						mRejectedRequests = 0;
	uint64						mEmittedEvents = 0;
};

JPH_NAMESPACE_END
