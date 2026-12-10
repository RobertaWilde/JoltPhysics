// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Combat/CombatEventPipeline.h>

JPH_NAMESPACE_BEGIN

uint8 CombatEventPipeline::GetLogicalOrder(ECombatEventKind inKind)
{
	switch (inKind)
	{
	case ECombatEventKind::DamageNumber:
		return 0;
	case ECombatEventKind::Death:
		return 1;
	case ECombatEventKind::HitEffect:
		return 2;
	}

	JPH_ASSERT(false, "Unknown combat event kind");
	return 0;
}

bool CombatEventPipeline::RegisterTarget(uint64 inTargetID, int64 inMaxHealth)
{
	return RegisterTargetWithHealth(inTargetID, inMaxHealth, inMaxHealth);
}

bool CombatEventPipeline::RegisterTargetWithHealth(uint64 inTargetID, int64 inMaxHealth, int64 inHealth)
{
	if (inTargetID == 0 || inMaxHealth <= 0)
		return false;

	lock_guard<Mutex> lock(mLock);

	if (mTargets.find(inTargetID) != mTargets.end())
		return false;

	int64 health = inHealth;
	if (health < 0)
		health = 0;
	if (health > inMaxHealth)
		health = inMaxHealth;

	CombatTargetState target;
	target.mTargetID = inTargetID;
	target.mMaxHealth = inMaxHealth;
	target.mHealth = health;
	target.mAlive = health > 0;

	mTargets[inTargetID] = target;
	return true;
}

bool CombatEventPipeline::UnregisterTarget(uint64 inTargetID)
{
	lock_guard<Mutex> lock(mLock);
	return mTargets.erase(inTargetID) > 0;
}

bool CombatEventPipeline::GetTargetState(uint64 inTargetID, CombatTargetState &outState) const
{
	lock_guard<Mutex> lock(mLock);

	auto it = mTargets.find(inTargetID);
	if (it == mTargets.end())
		return false;

	outState = it->second;
	return true;
}

uint64 CombatEventPipeline::EnqueueDamageRequest(const CombatDamageRequest &inRequest)
{
	lock_guard<Mutex> lock(mLock);

	uint64 trigger_sequence = mNextTriggerSequence++;
	CombatPendingDamageRequest pending;
	pending.mRequest = inRequest;
	pending.mTriggerSequence = trigger_sequence;
	mPendingRequests.push_back(std::move(pending));
	return trigger_sequence;
}

uint32 CombatEventPipeline::ProcessPendingRequests()
{
	Array<CombatPendingDamageRequest> requests;
	{
		lock_guard<Mutex> lock(mLock);
		requests.swap(mPendingRequests);
	}

	uint32 processed = 0;
	for (const CombatPendingDamageRequest &pending : requests)
	{
		CombatResolution resolution;
		{
			lock_guard<Mutex> lock(mLock);
			resolution = ResolveDamageLocked(pending.mRequest, pending.mTriggerSequence);
		}
		++processed;
	}

	return processed;
}

CombatResolution CombatEventPipeline::ResolveDamage(const CombatDamageRequest &inRequest)
{
	lock_guard<Mutex> lock(mLock);
	return ResolveDamageLocked(inRequest, 0);
}

Array<CombatEvent> CombatEventPipeline::DrainEvents()
{
	lock_guard<Mutex> lock(mLock);
	return std::move(mEvents);
}

uint32 CombatEventPipeline::GetPendingEventCount() const
{
	lock_guard<Mutex> lock(mLock);
	return static_cast<uint32>(mEvents.size());
}

uint32 CombatEventPipeline::GetPendingRequestCount() const
{
	lock_guard<Mutex> lock(mLock);
	return static_cast<uint32>(mPendingRequests.size());
}

CombatPipelineStats CombatEventPipeline::GetStats() const
{
	lock_guard<Mutex> lock(mLock);

	CombatPipelineStats stats;
	stats.mRegisteredTargets = static_cast<uint64>(mTargets.size());
	stats.mAcceptedResolutions = mAcceptedResolutions;
	stats.mRejectedRequests = mRejectedRequests;
	stats.mEmittedEvents = mEmittedEvents;
	stats.mPendingRequests = static_cast<uint64>(mPendingRequests.size());
	stats.mPendingEvents = static_cast<uint64>(mEvents.size());
	return stats;
}

void CombatEventPipeline::Clear()
{
	lock_guard<Mutex> lock(mLock);

	mTargets.clear();
	mPendingRequests.clear();
	mEvents.clear();
	mNextResolutionID = 1;
	mNextGlobalSequence = 1;
	mNextTriggerSequence = 1;
	mAcceptedResolutions = 0;
	mRejectedRequests = 0;
	mEmittedEvents = 0;
}

CombatEvent CombatEventPipeline::MakeEventLocked(
	const CombatResolution &inResolution,
	ECombatEventKind inKind,
	uint8 inLogicalOrder,
	const CombatTargetState &inTarget)
{
	CombatEvent event;
	event.mGlobalSequence = mNextGlobalSequence++;
	event.mResolutionID = inResolution.mResolutionID;
	event.mCorrelationID = inResolution.mCorrelationID;
	event.mTriggerSequence = inResolution.mTriggerSequence;
	event.mTargetID = inResolution.mTargetID;
	event.mSourceID = inResolution.mSourceID;
	event.mKind = inKind;
	event.mLogicalOrder = inLogicalOrder;
	event.mRequestedDamage = inResolution.mRequestedDamage;
	event.mAppliedDamage = inResolution.mAppliedDamage;
	event.mHealthBefore = inResolution.mHealthBefore;
	event.mHealthAfter = inResolution.mHealthAfter;
	event.mMaxHealth = inTarget.mMaxHealth;
	event.mAliveAfter = inTarget.mAlive;
	event.mTargetRevision = inTarget.mRevision;
	return event;
}

void CombatEventPipeline::AppendEventLocked(CombatResolution &ioResolution, ECombatEventKind inKind, uint8 inLogicalOrder, const CombatTargetState &inTarget)
{
	CombatEvent event = MakeEventLocked(ioResolution, inKind, inLogicalOrder, inTarget);
	mEvents.push_back(event);
	ioResolution.mEvents.push_back(std::move(event));
	++mEmittedEvents;
}

CombatResolution CombatEventPipeline::ResolveDamageLocked(const CombatDamageRequest &inRequest, uint64 inTriggerSequence)
{
	CombatResolution resolution;
	resolution.mTriggerSequence = inTriggerSequence != 0 ? inTriggerSequence : mNextTriggerSequence++;
	resolution.mTargetID = inRequest.mTargetID;
	resolution.mSourceID = inRequest.mSourceID;
	resolution.mRequestedDamage = inRequest.mDamage;

	auto target_iterator = mTargets.find(inRequest.mTargetID);
	if (inRequest.mTargetID == 0 || target_iterator == mTargets.end())
	{
		resolution.mStatus = ECombatResolutionStatus::InvalidTarget;
		++mRejectedRequests;
		return resolution;
	}

	if (inRequest.mDamage <= 0)
	{
		resolution.mStatus = ECombatResolutionStatus::InvalidDamage;
		++mRejectedRequests;
		return resolution;
	}

	CombatTargetState &target = target_iterator->second;
	if (!target.mAlive || target.mHealth <= 0)
	{
		resolution.mStatus = ECombatResolutionStatus::TargetDead;
		resolution.mHealthBefore = target.mHealth;
		resolution.mHealthAfter = target.mHealth;
		resolution.mMaxHealth = target.mMaxHealth;
		resolution.mTargetRevision = target.mRevision;
		++mRejectedRequests;
		return resolution;
	}

	uint64 resolution_id = mNextResolutionID++;
	resolution.mStatus = ECombatResolutionStatus::Accepted;
	resolution.mResolutionID = resolution_id;
	resolution.mCorrelationID = inRequest.mCorrelationID != 0 ? inRequest.mCorrelationID : resolution_id;

	int64 health_before = target.mHealth;
	int64 applied_damage = min(inRequest.mDamage, health_before);
	int64 health_after = health_before - applied_damage;
	bool killed = health_after == 0;

	target.mHealth = health_after;
	target.mAlive = health_after > 0;
	++target.mRevision;

	resolution.mAppliedDamage = applied_damage;
	resolution.mHealthBefore = health_before;
	resolution.mHealthAfter = health_after;
	resolution.mKilled = killed;
	resolution.mTargetRevision = target.mRevision;

	AppendEventLocked(resolution, ECombatEventKind::DamageNumber, GetLogicalOrder(ECombatEventKind::DamageNumber), target);

	if (killed)
		AppendEventLocked(resolution, ECombatEventKind::Death, GetLogicalOrder(ECombatEventKind::Death), target);

	bool emit_effect = inRequest.mRequestHitEffect && (killed ? mSettings.mEmitHitEffectOnLethal : mSettings.mEmitHitEffectOnNonLethal);
	if (emit_effect)
		AppendEventLocked(resolution, ECombatEventKind::HitEffect, GetLogicalOrder(ECombatEventKind::HitEffect), target);

	++mAcceptedResolutions;
	return resolution;
}

CombatOrderReport CombatEventPipeline::VerifyEventSequence(const Array<CombatEvent> &inEvents)
{
	CombatOrderReport report;
	report.mValid = true;
	report.mEventCount = static_cast<uint64>(inEvents.size());

	if (inEvents.empty())
		return report;

	UnorderedMap<uint64, uint32> group_index;
	Array<Array<CombatEvent>> groups;
	uint64 expected_sequence = inEvents[0].mGlobalSequence;

	for (uint32 i = 0; i < static_cast<uint32>(inEvents.size()); ++i)
	{
		const CombatEvent &event = inEvents[i];

		if (i != 0 && event.mGlobalSequence != expected_sequence + 1)
		{
			report.mValid = false;
			report.mViolation = ECombatOrderViolation::NonContiguousSequence;
			report.mFirstBadGlobalSequence = event.mGlobalSequence;
			return report;
		}
		expected_sequence = event.mGlobalSequence;

		if (event.mLogicalOrder != GetLogicalOrder(event.mKind))
		{
			report.mValid = false;
			report.mViolation = ECombatOrderViolation::InvalidKindOrder;
			report.mFirstBadGlobalSequence = event.mGlobalSequence;
			return report;
		}

		auto existing = group_index.find(event.mResolutionID);
		if (existing == group_index.end())
		{
			group_index[event.mResolutionID] = static_cast<uint32>(groups.size());
			groups.emplace_back();
			groups.back().push_back(event);
		}
		else
		{
			groups[existing->second].push_back(event);
		}
	}

	report.mResolutionCount = static_cast<uint64>(groups.size());

	for (const Array<CombatEvent> &group : groups)
	{
		if (group.empty())
			continue;

		const CombatEvent &damage = group[0];
		if (damage.mKind != ECombatEventKind::DamageNumber || damage.mLogicalOrder != 0)
		{
			report.mValid = false;
			report.mViolation = ECombatOrderViolation::MissingDamage;
			report.mFirstBadGlobalSequence = damage.mGlobalSequence;
			return report;
		}

		bool has_death = false;
		bool has_effect = false;
		bool has_previous_rank = false;
		uint8 previous_rank = 0;

		for (const CombatEvent &event : group)
		{
			if (has_previous_rank && event.mLogicalOrder <= previous_rank)
			{
				report.mValid = false;
				report.mViolation = ECombatOrderViolation::DuplicateLogicalOrder;
				report.mFirstBadGlobalSequence = event.mGlobalSequence;
				return report;
			}
			previous_rank = event.mLogicalOrder;
			has_previous_rank = true;

			if (event.mResolutionID != damage.mResolutionID || event.mTargetID != damage.mTargetID || event.mSourceID != damage.mSourceID)
			{
				report.mValid = false;
				report.mViolation = ECombatOrderViolation::UnknownResolution;
				report.mFirstBadGlobalSequence = event.mGlobalSequence;
				return report;
			}

			if (event.mHealthBefore != damage.mHealthBefore
				|| event.mHealthAfter != damage.mHealthAfter
				|| event.mMaxHealth != damage.mMaxHealth
				|| event.mTargetRevision != damage.mTargetRevision
				|| event.mAliveAfter != damage.mAliveAfter)
			{
				report.mValid = false;
				report.mViolation = ECombatOrderViolation::InconsistentHealth;
				report.mFirstBadGlobalSequence = event.mGlobalSequence;
				return report;
			}

			if (event.mKind == ECombatEventKind::Death)
			{
				if (has_death || has_effect)
				{
					report.mValid = false;
					report.mViolation = ECombatOrderViolation::InvalidKindOrder;
					report.mFirstBadGlobalSequence = event.mGlobalSequence;
					return report;
				}
				has_death = true;
			}
			else if (event.mKind == ECombatEventKind::HitEffect)
			{
				if (has_effect)
				{
					report.mValid = false;
					report.mViolation = ECombatOrderViolation::DuplicateLogicalOrder;
					report.mFirstBadGlobalSequence = event.mGlobalSequence;
					return report;
				}
				has_effect = true;
			}
		}

		if (damage.mAppliedDamage <= 0 || damage.mHealthBefore <= damage.mHealthAfter)
		{
			report.mValid = false;
			report.mViolation = ECombatOrderViolation::InconsistentHealth;
			report.mFirstBadGlobalSequence = damage.mGlobalSequence;
			return report;
		}

		bool lethal = damage.mHealthAfter == 0 && !damage.mAliveAfter;
		if (has_death != lethal)
		{
			report.mValid = false;
			report.mViolation = has_death ? ECombatOrderViolation::DeathWithoutLethalDamage : ECombatOrderViolation::MissingDamage;
			report.mFirstBadGlobalSequence = has_death ? group[1].mGlobalSequence : damage.mGlobalSequence;
			return report;
		}
	}

	return report;
}

CombatOrderReport CombatEventPipeline::VerifyAgainstFinalSettlement(const Array<CombatEvent> &inEvents) const
{
	CombatOrderReport report = VerifyEventSequence(inEvents);
	if (!report.mValid)
		return report;

	lock_guard<Mutex> lock(mLock);

	UnorderedMap<uint64, CombatEvent> last_event_by_target;
	for (const CombatEvent &event : inEvents)
		last_event_by_target[event.mTargetID] = event;

	for (auto iterator = mTargets.begin(); iterator != mTargets.end(); ++iterator)
	{
		const CombatTargetState &target = iterator->second;
		auto event_iterator = last_event_by_target.find(target.mTargetID);
		if (event_iterator == last_event_by_target.end())
			continue;

		const CombatEvent &last_event = event_iterator->second;
		if (last_event.mHealthAfter != target.mHealth || last_event.mAliveAfter != target.mAlive || last_event.mTargetRevision != target.mRevision)
		{
			report.mValid = false;
			report.mViolation = ECombatOrderViolation::FinalStateMismatch;
			report.mFirstBadGlobalSequence = last_event.mGlobalSequence;
			return report;
		}
	}

	for (const CombatEvent &event : inEvents)
	{
		if (mTargets.find(event.mTargetID) == mTargets.end())
		{
			report.mValid = false;
			report.mViolation = ECombatOrderViolation::FinalStateMismatch;
			report.mFirstBadGlobalSequence = event.mGlobalSequence;
			return report;
		}
	}

	return report;
}

JPH_NAMESPACE_END
