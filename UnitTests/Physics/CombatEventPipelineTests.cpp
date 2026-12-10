// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"

#include <Jolt/Physics/Combat/CombatEventPipeline.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <atomic>
#include <thread>
#include <vector>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("CombatEventPipelineTests")
{
	static CombatDamageRequest sMakeRequest(uint64 inTargetID, int64 inDamage = 1, bool inRequestEffect = true)
	{
		CombatDamageRequest request;
		request.mTargetID = inTargetID;
		request.mSourceID = 1000 + inTargetID;
		request.mDamage = inDamage;
		request.mRequestHitEffect = inRequestEffect;
		return request;
	}

	TEST_CASE("CanonicalOrderForNonLethalAndLethalHits")
	{
		CombatEventPipeline pipeline;
		CHECK(pipeline.RegisterTarget(1, 100));
		CHECK(pipeline.RegisterTarget(2, 10));

		CombatResolution normal = pipeline.ResolveDamage(sMakeRequest(1, 10));
		CHECK(normal.mStatus == ECombatResolutionStatus::Accepted);
		CHECK(!normal.mKilled);
		CHECK(normal.mHealthBefore == 100);
		CHECK(normal.mHealthAfter == 90);
		CHECK(normal.mAppliedDamage == 10);
		CHECK(normal.mEvents.size() == 2);
		CHECK(normal.mEvents[0].mKind == ECombatEventKind::DamageNumber);
		CHECK(normal.mEvents[0].mLogicalOrder == 0);
		CHECK(normal.mEvents[0].mGlobalSequence == 1);
		CHECK(normal.mEvents[1].mKind == ECombatEventKind::HitEffect);
		CHECK(normal.mEvents[1].mLogicalOrder == 2);
		CHECK(normal.mEvents[1].mGlobalSequence == 2);

		CombatTargetState normal_state;
		CHECK(pipeline.GetTargetState(1, normal_state));
		CHECK(normal_state.mHealth == 90);
		CHECK(normal_state.mAlive);
		CHECK(normal_state.mRevision == 1);

		Array<CombatEvent> normal_events = pipeline.DrainEvents();
		CHECK(CombatEventPipeline::VerifyEventSequence(normal_events).mValid);
		CHECK(pipeline.VerifyAgainstFinalSettlement(normal_events).mValid);

		CombatResolution lethal = pipeline.ResolveDamage(sMakeRequest(2, 10));
		CHECK(lethal.mStatus == ECombatResolutionStatus::Accepted);
		CHECK(lethal.mKilled);
		CHECK(lethal.mHealthBefore == 10);
		CHECK(lethal.mHealthAfter == 0);
		CHECK(lethal.mEvents.size() == 3);
		CHECK(lethal.mEvents[0].mKind == ECombatEventKind::DamageNumber);
		CHECK(lethal.mEvents[1].mKind == ECombatEventKind::Death);
		CHECK(lethal.mEvents[1].mLogicalOrder == 1);
		CHECK(lethal.mEvents[2].mKind == ECombatEventKind::HitEffect);
		CHECK(lethal.mEvents[2].mLogicalOrder == 2);

		CombatTargetState lethal_state;
		CHECK(pipeline.GetTargetState(2, lethal_state));
		CHECK(lethal_state.mHealth == 0);
		CHECK(!lethal_state.mAlive);
		CHECK(lethal_state.mRevision == 1);

		Array<CombatEvent> lethal_events = pipeline.DrainEvents();
		CHECK(lethal_events.size() == 3);
		CombatOrderReport report = CombatEventPipeline::VerifyEventSequence(lethal_events);
		CHECK(report.mValid);
		CHECK(report.mResolutionCount == 1);
		report = pipeline.VerifyAgainstFinalSettlement(lethal_events);
		CHECK(report.mValid);
	}

	TEST_CASE("PresentationEventsCanBeDisabledWithoutChangingSettlement")
	{
		CombatEventPipelineSettings settings;
		settings.mEmitHitEffectOnNonLethal = false;
		settings.mEmitHitEffectOnLethal = false;
		CombatEventPipeline pipeline(settings);
		CHECK(pipeline.RegisterTarget(1, 10));
		CHECK(pipeline.RegisterTarget(2, 5));

		CombatResolution normal = pipeline.ResolveDamage(sMakeRequest(1, 3));
		CHECK(normal.mStatus == ECombatResolutionStatus::Accepted);
		CHECK(normal.mEvents.size() == 1);
		CHECK(normal.mEvents[0].mKind == ECombatEventKind::DamageNumber);

		CombatResolution lethal = pipeline.ResolveDamage(sMakeRequest(2, 5));
		CHECK(lethal.mStatus == ECombatResolutionStatus::Accepted);
		CHECK(lethal.mEvents.size() == 2);
		CHECK(lethal.mEvents[0].mKind == ECombatEventKind::DamageNumber);
		CHECK(lethal.mEvents[1].mKind == ECombatEventKind::Death);

		Array<CombatEvent> events = pipeline.DrainEvents();
		CHECK(events.size() == 3);
		CHECK(pipeline.VerifyAgainstFinalSettlement(events).mValid);
	}

	TEST_CASE("RejectedHitsCommitNoEffectAndDoNotChangeHealth")
	{
		CombatEventPipeline pipeline;
		CHECK(pipeline.RegisterTarget(1, 10));

		CombatResolution unknown_target = pipeline.ResolveDamage(sMakeRequest(2, 1));
		CHECK(unknown_target.mStatus == ECombatResolutionStatus::InvalidTarget);
		CHECK(unknown_target.mEvents.empty());
		CHECK(pipeline.DrainEvents().empty());

		CombatDamageRequest zero_damage = sMakeRequest(1, 0);
		CombatResolution zero = pipeline.ResolveDamage(zero_damage);
		CHECK(zero.mStatus == ECombatResolutionStatus::InvalidDamage);
		CHECK(zero.mEvents.empty());

		CombatDamageRequest negative_damage = sMakeRequest(1, -10);
		CombatResolution negative = pipeline.ResolveDamage(negative_damage);
		CHECK(negative.mStatus == ECombatResolutionStatus::InvalidDamage);
		CHECK(negative.mEvents.empty());
		CHECK(pipeline.GetPendingEventCount() == 0);

		CombatResolution lethal = pipeline.ResolveDamage(sMakeRequest(1, 10));
		CHECK(lethal.mStatus == ECombatResolutionStatus::Accepted);
		Array<CombatEvent> committed = pipeline.DrainEvents();
		CHECK(committed.size() == 3);

		CombatResolution after_death = pipeline.ResolveDamage(sMakeRequest(1, 1));
		CHECK(after_death.mStatus == ECombatResolutionStatus::TargetDead);
		CHECK(after_death.mEvents.empty());
		CHECK(pipeline.GetPendingEventCount() == 0);
		CHECK(pipeline.DrainEvents().empty());

		CombatTargetState state;
		CHECK(pipeline.GetTargetState(1, state));
		CHECK(state.mHealth == 0);
		CHECK(!state.mAlive);
		CHECK(state.mRevision == 1);

		CombatPipelineStats stats = pipeline.GetStats();
		CHECK(stats.mAcceptedResolutions == 1);
		CHECK(stats.mRejectedRequests == 4);
		CHECK(stats.mEmittedEvents == 3);
	}

	TEST_CASE("SequentialSettlementChainMatchesFinalState")
	{
		CombatEventPipeline pipeline;
		CHECK(pipeline.RegisterTarget(7, 20));

		const int64 damages[] = { 5, 7, 8 };
		for (int64 damage : damages)
			CHECK(pipeline.ResolveDamage(sMakeRequest(7, damage)).mStatus == ECombatResolutionStatus::Accepted);

		Array<CombatEvent> events = pipeline.DrainEvents();
		CHECK(events.size() == 7);

		for (uint32 i = 0; i < events.size(); ++i)
			CHECK(events[i].mGlobalSequence == uint64(i + 1));

		CombatOrderReport report = CombatEventPipeline::VerifyEventSequence(events);
		CHECK(report.mValid);
		CHECK(report.mResolutionCount == 3);
		CHECK(pipeline.VerifyAgainstFinalSettlement(events).mValid);

		CHECK(events[0].mResolutionID == 1);
		CHECK(events[0].mAppliedDamage == 5);
		CHECK(events[0].mHealthBefore == 20);
		CHECK(events[0].mHealthAfter == 15);
		CHECK(events[2].mResolutionID == 2);
		CHECK(events[2].mAppliedDamage == 7);
		CHECK(events[2].mHealthBefore == 15);
		CHECK(events[2].mHealthAfter == 8);
		CHECK(events[4].mResolutionID == 3);
		CHECK(events[4].mKind == ECombatEventKind::DamageNumber);
		CHECK(events[4].mHealthBefore == 8);
		CHECK(events[4].mHealthAfter == 0);
		CHECK(events[5].mKind == ECombatEventKind::Death);
		CHECK(events[6].mKind == ECombatEventKind::HitEffect);

		CombatTargetState final_state;
		CHECK(pipeline.GetTargetState(7, final_state));
		CHECK(final_state.mHealth == 0);
		CHECK(!final_state.mAlive);
		CHECK(final_state.mRevision == 3);
	}

	TEST_CASE("FIFOQueueProcessesConcurrentIngestionInOrder")
	{
		CombatEventPipeline pipeline;
		constexpr uint32 count = 128;
		constexpr int64 initial_health = 1000000;
		CHECK(pipeline.RegisterTarget(1, initial_health));

		for (uint32 i = 1; i <= count; ++i)
		{
			CombatDamageRequest request = sMakeRequest(1, static_cast<int64>(i));
			CHECK(pipeline.EnqueueDamageRequest(request) == uint64(i));
		}

		CHECK(pipeline.GetPendingRequestCount() == count);
		CHECK(pipeline.ProcessPendingRequests() == count);
		CHECK(pipeline.GetPendingRequestCount() == 0);

		Array<CombatEvent> events = pipeline.DrainEvents();
		CHECK(events.size() == count * 2);
		CHECK(CombatEventPipeline::VerifyEventSequence(events).mValid);
		CHECK(pipeline.VerifyAgainstFinalSettlement(events).mValid);

		for (uint32 i = 0; i < count; ++i)
		{
			const CombatEvent &damage_event = events[i * 2];
			const CombatEvent &effect_event = events[i * 2 + 1];
			CHECK(damage_event.mKind == ECombatEventKind::DamageNumber);
			CHECK(damage_event.mTriggerSequence == uint64(i + 1));
			CHECK(damage_event.mRequestedDamage == static_cast<int64>(i + 1));
			CHECK(effect_event.mKind == ECombatEventKind::HitEffect);
			CHECK(damage_event.mResolutionID == effect_event.mResolutionID);
		}

		CombatTargetState state;
		CHECK(pipeline.GetTargetState(1, state));
		constexpr int64 sum_damage = static_cast<int64>(count) * (count + 1) / 2;
		CHECK(state.mHealth == initial_health - sum_damage);
		CHECK(state.mAlive);
		CHECK(state.mRevision == count);
	}

	TEST_CASE("ConcurrentProducersKeepQueueOrder")
	{
		CombatEventPipeline pipeline;
		constexpr uint32 thread_count = 8;
		constexpr uint32 requests_per_thread = 200;
		constexpr uint32 total = thread_count * requests_per_thread;
		CHECK(pipeline.RegisterTarget(1, 1000000));

		std::atomic<bool> start { false };
		std::vector<std::thread> workers;
		workers.reserve(thread_count);
		for (uint32 thread_index = 0; thread_index < thread_count; ++thread_index)
		{
			workers.emplace_back([&, thread_index]()
			{
				while (!start.load(std::memory_order_acquire))
					std::this_thread::yield();

				for (uint32 i = 0; i < requests_per_thread; ++i)
				{
					CombatDamageRequest request = sMakeRequest(1, 1);
					request.mSourceID = 2000 + thread_index;
					pipeline.EnqueueDamageRequest(request);
				}
			});
		}

		start.store(true, std::memory_order_release);
		for (std::thread &worker : workers)
			worker.join();

		CHECK(pipeline.GetPendingRequestCount() == total);
		CHECK(pipeline.ProcessPendingRequests() == total);

		Array<CombatEvent> events = pipeline.DrainEvents();
		CHECK(events.size() == total * 2);
		CombatOrderReport report = CombatEventPipeline::VerifyEventSequence(events);
		CHECK(report.mValid);
		CHECK(report.mResolutionCount == total);
		CHECK(pipeline.VerifyAgainstFinalSettlement(events).mValid);

		for (uint32 i = 0; i < total; ++i)
		{
			const CombatEvent &damage_event = events[i * 2];
			CHECK(damage_event.mTriggerSequence == uint64(i + 1));
			CHECK(damage_event.mGlobalSequence == uint64(i * 2 + 1));
			CHECK(events[i * 2 + 1].mGlobalSequence == uint64(i * 2 + 2));
		}

		CombatTargetState state;
		CHECK(pipeline.GetTargetState(1, state));
		CHECK(state.mHealth == 1000000 - total);
		CHECK(state.mRevision == total);
	}

	TEST_CASE("ConcurrentDirectHitsDoNotInterleaveResolutionGroups")
	{
		CombatEventPipeline pipeline;
		constexpr uint32 thread_count = 12;
		constexpr uint32 requests_per_thread = 250;
		constexpr uint32 total = thread_count * requests_per_thread;
		CHECK(pipeline.RegisterTarget(1, 100000));

		std::atomic<bool> start { false };
		std::vector<std::thread> workers;
		workers.reserve(thread_count);
		for (uint32 thread_index = 0; thread_index < thread_count; ++thread_index)
		{
			workers.emplace_back([&]()
			{
				while (!start.load(std::memory_order_acquire))
					std::this_thread::yield();

				for (uint32 i = 0; i < requests_per_thread; ++i)
				{
					CombatDamageRequest request = sMakeRequest(1, 1);
					pipeline.ResolveDamage(request);
				}
			});
		}

		start.store(true, std::memory_order_release);
		for (std::thread &worker : workers)
			worker.join();

		CombatPipelineStats stats = pipeline.GetStats();
		CHECK(stats.mAcceptedResolutions == total);
		CHECK(stats.mRejectedRequests == 0);
		CHECK(stats.mEmittedEvents == total * 2);

		Array<CombatEvent> events = pipeline.DrainEvents();
		CHECK(events.size() == total * 2);
		CHECK(CombatEventPipeline::VerifyEventSequence(events).mValid);
		CHECK(pipeline.VerifyAgainstFinalSettlement(events).mValid);

		for (uint32 i = 0; i < total; ++i)
		{
			const CombatEvent &damage_event = events[i * 2];
			const CombatEvent &effect_event = events[i * 2 + 1];
			CHECK(damage_event.mKind == ECombatEventKind::DamageNumber);
			CHECK(effect_event.mKind == ECombatEventKind::HitEffect);
			CHECK(damage_event.mResolutionID == effect_event.mResolutionID);
			CHECK(damage_event.mGlobalSequence == uint64(i * 2 + 1));
			CHECK(effect_event.mGlobalSequence == uint64(i * 2 + 2));
			if (i > 0)
				CHECK(damage_event.mResolutionID > events[(i - 1) * 2].mResolutionID);
		}

		CombatTargetState state;
		CHECK(pipeline.GetTargetState(1, state));
		CHECK(state.mHealth == 100000 - total);
		CHECK(state.mAlive);
		CHECK(state.mRevision == total);
	}

	TEST_CASE("ConcurrentLethalHitsCommitExactlyOneDeath")
	{
		CombatEventPipeline pipeline;
		constexpr uint32 thread_count = 16;
		constexpr uint32 requests_per_thread = 100;
		constexpr uint32 total = thread_count * requests_per_thread;
		CHECK(pipeline.RegisterTarget(1, 1));

		std::atomic<bool> start { false };
		std::vector<std::thread> workers;
		workers.reserve(thread_count);
		for (uint32 i = 0; i < thread_count; ++i)
		{
			workers.emplace_back([&]()
			{
				while (!start.load(std::memory_order_acquire))
					std::this_thread::yield();

				for (uint32 i = 0; i < requests_per_thread; ++i)
					pipeline.ResolveDamage(sMakeRequest(1, 1));
			});
		}

		start.store(true, std::memory_order_release);
		for (std::thread &worker : workers)
			worker.join();

		CombatPipelineStats stats = pipeline.GetStats();
		CHECK(stats.mAcceptedResolutions == 1);
		CHECK(stats.mRejectedRequests == total - 1);
		CHECK(stats.mEmittedEvents == 3);

		CombatTargetState state;
		CHECK(pipeline.GetTargetState(1, state));
		CHECK(state.mHealth == 0);
		CHECK(!state.mAlive);
		CHECK(state.mRevision == 1);

		Array<CombatEvent> events = pipeline.DrainEvents();
		CHECK(events.size() == 3);
		CHECK(events[0].mKind == ECombatEventKind::DamageNumber);
		CHECK(events[1].mKind == ECombatEventKind::Death);
		CHECK(events[2].mKind == ECombatEventKind::HitEffect);
		CHECK(CombatEventPipeline::VerifyEventSequence(events).mValid);
		CHECK(pipeline.VerifyAgainstFinalSettlement(events).mValid);
	}

	TEST_CASE("ConcurrentHitsToDifferentTargetsStayIndependent")
	{
		CombatEventPipeline pipeline;
		constexpr uint32 target_count = 64;
		for (uint64 target_id = 1; target_id <= target_count; ++target_id)
			CHECK(pipeline.RegisterTarget(target_id, 1));

		std::vector<std::thread> workers;
		workers.reserve(target_count);
		for (uint64 target_id = 1; target_id <= target_count; ++target_id)
		{
			workers.emplace_back([&, target_id]()
			{
				pipeline.ResolveDamage(sMakeRequest(target_id, 1));
			});
		}

		for (std::thread &worker : workers)
			worker.join();

		Array<CombatEvent> events = pipeline.DrainEvents();
		CHECK(events.size() == target_count * 3);
		CHECK(CombatEventPipeline::VerifyEventSequence(events).mValid);
		CHECK(pipeline.VerifyAgainstFinalSettlement(events).mValid);

		for (uint64 target_id = 1; target_id <= target_count; ++target_id)
		{
			CombatTargetState state;
			CHECK(pipeline.GetTargetState(target_id, state));
			CHECK(state.mHealth == 0);
			CHECK(!state.mAlive);
			CHECK(state.mRevision == 1);
		}
	}

	TEST_CASE("OrderValidatorDetectsTamperedAndImpossibleSequences")
	{
		CombatEventPipeline pipeline;
		CHECK(pipeline.RegisterTarget(1, 10));
		CombatResolution lethal = pipeline.ResolveDamage(sMakeRequest(1, 10));
		CHECK(lethal.mStatus == ECombatResolutionStatus::Accepted);
		Array<CombatEvent> valid = pipeline.DrainEvents();
		CHECK(CombatEventPipeline::VerifyEventSequence(valid).mValid);

		Array<CombatEvent> reordered = valid;
		std::swap(reordered[0], reordered[2]);
		CombatOrderReport reordered_report = CombatEventPipeline::VerifyEventSequence(reordered);
		CHECK(!reordered_report.mValid);
		CHECK(reordered_report.mViolation != ECombatOrderViolation::None);

		Array<CombatEvent> impossible;
		CombatEvent damage;
		damage.mGlobalSequence = 1;
		damage.mResolutionID = 99;
		damage.mTargetID = 1;
		damage.mSourceID = 1001;
		damage.mKind = ECombatEventKind::DamageNumber;
		damage.mLogicalOrder = 0;
		damage.mRequestedDamage = 1;
		damage.mAppliedDamage = 1;
		damage.mHealthBefore = 2;
		damage.mHealthAfter = 1;
		damage.mMaxHealth = 10;
		damage.mAliveAfter = true;
		damage.mTargetRevision = 1;
		impossible.push_back(damage);

		CombatEvent death = damage;
		death.mGlobalSequence = 2;
		death.mKind = ECombatEventKind::Death;
		death.mLogicalOrder = 1;
		impossible.push_back(death);

		CombatOrderReport impossible_report = CombatEventPipeline::VerifyEventSequence(impossible);
		CHECK(!impossible_report.mValid);
		CHECK(impossible_report.mViolation == ECombatOrderViolation::DeathWithoutLethalDamage);
		CHECK(impossible_report.mFirstBadGlobalSequence == 2);
	}
}
