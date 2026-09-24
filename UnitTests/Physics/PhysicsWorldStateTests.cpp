// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#include "UnitTestFramework.h"
#include "Layers.h"
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/Memory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/PhysicsWorldState.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/Physics/StateRecorderImpl.h>

JPH_SUPPRESS_WARNINGS_STD_BEGIN
#include <memory>
JPH_SUPPRESS_WARNINGS_STD_END

TEST_SUITE("PhysicsWorldStateTests")
{
	// Example backing allocator for ECS body components: Jolt constructs/destroys them in
	// external stable memory. No per-step conversion of bodies or motion properties occurs.
	struct ECSBodyPool final : BodyStorage
	{
		void *Allocate(size_t inSize, size_t inAlignment) override
		{
			++mNumAllocations;
			void *memory = AlignedAllocate(inSize, inAlignment);
			CHECK(memory != nullptr);
			CHECK((uintptr_t(memory) & (inAlignment - 1)) == 0);
			return memory;
		}

		void Free(void *inAddress, size_t, size_t) override
		{
			++mNumFrees;
			AlignedFree(inAddress);
		}

		uint mNumAllocations = 0;
		uint mNumFrees = 0;
	};

	struct ECSWorld
	{
		ECSBodyPool mPool; // Must outlive the state and its body destructors.
		BPLayerInterfaceImpl mLayers;
		ObjectVsBroadPhaseLayerFilterImpl mBroadPhaseFilter;
		ObjectLayerPairFilterImpl mObjectFilter;
		PhysicsWorldState mState;
		std::unique_ptr<PhysicsSystem> mSolver;
		TempAllocatorImpl mTempAllocator { 4 * 1024 * 1024 };
		JobSystemSingleThreaded mJobs { cMaxPhysicsJobs };

		ECSWorld()
		{
			mState.SetBodyStorage(&mPool);
			Attach();
		}

		void Attach()
		{
			mSolver.reset(new PhysicsSystem(mState));
			mSolver->Init(64, 2, 512, 128, mLayers, mBroadPhaseFilter, mObjectFilter);
		}

		void Step(float inDeltaTime = 1.0f / 60.0f)
		{
			CHECK(mSolver->Update(inDeltaTime, 1, &mTempAllocator, &mJobs) == EPhysicsUpdateError::None);
			CHECK(mTempAllocator.IsEmpty());
		}
	};

	struct Scene
	{
		BodyID mFloor;
		BodyID mLower;
		BodyID mUpper;
		BodyID mCCD;
	};

	static Scene CreateScene(ECSWorld &ioWorld)
	{
		BodyInterface &bi = ioWorld.mSolver->GetBodyInterface();
		Scene scene;
		scene.mFloor = bi.CreateAndAddBody(BodyCreationSettings(new BoxShape(Vec3(10, 1, 10)), RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, Layers::NON_MOVING), EActivation::DontActivate);
		scene.mLower = bi.CreateAndAddBody(BodyCreationSettings(new SphereShape(0.5f), RVec3(0, 0.55f, 0), Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING), EActivation::Activate);
		scene.mUpper = bi.CreateAndAddBody(BodyCreationSettings(new SphereShape(0.5f), RVec3(0, 1.7f, 0), Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING), EActivation::Activate);
		scene.mCCD = bi.CreateAndAddBody(BodyCreationSettings(new SphereShape(0.25f), RVec3(2, 5, 0), Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING), EActivation::Activate);
		bi.SetMotionQuality(scene.mCCD, EMotionQuality::LinearCast);

		DistanceConstraintSettings settings;
		settings.mPoint1 = RVec3(0, 0.55f, 0);
		settings.mPoint2 = RVec3(0, 1.7f, 0);
		settings.mMinDistance = 1.1f;
		settings.mMaxDistance = 1.1f;
		ioWorld.mSolver->AddConstraint(bi.CreateConstraint(&settings, scene.mLower, scene.mUpper));
		return scene;
	}

	static void CompareStates(ECSWorld &ioBaseline, ECSWorld &ioReattached)
	{
		// Only used as a deterministic diagnostic. The test does not implement snapshots in Jolt.
		StateRecorderImpl a, b;
		ioBaseline.mSolver->SaveState(a);
		ioReattached.mSolver->SaveState(b);
		CHECK(a.IsEqual(b));
	}

	TEST_CASE("ExternalStateSurvivesSolverAndBroadphaseRebuild")
	{
		ECSWorld baseline, recreated;
		Scene ids = CreateScene(baseline);
		Scene other_ids = CreateScene(recreated);
		CHECK(ids.mFloor == other_ids.mFloor);
		CHECK(ids.mLower == other_ids.mLower);
		CHECK(ids.mUpper == other_ids.mUpper);
		CHECK(ids.mCCD == other_ids.mCCD);

		for (int frame = 0; frame < 110; ++frame)
		{
			baseline.Step();
			recreated.Step();
			if (frame == 65)
			{
				// No state recorder or ECS -> Jolt import/export: the world state is the
				// direct simulation storage, including contact cache and warm-start impulses.
				const Body *body = recreated.mState.GetBodyState().TryGetBody(ids.mLower);
				CHECK(body != nullptr);
				RVec3 position = body->GetCenterOfMassPosition();
				recreated.mSolver.reset();
				CHECK(recreated.mState.GetBodyState().TryGetBody(ids.mLower)->GetCenterOfMassPosition() == position);
				CHECK(recreated.mState.GetPreviousStepDeltaTime() == 1.0f / 60.0f);
				recreated.Attach();
				CHECK(recreated.mState.GetBodyState().TryGetBody(ids.mLower) == body);
				CHECK(recreated.mSolver->GetBodyInterface().IsAdded(ids.mLower));
			}
			if (frame == 90)
			{
				// Also exercise an ECS bulk-restore notification without changing the
				// logical state. Rebuilding caches must not change the next step.
				recreated.mSolver->RebuildDerivedState();
			}
			CompareStates(baseline, recreated);
		}
		CHECK(baseline.mSolver->WereBodiesInContact(ids.mFloor, ids.mLower) == recreated.mSolver->WereBodiesInContact(ids.mFloor, ids.mLower));
		CHECK(baseline.mSolver->GetNumActiveBodies(EBodyType::RigidBody) == recreated.mSolver->GetNumActiveBodies(EBodyType::RigidBody));
	}

	TEST_CASE("PausedECSWorldRebindsAndReplaysVariableDeltaTime")
	{
		ECSWorld uninterrupted, paused;
		Scene ids = CreateScene(uninterrupted);
		CreateScene(paused);

		// The ECS retains one version of the entire world state while another world
		// advances. This tests replay after reattachment without delegating a snapshot
		// or an import/export step to the native solver.
		for (int frame = 0; frame < 40; ++frame)
		{
			float dt = frame % 3 == 0? 1.0f / 30.0f : 1.0f / 60.0f;
			uninterrupted.Step(dt);
			paused.Step(dt);
		}
		CompareStates(uninterrupted, paused);
		paused.mSolver.reset();
		CHECK(paused.mState.GetBodyState().GetNumBodies() == 4);
		CHECK(paused.mState.GetPreviousStepDeltaTime() > 0.0f);

		for (int frame = 40; frame < 100; ++frame)
		{
			if (frame == 57)
			{
				BodyLockWrite lock(uninterrupted.mSolver->GetBodyLockInterface(), ids.mLower);
				lock.GetBody().SetFriction(0.75f);
			}
			uninterrupted.Step(frame % 3 == 0? 1.0f / 30.0f : 1.0f / 60.0f);
		}

		paused.Attach();
		for (int frame = 40; frame < 100; ++frame)
		{
			if (frame == 57)
			{
				BodyLockWrite lock(paused.mSolver->GetBodyLockInterface(), ids.mLower);
				lock.GetBody().SetFriction(0.75f);
			}
			paused.Step(frame % 3 == 0? 1.0f / 30.0f : 1.0f / 60.0f);
		}
		CompareStates(uninterrupted, paused);
		CHECK(uninterrupted.mState.GetBodyState().TryGetBody(ids.mLower)->GetFriction() == paused.mState.GetBodyState().TryGetBody(ids.mLower)->GetFriction());
	}

	TEST_CASE("RebuildDerivedStateAfterDirectBodyChange")
	{
		ECSWorld world;
		BodyInterface &bi = world.mSolver->GetBodyInterface();
		Body *body = bi.CreateBody(BodyCreationSettings(new BoxShape(Vec3::sOne()), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, Layers::NON_MOVING));
		CHECK(body != nullptr);
		if (body == nullptr)
			return;
		BodyID id = body->GetID();
		bi.AddBody(id, EActivation::DontActivate);

		// Simulate an ECS importing component values directly into stable body memory,
		// bypassing BodyInterface's broadphase notification.
		body->SetPositionAndRotationInternal(RVec3(10, 0, 0), Quat::sIdentity());
		world.mSolver->RebuildDerivedState();

		AllHitCollisionCollector<RayCastBodyCollector> collector;
		world.mSolver->GetBroadPhaseQuery().CastRay({ Vec3(0, 2, 0), Vec3(0, -4, 0) }, collector, BroadPhaseLayerFilter(), ObjectLayerFilter());
		CHECK(collector.mHits.empty());
		collector.Reset();
		world.mSolver->GetBroadPhaseQuery().CastRay({ Vec3(10, 2, 0), Vec3(0, -4, 0) }, collector, BroadPhaseLayerFilter(), ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		if (collector.mHits.size() == 1)
			CHECK(collector.mHits[0].mBodyID == id);
	}

	TEST_CASE("ExternalBodyStorageAndStructuralChanges")
	{
		ECSBodyPool pool;
		{
			BPLayerInterfaceImpl layers;
			ObjectVsBroadPhaseLayerFilterImpl broadphase_filter;
			ObjectLayerPairFilterImpl object_filter;
			PhysicsWorldState state;
			state.SetBodyStorage(&pool);
			BodyID original;
			{
				PhysicsSystem solver(state);
				solver.Init(16, 2, 32, 16, layers, broadphase_filter, object_filter);
				BodyInterface &bi = solver.GetBodyInterface();
				original = bi.CreateAndAddBody(BodyCreationSettings(new SphereShape(0.5f), RVec3(0, 2, 0), Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING), EActivation::Activate);
				CHECK(pool.mNumAllocations == 1);
				CHECK(solver.GetBodyInterface().IsAdded(original));
			}
			// The ECS state outlives a particular solver; the body still owns its shape.
			CHECK(pool.mNumFrees == 0);
			{
				PhysicsSystem solver(state);
				solver.Init(16, 2, 32, 16, layers, broadphase_filter, object_filter);
				BodyInterface &bi = solver.GetBodyInterface();
				CHECK(bi.IsAdded(original));
				bi.RemoveBody(original);
				bi.DestroyBody(original);
				CHECK(pool.mNumFrees == 1);
				BodyID replacement = bi.CreateAndAddBody(BodyCreationSettings(new SphereShape(0.25f), RVec3(1, 1, 0), Quat::sIdentity(), EMotionType::Static, Layers::NON_MOVING), EActivation::DontActivate);
				CHECK(replacement.GetIndex() == original.GetIndex());
				CHECK(replacement != original);

				// SoftBodyWithMotionPropertiesAndShape has an embedded, reference-counted
				// shape. Its custom-storage destruction must follow the native destructor path.
				SoftBodyCreationSettings sb(SoftBodySharedSettings::sCreateCube(2, 0.2f), RVec3(3, 2, 0), Quat::sIdentity(), Layers::MOVING);
				BodyID soft = bi.CreateAndAddSoftBody(sb, EActivation::Activate);
				CHECK(state.GetBodyState().TryGetBody(soft)->IsSoftBody());
			}
			CHECK(pool.mNumAllocations == 3);
			CHECK(pool.mNumFrees == 1);
		}
		CHECK(pool.mNumFrees == pool.mNumAllocations);
	}
}
