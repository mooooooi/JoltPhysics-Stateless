// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Jolt/Physics/Body/BodyManager.h>
#include <Jolt/Physics/Constraints/ContactConstraintManager.h>
#include <Jolt/Physics/Constraints/ConstraintManager.h>
#include <Jolt/Physics/PhysicsSettings.h>

JPH_NAMESPACE_BEGIN

class PhysicsSystem;

/// Persistent state of one simulation. May be owned by an ECS world instead of PhysicsSystem.
///
/// Body and constraint objects, contact history, active body bookkeeping and the previous step's
/// delta time live here. PhysicsSystem holds only the broadphase, queries and transient solver data.
/// This is NOT a snapshot: it contains non-copyable objects, pointers, atomics and reference-counted
/// shapes. An ECS must implement its own component-aware snapshot/rollback for this state. Do not
/// memcpy it. A PhysicsWorldState can be bound to only one PhysicsSystem at a time and must outlive it.
class JPH_EXPORT PhysicsWorldState : public NonCopyable
{
public:
	JPH_OVERRIDE_NEW_DELETE

								PhysicsWorldState() = default;
								~PhysicsWorldState() { JPH_ASSERT(!mAttached, "Destroy the PhysicsSystem before its external state"); }

	/// Optional: use an ECS-owned, address-stable body pool. Set before the first PhysicsSystem::Init.
	/// Storage must remain alive until this state is destroyed (including after the system is detached).
	void						SetBodyStorage(BodyStorage *inStorage)
	{
		if (mInitialized)
		{
			JPH_ASSERT(false, "Body storage must be supplied before the first Init");
			return;
		}
		mBodyState.SetBodyStorage(inStorage);
	}

	/// The state is directly modified by PhysicsSystem::Update, without an import/export pass.
	/// These accessors are intended for advanced ECS integrations, not for modification during Update.
	const BodyManager::State &GetBodyState() const						{ return mBodyState; }
	const ContactConstraintManager::State &GetContactState() const				{ return mContactState; }
	const ConstraintManager::State &GetConstraintState() const				{ return mConstraintState; }
	const PhysicsSettings &	GetPhysicsSettings() const						{ return mPhysicsSettings; }
	Vec3						GetGravity() const								{ return mGravity; }
	float						GetPreviousStepDeltaTime() const					{ return mPreviousStepDeltaTime; }

private:
	friend class PhysicsSystem;

	PhysicsSettings				mPhysicsSettings;
	BodyManager::State			mBodyState;
	ContactConstraintManager::State mContactState;
	ConstraintManager::State	mConstraintState;
	Vec3						mGravity = Vec3(0, -9.81f, 0);
	float						mPreviousStepDeltaTime = 0.0f;

	// Attachment bookkeeping, not part of the physics state.
	bool						mInitialized = false;
	bool						mAttached = false;
	uint						mMaxBodies = 0;
	uint						mMaxBodyPairs = 0;
	uint						mMaxContactConstraints = 0;
};

JPH_NAMESPACE_END
