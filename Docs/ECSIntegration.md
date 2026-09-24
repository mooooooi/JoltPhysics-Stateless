# ECS-owned simulation state (native-side integration)

This fork separates **simulation state** from the `PhysicsSystem` that executes an update. The default `PhysicsSystem()` API remains available. For an ECS integration, keep a `PhysicsWorldState` in an address-stable ECS world resource and construct `PhysicsSystem(state)` to simulate it. No per-tick body/contact import or export is performed.

**Scope:** This is a native-side ownership boundary, not a generic, bitwise-copyable ECS snapshot implementation. `PhysicsWorldState` contains C++ objects with references, atomics, allocation metadata and pointers; **never `memcpy`/move/copy it**. The ECS must own any snapshot, rollback and entity mapping policies. Jolt's old `SaveState/RestoreState` APIs are retained for compatibility and test diagnostics but are not used on the new hot path.

## What lives where

| Externally held `PhysicsWorldState` | Solver-local `PhysicsSystem` |
| --- | --- |
| Body slots, ID generations, active-body membership; rigid/soft `Body` and `MotionProperties` objects | Body locks, broadphase tree and query interfaces |
| Both contact caches, their swap index and warm-start impulses | Contact constraint working set and update context |
| Constraint registry and each constraint object's runtime state | Constraint manager locks, island builder / splitter |
| Physics settings, gravity and previous substep duration | Step listeners, callback/filter bindings, job scratch |

`BodyManager::State`, `ContactConstraintManager::State` and `ConstraintManager::State` are separate non-copyable data resources within `PhysicsWorldState`; their managers in `PhysicsSystem` borrow them. An optional `BodyStorage` lets the ECS supply stable storage for rigid and soft body objects. Allocation/free is called only on create/destroy, **not** while solving. The `Body` constructors/destructors (including the embedded soft-body shape and `RefConst<Shape>`) still execute normally.

```cpp
// Sketch: see UnitTests/Physics/PhysicsWorldStateTests.cpp for a runnable example.
struct ECSPhysicsResource
{
    MyBodyStorage body_pool;           // Implements JPH::BodyStorage. Outlives state.
    MyLayerInterface layers;           // Outlives state and each solver.
    MyBroadphaseFilter broadphase_filter;
    MyObjectFilter object_filter;
    JPH::PhysicsWorldState state;      // Stable address; do not copy/move.
    std::unique_ptr<JPH::PhysicsSystem> solver;

    void Attach()
    {
        solver = std::make_unique<JPH::PhysicsSystem>(state);
        solver->Init(max_bodies, num_mutexes, max_pairs, max_contacts,
                     layers, broadphase_filter, object_filter);
        // Rebind ECS-owned listeners, shape filters, step listeners and collision callbacks.
    }
};

// Call `resource.state.SetBodyStorage(&resource.body_pool)` BEFORE the first Attach().
// Ensure destruction order is: solver -> state -> body_pool / layers.
```

1. ECS applies an ordered command buffer (including structural creation/removal using stable `BodyID`s). Use `BodyInterface::CreateBodyWithID` for ECS-controlled IDs and `CreateBody`/`AddBody`/`RemoveBody`/`DestroyBody` for normal operations.
2. Call `PhysicsSystem::Update` as before. Simulation writes directly to externally owned bodies, constraints, contact buffers and global state. No extra synchronization is performed per frame.
3. ECS handles its own snapshot/replay policy. A snapshot adapter must account for **all** simulation-affecting state: body configuration and runtime data (including sleep/force/torque), stable IDs and membership, contact history, constraint configuration and impulses, gravity/settings/previous substep duration, soft-body variable-length data, and game inputs. Snapshot storage and copying are **not** implemented in Jolt.
4. After an ECS **bulk in-place restore** of externally held state (with objects/ID membership reconciled at their stable addresses), stop concurrent queries, updates and writers and call `solver->RebuildDerivedState()`. It recomputes bounds/active-body indices, rebuilds the broadphase and reconnects query/body interfaces. Reattaching a new solver calls this automatically. Do **not** call it every tick: it is a full-tree rebuild. It does not create/destroy bodies or constraints, restore the contact buffer, or issue activation callbacks.

To pause/dispose a solver: `solver.reset()`. The bodies, constraints, contacts and world parameters remain in `state`. A subsequent `Attach()` reuses them. **Only one solver may be attached to a given state at a time**, and the layer interface, capacities and body storage must remain compatible. Callbacks and filters are solver inputs: reinstall the same ECS-provided callback configuration after each attachment; otherwise identical world data can produce different outcomes. If callback ordering affects game logic, collect and sort events before ECS consumes them.

## Lifetime and snapshot caveats

- `PhysicsWorldState` is not cloneable. A generic ECS `memcpy` snapshot of `Body`, `MotionProperties`, caches or constraints would corrupt ownership or atomics. Use your ECS's nontrivial-component snapshot mechanism and stable storage; the concrete adapter depends on your ECS. Bodies not yet registered with the world are the caller's responsibility, as in the original Jolt API.
- An external snapshot must restore **structure** as well as numerical state. `RebuildDerivedState()` cannot resurrect bodies/constraints, fix dangling shape pointers, or repair a contact cache whose body IDs no longer match. Keep shape assets and callback implementations alive as long as they are referenced.
- `CharacterVirtual`, external vehicle/controller state, and other objects not owned by `PhysicsWorldState` still require ECS ownership and their own restore policy. Embedded soft-body vertex/constraint arrays likewise need component-aware handling.
- Determinism requires the same input ordering, settings, filters/callbacks and build configuration; follow [Deterministic Simulation](Architecture.md#deterministic-simulation). Broadphase queries and multithreaded listener ordering are not deterministic input sources. Tests compare representative worlds across reattachment and derived-cache rebuild, **not** a proof of bitwise equivalence for every possible ECS snapshot implementation.
- The new binding performs no per-step serialization, but this fork does **not** make a measured performance claim. Benchmark your ECS allocator, snapshot policy and representative workloads separately.

## Validation

`UnitTests/Physics/PhysicsWorldStateTests.cpp` verifies solver reattachment with cached contacts, constraint impulses and CCD; variable-step replay from an ECS-held paused world; body/broadphase resynchronization; BodyID reuse; and externally allocated rigid/soft body destruction. The original physics tests and legacy `SaveState/RestoreState` tests still run against the default API. Tested here with MSVC x64 Debug full suite, Release targeted tests, and `DOUBLE_PRECISION=ON` targeted tests.
