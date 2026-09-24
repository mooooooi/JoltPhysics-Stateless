// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

JPH_NAMESPACE_BEGIN

/// Optional allocation backend for bodies owned by an external world / ECS.
/// Called only on creation/destruction, never in the solver's hot path. Return memory of the
/// requested size and alignment with a stable address; allocation failure is not supported.
/// The same storage must remain alive until the last body (including unregistered bodies) is freed.
class JPH_EXPORT BodyStorage
{
public:
	virtual						~BodyStorage() = default;
	virtual void *			Allocate(size_t inSize, size_t inAlignment) = 0;
	virtual void			Free(void *inAddress, size_t inSize, size_t inAlignment) = 0;
};

JPH_NAMESPACE_END
