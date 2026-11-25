// package cooking provides optional cold collision-asset preparation.
// it owns no scheduler and never mutates a live physics world while cooking
package cooking

import memory "entasis:memory"

import "core:mem"
import physics "entasis:physics"

Cooking_Context_State :: enum u8
{
	Uninitialized,
	Ready,
	Disposed,
}

// Cooking_Context is caller owned and must remain at a stable address while any
// cooked asset references it. one ctx may be used by one worker at a time
Cooking_Context :: struct
{
	pool:        memory.Buffer_Pool,
	live_assets: int,
	state:       Cooking_Context_State,
}

Cooked_Asset_State :: enum u8
{
	Empty,
	Ready,
	Disposed,
}

cooking_status :: proc "contextless" (status: memory.Memory_Status) -> physics.Status
{
	switch status
	{
		case .Ok:
		return .Ok;
		case .Pool_Disposed:
		return .Disposed;
		case .Capacity_Missing, .Out_Of_Memory, .Overflow:
		return .Capacity_Missing;
		case .Invalid_Count, .Invalid_Alignment, .Invalid_Power, .Invalid_Buffer:
		return .Invalid_Argument;
	}
	return .Invalid_Argument;
}

// cooking_context_init initializes one worker-owned cooking pool
cooking_context_init :: proc (
	ctx: ^Cooking_Context,
	minimum_block_size: int = 131072,
	expected_resource_count: int = 16,
) -> physics.Status
{
	if ctx == nil || ctx.state != .Uninitialized
	{
		return .Invalid_Argument;
	}
	status := memory.buffer_pool_initialize(
		&ctx.pool, minimum_block_size, expected_resource_count,
	);
	if status != .Ok
	{
		return cooking_status(status);
	}
	ctx.state = .Ready;
	return .Ok;
}

// full ownership includes pool metadata, geometry and temporary cooking buffers
cooking_context_init_with_allocator :: proc (
	ctx: ^Cooking_Context, allocator: mem.Allocator,
	minimum_block_size: int = 131072, expected_resource_count: int = 16,
) -> physics.Status
{
	if ctx == nil || ctx.state != .Uninitialized
	{
		return .Invalid_Argument;
	}
	status: memory.Memory_Status = memory.buffer_pool_initialize_with_allocator(
		&ctx.pool, allocator, minimum_block_size, expected_resource_count,
	);
	if status != .Ok
	{
		return cooking_status(status);
	}
	ctx.state = .Ready;
	return .Ok;
}

// cooking_context_clear releases native blocks while retaining pool metadata.
// all assets must be destroyed first
cooking_context_clear :: proc (ctx: ^Cooking_Context) -> physics.Status
{
	if ctx == nil || ctx.state != .Ready
	{
		return .Disposed;
	}
	if ctx.live_assets != 0
	{
		return .Shape_In_Use;
	}
	return cooking_status(memory.buffer_pool_clear(&ctx.pool));
}

// cooking_context_destroy destroys an idle ctx. all assets must be destroyed first
cooking_context_destroy :: proc (ctx: ^Cooking_Context) -> physics.Status
{
	if ctx == nil || ctx.state != .Ready
	{
		return .Disposed;
	}
	if ctx.live_assets != 0
	{
		return .Shape_In_Use;
	}
	status := cooking_status(memory.buffer_pool_dispose(&ctx.pool));
	if status == .Ok
	{
		ctx^ = {state=.Disposed};
	}
	return status;
}
