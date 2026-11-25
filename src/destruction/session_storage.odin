package destruction

import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

session_init :: proc (session: ^Session, description: Session_Description) -> Session_Status
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return .Invalid_Argument;
	}
	if session == nil || session.state != .Empty || description.world == nil || description.world^ == nil ||
		description.worker_count < 1 || description.worker_count > 32 || description.jobs_per_worker < 1 || description.bytes_per_worker == 0 ||
		(description.worker_count > 1 && (description.dispatcher == nil || description.dispatcher.boundary.worker_count != description.worker_count))
	{
		return .Invalid_Argument;
	}
	session.description = description;
	session.free_slot = -1;
	if memory.buffer_pool_initialize_with_allocator(&session.pool, description.allocator, 128) != .Ok
	{
		return .Capacity_Missing;
	}
	session.state = .Destroying;
	if cooking.cooking_context_init_with_allocator(&session.metadata, description.allocator, 128) != .Ok ||
		physics.body_property_init(&session.body_ids, 0, description.allocator) != .Ok
	{
		return .Capacity_Missing;
	}
	status: memory.Memory_Status;
	session.workers, status = memory.buffer_pool_take(&session.pool, Session_Worker, description.worker_count);
	if status != .Ok
	{
		return .Capacity_Missing;
	}
	for index: int = 0; index < description.worker_count; index += 1
	{
		worker: ^Session_Worker = &session.workers.memory[index];
		worker^ = {head=-1, tail=-1};
	}
	for index: int = 0; index < description.worker_count; index += 1
	{
		if fracture_worker_init(&session.workers.memory[index].fracture, description.allocator,
			description.jobs_per_worker, description.bytes_per_worker, 128) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	session.state = .Ready;
	return .Ok;
}

session_admit_pool_growth :: proc (
	session: ^Session, slots: []int, starting_bytes: u64, backing: ^memory.Backing_Budget,
) -> Session_Status
{
	growth: u64;
	status: memory.Memory_Status;
	growth, status = memory.buffer_pool_additional_backing_bytes(&session.pool, slots);
	if status != .Ok
	{
		return .Capacity_Missing;
	}
	required: u64 = memory.buffer_pool_total_allocated_byte_count(&session.pool)-starting_bytes+growth;
	if required > backing.available
	{
		backing.required = required;
		return .Capacity_Missing;
	}
	return .Ok;
}

session_admit_pool_resize :: proc (
	session: ^Session, buffer: memory.Buffer($T), target_count: int,
	starting_bytes: u64, backing: ^memory.Backing_Budget,
) -> Session_Status
{
	slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	if memory.buffer_pool_count_resize_slot(buffer, target_count, &slots) != .Ok
	{
		return .Capacity_Missing;
	}
	return session_admit_pool_growth(session, slots[:], starting_bytes, backing);
}

@(private)
Session_Pool_Budget :: struct
{
	starting_bytes: u64,
	backing: ^memory.Backing_Budget,
}

@(private)
session_pool_take :: proc (
	session: ^Session, $T: typeid, count: int, budget: Session_Pool_Budget,
) -> (memory.Buffer(T), memory.Memory_Status)
{
	if budget.backing != nil &&
		session_admit_pool_resize(session, memory.Buffer(T){}, count, budget.starting_bytes, budget.backing) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	return memory.buffer_pool_take(&session.pool, T, count);
}

// idle admission only. earlier successful growth remains usable on failure.
// backing reports allocator refusal and optionally limits new session pool blocks. published change views
// cannot move until their consumer acknowledges them
session_reserve :: proc (
	session: ^Session, objects, requests, body_slots: int, backing: ^memory.Backing_Budget = nil,
) -> Session_Status
{
	if session == nil || session.state != .Ready || session.change_count != 0 || session.cut.state != .Empty ||
		session.clear_state != .Idle
	{
		return .Busy;
	}
	if objects < 0 || requests < 0 || body_slots < 0
	{
		return .Invalid_Argument;
	}
	starting_bytes: u64;
	allocation: ^memory.Memory_Status;
	if backing != nil
	{
		starting_bytes = memory.buffer_pool_total_allocated_byte_count(&session.pool);
		allocation = &backing.allocation;
	}
	if session_identity_reserve(session, objects, starting_bytes, backing) != .Ok
	{
		return .Capacity_Missing;
	}
	for session.object_capacity < objects
	{
		count: int = SESSION_INITIAL_OBJECT_COUNT;
		if session.block_count > 0
		{
			previous: int = int(session.blocks[session.block_count - 1].length);
			if previous > int(max(i32)) / 2
			{
				return .Capacity_Missing;
			}
			count = previous * 2;
		}
		if session.block_count == len(session.blocks) || count > max(int) - session.object_capacity
		{
			return .Capacity_Missing;
		}
		block: memory.Buffer(Session_Object);
		if backing != nil && backing.available != max(u64) &&
			session_admit_pool_resize(session, block, count, starting_bytes, backing) != .Ok
		{
			return .Capacity_Missing;
		}
		status: memory.Memory_Status;
		block, status = memory.buffer_pool_take(&session.pool, Session_Object, count);
		if status != .Ok
		{
			memory.record_allocator_refusal(status, allocation);
			return .Capacity_Missing;
		}
		// the entire admitted span is initialized before it can be observed
		for index: int = 0; index < int(block.length); index += 1
		{
			block.memory[index] = {};
		}
		session.blocks[session.block_count] = block;
		session.block_count += 1;
		session.object_capacity += int(block.length);
	}
	if requests > int(session.queue.length)
	{
		if backing != nil && backing.available != max(u64) &&
			session_admit_pool_resize(session, session.queue, requests, starting_bytes, backing) != .Ok
		{
			return .Capacity_Missing;
		}
		status: memory.Memory_Status = memory.buffer_pool_resize_to_at_least(&session.pool, &session.queue, requests, session.queued);
		if status != .Ok
		{
			memory.record_allocator_refusal(status, allocation);
			return .Capacity_Missing;
		}
	}
	if requests > int(session.changes.length)
	{
		if backing != nil && backing.available != max(u64) &&
			session_admit_pool_resize(session, session.changes, requests, starting_bytes, backing) != .Ok
		{
			return .Capacity_Missing;
		}
		status: memory.Memory_Status = memory.buffer_pool_resize_to_at_least(&session.pool, &session.changes, requests, 0);
		if status != .Ok
		{
			memory.record_allocator_refusal(status, allocation);
			return .Capacity_Missing;
		}
	}
	if physics.body_property_ensure_capacity(&session.body_ids, body_slots, allocation) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

// the World adds all staged replacement bodies before removing the parent.
// include reusable native IDs and independently grown World occupancy
@(private)
session_material_body_routes :: proc (
	session: ^Session, additions: int, allocation: ^memory.Memory_Status = nil,
) -> Session_Status
{
	native, status := physics.world_borrow_simulation(session.description.world);
	if status != .Ok
	{
		return .Invalid_World;
	}
	ids := &native.bodies.handle_pool;
	peak: int = int(ids.next_index) + max(0, additions - ids.available_id_count);
	if peak > int(simulation.BODY_REFERENCE_INDEX_MASK) + 1 ||
		physics.body_property_ensure_capacity(&session.body_ids, peak, allocation) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

session_register :: proc (session: ^Session, registration: Session_Registration) -> (Fracture_Token, Session_Status)
{
	if session == nil || session.state != .Ready || session.change_count != 0
	{
		return {}, .Busy;
	}
	if registration.asset != nil
	{
		return session_register_compound(session, registration);
	}
	if registration.geometry == nil || cooking.cooked_hull_validate(registration.geometry) != .Ok ||
		u8(registration.ownership) > u8(Session_Ownership.Transferred)
	{
		return {}, .Invalid_Argument;
	}
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(session.description.world, registration.body);
	if status != .Ok || !(body.local_inertia.inverse_mass > 0) ||
		runtime_cut_source_matches(session.description.world, body.collidable.shape, &registration.geometry.hull) != .Present
	{
		return {}, .Invalid_Argument;
	}
	_, status = physics.body_property_get(&session.body_ids, registration.body);
	if status == .Ok
	{
		return {}, .Invalid_Argument;
	}
	if session.object_count == max(int) || session_reserve(session, session.object_count + 1, session.queued, int(registration.body.value) + 1) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	object: ^Session_Object = session_take_slot(session);
	defer
	{
		if object.state == .Reserved
		{
			if object.faces.memory != nil
			{
				_ = memory.buffer_pool_return(&session.pool, &object.faces);
			}
			session_return_slot(session, object);
		}
	}
	face_count: int = int(registration.geometry.hull.face_start_indices.length);
	if memory.buffer_pool_resize(&session.pool, &object.faces, face_count, 0) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	for index: int = 0; index < face_count; index += 1
	{
		object.faces.memory[index] = .Exterior;
	}
	token: Fracture_Token = {object=session.last_object_id + 1, generation=1, revision=1};
	if physics.body_property_set(&session.body_ids, registration.body, token) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	object.state = .Live;
	_ = session_publish_identity(session, object);
	object.body, object.original_shape = registration.body, body.collidable.shape;
	object.ownership, object.material = registration.ownership, registration.material;
	object.parent, object.next = -1, -1;
	object.children = {-1, -1};
	object.geometry = {hull=registration.geometry, mass=1 / body.local_inertia.inverse_mass,
		faces=object.faces.memory[:face_count], application=registration.application};
	if registration.ownership == .Transferred
	{
		// explicit ownership move. no borrower of the old wrapper may survive it
		object.owned_geometry = registration.geometry^;
		registration.geometry^ = {};
		object.geometry.hull = &object.owned_geometry;
	}
	return token, .Ok;
}

// release a result once both children have retired and change consumers have
// acknowledged their geometry borrows. empty reserved children own no material
session_release_result :: proc (session: ^Session, object: ^Session_Object) -> Session_Status
{
	if object.job.state != .Retained_Result
	{
		return .Ok;
	}
	for index in object.children
	{
		if index >= 0
		{
			child: ^Session_Object = session_object_at(session, index);
			if child.parent == object.slot && (child.state == .Live || child.state == .Queued || child.state == .Retiring)
			{
				return .Ok;
			}
		}
	}
	if fracture_job_release(&object.job) != .Ok
	{
		return .Cleanup_Blocked;
	}
	for index in object.children
	{
		if index >= 0
		{
			child := session_object_at(session, index);
			if child.parent == object.slot && child.state == .Retired
			{
				child.parent = -1;
			}
		}
	}
	// a partially acknowledged batch still owns its published child slots
	session_recycle_retired(session, object);
	return .Ok;
}
