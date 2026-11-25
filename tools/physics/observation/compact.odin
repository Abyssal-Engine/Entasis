package observation

import scene "entasis_tools:physics/scene"

Compact_Point :: enum
{
	After_Frame, Before_Growth, Before_Display_Growth,
}

// a positive entry marks a retained definition and later holds its new index plus one.
// parents follow children, so a reverse walk marks all reachable geometry in one pass
observation_compact :: proc(o: ^Observation, point: Compact_Point, retained_entities: []u32 = nil) -> scene.Status
{
	if o.retention != .Current
	{
		return .Unsupported;
	}
	p: ^scene.Scene_Packet = &o.packet;
	scratch_count: int = len(p.entities)+len(p.geometries);
	o.required_bytes = observation_bytes(o)+o.pending_bytes+u64(scratch_count)*size_of(u32);
	if o.required_bytes > o.budget
	{
		return .Budget_Exceeded;
	}
	scratch, allocation := make([]u32, scratch_count);
	if allocation != nil
	{
		return .Out_Of_Memory;
	}
	defer delete(scratch);
	entities: []u32 = scratch[:len(p.entities)];
	geometries: []u32 = scratch[len(p.entities):];
	for lifetime, index in o.lifetimes
	{
		if lifetime == .Available
		{
			entities[index] = 1;
		}
	}
	for id in retained_entities
	{
		entities[id] = 1;
	}
	for preview in o.previews
	{
		entities[preview.id] = 1;
	}
	if point != .Before_Growth
	{
		for id in p.frame.ids
		{
			entities[id] = 1;
		}
		for overlay in p.frame.overlays
		{
			if overlay.entity_a != scene.NO_ENTITY
			{
				entities[overlay.entity_a] = 1;
			}
			if overlay.entity_b != scene.NO_ENTITY
			{
				entities[overlay.entity_b] = 1;
			}
		}
	}
	dead_entities: int;
	for entity, index in p.entities
	{
		if entities[index] != 0
		{
			geometries[entity.geometry] = 1;
		}
		else
		{
			dead_entities += 1;
		}
	}
	for material in o.fracture_materials
	{
		geometries[material.geometry] = 1;
	}
	live, dead: u64;
	dead_count: int;
	for index := len(geometries)-1; index >= 0; index -= 1
	{
		g: ^scene.Geometry = &p.geometries[index];
		payload: u64 = scene.geometry_bytes(g)-size_of(scene.Geometry);
		if geometries[index] == 0
		{
			dead += payload;
			dead_count += 1;
		}
		else
		{
			live += payload;
			for child in g.children
			{
				geometries[child.geometry] = 1;
			}
		}
	}
	if dead_count+dead_entities == 0 || point == .After_Frame && dead < live
	{
		return .Ok;
	}

	// move each owned payload once and remap its children
	// before a parent reads their new indices
	n: int;
	for &g, index in p.geometries
	{
		if geometries[index] == 0
		{
			scene.geometry_destroy(&g);
			continue;
		}
		for &child in g.children
		{
			child.geometry = geometries[child.geometry]-1;
		}
		geometries[index] = u32(n)+1;
		if n != index
		{
			p.geometries[n] = g;
			g = {};
		}
		n += 1;
	}
	resize(&p.geometries, n);
	n = 0;
	o.part_capacity = 0;
	for entity, index in p.entities
	{
		if entities[index] == 0
		{
			continue;
		}
		value: scene.Entity = entity;
		value.geometry = geometries[entity.geometry]-1;
		p.entities[n], o.lifetimes[n] = value, o.lifetimes[index];
		if value.kind != .Shape && o.lifetimes[n] == .Available
		{
			o.part_capacity += max(1, len(p.geometries[value.geometry].children));
		}
		entities[index] = u32(n)+1;
		n += 1;
	}
	resize(&p.entities, n);
	resize(&o.lifetimes, n);
	for &binding in o.fracture_bodies
	{
		binding.entity = entities[binding.entity]-1;
	}
	for &binding in o.fracture_materials
	{
		binding.geometry = geometries[binding.geometry]-1;
	}
	n = 0;
	for binding in o.shapes
	{
		if geometries[binding.geometry] != 0
		{
			o.shapes[n] = {binding.handle, geometries[binding.geometry]-1};
			n += 1;
		}
	}
	resize(&o.shapes, n);
	for &id in retained_entities
	{
		id = entities[id]-1;
		entity: scene.Entity = p.entities[id];
		if entity.kind != .Shape && o.lifetimes[id] == .Unavailable
		{
			o.part_capacity += max(1, len(p.geometries[entity.geometry].children));
		}
	}
	for &preview in o.previews
	{
		preview.id = entities[preview.id]-1;
	}
	if point != .Before_Growth
	{
		for &id in p.frame.ids
		{
			id = entities[id]-1;
		}
		for &overlay in p.frame.overlays
		{
			if overlay.entity_a != scene.NO_ENTITY
			{
				overlay.entity_a = entities[overlay.entity_a]-1;
			}
			if overlay.entity_b != scene.NO_ENTITY
			{
				overlay.entity_b = entities[overlay.entity_b]-1;
			}
		}
	}
	else
	{
		scene.frame_clear(&p.frame);
	}
	p.definition_epoch += 1;
	return .Ok;
}
