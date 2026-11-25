package rendering

import presentation "entasis_tools:physics/presentation"
import connectivity "entasis_examples:showcases/destruction_connectivity/presentation"
import citadel "entasis_examples:showcases/destruction_citadel/presentation"
import slice "entasis_examples:showcases/destruction_slice/presentation"
import rl "vendor:raylib"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"

STYLE_COUNT :: presentation.STYLE_COUNT;
Surface :: enum i32
{
	Filled, Outline, Edges,
}
Part_Role :: enum u8
{
	Inherited, Solid, Sensor,
}
Batch :: struct
{
	buffer: u32,
	transforms: [][16]f32,
	count: int,
	indirect_offset, indirect_command: int,
}
Renderer :: struct
{
	mode: Renderer_Mode,
	indirect: Renderer_Indirect,
	batches: []Batch,
	meshes: []rl.Mesh,
	shader: rl.Shader,
	instance_location, mvp_location, color_location, scale_location: i32,
	surface_location, box_size_location, line_width_location, emission_location, light_location: i32,
	eye_location, atmosphere_location, ground_location, shadow_count_location, shadows_location: i32,
	material_location, projected_shadows_location, ground_height_location: i32,
	static_surface: Surface,
	presentation: presentation.Showcase,
	bridge_style: connectivity.Bridge_Style,
	impact_sprite: rl.Texture,
	subject_minimum, subject_maximum: scene.Vec3,
	geometry_count, entity_count: int,
	definition_epoch: u64,
	bytes, required_bytes: u64,
	gpu_bytes: u64,
	part_offsets: []int,
	part_roles: []Part_Role,
	marker_scale: f32,
	geometry_demands, resource_slots: []int,
	resource_changes: []Renderer_Resource_Change,
	mesh_uploads, buffer_growths: u64,
	frustum: Renderer_Frustum,
	visible_instances, culled_instances, submitted_draws, upload_bytes: u64,
	geometry_upload_bytes, live_geometries, retired_geometries: u64,
}
renderer_destroy :: proc(r: ^Renderer)
{
	renderer_indirect_destroy(&r.indirect);
	if r.impact_sprite.id != 0
	{
		rl.UnloadTexture(r.impact_sprite);
	}
	for &batch in r.batches
	{
		if batch.buffer != 0
		{
			gl.UnloadVertexBuffer(batch.buffer);
		}
		delete(batch.transforms);
	}
	delete(r.batches);
	for mesh in r.meshes
	{
		if mesh.vaoId != 0 || mesh.vertices != nil
		{
			rl.UnloadMesh(mesh);
		}
	}
	delete(r.meshes);
	delete(r.part_offsets);
	delete(r.part_roles);
	delete(r.geometry_demands);
	delete(r.resource_slots);
	delete(r.resource_changes);
	if r.shader.id != 0
	{
		rl.UnloadShader(r.shader);
	}
	r^ = {};
}

renderer_create :: proc(r: ^Renderer, p: ^scene.Scene_Packet, budget: u64, static_surface: Surface = .Filled,
	showcase: presentation.Showcase = .Standard, mode: Renderer_Mode = .Instanced) -> scene.Status
{
	r.mode = mode;
	r.static_surface = static_surface;
	r.presentation = showcase;
	if showcase == .Connectivity
	{
		r.bridge_style = connectivity.packet_style(p);
	}
	// shader and sprite storage remain owned for the lifetime of this content
	r.bytes = 32*4;
	transient_bytes: u64;
	impact_sprite: scene.Availability = .Unavailable;
	if showcase == .Citadel || r.bridge_style == .Authored || renderer_authored_destruction(showcase) == .Available
	{
		impact_sprite = .Available;
		r.bytes += IMPACT_SPRITE_BYTES;
		r.gpu_bytes += IMPACT_SPRITE_BYTES;
		transient_bytes = IMPACT_SPRITE_BYTES;
	}
	status: scene.Status = renderer_resources_admit(r, p, budget, transient_bytes);
	if status != .Ok
	{
		return status;
	}
	if mode == .Indirect
	{
		r.indirect.capabilities = renderer_capabilities(&r.indirect.api, mode);
		if r.indirect.capabilities.indirect != .Available
		{
			return .Unsupported;
		}
		status = renderer_indirect_compute_create(&r.indirect);
		if status != .Ok
		{
			return status;
		}
		r.indirect.api.gen_vaos(1, &r.indirect.vao);
		if r.indirect.vao == 0
		{
			return .Unsupported;
		}
		r.shader = rl.LoadShaderFromMemory(INDIRECT_VERTEX_SHADER, INDIRECT_FRAGMENT_SHADER);
	}
	else
	{
		r.shader = rl.LoadShaderFromMemory(VERTEX_SHADER, FRAGMENT_SHADER);
	}
	if !rl.IsShaderValid(r.shader) || r.shader.id == gl.GetShaderIdDefault()
	{
		return .Unsupported;
	}
	r.instance_location = rl.GetShaderLocationAttrib(r.shader, "instanceTransform");
	r.mvp_location = rl.GetShaderLocation(r.shader, "mvp");
	r.scale_location = rl.GetShaderLocation(r.shader, "markerScale");
	r.color_location = rl.GetShaderLocation(r.shader, "color");
	r.surface_location = rl.GetShaderLocation(r.shader, "surface");
	r.box_size_location = rl.GetShaderLocation(r.shader, "boxHalfSize");
	r.line_width_location = rl.GetShaderLocation(r.shader, "lineWidth");
	r.emission_location = rl.GetShaderLocation(r.shader, "emission");
	r.light_location = rl.GetShaderLocation(r.shader, "lightDirection");
	r.eye_location = rl.GetShaderLocation(r.shader, "eyePosition");
	r.atmosphere_location = rl.GetShaderLocation(r.shader, "atmosphere");
	r.ground_location = rl.GetShaderLocation(r.shader, "groundSurface");
	r.material_location = rl.GetShaderLocation(r.shader, "materialStyle");
	r.shadow_count_location = rl.GetShaderLocation(r.shader, "shadowCount");
	r.shadows_location = rl.GetShaderLocation(r.shader, "shadowSources[0]");
	r.projected_shadows_location = rl.GetShaderLocation(r.shader, "projectedShadowSources[0]");
	r.ground_height_location = rl.GetShaderLocation(r.shader, "groundHeight");
	if r.instance_location < 0 || r.mvp_location < 0 || r.color_location < 0 || (mode == .Instanced && r.scale_location < 0) ||
		r.surface_location < 0 || (mode == .Instanced && r.box_size_location < 0) || r.line_width_location < 0 || r.emission_location < 0 || r.light_location < 0 ||
		r.eye_location < 0 || r.atmosphere_location < 0 || r.ground_location < 0 || r.shadow_count_location < 0 || r.shadows_location < 0 ||
		r.material_location < 0 || r.projected_shadows_location < 0 || r.ground_height_location < 0
	{
		return .Unsupported;
	}
	if impact_sprite == .Available
	{
		r.impact_sprite, status = renderer_impact_sprite_create();
		if status != .Ok
		{
			return status;
		}
		if showcase == .Citadel
		{
			r.subject_minimum, r.subject_maximum = visible_bounds(p, r, {});
		}
	}
	return .Ok;
}

renderer_impact_sprite_create :: proc() -> (rl.Texture, scene.Status)
{
	image: rl.Image = rl.GenImageGradientRadial(IMPACT_SPRITE_SIZE, IMPACT_SPRITE_SIZE, 0, rl.WHITE, rl.BLANK);
	if image.data == nil
	{
		return {}, .Out_Of_Memory;
	}
	texture: rl.Texture = rl.LoadTextureFromImage(image);
	rl.UnloadImage(image);
	return texture, .Ok if texture.id != 0 else .Out_Of_Memory;
}

renderer_part_roles :: proc(r: ^Renderer, p: ^scene.Scene_Packet)
{
	for &role in r.part_roles
	{
		role = .Inherited;
	}
	for overlay in p.frame.overlays
	{
		if overlay.kind == .Part_State
		{
			role: Part_Role = .Sensor if overlay.value == 1 else .Solid;
			geometry: ^scene.Geometry = &p.geometries[p.entities[overlay.entity_a].geometry];
			if len(geometry.children) == 0
			{
				r.part_roles[r.part_offsets[overlay.entity_a]] = role;
			}
			for child, index in geometry.children
			{
				if child.part == u32(overlay.part_a)
				{
					r.part_roles[r.part_offsets[overlay.entity_a]+index] = role;
				}
			}
		}
	}
}

renderer_effective_state :: proc(r: ^Renderer, entity: u32, part: i32, state: scene.State) -> scene.State
{
	role: Part_Role = r.part_roles[r.part_offsets[entity]+int(max(0, part))];
	effective: scene.State = state;
	if role == .Sensor
	{
		effective += {.Sensor};
	}
	else if role == .Solid
	{
		effective -= {.Sensor};
	}
	return effective;
}

renderer_sensor_visibility :: proc "contextless" (state: scene.State, filter: View_Filter) -> scene.Availability
{
	return .Unavailable if .Sensors in filter.hidden && .Sensor in state else .Available;
}

renderer_transform :: proc(r: ^Renderer, geometry: ^scene.Geometry, pose: scene.Pose, marker_scale: f32 = -1) -> rl.Matrix
{
	transform: rl.Matrix = rl.QuaternionToMatrix(pose.orientation);
	if geometry.kind == .Marker
	{
		for row in 0 ..< 3
		{
			for column in 0 ..< 3
			{
				transform[row, column] *= max(1, r.marker_scale if marker_scale < 0 else marker_scale);
			}
		}
	}
	transform[0, 3], transform[1, 3], transform[2, 3] = pose.position.x, pose.position.y, pose.position.z;
	return transform;
}

Packet_Material_Mode :: enum
{
	Other, Group_First, Part_First,
}

renderer_packet_material_mode :: proc(r: ^Renderer) -> Packet_Material_Mode
{
	if renderer_authored_destruction(r.presentation) == .Available
	{
		return .Part_First;
	}
	if r.presentation == .Connectivity && r.bridge_style == .Classic
	{
		return .Group_First;
	}
	return .Other;
}

renderer_packet_material_style :: proc "contextless" (mode: Packet_Material_Mode, group, part: u32) -> u32
{
	return part if (group == 0 && mode == .Group_First) || (part != 0 && mode == .Part_First) else group;
}

renderer_instance :: proc(r: ^Renderer, geometries: []scene.Geometry, id: u32, pose: scene.Pose, state: scene.State,
	entity: u32, group: u32, filter: View_Filter, part: i32 = -1, material_part: u32 = 0)
{
	g: ^scene.Geometry = &geometries[id];
	if g.kind == .Compound
	{
		for child, index in g.children
		{
			renderer_instance(r, geometries, child.geometry, scene.pose_compose(pose, child.pose), state,
				entity, group, filter, i32(index) if part < 0 else part, child.part);
		}
		return;
	}
	r.resource_slots[id] = 1;
	if r.mode == .Instanced &&
		renderer_bound_visible(&r.frustum, g, pose, r.marker_scale) == .Unavailable
	{
		r.culled_instances += 1;
		return;
	}
	effective: scene.State = renderer_effective_state(r, entity, part, state);
	if renderer_sensor_visibility(effective, filter) == .Unavailable
	{
		return;
	}
	style: int;
	if .Static in effective
	{
		style = 1;
	}
	#partial switch r.presentation
	{
	case .Citadel: style = citadel.style(group, material_part);
	case .Slice: style = slice.style(group, material_part);
	case .Connectivity:
		if r.bridge_style == .Authored
		{
			style = connectivity.material_style(group, material_part, style);
		}
		else
		{
			style = int(renderer_packet_material_style(.Group_First, group, material_part));
		}
	case .Blast_Cover, .Moving_Front, .Precision_Breach:
		style = int(renderer_packet_material_style(.Part_First, group, material_part));
	}
	if .Below_Floor in effective
	{
		style = 2;
	}
	if .Sleeping in effective && r.presentation == .Standard
	{
		style = 3;
	}
	if .Selected in effective
	{
		style = 5;
	}
	if .Sensor in effective || .Query in effective
	{
		style = 4;
	}
	b: ^Batch = &r.batches[int(id)*STYLE_COUNT+style];
	m: rl.Matrix = renderer_transform(r, g, pose, 1);
	if r.mode == .Indirect
	{
		renderer_indirect_instance(r, b, g, pose, rl.MatrixToFloatV(m));
	}
	if b.count < len(b.transforms)
	{
		b.transforms[b.count] = rl.MatrixToFloatV(m);
	}
	r.visible_instances += 1;
	b.count += 1;
}

renderer_reconcile :: proc(r: ^Renderer, p: ^scene.Scene_Packet, budget: u64, filter: View_Filter = {}) -> scene.Status
{
	if r.definition_epoch == p.definition_epoch && r.geometry_count == len(p.geometries) && r.entity_count == len(p.entities)
	{
		return .Ok;
	}
	if p.definition_epoch != 0 || r.definition_epoch != 0
	{
		return renderer_replace_definitions(r, p, budget, filter);
	}
	return renderer_resources_admit(r, p, budget);
}

renderer_fill_instances :: proc (r: ^Renderer, p: ^scene.Scene_Packet, filter: View_Filter)
{
	r.visible_instances, r.culled_instances = 0, 0;
	for &batch in r.batches
	{
		batch.count = 0;
	}
	for id, index in p.frame.ids
	{
		if entity_visible(p, id, index, filter) == .Unavailable
		{
			continue;
		}
		renderer_instance(r, p.geometries[:], p.entities[id].geometry, p.frame.poses[index], p.frame.states[index],
			id, p.entities[id].group, filter);
	}
	r.live_geometries, r.retired_geometries = 0, 0;
	for &slot, index in r.resource_slots
	{
		if r.meshes[index].vaoId != 0 || r.meshes[index].vertices != nil
		{
			if slot == 1
			{
				r.live_geometries += 1;
			}
			else
			{
				r.retired_geometries += 1;
			}
		}
		slot = 0;
	}
}

renderer_prepare :: proc (r: ^Renderer, p: ^scene.Scene_Packet, filter: View_Filter, budget: u64) -> scene.Status
{
	r.upload_bytes = 0;
	if r.mode == .Indirect
	{
		return renderer_indirect_prepare(r, p, filter, budget);
	}
	renderer_fill_instances(r, p, filter);
	grown, status := renderer_style_buffers_admit(r, len(p.geometries), budget);
	if status != .Ok
	{
		return status;
	}
	if grown == .Available
	{
		// normal frames traverse once. first-use growth refills the admitted spans
		renderer_fill_instances(r, p, filter);
	}
	for &batch in r.batches
	{
		if batch.count > 0
		{
			bytes: i32 = i32(batch.count * size_of(rl.Matrix));
			gl.UpdateVertexBuffer(batch.buffer, raw_data(batch.transforms), bytes, 0);
			r.upload_bytes += u64(bytes);
		}
	}
	return .Ok;
}

renderer_draw_batch :: proc(r: ^Renderer, batch: ^Batch, mesh: rl.Mesh, geometry: ^scene.Geometry,
	surface: Surface, color: ^[4]f32)
{
	box_half_size: scene.Vec3 = geometry.size*0.5 if geometry.kind == .Box else {};
	scale: f32 = max(1, r.marker_scale) if geometry.kind == .Marker else 1;
	shader_surface: Surface = surface;
	if surface == .Edges || (surface == .Outline && geometry.kind != .Box)
	{
		gl.EnableWireMode();
		shader_surface = .Edges;
	}
	defer gl.DisableWireMode();
	gl.SetUniform(r.surface_location, &shader_surface, 4, 1);
	gl.SetUniform(r.color_location, color, 3, 1);
	gl.SetUniform(r.scale_location, &scale, 0, 1);
	gl.SetUniform(r.box_size_location, &box_half_size, 2, 1);
	if geometry.kind == .Triangles || surface == .Outline
	{
		gl.DisableBackfaceCulling();
	}
	defer gl.EnableBackfaceCulling();
	gl.EnableVertexArray(mesh.vaoId);
	gl.EnableVertexBuffer(batch.buffer);
	for column in 0 ..< 4
	{
		attribute: u32 = u32(r.instance_location)+u32(column);
		gl.SetVertexAttribute(attribute, 4, 0x1406, false, size_of(rl.Matrix), i32(column*16));
		gl.EnableVertexAttribute(attribute);
		gl.SetVertexAttributeDivisor(attribute, 1);
	}
	r.submitted_draws += 1;
	if mesh.indices != nil
	{
		gl.DrawVertexArrayElementsInstanced(0, mesh.triangleCount*3, nil, i32(batch.count));
	}
	else
	{
		gl.DrawVertexArrayInstanced(0, mesh.vertexCount, i32(batch.count));
	}
}

renderer_draw :: proc(r: ^Renderer, p: ^scene.Scene_Packet, camera: rl.Camera3D, filter: View_Filter, timestep: f32) -> scene.Status
{
	r.submitted_draws = 0;
	// fitted benchmark rows can extend beyond raylib's fixed far plane
	near_plane: f64 = gl.GetCullDistanceNear();
	far_plane: f64 = gl.GetCullDistanceFar();
	gl.SetClipPlanes(near_plane, max(far_plane, f64(rl.Vector3Distance(camera.position, camera.target))*4));
	defer gl.SetClipPlanes(near_plane, far_plane);
	rl.BeginMode3D(camera);
	gl.DrawRenderBatchActive();
	gl.EnableShader(r.shader.id);
	gl.SetUniformMatrix(r.mvp_location, gl.GetMatrixProjection()*gl.GetMatrixModelview());
	appearance: Appearance = renderer_appearance(r);
	gl.SetUniform(r.light_location, &appearance.light, 2, 1);
	eye: scene.Vec3 = camera.position;
	gl.SetUniform(r.eye_location, &eye, 2, 1);
	gl.SetUniform(r.atmosphere_location, &appearance.atmosphere, 0, 1);
	renderer_shadows(r, p, appearance.light, filter);
	line_width: f32 = gl.GetLineWidth();
	gl.SetUniform(r.line_width_location, &line_width, 0, 1);
	// showcase materials use only the opaque pass. standard inspection retains
	// its translucent sensor and edge passes
	pass_count: int = 3 if r.presentation == .Standard else 1;
	indirect_bindings: Renderer_GL_Bindings;
	if r.mode == .Indirect
	{
		indirect_bindings = renderer_gl_capture(&r.indirect.api);
		renderer_indirect_draw_begin(r);
	}
	for pass in 0 ..< pass_count
	{
		if pass == 1
		{
			gl.DisableDepthMask();
		}
		draw_count: int = INDIRECT_GROUP_COUNT if r.mode == .Indirect else len(r.batches);
		for index: int = 0; index < draw_count; index += 1
		{
			style: int;
			g: ^scene.Geometry;
			group_geometry: scene.Geometry;
			if r.mode == .Indirect
			{
				if r.indirect.groups[index].count == 0
				{
					continue;
				}
				kinds: [4]scene.Geometry_Kind = {.Box, .Marker, .Triangles, .Sphere};
				group_geometry.kind = kinds[index % 4];
				g = &group_geometry;
				style = index / 4;
			}
			else
			{
				if r.batches[index].count == 0
				{
					continue;
				}
				g = &p.geometries[index / STYLE_COUNT];
				style = index % STYLE_COUNT;
			}
			surface: Surface = r.static_surface if style == 1 else .Filled;
			color: [4]f32 = appearance.colors[style];
			if pass == 2
			{
				if r.presentation != .Standard || g.kind == .Box || g.kind == .Marker || surface == .Outline
				{
					continue;
				}
				surface = .Edges;
				color = {0.10, 0.09, 0.07, color.a};
			}
			else if (style == 4 && r.presentation == .Standard) != (pass == 1)
			{
				continue;
			}
			if surface == .Outline
			{
				color = {0.55, 0.65, 0.75, 1};
			}
			emission: f32 = appearance.projectile_emission if style == 5 else 0;
			gl.SetUniform(r.emission_location, &emission, 0, 1);
			ground: f32 = 1 if r.presentation != .Standard && style == 1 else 0;
			gl.SetUniform(r.ground_location, &ground, 0, 1);
			material_style: i32 = i32(style);
			gl.SetUniform(r.material_location, &material_style, 4, 1);
			if r.mode == .Indirect
			{
				shader_surface: Surface = surface;
				if surface == .Edges || surface == .Outline && g.kind != .Box
				{
					gl.EnableWireMode();
					shader_surface = .Edges;
				}
				if g.kind == .Triangles || surface == .Outline
				{
					gl.DisableBackfaceCulling();
				}
				gl.SetUniform(r.surface_location, &shader_surface, 4, 1);
				gl.SetUniform(r.color_location, &color, 3, 1);
				renderer_indirect_draw_group(r, index);
				gl.DisableWireMode();
				gl.EnableBackfaceCulling();
			}
			else
			{
				renderer_draw_batch(r, &r.batches[index], r.meshes[index / STYLE_COUNT], g, surface, &color);
			}
		}
	}
	status: scene.Status = .Ok;
	if r.mode == .Indirect
	{
		status = renderer_indirect_draw_end(r);
		renderer_gl_restore(&r.indirect.api, indirect_bindings);
	}
	gl.EnableDepthMask();
	gl.DisableVertexArray();
	gl.DisableVertexBuffer();
	gl.DisableShader();
	if renderer_authored_destruction(r.presentation) == .Available
	{
		renderer_destruction_effects(r, p, camera, filter, timestep);
	}
	if r.bridge_style == .Authored
	{
		renderer_bridge_dust(r.impact_sprite, p, camera, timestep);
	}
	if r.presentation == .Citadel || r.bridge_style == .Authored
	{
		rl.BeginBlendMode(.ADDITIVE);
		gl.DisableDepthMask();
		for id, index in p.frame.ids
		{
			entity: scene.Entity = p.entities[id];
			geometry: scene.Geometry = p.geometries[entity.geometry];
			projectile: u32 = u32(connectivity.Bridge_Art_Group.Projectile) if r.bridge_style == .Authored else citadel.PROJECTILE;
			if entity.group != projectile || geometry.kind != .Sphere || entity_visible(p, id, index, filter) == .Unavailable
			{
				continue;
			}
			position: scene.Vec3 = p.frame.poses[index].position;
			rl.DrawSphereEx(position, geometry.size.x*1.12, 12, 20, {255, 123, 33, 34});
			rl.DrawSphereEx(position, geometry.size.x*1.25, 12, 20, {255, 164, 55, 12});
		}
		rl.EndBlendMode();
		gl.EnableDepthMask();
		if r.presentation == .Citadel
		{
			renderer_citadel_effects(r.impact_sprite, p, camera, timestep);
		}
	}
	axis_colors: [3]rl.Color = {rl.RED, rl.GREEN, rl.BLUE};
	for id, index in p.frame.ids
	{
		if entity_visible(p, id, index, filter) == .Unavailable
		{
			continue;
		}
		if p.geometries[p.entities[id].geometry].kind == .Marker
		{
			pose: scene.Pose = p.frame.poses[index];
			for axis in 0 ..< 3
			{
				endpoint: scene.Vec3;
				endpoint[axis] = 0.3*max(1, r.marker_scale);
				rl.DrawLine3D(pose.position, scene.pose_transform(pose, endpoint), axis_colors[axis]);
			}
		}
	}
	gl.DrawRenderBatchActive();
	gl.DisableDepthTest();
	query: i32 = -1;
	for o in p.frame.overlays
	{
		if o.kind == .Query_Path
		{
			query += 1;
		}
		if overlay_visible(p, o, filter, query) == .Unavailable
		{
			continue;
		}
		if (r.presentation == .Citadel && citadel.overlay_visibility(o) == .Unavailable) ||
			(r.presentation == .Connectivity && connectivity.overlay_visibility(o) == .Unavailable) ||
			renderer_destruction_overlay(r.presentation, o) != .Diagnostic
		{
			continue;
		}
		switch o.kind
		{
		case .Point, .Enter, .Stay, .Exit:
			rl.DrawSphere(o.a, max(f32(0.09), rl.Vector3Distance(camera.position, o.a)*0.008), {244, 182, 77, 255});
		case .Joint_Break:
			rl.DrawLine3D(o.a, o.b, rl.RED);
			rl.DrawSphere((o.a+o.b)*0.5, max(f32(0.09), rl.Vector3Distance(camera.position, o.a)*0.008), rl.RED);
		case .Triangle: rl.DrawTriangle3D(o.a, o.b, o.c, {244, 182, 77, 120});
		case .Bounds: rl.DrawBoundingBox({min=o.a, max=o.b}, {244, 182, 77, 255});
		case .Sphere_Volume: rl.DrawSphereWires(o.a, o.value, 8, 12, {244, 182, 77, 255});
		case .Ray_Hit, .Contact:
			rl.DrawSphere(o.a, 0.05, {244, 182, 77, 255});
			renderer_vector(o.a, o.b, {244, 182, 77, 255});
		case .Gravity:
			rl.DrawSphere(o.a, max(f32(0.09), rl.Vector3Distance(camera.position, o.a)*0.008), {95, 183, 232, 255});
			renderer_vector(o.a, o.b, {95, 183, 232, 255});
		case .Angular_Velocity, .Contact_Impulse:
			renderer_vector(o.a, o.b, {244, 182, 77, 255});
		case .Ray_Miss: rl.DrawLine3D(o.a, o.b, rl.RED);
		case .Constraint:
			rl.DrawLine3D(o.a, o.b, {244, 182, 77, 255});
			rl.DrawSphere(o.a, 0.06, {244, 182, 77, 255});
			rl.DrawSphere(o.b, 0.06, {244, 182, 77, 255});
		case .Line, .Query_Path: rl.DrawLine3D(o.a, o.b, {244, 182, 77, 255});
		case .Part_State:
		}
	}
	gl.DrawRenderBatchActive();
	gl.EnableDepthTest();
	rl.EndMode3D();
	return status;
}

renderer_vector :: proc(a, b: scene.Vec3, color: rl.Color)
{
	rl.DrawLine3D(a, b, color);
	direction: scene.Vec3 = b-a;
	length: f32 = rl.Vector3Length(direction);
	if length > 1e-6
	{
		head: f32 = min(length*0.2, 0.25);
		rl.DrawCylinderEx(b-direction/length*head, b, head*0.3, 0, 8, color);
	}
}
