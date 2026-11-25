#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:mem"
import "core:testing"
import presentation "entasis_tools:physics/presentation"
import connectivity "entasis_examples:showcases/destruction_connectivity/presentation"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

Renderer_Resource_Test_Fixture :: struct
{
	packet: scene.Scene_Packet,
	renderer: rendering.Renderer,
	vertices, normals: [108]f32,
	meshes: [1]rl.Mesh,
	transforms: [rendering.STYLE_COUNT][1][16]f32,
	batches: [rendering.STYLE_COUNT]rendering.Batch,
	offsets: [2]int,
	roles: [1]rendering.Part_Role,
	locations: [32]i32,
	demands, slots: [1]int,
	changes: [1]rendering.Renderer_Resource_Change,
}

renderer_resource_test_init :: proc (f: ^Renderer_Resource_Test_Fixture)
{
	append(&f.packet.geometries,
		scene.Geometry{kind=.Box, size={1, 1, 1}, minimum={-0.5, -0.5, -0.5}, maximum={0.5, 0.5, 0.5}},
		scene.Geometry{kind=.Box, size={2, 2, 2}, minimum={-1, -1, -1}, maximum={1, 1, 1}});
	children: []scene.Geometry_Child = make([]scene.Geometry_Child, 3);
	children[0] = {geometry=0, pose=scene.IDENTITY, part=0};
	children[1] = {geometry=0, pose={position={2, 0, 0}, orientation=quaternion128(1)}, part=1};
	children[2] = {geometry=1, pose=scene.IDENTITY, part=2};
	append(&f.packet.geometries, scene.Geometry{kind=.Compound, minimum={-1, -1, -1}, maximum={2.5, 1, 1}, children=children});
	append(&f.packet.entities,
		scene.Entity{kind=.Body, source_handle=1, geometry=0},
		scene.Entity{kind=.Body, source_handle=2, geometry=0},
		scene.Entity{kind=.Body, source_handle=3, geometry=2});
	append(&f.packet.frame.ids, 1, 2);
	append(&f.packet.frame.poses, scene.IDENTITY, scene.IDENTITY);
	append(&f.packet.frame.states, scene.State{}, scene.State{});

	// the budget preflight rejects the complete append, so these GPU identities
	// never reach a graphics resource call
	f.meshes[0] = {vertexCount=36, triangleCount=12, vertices=raw_data(f.vertices[:]), normals=raw_data(f.normals[:]), vaoId=41};
	for &batch, style in f.batches
	{
		batch.buffer = u32(100+style);
		batch.transforms = f.transforms[style][:];
		f.transforms[style][0][0] = f32(style+1);
	}
	f.offsets = {0, 1};
	f.roles = {.Inherited};
	f.demands[0] = 1;
	f.renderer = {batches=f.batches[:], meshes=f.meshes[:], part_offsets=f.offsets[:], part_roles=f.roles[:],
		geometry_demands=f.demands[:], resource_slots=f.slots[:], resource_changes=f.changes[:],
		geometry_count=1, entity_count=1, shader={id=42, locs=raw_data(f.locations[:])},
		impact_sprite={id=43, width=32, height=32, mipmaps=1}, presentation=.Citadel,
		static_surface=.Filled, marker_scale=1, bytes=1<<20, gpu_bytes=1<<19,
		subject_minimum={-1, -1, -1}, subject_maximum={1, 1, 1}};
}

@(test)
renderer_budget_rejection_preserves_displayed_resources :: proc (t: ^testing.T)
{
	fixture: Renderer_Resource_Test_Fixture;
	renderer_resource_test_init(&fixture);
	defer scene.packet_destroy(&fixture.packet);
	testing.expect_value(t, scene.frame_admit(&fixture.packet.frame, fixture.packet.entities[:], fixture.packet.geometries[:]), scene.Status.Ok);
	before: Renderer_Resource_Test_Fixture = fixture;
	tracking: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracking, context.allocator);
	defer mem.tracking_allocator_destroy(&tracking);
	status: scene.Status;
	{
		context.allocator = mem.tracking_allocator(&tracking);
		status = rendering.renderer_reconcile(&fixture.renderer, &fixture.packet, fixture.renderer.bytes);
	}
	testing.expect_value(t, status, scene.Status.Budget_Exceeded);
	testing.expect(t, fixture.renderer.required_bytes > fixture.renderer.bytes);
	testing.expect_value(t, tracking.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracking.allocation_map), 0);
	// required_bytes is the failure diagnostic. every displayed resource remains
	// the exact previously admitted owner, including its pointers and CPU data
	before.renderer.required_bytes = fixture.renderer.required_bytes;
	testing.expect_value(t, mem.compare_ptrs(&fixture, &before, size_of(Renderer_Resource_Test_Fixture)), 0);

	// equal counts with new definitions still require a disjoint replacement
	next: scene.Scene_Packet = {definition_epoch=2};
	defer scene.packet_destroy(&next);
	append(&next.geometries, scene.Geometry{kind=.Sphere, size={1, 0, 0}, minimum={-1, -1, -1}, maximum={1, 1, 1}});
	append(&next.entities, scene.Entity{kind=.Body, source_handle=1, geometry=0});
	append(&next.frame.ids, 0);
	append(&next.frame.states, scene.State{});
	append(&next.frame.poses, scene.IDENTITY);
	testing.expect_value(t, scene.frame_admit(&next.frame, next.entities[:], next.geometries[:]), scene.Status.Ok);
	fixture.renderer.definition_epoch = 1;
	ranges: [1]rendering.Renderer_Indirect_Range = {{17, 36}};
	for mode in ([2]rendering.Renderer_Mode{.Instanced, .Indirect})
	{
		fixture.renderer.mode = mode;
		fixture.renderer.indirect.ranges = ranges[:];
		status = rendering.renderer_reconcile(&fixture.renderer, &next, fixture.renderer.bytes);
		testing.expect_value(t, status, scene.Status.Budget_Exceeded);
		testing.expect_value(t, fixture.renderer.definition_epoch, u64(1));
		testing.expect_value(t, fixture.renderer.meshes[0].vaoId, u32(41));
		testing.expect_value(t, fixture.renderer.indirect.ranges[0], rendering.Renderer_Indirect_Range{17, 36});
	}
	fixture.renderer.indirect.api.wait = renderer_indirect_test_wait;
	fixture.renderer.indirect.frames[0].fence = rawptr(uintptr(0x911B));
	testing.expect_value(t, rendering.renderer_finish_definition_users(&fixture.renderer), scene.Status.Unsupported);
	testing.expect_value(t, fixture.renderer.indirect.frames[0].fence, rawptr(uintptr(0x911B)));
	testing.expect_value(t, fixture.renderer.indirect.ranges[0], rendering.Renderer_Indirect_Range{17, 36});
	fixture.renderer.indirect.frames[0].fence = nil;
	fixture.renderer.indirect.phase = .Ready;
	testing.expect_value(t, rendering.renderer_finish_definition_users(&fixture.renderer), scene.Status.Unsupported);
	fixture.renderer.indirect.api.fence = renderer_indirect_test_fence;
	fixture.renderer.indirect.api.delete_sync = renderer_indirect_test_delete_sync;
	testing.expect_value(t, rendering.renderer_finish_definition_users(&fixture.renderer), scene.Status.Ok);
	fixture.renderer.mode = .Instanced;

	// submit the still-displayed entity with its retained transform buffer
	pose: scene.Pose = {position={2, 3, 4}, orientation=quaternion128(1)};
	rendering.renderer_instance(&fixture.renderer, fixture.packet.geometries[:], 0, pose, {}, 0, 0, {});
	testing.expect_value(t, fixture.batches[0].count, 1);
	testing.expect_value(t, fixture.transforms[0][0][12], f32(2));
	testing.expect_value(t, fixture.transforms[0][0][13], f32(3));
	testing.expect_value(t, fixture.transforms[0][0][14], f32(4));
	testing.expect_value(t, fixture.batches[0].buffer, u32(100));
}

@(test)
renderer_cpu_plan_preserves_shared_demand_and_failed_allocations :: proc (t: ^testing.T)
{
	fixture: Renderer_Resource_Test_Fixture;
	renderer_resource_test_init(&fixture);
	defer scene.packet_destroy(&fixture.packet);
	before: Renderer_Resource_Test_Fixture = fixture;
	backing: []u8 = make_aligned([]u8, 8192, 64);
	defer delete(backing);
	buddy: mem.Buddy_Allocator;
	mem.buddy_allocator_init(&buddy, backing, 16);
	tracking: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracking, mem.buddy_allocator(&buddy));
	tracking.bad_free_callback = mem.tracking_allocator_bad_free_callback_add_to_array;
	defer mem.tracking_allocator_destroy(&tracking);
	failed_after: bit_set[0..<7];
	planned: scene.Availability;
	// varying occupied allocator blocks exercises the actual table acquisitions,
	// including failure before the first candidate header and partial retention
	for occupied: int = 0; occupied < 256; occupied += 1
	{
		mem.buddy_allocator_init(&buddy, backing, 16);
		for block: int = 0; block < occupied; block += 1
		{
			error: mem.Allocator_Error;
			_, error = mem.buddy_allocator_alloc(&buddy, 1);
			if !testing.expect_value(t, error, mem.Allocator_Error.None)
			{
				return;
			}
		}
		mem.tracking_allocator_reset(&tracking);
		status: scene.Status;
		allocations: i64;
		demands: [2]int = {-1, -1};
		capacities: [2]int;
		old_mesh: u32;
		{
			context.allocator = mem.tracking_allocator(&tracking);
			plan: rendering.Renderer_Resource_Plan;
			status = rendering.renderer_resources_plan(&plan, &fixture.renderer, &fixture.packet, 4<<20, 0);
			allocations = tracking.total_allocation_count;
			if status == .Ok
			{
				for change in plan.changes[:plan.change_count]
				{
					if change.geometry < 2
					{
						demands[change.geometry] = change.demand;
						capacities[change.geometry] = change.capacity;
					}
				}
				old_mesh = plan.meshes[0].vaoId;
			}
			// this is CPU planning only. no staged mesh or instance buffer exists
			rendering.renderer_resources_discard(&plan, &fixture.renderer);
		}
		if status == .Ok
		{
			planned = .Available;
			// direct and nested references add to the old leaf geometry even
			// though the earlier entity is absent from the current frame
			testing.expect_value(t, demands, [2]int{4, 1});
			testing.expect(t, capacities[0] >= 4 && capacities[1] >= 1);
			testing.expect_value(t, old_mesh, u32(41));
		}
		else
		{
			testing.expect_value(t, status, scene.Status.Out_Of_Memory);
			if !testing.expect(t, allocations >= 0 && allocations < 7)
			{
				return;
			}
			failed_after += {int(allocations)};
		}
		testing.expect_value(t, tracking.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracking.allocation_map), 0);
		testing.expect_value(t, len(tracking.bad_free_array), 0);
		before.renderer.required_bytes = fixture.renderer.required_bytes;
		testing.expect_value(t, mem.compare_ptrs(&fixture, &before, size_of(Renderer_Resource_Test_Fixture)), 0);
	}
	testing.expect_value(t, planned, scene.Availability.Available);
	for allocation: int = 0; allocation < 7; allocation += 1
	{
		testing.expect(t, allocation in failed_after);
	}
	// a fresh epoch counts every reference from the replacement and owns no
	// stale CPU mesh or indirect draw range at a numerically reused index
	for mode in ([2]rendering.Renderer_Mode{.Instanced, .Indirect})
	{
		fixture.renderer.mode = mode;
		fixture.packet.definition_epoch = 2;
		candidate: rendering.Renderer = rendering.renderer_definition_candidate(&fixture.renderer);
		testing.expect_value(t, len(candidate.indirect.ranges), 0);
		fixture.packet.geometries[0].kind = .Sphere;
		fixture.packet.geometries[0].size = {0.75, 0, 0};
		plan: rendering.Renderer_Resource_Plan;
		status: scene.Status = rendering.renderer_resources_plan(&plan, &candidate, &fixture.packet, 4<<20, 0);
		if testing.expect_value(t, status, scene.Status.Ok)
		{
			testing.expect_value(t, plan.change_count, 2);
			for change in plan.changes[:plan.change_count]
			{
				testing.expect_value(t, change.demand, 4 if change.geometry == 0 else 1);
				testing.expect_value(t, plan.meshes[change.geometry].vaoId, u32(0));
			}
			rendering.renderer_resources_commit(&plan, &candidate, &fixture.packet);
			testing.expect_value(t, candidate.definition_epoch, u64(2));
			rendering.renderer_destroy(&candidate);
		}
		else
		{
			rendering.renderer_resources_discard(&plan, &candidate);
		}
		testing.expect_value(t, fixture.renderer.meshes[0].vaoId, u32(41));
	}
	fixture.renderer.mode, fixture.packet.definition_epoch = .Instanced, 0;
	fixture.packet.geometries[0].kind, fixture.packet.geometries[0].size = .Box, {1, 1, 1};
	renderer_resource_test_material_roles(t, &fixture);
}

renderer_resource_test_material_roles :: proc(t: ^testing.T, fixture: ^Renderer_Resource_Test_Fixture)
{
	invalid_role :: u32(rendering.STYLE_COUNT);
	Material_Case :: struct
	{
		geometry, direct_group, compound_group, leaf_part: u32,
		classic, authored: scene.Status,
	}
	samples: [7]Material_Case = {
		{2, max(u32), 0, 2, .Invalid_Data, .Invalid_Data},
		{2, 0, 0, invalid_role, .Invalid_Data, .Invalid_Data},
		{3, 0, 0, invalid_role, .Invalid_Data, .Invalid_Data},
		{3, 0, 0, 5, .Ok, .Ok},
		{3, 0, 5, max(u32), .Ok, .Invalid_Data},
		{3, 0, 4, 3, .Ok, .Ok},
		{2, 5, 0, 5, .Ok, .Ok},
	};
	children: []scene.Geometry_Child = make([]scene.Geometry_Child, 1);
	children[0] = {geometry=2, part=invalid_role, pose=scene.IDENTITY};
	append(&fixture.packet.geometries, scene.Geometry{kind=.Compound, children=children});
	leaf_parts: []scene.Geometry_Child = fixture.packet.geometries[2].children;
	for showcase in ([4]presentation.Showcase{.Connectivity, .Blast_Cover, .Moving_Front, .Precision_Breach})
	{
		fixture.renderer.presentation = showcase;
		for sample in samples
		{
			fixture.packet.entities[1].group = sample.direct_group;
			fixture.packet.entities[2].geometry = sample.geometry;
			fixture.packet.entities[2].group = sample.compound_group;
			leaf_parts[2].part = sample.leaf_part;
			before: Renderer_Resource_Test_Fixture = fixture^;
			plan: rendering.Renderer_Resource_Plan;
			status: scene.Status = rendering.renderer_resources_plan(&plan, &fixture.renderer, &fixture.packet, 4<<20, 0);
			testing.expect_value(t, status, sample.classic if showcase == .Connectivity else sample.authored);
			rendering.renderer_resources_discard(&plan, &fixture.renderer);
			before.renderer.required_bytes = fixture.renderer.required_bytes;
			testing.expect_value(t, mem.compare_ptrs(fixture, &before, size_of(Renderer_Resource_Test_Fixture)), 0);
		}
		renderer_resource_test_nested_instances(t, &fixture.packet, showcase);
	}
	fixture.packet.entities[1].group = u32(connectivity.Bridge_Art_Group.Terrain);
	fixture.packet.entities[2].group = u32(connectivity.Bridge_Art_Group.Masonry);
	leaf_parts[2].part = connectivity.DETAIL_PART_FIRST+u32(connectivity.Bridge_Art_Part.Core);
	fixture.renderer.bridge_style = .Authored;
	for showcase in ([2]presentation.Showcase{.Standard, .Connectivity})
	{
		fixture.renderer.presentation = showcase;
		plan: rendering.Renderer_Resource_Plan;
		defer rendering.renderer_resources_discard(&plan, &fixture.renderer);
		testing.expect_value(t, rendering.renderer_resources_plan(&plan, &fixture.renderer, &fixture.packet, 4<<20, 0), scene.Status.Ok);
	}
	renderer_resource_test_destruction_overlays(t, &fixture.packet);
}

renderer_resource_test_nested_instances :: proc(t: ^testing.T, packet: ^scene.Scene_Packet, showcase: presentation.Showcase)
{
	batches: [4*rendering.STYLE_COUNT]rendering.Batch;
	offsets: [4]int = {0, 1, 2, 3};
	roles: [3]rendering.Part_Role;
	resource_slots: [4]int;
	renderer: rendering.Renderer = {presentation=showcase, batches=batches[:], part_offsets=offsets[:],
		part_roles=roles[:], resource_slots=resource_slots[:]};
	packet.geometries[2].children[2].part = 3;
	rendering.renderer_instance(&renderer, packet.geometries[:], 3, scene.IDENTITY, {}, 2, 2, {});
	testing.expect_value(t, renderer.visible_instances, 3);
	if showcase == .Connectivity
	{
		testing.expect_value(t, batches[2].count, 2);
		testing.expect_value(t, batches[rendering.STYLE_COUNT+2].count, 1);
	}
	else
	{
		testing.expect_value(t, batches[2].count, 1);
		testing.expect_value(t, batches[1].count, 1);
		testing.expect_value(t, batches[rendering.STYLE_COUNT+3].count, 1);
	}
	// the nested leaves inherit the selected outer member's sensor visibility
	roles[2] = .Sensor;
	renderer.visible_instances = 0;
	rendering.renderer_instance(&renderer, packet.geometries[:], 3, scene.IDENTITY, {}, 2, 2, {hidden={.Sensors}});
	testing.expect_value(t, renderer.visible_instances, 0);
}

renderer_resource_test_destruction_overlays :: proc(t: ^testing.T, packet: ^scene.Scene_Packet)
{
	children: []scene.Geometry_Child = make([]scene.Geometry_Child, 2);
	children[0] = {geometry=2, part=0, pose={position={-4, 0, 0}, orientation=quaternion128(1)}};
	children[1] = {geometry=2, part=1, pose={position={4, 0, 0}, orientation=quaternion128(1)}};
	compound: u32 = u32(len(packet.geometries));
	append(&packet.geometries, scene.Geometry{kind=.Compound, minimum={-5, -1, -1}, maximum={6.5, 1, 1}, children=children});
	packet.geometries[2].children[2].part = 3;
	packet.entities[2].geometry = compound;
	packet.entities[2].group = 2;
	append(&packet.frame.overlays,
		scene.Overlay{kind=.Part_State, entity_a=2, entity_b=scene.NO_ENTITY, part_a=0, part_b=-1},
		scene.Overlay{kind=.Part_State, entity_a=2, entity_b=scene.NO_ENTITY, part_a=1, part_b=-1, value=1});
	batches: [5*rendering.STYLE_COUNT]rendering.Batch;
	offsets: [4]int = {0, 1, 2, 4};
	roles: [4]rendering.Part_Role;
	resource_slots: [5]int;
	renderer: rendering.Renderer = {presentation=.Precision_Breach, batches=batches[:], part_offsets=offsets[:],
		part_roles=roles[:], resource_slots=resource_slots[:]};
	rendering.renderer_part_roles(&renderer, packet);

	mark: scene.Overlay = {kind=.Line, entity_a=2, entity_b=scene.NO_ENTITY, part_a=1, part_b=-1};
	cue: scene.Overlay = mark;
	cue.value = 1;
	event: scene.Overlay = {kind=.Point, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY,
		part_a=-1, part_b=-1, b={0, 0, -1}, value=2};
	testing.expect_value(t, rendering.renderer_destruction_overlay(.Precision_Breach, mark), rendering.Destruction_Overlay.Breach_Mark);
	testing.expect_value(t, rendering.renderer_destruction_overlay(.Precision_Breach, cue), rendering.Destruction_Overlay.Breach_Selection);
	testing.expect_value(t, rendering.renderer_destruction_overlay(.Precision_Breach, event), rendering.Destruction_Overlay.Event);
	testing.expect_value(t, rendering.renderer_destruction_overlay(.Connectivity, event), rendering.Destruction_Overlay.Diagnostic);
	testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, mark, {group=3}), scene.Availability.Available);
	testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, mark, {group=2}), scene.Availability.Unavailable);
	packet.frame.states[1] += {.Static};
	testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, mark, {hidden={.Statics}}), scene.Availability.Unavailable);
	packet.frame.states[1] -= {.Static};
	testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, event, {hidden={.Sensors}}), scene.Availability.Available);
	testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, event, {hidden={.Overlays}}), scene.Availability.Unavailable);
	testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, event, {group=3}), scene.Availability.Unavailable);

	for filter in ([2]rendering.View_Filter{{group=3}, {group=3, hidden={.Sensors}}})
	{
		renderer.visible_instances = 0;
		for &batch in batches
		{
			batch.count = 0;
		}
		rendering.renderer_instance(&renderer, packet.geometries[:], compound, scene.IDENTITY, packet.frame.states[1], 2, 2, filter);
		sensor_visible: scene.Availability = .Unavailable if .Sensors in filter.hidden else .Available;
		testing.expect_value(t, renderer.visible_instances, u64(6 if sensor_visible == .Available else 3));
		testing.expect_value(t, batches[4].count, 2 if sensor_visible == .Available else 0);
		testing.expect_value(t, batches[rendering.STYLE_COUNT+4].count, 1 if sensor_visible == .Available else 0);
		testing.expect_value(t, batches[1].count, 1);
		testing.expect_value(t, batches[2].count, 1);
		testing.expect_value(t, batches[rendering.STYLE_COUNT+3].count, 1);
		for overlay in ([2]scene.Overlay{mark, cue})
		{
			testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, overlay, filter), sensor_visible);
			solid: scene.Overlay = overlay;
			solid.part_a = 0;
			testing.expect_value(t, rendering.renderer_destruction_overlay_visible(&renderer, packet, solid, filter), scene.Availability.Available);
		}
		shadows: presentation.Shadow_Sources;
		rendering.renderer_destruction_shadows(&shadows, &renderer, packet, filter);
		testing.expect_value(t, shadows.count, i32(2 if sensor_visible == .Available else 1));
		testing.expect_value(t, shadows.sources[0].x, f32(-3.25));
		if sensor_visible == .Available
		{
			testing.expect_value(t, shadows.sources[1].x, f32(4.75));
		}
	}
}

@(test)
renderer_slice_budget_admits_colors_and_normal_scratch_before_upload :: proc (t: ^testing.T)
{
	fixture: Renderer_Resource_Test_Fixture;
	renderer_resource_test_init(&fixture);
	defer scene.packet_destroy(&fixture.packet);
	// a closed tetrahedral piece has three exterior triangles and one planar
	// cap. both leaves retain the same full vertex stream, as observation does
	compound: scene.Geometry = fixture.packet.geometries[2];
	delete(compound.children);
	compound.children = make([]scene.Geometry_Child, 2);
	compound.children[0] = {geometry=1, pose=scene.IDENTITY, part=0};
	compound.children[1] = {geometry=2, pose=scene.IDENTITY, part=1};
	compound.minimum, compound.maximum = {}, {1, 1, 1};
	fixture.packet.geometries[1] = {kind=.Triangles, maximum={1, 1, 1},
		vertices=make([]scene.Vec3, 4), indices=make([]u32, 9)};
	fixture.packet.geometries[2] = {kind=.Triangles, maximum={1, 1, 1},
		vertices=make([]scene.Vec3, 4), indices=make([]u32, 3)};
	for vertex, index in ([4]scene.Vec3{{}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}})
	{
		fixture.packet.geometries[1].vertices[index] = vertex;
		fixture.packet.geometries[2].vertices[index] = vertex;
	}
	for index, item in ([9]u32{0, 1, 3, 0, 3, 2, 1, 2, 3})
	{
		fixture.packet.geometries[1].indices[item] = index;
	}
	for index, item in ([3]u32{0, 2, 1})
	{
		fixture.packet.geometries[2].indices[item] = index;
	}
	append(&fixture.packet.geometries, compound);
	fixture.packet.entities[2].geometry = 3;
	fixture.packet.entities[2].group = 1;
	for &geometry, index in fixture.packet.geometries
	{
		testing.expect_value(t, scene.geometry_admit(&geometry, index), scene.Status.Ok);
	}
	testing.expect_value(t, scene.frame_admit(&fixture.packet.frame, fixture.packet.entities[:], fixture.packet.geometries[:]), scene.Status.Ok);
	tracking: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracking, context.allocator);
	defer mem.tracking_allocator_destroy(&tracking);
	standard_budget, standard_gpu: u64;
	fixture.renderer.presentation = .Standard;
	{
		context.allocator = mem.tracking_allocator(&tracking);
		plan: rendering.Renderer_Resource_Plan;
		status: scene.Status = rendering.renderer_resources_plan(&plan, &fixture.renderer, &fixture.packet, 4<<20, 0);
		testing.expect_value(t, status, scene.Status.Ok);
		standard_budget, standard_gpu = fixture.renderer.required_bytes, plan.gpu_bytes;
		rendering.renderer_resources_discard(&plan, &fixture.renderer);
	}
	fixture.renderer.presentation = .Slice;
	before: Renderer_Resource_Test_Fixture = fixture;
	exterior: ^scene.Geometry = &fixture.packet.geometries[1];
	cap_mesh: ^scene.Geometry = &fixture.packet.geometries[2];
	color_bytes: u64 = u64(len(exterior.indices)+len(cap_mesh.indices))*size_of(rl.Color);
	normal_bytes: u64 = u64(max(len(exterior.vertices), len(cap_mesh.vertices)))*
		(size_of(scene.Vec3)+size_of(u32));
	sufficient: u64 = standard_budget+2*color_bytes+normal_bytes;
	{
		context.allocator = mem.tracking_allocator(&tracking);
		plan: rendering.Renderer_Resource_Plan;
		status: scene.Status = rendering.renderer_resources_plan(&plan, &fixture.renderer, &fixture.packet, sufficient-1, 0);
		testing.expect_value(t, status, scene.Status.Budget_Exceeded);
		testing.expect_value(t, fixture.renderer.required_bytes, sufficient);
		rendering.renderer_resources_discard(&plan, &fixture.renderer);
	}
	// the real CPU planner rejects before its caller can reach mesh upload. its
	// candidate tables are discarded, while displayed resources remain identical
	testing.expect(t, tracking.total_allocation_count > 0);
	testing.expect_value(t, tracking.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracking.allocation_map), 0);
	before.renderer.required_bytes = fixture.renderer.required_bytes;
	testing.expect_value(t, mem.compare_ptrs(&fixture, &before, size_of(Renderer_Resource_Test_Fixture)), 0);
	{
		context.allocator = mem.tracking_allocator(&tracking);
		plan: rendering.Renderer_Resource_Plan;
		status: scene.Status = rendering.renderer_resources_plan(&plan, &fixture.renderer, &fixture.packet, sufficient, 0);
		testing.expect_value(t, status, scene.Status.Ok);
		if status == .Ok
		{
			testing.expect_value(t, plan.gpu_bytes, standard_gpu+color_bytes);
			testing.expect_value(t, plan.meshes[0].vaoId, fixture.meshes[0].vaoId);
			testing.expect_value(t, plan.change_count, 3);
			for change in plan.changes[:plan.change_count]
			{
				testing.expect_value(t, change.demand, 2 if change.geometry == 0 else 1);
				testing.expect(t, change.capacity >= change.demand);
			}
		}
		rendering.renderer_resources_discard(&plan, &fixture.renderer);
	}
	testing.expect_value(t, tracking.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracking.allocation_map), 0);
	testing.expect_value(t, len(tracking.bad_free_array), 0);
	before.renderer.required_bytes = fixture.renderer.required_bytes;
	testing.expect_value(t, mem.compare_ptrs(&fixture, &before, size_of(Renderer_Resource_Test_Fixture)), 0);
}

@(test)
renderer_style_admission_counts_only_demanded_storage_and_peak :: proc (t: ^testing.T)
{
	geometries: [1]scene.Geometry = {{kind=.Box, size={1, 1, 1}}};
	batches: [rendering.STYLE_COUNT]rendering.Batch;
	renderer: rendering.Renderer = {mode=.Instanced, batches=batches[:], bytes=128};
	additional: u64;
	status: scene.Status;
	additional, status = rendering.renderer_style_budget(&renderer, len(geometries), 128);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, additional, u64(0));
	batches[3].count = 2;
	paired_bytes: u64 = 2*4*size_of([16]f32);
	additional, status = rendering.renderer_style_budget(&renderer, len(geometries), renderer.bytes+paired_bytes);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, additional, paired_bytes);
	for batch, style in batches
	{
		if style != 3
		{
			testing.expect_value(t, batch.count, 0);
			testing.expect_value(t, batch.buffer, u32(0));
		}
	}
	old: [1][16]f32;
	batches[3].transforms = old[:];
	batches[3].buffer = 9;
	renderer.bytes += 2*size_of([16]f32);
	renderer.gpu_bytes += size_of([16]f32);
	budget: u64 = renderer.bytes + 3*paired_bytes/4;
	additional, status = rendering.renderer_style_budget(&renderer, len(geometries), budget);
	testing.expect_value(t, status, scene.Status.Budget_Exceeded);
	testing.expect_value(t, additional, paired_bytes);
	testing.expect_value(t, batches[3].buffer, u32(9));
	testing.expect_value(t, raw_data(batches[3].transforms), raw_data(old[:]));
	batches[3].count = 0;
	additional, status = rendering.renderer_style_budget(&renderer, len(geometries), renderer.bytes);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, additional, u64(0));
	batches[3].count = 1;
	additional, status = rendering.renderer_style_budget(&renderer, len(geometries), renderer.bytes);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, additional, u64(0));
}

@(test)
renderer_slice_resources_preserve_first_surface_owner :: proc(t: ^testing.T)
{
	vertices: [3]scene.Vec3 = {{}, {1, 0, 0}, {0, 1, 0}};
	indices: [3]u32 = {0, 1, 2};
	triangle: scene.Geometry = {kind=.Triangles, vertices=vertices[:], indices=indices[:]};

	piece: [2]scene.Geometry_Child = {
		{geometry=0, part=0, pose=scene.IDENTITY},
		{geometry=1, part=1, pose=scene.IDENTITY},
	};
	nested: [1]scene.Geometry_Child = {{geometry=3, part=1, pose=scene.IDENTITY}};
	conflicting: [2]scene.Geometry_Child = {
		{geometry=0, part=1, pose=scene.IDENTITY},
		{geometry=2, part=1, pose=scene.IDENTITY},
	};
	packet: scene.Scene_Packet;
	defer delete(packet.geometries);
	defer delete(packet.entities);
	append(&packet.geometries, triangle, triangle, triangle,
		scene.Geometry{kind=.Compound, children=piece[:]},
		scene.Geometry{kind=.Compound, children=nested[:]},
		scene.Geometry{kind=.Compound, children=conflicting[:]});
	append(&packet.entities,
		scene.Entity{geometry=1, group=0}, scene.Entity{geometry=4, group=2},
		scene.Entity{geometry=2, group=5}, scene.Entity{geometry=3, group=6},
		scene.Entity{geometry=5, group=7}, scene.Entity{geometry=1, group=8});
	r: rendering.Renderer = {presentation=.Slice};
	{
		plan: rendering.Renderer_Resource_Plan;
		defer rendering.renderer_resources_discard(&plan, &r);
		if !testing.expect_value(t, rendering.renderer_resources_plan(&plan, &r, &packet, 4<<20, 0), scene.Status.Ok)
		{
			return;
		}
		for group, index in ([3]u32{6, 6, 5})
		{
			change: rendering.Renderer_Resource_Change = plan.changes[plan.slots[index]-1];
			testing.expect_value(t, change.slice_group, group);
			surface: slice_art.Slice_Surface = .Fracture if index == 1 else .Exterior;
			testing.expect_value(t, change.slice_surface, surface);
		}
	}
	resize(&packet.entities, 1);
	peak: u64;
	{
		plan: rendering.Renderer_Resource_Plan;
		defer rendering.renderer_resources_discard(&plan, &r);
		testing.expect_value(t, rendering.renderer_resources_plan(&plan, &r, &packet, 4<<20, 0), scene.Status.Invalid_Data);
		peak = r.required_bytes;
		if !testing.expect(t, peak > 0)
		{
			return;
		}
	}
	for budget in ([2]u64{peak-1, peak})
	{
		plan: rendering.Renderer_Resource_Plan;
		defer rendering.renderer_resources_discard(&plan, &r);
		expected: scene.Status = .Budget_Exceeded if budget < peak else .Invalid_Data;
		testing.expect_value(t, rendering.renderer_resources_plan(&plan, &r, &packet, budget, 0), expected);
		testing.expect_value(t, r.required_bytes, peak);
		if !testing.expect_value(t, plan.change_count, 1)
		{
			return;
		}
		testing.expect_value(t, plan.changes[0].mesh.vaoId, u32(0));
		testing.expect_value(t, plan.changes[0].mesh.vertices, nil);
	}
}
