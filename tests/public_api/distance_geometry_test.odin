package public_api_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:testing"
import core_math "core:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Distance_Test_Scratch :: struct
{
	vertices: [512]simulation.Distance_Query_Vertex,
	faces: [1024]simulation.Distance_Query_Face,
	edges: [512]simulation.Distance_Query_Edge,
}

distance_test_scratch :: proc "contextless" (storage: ^Distance_Test_Scratch) -> simulation.Distance_Query_Scratch
{
	return {vertices=storage.vertices[:], faces=storage.faces[:], edges=storage.edges[:]};
}

@(test)
distance_geometry_sphere_witnesses_and_small_gaps :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	a: simulation.Sphere = {radius=1};
	b: simulation.Sphere = {radius=2};
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	for gap in ([4]f32{0.0001, 0.125, 3, 100})
	{
		result: simulation.Distance_Query_Result;
		result, status = simulation.distance_query_convex(&a, &b, simulation.SPHERE_TYPE_ID, simulation.SPHERE_TYPE_ID,
			physics.pose(), physics.pose({3+gap, 0, 0}), &simulation_value.shapes, settings);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		testing.expect_value(t, result.state, simulation.Distance_Query_State.Separated);
		testing.expect(t, abs(result.distance-gap) < 2e-5);
		testing.expect(t, math.vector3_distance(result.point_a, {1, 0, 0}) < 2e-5);
		testing.expect(t, abs(math.vector3_distance(result.point_a, result.point_b)-result.distance) < 2e-5);
		testing.expect(t, result.normal.x < -0.999);
	}
}

@(test)
distance_geometry_point_convex_inside_rotation_and_translation :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	box: simulation.Box = {half_width=1, half_height=2, half_length=3};
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	for origin in ([2]math.Vector3{{}, {100000, -50000, 100000}})
	{
		pose: simulation.Rigid_Pose = physics.pose(origin);
		pose.orientation = {0, 0, f32(core_math.sqrt(0.5)), f32(core_math.sqrt(0.5))};
		for offset in ([4]math.Vector3{{}, {0.25, 0.25, 0.25}, {4, 0, 0}, {0, 4, 0}})
		{
			point: math.Vector3 = math.vector3_add(origin, offset);
			result: simulation.Distance_Query_Result;
			result, status = simulation.distance_query_point(point, &box, simulation.BOX_TYPE_ID, pose, &simulation_value.shapes, settings);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			if offset.x < 1 && offset.y < 1
			{
				testing.expect_value(t, result.state, simulation.Distance_Query_State.Intersecting);
				testing.expect_value(t, result.point_b, point);
				testing.expect_value(t, result.normal, math.Vector3{});
			}
			else
			{
				expected: f32 = 2;
				if offset.y == 4
				{
					expected = 3;
				}
				testing.expect(t, abs(result.distance-expected) < 2e-4);
			}
		}
	}
}

@(test)
distance_geometry_penetration_translation_and_budget :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	box: simulation.Box = {half_width=1, half_height=1, half_length=1};
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	storage: Distance_Test_Scratch;
	scratch: simulation.Distance_Query_Scratch = distance_test_scratch(&storage);
	for offset in ([4]math.Vector3{{1.5, 0.1, 0.1}, {0, 0, 0}, {2, 0, 0}, {3, 0, 0}})
	{
		result: simulation.Distance_Query_Result;
		result, status = simulation.distance_query_convex(&box, &box, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID,
			physics.pose(), physics.pose(offset), &simulation_value.shapes, settings, .Penetration, scratch);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		if offset.x < 2
		{
			testing.expect_value(t, result.state, simulation.Distance_Query_State.Penetrating);
			testing.expect(t, abs(result.depth-(2-offset.x)) < 5e-5);
			moved: simulation.Distance_Query_Result;
			moved, status = simulation.distance_query_convex(&box, &box, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID,
				physics.pose(math.vector3_scale(result.normal, result.depth+settings.absolute_tolerance*2)),
				physics.pose(offset), &simulation_value.shapes, settings, .Penetration, scratch);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, moved.state != .Penetrating);
		}
		else
		{
			testing.expect_value(t, result.depth, f32(0));
		}
	}
	result: simulation.Distance_Query_Result;
	result, status = simulation.distance_query_convex(&box, &box, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID, physics.pose(), physics.pose(), &simulation_value.shapes, settings, .Penetration);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.state, simulation.Distance_Query_State.Unresolved);
	settings.maximum_iterations=1;
	result, status=simulation.distance_query_convex(&box, &box, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID, physics.pose(), physics.pose({0.8, 0.5, 0.3}), &simulation_value.shapes, settings, .Penetration, scratch);
	testing.expect_value(t, status, physics.Status.No_Convergence);
	testing.expect_value(t, result.state, simulation.Distance_Query_State.Unresolved);
}

@(test)
distance_geometry_boundaries_and_triangle :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status=physics.world_borrow_simulation(&world);
	triangle: simulation.Triangle={a={-1, 0, 0}, b={1, 0, 0}, c={0, 1, 0}};
	settings: simulation.Distance_Query_Settings=simulation.distance_query_settings_default();
	for point in ([3]math.Vector3{{0, 0.25, 2}, {0, 0.25, 0}, {3, 0, 0}})
	{
		result: simulation.Distance_Query_Result;
		result, status=simulation.distance_query_point(point, &triangle, simulation.TRIANGLE_TYPE_ID, physics.pose(), &simulation_value.shapes, settings);
		testing.expect_value(t, status, physics.Status.Ok);
		if point.z==2 || point.x==3
		{
			testing.expect(t, abs(result.distance-2)<1e-5);
		}
		if point.z==0 && point.x==0
		{
			testing.expect_value(t, result.point_b, point);
		}
	}
	for value in ([4]f32{0, -1, core_math.nan_f32(), core_math.inf_f32(1)})
	{
		settings.absolute_tolerance=value;
		testing.expect_value(t, simulation.distance_query_settings_validate(settings), physics.Status.Invalid_Argument);
	}
	settings=simulation.distance_query_settings_default();
	settings.relative_tolerance=core_math.nan_f32();
	testing.expect_value(t, simulation.distance_query_settings_validate(settings), physics.Status.Invalid_Argument);
}

@(test)
distance_geometry_box_grid_independent_distance_and_depth :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status=physics.world_borrow_simulation(&world);
	a: simulation.Box={half_width=1, half_height=0.7, half_length=1.3};
	b: simulation.Box={half_width=0.4, half_height=0.9, half_length=0.6};
	storage: Distance_Test_Scratch;
	scratch: simulation.Distance_Query_Scratch=distance_test_scratch(&storage);
	settings: simulation.Distance_Query_Settings=simulation.distance_query_settings_default();
	for i in 0..<500
	{
		offset: math.Vector3={f32(i%11)*0.37-1.85, f32((i/11)%11)*0.31-1.55, f32(i/121)*0.63-1.26};
		gx: f64=abs(f64(offset.x))-f64(a.half_width)-f64(b.half_width);
		gy: f64=abs(f64(offset.y))-f64(a.half_height)-f64(b.half_height);
		gz: f64=abs(f64(offset.z))-f64(a.half_length)-f64(b.half_length);
		expected: f64=core_math.sqrt(max(f64(0), gx)*max(f64(0), gx)+max(f64(0), gy)*max(f64(0), gy)+max(f64(0), gz)*max(f64(0), gz));
		result: simulation.Distance_Query_Result;
		result, status=simulation.distance_query_convex(&a, &b, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID, physics.pose(), physics.pose(offset), &simulation_value.shapes, settings, .Penetration, scratch);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		if expected>f64(settings.absolute_tolerance)
		{
			testing.expect_value(t, result.state, simulation.Distance_Query_State.Separated);
			testing.expect(t, abs(f64(result.distance)-expected)<3e-5);
		}
		else
		{
			depth: f64=min(-gx, min(-gy, -gz));
			testing.expect(t, abs(f64(result.depth)-depth)<4e-5);
		}
	}
}

@(test)
distance_geometry_contextual_native_support_and_callback_failure :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	state: Contextual_Shape_State={scale=1.5};
	contextual_type, native_type: physics.Shape_Type_ID;
	status: physics.Status;
	contextual_type, status=physics.custom_shape_register_contextual(&world, contextual_sphere_registration(&state));
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	native_type, status=physics.custom_shape_register(&world, physics.custom_shape_registration(Custom_Sphere, .Convex,
			custom_sphere_bounds, custom_sphere_inertia, custom_sphere_ray, custom_sphere_support));
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	simulation_value: ^simulation.Simulation;
	simulation_value, status=physics.world_borrow_simulation(&world);
	payload: Custom_Sphere={radius=1};
	settings: simulation.Distance_Query_Settings=simulation.distance_query_settings_default();
	storage: Distance_Test_Scratch;
	scratch: simulation.Distance_Query_Scratch=distance_test_scratch(&storage);
	for types in ([4][2]int{{int(native_type), int(native_type)}, {int(native_type), int(contextual_type)},
			{int(contextual_type), int(native_type)}, {int(contextual_type), int(contextual_type)}})
	{
		for offset in ([3]math.Vector3{{4, 3, 2}, {0.8, 0.5, 0.3}, {2, 1, 0}})
		{
			result: simulation.Distance_Query_Result;
			result, status=simulation.distance_query_convex(&payload, &payload, types[0], types[1], physics.pose(), physics.pose(offset), &simulation_value.shapes, settings, .Penetration, scratch);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			radius: f64=2;
			if types[0]==int(contextual_type)
			{
				radius+=0.5;
			}
			if types[1]==int(contextual_type)
			{
				radius+=0.5;
			}
			gap: f64=core_math.sqrt(f64(offset.x)*f64(offset.x)+f64(offset.y)*f64(offset.y)+f64(offset.z)*f64(offset.z))-radius;
			testing.expect(t, abs(f64(result.distance)-max(f64(0), gap))<1e-4);
			testing.expect(t, abs(f64(result.depth)-max(f64(0), -gap))<1e-4);
		}
	}
	state.failure=.Capacity_Missing;
	result: simulation.Distance_Query_Result;
	result, status=simulation.distance_query_convex(&payload, &payload, int(contextual_type), int(native_type), physics.pose(), physics.pose({5, 0, 0}), &simulation_value.shapes, settings);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.state, simulation.Distance_Query_State.Unresolved);
	state.failure=.Ok;
}

Distance_Late_Failure_State :: struct
{
	base: Contextual_Shape_State,
	calls: int,
	fail_after: int,
	injected_status: physics.Status,
}

distance_late_failure_support :: proc "contextless" (
	user_context, shape: rawptr, direction: ^math.Vector3,
	access: physics.Shape_Access, result: ^math.Vector3,
) -> physics.Status
{
	state: ^Distance_Late_Failure_State = cast(^Distance_Late_Failure_State)user_context;
	state.calls += 1;
	if state.calls == state.fail_after
	{
		return state.injected_status;
	}
	return contextual_shape_support_test(&state.base, shape, direction, access, result);
}

@(test)
distance_geometry_epa_preserves_late_callback_errors :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	state: Distance_Late_Failure_State = {base={scale=1}, fail_after=3};
	registration: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state.base);
	registration.user_context = &state;
	registration.support = distance_late_failure_support;
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register_contextual(&world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	simulation_value: ^simulation.Simulation;
	simulation_value, status = physics.world_borrow_simulation(&world);
	payload: Custom_Sphere = {radius=1};
	sphere: simulation.Sphere = {radius=1};
	storage: Distance_Test_Scratch;
	for failure in ([3]physics.Status{.Not_Found, .Capacity_Missing, .No_Convergence})
	{
		state.calls = 0;
		state.injected_status = failure;
		result: simulation.Distance_Query_Result;
		result, status = simulation.distance_query_convex(&payload, &sphere, int(type_id), simulation.SPHERE_TYPE_ID,
			physics.pose(), physics.pose(), &simulation_value.shapes, simulation.distance_query_settings_default(), .Penetration, distance_test_scratch(&storage));
		testing.expect_value(t, status, failure);
		testing.expect_value(t, state.calls, 3);
		testing.expect_value(t, result.state, simulation.Distance_Query_State.Unresolved);
	}
}

@(test)
distance_geometry_rotated_box_depth_matches_independent_sat :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	box: simulation.Box = {half_width=1, half_height=0.7, half_length=1.3};
	half: [3]f64 = {1, 0.7, 1.3};
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	storage: Distance_Test_Scratch;
	for i in 0..<64
	{
		angle: f32 = f32(i+1)*0.043;
		a: simulation.Rigid_Pose = physics.pose();
		b: simulation.Rigid_Pose = physics.pose({f32(i%7)*0.1-0.3, 0.2, -0.3});
		a.orientation = {0, 0, core_math.sin(angle), core_math.cos(angle)};
		b.orientation = {0, core_math.sin(angle*0.7), 0, core_math.cos(angle*0.7)};
		axes_a: [3]math.Vector3 = simulation.collision_pose_axes(a);
		axes_b: [3]math.Vector3 = simulation.collision_pose_axes(b);
		axes: [15]math.Vector3;
		for axis in 0..<3
		{
			axes[axis] = axes_a[axis];
			axes[axis+3] = axes_b[axis];
			for other in 0..<3
			{
				axes[6+axis*3+other] = math.vector3_cross(axes_a[axis], axes_b[other]);
			}
		}
		expected: f64 = core_math.F64_MAX;
		for axis in axes
		{
			length: f64 = core_math.sqrt(f64(axis.x)*f64(axis.x)+f64(axis.y)*f64(axis.y)+f64(axis.z)*f64(axis.z));
			if length < 1e-8
			{
				continue;
			}
			n: math.Vector3 = math.vector3_scale(axis, f32(1/length));
			radius: f64;
			for j in 0..<3
			{
				radius += half[j]*(abs(f64(math.vector3_dot(n, axes_a[j])))+abs(f64(math.vector3_dot(n, axes_b[j]))));
			}
			expected = min(expected, radius-abs(f64(math.vector3_dot(n, b.position))));
		}
		result: simulation.Distance_Query_Result;
		result, status = simulation.distance_query_convex(&box, &box, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID, a, b, &simulation_value.shapes, settings, .Penetration, distance_test_scratch(&storage));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		testing.expect_value(t, result.state, simulation.Distance_Query_State.Penetrating);
		testing.expect(t, abs(f64(result.depth)-expected)<2e-4);
	}
}

@(test)
distance_geometry_analytic_primitives_and_spheres :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	capsule: simulation.Capsule = {radius=0.7, half_length=1.2};
	cylinder: simulation.Cylinder = {radius=0.7, half_length=1.2};
	box: simulation.Box = {half_width=0.7, half_height=1.2, half_length=0.9};
	for i in 0..<320
	{
		point: math.Vector3 = {f32(i%13)*0.31-1.55, f32((i/13)%11)*0.37-1.85, f32(i/143)*0.71-0.71};
		for kind in 0..<3
		{
			shape: rawptr = &capsule;
			type_id: int = simulation.CAPSULE_TYPE_ID;
			x: f64 = f64(point.x);
			y: f64 = max(abs(f64(point.y))-f64(capsule.half_length), f64(0));
			z: f64 = f64(point.z);
			expected: f64 = max(core_math.sqrt(x*x+y*y+z*z)-f64(capsule.radius), f64(0));
			if kind == 1
			{
				shape = &cylinder;
				type_id = simulation.CYLINDER_TYPE_ID;
				radial: f64 = max(core_math.sqrt(x*x+z*z)-f64(cylinder.radius), f64(0));
				expected = core_math.sqrt(radial*radial+y*y);
			}
			else if kind == 2
			{
				shape = &box;
				type_id = simulation.BOX_TYPE_ID;
				x = max(abs(x)-f64(box.half_width), f64(0));
				z = max(abs(z)-f64(box.half_length), f64(0));
				expected = core_math.sqrt(x*x+y*y+z*z);
			}
			result: simulation.Distance_Query_Result;
			result, status = simulation.distance_query_point(point, shape, type_id, physics.pose(), &simulation_value.shapes, settings);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, abs(f64(result.distance)-expected)<3e-6);
			testing.expect_value(t, result.iterations, i32(0));
		}
	}
	a: simulation.Sphere = {radius=0.8};
	b: simulation.Sphere = {radius=1.4};
	for offset in ([5]math.Vector3{{}, {0.5, 0, 0}, {2.2, 0, 0}, {4, 1, -2}, {0, 0, -1}})
	{
		result: simulation.Distance_Query_Result;
		result, status = simulation.distance_query_convex(&a, &b, simulation.SPHERE_TYPE_ID, simulation.SPHERE_TYPE_ID, physics.pose(offset), physics.pose(), &simulation_value.shapes, settings, .Penetration);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.iterations, i32(0));
		length: f64 = core_math.sqrt(f64(offset.x)*f64(offset.x)+f64(offset.y)*f64(offset.y)+f64(offset.z)*f64(offset.z));
		testing.expect(t, abs(f64(result.depth)-max(f64(0), f64(a.radius)+f64(b.radius)-length))<2e-6);
		if result.state == .Penetrating
		{
			moved: simulation.Distance_Query_Result;
			moved, status = simulation.distance_query_convex(&a, &b, simulation.SPHERE_TYPE_ID, simulation.SPHERE_TYPE_ID,
				physics.pose(math.vector3_add(offset, math.vector3_scale(result.normal, result.depth))), physics.pose(), &simulation_value.shapes, settings, .Penetration);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, moved.state!=.Penetrating);
		}
	}
}

@(test)
distance_nested_point_queries_enclose_large_finite_offsets :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	status: physics.Status;
	sphere, inner, outer: physics.Shape_Handle;
	sphere, status = physics.shape_add(&world, physics.sphere(0.5));
	testing.expect_value(t, status, physics.Status.Ok);
	children: [1]physics.Compound_Child = {physics.compound_child(sphere, physics.pose())};
	inner, status = physics.shape_import_big_compound(&world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	children[0] = physics.compound_child(inner, physics.pose());
	outer, status = physics.shape_import_compound(&world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	for offset in ([2]f32{170141183460469231731687303715884105728.0, -170141183460469231731687303715884105728.0})
	{
		point: math.Vector3 = {offset, 0, 0};
		for shape in ([2]physics.Shape_Handle{inner, outer})
		{
			result: physics.Shape_Distance_Result;
			result, status = physics.shape_closest_point(&world, point, shape, physics.pose(point));
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, result.geometry.state, simulation.Distance_Query_State.Intersecting);
			testing.expect_value(t, result.geometry.distance, f32(0));
			testing.expect_value(t, result.geometry.point_a, point);
			testing.expect_value(t, result.geometry.point_b, point);
			testing.expect_value(t, result.child_b, i32(0));
		}
	}
	// the oracle transforms corners with an independently expanded f64 matrix
	bounds: [6]math.Bounding_Box = {
		{min={170141183460469231731687303715884105728.0, -2, 0}, max={170141183460469231731687303715884105728.0, 3, 0}},
		{min={-core_math.F32_MAX, -2, -3}, max={core_math.F32_MAX, 4, 5}},
		{min={-7, -5, -3}, max={-7, -5, -3}},
		{min={1, 2, 3}, max={4, 5, 6}},
		{min={core_math.F32_MAX, 0, 0}, max={core_math.F32_MAX, 0, 0}},
		{min={-core_math.F32_MAX, 0, 0}, max={-core_math.F32_MAX, 0, 0}},
	};
	poses: [6]simulation.Rigid_Pose = {
		{position={170141183460469231731687303715884105728.0, 0, 0}, orientation={0, 0, 0, 1}},
		{position={-170141183460469231731687303715884105728.0, 1, -2}, orientation={0.5, 0.5, 0.5, 0.5}},
		{position={-8, -6, -4}, orientation={0, 0, 1, 0}},
		{position={-3, 2, -1}, orientation={0, 0, 0.6, 0.8}},
		{position={-core_math.F32_MAX, 0, 0}, orientation={0, 0, 0, 1}},
		{position={core_math.F32_MAX, 0, 0}, orientation={0, 0, 0, 1}},
	};
	for source, index in bounds
	{
		pose: simulation.Rigid_Pose = poses[index];
		actual: math.Bounding_Box = simulation.query_hierarchy_local_bounds(source, pose);
		lower: [3]f64 = {f64(actual.min.x), f64(actual.min.y), f64(actual.min.z)};
		upper: [3]f64 = {f64(actual.max.x), f64(actual.max.y), f64(actual.max.z)};
		q: [4]f64 = {-f64(pose.orientation.x), -f64(pose.orientation.y), -f64(pose.orientation.z), f64(pose.orientation.w)};
		coefficients: [3][3]f64 = {
			{1-2*(q[1]*q[1]+q[2]*q[2]), 2*(q[0]*q[1]-q[3]*q[2]), 2*(q[0]*q[2]+q[3]*q[1])},
			{2*(q[0]*q[1]+q[3]*q[2]), 1-2*(q[0]*q[0]+q[2]*q[2]), 2*(q[1]*q[2]-q[3]*q[0])},
			{2*(q[0]*q[2]-q[3]*q[1]), 2*(q[1]*q[2]+q[3]*q[0]), 1-2*(q[0]*q[0]+q[1]*q[1])},
		};
		for corner in 0..<8
		{
			v: [3]f64 = {
				f64(source.min.x if corner&1 == 0 else source.max.x)-f64(pose.position.x),
				f64(source.min.y if corner&2 == 0 else source.max.y)-f64(pose.position.y),
				f64(source.min.z if corner&4 == 0 else source.max.z)-f64(pose.position.z),
			};
			for axis in 0..<3
			{
				expected: f64 = coefficients[axis][0]*v[0]+coefficients[axis][1]*v[1]+coefficients[axis][2]*v[2];
				testing.expect(t, lower[axis] <= expected && upper[axis] >= expected);
			}
		}
		if index == 4
		{
			testing.expect_value(t, actual.min.x, f32(core_math.F32_MAX));
			testing.expect_value(t, actual.max.x, core_math.inf_f32(1));
		}
		if index == 5
		{
			testing.expect_value(t, actual.min.x, core_math.inf_f32(-1));
			testing.expect_value(t, actual.max.x, f32(-core_math.F32_MAX));
		}
	}
	// pruning producers can already have lost finite endpoints or translation
	for input in 0..<3
	{
		source: math.Bounding_Box = {min={-1, -2, -3}, max={1, 2, 3}};
		pose: simulation.Rigid_Pose = physics.pose();
		if input == 0
		{
			source.max.x = core_math.inf_f32(1);
		}
		else if input == 1
		{
			source.min.x = core_math.inf_f32(-1);
		}
		else
		{
			pose.position.x = core_math.inf_f32(1);
		}
		actual: math.Bounding_Box = simulation.query_hierarchy_local_bounds(source, pose);
		testing.expect_value(t, actual.min.x, core_math.inf_f32(-1));
		testing.expect_value(t, actual.max.x, core_math.inf_f32(1));
		testing.expect(t, actual.min.y <= -2 && actual.max.y >= 2);
		testing.expect(t, actual.min.z <= -3 && actual.max.z >= 3);
	}
}

@(test)
distance_geometry_compound_nearest_matches_independent_sphere_union :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&world, physics.sphere(0.5));
	testing.expect_value(t, status, physics.Status.Ok);
	children: [37]physics.Compound_Child;
	for &child, i in children
	{
		child = physics.compound_child(shape, physics.pose({f32(i%7)*3-9, f32(i/7)*3-6, 0}));
	}
	handles: [2]physics.Shape_Handle;
	handles[0], status = physics.shape_import_compound(&world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	handles[1], status = physics.shape_import_big_compound(&world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	pose: simulation.Rigid_Pose = physics.pose({10000, -20000, 10000});
	pose.orientation = {0, 0, f32(core_math.sin(0.37)), f32(core_math.cos(0.37))};
	for handle in handles
	{
		payload: rawptr;
		batch: ^simulation.Shape_Batch;
		payload, batch, status = simulation.shape_registry_resolve(&simulation_value.shapes, handle);
		for i in 0..<100
		{
			local: math.Vector3 = {f32(i%10)*2.7-12.1, f32(i/10)*2.1-8.7, 0.5+f32(i%3)};
			point: math.Vector3 = simulation.rigid_pose_transform(local, pose);
			expected: f64 = core_math.F64_MAX;
			nearest: int;
			for child, j in children
			{
				center: math.Vector3 = simulation.rigid_pose_transform(child.local_position, pose);
				x: f64 = f64(point.x)-f64(center.x);
				y: f64 = f64(point.y)-f64(center.y);
				z: f64 = f64(point.z)-f64(center.z);
				distance: f64 = max(f64(0), core_math.sqrt(x*x+y*y+z*z)-0.5);
				if distance < expected
				{
					expected = distance;
					nearest = j;
				}
			}
			result: simulation.Distance_Query_Pair_Result;
			result, status = simulation.distance_query_shape_point(point, payload, int(simulation.typed_index_type(handle)), pose, &simulation_value.shapes, settings);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			testing.expect(t, abs(f64(result.geometry.distance)-expected)<0.003);
			testing.expect_value(t, result.child_b, i32(nearest));
		}
	}
	// stored order, not tree traversal order, determines equal-distance ties
	tie_children: [2]physics.Compound_Child = {physics.compound_child(shape, physics.pose({3, 0, 0})), physics.compound_child(shape, physics.pose({-3, 0, 0}))};
	tied: physics.Shape_Handle;
	tied, status = physics.shape_import_big_compound(&world, tie_children[:]);
	payload: rawptr;
	batch: ^simulation.Shape_Batch;
	payload, batch, status = simulation.shape_registry_resolve(&simulation_value.shapes, tied);
	result: simulation.Distance_Query_Pair_Result;
	result, status = simulation.distance_query_shape_point({}, payload, simulation.BIG_COMPOUND_TYPE_ID, physics.pose(), &simulation_value.shapes, settings);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.child_b, i32(0));
	testing.expect_value(t, result.geometry.distance, f32(2.5));
}

@(test)
distance_geometry_composite_pair_symmetry_and_leaf_witnesses :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&world, physics.sphere(0.5));
	children: [3]physics.Compound_Child = {
		physics.compound_child(shape, physics.pose({-4, 0, 0})), physics.compound_child(shape, physics.pose()), physics.compound_child(shape, physics.pose({4, 0, 0})),
	};
	handle: physics.Shape_Handle;
	handle, status = physics.shape_import_big_compound(&world, children[:]);
	payload: rawptr;
	batch: ^simulation.Shape_Batch;
	payload, batch, status = simulation.shape_registry_resolve(&simulation_value.shapes, handle);
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	for i in 0..<50
	{
		pose_b: simulation.Rigid_Pose = physics.pose({f32(i%10)*0.53, f32(i/10)*0.61+1.2, 0.2});
		expected: f32 = core_math.F32_MAX;
		for child_a in children
		{
			for child_b in children
			{
				delta: math.Vector3 = math.vector3_subtract(child_a.local_position, math.vector3_add(child_b.local_position, pose_b.position));
				expected = min(expected, max(f32(0), math.vector3_length(delta)-1));
			}
		}
		forward, reverse: simulation.Distance_Query_Pair_Result;
		forward, status = simulation.distance_query_shape_pair(payload, payload, simulation.BIG_COMPOUND_TYPE_ID, simulation.BIG_COMPOUND_TYPE_ID,
			physics.pose(), pose_b, &simulation_value.shapes, settings);
		testing.expect_value(t, status, physics.Status.Ok);
		reverse, status = simulation.distance_query_shape_pair(payload, payload, simulation.BIG_COMPOUND_TYPE_ID, simulation.BIG_COMPOUND_TYPE_ID,
			pose_b, physics.pose(), &simulation_value.shapes, settings);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(forward.geometry.distance-expected)<4e-6);
		testing.expect(t, abs(forward.geometry.distance-reverse.geometry.distance)<4e-6);
		testing.expect(t, abs(math.vector3_distance(forward.geometry.point_a, forward.geometry.point_b)-expected)<4e-6);
	}
}

@(test)
distance_geometry_mesh_two_sided_scaled_and_tree_pruning :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	triangles: [65]simulation.Triangle;
	for &triangle, i in triangles
	{
		x: f32 = f32(i)*4;
		triangle = {a={x-1, -1, 0}, b={x+1, -1, 0}, c={x, 1, 0}};
	}
	mesh: simulation.Mesh;
	testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], len(triangles), {-2, 3, 1}, &pool), simulation.Physics_Status.Ok);
	defer simulation.mesh_dispose(&mesh, &pool);
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	pose: simulation.Rigid_Pose = physics.pose({32, -16, 8});
	pose.orientation = {0, f32(core_math.sin(0.31)), 0, f32(core_math.cos(0.31))};
	for i in 0..<len(triangles)
	{
		for side in ([2]f32{-1, 1})
		{
			point: math.Vector3 = simulation.rigid_pose_transform({-f32(i)*8, -1, 2*side}, pose);
			result: simulation.Distance_Query_Pair_Result;
			result, status = simulation.distance_query_shape_point(point, &mesh, simulation.MESH_TYPE_ID, pose, &simulation_value.shapes, settings);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			testing.expect_value(t, result.child_b, i32(i));
			testing.expect(t, abs(result.geometry.distance-2)<1e-4);
			testing.expect(t, abs(math.vector3_distance(result.geometry.point_a, result.geometry.point_b)-2)<1e-4);
		}
	}
}

@(test)
distance_geometry_composite_correction_requeries_all_obstacles :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	x_wall, y_wall: physics.Shape_Handle;
	x_wall, status = physics.shape_add(&world, physics.box(2, 8, 8));
	y_wall, status = physics.shape_add(&world, physics.box(8, 2, 8));
	children: [2]physics.Compound_Child = {physics.compound_child(x_wall, physics.pose({-1, 0, 0})), physics.compound_child(y_wall, physics.pose({0, -1, 0}))};
	handles: [2]physics.Shape_Handle;
	handles[0], status = physics.shape_import_compound(&world, children[:]);
	handles[1], status = physics.shape_import_big_compound(&world, children[:]);
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	storage: Distance_Test_Scratch;
	box: simulation.Box = {half_width=0.5, half_height=0.5, half_length=0.5};
	for handle in handles
	{
		payload: rawptr;
		batch: ^simulation.Shape_Batch;
		payload, batch, status = simulation.shape_registry_resolve(&simulation_value.shapes, handle);
		correction: simulation.Distance_Query_Correction;
		correction, status = simulation.distance_query_depenetrate(&box, payload, simulation.BOX_TYPE_ID, int(simulation.typed_index_type(handle)),
			physics.pose(), physics.pose(), &simulation_value.shapes, settings, distance_test_scratch(&storage));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		testing.expect(t, correction.iterations>=2);
		testing.expect(t, correction.translation.x>=0.4999 && correction.translation.y>=0.4999);
		for child in children
		{
			obstacle: rawptr;
			obstacle, batch, status = simulation.shape_registry_resolve(&simulation_value.shapes, child.shape_index);
			result: simulation.Distance_Query_Result;
			result, status = simulation.distance_query_convex(&box, obstacle, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID,
				physics.pose(correction.translation), physics.pose(child.local_position), &simulation_value.shapes, settings, .Penetration, distance_test_scratch(&storage));
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, result.state!=.Penetrating);
		}
		correction, status = simulation.distance_query_depenetrate(&box, payload, simulation.BOX_TYPE_ID, int(simulation.typed_index_type(handle)),
			physics.pose(), physics.pose(), &simulation_value.shapes, settings, {});
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, correction.state, simulation.Distance_Query_State.Unresolved);
		limited: simulation.Distance_Query_Settings = settings;
		limited.maximum_iterations=1;
		correction, status = simulation.distance_query_depenetrate(&box, payload, simulation.BOX_TYPE_ID, int(simulation.typed_index_type(handle)),
			physics.pose(), physics.pose(), &simulation_value.shapes, limited, distance_test_scratch(&storage));
		testing.expect_value(t, status, physics.Status.No_Convergence);
		testing.expect_value(t, correction.translation, math.Vector3{});
	}
}

@(test)
distance_geometry_mesh_correction_respects_registered_sidedness :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	triangle: simulation.Triangle = {a={-8, -8, 0}, b={8, -8, 0}, c={0, 8, 0}};
	mesh: simulation.Mesh;
	testing.expect_value(t, simulation.mesh_create(&mesh, &triangle, 1, {1, 1, 1}, &pool), physics.Status.Ok);
	defer simulation.mesh_dispose(&mesh, &pool);
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	storage: Distance_Test_Scratch;
	sphere: simulation.Sphere = {radius=1};
	for z in ([2]f32{-0.5, 0.5})
	{
		correction: simulation.Distance_Query_Correction;
		correction, status = simulation.distance_query_depenetrate(&sphere, &mesh, simulation.SPHERE_TYPE_ID, simulation.MESH_TYPE_ID,
			physics.pose({0, 0, z}), physics.pose(), &simulation_value.shapes, settings, distance_test_scratch(&storage), &simulation_value.collision_tasks);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		if z < 0
		{
			testing.expect(t, correction.translation.z < -0.4999);
			result: simulation.Convex_Contact_Manifold;
			result, status = simulation.collision_task_registry_test_convex(&simulation_value.collision_tasks, simulation.SPHERE_TYPE_ID, simulation.TRIANGLE_TYPE_ID,
				&sphere, &triangle, physics.pose(math.vector3_add({0, 0, z}, correction.translation)), physics.pose(), 0, &simulation_value.shapes);
			testing.expect_value(t, status, physics.Status.Ok);
			for contact in result.contacts[:result.count]
			{
				testing.expect(t, contact.depth <= settings.absolute_tolerance);
			}
		}
		else
		{
			testing.expect_value(t, correction.translation, math.Vector3{});
		}
	}
	correction: simulation.Distance_Query_Correction;
	correction, status = simulation.distance_query_depenetrate(&sphere, &mesh, simulation.SPHERE_TYPE_ID, simulation.MESH_TYPE_ID,
		physics.pose({0, 0, -0.5}), physics.pose(), &simulation_value.shapes, settings, distance_test_scratch(&storage));
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, correction.state, simulation.Distance_Query_State.Unresolved);
}

@(test)
distance_geometry_custom_leaf_errors_and_pruned_support :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	state: Distance_Late_Failure_State = {base={scale=1}};
	registration: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state.base);
	registration.user_context = &state;
	registration.support = distance_late_failure_support;
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register_contextual(&world, registration);
	testing.expect_value(t, status, physics.Status.Ok);
	custom, ordinary: physics.Shape_Handle;
	custom, status = physics.custom_shape_add(&world, type_id, &Custom_Sphere{radius=1});
	testing.expect_value(t, status, physics.Status.Ok);
	ordinary, status = physics.shape_add(&world, physics.sphere(1));
	children: [2]physics.Compound_Child = {physics.compound_child(ordinary, physics.pose()), physics.compound_child(custom, physics.pose({100, 0, 0}))};
	handles: [2]physics.Shape_Handle;
	handles[0], status = physics.shape_import_compound(&world, children[:]);
	handles[1], status = physics.shape_import_big_compound(&world, children[:]);
	simulation_value: ^simulation.Simulation;
	simulation_value, status = physics.world_borrow_simulation(&world);
	for handle in handles
	{
		payload: rawptr;
		batch: ^simulation.Shape_Batch;
		payload, batch, status = simulation.shape_registry_resolve(&simulation_value.shapes, handle);
		state.calls=0;
		state.fail_after=1;
		state.injected_status=.Not_Found;
		result: simulation.Distance_Query_Pair_Result;
		result, status = simulation.distance_query_shape_point({2, 0, 0}, payload, int(simulation.typed_index_type(handle)), physics.pose(), &simulation_value.shapes, simulation.distance_query_settings_default());
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state.calls, 0);
		testing.expect_value(t, result.child_b, i32(0));
		probe: simulation.Sphere = {radius=0.5};
		result, status = simulation.distance_query_shape_pair(payload, &probe, int(simulation.typed_index_type(handle)), simulation.SPHERE_TYPE_ID,
			physics.pose(), physics.pose({4, 0, 0}), &simulation_value.shapes, simulation.distance_query_settings_default());
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state.calls, 0);
		testing.expect_value(t, result.child_a, i32(0));
		for failure in ([3]physics.Status{.Not_Found, .Capacity_Missing, .No_Convergence})
		{
			state.calls=0;
			state.injected_status=failure;
			result, status = simulation.distance_query_shape_point({102, 0, 0}, payload, int(simulation.typed_index_type(handle)), physics.pose(), &simulation_value.shapes, simulation.distance_query_settings_default());
			testing.expect_value(t, status, failure);
			testing.expect_value(t, result.geometry.state, simulation.Distance_Query_State.Unresolved);
		}
	}
}

@(test)
distance_geometry_hull_and_thin_triangle_scales :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	points: [8]math.Vector3 = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}};
	starts: [6]i32 = {0, 4, 8, 12, 16, 20};
	indices: [24]i32 = {0, 3, 2, 1, 4, 5, 6, 7, 0, 4, 7, 3, 1, 2, 6, 5, 0, 1, 5, 4, 3, 7, 6, 2};
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(&hull, &points[0], 8, &starts[0], 6, &indices[0], 24, &pool), physics.Status.Ok);
	defer simulation.convex_hull_dispose(&hull, &pool);
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	for point in ([4]math.Vector3{{}, {3, 2, -4}, {1, 0, 0}, {-2, -3, 4}})
	{
		result: simulation.Distance_Query_Result;
		result, status = simulation.distance_query_point(point, &hull, simulation.CONVEX_HULL_TYPE_ID, physics.pose(), &simulation_value.shapes, settings);
		testing.expect_value(t, status, physics.Status.Ok);
		x: f64 = max(abs(f64(point.x))-1, f64(0));
		y: f64 = max(abs(f64(point.y))-1, f64(0));
		z: f64 = max(abs(f64(point.z))-1, f64(0));
		testing.expect(t, abs(f64(result.distance)-core_math.sqrt(x*x+y*y+z*z))<3e-5);
	}
	for scale in ([3]f32{0.001, 1, 10000})
	{
		triangle: simulation.Triangle = {a={0, 0, 0}, b={scale, 0, 0}, c={scale, scale*0.001, 0}};
		point: math.Vector3 = {scale*0.75, scale*0.00025, scale*0.2};
		settings.absolute_tolerance = scale*1e-6;
		result: simulation.Distance_Query_Result;
		result, status = simulation.distance_query_point(point, &triangle, simulation.TRIANGLE_TYPE_ID, physics.pose(), &simulation_value.shapes, settings);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(result.distance-scale*0.2) < scale*2e-6);
		testing.expect(t, abs(result.point_b.z) < scale*1e-6);
	}
}

@(test)
distance_geometry_sphere_triangle_analytic_tangency_and_translation :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	sphere: physics.Sphere = physics.sphere(1);
	triangle: physics.Triangle = physics.triangle({-2, -2, 0}, {2, -2, 0}, {0, 2, 0});
	settings: simulation.Distance_Query_Settings = simulation.distance_query_settings_default();
	for angle in ([3]f32{0, 0.3, 0.7})
	{
		triangle_pose: physics.Rigid_Pose = physics.pose({100, -200, 10});
		triangle_pose.orientation = {0, f32(core_math.sin(angle)), 0, f32(core_math.cos(angle))};
		for z in ([7]f32{-3, -1, -0.5, 0, 0.5, 1, 3})
		{
			position: physics.Vector3 = simulation.rigid_pose_transform({0, 0, z}, triangle_pose);
			result, reverse: simulation.Distance_Query_Result;
			result, status = simulation.distance_query_convex(&sphere, &triangle, simulation.SPHERE_TYPE_ID, simulation.TRIANGLE_TYPE_ID,
				physics.pose(position), triangle_pose, &simulation_value.shapes, settings, .Penetration);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, result.iterations, i32(0));
			if abs(z)<1
			{
				testing.expect_value(t, result.state, simulation.Distance_Query_State.Penetrating);
				testing.expect(t, abs(result.depth-(1-abs(z)))<2e-5);
				moved: simulation.Distance_Query_Result;
				moved, status = simulation.distance_query_convex(&sphere, &triangle, simulation.SPHERE_TYPE_ID, simulation.TRIANGLE_TYPE_ID,
					physics.pose(math.vector3_add(position, math.vector3_scale(result.normal, result.depth))), triangle_pose, &simulation_value.shapes, settings, .Penetration);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect(t, moved.state!=.Penetrating);
			}
			reverse, status = simulation.distance_query_convex(&triangle, &sphere, simulation.TRIANGLE_TYPE_ID, simulation.SPHERE_TYPE_ID,
				triangle_pose, physics.pose(position), &simulation_value.shapes, settings, .Penetration);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, reverse.state, result.state);
			testing.expect_value(t, reverse.point_a, result.point_b);
			testing.expect_value(t, reverse.normal, math.vector3_negate(result.normal));
		}
	}
	// an interior projection must not be reconstructed by cancellation of
	// huge vertices. the unrepaired path returned a false 16,383-unit gap
	for scale in ([4]f32{1e-3, 1, 1e6, 1e20})
	{
		triangle = physics.triangle({-scale, -scale, 0}, {scale, -scale, 0}, {0, scale, 0});
		for z in ([3]f32{0, 1, 2})
		{
			result: simulation.Distance_Query_Result;
			result, status = simulation.distance_query_convex(&sphere, &triangle, simulation.SPHERE_TYPE_ID, simulation.TRIANGLE_TYPE_ID,
				physics.pose({0, 0, z}), physics.pose(), &simulation_value.shapes, settings, .Penetration);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, math.vector3_length(result.point_b)<settings.absolute_tolerance);
			testing.expect_value(t, result.state, simulation.Distance_Query_State.Penetrating if z==0 else (simulation.Distance_Query_State.Touching if z==1 else simulation.Distance_Query_State.Separated));
			testing.expect_value(t, result.depth, max(f32(0), 1-z));
			testing.expect_value(t, result.distance, max(f32(0), z-1));
			if z == 0
			{
				testing.expect_value(t, result.normal, math.Vector3{0, 0, 1});
			}
		}
	}
}
