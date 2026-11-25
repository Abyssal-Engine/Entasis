package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import core_math "core:math"
import "core:math/linalg"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
rotating_cube_angular_bounds_contain_swept_vertices :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	points: [8]math.Vector3;
	face_starts: [6]i32;
	face_indices: [24]i32;
	points, face_starts, face_indices, _ = cube_data();
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(
		&hull, raw_data(points[:]), len(points), raw_data(face_starts[:]), len(face_starts),
		raw_data(face_indices[:]), len(face_indices), &pool,
	), simulation.Physics_Status.Ok);
	defer _ = simulation.convex_hull_dispose(&hull, &pool);

	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(&hull, math.quaternion_identity());
	// the origin-centered inner sphere touches the faces, not the corners
	expect_near(t, bounds.maximum_radius - bounds.maximum_angular_expansion, 1, 8e-6);
	testing.expect(t, bounds.maximum_radius >= core_math.sqrt(f32(3)));
	angles: [10]f32 = {0, 1e-6, 0.01, 0.25, core_math.PI / 4, core_math.PI / 3, core_math.PI / 2, core_math.PI, 2 * core_math.PI, 8 * core_math.PI};
	axes: [4]math.Vector3 = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.6, 0.8, 0}};
	for angle_index: int = 0; angle_index < len(angles); angle_index += 1
	{
		angle: f32 = angles[angle_index];
		expansion: f32 = simulation.broad_phase_angular_bounds_expansion(
			angle, 1, bounds.maximum_radius, bounds.maximum_angular_expansion,
		);
		worst_violation: f32 = 0;
		for axis_index: int = 0; axis_index < len(axes); axis_index += 1
		{
			axis: math.Vector3 = axes[axis_index];
			for sample: int = 0; sample <= 64; sample += 1
			{
				rotation: math.Quaternion = math.quaternion_from_axis_angle(axis, angle * f32(sample) / 64);
				for point_index: int = 0; point_index < len(points); point_index += 1
				{
					point: math.Vector3 = points[point_index];
					rotated: math.Vector3 = math.quaternion_transform(point, rotation);
					worst_violation = max(worst_violation,
						bounds.min.x - expansion - rotated.x, rotated.x - bounds.max.x - expansion,
						bounds.min.y - expansion - rotated.y, rotated.y - bounds.max.y - expansion,
						bounds.min.z - expansion - rotated.z, rotated.z - bounds.max.z - expansion,
					);
				}
			}
		}
		testing.expectf(t, worst_violation <= 8e-6, "angle=%g expansion=%g violation=%g", angle, expansion, worst_violation);
	}
}

@(test)
hull_angular_bounds_mask_face_bundle_tails :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	// pyramids with 4..19 faces cover every tail count and multiple full bundles
	for sides: int = 3; sides <= 18; sides += 1
	{
		points: [19]math.Vector3;
		face_starts: [19]i32;
		face_indices: [72]i32;
		points[0] = {0, 0, 1};
		for side: int = 0; side < sides; side += 1
		{
			angle: f64 = 2 * core_math.PI * f64(side) / f64(sides);
			points[side + 1] = {f32(core_math.cos(angle)), f32(core_math.sin(angle)), -1};
			face_indices[side] = i32(sides - side);
			face_starts[side + 1] = i32(sides + 3 * side);
			face_indices[sides + 3 * side] = i32(side + 1);
			face_indices[sides + 3 * side + 1] = i32((side + 1) % sides + 1);
			face_indices[sides + 3 * side + 2] = 0;
		}
		hull: simulation.Convex_Hull;
		testing.expect_value(t, simulation.convex_hull_create(
			&hull, raw_data(points[:]), sides + 1, raw_data(face_starts[:]), sides + 1,
			raw_data(face_indices[:]), 4 * sides, &pool,
		), simulation.Physics_Status.Ok);
		bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(&hull, math.quaternion_identity());
		inner_radius: f64 = core_math.F64_MAX;
		outer_radius: f64 = 0;
		for face: int = 0; face <= sides; face += 1
		{
			start: int = int(face_starts[face]);
			a: math.Vector3 = points[face_indices[start]];
			b: math.Vector3 = points[face_indices[start + 1]];
			c: math.Vector3 = points[face_indices[start + 2]];
			ab: [3]f64 = {f64(b.x) - f64(a.x), f64(b.y) - f64(a.y), f64(b.z) - f64(a.z)};
			ac: [3]f64 = {f64(c.x) - f64(a.x), f64(c.y) - f64(a.y), f64(c.z) - f64(a.z)};
			normal: [3]f64 = {ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]};
			length: f64 = core_math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
			inner_radius = min(inner_radius, (normal[0] * f64(a.x) + normal[1] * f64(a.y) + normal[2] * f64(a.z)) / length);
			point: math.Vector3 = points[face];
			outer_radius = max(outer_radius, core_math.sqrt(f64(point.x) * f64(point.x) + f64(point.y) * f64(point.y) + f64(point.z) * f64(point.z)));
		}
		inferred_inner_radius: f64 = f64(bounds.maximum_radius) - f64(bounds.maximum_angular_expansion);
		tolerance: f64 = 32 * f64(core_math.F32_EPSILON) * outer_radius;
		testing.expectf(t, f64(bounds.maximum_radius) >= outer_radius, "outer radius underbound faces=%d", sides + 1);
		testing.expectf(t, inferred_inner_radius <= inner_radius, "inner radius overbound faces=%d", sides + 1);
		testing.expectf(t, inner_radius - inferred_inner_radius <= tolerance, "face tail changed inner radius faces=%d", sides + 1);
		testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
	}
}

@(test)
compound_angular_bounds_cover_offset_children :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	registry: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&registry, 8, &pool), simulation.Physics_Status.Ok);
	defer _ = simulation.shape_registry_dispose(&registry);
	sphere: simulation.Sphere = {radius=0.25};
	box: simulation.Box = {half_width=0.5, half_height=1, half_length=0.125};
	sphere_index: simulation.Typed_Index;
	box_index: simulation.Typed_Index;
	status: simulation.Physics_Status;
	sphere_index, status = simulation.shape_registry_add(&registry, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	box_index, status = simulation.shape_registry_add(&registry, simulation.BOX_TYPE_ID, &box);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	indices: [2]simulation.Typed_Index = {sphere_index, box_index};
	offsets: [4]math.Vector3 = {{}, {8, 0, 0}, {-8, 3, 2}, {0.25, -0.5, 0.75}};
	angles: [8]f32 = {0, 1e-6, 0.015, core_math.PI / 3, core_math.PI / 2, core_math.PI, 2 * core_math.PI, 7 * core_math.PI};
	axes: [3]math.Vector3 = {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
	// independent f64 matrices and analytic sphere extents do not reuse the bounds implementation
	for kind: int = 0; kind < len(indices); kind += 1
	{
		for offset_index: int = 0; offset_index < len(offsets); offset_index += 1
		{
			children: [2]simulation.Compound_Child;
			children[0] = {
				local_position=offsets[offset_index], local_orientation=math.quaternion_from_axis_angle({0, 0, 1}, 0.31),
				shape_index=indices[kind],
			};
			children[1] = children[0];
			children[1].local_position = math.vector3_add(children[0].local_position, {0, 0.75, -0.25});
			for child_count: int = 1; child_count <= 2; child_count += 1
			{
				compound: simulation.Compound;
				big: simulation.Big_Compound;
				testing.expect_value(t, simulation.compound_create(&compound, &children[0], child_count, &pool), simulation.Physics_Status.Ok);
				testing.expect_value(t, simulation.big_compound_create(&big, &children[0], child_count, &registry, &pool), simulation.Physics_Status.Ok);
				for axis: int = 0; axis < len(axes); axis += 1
				{
					start_angle: f32 = 0.37 * f32(axis);
					orientation: math.Quaternion = math.quaternion_from_axis_angle(axes[axis], start_angle);
					initial: [2]simulation.Shape_Bounds;
					initial[0], status = simulation.compound_bounds(&compound, orientation, &registry);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					initial[1] = simulation.big_compound_bounds(&big, orientation);
					axis64: linalg.Vector3f64 = {f64(axes[axis].x), f64(axes[axis].y), f64(axes[axis].z)};
					child_rotation: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(f32(0.31)), {0, 0, 1});
					for angle_index: int = 0; angle_index < len(angles); angle_index += 1
					{
						for representation: int = 0; representation < len(initial); representation += 1
						{
							bounds: simulation.Shape_Bounds = initial[representation];
							expansion: f32 = simulation.broad_phase_angular_bounds_expansion(
								angles[angle_index], 1, bounds.maximum_radius, bounds.maximum_angular_expansion,
							);
							minimum: [3]f64 = {f64(bounds.min.x) - f64(expansion), f64(bounds.min.y) - f64(expansion), f64(bounds.min.z) - f64(expansion)};
							maximum: [3]f64 = {f64(bounds.max.x) + f64(expansion), f64(bounds.max.y) + f64(expansion), f64(bounds.max.z) + f64(expansion)};
							worst_violation: f64 = 0;
							for sample: int = 0; sample <= 64; sample += 1
							{
								rotation: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(start_angle) + f64(angles[angle_index]) * f64(sample) / 64, axis64);
								for child_index: int = 0; child_index < child_count; child_index += 1
								{
									position: math.Vector3 = children[child_index].local_position;
									offset: linalg.Vector3f64 = {f64(position.x), f64(position.y), f64(position.z)};
									point_count: int = 1;
									extent: f64 = f64(sphere.radius);
									if kind == 1
									{
										point_count = 8;
										extent = 0;
									}
									for corner: int = 0; corner < point_count; corner += 1
									{
										point: linalg.Vector3f64;
										if kind == 1
										{
											point = {f64(2 * (corner & 1) - 1) * f64(box.half_width), f64(2 * ((corner >> 1) & 1) - 1) * f64(box.half_height), f64(2 * ((corner >> 2) & 1) - 1) * f64(box.half_length)};
										}
										rotated: linalg.Vector3f64 = rotation * (offset + child_rotation * point);
										for component: int = 0; component < 3; component += 1
										{
											worst_violation = max(worst_violation, minimum[component] - rotated[component] + extent, rotated[component] + extent - maximum[component]);
										}
									}
								}
							}
							testing.expectf(t, worst_violation <= 2e-5 * max(1, f64(bounds.maximum_radius)),
								"kind=%d offset=%d children=%d axis=%d angle=%g representation=%d violation=%g",
								kind, offset_index, child_count, axis, angles[angle_index], representation, worst_violation);
						}
					}
				}
				testing.expect_value(t, simulation.big_compound_dispose(&big, &pool), simulation.Physics_Status.Ok);
				testing.expect_value(t, simulation.compound_dispose(&compound, &pool), simulation.Physics_Status.Ok);
			}
		}
	}
}

@(test)
triangle_mesh_angular_bounds_cover_offset_origins :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	registry: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&registry, 8, &pool), simulation.Physics_Status.Ok);
	defer _ = simulation.shape_registry_dispose(&registry);
	base: [3]simulation.Triangle = {
		{a={0, -0.25, 0}, b={0.25, 0.25, 0}, c={-0.25, 0.25, 0}},
		{a={-0.5, 0, -0.25}, b={0.5, 0.5, 0.75}, c={0.25, -0.5, 0.25}},
		{a={0.25, -0.75, 0.5}, b={-0.25, 0.25, 1}, c={0.75, 0.5, -0.5}},
	};
	offsets: [3]math.Vector3 = {{}, {8, 0, 0}, {-3, 4, -2}};
	scales: [4]math.Vector3 = {{1, 1, 1}, {2, 0.5, 1.5}, {-2, 0.5, 1.5}, {-0.5, -1.5, -2}};
	counts: [2]int = {1, 3};
	axes: [2]linalg.Vector3f64 = {{0, 0, 1}, {0.6, 0.8, 0}};
	angles: [8]f32 = {0, 1e-6, 0.015, core_math.PI / 3, core_math.PI / 2, core_math.PI, 2 * core_math.PI, 7 * core_math.PI};
	timesteps: [3]f32 = {0, 1.0 / 60.0, 1};
	for offset_index: int = 0; offset_index < len(offsets); offset_index += 1
	{
		triangles: [3]simulation.Triangle;
		for index: int = 0; index < len(triangles); index += 1
		{
			triangles[index] = {
				a=math.vector3_add(base[index].a, offsets[offset_index]),
				b=math.vector3_add(base[index].b, offsets[offset_index]),
				c=math.vector3_add(base[index].c, offsets[offset_index]),
			};
		}
		for scale_index: int = 0; scale_index < len(scales); scale_index += 1
		{
			scale: math.Vector3 = scales[scale_index];
			points: [3][3]linalg.Vector3f64;
			indices: [3]simulation.Typed_Index;
			for index: int = 0; index < len(triangles); index += 1
			{
				scaled: simulation.Triangle = {
					a=math.vector3_multiply(triangles[index].a, scale),
					b=math.vector3_multiply(triangles[index].b, scale),
					c=math.vector3_multiply(triangles[index].c, scale),
				};
				status: simulation.Physics_Status;
				indices[index], status = simulation.shape_registry_add(&registry, simulation.TRIANGLE_TYPE_ID, &scaled);
				testing.expect_value(t, status, simulation.Physics_Status.Ok);
				vertices: [3]math.Vector3 = {triangles[index].a, triangles[index].b, triangles[index].c};
				for vertex: int = 0; vertex < len(vertices); vertex += 1
				{
					point: math.Vector3 = vertices[vertex];
					points[index][vertex] = {f64(point.x) * f64(scale.x), f64(point.y) * f64(scale.y), f64(point.z) * f64(scale.z)};
				}
			}
			for count_index: int = 0; count_index < len(counts); count_index += 1
			{
				count: int = counts[count_index];
				mesh: simulation.Mesh;
				testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], count, scale, &pool), simulation.Physics_Status.Ok);
				for index: int = 0; index < count; index += 1
				{
					testing.expect_value(t, mesh.triangles.memory[index], triangles[index]);
				}
				for pose_index: int = 0; pose_index < 2; pose_index += 1
				{
					start_angle: f32 = f32(pose_index) * 0.37;
					orientation: math.Quaternion = math.quaternion_from_axis_angle({0, 1, 0}, start_angle);
					initial_rotation: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(start_angle), {0, 1, 0});
					for representation: int = 0; representation <= count; representation += 1
					{
						bounds: simulation.Shape_Bounds;
						first: int = 0;
						end: int = count;
						if representation == 0
						{
							bounds = simulation.mesh_bounds(&mesh, orientation);
						}
						else
						{
							first = representation - 1;
							end = representation;
							status: simulation.Physics_Status;
							bounds, status = simulation.shape_registry_compute_bounds(&registry, indices[first], orientation);
							testing.expect_value(t, status, simulation.Physics_Status.Ok);
						}
						minimum: linalg.Vector3f64 = {f64(bounds.min.x), f64(bounds.min.y), f64(bounds.min.z)};
						maximum: linalg.Vector3f64 = {f64(bounds.max.x), f64(bounds.max.y), f64(bounds.max.z)};
						expected_minimum: linalg.Vector3f64 = {core_math.F64_MAX, core_math.F64_MAX, core_math.F64_MAX};
						expected_maximum: linalg.Vector3f64 = {-core_math.F64_MAX, -core_math.F64_MAX, -core_math.F64_MAX};
						radius: f64 = 0;
						for index: int = first; index < end; index += 1
						{
							for vertex: int = 0; vertex < 3; vertex += 1
							{
								point: linalg.Vector3f64 = points[index][vertex];
								radius = max(radius, core_math.sqrt(linalg.dot(point, point)));
								rotated: linalg.Vector3f64 = initial_rotation * point;
								for component: int = 0; component < 3; component += 1
								{
									expected_minimum[component] = min(expected_minimum[component], rotated[component]);
									expected_maximum[component] = max(expected_maximum[component], rotated[component]);
								}
							}
						}
						tolerance: f64 = 32 * f64(core_math.F32_EPSILON) * max(1, radius);
						testing.expect(t, abs(f64(bounds.maximum_radius) - radius) <= tolerance);
						for component: int = 0; component < 3; component += 1
						{
							testing.expect(t, abs(minimum[component] - expected_minimum[component]) <= tolerance);
							testing.expect(t, abs(maximum[component] - expected_maximum[component]) <= tolerance);
						}
						// sample f64 matrices over the interval, not the production quaternion or chord implementation
						for axis: int = 0; axis < len(axes); axis += 1
						{
							for timestep: int = 0; timestep < len(timesteps); timestep += 1
							{
								dt: f32 = timesteps[timestep];
								for angle_index: int = 0; angle_index < len(angles); angle_index += 1
								{
									speed: f32 = angles[angle_index];
									if dt > 0
									{
										speed /= dt;
									}
									expansion: f32 = simulation.broad_phase_angular_bounds_expansion(speed, dt, bounds.maximum_radius, bounds.maximum_angular_expansion);
									sweep: f32 = simulation.sweep_angular_bounds_expansion(speed, dt, bounds.maximum_radius, bounds.maximum_angular_expansion);
									testing.expect_value(t, expansion, sweep);
									worst_violation: f64 = 0;
									for sample: int = 0; sample <= 64; sample += 1
									{
										rotation: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(speed) * f64(dt) * f64(sample) / 64, axes[axis]) * initial_rotation;
										for index: int = first; index < end; index += 1
										{
											for vertex: int = 0; vertex < 3; vertex += 1
											{
												rotated: linalg.Vector3f64 = rotation * points[index][vertex];
												for component: int = 0; component < 3; component += 1
												{
													worst_violation = max(worst_violation, minimum[component] - f64(expansion) - rotated[component], rotated[component] - maximum[component] - f64(expansion));
												}
											}
										}
									}
									testing.expectf(t, worst_violation <= tolerance,
										"triangle/mesh offset=%d scale=%d count=%d pose=%d representation=%d axis=%d dt=%g angle=%g violation=%g",
										offset_index, scale_index, count, pose_index, representation, axis, dt, angles[angle_index], worst_violation);
								}
							}
						}
					}
				}
				testing.expect_value(t, simulation.mesh_dispose(&mesh, &pool), simulation.Physics_Status.Ok);
			}
		}
	}
}
