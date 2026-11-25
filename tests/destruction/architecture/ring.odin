package destruction_architecture

import "core:math"
import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

Ring_Description :: struct
{
	segments: int,
	outer_radius, inner_radius, height: f32,
	density, bond_strength: f32,
	material: physics.Material,
}

ring_description_default :: proc "contextless" () -> Ring_Description
{
	return {segments=16, outer_radius=12, inner_radius=8, height=2.4,
		density=2400, bond_strength=100, material=physics.material_default()};
}

// a horizontal XZ ring extruded along Y. each piece is one trapezoid prism,
// with no overlapping sectors or geometry filling the central hole. 12 and 16
// are authored tessellations, not limits on later runtime fragments
// bond i lies on radial boundary i, joining sector i-1 (wrapped) to sector i
ring_create :: proc (
	kit: ^Asset_Kit, description: Ring_Description, allocator: mem.Allocator,
) -> physics.Status
{
	if (description.segments != 12 && description.segments != 16) ||
		!(description.inner_radius > 0 && description.outer_radius > description.inner_radius && description.outer_radius <= math.F32_MAX) ||
		!(description.height > 0 && description.height <= math.F32_MAX) ||
		!(description.density > 0 && description.density <= math.F32_MAX) ||
		!(description.bond_strength > 0 && description.bond_strength <= math.F32_MAX)
	{
		return .Invalid_Description;
	}
	count: int = description.segments;
	status: physics.Status = asset_kit_init(kit, count, count, allocator);
	if status != .Ok
	{
		return status;
	}
	chunks: [16]destruction.Chunk;
	bonds: [16]destruction.Bond;
	slots: [16]^cooking.Cooked_Hull;
	for interface, index in kit.interfaces
	{
		angle: f64 = 2 * math.PI * f64(index) / f64(count);
		cosine, sine: f64;
		cosine, sine = math.cos(angle), math.sin(angle);
		outer: physics.Vector3 = {f32(f64(description.outer_radius) * cosine), 0, f32(f64(description.outer_radius) * sine)};
		inner: physics.Vector3 = {f32(f64(description.inner_radius) * cosine), 0, f32(f64(description.inner_radius) * sine)};
		half_height: f32 = description.height * 0.5;
		interface.vertices[0] = {outer.x, -half_height, outer.z};
		interface.vertices[1] = {outer.x, half_height, outer.z};
		interface.vertices[2] = {inner.x, half_height, inner.z};
		interface.vertices[3] = {inner.x, -half_height, inner.z};
		normal: physics.Vector3 = {f32(-sine), 0, f32(cosine)};
		measure: destruction.Cut_Bond_Measure;
		measure_status: destruction.Cut_Bonds_Status;
		measure, measure_status = destruction.cut_bond_measure(interface.vertices, normal);
		if measure_status != .Ok || !(measure.area > 0 && measure.area <= f64(math.F32_MAX))
		{
			return .Invalid_Description;
		}
		bonds[index] = {a=destruction.Chunk_ID((index + count - 1) % count), b=destruction.Chunk_ID(index),
			centroid={f32(measure.centroid[0]), f32(measure.centroid[1]), f32(measure.centroid[2])},
			normal=normal, area=f32(measure.area), strength=description.bond_strength};
	}
	for index: int = 0; index < count; index += 1
	{
		points: [8]physics.Vector3;
		for point, vertex in kit.interfaces[index].vertices
		{
			points[vertex] = point;
		}
		for point, vertex in kit.interfaces[(index + 1) % count].vertices
		{
			points[4 + vertex] = point;
		}
		kit.hulls[index], status = cooking.cook_hull(&kit.ctx, points[:]);
		if status != .Ok
		{
			return status;
		}
		mass: f64 = cooking.fracture_recipe_volume(&kit.hulls[index].hull) * f64(description.density);
		if !(mass > 0 && mass <= f64(math.F32_MAX))
		{
			return .Invalid_Description;
		}
		slots[index] = &kit.hulls[index];
		chunks[index] = {local_pose=physics.pose(kit.hulls[index].center), mass=f32(mass),
			material=description.material, shape_slot=i32(index), parent=destruction.CHUNK_ID_NONE, support=.Support};
	}
	return asset_kit_finish(kit, chunks[:count], bonds[:count], slots[:count]);
}
