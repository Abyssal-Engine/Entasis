package destruction

import "base:intrinsics"
import "core:math"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

Cut_Partition_Plane :: struct
{
	normal: [3]f64,
	offset, tolerance: f64,
}

Cut_Partition_Output :: struct
{
	workspace: Cut_Bonds_Workspace,
	bond_count, interface_count, vertex_count: int,
}

cut_partition_bond_geometry :: proc "contextless" (
	partition: Asset_Member_Partition,
) -> cooking.Fracture_Bond_Geometry
{
	stages: int = partition.outside_count;
	geometry: Asset_Partition_Geometry = partition.geometry;
	return {
		nodes=geometry.nodes[:1 + 2 * stages], steps=geometry.steps[:stages], cut_refs=geometry.cuts[:stages],
		excluded_leaf=i32(2 * stages),
	};
}

cut_partition_bonds_layout :: proc "contextless" (
	asset: ^Asset, interfaces: []Bond_Interface, partition: Asset_Member_Partition,
	asset_update_status: ^Asset_Update_Status = nil,
) -> (Cut_Bonds_Layout, cooking.Fracture_Bond_Layout, Cut_Bonds_Status)
{
	if asset_update_status != nil
	{
		asset_update_status^ = .Ok;
	}
	if asset == nil || asset.state != .Ready
	{
		return {}, {}, .Invalid_Source;
	}
	if len(interfaces) != len(asset.bonds)
	{
		return {}, {}, .Invalid_Interface;
	}
	current: Fracture_Token;
	stages: int = len(partition.publications);
	if stages > 0
	{
		current = partition.publications[0].token;
	}
	status: Asset_Update_Status = asset_partition_geometry(asset, current, partition);
	if asset_update_status != nil
	{
		asset_update_status^ = status;
	}
	if status != .Ok
	{
		return {}, {}, .Invalid_Argument;
	}
	outside: int = partition.outside_count;
	cohesive_capacity: int = outside * (outside - 1) / 2;
	limit: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	vertex_limit: int = limit / size_of(physics.Vector3);
	if cohesive_capacity > limit / size_of(Bond) - len(asset.bonds)
	{
		return {}, {}, .Capacity_Missing;
	}
	cap_layout: cooking.Fracture_Bond_Layout;
	if cohesive_capacity > 0
	{
		status: cooking.Fracture_Bond_Status;
		cap_layout, status = cooking.fracture_bond_geometry_layout(cut_partition_bond_geometry(partition), cohesive_capacity);
		if status != .Ok
		{
			return {}, {}, .Capacity_Missing;
		}
	}
	ring_words: int = cohesive_capacity * size_of(cooking.Fracture_Bond_Ring) / size_of(u64);
	if ring_words + outside > limit / size_of(u64) - cap_layout.word_count ||
		(cohesive_capacity > 0 && cap_layout.polygon_vertices > vertex_limit / cohesive_capacity)
	{
		return {}, {}, .Capacity_Missing;
	}
	layout: Cut_Bonds_Layout = {
		bonds=len(asset.bonds) + cohesive_capacity,
		vertices=cohesive_capacity * cap_layout.polygon_vertices,
		cap_words=cap_layout.word_count + ring_words + outside,
	};
	for bond, index in asset.bonds
	{
		count: int = len(interfaces[index].vertices);
		if count < 3
		{
			return {}, {}, .Invalid_Interface;
		}
		if count > vertex_limit - outside
		{
			return {}, {}, .Capacity_Missing;
		}
		if bond.a == partition.source || bond.b == partition.source
		{
			layout.edits += 1;
			layout.bonds += outside - 1;
			if outside > 0
			{
				if count + outside > (vertex_limit - layout.vertices) / outside
				{
					return {}, {}, .Capacity_Missing;
				}
				layout.vertices += outside * (count + outside);
				layout.clip_vertices = max(layout.clip_vertices, 2 * (count + outside));
			}
		}
		else
		{
			layout.vertices += count;
		}
		if layout.vertices > vertex_limit - layout.clip_vertices
		{
			return {}, {}, .Capacity_Missing;
		}
	}
	layout.vertices += layout.clip_vertices;
	layout.interfaces = layout.bonds;
	if layout.edits > limit / size_of(Asset_Bond_Edit) || layout.bonds > limit / size_of(Bond) ||
		layout.interfaces > limit / size_of(Bond_Interface) || layout.vertices > limit / size_of(physics.Vector3)
	{
		return {}, {}, .Capacity_Missing;
	}
	return layout, cap_layout, .Ok;
}

// size the acquired workspace after the actual partition is collected. each
// clipped original ring can gain one vertex per splitting plane. a cap
// intersection adds at most the vertices of its two convex inputs
cut_partition_bonds_storage_layout :: proc "contextless" (
	asset: ^Asset, interfaces: []Bond_Interface, partition: Asset_Member_Partition,
	asset_update_status: ^Asset_Update_Status = nil,
) -> (Cut_Bonds_Layout, Cut_Bonds_Status)
{
	layout: Cut_Bonds_Layout;
	status: Cut_Bonds_Status;
	layout, _, status = cut_partition_bonds_layout(asset, interfaces, partition, asset_update_status);
	return layout, status;
}

cut_partition_append_interface :: proc "contextless" (
	output: ^Cut_Partition_Output, vertices: []physics.Vector3, numerics: Cut_Bond_Numerics = .Partition,
)
{
	output.workspace.interfaces[output.interface_count] = {vertices=vertices, numerics=numerics};
	output.interface_count += 1;
	output.vertex_count += len(vertices);
}

cut_partition_plane :: proc "contextless" (job: ^Fracture_Job, pose: physics.Rigid_Pose) -> Cut_Partition_Plane
{
	request_normal: physics.Vector3 = job.request.plane.normal;
	request: [3]f64 = {f64(request_normal.x), f64(request_normal.y), f64(request_normal.z)};
	normalized: [3]f64 = job.classification.normal;
	rotation: [3][3]f64 = asset_cut_rotation(pose.orientation);
	normal: [3]f64 = {
		cooking.convex_clip_dot64(rotation[0], normalized),
		cooking.convex_clip_dot64(rotation[1], normalized),
		cooking.convex_clip_dot64(rotation[2], normalized),
	};
	length: f64 = math.sqrt(cooking.convex_clip_dot64(normal, normal));
	normal /= length;
	center: [3]f64 = {f64(pose.position.x), f64(pose.position.y), f64(pose.position.z)};
	offset: f64 = job.request.plane.offset / math.sqrt(cooking.convex_clip_dot64(request, request));
	return {
		normal=normal, offset=offset / length + cooking.convex_clip_dot64(normal, center),
		tolerance=job.classification.tolerance / length,
	};
}

// distribute a shared original interface across the same outside frontier as
// its selected solid. the inside remainder continues through the later planes.
// its final chip area participates in conservation and contributes no bonds
cut_partition_ring :: proc "contextless" (
	original: Bond, partition: Asset_Member_Partition, chunk_count: int, vertices: []physics.Vector3,
	measure: Cut_Bond_Measure, areas: []f64, scratch: [2][]physics.Vector3, output: ^Cut_Partition_Output,
) -> Cut_Bonds_Status
{
	start: int = output.bond_count;
	total: f64;
	inside: []physics.Vector3 = vertices;
	back_index: int;
	for node, leaf in partition.leaves[:partition.outside_count]
	{
		child_node: cooking.Fracture_Recipe_Node = partition.geometry.nodes[int(node)];
		parent: cooking.Fracture_Recipe_Node = partition.geometry.nodes[int(child_node.parent)];
		plane: Cut_Partition_Plane = cut_partition_plane(partition.publications[int(child_node.created_by)].job, parent.local_pose);
		origin_dot: [3]f64 = plane.normal * measure.origin;
		offset: f64 = ((plane.offset - origin_dot[0]) - origin_dot[1]) - origin_dot[2];
		absolute_normal: [3]f64 = {abs(plane.normal[0]), abs(plane.normal[1]), abs(plane.normal[2])};
		narrowing: f64 = cooking.convex_clip_dot64(absolute_normal, measure.narrowing);
		tolerance: f64 = max(max(plane.tolerance, narrowing), 8 * f64(math.F32_EPSILON) * measure.scale) +
			16 * math.F64_EPSILON * (abs(plane.offset) + abs(origin_dot[0]) + abs(origin_dot[1]) + abs(origin_dot[2]));
		sides: u8;
		for point in inside
		{
			distance: f64 = cut_bond_distance(point, measure.origin, plane.normal, offset);
			if distance > tolerance
			{
				sides |= 1;
			}
			else if distance < -tolerance
			{
				sides |= 2;
			}
		}
		if sides == 0
		{
			// a coplanar boundary belongs to material opposite its outward normal
			alignment: f64 = cooking.convex_clip_dot64(plane.normal, measure.normal);
			if original.b == partition.source
			{
				alignment = -alignment;
			}
			if abs(alignment) <= 8 * f64(math.F32_EPSILON)
			{
				return .Ambiguous_Cut;
			}
			sides = 2 if alignment > 0 else 1;
		}
		if sides == 2
		{
			continue;
		}
		capacity: int = len(inside) + 1;
		front: []physics.Vector3 = output.workspace.vertices[output.vertex_count:output.vertex_count + capacity];
		if sides == 3
		{
			front_count, back_count: int;
			status: Cut_Bonds_Status;
			front_count, status = cut_bond_half(inside, front, measure, plane.normal, offset, tolerance, .Front);
			if status != .Ok
			{
				return status;
			}
			back_count, status = cut_bond_half(inside, scratch[back_index], measure, plane.normal, offset, tolerance, .Back);
			if status != .Ok
			{
				return status;
			}
			front = front[:front_count];
			inside = scratch[back_index][:back_count];
			back_index = 1 - back_index;
		}
		else
		{
			intrinsics.mem_copy_non_overlapping(raw_data(front), raw_data(inside), len(inside) * size_of(physics.Vector3));
			front = front[:len(inside)];
			inside = nil;
		}
		half: Cut_Bond_Measure;
		status: Cut_Bonds_Status;
		half, status = cut_bond_measure(front, original.normal, measure.scale, .Partition);
		if status != .Ok
		{
			return .Narrowing_Failure if status == .Nonplanar_Interface || status == .Nonconvex_Interface else status;
		}
		child: Chunk_ID = asset_partition_chunk(chunk_count, partition.source, leaf);
		replacement: Bond = original;
		if original.a == partition.source
		{
			replacement.a = child;
		}
		else
		{
			replacement.b = child;
		}
		replacement.centroid = {f32(half.centroid[0]), f32(half.centroid[1]), f32(half.centroid[2])};
		actual: [3]f64 = {f64(replacement.centroid.x), f64(replacement.centroid.y), f64(replacement.centroid.z)};
		for axis: int = 0; axis < 3; axis += 1
		{
			centroid_tolerance: f64 = max(8 * f64(math.F32_EPSILON) * half.scale, 0.5 * measure.narrowing[axis]);
			if !(abs(actual[axis] - half.centroid[axis]) <= centroid_tolerance)
			{
				return .Narrowing_Failure;
			}
		}
		areas[output.bond_count - start] = half.area;
		total += half.area;
		output.workspace.bonds[output.bond_count] = replacement;
		output.bond_count += 1;
		cut_partition_append_interface(output, front);
		if inside == nil
		{
			break;
		}
	}
	if inside != nil
	{
		chip: Cut_Bond_Measure;
		status: Cut_Bonds_Status;
		chip, status = cut_bond_measure(inside, original.normal, measure.scale, .Partition);
		if status != .Ok
		{
			return .Narrowing_Failure if status == .Nonplanar_Interface || status == .Nonconvex_Interface else status;
		}
		total += chip.area;
	}
	tolerance: f64 = 32 * f64(math.F32_EPSILON) * measure.scale * measure.scale +
		64 * math.F64_EPSILON * f64(len(vertices)) * measure.scale * measure.scale;
	if abs(total - measure.area) > tolerance
	{
		return .Narrowing_Failure;
	}
	denominator: f64 = max(measure.area, total);
	remaining_area: f64 = f64(original.area);
	remaining_strength: f64 = f64(original.strength);
	for &replacement, index in output.workspace.bonds[start:output.bond_count]
	{
		proportional_area: f64 = f64(original.area) * areas[index] / denominator;
		replacement.area = revision_health_narrow(min(areas[index], min(remaining_area, proportional_area)));
		replacement.strength = revision_health_narrow(min(remaining_strength,
			f64(original.strength) * f64(replacement.area) / f64(original.area)));
		if !(replacement.area > 0 && replacement.strength > 0)
		{
			return .Sliver;
		}
		remaining_area -= f64(replacement.area);
		remaining_strength -= f64(replacement.strength);
	}
	return .Ok;
}

cut_partition_cohesion :: proc (
	asset: ^Asset, partition: Asset_Member_Partition, cohesion: f32,
	cap_layout: cooking.Fracture_Bond_Layout, backing: []u64, rings: []cooking.Fracture_Bond_Ring,
	output: ^Cut_Partition_Output,
) -> Cut_Bonds_Status
{
	workspace: cooking.Fracture_Bond_Workspace;
	status: cooking.Fracture_Bond_Status;
	workspace, status = cooking.fracture_bond_geometry_bind(cap_layout, backing);
	if status != .Ok
	{
		return .Capacity_Missing;
	}
	vertices: []physics.Vector3 = output.workspace.vertices[output.vertex_count:];
	pairs: u64 = u64(cap_layout.faces) * u64(cap_layout.faces) / 2;
	edge_tests: u64 = u64(cap_layout.polygon_vertices) * u64(cap_layout.polygon_vertices / 2);
	if edge_tests > 0 && pairs > max(u64) / edge_tests
	{
		return .Capacity_Missing;
	}
	clip_tests: u64 = pairs * edge_tests;
	bonds: []cooking.Fracture_Bond;
	report: cooking.Fracture_Bond_Report;
	bonds, report = cooking.fracture_bond_geometry_prepare(cut_partition_bond_geometry(partition), cohesion,
		&workspace, {pairs=pairs, clip_tests=clip_tests}, {rings=rings, vertices=vertices});
	if report.status != .Ok
	{
		#partial switch report.status
		{
			case .Invalid_Argument:
				return .Invalid_Argument;
			case .Capacity_Missing, .Work_Exceeded:
				return .Capacity_Missing;
			case .Unrepresentable:
				return .Narrowing_Failure;
			case:
				return .Ambiguous_Cut;
		}
	}
	for bond, index in bonds
	{
		ring: cooking.Fracture_Bond_Ring = rings[index];
		start: int = ring.start;
		polygon: []physics.Vector3 = vertices[start:start + ring.count];
		// a new cohesive interface is reused as a source ring on the next cut.
		// admit its narrowed asset-frame vertices before publishing the bond
		_, measured := cut_bond_measure(polygon, bond.normal, numerics=.Partition);
		if measured != .Ok
		{
			return .Narrowing_Failure if measured == .Nonplanar_Interface || measured == .Nonconvex_Interface else measured;
		}
		output.workspace.bonds[output.bond_count] = {
			a=asset_partition_chunk(len(asset.chunks), partition.source, int(partition.geometry.nodes[int(bond.a)].created_by)),
			b=asset_partition_chunk(len(asset.chunks), partition.source, int(partition.geometry.nodes[int(bond.b)].created_by)),
			centroid=bond.centroid, normal=bond.normal, area=bond.area, strength=bond.strength,
		};
		output.bond_count += 1;
		cut_partition_append_interface(output, polygon);
	}
	return .Ok;
}

// interface preparation borrows the published chain and its source. output uses
// the same next-Bond_ID order as asset_revision_create_partition. partition area
// can be below the ring measurement when it carries a conserved parent budget
@(private)
cut_partition_bonds_prepare :: proc (
	asset: ^Asset, interfaces: []Bond_Interface,
	partition: Asset_Member_Partition, cohesion: f32, workspace: Cut_Bonds_Workspace,
	cap_workspace: []u64, asset_update_status: ^Asset_Update_Status = nil,
) -> (Cut_Bonds_Result, Cut_Bonds_Status)
{
	if asset_update_status != nil
	{
		asset_update_status^ = .Ok;
	}
	if !(cohesion > 0 && cohesion <= math.F32_MAX)
	{
		return {}, .Invalid_Argument;
	}
	layout: Cut_Bonds_Layout;
	cap_layout: cooking.Fracture_Bond_Layout;
	status: Cut_Bonds_Status;
	layout, cap_layout, status = cut_partition_bonds_layout(asset, interfaces, partition, asset_update_status);
	if status != .Ok
	{
		return {}, status;
	}
	if len(workspace.edits) < layout.edits || len(workspace.bonds) < layout.bonds ||
		len(workspace.interfaces) < layout.interfaces || len(workspace.vertices) < layout.vertices ||
		len(cap_workspace) < layout.cap_words
	{
		return {}, .Capacity_Missing;
	}
	ring_start: int = cap_layout.word_count;
	areas_start: int = layout.cap_words - partition.outside_count;
	rings: []cooking.Fracture_Bond_Ring = ([^]cooking.Fracture_Bond_Ring)(raw_data(cap_workspace[ring_start:areas_start]))[:cap_layout.bonds];
	areas: []f64 = ([^]f64)(raw_data(cap_workspace[areas_start:]))[:partition.outside_count];
	output_limit: int = layout.vertices - layout.clip_vertices;
	scratch_size: int = layout.clip_vertices / 2;
	scratch: [2][]physics.Vector3 = {
		workspace.vertices[output_limit:output_limit + scratch_size],
		workspace.vertices[output_limit + scratch_size:layout.vertices],
	};
	output: Cut_Partition_Output = {workspace=workspace};
	output.workspace.vertices = workspace.vertices[:output_limit];
	edit_count: int;
	for original, id in asset.bonds
	{
		vertices: []physics.Vector3 = interfaces[id].vertices;
		incident := original.a == partition.source || original.b == partition.source;
		if !incident
		{
			to: []physics.Vector3 = output.workspace.vertices[output.vertex_count:output.vertex_count + len(vertices)];
			intrinsics.mem_copy_non_overlapping(raw_data(to), raw_data(vertices), len(vertices) * size_of(physics.Vector3));
			cut_partition_append_interface(&output, to, interfaces[id].numerics);
			continue;
		}
		start: int = output.bond_count;
		if partition.outside_count > 0
		{
			measure: Cut_Bond_Measure;
			measure, status = cut_bond_measure(vertices, original.normal, numerics=.Partition);
			if status != .Ok
			{
				return {}, status;
			}
			area_difference: f64 = f64(original.area) - measure.area;
			area_tolerance: f64 = 64 * f64(math.F32_EPSILON) * measure.area;
			if interfaces[id].numerics == .Partition
			{
				area_tolerance += measure.area_error;
			}
			else
			{
				area_difference = abs(area_difference);
			}
			if area_difference > area_tolerance
			{
				return {}, .Invalid_Interface;
			}
			status = cut_partition_ring(original, partition, len(asset.chunks), vertices, measure, areas, scratch, &output);
			if status != .Ok
			{
				return {}, status;
			}
		}
		workspace.edits[edit_count] = {bond=Bond_ID(id), replacements=workspace.bonds[start:output.bond_count]};
		edit_count += 1;
	}
	cohesive_start: int = output.bond_count;
	if cap_layout.bonds > 0
	{
		status = cut_partition_cohesion(asset, partition, cohesion, cap_layout, cap_workspace[:ring_start], rings, &output);
		if status != .Ok
		{
			return {}, status;
		}
	}
	return {
		edits=workspace.edits[:edit_count], cohesive_bonds=workspace.bonds[cohesive_start:output.bond_count],
		interfaces=workspace.interfaces[:output.interface_count],
	}, .Ok;
}
