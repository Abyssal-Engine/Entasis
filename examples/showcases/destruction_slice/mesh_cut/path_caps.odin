package mesh_cut

import "core:slice"

Path_Joint_Order :: struct
{
	frame: ^Path_Frame,
	contours: ^Contours,
}

path_joint_order :: proc(a, b: int, data: rawptr) -> slice.Ordering
{
	owner: ^Path_Joint_Order = (^Path_Joint_Order)(data);
	return slice.cmp(path_coordinates(owner.frame, owner.contours.points[a]).z,
		path_coordinates(owner.frame, owner.contours.points[b]).z);
}

// both neighboring sectors use every original bend point in the same depth order
path_close_joint :: proc(frame: ^Path_Frame, source, target: ^Contours, joint, sector: int, budget: ^Output_Budget = nil) -> Status
{
	for point in source.points
	{
		if identity: int = path_seam_joint(frame, point); identity == joint
		{
			status: Status;
			_, status = contour_point(target, point, budget=budget);
			if status != .Ok
			{
				return status;
			}
		}
	}
	if len(target.points) > len(frame.cap_indices)/2
	{
		return .Out_Of_Memory;
	}
	degree: []int = frame.cap_indices[:len(target.points)];
	for &value in degree
	{
		value = 0;
	}
	for edge in target.segments
	{
		if .Front in edge.sides && .Back in edge.sides
		{
			degree[edge.a] += 1;
			degree[edge.b] += 1;
		}
	}
	order: []int = frame.cap_indices[len(target.points):2*len(target.points)];
	order_count: int;
	for point, index in target.points
	{
		if identity: int = path_seam_joint(frame, point); identity == joint
		{
			order[order_count], order_count = index, order_count+1;
		}
	}
	owner: Path_Joint_Order = {frame, target};
	slice.sort_by_cmp_with_data(order[:order_count], path_joint_order, &owner);
	inside: int;
	previous: int = -1;
	for index in order[:order_count]
	{
		if previous >= 0 && inside != 0
		{
			a, b: int = previous, index;
			if joint == sector
			{
				a, b = b, a;
			}
			status: Status = contour_segment(target, target.points[a], target.points[b], {.Front, .Back}, budget=budget);
			if status != .Ok
			{
				return status;
			}
		}
		inside = (inside+degree[index])%2;
		previous = index;
	}
	return .Ok if inside == 0 else .Invalid_Geometry;
}

// decorative open chains cannot close a body section through an unrelated joint
path_contours_prune :: proc(frame: ^Path_Frame, contours: ^Contours, sector: int = -1) -> Status
{
	if len(contours.points) > len(frame.cap_indices)
	{
		return .Out_Of_Memory;
	}
	degree: []int = frame.cap_indices[:len(contours.points)];
	for &value in degree
	{
		value = 0;
	}
	for &edge in contours.segments
	{
		if !(.Front in edge.sides && .Back in edge.sides)
		{
			edge.sides = {};
			continue;
		}
		degree[edge.a] += 1;
		degree[edge.b] += 1;
	}
	for
	{
		removed: int;
		for &edge in contours.segments
		{
			if edge.sides == {}
			{
				continue;
			}
			for index in ([2]int{edge.a, edge.b})
			{
				if degree[index] != 1
				{
					continue;
				}
				if joint: int = path_seam_joint(frame, contours.points[index]); sector >= 0 && joint >= 0 && (joint == sector || joint == sector+1)
				{
					continue;
				}
				edge.sides = {};
				degree[edge.a] -= 1;
				degree[edge.b] -= 1;
				removed += 1;
				break;
			}
		}
		if removed == 0
		{
			break;
		}
	}
	return .Ok;
}

path_sector_cap :: proc(frame: ^Path_Frame, source: ^Contours, sector: int, part: Part,
	front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	contours: Contours = {tolerance=source.tolerance};
	defer contours_destroy(&contours);
	for edge in source.segments
	{
		if !(.Front in edge.sides && .Back in edge.sides)
		{
			continue;
		}
		a, b: [3]f32 = source.points[edge.a], source.points[edge.b];
		joints: [2]int = {-1, -1};
		progress: [2]f64;
		for point, index in ([2][3]f32{a, b})
		{
			coordinate: [3]f64 = path_coordinates(frame, point);
			progress[index] = coordinate.x/coordinate.z;
			if joint: int = path_seam_joint(frame, point); joint >= 0
			{
				joints[index], progress[index] = joint, frame.points[joint].u;
			}
		}
		// joint edges are reconstructed by parity from the non-joint boundaries
		if joints[0] >= 0 && joints[0] == joints[1]
		{
			continue;
		}
		if (sector > 0 && min(progress[0], progress[1]) < frame.points[sector].u) ||
			(sector+2 < len(frame.points) && max(progress[0], progress[1]) > frame.points[sector+1].u)
		{
			continue;
		}
		status: Status = contour_segment(&contours, a, b, edge.sides, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	status: Status = path_contours_prune(frame, &contours, sector);
	if status != .Ok
	{
		return status;
	}
	if sector > 0
	{
		status = path_close_joint(frame, source, &contours, sector, sector, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	if sector+2 < len(frame.points)
	{
		status = path_close_joint(frame, source, &contours, sector+1, sector, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	normal: [3]f32 = path_normal(frame, sector);
	return contours_cap(&contours, {normal=normal, offset=f64(normal.x)*frame.origin.x+
		f64(normal.y)*frame.origin.y+f64(normal.z)*frame.origin.z, part=part}, front, back, budget=budget);
}

// triangulate each finite sector after its shared ray boundaries are complete
path_caps :: proc(frame: ^Path_Frame, contours: ^Contours, part: Part,
	front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	status: Status = path_contours_prune(frame, contours);
	if status != .Ok
	{
		return status;
	}
	for sector: int = 0; sector+1 < len(frame.points); sector += 1
	{
		status = path_sector_cap(frame, contours, sector, part, front, back, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}
