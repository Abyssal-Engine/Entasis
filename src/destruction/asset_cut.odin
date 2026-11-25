// conservative child selection for immutable convex-compound assets
package destruction

import "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Asset_Cut_Bounds :: struct
{
	lower, upper: physics.Vector3,
}

// prepared once for a stable immutable asset. the caller owns bounds, asset and
// every borrowed cooked hull. no live World borrow is held by this worker view
Asset_Cut_View :: struct
{
	asset: ^Asset,
	token: Fracture_Token,
	bounds: []Asset_Cut_Bounds,
}

Asset_Cut_Child :: struct
{
	chunk: Chunk_ID,
	kind: cooking.Convex_Cut_Kind,
	plane: cooking.Convex_Clip_Plane,
	transform_error: f64,
}

// the matrix uses the existing quaternion polynomial, evaluated in f64. the
// already validated f32 pose is unchanged. do not renormalize it independently
asset_cut_rotation :: proc "contextless" (q: physics.Quaternion) -> [3][3]f64
{
	x: f64 = f64(q.x);
	y: f64 = f64(q.y);
	z: f64 = f64(q.z);
	w: f64 = f64(q.w);
	return {
		{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
		{2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
		{2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)},
	};
}

// setup-only O(sum stored vertices) cache. padding lanes are not geometry.
// on failure backing may be overwritten. no view is published
asset_cut_view_prepare :: proc "contextless" (
	asset: ^Asset, token: Fracture_Token, backing: []Asset_Cut_Bounds,
) -> (Asset_Cut_View, Asset_Update_Status)
{
	if asset == nil || asset.state != .Ready
	{
		return {}, .Invalid_Source;
	}
	if len(backing) < len(asset.shape_slots)
	{
		return {}, .Capacity_Missing;
	}
	for cooked, slot in asset.shape_slots
	{
		hull: ^simulation.Convex_Hull = &cooked.hull;
		point: physics.Vector3 = simulation.convex_hull_get_point(hull, 0);
		bounds: Asset_Cut_Bounds = {lower=point, upper=point};
		for index: int = 1; index < int(hull.point_count); index += 1
		{
			point = simulation.convex_hull_get_point(hull, index);
			bounds.lower.x = min(bounds.lower.x, point.x);
			bounds.lower.y = min(bounds.lower.y, point.y);
			bounds.lower.z = min(bounds.lower.z, point.z);
			bounds.upper.x = max(bounds.upper.x, point.x);
			bounds.upper.y = max(bounds.upper.y, point.y);
			bounds.upper.z = max(bounds.upper.z, point.z);
		}
		backing[slot] = bounds;
	}
	return {asset=asset, token=token, bounds=backing[:len(asset.shape_slots)]}, .Ok;
}

// visits only requested sorted, unique member IDs. conservative candidates may
// yield No_Cut in the fracture job. strictly separated bounds need no topology or cooking job.
// all backing is disjoint from immutable inputs/other outputs. failure publishes
// count zero but invalidates prior output views, as with classification/clipping scratch
asset_cut_select :: proc "contextless" (
	view: Asset_Cut_View, current: Fracture_Token, plane: cooking.Convex_Clip_Plane,
	members: []Chunk_ID, output: []Asset_Cut_Child,
) -> (int, Asset_Update_Status)
{
	if view.asset == nil || view.asset.state != .Ready
	{
		return 0, .Invalid_Source;
	}
	if fracture_token_matches(view.token, current) == .Missing
	{
		return 0, .Stale;
	}
	if len(output) < len(members)
	{
		return 0, .Capacity_Missing;
	}
	if simulation.constraint_vector3_finite(plane.normal) == .Missing || !(abs(plane.offset) <= math.F64_MAX)
	{
		return 0, .Invalid_Plane;
	}
	normal: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	length: f64 = math.sqrt(cooking.convex_clip_dot64(normal, normal));
	if length == 0
	{
		return 0, .Invalid_Plane;
	}
	normal /= length;
	offset: f64 = plane.offset / length;
	if !(abs(offset) <= math.F64_MAX)
	{
		return 0, .Invalid_Plane;
	}
	for id, index in members
	{
		if id < 0 || int(id) >= len(view.asset.chunks) || (index > 0 && id <= members[index - 1])
		{
			return 0, .Invalid_Argument;
		}
		child: Chunk = view.asset.chunks[int(id)];
		if child.support != .Support
		{
			return 0, .Unsupported_Hierarchy;
		}
		bounds: Asset_Cut_Bounds = view.bounds[int(child.shape_slot)];
		lower: [3]f64 = {f64(bounds.lower.x), f64(bounds.lower.y), f64(bounds.lower.z)};
		upper: [3]f64 = {f64(bounds.upper.x), f64(bounds.upper.y), f64(bounds.upper.z)};
		center: [3]f64 = (lower + upper) * 0.5;
		extent: [3]f64 = (upper - lower) * 0.5;
		position: [3]f64 = {f64(child.local_pose.position.x), f64(child.local_pose.position.y), f64(child.local_pose.position.z)};
		rotation: [3][3]f64 = asset_cut_rotation(child.local_pose.orientation);
		local: [3]f64;
		for axis: int = 0; axis < 3; axis += 1
		{
			local[axis] = normal[0] * rotation[0][axis] + normal[1] * rotation[1][axis] + normal[2] * rotation[2][axis];
		}
		// anchor the narrowed plane at the box center, bounding angular rounding
		// by local extent rather than distance from the asset origin
		narrow: physics.Vector3 = {f32(local[0]), f32(local[1]), f32(local[2])};
		actual: [3]f64 = {f64(narrow.x), f64(narrow.y), f64(narrow.z)};
		delta: [3]f64 = actual - local;
		translated: [3]f64 = normal * position;
		local_offset: f64 = ((offset - translated[0]) - translated[1]) - translated[2];
		local_offset += cooking.convex_clip_dot64(delta, center);
		error: f64 = abs(delta[0]) * extent[0] + abs(delta[1]) * extent[1] + abs(delta[2]) * extent[2];
		scale: f64 = 2 * max(extent[0], max(extent[1], extent[2]));
		margin: f64 = error + 8 * f64(math.F32_EPSILON) * scale +
			64 * math.F64_EPSILON * (abs(offset) + abs(translated[0]) + abs(translated[1]) + abs(translated[2]) +
			abs(actual[0] * center[0]) + abs(actual[1] * center[1]) + abs(actual[2] * center[2]));
		if !(abs(local_offset) <= math.F64_MAX) || !(margin <= math.F64_MAX) || simulation.constraint_vector3_finite(narrow) == .Missing
		{
			return 0, .Invalid_Plane;
		}
		lo: f64 = -local_offset;
		hi: f64 = -local_offset;
		for axis: int = 0; axis < 3; axis += 1
		{
			a: f64 = actual[axis] * lower[axis];
			b: f64 = actual[axis] * upper[axis];
			lo += min(a, b);
			hi += max(a, b);
		}
		kind: cooking.Convex_Cut_Kind = .Split;
		if lo > margin
		{
			kind = .Front;
		}
		else if hi < -margin
		{
			kind = .Back;
		}
		output[index] = {chunk=id, kind=kind, plane={normal=narrow, offset=local_offset}, transform_error=error};
	}
	return len(members), .Ok;
}
