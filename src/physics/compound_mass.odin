package physics

import math "entasis:math"
import memory "entasis:memory"

import simulation "entasis:internal/simulation"

// Compound_Builder is a caller-owned zero-allocation view over child and mass
// arrays. the arrays must have equal nonzero lengths and remain valid for the
// duration of each builder operation
Compound_Builder :: struct
{
	children: []Compound_Child,
	masses:   []f32,
}

// Compound_Build_Result contains a registered shape and mass properties. when
// recentering is requested, center is the compound-local offset subtracted from
// every child local position before registration
Compound_Build_Result :: struct
{
	shape:   Shape_Handle,
	inertia: Body_Inertia,
	center:  Vector3,
}

// compound_builder binds caller-owned child and mass arrays without allocation
compound_builder :: #force_inline proc "contextless" (
	children: []Compound_Child, masses: []f32,
) -> Compound_Builder
{
	return {children=children, masses=masses};
}

@(private)
compound_builder_proxy :: #force_inline proc "contextless" (
	builder: Compound_Builder,
) -> (simulation.Compound, Status)
{
	if len(builder.children) <= 0 || len(builder.children) != len(builder.masses)
	{
		return {}, .Invalid_Description;
	}
	for mass in builder.masses
	{
		if !shape_mass_is_valid(mass)
		{
			return {}, .Invalid_Description;
		}
	}
	return {
		children=memory.Buffer(simulation.Compound_Child){
			memory=raw_data(builder.children),
			length=i32(len(builder.children)),
			id=-1,
		},
	}, .Ok;
}

// compound_center_of_mass computes the weighted center and inverse total mass
// without allocating or mutating children
compound_center_of_mass :: proc "contextless" (
	builder: Compound_Builder,
) -> (center: Vector3, inverse_mass: f32, status: Status)
{
	proxy, proxy_status := compound_builder_proxy(builder);
	if proxy_status != .Ok
	{
		return {}, 0, proxy_status;
	}
	return simulation.compound_center_of_mass(
		&proxy, raw_data(builder.masses), len(builder.masses),
	);
}

// compound_inertia_weighted computes mass properties around the current child
// origin. it performs no allocation and does not modify the builder
compound_inertia_weighted :: proc "contextless" (
	world: ^World, builder: Compound_Builder,
) -> (Body_Inertia, Status)
{
	proxy, proxy_status := compound_builder_proxy(builder);
	if proxy_status != .Ok
	{
		return {}, proxy_status;
	}
	registry, registry_status := shape_registry_from_world(world);
	if registry_status != .Ok
	{
		return {}, registry_status;
	}
	return simulation.compound_inertia_weighted(
		&proxy, registry, raw_data(builder.masses), len(builder.masses),
	);
}

// compound_inertia_weighted_recenter computes mass properties about the center
// of mass and subtracts that center from every caller-owned child position
compound_inertia_weighted_recenter :: proc "contextless" (
	world: ^World, builder: Compound_Builder,
) -> (Body_Inertia, Vector3, Status)
{
	proxy, proxy_status := compound_builder_proxy(builder);
	if proxy_status != .Ok
	{
		return {}, {}, proxy_status;
	}
	registry, registry_status := shape_registry_from_world(world);
	if registry_status != .Ok
	{
		return {}, {}, registry_status;
	}
	return simulation.compound_inertia_weighted_recenter(
		&proxy, registry, raw_data(builder.masses), len(builder.masses),
	);
}

// compound_build_dynamic optionally recenters caller-owned children, computes
// weighted inertia, and registers a standard Compound in one owner-thread call
compound_build_dynamic :: proc (
	world: ^World,
	builder: Compound_Builder,
	recenter: bool = true,
) -> (Compound_Build_Result, Status)
{
	result := Compound_Build_Result{shape=shape_handle_invalid()};
	if recenter
	{
		inertia, center, status := compound_inertia_weighted_recenter(world, builder);
		if status != .Ok
		{
			return result, status;
		}
		result.inertia = inertia;
		result.center = center;
	}
	else
	{
		inertia, status := compound_inertia_weighted(world, builder);
		if status != .Ok
		{
			return result, status;
		}
		result.inertia = inertia;
	}
	shape, status := shape_import_compound(world, builder.children);
	if status != .Ok
	{
		return result, status;
	}
	result.shape = shape;
	return result, .Ok;
}

// big_compound_build_dynamic performs the same weighted mass calculation and
// registers a tree-accelerated Big_Compound. it is intended for larger child
// counts whose local queries benefit from an internal tree
big_compound_build_dynamic :: proc (
	world: ^World,
	builder: Compound_Builder,
	recenter: bool = true,
) -> (Compound_Build_Result, Status)
{
	result := Compound_Build_Result{shape=shape_handle_invalid()};
	if recenter
	{
		inertia, center, status := compound_inertia_weighted_recenter(world, builder);
		if status != .Ok
		{
			return result, status;
		}
		result.inertia = inertia;
		result.center = center;
	}
	else
	{
		inertia, status := compound_inertia_weighted(world, builder);
		if status != .Ok
		{
			return result, status;
		}
		result.inertia = inertia;
	}
	shape, status := shape_import_big_compound(world, builder.children);
	if status != .Ok
	{
		return result, status;
	}
	result.shape = shape;
	return result, .Ok;
}

// prepared child tensors are ordinary (not inverse) mass-weighted tensors in
// the same frame as local_position. preparation has already applied each
// child's local orientation. this value path needs no World or shape registry
Compound_Mass_Child :: struct
{
	local_position: Vector3,
	mass: f32,
	inertia_tensor: Symmetric3x3,
}

Compound_Mass_Properties :: struct
{
	center: Vector3,
	mass: f32,
	inertia: Body_Inertia,
	inertia_tensor: Symmetric3x3,
}

// used when preparing externally supplied tensors and after new arithmetic.
// scale before the positive-definiteness test so determinant range alone does
// not reject a representable tensor. positive mass is admitted separately
compound_mass_tensor_validate :: proc "contextless" (tensor: Symmetric3x3) -> Status
{
	values: [6]f32 = {tensor.xx, tensor.yx, tensor.yy, tensor.zx, tensor.zy, tensor.zz};
	for value in values
	{
		if simulation.constraint_finite(value) == .Missing
		{
			return .Invalid_Description;
		}
	}
	scale: f64 = f64(max(tensor.xx, max(tensor.yy, tensor.zz)));
	if scale <= 0
	{
		return .Invalid_Description;
	}
	xx: f64 = f64(tensor.xx) / scale;
	yx: f64 = f64(tensor.yx) / scale;
	yy: f64 = f64(tensor.yy) / scale;
	zx: f64 = f64(tensor.zx) / scale;
	zy: f64 = f64(tensor.zy) / scale;
	zz: f64 = f64(tensor.zz) / scale;
	if xx <= 0 || xx * yy - yx * yx <= 0 ||
		xx * (yy * zz - zy * zy) + yx * (zy * zx - yx * zz) + zx * (yx * zy - yy * zx) <= 0
	{
		return .Invalid_Description;
	}
	return .Ok;
}

// both inputs must already be finite and positive definite. this checks the
// actual f32 inverse against its ordinary tensor, including weak inertia axes.
// it does not compute another inverse or impose an absolute tensor scale floor
compound_mass_inverse_validate :: proc "contextless" (
	tensor, inverse: Symmetric3x3,
) -> Status
{
	// finite positive-definite output alone is insufficient for a rotated
	// ill-conditioned shard. admit the actual inverse only if T * inverse(T)
	// is the identity within the physical preparation budget. f64 here measures
	// the f32 result, not a replacement inverse or a hidden fallback
	a: [3][3]f64 = {
		{f64(tensor.xx), f64(tensor.yx), f64(tensor.zx)},
		{f64(tensor.yx), f64(tensor.yy), f64(tensor.zy)},
		{f64(tensor.zx), f64(tensor.zy), f64(tensor.zz)},
	};
	b: [3][3]f64 = {
		{f64(inverse.xx), f64(inverse.yx), f64(inverse.zx)},
		{f64(inverse.yx), f64(inverse.yy), f64(inverse.zy)},
		{f64(inverse.zx), f64(inverse.zy), f64(inverse.zz)},
	};
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			value: f64 = a[row][0]*b[0][column] + a[row][1]*b[1][column] + a[row][2]*b[2][column];
			expected: f64 = 0;
			if row == column
			{
				expected = 1;
			}
			if abs(value - expected) > 2e-4
			{
				return .Invalid_Description;
			}
		}
	}
	return .Ok;
}

// caller-owned prepared values must have positive finite mass, finite positions
// and positive-definite tensors, established once at their preparation boundary.
// positions/tensors share one frame. no allocation or input mutation. COM and
// summation use f64 scratch. storage and resulting runtime inertia remain f32.
// parallel-axis arithmetic and tensor inversion reuse the existing primitives.
// unrepresentable output is rejected, never clamped or silently made static
compound_mass_properties_precomputed :: proc "contextless" (
	children: []Compound_Mass_Child,
) -> (Compound_Mass_Properties, Status)
{
	if len(children) == 0
	{
		return {}, .Invalid_Argument;
	}
	origin: Vector3 = children[0].local_position;
	mass: f64;
	weighted: [3]f64;
	for child in children
	{
		m: f64 = f64(child.mass);
		mass += m;
		weighted[0] += (f64(child.local_position.x) - f64(origin.x)) * m;
		weighted[1] += (f64(child.local_position.y) - f64(origin.y)) * m;
		weighted[2] += (f64(child.local_position.z) - f64(origin.z)) * m;
	}
	result: Compound_Mass_Properties;
	result.mass = f32(mass);
	if simulation.constraint_positive_finite(result.mass) == .Missing
	{
		return {}, .Invalid_Description;
	}
	center: [3]f64 = {
		f64(origin.x) + weighted[0] / mass,
		f64(origin.y) + weighted[1] / mass,
		f64(origin.z) + weighted[2] / mass,
	};
	result.center = {f32(center[0]), f32(center[1]), f32(center[2])};
	if simulation.constraint_vector3_finite(result.center) == .Missing
	{
		return {}, .Invalid_Description;
	}
	sum: [6]f64;
	for child in children
	{
		// use the published center: the inertia belongs to that actual f32 COM
		p: Vector3 = math.vector3_subtract(child.local_position, result.center);
		// mesh_inertia_offset removes an origin offset. negative mass gives the
		// positive parallel-axis contribution, without another tensor formula
		offset: Symmetric3x3 = simulation.mesh_inertia_offset(-child.mass, p);
		sum[0] += f64(child.inertia_tensor.xx) + f64(offset.xx);
		sum[1] += f64(child.inertia_tensor.yx) + f64(offset.yx);
		sum[2] += f64(child.inertia_tensor.yy) + f64(offset.yy);
		sum[3] += f64(child.inertia_tensor.zx) + f64(offset.zx);
		sum[4] += f64(child.inertia_tensor.zy) + f64(offset.zy);
		sum[5] += f64(child.inertia_tensor.zz) + f64(offset.zz);
	}
	tensor: Symmetric3x3 = {f32(sum[0]), f32(sum[1]), f32(sum[2]), f32(sum[3]), f32(sum[4]), f32(sum[5])};
	if compound_mass_tensor_validate(tensor) != .Ok
	{
		return {}, .Invalid_Description;
	}
	// existing inversion is f32. normalizing avoids determinant under/overflow
	// for well-conditioned small/large tensors without changing the algorithm
	scale: f32 = max(tensor.xx, max(tensor.yy, tensor.zz));
	normalized: Symmetric3x3 = {
		tensor.xx / scale, tensor.yx / scale, tensor.yy / scale,
		tensor.zx / scale, tensor.zy / scale, tensor.zz / scale,
	};
	status: Status;
	result.inertia, status = simulation.shape_inertia_from_tensor(normalized, result.mass);
	if status != .Ok
	{
		return {}, status;
	}
	inverse: ^Symmetric3x3 = &result.inertia.inverse_inertia_tensor;
	inverse.xx /= scale;
	inverse.yx /= scale;
	inverse.yy /= scale;
	inverse.zx /= scale;
	inverse.zy /= scale;
	inverse.zz /= scale;
	if simulation.constraint_positive_finite(result.inertia.inverse_mass) == .Missing ||
		compound_mass_tensor_validate(inverse^) != .Ok
	{
		return {}, .Invalid_Description;
	}
	if compound_mass_inverse_validate(tensor, inverse^) != .Ok
	{
		return {}, .Invalid_Description;
	}
	result.inertia_tensor = tensor;
	return result, .Ok;
}
