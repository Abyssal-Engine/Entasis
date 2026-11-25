package destruction_assets

import cooking "entasis:cooking"
import physics "entasis:physics"

VAULT_MEMBERS :: 49;
VAULT_HALF_WIDTH :: f32(2.60);
VAULT_SILL_Y :: f32(0.56);
VAULT_CROWN_Y :: f32(4.16);
VAULT_HALF_DEPTH :: f32(0.31);
VAULT_BUTTRESS_DEPTH :: f32(0.92);
VAULT_TARGET :: physics.Vector3{0, 1.35, -VAULT_HALF_DEPTH};

vault_create :: proc (assembly: ^Fracture_Assembly, ctx: ^cooking.Cooking_Context) -> physics.Status
{
	stones: [VAULT_MEMBERS]Fracture_Stone;
	stones[0] = fracture_stone_box(-VAULT_HALF_WIDTH, VAULT_HALF_WIDTH, VAULT_SILL_Y, VAULT_CROWN_Y,
		-VAULT_HALF_DEPTH, VAULT_HALF_DEPTH);
	course_depth: [3]f32 = {-VAULT_BUTTRESS_DEPTH, 0, VAULT_BUTTRESS_DEPTH};
	lower_x: [8]f32 = {-3.55, -2.60, -1.68, -0.57, 0.57, 1.68, 2.60, 3.55};
	upper_x: [8]f32 = {-3.66, -2.81, -1.84, -0.65, 0.65, 1.84, 2.81, 3.66};
	upper_y: [8]f32 = {4.58, 4.80, 4.98, 5.10, 5.10, 4.98, 4.80, 4.58};
	for course in 0 ..< 2
	{
		front, rear: f32 = course_depth[course], course_depth[course+1];
		for index in 0 ..< 7
		{
			stones[1+7*course+index] = fracture_stone_prism({{lower_x[index], VAULT_CROWN_Y},
				{lower_x[index+1], VAULT_CROWN_Y}, {upper_x[index+1], upper_y[index+1]},
				{upper_x[index], upper_y[index]}}, front, rear);
		}
		for index in 0 ..< 3
		{
			edge: int = index+2;
			stones[27+3*course+index] = fracture_stone_prism({{upper_x[edge], upper_y[edge]},
				{upper_x[edge+1], upper_y[edge+1]}, {upper_x[edge+1], upper_y[edge+1]+0.20},
				{upper_x[edge], upper_y[edge]+0.20}}, front-0.04*f32(1-course), rear+0.04*f32(course));
		}
	}
	for side in 0 ..< 2
	{
		for course in 0 ..< 2
		{
			for index in 0 ..< 3
			{
				bottom: f32 = VAULT_SILL_Y+1.20*f32(index);
				top: f32 = VAULT_SILL_Y+1.20*f32(index+1);
				outer_start: f32 = 3.84-0.08*f32(index);
				outer_end: f32 = 3.84-0.08*f32(index+1);
				bottom_left, bottom_right: f32 = -outer_start, -VAULT_HALF_WIDTH;
				top_left, top_right: f32 = -outer_end, -VAULT_HALF_WIDTH;
				if side == 1
				{
					bottom_left, bottom_right = VAULT_HALF_WIDTH, outer_start;
					top_left, top_right = VAULT_HALF_WIDTH, outer_end;
				}
				stones[15+6*side+3*course+index] = fracture_stone_prism({{bottom_left, bottom}, {bottom_right, bottom},
					{top_right, top}, {top_left, top}}, course_depth[course], course_depth[course+1]);
			}
		}
		left, right: f32 = -3.51, -2.75;
		if side == 1
		{
			left, right = 2.75, 3.51;
		}
		for depth in 0 ..< 2
		{
			for course in 0 ..< 2
			{
				bottom: f32 = VAULT_SILL_Y+1.80*f32(course);
				front: f32 = VAULT_BUTTRESS_DEPTH+0.87*f32(depth);
				stones[33+4*side+2*depth+course] = fracture_stone_box(left, right, bottom, bottom+1.80, front, front+0.87);
			}
		}
	}
	for depth in 0 ..< 2
	{
		for column in 0 ..< 4
		{
			left: f32 = -3.88+1.94*f32(column);
			stones[41+4*depth+column] = fracture_stone_box(left, left+1.94, 0, VAULT_SILL_Y,
				-1.03 if depth == 0 else 0, 0 if depth == 0 else 2.74, .World);
		}
	}
	return fracture_assembly_create(assembly, ctx, stones[:], 23);
}
