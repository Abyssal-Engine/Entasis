package destruction_assets

import cooking "entasis:cooking"
import physics "entasis:physics"

COURTYARD_POSITIONS :: [3]physics.Vector3{{0, 0, 0}, {-3.30, 0, 2.20}, {3.30, 0, 2.20}};
COURTYARD_CHARGE :: physics.Vector3{0, 0.98, -2.10};
COURTYARD_SECOND_CHARGE :: physics.Vector3{-0.20000005, 0.98, -1.4399998};
COURTYARD_GATEHOUSE_MEMBERS :: 20;
COURTYARD_SCREEN_MEMBERS :: 9;

courtyard_gatehouse_create :: proc (assembly: ^Fracture_Assembly, ctx: ^cooking.Cooking_Context) -> physics.Status
{
	stones: [COURTYARD_GATEHOUSE_MEMBERS]Fracture_Stone;
	pier_half: f32 = (GALLERY_HALF_SPAN-GALLERY_OPENING_HALF_SPAN)*0.5;
	pier_center: f32 = GALLERY_OPENING_HALF_SPAN+pier_half;
	gallery_pier((^[3]Fracture_Stone)(&stones[0]), -pier_center, pier_half+0.04, pier_half);
	gallery_pier((^[3]Fracture_Stone)(&stones[3]), pier_center, pier_half+0.04, pier_half);
	stones[1] = fracture_stone_shaft(-pier_center, 0.72, 1.45, 0.37, 0.33, -0.52, 0.52, 0.08);
	stones[4] = fracture_stone_shaft(pier_center, 0.72, 1.45, 0.37, 0.33, -0.52, 0.52, 0.08);
	gallery_arch((^[7]Fracture_Stone)(&stones[6]), 0);
	gallery_deck((^[3]Fracture_Stone)(&stones[13]), 0);
	width: f32 = 2*GALLERY_HALF_SPAN/4;
	for &stone, index in stones[16:]
	{
		left: f32 = -GALLERY_HALF_SPAN+f32(index)*width;
		bottom: f32 = GALLERY_DECK_TOP;
		top: f32 = bottom+0.46;
		stone = fracture_stone_prism({{left+0.06, bottom}, {left+width-0.06, bottom},
			{left+width-0.15, top}, {left+0.15, top}}, -0.67, -0.21);
	}
	return fracture_assembly_create(assembly, ctx, stones[:], 15);
}

courtyard_screen_create :: proc (assembly: ^Fracture_Assembly, ctx: ^cooking.Cooking_Context) -> physics.Status
{
	stones: [COURTYARD_SCREEN_MEMBERS]Fracture_Stone;
	for &stone, index in stones
	{
		row, column: int = index/3, index%3;
		left: f32 = 0.30+1.15*f32(column);
		bottom: f32 = 0.75*f32(row);
		stone = fracture_stone_box(left, left+1.15, bottom, bottom+0.75, -0.20, 0.14, .World if row == 0 else .Free);
		for &point in stone.points[:stone.point_count]
		{
			point.z += 0.22*(point.x-0.30);
		}
	}
	return fracture_assembly_create(assembly, ctx, stones[:], 9);
}
