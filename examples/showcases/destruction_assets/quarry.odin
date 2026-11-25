package destruction_assets

import cooking "entasis:cooking"
import physics "entasis:physics"

QUARRY_BAY_X :: [3]f32{-4.50, 0, 4.50};
QUARRY_PIER_X :: [4]f32{-6.75, -2.25, 2.25, 6.75};
QUARRY_LOAD_END :: 48;
QUARRY_MEMBERS :: QUARRY_LOAD_END+len(QUARRY_PIER_X);

quarry_create :: proc (assembly: ^Fracture_Assembly, ctx: ^cooking.Cooking_Context) -> physics.Status
{
	stones: [QUARRY_MEMBERS]Fracture_Stone;
	pier_x: [4]f32 = QUARRY_PIER_X;
	pier_half: f32 = GALLERY_HALF_SPAN-GALLERY_OPENING_HALF_SPAN;
	for x, index in pier_x
	{
		gallery_pier((^[3]Fracture_Stone)(&stones[3*index]), x, pier_half+0.07, pier_half);
		stones[3*index+1] = fracture_stone_shaft(x, 0.72, 1.45, 0.44, 0.36, -0.51, 0.16, 0.10);
		// the dressed facing shares the shaft's sloped cheek. it has no
		// foot contact and can chip before the breaker reaches the bearing
		bottom, top: f32 = 0.88, 1.33;
		lower: f32 = x-0.44+0.08*(bottom-0.72)/0.73;
		upper: f32 = x-0.44+0.08*(top-0.72)/0.73;
		stones[QUARRY_LOAD_END+index] = fracture_stone_prism(
			{{lower-0.18, bottom}, {lower, bottom}, {upper, top}, {upper-0.15, top}}, -0.39, 0.025);
	}
	bay_x: [3]f32 = QUARRY_BAY_X;
	for x, bay in bay_x
	{
		gallery_arch((^[7]Fracture_Stone)(&stones[12+7*bay]), x);
		gallery_deck((^[3]Fracture_Stone)(&stones[33+3*bay]), x);
		for index in 0 ..< 2
		{
			left: f32 = x-GALLERY_HALF_SPAN+GALLERY_HALF_SPAN*f32(index);
			right: f32 = left+GALLERY_HALF_SPAN;
			roof: f32 = GALLERY_DECK_TOP;
			stones[42+2*bay+index] = fracture_stone_prism({{left, roof}, {right, roof},
				{right-0.12, roof+0.40}, {left+0.12, roof+0.40}}, -0.67, -0.17);
		}
		// leave a mortar seam between roof bays so damage to one bay does not drag its neighbor
		quarry_bay_seam(stones[12+7*bay:19+7*bay], x);
		quarry_bay_seam(stones[33+3*bay:36+3*bay], x);
		quarry_bay_seam(stones[42+2*bay:44+2*bay], x);
	}
	return fracture_assembly_create(assembly, ctx, stones[:], 14);
}

quarry_bay_seam :: proc "contextless" (stones: []Fracture_Stone, center: f32)
{
	for &stone in stones
	{
		for &point in stone.points[:stone.point_count]
		{
			point.x = center + 0.994*(point.x-center);
		}
	}
}
