package physics_viewer

import rl "vendor:raylib"

slice_trail_draw :: proc(v: ^Viewer, visible: rl.Rectangle, d: f32)
{
	if v.slice.trail_count == 0
	{
		return;
	}
	rl.BeginScissorMode(i32(visible.x), i32(visible.y), i32(visible.width), i32(visible.height));
	defer rl.EndScissorMode();
	g: ^Slice_Gesture = &v.slice;
	for segment in g.trail[:g.trail_count]
	{
		strength: f32 = max(0, 1-segment.age/SLICE_TRAIL_LIFETIME);
		alpha: u8 = u8(255*strength);
		rl.DrawLineEx(segment.start, segment.end, 7*d*strength, {17, 101, 135, alpha});
		rl.DrawLineEx(segment.start, segment.end, 2*d*strength, {206, 255, 255, alpha});
		rl.DrawCircleV(segment.end, 2*d*strength, {236, 255, 255, alpha});
	}
}
