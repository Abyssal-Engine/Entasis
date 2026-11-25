package presentation

import "core:math"
import scene "entasis_tools:physics/scene"

Showcase :: enum
{
	Standard, Citadel, Slice, Connectivity, Blast_Cover, Moving_Front, Precision_Breach,
}

Showcase_Layout :: enum
{
	Workspace, Full_Window,
}

Color :: [4]u8;
STYLE_COUNT :: 6;
Palette :: [STYLE_COUNT][4]f32;

Showcase_Policy :: struct
{
	layout: Showcase_Layout,
	render_scale: i32,
	background: Color,
	default_input: scene.Input_Mode,
	initial_playback: scene.Playback,
	scripted_frames: int,
	catalog_focus: scene.Availability,
}

Camera :: struct
{
	target: scene.Vec3,
	yaw, pitch, distance: f32,
}

fixed_camera_fit :: proc(target, position: scene.Vec3, aspect: f32) -> Camera
{
	direction: scene.Vec3 = position-target;
	distance: f32 = math.sqrt(direction.x*direction.x+direction.y*direction.y+direction.z*direction.z);
	return {target=target, yaw=math.atan2(direction.z, direction.x), pitch=math.asin(direction.y/distance),
		distance=distance*max(1, 1.4/aspect)};
}

Shadow_Sources :: struct
{
	sources: [96][4]f32,
	ground_height: f32,
	count: i32,
}

Billboard :: struct
{
	position: scene.Vec3,
	size: f32,
	color: Color,
}

Spark :: struct
{
	trail: scene.Vec3,
	trail_color: Color,
	billboard: Billboard,
}

Timing :: enum
{
	None, Destruction, Cut,
}

Value_Format :: enum
{
	Count, Sources, Percent, Position, Direction, Advancing, Span, Impact,
}

Metric :: struct
{
	kind: scene.Metric_Kind,
	format: Value_Format,
	denominator: int,
}

Metric_Row :: struct
{
	label: string,
	slots: [2]u8,
	count: int,
}

Showcase_Metrics :: struct
{
	fields: [5]Metric,
	field_count: int,
	rows: [4]Metric_Row,
	row_count: int,
	timing: Timing,
}
