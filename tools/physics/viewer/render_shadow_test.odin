#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:testing"
import presentation "entasis_tools:physics/presentation"
import connectivity "entasis_examples:showcases/destruction_connectivity/presentation"
import scene "entasis_tools:physics/scene"

@(test)
renderer_ground_shadow_projection_preserves_footprint :: proc (t: ^testing.T)
{
	sources: [6][4]f32 = {
		{2, 10, -3, 1.25}, {0, 4, 0, 0.5}, {-3, -2, 7, 2},
		{130, 30, -75, 3.5}, {-5, 1.001, 8, 0.01}, {-10, 2.5, 3, 0.125},
	};
	lights: [6]scene.Vec3 = {
		{-0.35, 1, -0.8}, {0.5, 2, 0.25}, {-0.5, 1, 0.7},
		{0.25, 0.5, -0.75}, {0.4, 0.25, -0.8}, {1, -1, 0.5},
	};
	grounds: [6]f32 = {0, 4, 0, 12, 1, -7};
	offsets: [9][2]f64 = {{0, 0}, {0.2, 0.1}, {0.5, 0}, {1, 0}, {1.5, 0.5}, {1.99, 0}, {2, 0}, {2.01, 0}, {4, -3}};
	for source, index in sources
	{
		light: scene.Vec3 = lights[index];
		ground: f32 = grounds[index];
		projected: [4]f32 = rendering.renderer_shadow_footprint(source, light, ground);
		// evaluate the original per-pixel shader formula independently in f64.
		// sample points are rounded to its actual f32 world-position input
		height: f64 = max(0, f64(source[1])-f64(ground));
		radius: f64 = f64(source[3])+0.12*height;
		center: [2]f64 = {
			f64(source[0])-f64(light.x)*height/f64(light.y),
			f64(source[2])-f64(light.z)*height/f64(light.y),
		};
		expected: [4]f64 = {center.x, center.y, 4*radius*radius, 1+0.1*height};
		for value, component in projected
		{
			testing.expect(t, abs(f64(value)-expected[component]) <= 1e-5*max(1, abs(expected[component])));
		}
		for offset in offsets
		{
			point: [2]f32 = {f32(center.x+offset.x*radius), f32(center.y+offset.y*radius)};
			dx: f64 = f64(point.x)-center.x;
			dz: f64 = f64(point.y)-center.y;
			footprint: f64 = max(0, 1-(dx*dx+dz*dz)/(4*radius*radius));
			attenuation: f64 = footprint*footprint/(1+0.1*height);
			projected_dx: f32 = point.x-projected[0];
			projected_dz: f32 = point.y-projected[1];
			projected_footprint: f32 = max(0, 1-(projected_dx*projected_dx+projected_dz*projected_dz)/projected[2]);
			actual: f32 = projected_footprint*projected_footprint/projected[3];
			testing.expect(t, abs(f64(actual)-attenuation) <= 1e-4);
		}
	}
}

@(test)
renderer_test_bridge_caster_selection :: proc(t: ^testing.T)
{
	packet: scene.Scene_Packet = {
		geometries=make([dynamic]scene.Geometry, 37),
		entities=make([dynamic]scene.Entity, 2),
		frame={ids=make([dynamic]u32, 2), poses=make([dynamic]scene.Pose, 2), states=make([dynamic]scene.State, 2)},
	};
	defer delete(packet.geometries);
	defer delete(packet.entities);
	defer delete(packet.frame.ids);
	defer delete(packet.frame.poses);
	defer delete(packet.frame.states);
	children: [2][18]scene.Geometry_Child;
	for &row, body in children
	{
		packet.frame.ids[body] = u32(body);
		packet.frame.poses[body] = scene.IDENTITY;
		packet.frame.poses[body].position.z = 10*f32(body);
		packet.entities[body] = {kind=.Body, geometry=u32(35+body), group=u32(connectivity.Bridge_Art_Group.Masonry)};
		packet.geometries[35+body] = {kind=.Compound, minimum={-1, 2, -11}, maximum={45, 4, 1}, children=row[:17]};
		for &child, index in row[:17]
		{
			child = {geometry=u32(body*17+index), pose=scene.IDENTITY};
			child.pose.position.z = -packet.frame.poses[body].position.z;
		}
	}
	for &leaf, index in packet.geometries[:35]
	{
		leaf = {kind=.Box, size={2, 2, 2}, minimum={f32(index)-1, 2, -1}, maximum={f32(index)+1, 4, 1}};
	}
	for &geometry, index in packet.geometries
	{
		testing.expect_value(t, scene.geometry_admit(&geometry, index), scene.Status.Ok);
	}
	testing.expect_value(t, scene.frame_admit(&packet.frame, packet.entities[:], packet.geometries[:]), scene.Status.Ok);
	before, reparented, cut: presentation.Shadow_Sources;
	connectivity.shadow_sources(&before, &packet);
	if !testing.expect_value(t, before.count, i32(32))
	{
		return;
	}
	// reparent the chosen geometry across a body transform while keeping its world pose
	children[1][17] = children[0][0];
	children[1][17].pose.position.z -= packet.frame.poses[1].position.z;
	packet.geometries[35].children = children[0][1:17];
	packet.geometries[36].children = children[1][:];
	for &geometry, index in packet.geometries[35:]
	{
		testing.expect_value(t, scene.geometry_admit(&geometry, 35+index), scene.Status.Ok);
	}
	testing.expect_value(t, scene.frame_admit(&packet.frame, packet.entities[:], packet.geometries[:]), scene.Status.Ok);
	connectivity.shadow_sources(&reparented, &packet);
	testing.expect_value(t, reparented, before);
	removed: u32 = u32(before.sources[0][0]);
	testing.expect_value(t, children[1][17].geometry, removed);
	children[1][17].geometry = 34;
	connectivity.shadow_sources(&cut, &packet);
	testing.expect_value(t, cut.count, before.count);
	retained: int;
	for source in cut.sources[:cut.count]
	{
		testing.expect(t, source[0] != f32(removed));
		for former in before.sources[:before.count]
		{
			if source == former
			{
				retained += 1;
				break;
			}
		}
	}
	testing.expect_value(t, retained, 31);

	// IDs 0 through 31 fill the selection. both copies of the weakest rank, 21,
	// belong to the same body and differ only by their local position
	for &row, body in children
	{
		packet.frame.poses[body] = scene.IDENTITY;
		for &child, index in row[:16]
		{
			child = {geometry=u32(body*16+index), pose=scene.IDENTITY};
		}
	}
	children[1][16] = children[1][5];
	children[1][16].pose.position.x = 10;
	packet.geometries[35].children = children[0][:16];
	packet.geometries[36].children = children[1][:17];
	testing.expect_value(t, scene.geometry_admit(&packet.geometries[35], 35), scene.Status.Ok);
	testing.expect_value(t, scene.geometry_admit(&packet.geometries[36], 36), scene.Status.Ok);
	testing.expect_value(t, scene.frame_admit(&packet.frame, packet.entities[:], packet.geometries[:]), scene.Status.Ok);
	shared, reversed: presentation.Shadow_Sources;
	connectivity.shadow_sources(&shared, &packet);
	children[1][5], children[1][16] = children[1][16], children[1][5];
	connectivity.shadow_sources(&reversed, &packet);
	testing.expect_value(t, shared.count, i32(32));
	testing.expect_value(t, shared.sources[31][0], f32(21));
	testing.expect_value(t, reversed, shared);
}
