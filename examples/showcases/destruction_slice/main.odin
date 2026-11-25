package destruction_slice

import math "entasis:math"

import "core:fmt"
import core_math "core:math"
import "core:os"
import physics "entasis:physics"

main :: proc ()
{
	c: ^Case = new(Case);
	if c == nil
	{
		fmt.eprintln("DESTRUCTION_SLICE_FAILED allocation");
		os.exit(1);
	}
	status: physics.Status = case_create(c);
	normal: physics.Vector3 = math.vector3_scale({0.2, 0.9, 0.3}, 1 / core_math.sqrt(f32(0.94)));
	tangent: physics.Vector3 = math.vector3_scale({0.9, -0.2, 0}, 1 / core_math.sqrt(f32(0.85)));
	for root: int = 0; root < ROOT_COUNT && status == .Ok; root += 1
	{
		center: physics.Vector3 = {f32(root % 3) * 3 - 3, f32(root / 3) * 3 + 2, 0};
		projection: f32 = math.vector3_dot(tangent, center);
		request: Slice_Request = {normal=normal, offset=f64(math.vector3_dot(normal, center)),
			tangent=tangent, minimum=projection - 1.05, maximum=projection + 1.05};
		status = case_request_slice(c, &request);
		if status == .Ok
		{
			status = case_step(c);
		}
		if status == .Ok && c.cut_count != root + 1
		{
			status = .Invalid_Description;
		}
	}
	if status == .Ok
	{
		child: ^Fracture_Node = case_node(c, c.latest_cut_children[0]);
		body: physics.Body_State;
		body, status = physics.body_get(&c.world, child.body);
		projection: f32 = math.vector3_dot(tangent, body.pose.position);
		request: Slice_Request = {normal=normal, offset=f64(math.vector3_dot(normal, body.pose.position)),
			tangent=tangent, minimum=projection - 1.05, maximum=projection + 1.05};
		if status == .Ok
		{
			status = case_request_slice(c, &request);
		}
		if status == .Ok
		{
			status = case_step(c);
		}
		if status == .Ok && (c.cut_count != ROOT_COUNT + 1 || case_node(c, c.latest_cut_parent).depth != 1)
		{
			status = .Invalid_Description;
		}
	}
	for step: int = 0; step < 120 && status == .Ok; step += 1
	{
		status = case_step(c);
	}
	if status == .Ok
	{
		status = case_check(c);
	}
	fmt.printf("Slice Lab: ticks=%d cuts=%d pieces=%d topology=%d native_status=%v clip_status=%v\n",
		c.tick, c.cut_count, c.body_count - 1, c.topology_revision, c.last_cut_status, c.last_clip_status);
	operation: string = c.operation;
	cleanup: physics.Status = case_destroy(c);
	if status != .Ok || cleanup != .Ok
	{
		fmt.eprintf("DESTRUCTION_SLICE_FAILED status=%v operation=%s cleanup=%v\n", status, operation, cleanup);
		os.exit(1);
	}
	free(c);
	fmt.println("DESTRUCTION_SLICE_OK");
}
