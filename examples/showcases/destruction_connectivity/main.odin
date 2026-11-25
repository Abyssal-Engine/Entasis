package destruction_connectivity

import "core:fmt"
import "core:os"
import destruction "entasis:destruction"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

@(private="file")
outer_opening :: proc(c: ^Case, authored_section: destruction.Chunk_ID) -> physics.Status
{
	c.operation = "released outer section";
	supported, status := case_authored_supported(c, authored_section);
	if status != .Ok
	{
		return status;
	}
	if supported == .Present
	{
		total_mass, fixed_mass: f32;
		for origin, member in c.member_origins[:c.member_count]
		{
			if origin == authored_section
			{
				body, source := physics.body_get(&c.world, c.member_bodies[member]);
				if source != .Ok
				{
					return source;
				}
				mass: f32 = c.current_asset.chunks[member].mass;
				total_mass += mass;
				if body.local_inertia.inverse_mass == 0
				{
					fixed_mass += mass;
				}
			}
		}
		_, probe := case_masonry_ray(c, case_demo_outer_section_ray(c));
		fmt.eprintfln("Connectivity outer section retained %.2f of %.2f mass, lane=%v", fixed_mass, total_mass, probe);
		return .Invalid_Description;
	}
	c.operation = "outer strike lane clearance";
	blocker: Target;
	blocker, status = case_target(c, case_demo_outer_section_ray(c));
	if status == .Ok
	{
		body, source := physics.body_get(&c.world, blocker.body);
		fmt.eprintfln("Connectivity outer lane hit %s member=%d state=%v point=%v bounds=%v..%v body=%v velocity=%v", blocker.name,
			blocker.chunk, blocker.state, blocker.point, blocker.minimum, blocker.maximum, source, body.velocity);
		return .Invalid_Description;
	}
	return .Ok if status == .Not_Found else status;
}

@(private="file")
pier_base_released :: proc(c: ^Case, pier: int) -> physics.Status
{
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	per_pier: int : len(assets.BRIDGE_DEMO_TARGETS)/2;
	for member in targets[pier*per_pier:][:per_pier]
	{
		supported, status := case_authored_supported(c, member);
		if status != .Ok
		{
			return status;
		}
		if supported == .Present
		{
			return .Not_Found;
		}
	}
	return .Ok;
}

@(private="file")
check_final_pier_lanes :: proc(c: ^Case, pier: int) -> physics.Status
{
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	per_pier: int : len(assets.BRIDGE_DEMO_TARGETS)/2;
	empty, rubble: int;
	result: physics.Status = .Ok;
	for lane in targets[pier*per_pier:][:per_pier]
	{
		ray: physics.Ray = case_pier_probe_ray(lane);
		hit, status := case_target(c, ray);
		if status == .Not_Found
		{
			empty += 1;
			fmt.printfln("Connectivity first_pier=%d low_ray=%d ray=%v probe=%v", pier, lane, ray, status);
			continue;
		}
		body: physics.Body_State;
		if status == .Ok
		{
			if hit.state == .Loose
			{
				body, status = physics.body_get(&c.world, hit.body);
				if status == .Ok && !(body.local_inertia.inverse_mass > 0 && body.pose.position.y < assets.BRIDGE_DECK_PROBE.y/2)
				{
					status = .Invalid_Description;
				}
			}
			else
			{
				status = .Invalid_Description;
			}
		}
		if status == .Ok
		{
			rubble += 1;
		}
		else if result == .Ok
		{
			result = status;
		}
		fmt.printf("Connectivity first_pier=%d low_ray=%d ray=%v hit_state=%v hit_chunk=%d hit_point=%v status=%v",
			pier, lane, ray, hit.state, hit.chunk, hit.point, status);
		if body.local_inertia.inverse_mass > 0
		{
			fmt.printf(" body=%v body_y=%.6f", hit.body, body.pose.position.y);
		}
		fmt.println();
	}
	fmt.printfln("Connectivity first_pier=%d low_empty=%d low_rubble=%d low_total=%d status=%v", pier, empty, rubble, per_pier, result);
	return result;
}

@(private="file")
run_bridge :: proc(first_pier: int) -> physics.Status
{
	c: Case;
	status: physics.Status = case_create(&c);
	c.demo_first_pier = first_pier;
	outer_section: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
	if status == .Ok
	{
		c.operation = "intact outer arch lane";
		target: Target;
		target, status = case_target(&c, case_demo_outer_section_ray(&c));
		zone: assets.Bridge_Zone = .Left_Approach if first_pier == 0 else .Right_Approach;
		if status == .Ok
		{
			if target.state != .Supported || case_member_zone(&c, target.chunk) != zone
			{
				status = .Invalid_Description;
			}
			else
			{
				outer_section = c.member_origins[int(target.chunk)];
			}
		}
	}
	first_flight_tick, first_cut_tick, base_release_tick, opening_tick, first_secondary_tick: u64;
	first_released_mortar_tick: u64;
	for step: int = 0; step < STEPS && status == .Ok; step += 1
	{
		previous_impacts: int = c.impact_count;
		status = case_scripted_step(&c);
		if first_released_mortar_tick == 0 && c.released == .Released && c.tick > c.release_tick && c.impact_count > previous_impacts
		{
			first_released_mortar_tick = c.tick;
		}
		if first_cut_tick == 0 && c.runtime_cut_count > 0
		{
			first_cut_tick = c.cut_tick;
		}
		if first_secondary_tick == 0 && c.secondary_cut_count > 0
		{
			first_secondary_tick = c.cut_tick;
		}
		if first_flight_tick == 0
		{
			for projectile in c.projectiles
			{
				if projectile.state == .Flight && c.tick-projectile.tick >= 6
				{
					first_flight_tick = c.tick;
					break;
				}
			}
		}
		if status == .Ok && base_release_tick == 0 && c.runtime_cut_count > 0
		{
			base_status: physics.Status = pier_base_released(&c, first_pier);
			if base_status == .Ok
			{
				base_release_tick = c.tick;
			}
			else if base_status != .Not_Found
			{
				status = base_status;
			}
		}
		if status == .Ok && opening_tick == 0 && c.runtime_cut_count > 0
		{
			opening_status: physics.Status = case_pier_opening(&c, first_pier);
			if opening_status == .Ok
			{
				opening_tick = c.tick;
			}
			else if opening_status != .Not_Found
			{
				status = opening_status;
			}
		}
	}
	step_status: physics.Status = status;
	if status == .Ok && (first_flight_tick == 0 || base_release_tick == 0 || c.released != .Released || c.release_tick == 0 ||
		c.shot_damage_count < 2 || c.payload_body_count < 3 || c.secondary_cut_count == 0 || first_released_mortar_tick == 0)
	{
		c.operation = "bridge scripted flight and rubble";
		status = .Invalid_Description;
	}
	settled: int;
	settled_mass, payload_mass: f32;
	if step_status == .Ok
	{
		measurement: physics.Status;
		settled, settled_mass, payload_mass, measurement = case_settled_payload(&c);
		if status == .Ok && (measurement != .Ok || settled < 2 || settled_mass < payload_mass*0.75)
		{
			c.operation = "settled bridge rubble";
			status = .Invalid_Description if measurement == .Ok else measurement;
		}
	}
	if status == .Ok
	{
		c.operation = "released span clearance ray";
		_, status = case_masonry_ray(&c, case_deck_probe_ray());
		if status == .Not_Found
		{
			status = .Ok;
		}
		else if status == .Ok
		{
			status = .Invalid_Description;
		}
	}
	if step_status == .Ok
	{
		previous_operation: string = c.operation;
		outer: physics.Status = outer_opening(&c, outer_section);
		if status == .Ok
		{
			status = outer;
		}
		else
		{
			c.operation = previous_operation;
		}
	}
	if step_status == .Ok
	{
		lane_status: physics.Status = check_final_pier_lanes(&c, first_pier);
		if status == .Ok && lane_status != .Ok
		{
			c.operation = "settled failed-pier clearance";
			status = lane_status;
		}
	}
	fmt.printfln("Connectivity first_pier=%d ticks=%d base_release=%d opening=%d flight=%d release=%d shots=%d impacts=%d damaging_shots=%d cuts=%d secondary_cuts=%d bisections=%d bodies=%d payload=%d largest_payload=%d supported_payload=%d settled_payload=%d mortar_impacts=%d masonry_impacts=%d",
		first_pier, c.tick, base_release_tick, opening_tick, first_flight_tick, c.release_tick, c.launch_count, c.shot_impact_count, c.shot_damage_count,
		c.runtime_cut_count, c.secondary_cut_count, c.runtime_bisection_count, c.token_count, c.payload_body_count, c.largest_payload_members, c.supported_payload_members, settled, c.impact_count, c.masonry_impact_count);
	fmt.printfln("Connectivity first_pier=%d first_cut_tick=%d first_secondary_cut_tick=%d first_released_mortar_tick=%d settled_mass=%.2f payload_mass=%.2f outer_volley_tick=%d zone_fractures=%v",
		first_pier, first_cut_tick, first_secondary_tick, first_released_mortar_tick, settled_mass, payload_mass, c.demo_outer_tick, c.zone_fractures);
	operation: string = c.operation;
	cleanup: physics.Status = case_destroy(&c);
	if status != .Ok || cleanup != .Ok
	{
		fmt.eprintfln("DESTRUCTION_CONNECTIVITY_FAILED order=%d operation=%s status=%v cleanup=%v", first_pier, operation, status, cleanup);
		return .Invalid_Description if status == .Ok else status;
	}
	return .Ok;
}

main :: proc()
{
	failures: int;
	for first_pier in 0 ..< 2
	{
		if run_bridge(first_pier) != .Ok
		{
			failures += 1;
		}
	}
	if failures > 0
	{
		os.exit(1);
	}
	fmt.println("DESTRUCTION_CONNECTIVITY_OK");
}
