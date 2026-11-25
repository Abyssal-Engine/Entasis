package scenarios

import "core:math/linalg"
import observation "entasis_tools:physics/observation"
import physics "entasis:physics"
import constraints "entasis_examples:api/constraints"
import per_body_gravity "entasis_examples:api/per_body_gravity"
import continuous_collision "entasis_examples:api/continuous_collision"
import substepping "entasis_examples:api/substepping"
import gyroscope "entasis_examples:api/gyroscope"
import ray_queries "entasis_examples:api/ray_queries"
import sweep_queries "entasis_examples:api/sweep_queries"
import batched_queries "entasis_examples:api/batched_queries"
import meshes "entasis_examples:api/meshes"
import cloth "entasis_examples:api/cloth"
import rope "entasis_examples:api/rope"
import materials_and_filtering "entasis_examples:api/materials_and_filtering"
import ragdoll "entasis_examples:api/ragdoll"
import direct_collision_queries "entasis_examples:api/direct_collision_queries"
import impulses_solver_contacts "entasis_examples:api/impulses_solver_contacts"
import overlap_and_events "entasis_examples:api/overlap_and_events"
import custom_shape "entasis_examples:api/custom_shape"
import character_controller "entasis_examples:api/character_controller"
import vehicle "entasis_examples:api/vehicle"
import tank_controller "entasis_examples:api/tank_controller"
import triggers "entasis_examples:api/triggers"
import destruction_citadel "entasis_examples:showcases/destruction_citadel"
import destruction_slice "entasis_examples:showcases/destruction_slice"
import destruction_connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"
import blast_art "entasis_examples:showcases/destruction_blast_cover/presentation"
import front_art "entasis_examples:showcases/destruction_moving_front/presentation"
import breach_art "entasis_examples:showcases/destruction_precision_breach/presentation"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import citadel_art "entasis_examples:showcases/destruction_citadel/presentation"
import bridge_art "entasis_examples:showcases/destruction_connectivity/presentation"
import scene "entasis_tools:physics/scene"

session_observe :: proc(s: ^Session) -> scene.Status
{
	#partial switch owner in s.owner
	{
	case ^destruction_blast_cover.Case:
		s.observation.overlay_capacity = 2+owner.contact_count;
	case ^destruction_precision_breach.Case:
		s.observation.overlay_capacity = owner.contact_count;
	case ^destruction_connectivity.Case:
		s.observation.overlay_capacity = owner.cut_event_count;
	}
	status: scene.Status = observation.observation_read(&s.observation, session_world(s));
	if status != .Ok
	{
		return status;
	}
	s.observation.packet.frame.tick = u64(s.tick);
	s.observation.packet.frame.phase = s.phase;
	s.observation.packet.frame.cycle = u32(s.cycle);
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		bridge_metrics: [6]scene.Metric = bridge_art.metrics(owner);
		append(&frame.metrics, ..bridge_metrics[:]);
		bridge_art.observe_recent_cuts(owner, frame);
	case ^destruction_blast_cover.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		rows: [4]scene.Metric;
		count: int;
		rows, count = blast_art.metrics(owner);
		append(&frame.metrics, ..rows[:count]);
		append(&frame.overlays, blast_art.charge_marker(owner));
		if owner.event_strength > 0
		{
			append(&frame.metrics, scene.Metric{.Impact_Tick, f64(owner.event_tick)});
			append(&frame.overlays, scene.Overlay{kind=.Ray_Hit, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY,
				part_a=-1, part_b=-1, a=observation.copy_vector(owner.event_point), value=owner.event_strength});
			for contact in owner.contacts.memory[:owner.contact_count]
			{
				point: scene.Vec3 = observation.copy_vector(contact.point);
				append(&frame.overlays, scene.Overlay{kind=.Contact, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY,
					part_a=-1, part_b=-1, a=point, b=point+observation.copy_vector(contact.normal), value=owner.event_strength});
			}
		}
	case ^destruction_moving_front.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		rows: [4]scene.Metric = front_art.metrics(owner);
		append(&frame.metrics, ..rows[:]);
		showcase_observation_event(frame, owner.event_tick, owner.event_point, owner.event_normal, f32(owner.event_chips));
	case ^destruction_precision_breach.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		rows: [2]scene.Metric = breach_art.metrics(owner);
		append(&frame.metrics, ..rows[:]);
		if owner.contact_count > 0
		{
			append(&frame.metrics, scene.Metric{.Impact_Tick, f64(owner.event_tick)});
			for contact in owner.contacts[:owner.contact_count]
			{
				showcase_observation_contact(frame, contact.point, contact.normal, 1);
			}
		}
	case ^destruction_slice.Case:
		rows: [2]scene.Metric = slice_art.metrics(owner);
		append(&s.observation.packet.frame.metrics, ..rows[:]);
	case ^destruction_citadel.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		rows: [3]scene.Metric = citadel_art.metrics(owner);
		append(&frame.metrics, ..rows[:]);
		overlay: scene.Overlay;
		impact: scene.Availability;
		overlay, impact = citadel_art.impact_overlay(owner);
		if impact == .Available
		{
			append(&frame.overlays, overlay);
		}
	case ^constraints.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		append(&frame.overlays, scene.Overlay{kind=.Constraint, entity_a=0, entity_b=1,
			a=frame.poses[0].position, b=frame.poses[1].position, value=constraints.TARGET_DISTANCE});
	case ^cloth.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		for link in owner.links
		{
			append(&frame.overlays, scene.Overlay{kind=.Constraint, entity_a=u32(link[0]), entity_b=u32(link[1]),
				a=frame.poses[link[0]].position, b=frame.poses[link[1]].position, value=cloth.SPACING});
		}
	case ^rope.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		for index in 1 ..< len(owner.bodies)
		{
			append(&frame.overlays, scene.Overlay{kind=.Constraint, entity_a=u32(index-1), entity_b=u32(index),
				a=frame.poses[index-1].position, b=frame.poses[index].position, value=rope.SEGMENT_LENGTH});
		}
	case ^per_body_gravity.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		for gravity, index in per_body_gravity.GRAVITIES
		{
			position: scene.Vec3 = frame.poses[index].position;
			append(&frame.overlays, scene.Overlay{kind=.Gravity, entity_a=u32(index),
				a=position, b=position+observation.copy_vector(gravity)});
		}
	case ^continuous_collision.Case:
		s.observation.packet.frame.tick = u64(owner.tick);
	case ^materials_and_filtering.Case:
		s.observation.packet.frame.tick = u64(owner.tick);
	case ^triggers.Case:
		s.observation.packet.frame.tick = u64(owner.tick);
		for event in owner.events[:owner.written]
		{
			observation.observation_trigger(&s.observation, event.pair.a, event.pair.b, event.kind, -1, -1);
		}
		for event in owner.parts[:owner.result.part_events_written]
		{
			observation.observation_trigger(&s.observation, event.pair.a.reference, event.pair.b.reference, event.kind,
				event.pair.a.child_index, event.pair.b.child_index);
		}
		status = observation.observation_contacts(&s.observation, &owner.world, owner.contacts[:owner.result.contact_events_written]);
	case ^ragdoll.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		for link, index in ragdoll.LINKS
		{
			a, b: scene.Pose = frame.poses[link[0]], frame.poses[link[1]];
			append(&frame.overlays, scene.Overlay{kind=.Constraint, entity_a=frame.ids[link[0]], entity_b=frame.ids[link[1]],
				a=scene.pose_transform(a, observation.copy_vector(owner.offsets_a[index])),
				b=scene.pose_transform(b, observation.copy_vector(owner.offsets_b[index]))},
				scene.Overlay{kind=.Line, entity_a=frame.ids[link[0]], entity_b=frame.ids[link[1]],
					a=a.position, b=b.position});
		}
	case ^ray_queries.Case:
		observation_ray(&s.observation, owner.ray, owner.hits[:owner.count], .Query_Path);
	case ^custom_shape.Case:
		observation_ray(&s.observation, owner.ray, ([^]physics.Ray_Hit)(&owner.hit)[:owner.tick], .Query_Path);
	case ^vehicle.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		for mount, index in vehicle.MOUNTS
		{
			append(&frame.overlays, scene.Overlay{kind=.Constraint, entity_a=frame.ids[0], entity_b=frame.ids[index+1],
				part_a=-1, part_b=-1, a=scene.pose_transform(frame.poses[0], observation.copy_vector(mount)), b=frame.poses[index+1].position, value=vehicle.SUSPENSION_TARGET});
		}
	case ^tank_controller.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		for mount, index in owner.mounts
		{
			append(&frame.overlays, scene.Overlay{kind=.Constraint, entity_a=frame.ids[0], entity_b=frame.ids[index+1],
				part_a=-1, part_b=-1, a=scene.pose_transform(frame.poses[0], observation.copy_vector(mount)), b=frame.poses[index+1].position, value=tank_controller.SUSPENSION_TARGET});
		}
	case ^character_controller.Case:
		if owner.tick > 0
		{
			origin: scene.Vec3 = observation.copy_vector(owner.query_pose.position);
			ground_direction: scene.Vec3 = observation.copy_vector(character_controller.GROUND_DIRECTION);
			ground_distance: f32 = character_controller.GROUND_DISTANCE;
			append(&s.observation.packet.frame.overlays,
				scene.Overlay{kind=.Query_Path, entity_a=0, entity_b=scene.NO_ENTITY,
					a=origin, b=origin+ground_direction*ground_distance, value=ground_distance},
				scene.Overlay{kind=.Query_Path, entity_a=0, entity_b=scene.NO_ENTITY,
					a=origin, b=origin+observation.copy_vector(owner.query_direction)*owner.query_distance, value=owner.query_distance});
			hits: [2]physics.Sweep_Hit = {owner.ground_hit, owner.horizontal_hit};
			statuses: [2]physics.Status = {owner.ground_status, owner.horizontal_status};
			for hit, index in hits
			{
				if statuses[index] == .Ok
				{
					point: scene.Vec3 = observation.copy_vector(hit.sweep.location);
					append(&s.observation.packet.frame.overlays, scene.Overlay{kind=.Ray_Hit, entity_a=observation.observation_collidable(&s.observation, hit.collidable),
						entity_b=0, part_a=hit.sweep.child_b, part_b=hit.sweep.child_a,
						a=point, b=point+observation.copy_vector(hit.sweep.normal), value=hit.sweep.t0});
				}
			}
		}
	case ^direct_collision_queries.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		switch owner.tick
		{
		case 1:
			for contact in owner.manifold.convex.contacts[:owner.manifold.convex.count]
			{
				point: scene.Vec3 = observation.copy_vector(owner.pose.position)+observation.copy_vector(contact.offset);
				append(&frame.overlays, scene.Overlay{kind=.Contact, entity_a=0, entity_b=1, part_a=-1, part_b=-1,
					a=point, b=point+observation.copy_vector(owner.manifold.convex.normal), value=contact.depth});
			}
		case 2:
			append(&frame.overlays, scene.Overlay{kind=.Ray_Miss, entity_a=0, entity_b=1, part_a=-1, part_b=-1,
				a=observation.copy_vector(owner.pose.position), b={}});
		case 3:
			origin: scene.Vec3 = observation.copy_vector(owner.pose.position);
			velocity: scene.Vec3 = observation.copy_vector(direct_collision_queries.SWEEP_VELOCITY.linear);
			duration: f32 = direct_collision_queries.SWEEP_DURATION;
			append(&frame.overlays, scene.Overlay{kind=.Query_Path, entity_a=0, entity_b=scene.NO_ENTITY,
				a=origin, b=origin+velocity*duration, value=duration});
			for hit in owner.hits[:owner.count]
			{
				point: scene.Vec3 = observation.copy_vector(hit.sweep.location);
				append(&frame.overlays, scene.Overlay{kind=.Ray_Hit, entity_a=observation.observation_collidable(&s.observation, hit.collidable),
					entity_b=0, part_a=hit.sweep.child_b, part_b=hit.sweep.child_a,
					a=point, b=point+observation.copy_vector(hit.sweep.normal), value=hit.sweep.t0});
			}
		}
	case ^impulses_solver_contacts.Case:
		if owner.tick == 1
		{
			status = observation.observation_contacts(&s.observation, &owner.world, owner.events[:owner.written]);
		}
		else if owner.tick == 2
		{
			point: scene.Vec3 = s.observation.packet.frame.poses[0].position+observation.copy_vector(impulses_solver_contacts.APPLICATION_OFFSET);
			impulse: scene.Vec3 = observation.copy_vector(impulses_solver_contacts.APPLIED_IMPULSE);
			append(&s.observation.packet.frame.overlays, scene.Overlay{kind=.Line, entity_a=0, entity_b=scene.NO_ENTITY,
				part_a=-1, part_b=-1, a=point, b=point+impulse, value=linalg.length(impulse)});
		}
	case ^overlap_and_events.Case:
		status = observation.observation_contacts(&s.observation, &owner.world, owner.events[:owner.written]);
	case ^meshes.Case:
		observation_ray(&s.observation, owner.ray, ([^]physics.Ray_Hit)(&owner.hit)[:1], .Query_Path);
	case ^batched_queries.Case:
		if owner.tick < 2
		{
			observation_ray(&s.observation, owner.ray, owner.ray_hits[:owner.results[2].count], .Query_Path);
			append(&s.observation.packet.frame.overlays, scene.Overlay{kind=.Bounds,
				entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY, a=observation.copy_vector(owner.bounds.min), b=observation.copy_vector(owner.bounds.max)});
		}
		else
		{
			for query, index in owner.rays
			{
				observation_ray(&s.observation, query.ray_data.ray,
					([^]physics.Ray_Hit)(&owner.ray_results[index].ray_hit)[:1], .Query_Path);
			}
		}
	case ^sweep_queries.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		origin: scene.Vec3 = observation.copy_vector(sweep_queries.SWEEP_POSE.position);
		velocity: scene.Vec3 = observation.copy_vector(sweep_queries.SWEEP_VELOCITY.linear);
		duration: f32 = sweep_queries.SWEEP_DURATION;
		append(&frame.overlays, scene.Overlay{kind=.Query_Path, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY,
			a=origin, b=origin+velocity*duration, value=duration});
		if owner.tick > 0
		{
			point: scene.Vec3 = observation.copy_vector(owner.hit.sweep.location);
			append(&frame.overlays, scene.Overlay{kind=.Ray_Hit, entity_a=observation.observation_collidable(&s.observation, owner.hit.collidable),
				entity_b=scene.NO_ENTITY, part_a=owner.hit.sweep.child_b,
				a=point, b=point+observation.copy_vector(owner.hit.sweep.normal), value=owner.hit.sweep.t0});
		}
	case ^substepping.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		frame.tick = u64(owner.tick);
		append(&frame.overlays, scene.Overlay{kind=.Constraint, entity_a=frame.ids[0], entity_b=frame.ids[1],
			a=frame.poses[0].position, b=frame.poses[1].position, value=substepping.TARGET_DISTANCE});
		append(&frame.metrics, scene.Metric{.Substeps, f64(owner.description.solve.substeps)});
	case ^gyroscope.Case:
		frame: ^scene.Frame = &s.observation.packet.frame;
		frame.tick = u64(owner.tick);
		state: physics.Body_State;
		physics_status: physics.Status;
		state, physics_status = physics.body_get(&owner.world, owner.body);
		if physics_status != .Ok
		{
			return .Invalid_Data;
		}
		append(&frame.overlays, scene.Overlay{kind=.Angular_Velocity, entity_a=frame.ids[0],
			a=frame.poses[0].position, b=frame.poses[0].position+observation.copy_vector(state.velocity.angular)});
	}
	if status == .Ok && s.showcase_topology_changed == .Available
	{
		status = session_compact_frame(s, .After_Frame);
		s.showcase_topology_changed = .Unavailable;
	}
	return status;
}

session_compact_frame :: proc(s: ^Session, point: observation.Compact_Point) -> scene.Status
{
	parked: []u32;
	if s.recipe.scenario == .Destruction_Connectivity
	{
		parked = s.bridge_projectile_entities[:];
	}
	return observation.observation_compact(&s.observation, point, parked);
}
