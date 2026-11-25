// staged replacement retains every deletion obligation until publication
package destruction_slice

import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

// keep the admitted byte ceiling until case_step consumes the last queued target
case_path_clear_request :: proc(c: ^Case)
{
	c.path.state, c.path.ray_count, c.path.origin = .Empty, 0, {};
}

case_path_discard :: proc(c: ^Case) -> physics.Status
{
	p: ^Path_Cut = &c.path;
	if p.state != .Empty && p.state != .Requested
	{
		for p.added > 0
		{
			side: int = p.added-1;
			if physics.body_awaken(&c.world, p.bodies[side]) != .Ok ||
				physics.body_remove(&c.world, p.bodies[side]) != .Ok
			{
				p.state = .Retirement_Blocked;
				return .Shape_In_Use;
			}
			p.bodies[side] = physics.body_handle_invalid();
			p.added -= 1;
		}
		if c.convex.row_count > 0 || c.convex_publication.cell_count[0] > 0 || c.convex_publication.cell_count[1] > 0
		{
			if case_convex_discard(c) != .Ok
			{
				p.state = .Retirement_Blocked;
				return .Shape_In_Use;
			}
		}
		for side: int = 0; side < 2; side += 1
		{
			if p.shapes[side] != physics.shape_handle_invalid()
			{
				if physics.shape_remove(&c.world, p.shapes[side]) != .Ok
				{
					p.state = .Retirement_Blocked;
					return .Shape_In_Use;
				}
				p.shapes[side] = physics.shape_handle_invalid();
			}
			if p.cooked[side].state == .Ready && cooking.cooked_mesh_destroy(&p.cooked[side]) != .Ok
			{
				p.state = .Retirement_Blocked;
				return .Shape_In_Use;
			}
			mesh_cut.destroy(&p.proxies[side]);
		}
	}
	case_visual_pending_destroy(c);
	p.state = .Requested if p.ray_count > 0 else .Empty;
	return .Ok;
}

// historical body handles remain available to observation retirement
case_owned_release :: proc(c: ^Case, node: ^Fracture_Node) -> physics.Status
{
	if node.release == .Live
	{
		if physics.body_awaken(&c.world, node.body) != .Ok
		{
			return .Shape_In_Use;
		}
		commit_status: destruction.Commit_Status;
		commit_status, _, _ = destruction.commit_reserve_removal(&c.world, node.body, 0);
		if commit_status != .Ok || physics.body_remove(&c.world, node.body) != .Ok
		{
			return .Shape_In_Use;
		}
		node.release = .Body_Removed;
	}
	if node.release == .Body_Removed
	{
		root: physics.Shape_Handle = node.shape;
		if root != physics.shape_handle_invalid()
		{
			if physics.shape_remove(&c.world, root) != .Ok
			{
				return .Shape_In_Use;
			}
			node.shape = physics.shape_handle_invalid();
			if node.geometry == .Convex_Compound
			{
				for &leaf in node.native_leaves.memory[:node.leaf_count]
				{
					if leaf == root
					{
						leaf = physics.shape_handle_invalid();
					}
				}
			}
		}
		if node.geometry == .Convex_Compound
		{
			for &leaf in node.native_leaves.memory[:node.leaf_count]
			{
				if leaf != physics.shape_handle_invalid()
				{
					if physics.shape_remove(&c.world, leaf) != .Ok
					{
						return .Shape_In_Use;
					}
					leaf = physics.shape_handle_invalid();
				}
			}
		}
		node.release = .Shape_Removed;
	}
	return .Ok;
}

case_path_retire_parent :: proc(c: ^Case, node: ^Fracture_Node) -> physics.Status
{
	if node.geometry != .Hull
	{
		return case_owned_release(c, node);
	}
	if destruction.session_unregister(&c.session, node.token) != .Ok
	{
		return .Shape_In_Use;
	}
	if node.depth == 0
	{
		if physics.body_remove(&c.world, node.body) != .Ok
		{
			return .Shape_In_Use;
		}
		c.parents[node.root] = physics.body_handle_invalid();
		if physics.shape_remove(&c.world, c.original_shapes[node.root]) != .Ok
		{
			return .Shape_In_Use;
		}
		c.original_shapes[node.root] = physics.shape_handle_invalid();
	}
	return .Ok;
}

case_path_cut_next :: proc(c: ^Case, budget: Case_Budget = UNBOUNDED_CASE_BUDGET) -> physics.Status
{
	p: ^Path_Cut = &c.path;
	node: ^Fracture_Node = case_node(c, c.pending_node);
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(&c.world, node.body);
	if status != .Ok
	{
		return status;
	}
	if p.ray_count == 0 && c.request.extent == .Perspective &&
		case_mesh_request_section(node, parent.pose, &c.request) == .Missing
	{
		c.operation = "perspective mesh target miss";
		return .Ok;
	}
	c.operation = "curved mesh preparation";
	status = case_path_prepare(c, node, parent, budget);
	if status != .Ok
	{
		if case_path_discard(c) != .Ok
		{
			case_admission_clear(budget.admission);
			return .Shape_In_Use;
		}
		if status == .Not_Found
		{
			case_path_clear_request(c);
			c.operation = "curved mesh target miss";
			return .Ok;
		}
		return status;
	}
	c.operation = "curved body replacement";
	if physics.body_awaken(&c.world, node.body) != .Ok
	{
		status = .Shape_In_Use;
	}
	else
	{
		commit_status: destruction.Commit_Status;
		commit_status, status, _ = destruction.commit_reserve_removal(&c.world, node.body, 2);
		if commit_status != .Ok && status == .Ok
		{
			status = .Invalid_Description;
		}
	}
	if status == .Ok
	{
		p.added, status = physics.body_add_batch(&c.world, p.descriptions[:], p.bodies[:]);
	}
	if status != .Ok
	{
		return status if case_path_discard(c) == .Ok else .Shape_In_Use;
	}
	p.state = .Added;
	status = case_path_retire_parent(c, node);
	if status != .Ok
	{
		// retirement can already have removed the source. reset must finish cleanup
		p.state = .Retirement_Blocked;
		return status;
	}
	record: ^Cut_Record = case_cut_record(c, c.cut_count);
	c.latest_cut_parent, c.latest_cut_children = c.pending_node, {c.node_count, c.node_count+1};
	node.state = .Retired;
	for side: int = 0; side < 2; side += 1
	{
		child: ^Fracture_Node = &record.nodes[side];
		child^ = {state=.Live, geometry=.Mesh, body=p.bodies[side], shape=p.shapes[side],
			root=node.root, parent=c.pending_node, pending_next=-1, depth=node.depth+1,
			mass=p.masses[side], root_offset=p.centers[side], proxy=p.proxies[side], visual=c.pending_visual[side]};
		p.proxies[side], c.pending_visual[side] = {}, {};
		p.bodies[side], p.shapes[side] = physics.body_handle_invalid(), physics.shape_handle_invalid();
		c.node_count += 1;
	}
	p.added = 0;
	mesh_cut.destroy(&node.visual);
	mesh_cut.destroy(&node.proxy);
	case_path_clear_request(c);
	c.cut_count += 1;
	c.topology_revision += 1;
	c.body_count += 1;
	c.mesh_body_count += 1 if node.geometry == .Mesh else 2;
	c.last_cut_status, c.last_clip_status = .Ok, .Ok;
	c.operation = "ready";
	return .Ok;
}
