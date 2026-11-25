// convex publication stages native copies before moving any cooked source owner
package destruction_slice

import math "entasis:math"
import memory "entasis:memory"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

Convex_Publication :: struct
{
	cells: [2]memory.Buffer(Convex_Cell),
	leaves: [2]memory.Buffer(physics.Shape_Handle),
	cell_count, leaf_count: [2]int,
	children: memory.Buffer(physics.Compound_Child),
	masses: memory.Buffer(physics.Compound_Mass_Child),
}

// returns every successful leaf import to the caller, including a failed prefix
// one native hull aliases its sole leaf, while a compound owns only descriptors
convex_partition_import :: proc(world: ^physics.World, workspace: ^Convex_Partition_Workspace,
	sources: []Convex_Partition_Source, side: mesh_cut.Side, leaves: []physics.Shape_Handle,
	children: []physics.Compound_Child, masses: []physics.Compound_Mass_Child,
) -> (physics.Shape_Handle, physics.Compound_Mass_Properties, int, physics.Status)
{
	count: int;
	for output in workspace.outputs.memory[:workspace.output_count]
	{
		if output.side == side
		{
			count += 1;
		}
	}
	if count == 0 || len(leaves) < count || len(children) < count || len(masses) < count
	{
		return physics.shape_handle_invalid(), {}, 0, .Capacity_Missing;
	}
	count = 0;
	for output in workspace.outputs.memory[:workspace.output_count]
	{
		if output.side != side
		{
			continue;
		}
		cell: ^Convex_Cell = &workspace.rows.memory[output.row_index].cell;
		masses[count] = {local_position=cell.root_center, mass=cell.mass, inertia_tensor=cell.tensor};
		leaves[count] = physics.shape_handle_invalid();
		count += 1;
	}
	properties: physics.Compound_Mass_Properties;
	status: physics.Status;
	properties, status = physics.compound_mass_properties_precomputed(masses[:count]);
	if status != .Ok
	{
		return physics.shape_handle_invalid(), {}, 0, status;
	}
	imported: int;
	for output in workspace.outputs.memory[:workspace.output_count]
	{
		if output.side != side
		{
			continue;
		}
		hull := convex_partition_hull(workspace, sources, output.row_index);
		leaves[imported], status = physics.shape_import_convex_hull(world, hull);
		if status != .Ok
		{
			return physics.shape_handle_invalid(), properties, imported, status;
		}
		cell: ^Convex_Cell = &workspace.rows.memory[output.row_index].cell;
		children[imported] = physics.compound_child(leaves[imported],
			{position=math.vector3_subtract(cell.root_center, properties.center), orientation={w=1}});
		imported += 1;
	}
	if count == 1
	{
		return leaves[0], properties, imported, .Ok;
	}
	root: physics.Shape_Handle;
	root, status = physics.shape_import_big_compound(world, children[:count]);
	return root, properties, imported, status;
}

// acquired destination storage owns no cooked cell until the parent is retired
case_convex_publication_reserve :: proc(c: ^Case, budget: Case_Budget) -> physics.Status
{
	p: ^Convex_Publication = &c.convex_publication;
	required: [2]int;
	for output in c.convex.outputs.memory[:c.convex.output_count]
	{
		required[int(output.side)] += 1;
	}
	slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	maximum: int = max(required[0], required[1]);
	for side: int = 0; side < 2; side += 1
	{
		if case_path_scratch_slot(p.cells[side], required[side], slots[:]) != .Ok ||
			case_path_scratch_slot(p.leaves[side], required[side], slots[:]) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	if case_path_scratch_slot(p.children, maximum, slots[:]) != .Ok ||
		case_path_scratch_slot(p.masses, maximum, slots[:]) != .Ok ||
		case_path_admit_slots(c, slots[:], budget) != .Ok
	{
		return .Capacity_Missing;
	}
	for side: int = 0; side < 2; side += 1
	{
		if case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &p.cells[side], required[side], 0), budget.admission) != .Ok
		{
			return .Capacity_Missing;
		}
		for &cell in p.cells[side].memory[:required[side]]
		{
			cell = {};
		}
		p.cell_count[side] = required[side];
		if case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &p.leaves[side], required[side], 0), budget.admission) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	if case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &p.children, maximum, 0), budget.admission) != .Ok ||
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &p.masses, maximum, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

case_convex_discard :: proc(c: ^Case) -> physics.Status
{
	p: ^Convex_Publication = &c.convex_publication;
	for side: int = 0; side < 2; side += 1
	{
		root: physics.Shape_Handle = c.path.shapes[side];
		if root != physics.shape_handle_invalid()
		{
			if physics.shape_remove(&c.world, root) != .Ok
			{
				return .Shape_In_Use;
			}
			c.path.shapes[side] = physics.shape_handle_invalid();
			for &leaf in p.leaves[side].memory[:p.leaf_count[side]]
			{
				if leaf == root
				{
					leaf = physics.shape_handle_invalid();
				}
			}
		}
		for &leaf in p.leaves[side].memory[:p.leaf_count[side]]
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
		for &cell in p.cells[side].memory[:p.cell_count[side]]
		{
			if cell.cooked.state == .Ready && cooking.cooked_hull_destroy(&cell.cooked) != .Ok
			{
				return .Shape_In_Use;
			}
		}
		p.leaf_count[side], p.cell_count[side] = 0, 0;
		if p.leaves[side].memory != nil
		{
			_ = memory.buffer_pool_return(&c.storage_pool, &p.leaves[side]);
		}
		if p.cells[side].memory != nil
		{
			_ = memory.buffer_pool_return(&c.storage_pool, &p.cells[side]);
		}
	}
	return convex_partition_workspace_reset(&c.convex);
}

// native release is resumable, and cooked cells remain valid for commit transfer
case_convex_node_destroy :: proc(c: ^Case, node: ^Fracture_Node) -> physics.Status
{
	for &cell in node.cells.memory[:node.cell_count]
	{
		if cell.cooked.state == .Ready && cooking.cooked_hull_destroy(&cell.cooked) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	node.cell_count, node.leaf_count = 0, 0;
	if node.cells.memory != nil
	{
		_ = memory.buffer_pool_return(&c.storage_pool, &node.cells);
	}
	if node.native_leaves.memory != nil
	{
		_ = memory.buffer_pool_return(&c.storage_pool, &node.native_leaves);
	}
	return .Ok;
}

case_convex_cut_next :: proc(c: ^Case, budget: Case_Budget) -> physics.Status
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
	c.operation = "convex partition preparation";
	status = case_convex_prepare(c, node, parent, budget);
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
			return .Ok;
		}
		return status;
	}
	commit_status: destruction.Commit_Status;
	if physics.body_awaken(&c.world, node.body) != .Ok
	{
		status = .Shape_In_Use;
	}
	else
	{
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
		p.state = .Retirement_Blocked;
		return status;
	}
	publication: ^Convex_Publication = &c.convex_publication;
	for side: int = 0; side < 2; side += 1
	{
		count: int;
		for output in c.convex.outputs.memory[:c.convex.output_count]
		{
			if int(output.side) != side
			{
				continue;
			}
			row: ^Convex_Partition_Row = &c.convex.rows.memory[output.row_index];
			cell: ^Convex_Cell = &publication.cells[side].memory[count];
			cell^ = row.cell;
			if row.source_index >= 0
			{
				cell.cooked = node.cells.memory[row.source_index].cooked;
				node.cells.memory[row.source_index].cooked = {};
			}
			else
			{
				row.cell.cooked = {};
			}
			count += 1;
		}
	}
	if node.geometry == .Convex_Compound && case_convex_node_destroy(c, node) != .Ok
	{
		p.state = .Retirement_Blocked;
		return .Shape_In_Use;
	}
	mesh_cut.destroy(&node.visual);
	mesh_cut.destroy(&node.proxy);
	if convex_partition_workspace_reset(&c.convex) != .Ok
	{
		p.state = .Retirement_Blocked;
		return .Shape_In_Use;
	}
	record: ^Cut_Record = case_cut_record(c, c.cut_count);
	c.latest_cut_parent, c.latest_cut_children = c.pending_node, {c.node_count, c.node_count+1};
	node.state = .Retired;
	for side: int = 0; side < 2; side += 1
	{
		child: ^Fracture_Node = &record.nodes[side];
		child^ = {state=.Live, geometry=.Convex_Compound, body=p.bodies[side], shape=p.shapes[side],
			root=node.root, parent=c.pending_node, pending_next=-1, depth=node.depth+1,
			mass=p.masses[side], root_offset=p.centers[side], visual=c.pending_visual[side],
			cells=publication.cells[side], cell_count=publication.cell_count[side],
			native_leaves=publication.leaves[side], leaf_count=publication.leaf_count[side]};
		publication.cells[side], publication.leaves[side] = {}, {};
		publication.cell_count[side], publication.leaf_count[side] = 0, 0;
		p.bodies[side], p.shapes[side] = physics.body_handle_invalid(), physics.shape_handle_invalid();
		c.pending_visual[side] = {};
		c.node_count += 1;
	}
	p.added = 0;
	case_path_clear_request(c);
	c.cut_count += 1;
	c.topology_revision += 1;
	c.body_count += 1;
	c.convex_body_count += 1 if node.geometry == .Convex_Compound else 2;
	c.last_cut_status, c.last_clip_status = .Ok, .Ok;
	c.operation = "ready";
	return .Ok;
}
