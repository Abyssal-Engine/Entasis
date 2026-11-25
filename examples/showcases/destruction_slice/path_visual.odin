// both physical backends publish the same finite visual section
package destruction_slice

import physics "entasis:physics"
import mesh_cut "mesh_cut"

case_mesh_output_budget :: proc(c: ^Case, budget: Case_Budget) -> mesh_cut.Output_Budget
{
	if budget.step_limit == max(u64)
	{
		return {available=max(u64)};
	}
	return {available=case_remaining_bytes(budget.step_limit, case_path_admitted_bytes(c)+case_staged_bytes(c))};
}

case_path_visual_prepare :: proc(c: ^Case, node: ^Fracture_Node, source: ^mesh_cut.Mesh,
	normal: physics.Vector3, offset: f64, origin: physics.Vector3,
	rays: [][3]f32, workspace: ^mesh_cut.Path_Workspace, budget: Case_Budget) -> physics.Status
{
	selected_source: ^mesh_cut.Mesh = source;
	hull_mesh: mesh_cut.Mesh;
	defer mesh_cut.destroy(&hull_mesh);
	visual: ^mesh_cut.Mesh = &node.visual;
	if node.geometry == .Hull
	{
		if selected_source == nil
		{
			status: physics.Status;
			hull_mesh, status = case_path_hull_mesh(node, budget.admission);
			if status != .Ok
			{
				return status;
			}
			selected_source = &hull_mesh;
		}
		visual = selected_source;
	}
	cut_status: mesh_cut.Status;
	output: mesh_cut.Output_Budget = case_mesh_output_budget(c, budget);
	output_limit: ^mesh_cut.Output_Budget = &output if output.available != max(u64) || budget.admission != nil else nil;
	if c.path.ray_count > 0
	{
		c.pending_visual[0], c.pending_visual[1], cut_status = mesh_cut.split_path(visual,
			{origin.x, origin.y, origin.z}, rays, workspace, output_limit);
	}
	else
	{
		c.pending_visual[0], c.pending_visual[1], cut_status = mesh_cut.split(visual,
			{normal.x, normal.y, normal.z}, offset, output_limit);
	}
	return case_path_mesh_status(cut_status, budget.admission, output);
}

case_visual_pending_destroy :: proc (c: ^Case)
{
	for &visual in c.pending_visual
	{
		mesh_cut.destroy(&visual);
	}
}
