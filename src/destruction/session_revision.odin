// stable compound-cut jobs, metadata and native successor ownership
package destruction

import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

Session_Cut_Job :: struct
{
	job: Fracture_Job,
	publication: Fracture_Publication,
	allocation: memory.Memory_Status,
	chunk: Chunk_ID,
	worker: int,
	next: ^Session_Cut_Job,
}

Session_Revision_Phase :: enum u8
{
	Prepared,
	Collected,
	Built,
	Active,
	Cancelled,
	No_Cut,
	Failed,
	Bonds_Prepared,
	Adopted,
}

Session_Revision :: struct
{
	phase: Session_Revision_Phase,
	status: Session_Status,
	bond_status: Cut_Bonds_Status,
	asset_update_status: Asset_Update_Status,
	source: ^Session_Cluster,
	successor: memory.Buffer(Session_Cluster),
	revision: Asset_Revision,
	migration: Revision_Instance,
	commit: Revision_Commit,
	view: Asset_Cut_View,
	member: Session_Member_Fracture_Work,
	plane: cooking.Convex_Clip_Plane,
	sequence, plane_id: u64,
	job_count, cut_count: int,
	jobs: memory.Buffer(Session_Cut_Job),
	bounds: memory.Buffer(Asset_Cut_Bounds),
	selection: memory.Buffer(Asset_Cut_Child),
	members, cut_ids: memory.Buffer(Chunk_ID),
	cuts: memory.Buffer(Asset_Chunk_Cut),
	chunks: memory.Buffer(Chunk),
	bonds: memory.Buffer(Bond),
	hulls: memory.Buffer(^cooking.Cooked_Hull),
	chunk_parents: memory.Buffer(Chunk_ID),
	material_links: memory.Buffer(i32),
	bond_parents: memory.Buffer(Bond_ID),
	edits: memory.Buffer(Asset_Bond_Edit),
	interface_bonds: memory.Buffer(Bond),
	interfaces: memory.Buffer(Bond_Interface),
	vertices: memory.Buffer(physics.Vector3),
	chunk_backs: memory.Buffer(Chunk_ID),
	bond_layout: Cut_Bonds_Layout,
}
