package physics_viewer

import "base:runtime"
import "core:slice"
import scene "entasis_tools:physics/scene"
import rendering "entasis_tools:physics/viewer/rendering"

display_frame_bytes :: proc(f: ^scene.Frame) -> u64
{
	return u64(cap(f.ids))*(size_of(u32)+size_of(scene.Pose)+size_of(scene.State))+
		u64(cap(f.overlays))*size_of(scene.Overlay)+u64(cap(f.metrics))*size_of(scene.Metric);
}

display_frame_copy :: proc(dst, src: ^scene.Frame) -> scene.Status
{
	status: scene.Status = scene.frame_reserve(dst, cap(src.ids), cap(src.overlays), cap(src.metrics));
	if status != .Ok
	{
		return status;
	}
	scene.frame_clear(dst);
	append(&dst.ids, ..src.ids[:]);
	append(&dst.poses, ..src.poses[:]);
	append(&dst.states, ..src.states[:]);
	append(&dst.overlays, ..src.overlays[:]);
	append(&dst.metrics, ..src.metrics[:]);
	dst.tick, dst.cycle, dst.phase, dst.input = src.tick, src.cycle, src.phase, src.input;
	return .Ok;
}

// within one epoch, publication transfers the old immutable geometry payloads.
// the staged packet owns its headers, frame and newly copied payloads
display_packet_stage :: proc(next, source, displayed: ^scene.Scene_Packet, available: u64,
	required: ^u64) -> (prefix: int, result: scene.Status)
{
	if source.definition_epoch == displayed.definition_epoch
	{
		prefix = len(displayed.geometries);
	}
	required^ = display_frame_bytes(&source.frame)+u64(len(source.geometries))*size_of(scene.Geometry)+
		u64(len(source.entities))*size_of(scene.Entity);
	for &g in source.geometries[prefix:]
	{
		required^ += scene.geometry_bytes(&g)-size_of(scene.Geometry);
	}
	if required^ > available
	{
		return 0, .Budget_Exceeded;
	}
	if reserve(&next.geometries, len(source.geometries)) != nil || reserve(&next.entities, len(source.entities)) != nil
	{
		return 0, .Out_Of_Memory;
	}
	append(&next.geometries, ..displayed.geometries[:prefix]);
	for &g in source.geometries[prefix:]
	{
		value: scene.Geometry = {kind=g.kind, size=g.size, minimum=g.minimum, maximum=g.maximum};
		append(&next.geometries, value);
		dst: ^scene.Geometry = &next.geometries[len(next.geometries)-1];
		allocation: runtime.Allocator_Error;
		dst.vertices, allocation = slice.clone(g.vertices);
		if allocation != nil
		{
			return prefix, .Out_Of_Memory;
		}
		dst.indices, allocation = slice.clone(g.indices);
		if allocation != nil
		{
			return prefix, .Out_Of_Memory;
		}
		dst.children, allocation = slice.clone(g.children);
		if allocation != nil
		{
			return prefix, .Out_Of_Memory;
		}
	}
	append(&next.entities, ..source.entities[:]);
	next.definition_epoch = source.definition_epoch;
	return prefix, display_frame_copy(&next.frame, &source.frame);
}

display_packet_release :: proc(p: ^scene.Scene_Packet, transferred: int)
{
	for &g in p.geometries[:transferred]
	{
		g = {};
	}
	scene.packet_destroy(p);
}

viewer_current_publish :: proc(v: ^Viewer, source: ^scene.Scene_Packet, held: u64, required: ^u64) -> scene.Status
{
	pane: ^Pane = &v.panes[0];
	old: ^scene.Scene_Packet = &pane.live_display;
	if old.definition_epoch == source.definition_epoch && len(old.geometries) == len(source.geometries) &&
		len(old.entities) == len(source.entities) && cap(old.frame.ids) >= cap(source.frame.ids) &&
		cap(old.frame.overlays) >= cap(source.frame.overlays) && cap(old.frame.metrics) >= cap(source.frame.metrics)
	{
		status: scene.Status = display_frame_copy(&old.frame, &source.frame);
		if status == .Ok
		{
			pane.publication_prepared = .Unavailable;
		}
		return status;
	}
	next: scene.Scene_Packet;
	staged_bytes: u64;
	prefix, status := display_packet_stage(&next, source, old, v.budget-held, &staged_bytes);
	if status != .Ok
	{
		display_packet_release(&next, prefix);
		required^ = held+staged_bytes;
		return status;
	}
	other: u64 = held-pane.renderer.bytes+staged_bytes;
	replaced: scene.Availability = .Available if pane.renderer.definition_epoch != next.definition_epoch ||
		pane.renderer.geometry_count != len(next.geometries) || pane.renderer.entity_count != len(next.entities) else .Unavailable;
	status = rendering.renderer_reconcile(&pane.renderer, &next, v.budget-other, v.ui.filter);
	if status != .Ok
	{
		display_packet_release(&next, prefix);
		required^ = other+pane.renderer.required_bytes;
		return status;
	}
	display_packet_release(old, prefix);
	old^ = next;
	pane.publication_prepared, pane.publication_filter = replaced, v.ui.filter;
	return .Ok;
}
