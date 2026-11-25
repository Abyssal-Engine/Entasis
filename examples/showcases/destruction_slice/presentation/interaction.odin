package destruction_slice_presentation

import "core:fmt"
import slice_lab "entasis_examples:showcases/destruction_slice"
import scene "entasis_tools:physics/scene"

LIVE_HINT :: "Hold left mouse and swipe across a piece";
DEMO_CUT_LABEL :: "Demo cut";

cut_hint :: proc(status: scene.Status, waiting: scene.Availability) -> string
{
	if waiting == .Available
	{
		return "Finishing the current cut";
	}
	if status == .Budget_Exceeded
	{
		return "Cut rejected by the byte budget";
	}
	return "Cut request rejected";
}

report_cut_error :: proc(owner: ^slice_lab.Case)
{
	fmt.eprintf("SLICE_CUT_ERROR operation=%s case_tick=%d cuts=%d node=%d cut_status=%v clip_status=%v normal=%v offset=%.17g tangent=%v extent=%v origin=%v boundaries=%v\n",
		owner.operation, owner.tick, owner.cut_count, owner.pending_node, owner.last_cut_status, owner.last_clip_status,
		owner.request.normal, owner.request.offset, owner.request.tangent, owner.request.extent,
		owner.request.origin, owner.request.boundaries);
}
