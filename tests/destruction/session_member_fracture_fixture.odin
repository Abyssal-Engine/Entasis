#+vet !unused-imports

package destruction_tests

import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import memory "entasis:memory"

member_fracture_test_limits :: proc "contextless" () -> destruction.Fracture_Limits
{
	limits: destruction.Fracture_Limits = jobs_test_limits();
	limits.fragments = 9;
	return limits;
}

member_fracture_test_planes :: proc (
	session: ^destruction.Session, token: destruction.Fracture_Token, asset_planes: []cooking.Convex_Clip_Plane,
)
{
	geometry, _ := destruction.session_geometry(session, token);
	center: physics.Vector3 = geometry.local_center;
	for &plane in asset_planes
	{
		plane.offset -= f64(plane.normal.x) * f64(center.x) + f64(plane.normal.y) * f64(center.y) +
			f64(plane.normal.z) * f64(center.z);
	}
}

member_fracture_test_execute :: proc (
	session: ^destruction.Session, execution: destruction.Session_Execution = .Caller, backing: ^memory.Backing_Budget = nil,
) -> destruction.Session_Status
{
	status: destruction.Session_Status = destruction.session_execute(session, execution);
	if status != .Ok
	{
		return status;
	}
	_, status = destruction.session_commit(session, 1, backing=backing);
	return status;
}
