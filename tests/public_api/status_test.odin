package public_api_tests

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
status_contract_preserves_low_level_values_and_stable_text :: proc(t: ^testing.T)
{
	cases := []struct
	{
		status: physics.Status,
		text:   string,
	}{
		{.Ok, "ok"},
		{.Invalid_Argument, "invalid argument"},
		{.Invalid_Description, "invalid description"},
		{.Not_Found, "not found"},
		{.Capacity_Missing, "capacity missing"},
		{.Shape_In_Use, "shape in use"},
		{.Disposed, "disposed"},
		{.No_Convergence, "no convergence"},
	};
	for test_case in cases
	{
		low_level: simulation.Physics_Status = test_case.status;
		public_status: physics.Status = low_level;
		testing.expect_value(t, physics.status_text(public_status), test_case.text);
		testing.expect_value(t, physics.status_ok(public_status), public_status == .Ok);
		testing.expect_value(t, physics.status_failed(public_status), public_status != .Ok);
	}
	testing.expect_value(t, physics.status_text(physics.Status(255)), "unknown status");
}

@(test)
invalid_handle_helpers_match_low_level_sentinels :: proc(t: ^testing.T)
{
	body := physics.body_handle_invalid();
	static := physics.static_handle_invalid();
	constraint := physics.constraint_handle_invalid();
	shape := physics.shape_handle_invalid();
	testing.expect_value(t, body, simulation.body_handle_invalid());
	testing.expect_value(t, static, simulation.static_handle_invalid());
	testing.expect_value(t, constraint, simulation.constraint_handle_invalid());
	testing.expect(t, !physics.body_handle_is_valid(body));
	testing.expect(t, !physics.static_handle_is_valid(static));
	testing.expect(t, !physics.constraint_handle_is_valid(constraint));
	testing.expect(t, !physics.shape_handle_is_valid(shape));
	testing.expect(t, physics.body_handle_is_valid({0}));
	testing.expect(t, physics.static_handle_is_valid({0}));
	testing.expect(t, physics.constraint_handle_is_valid({0}));
	valid_shape, status := simulation.typed_index_create(0, 0);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect(t, physics.shape_handle_is_valid(valid_shape));
}

@(test)
caller_owned_diagnostic_records_cold_failure_without_strings :: proc(t: ^testing.T)
{
	diagnostic: physics.Diagnostic;
	physics.diagnostic_record(
		&diagnostic,
		.Invalid_Description,
		.World_Initialize,
		3,
	);
	testing.expect_value(t, diagnostic.status, physics.Status.Invalid_Description);
	testing.expect_value(t, diagnostic.operation, physics.Diagnostic_Operation.World_Initialize);
	testing.expect_value(t, diagnostic.detail, i32(3));
	physics.diagnostic_clear(&diagnostic);
	testing.expect_value(t, diagnostic.status, physics.Status.Ok);
	testing.expect_value(t, diagnostic.operation, physics.Diagnostic_Operation.None);
	testing.expect_value(t, diagnostic.detail, i32(0));
	physics.diagnostic_record(nil, .Disposed, .World_Initialize);
	physics.diagnostic_clear(nil);
}
