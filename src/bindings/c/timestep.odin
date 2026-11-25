package entasis_c

import "base:runtime"
import physics "entasis:physics"

abi_fixed_stepper :: #force_inline proc "contextless" (
	timestep: f32,
	maximum_steps: u8,
) -> Entasis_Fixed_Stepper
{
	return transmute(Entasis_Fixed_Stepper)physics.fixed_stepper(timestep, maximum_steps);
}

abi_fixed_stepper_reset :: #force_inline proc "contextless" (
	stepper: ^Entasis_Fixed_Stepper,
) -> Entasis_Status
{
	return abi_status(physics.fixed_stepper_reset((^physics.Fixed_Stepper)(stepper)));
}

abi_fixed_stepper_update :: proc "contextless" (
	stepper: ^Entasis_Fixed_Stepper,
	world: ^Entasis_World,
	elapsed: f32,
	out_steps: ^u32,
	out_alpha: ^f32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_steps != nil
	{
		out_steps^ = 0;
	}
	if out_alpha != nil
	{
		out_alpha^ = 0;
	}
	if stepper == nil || out_steps == nil || out_alpha == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .World_Initialize);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .World_Initialize);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	steps, alpha, status := physics.fixed_stepper_update(
		(^physics.Fixed_Stepper)(stepper), &resource.world, elapsed,
	);
	out_steps^ = u32(max(steps, 0));
	out_alpha^ = alpha;
	return abi_status_finish(status, diagnostic, .World_Initialize);
}

abi_solve_description_substeps :: #force_inline proc "contextless" (
	substeps, velocity_iterations, fallback_batch_threshold: i32,
) -> Entasis_Solve_Description
{
	value := physics.solve_description_substeps(
		int(substeps), int(velocity_iterations), int(fallback_batch_threshold),
	);
	return {
		struct_size=u32(size_of(Entasis_Solve_Description)),
		struct_version=ENTASIS_STRUCT_VERSION,
		velocity_iterations=value.velocity_iterations,
		substeps=value.substeps,
		fallback_batch_threshold=value.fallback_batch_threshold,
	};
}
#assert(size_of(Entasis_Constraint_Handle) == size_of(physics.Constraint_Handle));
#assert(align_of(Entasis_Constraint_Handle) == align_of(physics.Constraint_Handle));
#assert(size_of(Entasis_Body_Handle) == size_of(physics.Body_Handle));
#assert(align_of(Entasis_Body_Handle) == align_of(physics.Body_Handle));
#assert(size_of(Entasis_Static_Handle) == size_of(physics.Static_Handle));
#assert(align_of(Entasis_Static_Handle) == align_of(physics.Static_Handle));
#assert(size_of(Entasis_Motor_Settings) == size_of(physics.Motor_Settings));
#assert(align_of(Entasis_Motor_Settings) == align_of(physics.Motor_Settings));
#assert(size_of(Entasis_Servo_Settings) == size_of(physics.Servo_Settings));
#assert(align_of(Entasis_Servo_Settings) == align_of(physics.Servo_Settings));
#assert(size_of(Entasis_Ball_Socket) == size_of(physics.Ball_Socket));
#assert(align_of(Entasis_Ball_Socket) == align_of(physics.Ball_Socket));
#assert(size_of(Entasis_Angular_Hinge) == size_of(physics.Angular_Hinge));
#assert(align_of(Entasis_Angular_Hinge) == align_of(physics.Angular_Hinge));
#assert(size_of(Entasis_Angular_Swivel_Hinge) == size_of(physics.Angular_Swivel_Hinge));
#assert(align_of(Entasis_Angular_Swivel_Hinge) == align_of(physics.Angular_Swivel_Hinge));
#assert(size_of(Entasis_Swing_Limit) == size_of(physics.Swing_Limit));
#assert(align_of(Entasis_Swing_Limit) == align_of(physics.Swing_Limit));
#assert(size_of(Entasis_Twist_Servo) == size_of(physics.Twist_Servo));
#assert(align_of(Entasis_Twist_Servo) == align_of(physics.Twist_Servo));
#assert(size_of(Entasis_Twist_Limit) == size_of(physics.Twist_Limit));
#assert(align_of(Entasis_Twist_Limit) == align_of(physics.Twist_Limit));
#assert(size_of(Entasis_Twist_Motor) == size_of(physics.Twist_Motor));
#assert(align_of(Entasis_Twist_Motor) == align_of(physics.Twist_Motor));
#assert(size_of(Entasis_Angular_Servo) == size_of(physics.Angular_Servo));
#assert(align_of(Entasis_Angular_Servo) == align_of(physics.Angular_Servo));
#assert(size_of(Entasis_Angular_Motor) == size_of(physics.Angular_Motor));
#assert(align_of(Entasis_Angular_Motor) == align_of(physics.Angular_Motor));
#assert(size_of(Entasis_Weld) == size_of(physics.Weld));
#assert(align_of(Entasis_Weld) == align_of(physics.Weld));
#assert(size_of(Entasis_Volume_Constraint) == size_of(physics.Volume_Constraint));
#assert(align_of(Entasis_Volume_Constraint) == align_of(physics.Volume_Constraint));
#assert(size_of(Entasis_Distance_Servo) == size_of(physics.Distance_Servo));
#assert(align_of(Entasis_Distance_Servo) == align_of(physics.Distance_Servo));
#assert(size_of(Entasis_Distance_Limit) == size_of(physics.Distance_Limit));
#assert(align_of(Entasis_Distance_Limit) == align_of(physics.Distance_Limit));
#assert(size_of(Entasis_Center_Distance_Constraint) == size_of(physics.Center_Distance_Constraint));
#assert(align_of(Entasis_Center_Distance_Constraint) == align_of(physics.Center_Distance_Constraint));
#assert(size_of(Entasis_Area_Constraint) == size_of(physics.Area_Constraint));
#assert(align_of(Entasis_Area_Constraint) == align_of(physics.Area_Constraint));
#assert(size_of(Entasis_Point_On_Line_Servo) == size_of(physics.Point_On_Line_Servo));
#assert(align_of(Entasis_Point_On_Line_Servo) == align_of(physics.Point_On_Line_Servo));
#assert(size_of(Entasis_Linear_Axis_Servo) == size_of(physics.Linear_Axis_Servo));
#assert(align_of(Entasis_Linear_Axis_Servo) == align_of(physics.Linear_Axis_Servo));
#assert(size_of(Entasis_Linear_Axis_Motor) == size_of(physics.Linear_Axis_Motor));
#assert(align_of(Entasis_Linear_Axis_Motor) == align_of(physics.Linear_Axis_Motor));
#assert(size_of(Entasis_Linear_Axis_Limit) == size_of(physics.Linear_Axis_Limit));
#assert(align_of(Entasis_Linear_Axis_Limit) == align_of(physics.Linear_Axis_Limit));
#assert(size_of(Entasis_Angular_Axis_Motor) == size_of(physics.Angular_Axis_Motor));
#assert(align_of(Entasis_Angular_Axis_Motor) == align_of(physics.Angular_Axis_Motor));
#assert(size_of(Entasis_One_Body_Angular_Servo) == size_of(physics.One_Body_Angular_Servo));
#assert(align_of(Entasis_One_Body_Angular_Servo) == align_of(physics.One_Body_Angular_Servo));
#assert(size_of(Entasis_One_Body_Angular_Motor) == size_of(physics.One_Body_Angular_Motor));
#assert(align_of(Entasis_One_Body_Angular_Motor) == align_of(physics.One_Body_Angular_Motor));
#assert(size_of(Entasis_One_Body_Linear_Servo) == size_of(physics.One_Body_Linear_Servo));
#assert(align_of(Entasis_One_Body_Linear_Servo) == align_of(physics.One_Body_Linear_Servo));
#assert(size_of(Entasis_One_Body_Linear_Motor) == size_of(physics.One_Body_Linear_Motor));
#assert(align_of(Entasis_One_Body_Linear_Motor) == align_of(physics.One_Body_Linear_Motor));
#assert(size_of(Entasis_Swivel_Hinge) == size_of(physics.Swivel_Hinge));
#assert(align_of(Entasis_Swivel_Hinge) == align_of(physics.Swivel_Hinge));
#assert(size_of(Entasis_Hinge) == size_of(physics.Hinge));
#assert(align_of(Entasis_Hinge) == align_of(physics.Hinge));
#assert(size_of(Entasis_Ball_Socket_Motor) == size_of(physics.Ball_Socket_Motor));
#assert(align_of(Entasis_Ball_Socket_Motor) == align_of(physics.Ball_Socket_Motor));
#assert(size_of(Entasis_Ball_Socket_Servo) == size_of(physics.Ball_Socket_Servo));
#assert(align_of(Entasis_Ball_Socket_Servo) == align_of(physics.Ball_Socket_Servo));
#assert(size_of(Entasis_Angular_Axis_Gear_Motor) == size_of(physics.Angular_Axis_Gear_Motor));
#assert(align_of(Entasis_Angular_Axis_Gear_Motor) == align_of(physics.Angular_Axis_Gear_Motor));
#assert(size_of(Entasis_Center_Distance_Limit) == size_of(physics.Center_Distance_Limit));
#assert(align_of(Entasis_Center_Distance_Limit) == align_of(physics.Center_Distance_Limit));
#assert(size_of(Entasis_Constraint_Info) == size_of(physics.Constraint_Info));
#assert(align_of(Entasis_Constraint_Info) == align_of(physics.Constraint_Info));
#assert(size_of(Entasis_Fixed_Stepper) == size_of(physics.Fixed_Stepper));
#assert(align_of(Entasis_Fixed_Stepper) == align_of(physics.Fixed_Stepper));
#assert(size_of(Entasis_Solver_Contact_Point) == size_of(physics.Solver_Contact_Point));
#assert(align_of(Entasis_Solver_Contact_Point) == align_of(physics.Solver_Contact_Point));
#assert(size_of(Entasis_Solver_Contact_Data) == size_of(physics.Solver_Contact_Data));
#assert(align_of(Entasis_Solver_Contact_Data) == align_of(physics.Solver_Contact_Data));
