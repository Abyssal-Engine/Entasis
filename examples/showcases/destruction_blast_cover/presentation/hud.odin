package destruction_blast_cover_presentation

import presentation "entasis_tools:physics/presentation"

POLICY :: presentation.Showcase_Policy{.Full_Window, 1, {24, 31, 35, 255}, .Live, .Running, 900, .Unavailable};

METRICS :: presentation.Showcase_Metrics{
	fields={
		0={.Operation_Index, .Count, 0},
		1={.Blast_Charge_Strength, .Count, 0},
		2={.Blast_Target_A_Exposure, .Percent, 0},
		3={.Blast_Target_B_Exposure, .Percent, 0},
	},
	rows={
		0={"Detonations", {0, 0}, 1},
		1={"Charge", {1, 0}, 1},
		2={"Exposed / covered", {2, 3}, 2},
	},
	field_count=4, row_count=3, timing=.None,
};

HINT :: "Detonate the charge and compare the two gatehouses. Click the ground to move it.";

Action :: enum
{
	Detonate, Strength,
}

Button :: struct
{
	label: cstring,
	action: Action,
	strength: f32,
}

BUTTONS :: [3]Button{{"Detonate", .Detonate, 0}, {"Charge: 16", .Strength, 16}, {"Charge: 32", .Strength, 32}};
