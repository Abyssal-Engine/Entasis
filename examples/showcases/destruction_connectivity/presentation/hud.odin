package destruction_connectivity_presentation

import presentation "entasis_tools:physics/presentation"

POLICY :: presentation.Showcase_Policy{.Full_Window, 1, {28, 31, 38, 255}, .Live, .Running, 900, .Unavailable};

METRICS :: presentation.Showcase_Metrics{
	fields={
		0={.Bridge_Shots_Fired, .Count, 0},
		1={.Bridge_Ball_Contacts, .Count, 0},
		2={.Bridge_Runtime_Cuts, .Count, 0},
		3={.Bridge_Span_Released, .Span, 0},
		4={.Bridge_Balls_In_Flight, .Count, 0},
	},
	rows={
		0={"Shots / ball contacts", {0, 1}, 2},
		1={"Runtime cuts", {2, 0}, 1},
		2={"Center span", {3, 0}, 1},
		3={"Balls in flight", {4, 0}, 1},
	},
	field_count=5, row_count=4, timing=.Destruction,
};

AUTHORED_TITLE :: "Watchtower Bridge";
BLOCKED_HINT :: "Muzzle blocked";
