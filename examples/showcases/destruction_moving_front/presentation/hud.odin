package destruction_moving_front_presentation

import presentation "entasis_tools:physics/presentation"

POLICY :: presentation.Showcase_Policy{.Full_Window, 1, {32, 26, 23, 255}, .Live, .Running, 900, .Unavailable};

METRICS :: presentation.Showcase_Metrics{
	fields={
		0={.Operation_Index, .Count, 0},
		1={.Front_Position, .Position, 0},
		2={.Front_Direction, .Direction, 0},
		3={.Front_Advancing, .Advancing, 0},
	},
	rows={
		0={"Local cuts", {0, 0}, 1},
		1={"X position", {1, 0}, 1},
		2={"Direction", {2, 3}, 2},
	},
	field_count=4, row_count=3, timing=.None,
};

HINT :: "Start the breaker to cut the pier bases. Hold it to reposition along the rail.";

Action :: enum
{
	Start, Pause, Reverse,
}

Button :: struct
{
	label: cstring,
	action: Action,
}

BUTTONS :: [3]Button{{"Start breaker", .Start}, {"Hold breaker", .Pause}, {"Reverse", .Reverse}};
