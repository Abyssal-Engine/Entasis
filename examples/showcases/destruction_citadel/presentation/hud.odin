package destruction_citadel_presentation

import presentation "entasis_tools:physics/presentation"

POLICY :: presentation.Showcase_Policy{.Full_Window, 1, {15, 21, 30, 255}, .Scripted, .Paused, 0, .Available};

METRICS :: presentation.Showcase_Metrics{
	fields={
		0={.Operation_Index, .Count, 0},
		1={.Destruction_Pieces, .Count, 0},
		2={.Impact_Tick, .Impact, 0},
	},
	rows={
		0={"Runtime cuts", {0, 0}, 1},
		1={"Pieces", {1, 0}, 1},
		2={"First impact tick", {2, 0}, 1},
	},
	field_count=3, row_count=3, timing=.Cut,
};
