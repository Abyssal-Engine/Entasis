package destruction_slice_presentation

import presentation "entasis_tools:physics/presentation"

POLICY :: presentation.Showcase_Policy{.Full_Window, 1, {15, 21, 30, 255}, .Live, .Running, 540, .Unavailable};

METRICS :: presentation.Showcase_Metrics{
	fields={
		0={.Operation_Index, .Count, 0},
		1={.Destruction_Pieces, .Count, 0},
	},
	rows={
		0={"Runtime cuts", {0, 0}, 1},
		1={"Pieces", {1, 0}, 1},
	},
	field_count=2, row_count=2, timing=.Cut,
};
