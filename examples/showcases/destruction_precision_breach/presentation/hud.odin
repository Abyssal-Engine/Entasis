package destruction_precision_breach_presentation

import presentation "entasis_tools:physics/presentation"

POLICY :: presentation.Showcase_Policy{.Full_Window, 1, {19, 27, 33, 255}, .Live, .Running, 900, .Unavailable};

METRICS :: presentation.Showcase_Metrics{
	fields={
		0={.Operation_Index, .Count, 0},
		1={.Breach_Components, .Count, 0},
	},
	rows={
		0={"Material hits", {0, 0}, 1},
		1={"Wall parts", {1, 0}, 1},
	},
	field_count=2, row_count=2, timing=.None,
};

HINT :: "Click exposed stone to carve an opening. Launch the ball to test the passage.";

BUTTON_LABEL :: "Test opening";
