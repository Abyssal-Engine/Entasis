package physics_viewer

import precision_breach_art "entasis_examples:showcases/destruction_precision_breach/presentation"
import moving_front_art "entasis_examples:showcases/destruction_moving_front/presentation"
import blast_cover_art "entasis_examples:showcases/destruction_blast_cover/presentation"
import showcase_art "entasis_tools:physics/presentation"
import scene "entasis_tools:physics/scene"

destruction_showcase_presentation :: proc(presentation: showcase_art.Showcase) -> scene.Availability
{
	#partial switch presentation
	{
	case .Connectivity, .Blast_Cover, .Moving_Front, .Precision_Breach: return .Available;
	case: return .Unavailable;
	}
}

destruction_showcase_hint :: proc(presentation: showcase_art.Showcase) -> string
{
	#partial switch presentation
	{
	case .Blast_Cover: return blast_cover_art.HINT;
	case .Moving_Front: return moving_front_art.HINT;
	case .Precision_Breach: return precision_breach_art.HINT;
	case: return "";
	}
}
