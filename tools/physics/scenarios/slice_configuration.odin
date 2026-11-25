package scenarios

import destruction_slice "entasis_examples:showcases/destruction_slice"
import scene "entasis_tools:physics/scene"

slice_configuration :: proc "contextless" (scenario: Scenario) -> (destruction_slice.Fragment_Collider, scene.Status)
{
	#partial switch scenario
	{
	case .Destruction_Slice, .Destruction_Slice_Fruits_Mesh: return .Mesh, .Ok;
	case .Destruction_Slice_Fruits_Convex_Compound: return .Convex_Compound, .Ok;
	case: return {}, .Unsupported;
	}
}
