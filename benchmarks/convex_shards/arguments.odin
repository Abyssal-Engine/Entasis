package convex_shards

import workload "entasis_tools:benchmark/workload"

import "core:strings"

Workload_Kind :: enum u8
{
    Hull_Pairs,
    Box_Hull_Pairs,
}

Arguments :: struct
{
    common: workload.Extension_Arguments,
    workload: Workload_Kind,
    scene: string,
}

convex_shards_arguments :: proc(args: []string) -> (Arguments, workload.Admission)
{
    if len(args) < 3 || len(args) > 4
    {
        return {}, .Invalid;
    }
    result: Arguments = {scene="hull_pairs"};
    common: [3]string;
    common[0] = args[0];
    common_count: int = 1;
    scene_count: int;
    for arg in args[1:]
    {
        if strings.has_prefix(arg, "--scene=")
        {
            scene_count += 1;
            if scene_count != 1
            {
                return {}, .Invalid;
            }
            result.scene = arg[len("--scene="):];
            switch result.scene
            {
            case "hull_pairs":
                result.workload = .Hull_Pairs;
            case "box_hull_pairs", "box_hull_manifold", "box_hull_support":
                result.workload = .Box_Hull_Pairs;
            case:
                return {}, .Invalid;
            }
        }
        else
        {
            if common_count >= len(common)
            {
                return {}, .Invalid;
            }
            common[common_count] = arg;
            common_count += 1;
        }
    }
    if common_count != len(common)
    {
        return {}, .Invalid;
    }
    status: workload.Admission;
    result.common, status = workload.extension_arguments(common[:]);
    if status != .Ok
    {
        return {}, status;
    }
    return result, .Ok;
}
