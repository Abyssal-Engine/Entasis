package convex_shards

import workload "entasis_tools:benchmark/workload"

import "core:testing"

@(test)
convex_shards_arguments_admit_only_finite_workloads :: proc(t: ^testing.T)
{
    names: [4]string = {"hull_pairs", "box_hull_pairs", "box_hull_manifold", "box_hull_support"};
    for name in names
    {
        input: [4]string = {"convex_shards", "--output=sample.csv", "--worker-count=8", ""};
        storage: [64]u8;
        prefix: string = "--scene=";
        for c, index in prefix
        {
            storage[index] = u8(c);
        }
        for c, index in name
        {
            storage[len(prefix)+index] = u8(c);
        }
        input[3] = string(storage[:len(prefix)+len(name)]);
        parsed: Arguments;
        status: workload.Admission;
        parsed, status = convex_shards_arguments(input[:]);
        testing.expect(t, status == .Ok && parsed.common.workers == 8 && parsed.common.output == "sample.csv" && parsed.scene == name);
        expected: Workload_Kind = .Hull_Pairs if name == "hull_pairs" else .Box_Hull_Pairs;
        testing.expect_value(t, parsed.workload, expected);
    }
    defaults: [3]string = {"convex_shards", "--worker-count=1", "--output=sample.csv"};
    parsed: Arguments;
    status: workload.Admission;
    parsed, status = convex_shards_arguments(defaults[:]);
    testing.expect(t, status == .Ok && parsed.workload == .Hull_Pairs && parsed.scene == "hull_pairs");
    invalid: [9][4]string = {
        {"convex_shards", "--worker-count=0", "--output=sample.csv", "--scene=box_hull_pairs"},
        {"convex_shards", "--worker-count=65", "--output=sample.csv", "--scene=box_hull_pairs"},
        {"convex_shards", "--worker-count=8", "--output=", "--scene=box_hull_pairs"},
        {"convex_shards", "--worker-count=8", "--output=sample.csv", "--scene="},
        {"convex_shards", "--worker-count=8", "--output=sample.csv", "--scene=all"},
        {"convex_shards", "--worker-count=8", "--output=sample.csv", "--scene=cylinder_hull_pairs"},
        {"convex_shards", "--worker-count=8", "--output=sample.csv", "--unknown=box_hull_pairs"},
        {"convex_shards", "--worker-count=8", "--worker-count=1", "--scene=box_hull_pairs"},
        {"convex_shards", "--scene=box_hull_pairs", "--output=sample.csv", "--scene=box_hull_support"},
    };
    for &input in invalid
    {
        rejected: workload.Admission;
        _, rejected = convex_shards_arguments(input[:]);
        testing.expect_value(t, rejected, workload.Admission.Invalid);
    }
    missing: workload.Admission;
    _, missing = convex_shards_arguments(defaults[:2]);
    testing.expect_value(t, missing, workload.Admission.Invalid);
}
