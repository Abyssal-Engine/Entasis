#+test
package scene_stability

import workload "entasis_tools:benchmark/workload"

import "core:os"
import "core:strings"
import "core:testing"

@(test)
observation_rejects_failed_output :: proc(t: ^testing.T)
{
	file: ^os.File;
	error: os.Error;
	file, error = os.create_temp_file("build/tests", "observation-output-");
	testing.expect_value(t, error, os.Error(nil));
	if error != nil
	{
		return;
	}
	path: string = strings.clone(os.name(file));
	defer delete(path);
	defer os.remove(path);
	testing.expect_value(t, os.close(file), os.Error(nil));
	file, error = os.open(path, {.Read});
	testing.expect_value(t, error, os.Error(nil));
	if error != nil
	{
		return;
	}
	defer os.close(file);
	observation: Observation = {count=1, sum_y=0.5, initial_sum_y=0.5};
	testing.expect_value(t, write_header(file), workload.Case_Status.Output_Failed);
	testing.expect_value(t, write_observation(file, observation, 0, 60, 0, 1, 1), workload.Case_Status.Output_Failed);
	testing.expect_value(t, write_snapshot(file, nil, nil), workload.Case_Status.Output_Failed);
}
