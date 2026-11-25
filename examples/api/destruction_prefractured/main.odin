package destruction_prefractured

import "core:fmt"
import "core:os"
import "core:mem"
import physics "entasis:physics"

main :: proc ()
{
	if len(os.args) == 3 && os.args[1] == "--input"
	{
		loaded_file_main(os.args[2]);
		return;
	}
	if len(os.args) != 1
	{
		fmt.eprintln("usage: destruction_prefractured [--input path.entd]");
		os.exit(2);
	}
	for scene in Scene
	{
		c: Case;
		status: physics.Status = case_create(&c, scene);
		if status == .Ok
		{
			status = case_damage(&c);
		}
		for status == .Ok && c.tick < STEPS
		{
			status = case_step(&c);
		}
		operation: string = c.error_operation;
		code: int = c.error_code;
		if status == .Ok && (c.replacements != 2 || c.published_fragments != 4 ||
			c.instances[0].component_count != 3 || c.contact_commands_enqueued < 1)
		{
			status = .Invalid_Argument;
			operation = "final destruction counts";
		}
		fmt.printf("scene=%v steps=%d replacements=%d fragments=%d contact_commands=%d\n",
			scene, c.tick, c.replacements, c.published_fragments, c.contact_commands_enqueued);
		cleanup: physics.Status = case_destroy(&c);
		for phase in Phase
		{
			m: Phase_Metrics = c.metrics[phase];
			fmt.printf("phase=%v calls=%d nanoseconds=%d requests=%d requested_bytes=%d\n",
				phase, m.calls, m.nanoseconds, m.requests, m.requested_bytes);
		}
		if status != .Ok || cleanup != .Ok
		{
			fmt.eprintf("DESTRUCTION_PREFRACTURED_FAILED status=%v operation=%s code=%d cleanup=%v cleanup_operation=%s cleanup_code=%d\n",
				status, operation, code, cleanup, c.error_operation, c.error_code);
			os.exit(1);
		}
	}
	fmt.println("DESTRUCTION_PREFRACTURED_OK");
}

// bound the file allocation before reading. the library accepts bytes and never
// owns paths. a changed/truncated file still goes through full record validation
loaded_file_read :: proc (path: string) -> ([]byte, physics.Status)
{
	file: ^os.File;
	err: os.Error;
	file, err = os.open(path);
	if err != nil
	{
		return nil, .Invalid_Argument;
	}
	defer os.close(file);
	size: i64;
	size, err = os.file_size(file);
	if err != nil || size < 0 || u64(size) > loaded_decode_limits().record_bytes
	{
		return nil, .Capacity_Missing;
	}
	data: []byte;
	allocation: mem.Allocator_Error;
	data, allocation = make([]byte, int(size));
	if allocation != nil
	{
		return nil, .Capacity_Missing;
	}
	read: int;
	read, err = os.read_at_least(file, data, len(data));
	if err != nil || read != len(data)
	{
		delete(data);
		return nil, .Invalid_Description;
	}
	return data, .Ok;
}

loaded_file_main :: proc (path: string)
{
	data: []byte;
	status: physics.Status;
	data, status = loaded_file_read(path);
	if status != .Ok
	{
		fmt.eprintf("DESTRUCTION_LOAD_READ_FAILED status=%v\n", status);
		os.exit(1);
	}
	c: Loaded_Case;
	status = loaded_case_create(&c, data);
	// the complete input can be freed before damage, separation and simulation
	delete(data);
	if status == .Ok
	{
		status = loaded_case_break(&c);
	}
	for status == .Ok && c.tick < STEPS
	{
		status = loaded_case_step(&c);
	}
	if status == .Ok && c.instances[0].component_count != c.bundle.asset.support_chunk_count
	{
		status = .Invalid_Description;
	}
	fmt.printf("loaded_nodes=%d initial_bodies=%d final_bodies=%d replacements=%d steps=%d\n",
		len(c.bundle.asset.chunks), c.initial_components, c.instances[0].component_count, c.replacements, c.tick);
	operation: string = c.operation;
	cleanup: physics.Status = loaded_case_destroy(&c);
	if status != .Ok || cleanup != .Ok
	{
		fmt.eprintf("DESTRUCTION_LOAD_FAILED status=%v operation=%s cleanup=%v\n", status, operation, cleanup);
		os.exit(1);
	}
	fmt.println("DESTRUCTION_LOADED_OK");
}
