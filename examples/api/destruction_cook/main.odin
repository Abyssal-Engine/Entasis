package destruction_cook

import "core:fmt"
import "core:os"
import physics "entasis:physics"

main :: proc ()
{
	path: string;
	if len(os.args) == 3 && os.args[1] == "--output" && len(os.args[2]) != 0
	{
		path = os.args[2];
	}
	else if len(os.args) != 1
	{
		fmt.eprintln("usage: destruction_cook [--output path.entd]");
		os.exit(2);
	}
	example: Recipe_Example;
	status: physics.Status = recipe_example_build(&example);
	encoded: []byte;
	if status == .Ok
	{
		encoded, status = recipe_example_encode(&example.recipe);
	}
	// bytes are now independent of every asset, hull wrapper and context
	cleanup: physics.Status = recipe_example_destroy(&example);
	if status != .Ok || cleanup != .Ok
	{
		delete(encoded);
		fmt.eprintf("DESTRUCTION_COOK_FAILED status=%v cleanup=%v\n", status, cleanup);
		os.exit(1);
	}
	if len(path) != 0
	{
		error: os.Error = os.write_entire_file(path, encoded);
		if error != nil
		{
			delete(encoded);
			fmt.eprintf("asset write failed: %v\n", error);
			os.exit(1);
		}
		fmt.printf("saved_asset=%s\n", path);
	}
	delete(encoded);
	fmt.println("DESTRUCTION_COOK_OK");
}
