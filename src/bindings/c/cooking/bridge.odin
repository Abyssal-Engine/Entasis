package entasis_cooking_c

import physics "entasis:physics"

abi_cooking_version :: #force_inline proc "contextless" () -> u32
{
	return physics.ABI_VERSION;
}
