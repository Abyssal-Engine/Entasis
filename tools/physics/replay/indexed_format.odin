package replay

import scene "entasis_tools:physics/scene"

Index_Entry :: struct
{
	definitions_offset, definitions_length, frame_offset, frame_length: u64,
	geometries, entities: u32,
	tick: u64,
	phase: scene.Phase,
	cycle: u32,
	decoded_length: u64,
}
INDEX_BYTES :: 56;
V2_HEADER_BYTES :: 32;
V3_INDEX_BYTES :: 64;
V3_HEADER_BYTES :: 40;
COMPLETE :: u64(0x32454e4f444c5052);
DEFAULT_BUDGET :: scene.DEFAULT_BUDGET;
encode_index :: proc(c: ^Codec, e: Index_Entry)
{
	encode_u64(c, e.definitions_offset);
	encode_u64(c, e.definitions_length);
	encode_u64(c, e.frame_offset);
	encode_u64(c, e.frame_length);
	encode_u32(c, e.geometries);
	encode_u32(c, e.entities);
	encode_u64(c, e.tick);
	encode_u32(c, u32(e.phase));
	encode_u32(c, e.cycle);
	encode_u64(c, e.decoded_length);
}

decode_index :: proc(c: ^Codec, version: u32) -> Index_Entry
{
	e: Index_Entry;
	e.definitions_offset=decode_u64(c);
	e.definitions_length=decode_u64(c);
	e.frame_offset=decode_u64(c);
	e.frame_length=decode_u64(c);
	e.geometries=decode_u32(c);
	e.entities=decode_u32(c);
	e.tick=decode_u64(c);
	e.phase=scene.Phase(decode_u32(c));
	e.cycle=decode_u32(c);
	e.decoded_length = decode_u64(c) if version == 3 else e.frame_length;
	return e;
}
