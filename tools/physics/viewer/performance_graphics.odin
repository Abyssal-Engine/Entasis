package physics_viewer

import "core:fmt"
import "core:time"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"

PERFORMANCE_QUERY_COUNT :: 16;
GL_TIME_ELAPSED :: u32(0x88BF);
GL_QUERY_RESULT :: u32(0x8866);
GL_QUERY_RESULT_AVAILABLE :: u32(0x8867);
GL_QUERY_COUNTER_BITS :: u32(0x8864);

Performance_GPU_Status :: enum
{
	Unavailable, Pending, Ready, Dropped,
}

Performance_GL_Gen_Queries :: #type proc "c" (count: i32, ids: [^]u32);
Performance_GL_Delete_Queries :: #type proc "c" (count: i32, ids: [^]u32);
Performance_GL_Begin_Query :: #type proc "c" (target, id: u32);
Performance_GL_End_Query :: #type proc "c" (target: u32);
Performance_GL_Get_Query :: #type proc "c" (target, name: u32, value: ^i32);
Performance_GL_Result_Available :: #type proc "c" (id, name: u32, value: ^u32);
Performance_GL_Result :: #type proc "c" (id, name: u32, value: ^u64);
Performance_GL_Get_String :: #type proc "c" (name: u32) -> cstring;

// one context owns the query objects. pending results refer directly to their
// preallocated diagnostic rows, never to a recycled display-frame scratch row
Performance_Graphics :: struct
{
	availability: scene.Availability,
	ids: [PERFORMANCE_QUERY_COUNT]u32,
	rows: [PERFORMANCE_QUERY_COUNT]int,
	pending: bit_set[0..<PERFORMANCE_QUERY_COUNT],
	active, next: int,
	bits: i32,
	submitted, ready, dropped: u64,
	gen_queries: Performance_GL_Gen_Queries,
	delete_queries: Performance_GL_Delete_Queries,
	begin_query: Performance_GL_Begin_Query,
	end_query: Performance_GL_End_Query,
	get_query: Performance_GL_Get_Query,
	get_result_available: Performance_GL_Result_Available,
	get_result: Performance_GL_Result,
	get_string: Performance_GL_Get_String,
}

performance_graphics_start :: proc(g: ^Performance_Graphics)
{
	g.active = -1;
	g.gen_queries = cast(Performance_GL_Gen_Queries)gl.GetProcAddress("glGenQueries");
	g.delete_queries = cast(Performance_GL_Delete_Queries)gl.GetProcAddress("glDeleteQueries");
	g.begin_query = cast(Performance_GL_Begin_Query)gl.GetProcAddress("glBeginQuery");
	g.end_query = cast(Performance_GL_End_Query)gl.GetProcAddress("glEndQuery");
	g.get_query = cast(Performance_GL_Get_Query)gl.GetProcAddress("glGetQueryiv");
	g.get_result_available = cast(Performance_GL_Result_Available)gl.GetProcAddress("glGetQueryObjectuiv");
	g.get_result = cast(Performance_GL_Result)gl.GetProcAddress("glGetQueryObjectui64v");
	g.get_string = cast(Performance_GL_Get_String)gl.GetProcAddress("glGetString");
	if g.gen_queries == nil || g.delete_queries == nil || g.begin_query == nil || g.end_query == nil ||
		g.get_query == nil || g.get_result_available == nil || g.get_result == nil || g.get_string == nil
	{
		fmt.println("VIEWER_GRAPHICS availability=Unavailable reason=timer_query_entry_points");
		return;
	}
	g.get_query(GL_TIME_ELAPSED, GL_QUERY_COUNTER_BITS, &g.bits);
	if g.bits <= 0
	{
		fmt.println("VIEWER_GRAPHICS availability=Unavailable reason=timer_query_counter_bits");
		return;
	}
	g.gen_queries(PERFORMANCE_QUERY_COUNT, raw_data(g.ids[:]));
	for id in g.ids
	{
		if id == 0
		{
			g.delete_queries(PERFORMANCE_QUERY_COUNT, raw_data(g.ids[:]));
			g.ids = {};
			fmt.println("VIEWER_GRAPHICS availability=Unavailable reason=timer_query_creation");
			return;
		}
	}
	g.availability = .Available;
	fmt.printf("VIEWER_GRAPHICS availability=Available vendor=%s renderer=%s version=%s timer_counter_bits=%d query_slots=%d\n",
		string(g.get_string(0x1F00)), string(g.get_string(0x1F01)), string(g.get_string(0x1F02)), g.bits, PERFORMANCE_QUERY_COUNT);
}

performance_graphics_collect :: proc(p: ^Performance)
{
	g: ^Performance_Graphics = &p.diagnostic.graphics;
	if g.availability != .Available
	{
		return;
	}
	for slot in g.pending
	{
		available: u32;
		g.get_result_available(g.ids[slot], GL_QUERY_RESULT_AVAILABLE, &available);
		if available == 0
		{
			continue;
		}
		row: ^Performance_Diagnostic_Frame = &p.diagnostic.rows[g.rows[slot]];
		g.get_result(g.ids[slot], GL_QUERY_RESULT, &row.gpu_ns);
		row.gpu = .Ready;
		g.pending -= {slot};
		g.ready += 1;
	}
}

performance_graphics_begin :: proc(p: ^Performance)
{
	d: ^Performance_Diagnostic = &p.diagnostic;
	if d.state != .Collecting || d.graphics.availability != .Available
	{
		return;
	}
	performance_graphics_collect(p);
	g: ^Performance_Graphics = &d.graphics;
	for offset: int = 0; offset < PERFORMANCE_QUERY_COUNT; offset += 1
	{
		slot: int = (g.next+offset)%PERFORMANCE_QUERY_COUNT;
		if slot in g.pending
		{
			continue;
		}
		g.active, g.next = slot, (slot+1)%PERFORMANCE_QUERY_COUNT;
		g.rows[slot] = d.completed;
		d.rows[d.completed].gpu = .Pending;
		g.begin_query(GL_TIME_ELAPSED, g.ids[slot]);
		g.submitted += 1;
		return;
	}
	d.rows[d.completed].gpu = .Dropped;
	g.dropped += 1;
}

// the final CPU batch includes the viewport composite and UI. flush it at the
// existing EndDrawing boundary, then close the query before swap and pacing
performance_graphics_end :: proc(p: ^Performance)
{
	d: ^Performance_Diagnostic = &p.diagnostic;
	if d.state != .Collecting
	{
		return;
	}
	g: ^Performance_Graphics = &d.graphics;
	started: time.Tick = performance_tick(p);
	gl.DrawRenderBatchActive();
	performance_end_stage(p, &p.draw_submit, started);
	if g.availability == .Available && g.active >= 0
	{
		g.end_query(GL_TIME_ELAPSED);
		g.pending += {g.active};
		g.active = -1;
	}
}

performance_graphics_destroy :: proc(g: ^Performance_Graphics)
{
	if g.availability == .Available
	{
		if g.active >= 0
		{
			g.end_query(GL_TIME_ELAPSED);
		}
		g.delete_queries(PERFORMANCE_QUERY_COUNT, raw_data(g.ids[:]));
	}
	g^ = {};
}
