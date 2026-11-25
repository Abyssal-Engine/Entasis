# Cooking

Use `entasis:cooking` to prepare convex hulls, meshes, and compounds without mutating a live world

```odin
import entasis "entasis:physics"
import cooking "entasis:cooking"
```

Cooking has no scheduler or global state. Run it synchronously, on an application worker, or in offline tooling

## Context lifecycle

The fragments below belong inside an application procedure, with the imports above. Initialize the context before creating assets and schedule its cleanup before asset cleanup, so Odin's reverse-order `defer` releases assets first

```odin
ctx: cooking.Cooking_Context;
status := cooking.cooking_context_init(&ctx);
if status != .Ok
{
	return;
}
defer cooking.cooking_context_destroy(&ctx);
```

A context owns one `Buffer_Pool`. Use `cooking_context_init_with_allocator` for [full allocator ownership](reference/WORLD.md#explicit-allocation-scope)

`cooking_context_clear` and `cooking_context_destroy` return `Shape_In_Use` while any cooked asset owned by the context remains live

## Supported outputs

| Output       | Cooking work                                                      | Import work                                                           |
| ------------ | ----------------------------------------------------------------- | --------------------------------------------------------------------- |
| Convex hull  | Builds hull topology from a point cloud                           | Copies prepared hull data into the world and registers a shape        |
| Mesh         | Builds triangle bounds and the acceleration tree                  | Copies triangles, bounds, and the tree into world storage             |
| Compound     | Copies portable children that refer to caller-defined shape slots | Resolves slots through world shape handles and registers the compound |
| Big compound | Builds a tree over child bounds                                   | Resolves slots and imports the prepared tree                          |
| Convex cut | Emits both closed convex halves, local mass properties and cap provenance | Imports either prepared half through the ordinary hull API |
| Fracture recipe | Applies explicit planes and retains an owned hierarchy with face lineage | Imports selected leaf hulls without rebuilding them |

## Convex hull flow

This fragment requires an initialized `ctx`, an idle destination `world` and a `points` slice of `entasis.Vector3`. It returns on failure to the containing procedure, whose deferred cleanup must release any resources already initialized

```odin
cooked, status := cooking.cook_hull(&ctx, points);
if status != .Ok
{
	return;
}
defer cooking.cooked_hull_destroy(&cooked);

shape, import_status := cooking.cooked_hull_import(&world, &cooked);
if import_status != .Ok
{
	return;
}
```

Import uses the prepared hull without rebuilding it

## Mesh flow

Use the hull sequence above with `cook_mesh`, `cooked_mesh_import` and `cooked_mesh_destroy`. Input is a triangle slice. The cooked mesh mass-property procedures provide closed-solid or triangle-soup mass data before import

## Compound slots

Cooked compounds are portable across worlds because children store shape-table slots instead of live `Shape_Handle` values

This fragment requires an initialized `ctx`, an idle `world` and live `box_shape` and `sphere_shape` handles registered in that world. Use a separate scope from the hull fragment because both declare `cooked` and `status`

```odin
children := []cooking.Cooked_Compound_Child{
	{local_pose=entasis.pose({0, 0, 0}), shape_slot=0},
	{local_pose=entasis.pose({1, 0, 0}), shape_slot=1},
};

cooked, status := cooking.cook_compound(&ctx, children);
if status != .Ok
{
	return;
}
defer cooking.cooked_compound_destroy(&cooked);

shape_slots := []entasis.Shape_Handle{box_shape, sphere_shape};
compound, import_status := cooking.cooked_compound_import(&world, &cooked, shape_slots);
if import_status != .Ok
{
	return;
}
```

Every referenced slot must exist in the import table and contain a live shape from the destination world

## Ownership and concurrency

- Input slices remain caller owned and are copied during cooking
- Cooked assets belong to exactly one cooking context, kept at a stable address
- Context mutation and allocating operations require one exclusive execution owner
- Immutable readers may share stable cooked assets with disjoint outputs and scratch. Join those readers before mutating or destroying the assets or their context
- Destroy every cooked asset before clearing or destroying its context
- Import runs while the destination world is idle on its owner thread
- Import copies data and does not transfer or consume the cooked asset
- Imported shapes belong to the world and use normal shared-shape lifetime rules
- Cooking may overlap a world step only when the context, assets, and inputs are independent of that world

## Background cooking

[`background_cooking`](../../examples/api/background_cooking/main.odin) shows cooking on an application thread and importing after the worker completes

The example stores the context, asset and status in one shared `Cook_Job`. The worker finishes before the simulation thread reads the result. Keep that job at a stable address through import and cleanup. Destroy the cooked asset before its context. Odin runs `defer` statements in reverse order, so declare context cleanup before asset cleanup

## Saving prepared convex hulls

`prepared_hull_encoded_size` and `prepared_hull_encode` write one immutable, producer-validated `Cooked_Hull` into caller-owned bytes. `prepared_hull_decode` reconstructs one independently owned hull from untrusted bytes without point-cloud cooking or recentering. Application code owns file I/O

The encoder requires disjoint source and destination storage, including native padded tails and the source context. It validates the complete output capacity and overlap before writing. Success returns the exact written prefix and preserves the destination suffix. Every returned failure reports zero bytes and leaves the destination unchanged. The encoder does not allocate or mutate a context

### Prepared hull record v1

All scalars are little-endian. Stored f32 values retain their IEEE bit patterns. The record contains no pointers, pool IDs, World handles, SIMD padding, mass or inertia

| Byte offset | Type | Meaning |
| --- | --- | --- |
| 0 | 8 bytes | ASCII `ENTHULL` followed by zero |
| 8 | u32 | Version, exactly 1 |
| 12 | u64 | Complete record byte count |
| 20, 24, 28 | u32 | Vertex count V, face count F and directed incidence count I |
| 32, 36, 40 | f32 | Source-to-local center offset |
| 44 | 3 runs of V f32 | COM-local X, Y and Z |
| 44 + 12V | 4 runs of F f32 | Outward plane Nx, Ny, Nz and offset |
| 44 + 12V + 16F | F u32 | Face-start indices |
| 44 + 12V + 20F | I u32 | Ordered face-vertex indices |

The total is `44 + 12V + 20F + 4I` bytes without alignment gaps or a trailing sentinel. Each polygon ends at the next face start, or at I for the last face. Counts remain within signed 32-bit native indexing after admission. Stored support-only points, face order, winding and plane words remain unchanged

### Owning decode

The destination context must be Ready and use `All_Owned` allocation, initialized with `cooking_context_init_with_allocator`. A Legacy destination returns `Invalid_Context`, an empty hull and zero consumed bytes before allocation. Existing `cooking_context_init`, ordinary `cook_hull`, mesh/compound cooking and source-only Legacy contexts retain their existing behavior

The fragment below expects an immutable `bytes` slice and runs inside an application procedure. It creates a separate owning destination context and uses application-selected limits, subject to the decoder's other numerical checks

```odin
destination_context: cooking.Cooking_Context;
context_status: entasis.Status = cooking.cooking_context_init_with_allocator(&destination_context, context.allocator);
if context_status != .Ok
{
    return;
}
defer cooking.cooking_context_destroy(&destination_context);

limits: cooking.Prepared_Hull_Decode_Limits = {
    points=4096,
    faces=4096,
    indices=32768,
    record_bytes=2 * 1024 * 1024,
    live_span_bytes=8 * 1024 * 1024,
    work=100000000,
};
loaded: cooking.Cooked_Hull;
consumed: int;
decode_status: cooking.Prepared_Hull_Decode_Status;
loaded, consumed, decode_status = cooking.prepared_hull_decode(&destination_context, bytes, limits);
if decode_status != .Ok
{
    return;
}
defer cooking.cooked_hull_destroy(&loaded);
```

The decoder consumes one complete record prefix. Require `consumed == len(bytes)` when expecting exactly one record, or advance by consumed bytes for concatenated records. After success, release or overwrite the input bytes. Keep the destination context stable until `cooked_hull_destroy` completes

Unknown versions, truncated records, invalid counts, exceeded budgets and invalid geometry reject explicitly. Every failure publishes an empty owner, reports consumed zero and preserves earlier assets. Acquired spans are returned, while retained pool capacity may have grown. Native points repeat point zero in unused lanes and unused planes have zero normals with a negative maximum finite offset

`record_bytes` bounds one record. `live_span_bytes` bounds five rounded pool requests: points, planes, face starts, face indices and validation scratch. It excludes allocator metadata, minimum backing blocks, earlier retained capacity and process resident memory. Work credits bound the declared validation operations rather than elapsed time

The decoder validates directed-edge pairing, vertex links, Euler closure, a connected shell, convex outward rings, finite unit planes, point enclosure, positive volume, COM locality and native mass/bounds representability. Source-relative f64 moments must agree with the actual f32 native inertia. It preserves admitted geometry rather than rebuilding planes or moving vertices

The retained hull producer groups nearly coplanar points using `1e-4 * input-centroid radius`. Decoder geometric-distance admission uses `max(32*f32_epsilon*scale, 1e-4*AABB_diagonal)` because that original centroid is not retained. Normal length, orientation, anchor offset, COM and inertia keep their separate checks. There is no caller-selected epsilon or recooking fallback

This record covers convex collision geometry. Mesh/compound persistence and mutable runtime state are outside it. Immutable destruction metadata uses the separate [asset bundle](DESTRUCTION.md) format

## Bounded convex-plane preparation

The clipping APIs operate on an already validated convex hull in its local frame. They borrow source geometry and caller storage, allocate nothing and do not mutate a World

1. Use `convex_clip_topology_layout` and `convex_clip_topology_prepare` to bind the source hull's directed incidences into immutable edge topology
2. Use `convex_clip_storage_layout` and `convex_clip_workspace_bind` for the actual vertex, undirected-edge and crossing capacities
3. Call `convex_clip_prepare` with the stable topology, one `Convex_Clip_Plane` and the disjoint workspace

The plane equation is `dot(normal, point) = offset`. The finite nonzero normal need not be unit length and the offset is f64. Preparation normalizes in f64, recenters around the local bounds midpoint and applies its fixed scale-aware tolerance. It preserves original on-plane coordinates and generates one shared f32 crossing point per source edge

Front, Back and Coplanar are successful non-cuts. Split classification may follow original edges and have no new crossing vertices. Results retain all stored point classifications, including support-only points, while face-referenced endpoints determine the cut kind. Classification alone does not establish a closed representable cap

Both incident faces resolve an edge through `topology.face_edges` and use the same `result.edge_intersections` entry. An entry of -1 means no strict crossing. Original source vertex, edge and face IDs retain their full native ranges

Keep the source, hull header, topology value and backing at stable addresses through consumption. Every prepare attempt invalidates prior views into its workspace, including a failed attempt. Failure publishes no partial result and may overwrite scratch. Read-only workers may share topology with separate workspaces. Join all readers before mutation, destruction or backing reuse

## Closed convex halves

After a successful, still-live classification, reserve separate storage with `convex_clip_halves_layout` and bind it through `convex_clip_halves_bind`. Vertex capacity covers stored source vertices plus crossings. Source face count plus one and `2*source_incidence_count + vertex_capacity` are conservative face/index capacities for each half

`convex_clip_halves_prepare` clips the ordered faces into both half-spaces and closes each with one cap, reusing shared crossing positions. A successful Split publishes both halves together after topology, winding, enclosure, positive-volume and volume-conservation admission. Failure publishes neither half

Each half stores dense vertices, faces and local 32-bit indices in the original source frame. Original faces retain their source face ID. The final cap uses `source_face=-1` and the caller's u64 plane ID. Front and back caps have identical f32 point bits with reversed loops. Collinear boundary points and required support-only points remain present

A full on-plane source face during a Split is ambiguous and rejects. Zero-area edges, uncertain cap loops and unrepresentable geometry also reject. No visual triangle-mesh cutting, point snapping, automatic decomposition or silent one-half publication is provided

Each half's f64 volume describes its closed face topology. It is not material mass. A successful non-Split has empty polytopes and retains its classification. Preserve the original body for non-cuts or failures

All source and workspace lifetimes remain borrowed. An attempted halves preparation invalidates its previous output views. Keep both classification and halves backing alive until cooking or another consumer finishes

## Owning cooked cut halves

`cook_convex_cut(context, halves, source_mass)` consumes a successful, still-live halves product. The destination must be Ready and use `All_Owned`, including when the input is a non-cut. Initialize it with `cooking_context_init_with_allocator`. Invalid destination admission returns `Invalid_Argument` and an empty result before allocation

| Outcome | Ownership |
| --- | --- |
| `Not_Cut`, `Ok` | No assets are created and the original classification remains available |
| `Rejected`, non-Ok status | Neither half is published and the source remains unchanged |
| `Complete`, `Ok` | Two ordinary cooked hulls and one copied provenance block are owned by the destination context |

Uniform density distributes positive finite source mass between the halves in proportion to their volumes. The result exposes each half's mass, volume and native inertia. Cold normalized f64 moment preparation checks the actual emitted f32 COM-local geometry and native inverse tensor. A valid geometric cut can still reject for native mass, scale, thinness or center representability

`half.cooked.center` is an offset in the immediate source hull frame. Place its body at `source_position + rotation * center` once. On a recut, compose that offset with the prior frame once. Cooking does not activate bodies, copy velocities or apply an impact impulse

A complete cut contributes three live assets to its context. Its copied provenance contains vertex IDs, face origins and the front-ordered cap in the original source frame. Release source/classification/halves scratch after success, while keeping the output context stable. Separately centered collision points need not reconstruct bit-identical World-space caps

Import either half through `cooked_hull_import` to make an independent World-owned shape. `cooked_cut_destroy` releases remaining halves and provenance. To transfer a half, move the complete `Cooked_Hull` value and clear the original field so only one disposal owner remains. Do not shallow-copy live owners or clear a context with live assets

Cold growth can allocate. Reused capacity and the cut's bounded workspace do not guarantee allocation-free World stepping or all future geometry

## Offline explicit-plane recipes

`cook_fracture_recipe` applies explicit planes synchronously, using the existing clipping and cooked-cut owners. It produces an owned binary forest with root snapshots, internal pieces, leaf pieces and transitive face lineage. It owns no scheduler or World

Each `Fracture_Recipe_Root` supplies a live validated hull, positive finite mass and a unit-quaternion pose in the common asset frame. The pose places the already centered hull, so do not add its original `Cooked_Hull.center` again. `fracture_recipe_compound_roots` resolves a flat convex compound through caller slot/mass tables

Roots must describe nonoverlapping authored material. The cooker validates individual sources and cuts and does not prove inter-root non-overlap. It does not flatten nested compounds or accept triangle meshes as recipe roots

A `Fracture_Recipe_Step` targets an existing uncut leaf and defines a local plane plus an application plane ID. With R roots, step i creates front node `R + 2*i` and back node `R + 2*i + 1`. Planes use the target's current centered local frame. IDs may repeat, with the retained cut index distinguishing ancestry

Pass `Native_Clip_V1` explicitly and provide point, face, incidence, leaf, depth, output-byte and working-byte limits. Counts determine actual storage, rather than eagerly allocating the configured maxima. Byte budgets describe rounded live pool spans and exclude allocator metadata, prior free capacity and resident memory

The destination context must be Ready and `All_Owned`, including recipes with no steps. Legacy admission returns an `Invalid_Argument` report and an empty result before scratch allocation. Input sources may use a separate source-only Legacy context

Success publishes a Ready recipe whose inputs can be released. Only nodes with `first_child == -1` form the active material cover. Do not sum retained internal pieces again. Node hulls are borrowed recipe views and must not be independently disposed or moved. Destroy the recipe through `cooked_fracture_recipe_destroy`, then destroy its context

Invalid input, schedules, non-cut steps, budgets or geometry return an Empty result with the responsible root/step and native status where available. Earlier assets remain intact. Allocator capacity may remain retained. Unexpected cleanup failure retains Faulted ownership and `Cleanup_Failed` for diagnosis and teardown. Do not consume that result

[`destruction_cook`](../../examples/api/destruction_cook/main.odin) is the complete offline caller. [`destruction_prefractured`](../../examples/api/destruction_prefractured/loaded.odin) loads the resulting immutable bundle. Their [example guide](EXAMPLES.md) documents execution through the shipped command owners

## Shared-cut bond generation

`fracture_bonds_layout` sizes caller storage and `fracture_bonds_bind` binds it. `fracture_bonds_prepare` intersects surviving opposite-side regions from the same recipe cut. It returns a borrowed, unique, sorted bond prefix with full recipe node IDs, area, centroid, direction and `strength = area * strength_per_area`

Touching independent roots do not receive inferred bonds. Reused application plane IDs do not merge distinct cut ancestry. Zero-area edge/point contact produces no bond. Positive overlap within the fixed uncertainty band rejects the entire output as `Ambiguous_Geometry`, preserving the distinction between a real thin bridge and a gap

`Fracture_Bond_Work.pairs` bounds overlapping sweep-interval visits and `clip_tests` bounds edge classifications. These counters omit layout, recipe traversal, projection and sorting, and do not impose a wall-clock deadline. Capacity, work or numerical failure publishes no usable prefix and may overwrite scratch. Reserve more capacity or budget before an explicit restart

`destruction.asset_recipe_description` adapts the result into caller-backed hull wrappers, slots, chunk descriptors and bond descriptors. Wrappers and node hulls remain nonowning views. Keep the recipe, context, wrapper backing and slot pointers stable until all borrowing assets and readers finish. Asset creation copies chunk/bond metadata, while World import creates its usual independent geometry
