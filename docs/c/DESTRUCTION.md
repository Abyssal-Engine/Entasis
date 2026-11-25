# Prepared destruction assets from C and C++

Include `entasis/destruction.h` or the runtime umbrella and link the runtime library. The [generated reference](reference/DESTRUCTION.md) owns exact declarations, layouts, constants and per-call contracts. Destruction does not require a third library or a cooking-library dependency at the consumer boundary

The C surface covers loaded immutable assets, instances, bounded damage/connectivity, prefractured physical replacement, caller-scheduled convex jobs, standalone activation and mapped convex recuts. Native contact capture, offline recipe authoring and compound revision authoring remain [native-only](https://github.com/Abyssal-Engine/Entasis/blob/main/docs/odin/DESTRUCTION.md)

World-integrated destruction requires Float32. In a Mixed64 library, `entasis_destruction_physical_create`, `entasis_fracture_job_import_source` and `entasis_fracture_activation_create` return `ENTASIS_STATUS_INVALID_ARGUMENT` with `ENTASIS_OPERATION_ASSET_IMPORT` before World access, allocation or borrower changes. Existing output-sentinel rules still apply. Local asset, damage/connectivity and World-independent job operations remain available, and ordinary Mixed64 Worlds still step and query normally

The installed Float32 SDK includes `examples/destruction.c` and its `destruction_sample.entd` input. The application loads prepared geometry, submits and advances a runtime cut, activates two fragments, steps physics and releases its owners. Build and run it with the installed SDK example commands in the SDK README. It uses the runtime library only

## Context, assets and instances

1. Zero an `entasis_destruction_context_t`, initialize its description, select nonzero asset/instance slot capacities and create it. Defaults provide one slot of each kind rather than an unbounded registry
2. Fill every `entasis_destruction_decode_limits_t` field with application-approved bounds, then call `entasis_destruction_asset_load` into a vacant asset slot. The output ID must be zero and is assigned only on success
3. Check `out_consumed` against input length when loading a standalone file. Successful loading owns its geometry/metadata independently of input bytes. The application owns file access
4. Read counts and copy complete records into caller arrays, then reserve each instance into a vacant slot. Health and components are separate from the asset and other instances

The context owns stable slots and an `All_Owned` cooking pool. Its allocator/user data must outlive all context owners. Borrowed hull pointers and mutable native slices are not returned. Physical materials and optional opaque render IDs are copied metadata and do not load rendering resources

Asset/instance IDs carry a generation, signed 32-bit slot and reserved zero word. Slot reuse increments generations and refuses overflow. IDs belong to one live context and do not authenticate a different context or a freed context pointer. Keep live owners at stable addresses and do not forge or copy them into additional disposal owners

Join readers, execution workers and cancellation writers before cleanup. Discard pending staging, finish or release committed events, and explicitly remove mapped bodies through their physical or activation owner. Release borrowed jobs before destroying fracture workers. Destroy physical and activation owners before acknowledging logical events and destroying workspaces, instances, assets and context. Cancel unapplied commands before destroying their workspace. Borrowing assets/nonempty contexts reject destruction instead of cascading frees. A failed cleanup retains the exact owner for retry after the blocker ends

## Capacity, outputs and diagnostics

Decode budgets separately bound record bytes, counts, rounded simultaneous live spans and validation work, including per-hull bounds. They exclude retained free backing, minimum block granularity, allocator bookkeeping and RSS. No missing budget is silently defaulted

Valid copy queries report the complete required count. `(NULL, 0)` obtains that count, and short buffers return `ENTASIS_STATUS_CAPACITY_MISSING` without partial element writes. Empty arrays succeed at zero capacity. Invalid/stale identities preserve count outputs as well as data

Inputs, live handles, diagnostics and outputs must have valid aligned storage and be disjoint where written. The boundary cannot validate arbitrary pointer provenance. Creation outputs must be zero where specified. Failed admission preserves other outputs except an explicitly documented required-count result. Unknown reserved bits reject

Functions use the existing `entasis_status_t` and optional diagnostic. Destruction diagnostics use `ENTASIS_OPERATION_ASSET_IMPORT`, clear on success and preserve named native reason ranges. Read status, diagnostic and progress together, since a failed admission does not replace an old progress result

A zero allocator selects the normal default. Custom callbacks receive the established requested size/alignment and cover owned metadata, backing and validation scratch. Allocation refusal does not switch to another heap. Context creation, load and reserve are cold operations and can grow retained pool capacity. Metadata queries allocate nothing, and admitted warm update paths use reserved storage

## Bounded updates

Initialize `entasis_destruction_workspace_description_t` and select command/event capacities and a storage-byte limit from actual asset/support counts. Defaults of one command/event and a 1-MiB ceiling do not guarantee enough capacity for an application's first fracture

A workspace exclusively leases one instance. Another workspace or instance destruction is rejected while that lease exists. Independent reserved workspaces/instances may update concurrently using shared immutable assets, with one writer per workspace. Readers use disjoint outputs and finish before mutation. Cold context mutation and allocator callbacks are caller-serialized

1. `entasis_destruction_damage_enqueue` admits a complete command batch atomically. Sequences are copied without sorting or deduplication. Enqueueing again applies new damage
2. `entasis_destruction_damage_apply` consumes a bounded FIFO prefix. A native work-remaining result can return valid processed/broken/remaining progress with outer capacity status. Resume the retained suffix rather than enqueueing the consumed prefix again
3. With an empty command queue, `entasis_destruction_connectivity_update` publishes complete dirty-source partitions. Consume its published prefix and batch serial even if later work exhausts. A graph budget counts operations rather than elapsed time
4. Copy the whole held batch through component-event/member queries. Adjacent records with the same source form one complete partition. Repeated reads do not consume it
5. Release that exact batch serial through `entasis_destruction_component_events_release`. Damage application and graph mutation stay fenced while membership is borrowed. Stale or repeated acknowledgements do not drop current events

A logical event certifies membership, not physical activation. A no-split dirty component can still publish one logical record. Workspace destruction rejects queued commands or held events. Recreating larger empty scratch can resume already damaged state without healing or replay

## Prefractured physical replacement

Create `entasis_destruction_physical_t` from a live workspace and an idle Float32 `All_Owned` World. Initialize its description and explicitly reserve detached-constraint capacity. Its storage-byte limit bounds its header and backing, excluding World imports and retained pool capacity

The physical owner borrows its workspace and retains a World lifetime count until successful destruction. World clear/destroy and destruction of borrowed instance/asset/context owners reject while those borrowers exist. World access is a separate lease acquired per idle-owner call. Empty transactions release Exclusive access, including staged but uncommitted work. Only nonempty `Rolling_Back` or `Faulted` transactions retain it across calls

Attach each authored source body to the correct current component using `entasis_destruction_physical_attach`. The application supplies matching geometry, asset axes, COM, mass and full inertia. Attaching a handle does not prove arbitrary geometry is correct. Original source registrations remain application-owned

After damage and connectivity:

1. Retain the complete logical batch and prepare one whole source group with `entasis_destruction_physical_prepare`. Preparation awakens/captures the source, copies its physical plan and stages geometry. It does not remove the parent
2. Commit with `entasis_destruction_physical_commit`. All fragment additions must succeed before parent retirement and map publication. Default external-joint handling rejects, while `DETACH_AND_REPORT` requires reserved output
3. Read the physical event and copy complete fragment/detached arrays with its exact serial. The physical serial differs from its source logical batch. Body handles do not transfer independent shape-deletion ownership
4. Release the physical event to discharge retired-shape obligations. External references can block that release, retaining the same event and remaining cleanup journal
5. Finish other source groups and release the logical batch. Logical acknowledgement remains fenced while retained physical work depends on it

Stepping after preparation invalidates its target epoch. Discard registered staging before a deferred step and reprepare from current motion. Exclusive access release does not authorize concurrent mutation during a call or make a stale stage valid

`REJECT_ANCHORED` admits freely rotating dynamic sources. `FIXED` means stationary kinematic body support, and `KINEMATIC` inherits instantaneous rigid motion while the application owns later trajectory. Children retain material inertia and the current rigid velocity field. No second impact impulse is applied

`replacement_result.added` records the attempted added prefix and may describe already compensated additions. A physical batch exists only after complete publication. `Rolling_Back` holds the exact remaining journal and Exclusive access until cleanup finishes. `Faulted` retirement is not intact-parent rollback. Stop stepping/mutation and diagnose it

## Caller-scheduled fracture jobs

A fracture worker reserves explicit job/storage credits and has one execution owner. `entasis_fracture_job_submit` copies a prepared hull from a loaded asset slot into a retained job snapshot. `entasis_fracture_job_import_source` imports that snapshot into an idle World and returns its shape and inertia, which the application uses to create the source body. `entasis_fracture_job_submit_half` copies a completed half into a descendant job. Scheduling and joining remain application responsibilities

Advance jobs through bounded complete topology/classification/clipping/cooking operations. Cancellation writers and execution workers must finish before collection/release/destruction. Tokens contain application object, generation and revision, and stale current-token checks reject activation

Ordered completions and encoded half records use caller buffers and exact required-count contracts. Both halves are complete or no pair is published. Per-hull v1 data retains exact f32 bits and uses the [native cooking format](https://github.com/Abyssal-Engine/Entasis/blob/main/docs/odin/COOKING.md#saving-prepared-convex-hulls), without a second C codec

Call `entasis_fracture_job_get_outcome` after successful collection and before job release. An outer `ENTASIS_STATUS_OK` means the query wrote both outputs. The outcome reports complete, no cut, numerical refusal, or failed. A numerical refusal includes the cooking reason and requires a different representable input for another cut. Pending collection returns `ENTASIS_STATUS_CAPACITY_MISSING`. Query errors leave both outputs unchanged

The outcome records the collected completion. Cancellation after collection leaves it intact, and activation still checks the current token and cancellation state

## Runtime activation and recuts

Create `entasis_fracture_activation_t` on an idle Float32 `All_Owned` World. It owns metadata/staging and retains World lifetime while acquiring access per idle call. Sources are freely rotating dynamic convex bodies, without implicit static/kinematic/compound/mesh conversion

Prepare against a current Ready job and application token, then commit through the existing native replacement owner. The activation borrows the job until event/owner release permits disposal. Consume the complete event and release retired source geometry before stepping

For recuts, `entasis_fracture_job_submit_half` copies one exact centered half snapshot into a descendant job with explicit current token, increasing sequence, cut depth, local plane and remaining mass. The source job/worker can be released after that copy succeeds

Create a successor activation on the same World and prepare against the predecessor's exact component index. Its map lease protects the selected source while untouched siblings remain unchanged. Consume/release the predecessor completion first. Success transfers the retired hull obligation to the new event and leaves the new map independent of job lifetime

`entasis_fracture_activation_discard` cancels pending staging/rollback rather than committed pieces or applied damage. It preserves blocked cleanup and access fences. Once events and job borrows end, explicitly remove fragments with `entasis_fracture_activation_remove_body`. Shape-only retries do not remove a body that reused an old native handle or emit duplicate completion

Destroy rejects live bodies, retained shapes, events, source-map leases and job borrowers. Successful destruction releases private metadata and World lifetime. The application still removes its original source registration before disposing the World/pool

## Persistence and limits

The immutable asset bundle and embedded prepared hulls use their existing little-endian v1 formats. Unsupported versions reject. No format migration, additional library or ABI-version change is required

Bundles save immutable geometry/hierarchy/bonds/materials and optional render IDs. They do not save health, damage, jobs, World state, pointers or pool identities. There is no checksum/authentication guarantee or portable runtime snapshot

Arbitrary triangle-mesh cutting, automatic Voronoi/voxel/concave decomposition, deformables and rendering are outside this surface. There is no automatic World hook, hidden retry, second impulse or cross-worker bitwise World determinism guarantee
