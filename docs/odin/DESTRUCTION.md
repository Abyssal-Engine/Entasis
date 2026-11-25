# Destruction

Import the optional `entasis:destruction` package for immutable chunk/bond assets, damage and connectivity, physical replacement, runtime cuts and authored hierarchy expansion. The native `Session` owns repeated job, replacement and fragment lifetimes, while the lower-level operations remain available for applications that need explicit control. [Cooking](COOKING.md) owns local clipping and offline recipes. Core World stepping does not depend on destruction and importing the package adds no step hook, worker pool or automatic damage policy

World-integrated destruction requires Float32. Mixed64 World bindings return the existing `Invalid_Argument` before allocation, output publication or World mutation. Local cooking, immutable assets, damage/connectivity and World-independent jobs remain available in both precisions. Ordinary Mixed64 World stepping and queries retain their existing contracts

## Choose a workflow

| Need | Existing path |
| --- | --- |
| Manage repeated destruction in a live World | Use a [Session](#session-workflow) to register sources, submit cuts or damage, execute, commit and acknowledge changes |
| Prepare fragments before gameplay | [Cook, save and load](#cook-save-and-load), then register the asset with a Session or use the explicit damage/replacement owners |
| Cut a convex body or flat convex compound | `session_submit_cut` generates geometry from the current source. Create cuttable compounds with `session_create_compound` and supply bond interfaces there or through `session_set_bond_interfaces` |
| Chip one member of a flat compound | `session_submit_member_fracture` partitions one selected free member and can keep the surrounding material attached to its World anchors |
| Activate a finer authored destruction level | `session_expand_hierarchy` replaces one selected body with an explicitly supplied child asset and remaining bond health |
| Control every job and physical owner directly | Use [convex jobs](#application-scheduled-convex-jobs), [runtime activation](#runtime-activation-and-recuts) or [compound revisions](#immutable-compound-revisions) |

The [Citadel example](EXAMPLES.md) cooks its original solid hulls at startup and generates every later fracture surface during live playback. It loads no offline prefractured asset. The separate cook/load examples below exercise offline preparation. The C guide covers loaded assets and runtime activation, while compound revision authoring remains native-only

## Session workflow

Use a Float32 World with an `All_Owned` pool for physical replacement. Initialize at a stable address with `session_init`, passing the World, allocator, `worker_count` in 1..32 and per-worker job and byte budgets. The single-worker showcases omit the external dispatcher. At two or more workers they pass the same native `Thread_Dispatcher` to the World and Session. Keep the World and any supplied dispatcher at stable addresses. The World, dispatcher, allocator and all borrowed asset and cooking owners outlive the Session. `session_reserve` grows object storage, request and change capacity, and body routing while idle. The Session reuses private records after their final references end and issues a new public identity for each new object

| Source | Registration and ownership |
| --- | --- |
| Existing dynamic convex body | `session_register` with `geometry`, `body` and `.Borrowed` or `.Transferred`. Geometry and native shape must match |
| Existing flat convex compound for damage or hierarchy | `session_register` with `asset` and `body`, leaving `geometry` nil. The source must match the supported asset, mass, inertia and anchor policy. This path does not populate the cache required for an initial runtime compound cut |
| New compound from an authored asset | `session_create_compound` takes `Session_Compound_Description`, including pose, velocity, activity, material and optional bond interfaces. The Session creates and owns the native body and imported shapes |

The compound constructor places the body at the supplied center-of-mass pose by default. Use `pose_frame=.Asset_Origin` to place the asset's authored origin. The Session transforms the computed local center through that pose to place the body. The supplied velocity remains the velocity at the center of mass

For a borrowed convex root, the caller retains the cooked geometry and original shape registration. Unregistering a still-live borrowed root returns its body to the caller, but an admitted replacement may retire that body. A transferred convex registration moves the `Cooked_Hull` wrapper into Session storage and clears the supplied wrapper after success. The Session then owns its body, shape and cooked-geometry disposal. End borrowers of that original wrapper before transferring it

Whole-plane compound cuts through `session_submit_cut` require a dynamic parent. Member fracture also accepts a stationary World-anchored compound with a free selected member

Use `session_create_compound` for a compound that will receive runtime cuts. Its imported shape cache matches the native source. An externally created compound registered with `session_register(asset=...)` has an initially empty Session cache, so the exact source/cache matcher rejects its first runtime cut even if mass admission passed

Compound assets and their cooked hull wrappers remain borrowed even when native body/shape ownership is transferred. Keep the borrowed asset and hull owners alive until Session teardown completes. `session_create_compound` also borrows the authored asset, while copying supplied interface polygons. Failed construction can retain a native cleanup prefix in the Session, so call `session_destroy` even when no token was returned

The returned `Fracture_Token` is the stable application identity. Use `session_body` to resolve its current native body. At event ingestion, use `session_body_identity` to retain an intent or `session_component_from_body` to read the identity and live compound geometry together. A queued compound or convex-only source can return its token with an empty view. Consume the view only on `.Ok`. Native handles alone do not protect against reuse

1. Submit an operation while the World and Session are idle. `session_submit_cut` copies the source snapshot and accepts a plane in the body's current local center-of-mass frame, an application plane ID and `Fracture_Limits`. `session_submit_member_fracture` copies a bounded member-fracture request. `session_submit_damage` copies a batch of `Session_Damage{bond, amount}` values for the token's current component. Successful admission returns an ordered sequence
2. Call `session_execute` with `.Caller` or `.Mailbox`. Both execute the admitted production jobs and join before returning. Neither mode steps or mutates the World
3. Call `session_commit(session, maximum_requests, policy)` on the exclusive World owner. It collects in sequence order, prepares physical replacements and commits a bounded request prefix. The default external-constraint policy is `.Reject_Connected`, with `.Detach_And_Report` available explicitly
4. Read `session_changes`. Inspect each change's operation, sequence, publication and cut status before processing its children or output. A successful convex cut has two children, while compound, member-fracture, damage and hierarchy changes use a variable-length `children` slice. A damage update without separation or a no-cut result can have no replacement children. Use `session_change_asset_plane(session, change_index)` to read the asset-space plane of a published whole-plane compound revision before acknowledging the prefix. For member fracture, consume `fracture_chips` and copy any released-body tokens you need before acknowledgement. The compatibility field `fracture_chip` is populated only when the fracture releases exactly one chip
5. Copy token values and application data needed after consumption, then call `session_acknowledge_changes`. Do not call the lower-level output-release or job-release procedures on Session-owned changes. Acknowledgement releases completed output obligations and expired geometry/workspace borrows through their native owners
6. Reacquire current geometry for rendering or further operations. Use `session_unregister` to retire a selected identity and `session_destroy` for terminal teardown before destroying the World or dispatcher

Use `session_has_outstanding_requests` to check for admitted requests before or after commit. It remains true through partial acknowledgement and returns false after the complete batch is acknowledged, or for a nil session

This abbreviated example places a compound at its authored origin. Before any revisions, use the World ray hit's body and child index to identify the initial root's authored member. After executing and committing a request, read the published child bodies alongside their tokens

```odin
root, create_status := destruction.session_create_compound(&session, description, pose_frame=.Asset_Origin);
if create_status != .Ok
{
    return create_status;
}

// hit_body comes from physics.collidable_body_handle after a successful World ray
identity, view, pick_status := destruction.session_component_from_body(&session, hit_body);
if pick_status == .Ok && identity == root &&
    hit.child_index >= 0 && int(hit.child_index) < len(view.geometry.members)
{
    picked_member := view.geometry.members[hit.child_index];
    select_member(identity, picked_member);
}

// after submit, execute and commit, consume the published prefix
for change in destruction.session_changes(&session)
{
    if change.publication.state == .Ready && change.cut_status == .Ok && change.output != nil
    {
        for child, index in change.children
        {
            remember_child(child, change.output.fragments[index].body);
        }
    }
}
return destruction.session_acknowledge_changes(&session);
```

`select_member` and `remember_child` represent application code. The component view pairs the current compound body and native child order with current revision chunk IDs in `geometry.members`. Both storage modes use current chunk IDs for membership and current `Bond_ID` values for health and interfaces. With `.Current_Material`, read `geometry.authored_chunk_ids[current_chunk]` for a member's authored origin and use `geometry.slot_identities` for stable shape bindings. These two spans are empty in `.Inherited_Prefix`. Damage that keeps the component connected preserves its native child order. Read only entries for the selected component while a sibling has queued work. Use the view synchronously on the owner thread and reacquire it after Session mutations, including execute, commit, acknowledgement, interface replacement and unregister. A queued target returns `.Busy`. A successfully published child can be read before acknowledgement

`session_geometry` exposes a convex hull with face ancestry, or an asset with the current component's `members` and `local_center`. `session_chunk_faces` supplies compound face ancestry. Use these borrowed views synchronously and reacquire them after mutations. End change, child-slice, publication, revision and output borrows before acknowledgement. The default `.Inherited_Prefix` storage keeps cut jobs while descendants borrow their results and releases them in reverse dependency order. With `.Current_Material`, acknowledgement releases completed jobs after the live geometry takes ownership. Retained hull storage stays charged until its live owners release it

Retired convex face copies return to the Session pool at acknowledgement or unregister. Live descendants retain their face ancestry. A retired public token remains stale while the Session can reuse its released private record

### Execution and retry boundaries

The destruction showcases omit the external dispatcher at one worker and share a native dispatcher between the World and Session at two or more workers. The phases join before the next phase enters the dispatcher. At multiple workers, `.Caller` dispatches the four job stages through the ordinary dispatcher and `.Mailbox` enters its resident mailbox session for those stages. Source admission assigns immutable convex jobs and compound-member jobs to worker-local storage. Dependent member-fracture jobs stay on one lane and finish in a single call to `session_execute`. Independent compound instances can run damage/connectivity work in parallel, while live components sharing one mutable instance admit only one operation at a time. That reservation lasts through cancellation and publication until acknowledgement. A contact handler must complete and acknowledge the earlier batch before admitting another sibling from that same instance

Collection, successor construction, World preparation, native replacement, output consumption and acknowledgement stay on the caller. Do not overlap World stepping or another dispatch on that shared pool with Session execution. This division does not establish that every part of a destruction frame is parallel or allocation-free

The latest successful `session_execute` records `owner_join_wait_ns` as the sum of each phase's lane 0 finish-to-dispatch-return interval. It includes callback epilogue and dispatcher return work, so it is not a pure OS wait measurement. `tail_worker_imbalance_ns` sums each phase's maximum lane duration minus the mean duration of lanes that performed a job or damage/connectivity operation in that phase. It never subtracts totals belonging to different barriers. Both are zero for W1, and each worker's `elapsed_ns` still sums its own phase durations. Timestamp stores, operation counting and the joined reductions remain inside execution timing

Read the commit count, status and retained changes together. `.Pending` or a later failure does not undo an earlier committed prefix. Consume each change once, acknowledge consumed views, then continue the retained queue. Do not resubmit already admitted damage or replay a committed source. Failed capacity growth can leave useful reserved storage in place

Use `session_change_outcome(change)` before interpreting `cut_status`. A failed, cancelled or stale convex-cut publication can carry `.No_Cut` in `cut_status`. The derived outcome is `.Complete`, `.No_Cut`, `.Numerical_Refusal` or `.Failed`. Inspect `clip_status`, `cook_status`, `cook_rejection`, `bond_status` and `asset_update_status` for the producing stage. Acknowledge the change after consuming its borrowed views. A numerical refusal leaves the source available for a different representable request

For direct `cook_convex_cut` calls, the optional `clip_status` reports `.Numerical_Failure` when an emitted cap or a recentered hull face exceeds the supported precision. The separate `Cooked_Cut_Rejection_Reason` reports center, volume and inertia rejections. Use `cooked_cut_outcome(cut.kind, status, reason)` with that reason when the clip status is `.Ok`

`.Cleanup_Blocked` retains the exact owner and remaining deletion obligations. End the blocking external references, then retry the affected commit, acknowledgement, unregister or destroy operation. Do not clear the Session to bypass cleanup. A failed native insertion can leave a stale prepared epoch after rollback, and the Session restages from current motion while retaining the joined result. A lower-level `Faulted` retirement still requires diagnosis before further World mutation

`session_cancel` is an idle intent for queued work. Convex and compound jobs use the existing cancellation primitive. Cancelling a member request also prevents its later dependent jobs from starting. Damage can be cancelled before application, and hierarchy expansion before staging. Cancellation returns through the ordered change/acknowledgement lifecycle rather than silently removing published work

### Compound cuts and authored hierarchy

A compound cut operates on a flat asset of convex Support chunks. Supply one planar `Bond_Interface` polygon per bond, in the asset frame, through `Session_Compound_Description.interfaces` or `session_set_bond_interfaces`. The Session copies those polygons. Bond centroids, normals and areas alone cannot reconstruct the geometry required to split an interface

`session_submit_cut` selects affected members, runs their immutable clipping/cooking jobs, builds an immutable successor and derives bond edits from the actual interfaces. `Conserve_By_Area` preserves remaining health through the revision. Unchanged members retain their geometry and surface ancestry, while newly generated caps are marked `.Fracture`. Successor bodies can be cut again. Nested, concave and arbitrary visual triangle-mesh sources are not automatically converted into this representation

The optional `allocation` output on `session_submit_cut` and `session_submit_damage` reports allocator exhaustion during admission. Pass `Backing_Budget` to `session_commit` to observe allocator exhaustion from joined cooking jobs or successor preparation. With no diagnostic output, a capacity status can cover either actual allocator exhaustion or configured capacity. `asset_revision_create` also accepts an optional trailing allocation output

### Bounded member fracture

Call `session_submit_member_fracture` with a current `Chunk_ID` in `Session_Member_Fracture.chunk`. Supply at least four oriented `cooking.Convex_Clip_Plane` values in the body's current local center-of-mass frame, an application `plane_id`, and a finite positive `cohesion_strength_per_area`. The envelope consists of the planes' Back half-spaces, where `dot(normal, point) <= offset` within the clipper's tolerance. Optional `interior_sites` are in the same body-local frame. Admission copies both spans. Supply distinct finite sites. Sites outside the envelope or selected material are omitted from partitioning

The optional `minimum_fragment_diameter` sets the diameter in meters of a sphere that must fit around the cooked center of mass of every new final hull. The check covers retained outside leaves, released chips and whole-member extractions. Zero disables the check. Admission rejects negative or nonfinite values

```odin
sequence, status := destruction.session_submit_member_fracture(
    session, token, request, limits, minimum_fragment_diameter=0.080,
);
```

Each splitting envelope plane contributes one outside leaf and passes its inside hull to the next plane. With multiple usable sites, the remaining interior splits at the bisector of the farthest site pair and recurses on both populated subsets. Adjacent outside leaves get cohesive bonds from their shared surfaces. Released interior leaves remain unbonded. Inherited interfaces retain area-scaled health and broken state. Other members keep their original hulls. A successful request publishes one immutable revision and one native replacement. `Session_Change.children` includes all replacement bodies. `fracture_chips` lists released tokens in partition-leaf order and is borrowed until acknowledgement. `fracture_chip` holds the released token when there is exactly one. Copy the tokens or consume the borrowed partition lineage before acknowledging the change

An empty intersection returns `.No_Cut`. With zero or one usable site, full containment extracts a connected free member without increasing fracture depth and yields `.No_Cut` for an isolated member. Full containment with multiple usable sites partitions the selected material. Actual splitting increases the member depth once per request. The whole-plane entry point keeps its existing depth and admission rules

If any new hull fails the diameter check, the complete request returns `.No_Cut` and keeps the parent geometry, bonds and physical state. Inspect `Session_Change.material_limited == .Present` before acknowledging the change to distinguish this result from an empty intersection or an isolated extraction. A different cut of the same member can still succeed

`Fracture_Limits.fragments` bounds the member's final convex pieces. `output_bytes` includes all retained generated hull owners, and `working_bytes` bounds aggregate temporary partition and revision storage. The worker still applies its own job and byte limits. Dependent stages can report capacity failure after admission because their actual input hulls are known only as the chain runs. Before physical commit a refusal leaves the source body and interfaces intact. After physical commit, `.Cleanup_Blocked` retains the successor and pending publication obligations for retry

This operation is available in the native Odin Session API

### Authored hierarchy

`session_expand_hierarchy(session, token, asset, health)` activates an authored flat child frontier in the selected body's local frame. Its support center of mass must be zero and its material mass/inertia must match the source. Supply one remaining-health value per child bond, between zero and its authored strength. The child asset and its independent cooked hull owners outlive the Session. Expansion preserves remaining health and does not reconnect broken predecessor interfaces

Hierarchy expansion selects geometry authored earlier. Runtime cutting creates new geometry from a plane during execution. A scene may use both, but releasing an authored assembly is not evidence of runtime slicing

## Cook, save and load

Run from the source package or checkout root:

```sh
./tools/examples/scripts/linux/run_examples.sh --package destruction_cook --configuration release --output build/examples/prepared.entd
./tools/examples/scripts/linux/run_examples.sh --package destruction_prefractured --configuration release --input build/examples/prepared.entd
```

```powershell
& .\tools\examples\scripts\windows\run_examples.ps1 -Package destruction_cook -Configuration Release -OutputPath build/examples/prepared.entd
& .\tools\examples\scripts\windows\run_examples.ps1 -Package destruction_prefractured -Configuration Release -InputPath build/examples/prepared.entd
```

The cooker prepares explicit plane recipes, encodes one immutable asset and destroys its source owners before writing. The loader checks the file bound and exact consumed length, releases input bytes before damage, activates pieces and executes 240 physics steps. Success prints `DESTRUCTION_COOK_OK`, `DESTRUCTION_LOADED_OK` and `RUN_EXAMPLES_OK`. Without file options, the examples retain their in-memory behavior. File I/O belongs to the application

## Assets and storage ownership

`asset_create` copies chunk, bond, hierarchy and material metadata while borrowing immutable `Cooked_Hull` wrappers. Use a Ready `All_Owned` cooking context for metadata. Contexts, hulls, assets and caller backing must stay at stable addresses while borrowed. Dispose instances, readers, caches and stages before their assets, then hulls and contexts. An owning value must not be shallow-copied into a second disposal owner

Each `Chunk.local_pose` transforms an already-centered cooked hull into the common asset frame. The cooking input center is not added again. Parent IDs describe hierarchy rather than additional transform composition. The active support cover represents material exactly once, including when ancestor nodes are retained. Original source bodies must use the asset's axes, center, material mass and full inertia tensor

An offline recipe requires every scheduled split. If cooking declines a step, `Fracture_Recipe_Report.cooking_rejection` identifies the cause when available. The report retains the step index and recipe failure status. A failed recipe publishes no asset. Change the offending split to a representable input before rebuilding the recipe

Use `asset_recipe_description` with the existing recipe workspace and measured shared-cut bonds, then pass the description to `asset_create`. The asset copies the chunk and bond records and slot pointer values. Those pointers refer to the caller's hull wrappers, which borrow the recipe's hull backing. Keep the wrapper and slot storage and the recipe backing alive until the borrowing asset is destroyed. Recipe roots must already be nonoverlapping. Opaque render mesh/material IDs are copied application metadata. [Recipe example](../../examples/api/destruction_cook/recipe.odin)

Instances have separate health, broken bonds and component membership. `instance_reserve` uses an explicit slot and generation. Reuse increments the generation and refuses overflow. A raw native body or shape handle does not acquire generation safety by being copied into an application record

## Apply damage and publish complete partitions

Reserve the command ring, connectivity workspace, member/event output and physical planning storage before bounded work. Capacity describes these actual owners, not global RSS or a universal allocation-free simulation guarantee

1. `damage_enqueue` admits a complete batch atomically. Invalid or full input changes neither health nor the queue. Sequence values are not deduplicated, so submitting the same commands again applies new damage
2. `damage_apply` consumes a bounded FIFO prefix. Consume its progress even when work remains and never enqueue an already applied prefix again
3. `connectivity_update` works on dirty components and publishes complete source partitions. The first component ID and untouched ranges remain stable. A one-part publication keeps the original range and member order in the instance. Its traversal scratch can visit those members in a different order. A partial result can already contain complete groups, and each published prefix must be consumed once
4. Retain every group and its member backing through physical planning/commit. An insufficient atomic-source budget restarts unfinished graph work, rather than replaying damage or completing an arbitrary partial partition

A logical partition establishes membership. It does not itself remove a body, transfer a shape or establish physical activation

## Physical replacement

All World work requires an idle exclusive application owner with readers/workers joined. `shape_cache_bind` additionally requires an `All_Owned` World pool because transactional cleanup depends on preadmitted return bookkeeping. Existing World pool defaults are unchanged. The examples explicitly select the required scope

Prepare invariant child mass data with `split_mass_prepare` outside repeated split planning. The prepared operations in the public `entasis` compound-mass API validate finite supported SPD tensors and inverse residuals without accessing a World

1. Resolve the correct source-component/body association, awaken the source when required, then call `staging_target_capture`. It captures the current World epoch and body state
2. Call `split_plan_prepare` with the complete source group and prepared mass columns. Keep its backing unchanged. Fragments preserve represented mass, COM, full inertia and the current rigid velocity field `v_parent + omega cross rotated_offset`
3. `shape_stage_prepare` imports affected geometry and stages body descriptions. It does not remove the parent. Cache-owned imported hulls, map-owned generated compounds and event-owned retired source shapes are separate deletion obligations
4. `replacement_commit` adds all children before retiring the parent and publishing the complete map/event prefix. A failed added prefix is reversed while the parent remains live
5. Consume the published fragments and detached-constraint records, update application routing before handle reuse, then call `replacement_output_release` to finish retired-shape ownership. Resume stepping only after the required owner phase ends

Default policies reject anchored sources and external joints. `Fixed` uses stationary kinematic body support, while `Kinematic` retains instantaneous rigid motion and leaves future trajectory to the application. Released descendants have material inertia. `Detach_And_Report` produces historical joint identities/endpoints rather than silently rebuilding joints. Fracture does not apply an impact impulse a second time

Stale World epochs, instance generations or changed source associations reject retained preparation. Before stepping a deferred parent, discard registered staging, retain the already damaged partition or immutable cut result, then awaken, capture, replan and restage from current motion

## Failure and cleanup

Read status, cause and published/processed counts together. Complete prefixes remain owned even if later work fails. Never reset a live stage, map, event or output prefix to discard its obligations

`Rolling_Back` retains an exact remaining journal. Finish `replacement_cleanup` without duplicate removals or events. External shape references can block cleanup, and retry resumes after those references end

A failure after native parent retirement starts is `Faulted`. Stop World mutation/stepping and diagnose the invariant. `replacement_cleanup` accepts only `Rolling_Back`, so ordinary discard/retry does not recover a Faulted retirement

For lower-level operations and borrowed Session roots, application-owned original source registrations remain application-owned after replacement. A transferred Session registration instead assigns those deletion obligations to the Session. Destroying a cache or map does not erase an unrelated original registration

## Contact-driven damage

Contact damage is opt-in. The application supplies the law and policy. After a successful completed step, `contact_damage_capture` borrows exactly that step's contact snapshot. Finish or cancel the snapshot before another step or mutation. Accepted commands remain retained under backpressure

Solver impulses are not automatically fresh impact energy and do not represent a sum of every substep impulse. The adapter does not invent an impact-energy model. Its workspace replacement explicitly supports overlapping old/new scratch while keeping scratch disjoint from the damage ring

## Application-scheduled convex jobs

The direct lower-level job path starts with `fracture_worker_init`, which creates one explicit execution owner with job and byte credits. Each `fracture_job_prepare` copies an admitted immutable source snapshot and an application `Fracture_Token` containing object, generation and revision. No worker scheduler is installed

`fracture_job_advance(job, maximum_operations)` progresses through topology, classification, clipping and cooking in bounded complete operations. Cancellation has its documented concurrent request race, while all other job access requires one writer and joined workers. Each worker owns disjoint scratch and contexts

After join, `fracture_jobs_collect` publishes ordered results. Consume its exact prefix, including a partial return, and revalidate the current application token before activation. Release or destroy only after cancellation writers, workers and publication borrowers have ended

Clipping publishes a complete pair or nothing. Shared crossings preserve identity and winding. Source-relative f64 preparation and native f32 representability checks reject ambiguous caps, full on-plane faces and uncertain bridges explicitly. There is no silent geometric fallback or tiny-piece deletion

## Runtime activation and recuts

The lower-level `runtime_cut_prepare` admits a freely rotating dynamic convex source and a current Ready publication. The metadata context is `All_Owned` and distinct from the job worker's context. Source geometry and material must match the snapshot. Static, kinematic, compound and mesh sources are not implicitly converted to convex inputs

Preparation uses the ordinary split/staging owners. It borrows the job until successful finish or discard and never commits or steps the World itself. `runtime_cut_commit` revalidates current identity/cancellation state and performs the same physical replacement transaction

After commit, transfer the fragment map with `runtime_cut_take_bodies`, consume/release events and finish the temporary owner before releasing the job. Imported World geometry owns its copy independently of the original cooking context. The application's original registration still has its own lifetime

A mapped recut leases one exact predecessor map entry. Untouched siblings retain state and handles. The predecessor cannot be rebound or destroyed while leased. Successful retirement transfers that private source hull's deletion obligation into the completion event. Application tokens and lineage distinguish descendants from reused native handles

## Immutable compound revisions

`asset_cut` and `asset_revision_create` support selected children of flat ordered convex Support compounds. They require explicit bond and anchor edits. Arbitrary nested, concave or mesh cutting is unsupported

Create a successor asset and migrate instance state through `instance_revision_reserve` before activation. `Revision_Health_Policy.Conserve_By_Area` keeps untouched health bit-identical, bounds total descendant health by the old residual and never heals a broken ancestor

A successor cache can borrow unchanged registrations through one exclusive predecessor lease. The predecessor stays frozen `Lent` until cancellation or adoption transfers the exact deletion obligations. Revisions reuse ordinary staging and commit. Ordinary one-piece fracture does not replace a body, while explicit `Geometry_Revision` can rebuild a connected component

Freeze geometry, partitions and token/revision identities through preparation. Do not mutate the old asset or silently substitute new inputs under a retained token

Public Session object IDs increase in publication order and remain stale after retirement. Private object slots can be reused after queued work, borrowed changes and cleanup finish. Resolve a `Fracture_Token` through the Session. Its object number is independent of private storage position

`Session_Description.revision_storage` defaults to `.Inherited_Prefix`. Both modes expose `chunk_parents` and `bond_parents` while the revision is borrowed. In `.Inherited_Prefix`, slots below `inherited_shape_slots` form the inherited prefix. Call `asset_revision_shape_new` with a current shape-slot index to distinguish new slots. Select `.Current_Material` to retain live material in dense revision tables and release obsolete cooking jobs after acknowledgement. This mode also exposes the borrowed `shape_slot_parents` and `new_leaf_by_slot` remaps for transferring external bindings. Its current geometry exposes immutable slot identities and authored member IDs. Retained generated hulls continue to consume the originating worker's byte budget after their jobs are released

## Admission and debris

`admission_bind` creates a caller-backed FIFO. Limits cover pending cuts, declared staged bytes, created-body attempts, collision units and commit-work credits. They do not promise an RSS, global live-body, contact-pair or millisecond limit. Zero credits allow no work of that kind

`admission_begin_frame` clears attempt credits for an increasing application frame while retaining resident pending count/bytes. Enqueue one whole request and preserve FIFO order. `admission_commit_split` admits the complete cost before invoking physical replacement. Runtime/revision callers use `admission_start`, their existing commit owner and `admission_finish` in that order

Retry/cancellation does not refund already attempted work. A deferred request retains the whole parent. Discard registered staging before stepping and prepare again from the new pose without replaying damage or recooking unchanged geometry

Debris retirement is opt-in and requires explicit material-loss permission. Capture current mapped bodies with `debris_capture`, retain current object/generation/revision tokens and choose caller order and a bounded count. Natural sleeping is observed rather than forced by a timer. Support and external-joint policies remain protected

Consume exactly `result.emitted` events, including on `Cleanup_Pending`. Shape-only retries do not remove a new body that reused an old handle and do not publish a second material-loss event

For a current-material Session, `session_rubble_eligible` identifies sleeping, unanchored, unconstrained dynamic components. Snapshot the eligible tokens while idle. `session_prepare_material_clear` reserves compacted storage before the first `session_unregister`, and `session_finish_material_clear` publishes the current material after removal. A removal can wake other bodies in the selected set. Report each actual body removal once, even if shape cleanup still needs explicit continuation. Clear returns storage for reuse within finite resource limits

## Immutable bundle v1

`asset_bundle_encoded_size` and `asset_bundle_encode` use one little-endian immutable format. Whole-output capacity and overlap admission precede the first store. The record includes metadata and frozen prepared hulls, with exact stored f32 words, without recooking or recentering

| Offset | Type | Header field |
| --- | --- | --- |
| 0 | 8 bytes | `ENTDSTR` followed by zero |
| 8 | u32 | Version 1 |
| 12 | u32 | Render mode, 0 absent or 1 per chunk |
| 16 | u64 | Total bundle byte count |
| 24 | u32 | Chunk count C |
| 28 | u32 | Bond count B |
| 32 | u32 | Prepared-hull slot count S |
| 36 | u32 | Reserved zero |

C and S are positive and B may be zero. Counts fit nonnegative i32. Sections follow without padding: C 64-byte chunks, B 40-byte bonds, zero or C 16-byte render references, S 16-byte slot-directory entries, then consecutive prepared-hull records

Chunks store position xyz, quaternion xyzw, mass, physical material values, shape-slot u32, parent i32 and widened support/anchor u32. Bonds store endpoint u32 values, centroid xyz, normal xyz, area and strength. Render entries contain opaque mesh/material u64 IDs. Slot entries contain a bundle-relative hull offset u64 and exact record length u64. Slot order and bond IDs are preserved

The byte count is `40 + 64*C + 40*B + 16*R + 16*S + sum(hull_record_bytes)`, with R zero or C. Hull records use the separate [prepared-hull v1 codec](COOKING.md#saving-prepared-convex-hulls). Distinct slots remain distinct even when they borrow the same hull pointer

`asset_bundle_decode` requires explicit count, record-byte, simultaneous rounded live-span and work budgets, plus per-hull decode limits. Stored bond normals must be finite with an f64 squared-length residual of at most `32*F32_EPSILON` from one. The decoder preserves their admitted f32 words, while authored `asset_create` still normalizes input bond normals. It rejects unsupported versions, malformed framing, reserved values, unknown modes, graph/geometry errors and exceeded budgets before publishing an owner. A failed decode returns an empty owner, consumed zero and no leaked partial owner, while reusable pool capacity may have grown

`Loaded_Asset_Bundle` owns stable hull wrappers, decoded geometry, metadata and optional render references. Input bytes may be released after success. Keep the bundle stable before sharing `&bundle.asset`, release borrowers first and use `asset_bundle_destroy` exactly once

Neither format saves pointers, pool IDs, World handles, instance health, damage, job state or runtime snapshots. V1 has no checksum, authentication or migration. A structurally valid modified file may remain valid

## Supported scope

The package prepares authored convex pieces and explicit-plane cuts and simulates detached rigid bodies. Arbitrary visual triangle-mesh cutting, automatic Voronoi/voxel/concave decomposition, deformables, rendering and runtime damage snapshots are outside this API

The [C destruction interface](https://github.com/Abyssal-Engine/Entasis/blob/main/docs/c/DESTRUCTION.md) exposes loaded assets, logical updates, physical replacement, retained jobs and standalone/mapped convex activation. The Session API, native contact capture, recipe authoring, compound revision authoring and hierarchy expansion remain native-only. No cross-worker bitwise World determinism is promised
