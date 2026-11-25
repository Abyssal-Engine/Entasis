# Entasis roadmap

Updated: 2026-11-04

The proposed development order starts with collision geometry and queries, then gameplay, reusable assets, simulation snapshots, large-world precision and destruction. There are no scheduled release dates

For features available today, see the [project overview](README.md#features) and [current limitations](docs/LIMITS.md)

## Milestones

| Order | Milestone | Intended outcome |
| --- | --- | --- |
| 1 | Collision geometry and queries | Faster hull and query paths, closed-mesh queries and more predictable memory use |
| 2 | Character controller and gameplay | Capsule character movement, better fast-moving collision and sensor detection, and finer control over bodies and joints |
| 3 | Reusable collision assets | Direct use of application-owned composite geometry and saved prepared shapes |
| 4 | Simulation snapshots | Capture and restore a running simulation within the same process and engine build |
| 5 | Large-world precision | Evaluate accuracy, runtime cost and memory for origin shifting and mixed64 across supported world layouts |
| 6 | Destruction | Offline fracture preparation and runtime fracturing, with detached pieces simulated as rigid bodies |

## 1. Collision geometry and queries

Start with the geometry and query paths that the later features will use

- Speed up convex hull construction and collision detection across shared and distinct hulls, including hulls with larger faces
- Improve bounding volume hierarchies (BVHs), the spatial trees used to find potential collisions and query hits. Reduce build/update costs and speed up rays, sweeps and overlaps, both individually and in batches
- Cover supported workloads with capacity reservations and remove temporary-storage requirements for penetration and separation queries between two spheres or a sphere and a triangle
- Add point containment and convex-shape overlap queries for closed meshes, including cavities and boundary contact
- Limit the work spent separating a shape from compound geometry, and recheck corrections against the compound's other shapes

## 2. Character controller and gameplay

Use the collision and query foundation to support common movement and interaction needs

### Character controller

Add an optional capsule character controller using scene queries, with application-owned movement state. Support wall sliding and corner handling, stair climbing with headroom checks, slope limits, following nearby walkable ground and moving-platform support

### Collision and body controls

[Physical axis locks](docs/odin/reference/BODIES-STATICS.md#physical-axis-locks) already restrict selected translation and rotation axes through compliant solver constraints

- Improve fast-moving collision response by checking collisions more often within a simulation step
- Detect sensor crossings between collision checks, initially for convex shapes moving in straight lines without rotating
- Evaluate reduced-mobility response for restricted axes, including coupled contact and joint behavior
- Let custom velocity callbacks use per-body damping without applying it twice
- Stop joint impulses in later solver substeps once a break threshold has been crossed

## 3. Reusable collision assets

Reduce repeated geometry preparation and the need to copy application geometry into engine-owned compounds

- Support queries and collisions against fixed collections of application-owned shapes
- Save and reload prepared hulls, meshes and compounds

Custom geometry and prepared-asset storage are separate features. Saved assets cover built-in hulls, meshes and compounds, while applications own file access and loading of child shapes. Native custom geometry comes first, followed by its C interface when the native result is useful

## 4. Simulation snapshots

Develop snapshots after the selected motion, collision-sampling and storage changes settle, so capture and restore cover the resulting simulation state

Capture bodies, shapes, constraints and the internal history needed to continue simulation. Restore them within the same process and engine build, including contact history, sleeping state and object identities

Start with identical serial replay after restoring worlds that use built-in geometry, default engine callbacks and engine-owned resources. Parallel replay needs separate verification. Application state and portable save files remain separate from this feature

## 5. Large-world precision

[Origin shifting and the mixed64 profile](docs/odin/reference/WORLD.md#precision-profiles-and-origin-frames) are available. Evaluate physics and query accuracy, simulation time and memory across supported world layouts, including comparisons with separate local worlds

## 6. Destruction

[Destruction](docs/odin/DESTRUCTION.md) is available as an optional package: explicit-plane offline preparation, immutable bundles, authored damage/connectivity, runtime convex jobs and Float32 World replacement. The [C boundary](docs/c/DESTRUCTION.md) exposes loaded assets, updates, physical replacement and convex jobs/activation. Target performance qualification and manual optimization acceptance remain separate

Applications can prepare fractured objects offline, including pieces, collision shapes and breakable connections, then load assets that can break during simulation

Runtime convex fracturing generates fragments and their collision geometry when an object breaks. Release detached pieces as independent rigid bodies, whether they were prepared offline or created at runtime
