# Citadel Fall

Citadel Fall starts with eight solid architectural hulls: tapered octagonal piers, beveled lintels, a gabled roof and a faceted obelisk. The original hulls are cooked and the stack settles for 120 physics steps during scene startup, outside the displayed step timings. No offline prefractured asset is loaded. A solved projectile contact fractures the struck pier through runtime convex clipping. Further cuts operate on the moving pieces, while debris contacts and physical support loss can fracture other elements. Unaffected elements retain their original geometry

The scene opens in a full-window showcase with obsidian and brass materials, lighting, fog and a directed camera. The scene texture matches the window resolution, with VSync and a 60 FPS cap requested. Warm exposed surfaces follow the cutter's actual face ancestry. Impact dust and sparks are cosmetic. The visible stone fragments use the generated native collision hulls. The scene admits at most 64 cuts and 72 architectural leaves, with the actual result determined by its physical damage and collapse

Open **Examples > Citadel Fall**, then press Space to start the strike. R or Home rebuilds the intact architecture. Use the speed control to inspect the cut sequence. Orbiting selects Free camera. The camera button restores Cinematic mode. Examples or Escape returns to the ordinary viewer. In a replay comparison with linked cameras, the active pane drives cinematic framing for both panes

```powershell
./tools/physics/scripts/windows/build_physics_viewer.ps1 -Configuration release
./tools/physics/scripts/windows/run_physics_viewer.ps1 -Configuration release -Scenario example/destruction_citadel
```

The same scene works through the existing headless capture route with `--scenario example/destruction_citadel`. Its recording includes each retired source, new hull geometry, exterior/fracture surface partitions and the actual impact tick, point, normal and impulse. Replay uses those observations for seek-correct camera and impact effects without rerunning physics. See the [physics viewer manual](../../../tools/physics/viewer/README.md#replay) for shared replay controls
