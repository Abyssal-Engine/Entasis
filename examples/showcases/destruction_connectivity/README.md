# Watchtower Bridge

Click to launch a ball from the camera along your aim, including into open air. Click again to fire while earlier balls are still in flight. Aim at the lower stones of either inner pier and orbit to reach its far side. Strong impacts remove small convex pieces from the struck surface while the rest of the stone can remain supported. Once the pier loses bearing, the center span separates and falls in sections. The approaches and watchtowers have independent supports. Falling masonry can fracture again on contact with the bed or other stone. Orbit close to inspect the fresh faces and surviving dressed detail

Use Space to pause or resume, R to reset, F to fit the view and Alt+left drag to orbit. Press Play to move balls launched while paused. **Clear Settled Rubble** removes eligible sleeping pieces and reports their count and mass. There is no lifetime fracture quota. Each impact still depends on the remaining material, numerical resolution and available memory

Open Watchtower Bridge from the repository root with Windows PowerShell 7

```powershell
& .\tools\physics\scripts\windows\run_physics_viewer.ps1 -Configuration release -Scenario example/destruction_connectivity -Input live
```

Use `-Input scripted` for the finite demonstration. Watchtower Bridge uses project-authored masonry and scenery

See the [physics viewer manual](../../../tools/physics/viewer/README.md#destruction-showcases) for shared controls
