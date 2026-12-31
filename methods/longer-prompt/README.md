# Longer prompt

The model receives detailed requirements for video analysis, geometry and materials, articulation, modular USD assembly and validation. It uses the same desk video and inventory scope. [Generation brief](prompt.txt) · [Protocol](../../design/protocol.md)

## Fresh build

A GPT-6.2 Sol worker reconstructed the confirmed 21 desk objects from the supplied clip. It decoded all 1,064 frames and used annotated keyframes to estimate shape, placement and appearance. It authored new Blender geometry, procedural textures and OpenUSD assets without reusing prior scene assets. The baseline contains 25 rigid links, seven revolute joints and one flexible surface. Eight ambiguous standalone objects are outside the agreed scope.

The baseline passed static checks for relative USD references, SI units, mesh indices, positive rigid-link inertia, coincident joint anchors, finite joint limits and deformable rest geometry. Its stage and dependency hashes were frozen before the agent saw Newton results.

## Revision timing

| Candidate | Authoring and repair time | What changed |
| --- | ---: | --- |
| Frozen baseline | 6 min 29 s | Decoded the clip, reconstructed the desk and ran the static audit. |
| Static-only revision | 34 s | Adjusted four starting poses after a collision-bound review. Revised the wood, desktop and glossy materials using the video. |
| Newton feedback revision | 2 min 18 s | Traced tabletop tunneling and revised collision and contact settings. Corrected the wrap's schema, fitted the glasses colliders, adjusted small-hinge damping and updated starting poses. |

Both revisions started from the same frozen baseline. The static-only revision froze before the Newton diagnostics were disclosed. The Newton timing includes diagnosis and focused simulations. Its USD adds a separate Newton contact layer, while the evaluation controller and scoring thresholds stay the same. The baseline comparison render took 125.3 s separately. The [timing log](generation-log.csv) records the clock boundaries. The [change log](changes.csv) identifies the touched assets. Time was measured for whole rounds, so per-object labor, token totals and cost are unavailable.

## Package checklist

- **Scene and assets.** Each candidate has `scene.usd`, 21 referenced USD modules, textures and an editable `Workshop.blend`.
- **Traceability.** `mapping.csv` links evaluation IDs to USD prims. `properties.json` records dimensions, positions, estimated mass properties, collision and motion settings, and reference frames.
- **Baseline visual evidence.** The local baseline package contains an overview, detail views and a 35.47 s comparison MP4 with 1,064 decoded source frames and 133 generated camera views. The right panel follows its own 3D route.
- **Static checks and reproduction.** The local packages contain the generation scripts, check reports and a dependency checksum list. They were reopened after extraction to a separate directory.
- **Newton evidence.** Use the shared evaluation results to compare grasping, articulation, gravity and deformation for the same 21-object scope.

## Limits

Scale, mass, hidden mechanisms and deformable parameters are estimates from one fisheye clip. The scene reproduces the desk arrangement and geometry without reproducing the human interaction sequence. Case insertion, closure of the leather wrap and behavior in Isaac Sim or PhysX remain unverified. The Newton contact layer affects the composed revision scene. Reusing a module on its own requires reviewing contact settings in the destination scene.
