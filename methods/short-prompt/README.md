# Short prompt

One OpenAI `gpt-6.2-sol` worker reconstructed the desk from a single head-camera clip using the short generation brief. It sampled frames across the clip, modeled the 21 confirmed reference objects in Blender, and authored OpenUSD from the evaluated meshes. The clip supplied the scene information. Meshes and material textures were generated for this run. [Generation brief](prompt.txt) · [Desk inventory](../../design/desk-inventory.csv)

The authored output includes a scene USD, 21 reusable asset USD files, an editable Blender source, six referenced textures and an inventory-to-prim mapping. The baseline has 24 rigid bodies, seven revolute joints, one flexible surface and 81 collision prims. The reconstructed scene shows a composite arrangement with the handled objects visible and separately addressable. Object positions are estimates drawn from multiple timestamps.

## Revision history

| Candidate | Wall time | Revision work |
| --- | ---: | --- |
| Baseline | 332 s | Build and freeze all 21 confirmed objects. The elapsed time includes the initial inventory draft and removal of tentative stand-alone representations after the scope review. |
| Static-only revision | 29 s | Use the source and first render to remodel the organizer’s continuous slotted backboard, revise wood and tabletop finishes, and adjust preview lighting and framing. The two directly edited objects were the organizer and tabletop. Shared material updates changed 12 asset files or their referenced textures. |
| Newton-guided revision | 29 s | Start from the baseline. Use Newton diagnostics to remove assumed damping across seven hinges, add the visible wire, rim and bridge colliders, and move the wrap’s thickness to the current surface attribute. Seven assets changed. |

Each branch adds one edit round from the same baseline. Counts in the per-asset CSV include shared materials and exclude scene-level lighting and camera changes. Wall times measure the worker’s active branch intervals. The static branch started during the final five seconds of scope processing. Individual asset time and billed tokens were unavailable. [Generation log](generation-log.csv) · [Per-asset iterations](per-asset-iterations.csv)

## Local Newton preflight

These measurements use Newton 1.9.0 with the CPU SolverMuJoCo rigid-body fixtures and VBD surface probe. They precede the separate Brev retest. Centered grasps include the benchmark’s visible fit gate. Wider offsets were withheld from the feedback round. [Test protocol](../../design/protocol.md)

| Check | Baseline | Static-only revision | Newton-guided revision |
| --- | ---: | ---: | ---: |
| Confirmed objects present | 21/21 | 21/21 | 21/21 |
| Close visual matches in reference review | 14/21 | 15/21 | 14/21 |
| Close geometry matches in reference review | 15/21 | 16/21 | 15/21 |
| Required physics authored | 21/21 | 21/21 | 21/21 |
| Credited grasps at center and ±3 mm | 32/51 | 32/51 | 36/51 |
| Clean centered grasps | 11/17 | 11/17 | 13/17 |
| Hinges passing both motion probes | 0/7 | 0/7 | 6/7 |
| Grasps at ±5 and ±10 mm | — | 38/68 | 43/68 |
| Full-scene import | Passed | Passed | Passed |
| Full-scene step under the default solver arena | Completed | Completed | Memory exhausted |

In the Newton-guided branch, the gold wire ornament went from 0/3 to 3/3 grasps. Both glasses arms moved, with a short-probe return error on the left arm. The centered glasses grasp gained credit after its visible contact fit improved. The main full-scene run exceeded the memory arena during collision detection. In a supplementary 384 MiB arena run, all three stages completed the one-second step. Several props still moved meters from their starting poses, including the silver flat accessory, narrow stand and power bank.

Dimensions, masses, friction and unseen hinge details are estimated from the video and typical materials. The flexible glasses wrap responded to the screening load at both step sizes. The model represents the wrap as an open shell and its physical stiffness remains unmeasured. Open case cavities are approximate. Earbud insertion, latch closure and full desk manipulation still need validation. Isaac Sim, Isaac Lab and PhysX compatibility remain unverified.
