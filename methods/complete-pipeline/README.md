# Complete pipeline

The cold run used the single 35.47-second desk clip and rebuilt the inventory, dimensions, placements, geometry, materials and physics for **21 confirmed desk objects**. We reused m_experiments’s staged workflow and generic behavior checks. The older desk recipe depended on previous models, catalog packages and extra camera views. This experiment supplies a new reviewed desk recipe from the one clip.

Codex **GPT-6.2-sol** authored the recipe. Blender 5.3 generated the editable models, two color textures and the USD visual layer. OpenUSD assembly split the scene into reusable asset files, wrote local references, authored rigid and deformable physics, and checked required schemas, joint targets and dependencies. Dimensions, mass, inertia, friction and joint travel are estimates.

## Local Newton preflight

| Frozen version | Fit-credited grasps | Clean centered | Wider offsets | Peak body translation in the 1 s scene run |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 32/51 | 10/17 | — | 56.68 mm |
| Static-only revision | 32/51 | 10/17 | 42/68 | 35.02 mm |
| Newton-guided revision | **34/51** | **11/17** | **44/68** | 35.56 mm |

All three imported into Newton, all seven hinges moved and returned in both test settings, and the pouch surface responded at both VBD step sizes. Newton-guided contact edits improved the sunglasses from **1/3 to 3/3** main grasps. The headphone assembly and wire ornament had better table fit and still failed the pinch. At least one body in each build moved 1.88–1.96 mm over the final 100 ms. The static-only revision placed the overhead frame on the tabletop and treated the organizer as a static support, matching the common rubric. Both revisions branch directly from baseline.

The tracked baseline authoring interval was **286.7 seconds**. Initial frame extraction and inspection preceded the timer. The static-only round took **41.3 seconds** across 6 objects, and the Newton-guided round took **85.9 seconds** across 13 objects, including a focused retest. Billing and per-object edit durations were unavailable. [Run timings](generation-log.csv) · [Asset changes](per-asset-iterations.csv) · [Test protocol](../../design/protocol.md)

## Rebuild from the reviewed recipe

Provide Python 3.11 or newer with NumPy and OpenUSD bindings, Blender 5.3 and the `patch` command. Run this from the method directory.

```sh
python3 source/build.py baseline /path/to/new-output \
  --blender /path/to/Blender --video /path/to/desk.mp4
```

Choose `static-revision` or `newton-revision` for the paired branches. The video argument checks the original clip’s SHA-256. The source contains the already reviewed inventory and geometry script. Turning a new video into those inputs is the human or agent review stage.

Open the rebuilt `scene.usd` or `Assets/Generated/Desk.blend`. The USD assembly and source files use relative paths. The portable code omits discarded uncertain drafts, previous scenes, and catalog downloads. Use the frozen experiment packages for exact measured stage builds. The rebuilt stages pass static USD checks and can be submitted to the common Newton protocol separately. [Recipe](source/baseline/Review.json) · [Assembly](source/baseline/assemble_cold_desk.py)
