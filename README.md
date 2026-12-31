# Generation with Newton Repo

`m_experiments` compares three approaches to reconstructing a desk scene and improving its SimReady assets with Newton physics feedback.

## Statistics of the scene

*Complete pipeline, final Newton run*

We built 21 assets. Of those, 13 passed the Newton interaction tests, 5 failed, and 3 support assets only went through a gravity check. The 13 is the number that passed the interaction benchmark.

The table has 29 rows because it also lists 8 uncertain entries from the footage that were excluded from reconstruction.

[View the asset inventory table](#desk-asset-inventory)

## Desk asset pass rates by feedback round

Percentage of desk assets passing **all assigned interaction tests**. Each pipeline had 18 interaction-tested assets. The baseline is each pipeline’s initial build. Each feedback round builds on the previous one.

| Pipeline | Without Newton feedback | With Newton feedback, round 1 | With Newton feedback, round 2 | With Newton feedback, round 3 |
| --- | ---: | ---: | ---: | ---: |
| Short prompt | 33.3% | 55.6% | 50.0% | 55.6% |
| Longer prompt | 44.4% | 55.6% | 55.6% | 55.6% |
| Complete pipeline | 61.1% | 66.7% | 72.2% | 72.2% |
| **Overall** | **46.3%** | **59.3%** | **59.3%** | **61.1%** |

**The overall pass rate rose from 46.3% to 61.1%, up 14.8 percentage points.** Round 1 added seven passing assets across the three pipelines. In round 2, Complete pipeline gained one and Short prompt lost one, so the overall rate held steady. In round 3, Short prompt returned to its round 1 pass count.

[Desk asset inventory](#desk-asset-inventory) · [Three-round results](results/feedback-rounds/README.md) · [Per-asset test results](results/feedback-rounds/asset-coverage.md) · [Feedback and outcomes](results/feedback-rounds/feedback-log.csv) · [Final USD and Blender downloads](https://github.com/robotsimguy/generation-with-newton/releases/tag/desk-experiment-round-3)

## Weaknesses of current system

### Scene reading missed a hole in the wooden organizer

The desk footage shows a round opening near the front-left corner of the wooden organizer’s base. The Complete pipeline modeled it as a decorative ring on a solid panel, and the final collider fills that area. A peg would hit the panel in simulation. The organizer passed the Newton gravity check, which measures support and movement and leaves openings unverified.

![The circled hole in the source footage is a ring over solid wood in the Complete pipeline’s round 3 render](design/wood-organizer-missing-hole.jpg)

## Desk asset inventory

[Download the Complete pipeline USD package](https://github.com/robotsimguy/generation-with-newton/releases/download/desk-experiment-round-3/complete-pipeline-final-desk-usd.zip)

| Asset name | Identified | Reconstructed | Complete pipeline · Newton round 3 |
| --- | --- | --- | --- |
| Removable wide wooden phone ledge | Yes | Yes | Fail (grasp) |
| Narrow wooden stand panel | Yes | Yes | Fail (grasp) |
| Smartphone | Yes | Yes | **Pass** |
| Black band with two padded ends | Yes | Yes | Fail (grasp) |
| Flat silver rectangular accessory | Yes | Yes | **Pass** |
| Dark rectangular shallow case | Yes | Yes | **Pass** |
| Chrome-and-black rounded accessory | Yes | Yes | **Pass** |
| White magnetic power bank | Yes | Yes | **Pass** |
| White charging case handled with earbuds | Yes | Yes | **Pass** |
| Second white earbud case | Yes | Yes | **Pass** |
| Earbud 1 | Yes | Yes | **Pass** |
| Earbud 2 | Yes | Yes | **Pass** |
| White teardrop tag | Yes | Yes | **Pass** |
| Black folding sunglasses | Yes | Yes | **Pass** |
| Black flap pouch | Yes | Yes | **Pass** |
| Gold wire ornament | Yes | Yes | Fail (grasp) |
| White ornament on round foot | Yes | Yes | Fail (grasp) |
| Translucent blue desktop container | Yes | Yes | **Pass** |
| Carbon-pattern tabletop | Yes | Yes | Gravity step passed |
| Overhead black framed riser | Yes | Yes | Gravity step passed |
| Wood organizer base and upright | Yes | Yes | Gravity step passed |
| Document on riser | Unidentified (uncertain) | No | Excluded |
| Clear riser clip | Unidentified (uncertain) | No | Excluded |
| Narrow stand foot or cleat | Unidentified (uncertain) | No | Excluded |
| Dark narrow piece | Unidentified (uncertain) | No | Excluded |
| Silver dual-opening component | Unidentified (uncertain) | No | Excluded |
| Light cleaning cloth | Unidentified (uncertain) | No | Excluded |
| Gray rolled sleeve or pouch | Unidentified (uncertain) | No | Excluded |
| Dark rectangular placard | Unidentified (uncertain) | No | Excluded |

## Original one-round comparison

After one revision, **Short prompt** went from 33% without Newton feedback to 56% with it (**67% more assets passed**). **Longer prompt** went from 44% to 56% (**25% more passed**). **Complete pipeline** went from 61% to 67% (**9% more passed**). Short prompt improved the most, and Complete pipeline finished with the highest pass rate.

Each workflow generated its own initial scene from the same desk video using only its own generation process, including visual and static USD checks. **Initial generation used zero Newton feedback rounds.** We froze those builds, measured their initial performance on Brev, and gave each workflow **one Newton feedback round**. Then we retested each revised scene using the same scoring rules.

## Descriptive statistics with and without Newton feedback

**Without Newton feedback** means one revision using renders and static USD checks. **With Newton feedback** means one revision using the simulator’s findings. Both revisions started from the same frozen build. Newton measured the final results for both groups.

| Measure across all three workflows | Without Newton feedback | With Newton feedback | Change |
| --- | ---: | ---: | ---: |
| Assets passing all assigned interaction checks | 46.3% (25/54) | 59.3% (32/54) | **+13.0 pts** |
| Grasps credited toward the score | 62.1% (95/153) | 66.7% (102/153) | **+4.6 pts** |
| Wider-offset grasps | 61.3% (125/204) | 64.7% (132/204) | **+3.4 pts** |
| Hinges passing both tests | 52.4% (11/21) | 95.2% (20/21) | **+42.9 pts** |
| Close visual matches | 79.4% (50/63) | 73.0% (46/63) | **-6.3 pts** |
| Close geometry matches | 82.5% (52/63) | 81.0% (51/63) | **-1.6 pts** |
| Completed the full-scene physics step | 100.0% (3/3) | 66.7% (2/3) | -33.3 pts |

**Asset pass rate across the three workflows.** The mean was 46.3% (range 33.3%–61.1%, standard deviation 14.0 points) without feedback and 59.3% (range 55.6%–66.7%, standard deviation 6.4 points) with feedback.

**Revision time.** The median was 34.0 s (range 29.0–41.3 s) without feedback and 85.9 s (range 29.0–138.0 s) with feedback.

The 54 asset checks represent 18 objects tested in each of three workflows on the same desk. Changes are percentage points calculated from the counts before rounding. Short prompt’s Newton-guided revision hit the solver’s memory limit during the full-scene step. Completion of that step checks for solver failures. Object stability is tracked separately.

## Initial pipeline performance and gain after one Newton feedback round

| Workflow | Assets passing all interaction checks | Grasps credited toward the score | Hinges passing both tests | Newton revision time |
| --- | ---: | ---: | ---: | ---: |
| Short prompt | **33.3% → 55.6%**<br>+22.2 pts · 6/18 → 10/18 | **62.7% → 70.6%**<br>+7.8 pts · 32/51 → 36/51 | **0.0% → 85.7%**<br>+85.7 pts · 0/7 → 6/7 | 29.0 s |
| Longer prompt | **44.4% → 55.6%**<br>+11.1 pts · 8/18 → 10/18 | **60.8% → 62.7%**<br>+2.0 pts · 31/51 → 32/51 | **57.1% → 100.0%**<br>+42.9 pts · 4/7 → 7/7 | 138.0 s |
| Complete pipeline | **61.1% → 66.7%**<br>+5.6 pts · 11/18 → 12/18 | **62.7% → 66.7%**<br>+3.9 pts · 32/51 → 34/51 | **100.0% → 100.0%**<br>no change · 7/7 → 7/7 | 85.9 s |

Gains are in percentage points, calculated from the counts before rounding. For example, Short prompt went from six to ten passing assets, a gain of **22.2 percentage points**.

**Complete pipeline finished with the highest asset pass rate at 66.7% (12/18).** Short prompt improved the most. Each workflow reconstructed 21 confirmed objects. The three supports received static and scene checks. Eight uncertain entries were excluded.

## Comparison with a static-only revision

We also branched each initial build into a separate one-round revision using renders and static USD checks. Those revisions kept the same grasp, interaction and hinge pass counts as the initial builds. The wider-offset trials compare the two revised versions.

| Method | Initial authoring | Static-only revision | Newton-guided revision | Interaction passes, static → Newton | Fit-credited grasps, static → Newton | Wider grasps, static → Newton |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Short prompt | 332.0 s | 29.0 s | 29.0 s | 6/18 → 10/18 | 32/51 → 36/51 | 38/68 → 43/68 |
| Longer prompt | 389.0 s | 34.0 s | 138.0 s | 8/18 → 10/18 | 31/51 → 32/51 | 45/68 → 45/68 |
| Complete pipeline | 286.7 s | 41.3 s | 85.9 s | 11/18 → 12/18 | 32/51 → 34/51 | 42/68 → 44/68 |

## What changed per method

| Method | Static assets edited | Newton assets edited | Hinges passed both settings | Peak scene motion, static → Newton |
| --- | ---: | ---: | ---: | ---: |
| Short prompt | 2 | 7 | 0/7 → 6/7 | 4,225.7 mm → Step blocked |
| Longer prompt | 12 | 21 | 4/7 → 7/7 | 4,224.6 mm → 235.8 mm |
| Complete pipeline | 6 | 13 | 7/7 → 7/7 | 35.0 mm → 35.6 mm |

Each branch kept one revision round. The elapsed times differ because the agents made different edits and some ran focused retests. The Complete pipeline authoring clock starts at the first inventory work and excludes earlier visual inspection.

## Visual and geometric fidelity

A single reviewer compared the source frames and common OVRTX renders. Each confirmed object received a visual and geometry grade of 0 (absent or incorrect), 1 (approximate), or 2 (close on visible evidence). True dimensions and hidden geometry were inferred.

| Method | Close visual matches, initial / static / Newton | Close geometry matches, initial / static / Newton |
| --- | ---: | ---: |
| Short prompt | 14/21 · 15/21 · 14/21 | 15/21 · 16/21 · 15/21 |
| Longer prompt | 17/21 · 19/21 · 17/21 | 20/21 · 20/21 · 20/21 |
| Complete pipeline | 15/21 · 16/21 · 15/21 | 14/21 · 16/21 · 16/21 |

![Nine desk stages rendered with OVRTX on the Brev L40S](design/RTX-desk-comparison.jpg)

## How to read the results

- **Short prompt** focused on hinge damping and collider fit. The added contact detail hit the default MuJoCo arena limit during local preflight. A larger-arena local check completed and still showed objects moving several meters.
- **Longer prompt** changed the rigid contact profile, updated the wrap physics schema and repaired specific poses and colliders. The longer initial prompt also gave more detailed geometry among these runs.
- **Complete pipeline** reused the workflow's inventory, assembly and validation code with a new desk recipe. Its static revision moved the rear riser onto the tabletop. The Newton branch worked on grasp contact and object placement and kept the initial riser geometry.

![The three recorded Newton holds, rendered on Brev RTX](design/RTX-case-grasps-hold.jpg)

**Test environment.** Newton 1.9.0, Warp 1.20.1 and MuJoCo 4.1.0 ran on the Brev CPU. OVRTX rendered the authored USD on the NVIDIA L40S. The agents used OpenAI GPT-6.2 Sol. Counts for model tokens and billed costs were unavailable.

**Grasps.** The Franka fixture isolates and settles each object. It runs center and ±3 mm using the same controller. A pass requires a sustained bilateral unsupported lift, hold and release. Centered credit also requires visible fit. The approach depends on the object's collision geometry. Wider checks use ±5 mm and ±10 mm.

**Articulation and deformation.** The seven joints face anchored drive and return checks at two settings. The same joint must pass both. Newton VBD applies a clamped load-and-release test to the wrap at two time steps. These checks cover synthetic motion and contact. Real joint effort, material stiffness, insertion, and a full desk task remain unverified.

**Scene stepping.** A successful one-second scene step checks that the simulation completes without solver warnings. Reported movement is the greatest rigid-body translation in that period. A run can complete while an object falls through the surface. See the asset-level traces for later motion. Isaac Sim and PhysX compatibility were outside this experiment.

## Files

- [Per-asset results](results/per-asset-results.csv) and [all nine results](results/comparison.csv)
- [Inventory and uncertainty labels](design/desk-inventory.csv) and [test protocol](design/protocol.md)
- [Short prompt](methods/short-prompt/README.md), [Longer prompt](methods/longer-prompt/README.md), and [Complete pipeline](methods/complete-pipeline/README.md)
- [Verified scene and Blender packages](https://github.com/robotsimguy/generation-with-newton/releases/tag/desk-experiment-v1)
- [Replay the shared tests](evaluation/README.md) and [input and execution environment](design/source.md)
