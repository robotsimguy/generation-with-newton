# Three cumulative Newton feedback rounds

Percentage of desk assets passing **all assigned interaction tests**. Each pipeline had 18 interaction-tested assets. The baseline is each pipeline’s initial build. Each feedback round builds on the previous one.

| Pipeline | Without Newton feedback | With Newton feedback, round 1 | With Newton feedback, round 2 | With Newton feedback, round 3 |
| --- | ---: | ---: | ---: | ---: |
| Short prompt | 33.3% | 55.6% | 50.0% | 55.6% |
| Longer prompt | 44.4% | 55.6% | 55.6% | 55.6% |
| Complete pipeline | 61.1% | 66.7% | 72.2% | 72.2% |
| **Overall** | **46.3%** | **59.3%** | **59.3%** | **61.1%** |

**The overall pass rate rose from 46.3% to 61.1%, up 14.8 percentage points.** Round 1 added seven passing assets across the three pipelines. In round 2, Complete pipeline gained one and Short prompt lost one, so the overall rate held steady. In round 3, Short prompt returned to its round 1 pass count.

Short prompt got its seventh hinge through both tests. Longer prompt reduced its biggest full-scene displacement from 235.8 mm in round 1 to 24.9 mm in round 3 while its wider-offset grasp count fell from 45/68 to 42/68. Complete pipeline reached 13/18 in round 2 and held it in round 3, with 46/68 wider grasps at the end. These are sequential revisions of one desk.

## What the feedback changed

- **Short prompt, round 3.** The folded sunglasses arms had clearance problems. After the arm geometry was adjusted, the number of hinges passing both tests rose from one to two on that asset.
- **Longer prompt, round 2.** The phone ledge overlapped the dock support. Moving it onto clear tabletop reduced peak displacement from 235.8 mm to 1.1 mm. Its isolated grasp still failed.
- **Complete pipeline, round 2.** Newton failed to sustain a grasp on a solid proxy for the ring tag. The revised ring and eyelet collider raised that asset from 0/3 to 3/3 grasps.
- **Complete pipeline, round 3.** The narrower stand moved less under gravity after it was reshaped, from 16.4 mm to 5.1 mm, but its credited grasps fell from 1/3 to 0/3.

Short prompt’s standard full-scene solver run remained blocked by the contact-memory limit. In matched 96 MiB diagnostic gravity tests, three previously falling props moved 1.03–1.62 mm in round 3, down from 3.88–4.21 m in round 2. Those measurements sit outside the standard score.

- [All assets, tests, exclusions and recording filenames](asset-coverage.md)
- [Feedback, edit and measured outcome for each change](feedback-log.csv)
- [Round-by-round scores](round-results.csv)
- [Final USD and Blender packages](https://github.com/robotsimguy/generation-with-newton/releases/tag/desk-experiment-round-3)
