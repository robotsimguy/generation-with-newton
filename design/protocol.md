# Desk reconstruction experiment

The three generation methods are **Short prompt**, **Longer prompt** and **Complete pipeline**. The prompt runs use the archived text with the desk video path filled in. The Complete pipeline uses the repository's staged review, generation, assembly and validation workflow with new desk-specific inputs. Its old recipe assumed reviewed placements, modeling, catalog packages and extra cameras. The cold run has to rebuild those inputs from the same single clip.

## Compare the role of Newton feedback

1. Generate each desk from the same verified source clip. Freeze the USD and all dependencies after generation, rendering and static validation. Log generation wall time, model and the revisions that change shipped assets.
2. Give each method one additional revision round using the video, visual renders and static checks. Freeze it before showing the team any Newton measurements. This estimates what an additional edit can accomplish without simulator feedback.
3. Branch again from the original frozen build. Supply the same types of diagnostics from Newton and allow one comparable revision round. Record each affected asset and time spent. Use the baseline as the common ancestor of both branches.
4. Evaluate all frozen candidates with the same Newton test fixture. Report initial generation, both revision rounds, and Newton evaluation time separately. The feedback round can see centered and ±3 mm grasp results. Keep ±5 mm and ±10 mm trials out of feedback. Those are the final robustness check.
5. Show the actual elapsed time, repair count and asset coverage of all runs. This is a one-video experiment with one build per method. Concurrent generation shares the host. Precise model billing requires usage records.

## Grade each reference object

The visual and geometry review uses a separately annotated inventory, timestamps and common renders. Review one row for every object including missing and ambiguous matches. Use 0 for missing or materially wrong, 1 for plausible but visibly incomplete or approximate, and 2 for a close match on visible evidence. Keep uncertain attributes and hidden geometry explicit. Visual fidelity covers hue, finish, visible texture and transparency. Geometry covers shape, relative scale, assembly, cavities and placement. Shared images are reviewed against the clip. Measurements inferred from video do not establish real dimensions or friction.

Physics is reported in separate columns. Authored physics checks the required behavior, supporting collider, positive mass or density, joint count and deformable schema as applicable. Newton opens the whole scene and steps the rigid bodies under gravity. The test records support motion and warnings. It then tests each matched, eligible object in isolation. Missing geometry, absent physics, solver restrictions and observed failures remain explicit. Fixture limits such as an oversize object do not establish a defect in the asset.

- Rigid and graspable articulated objects get a centered grasp and two lateral offsets on the same isolated Franka setup. It measures a 0.6 s bilateral unsupported hold above 50 mm and release. The centered grasp also gets a visible fit check. An open-hand trial checks for accidental lifts. Evaluation does not add articulation roots.
- Articulated assemblies get anchored joint drives, return checks, a no-torque control and a retest. Check required joints individually and retain actual range and response in the raw results.
- Flexible surfaces get a small loaded/unloaded Newton VBD test with a clamped edge at two time steps. Response, drift and strain flags are screening evidence. The check does not demonstrate real material stiffness or fold performance.
- Every object receives a coverage status. Static supports and mounted pieces are reviewed through collision and the full-scene step. Preserve separate statuses for missing and provisional visual matches.

Use the shared inventory as the denominator. Count each separate physical copy once, and each assembly once with individual hinge results. The benchmark includes the tabletop and visible mounted accessories. Exclude people, hand-held equipment outside the scene and room scenery. Append “(uncertain)” to the object label whenever its identity, separability or key behavior is uncertain. Record the specific uncertainty in the inventory or mapping. Show pass counts and counts tested. A composite score should never hide missing assets, blocked import, or the absence of a behavior test.
