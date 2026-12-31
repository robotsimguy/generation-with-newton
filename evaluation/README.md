# Replay the desk checks

Extract the [scene package](https://github.com/robotsimguy/generation-with-newton/releases/tag/desk-experiment-v1) for a method, keeping the relative dependency folders. Each version contains its own `scene.usd` and `mapping.csv`. Use Python 3.11 and install the pinned [physics dependencies](requirements.txt). The evaluator uses the bundled, hashed Franka fixture.

Run a scene's main checks and write to a fresh directory.

```sh
python3 evaluation/evaluate.py /path/to/scene.usd /path/to/mapping.csv /path/to/test-results
```

Run the held-out offsets separately.

```sh
python3 evaluation/evaluate.py /path/to/scene.usd /path/to/mapping.csv /path/to/wider-results --grasp-only --offsets -5 5 -10 10
```

The Brev experiment ran SolverMuJoCo and VBD on CPU. OVRTX opened the same USD on the NVIDIA L40S. The RTX stage helper adds lights and cameras in a separate USD layer. The motion renderer reads measured Newton poses. Neither changes the tested assets.

## Record the final test

Set M_EXPERIMENTS_ROUND3_RECORD to 1 when running the final candidate. The evaluator retains gravity body poses and VBD surface states in addition to the centered grasp poses. The flag leaves the scoring rules intact. Run prep_clips.py with the workflow name, candidate USD, results directory, and a new clip-stage directory. Then run render_clips.py using the generated clips.json and an output directory under an OVRTX graphics environment. The follow-up publishes portable USD assets and measured results. The MP4s are stored locally.
