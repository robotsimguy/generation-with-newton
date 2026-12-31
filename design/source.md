# Desk input and execution environment

The input is one desk organization clip from the main-left camera. It has 1,064 frames at 30 fps and was the sole scene source for all three workflows. The source video is kept locally.

| Input property | Value |
| --- | --- |
| Name | `desk.mp4` |
| Duration | 35.47 s |
| Frame size | 1920 × 1200 |
| Generation model | OpenAI GPT-6.2 Sol |
| Physics execution | Newton 1.9.0 with SolverMuJoCo 4.1.0 and VBD, Warp 1.20.1, OpenUSD 26.11, Brev CPU |
| Rendering | OVRTX 0.7.0 on the Brev NVIDIA L40S |

The three release ZIPs were checked by SHA-256 after transfer to Brev. Nine frozen USD scene versions were loaded from these ZIPs. [Scene package checksums](../results/SCENES.sha256)
