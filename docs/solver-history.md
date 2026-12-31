# Tianji Skye inverse kinematics review

1 January 2027 · Local snapshot · [All 307 episodes side by side](flip307.csv)

**The biggest gain came from finding a usable starting posture.** On the same 307 Flip recordings, the deployed P1 algorithm completed 25 episodes offline. Adaptive completed 56 and Reserve completed 58. Of the 33 additional completions, 27 came from episodes that P1 rejected before movement. The other six had stopped during motion.

The initial solver work comes from the [Skye SDK project](https://github.com/HengdongTech/tianji_gento_skye_sdk/tree/22701ff) through revision `22701ff`. The later P1, Adaptive and Reserve experiments were developed locally. This snapshot packages the online IK algorithms for offline evaluation. The historical whole-body QP controller, hardware transport, raw recordings and 200 Hz path checker are outside this package.

## How the solver evolved

| Date and local revision | Change | Evidence and limits |
|---|---|---|
| Dec 18–21 · `340f5c3`, `d090314`, `1896c90` | The SDK used the previous joint solution to choose an elbow plane. It could drift into a joint limit even with another legal solution available. Retrying other elbow planes recovered many frames. | In the [early UMI test](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/22701ff/docs/UMI%E7%9C%9F%E5%AE%9E%E6%95%B0%E6%8D%AETCP%E9%80%86%E8%A7%A3%E6%B5%8B%E8%AF%95_20261221.md), both arms solved 55 → 857 of 1,672 frames (3.3% → 51.3%). None of six episodes finished. This test used provisional coordinate alignment. |
| Dec 21 · `1896c90` | A fixed elbow plane failed on changing poses. Sweeping 72 directions and using dynamic programming across the recording improved continuity. | On [15 robot recordings](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/22701ff/docs/Gento_TCP%E9%80%86%E8%A7%A3%E6%94%B9%E8%BF%9B%E6%96%B9%E6%A1%88_20261221.md), all 15,414 arm-frames solved. Two steps exceeded 6°. The method uses future frames, which limits its use in live teleoperation. |
| Dec 21 · `c236a83` | Scheme 5 reduced torso stiffness from 10 to 1 and tracked each elbow plane while coordinating the lift, waist and arms. | [Episode 71 hardware comparison](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/22701ff/docs/Gento%E7%9C%9F%E6%9C%BA%E5%85%A8%E8%BA%AB%E5%AE%9E%E6%97%B6%E9%80%86%E8%A7%A3%E6%B5%8B%E8%AF%95%E7%BB%93%E6%9E%9C_20261221.md) showed fewer IK failures and lower hand tracking error. See below. |
| Dec 21 · `08ae69a`, `fc67f98` | Scheme 6 separately tested a 6° arm step cap, additional torso candidates and synchronized retiming across 21 command channels. | [Bidirectional timing](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/22701ff/docs/Gento%E6%96%B9%E6%A1%88%E5%85%AD_%E5%85%A8%E8%BA%AB%E5%AE%9E%E6%97%B6%E9%80%86%E8%A7%A3%E4%B8%8E%E6%B5%8B%E8%AF%95_20261221.md) reduced planned duration from 36.825 to 26.680 s with identical endpoints at all 469 keyframes. The recording lasted 15.6 s. This was an offline comparison between two Scheme 6 versions. |
| Dec 23–24 · `89f07de` through `b71bf4c` | MuJoCo separated IK error from rate limiting, servo response and delay. Broader testing reversed an early tuning preference. | [30-trajectory sweep](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/22701ff/docs/IK30_MuJoCo.md) gave 23 complete solves for original stiffness 1/1/1 versus 18 and 17 for the alternatives. Only 22 original solves also kept every arm step within 6°. |
| Dec 25–26 · `f41de86` through `22701ff`, then local C++ work | Two approaches developed in parallel. Scheme 5 adjusted the torso to keep shoulder-to-wrist reach within 570 mm. A separate two-level whole-body QP prioritized hand velocity tracking, then posture and smoothness, with optional collision avoidance. | The C++ benchmark with filtering and collision checks averaged 0.590 ms per solve, peaking at 1.933 ms. Simulated sends could still be 15.703 ms apart. These timings belong to WBC-QP. |
| Dec 26–31 · local P1 | Replay progressed from precomputed trajectories to [online coordinated Scheme 5](../rs00_ik/coordinated.py). RS00 modeling moved the tracking point to the fingertips, corrected the legacy hand axes and modeled finger travel. | P1 uses 50 Hz IK requests and nominal 200 Hz commands. On an earlier Flip 71 command trace, replacing the gripper model changed minimum modeled hand clearance from +11.59 to −3.47 mm. This exposed a geometry issue in the old model. |
| Dec 30–Jan 1 · local experiments | [Bounded recovery](../rs00_ik/recovery.py) coordinated all 17 joints when SDK continuity failed. [Adaptive](../rs00_ik/adaptive.py) searched several initial postures and biased wrists away from limits. [Reserve](../rs00_ik/reserve.py) used bounded optimization from the start. | In the ten-episode pilot, episode 000 reached step 987 instead of 144 before stopping. Reweighting added only six acceptable diagnostic steps across 17,186 steps. The same three episodes completed. |

## What improved on hardware

The two 469-frame MoveFlipOneNewHome episode 71 logs contain identical recorded arm and torso inputs. The values below compare the SDK log and Scheme 5 log. The last row comes from the [joint-feedback analysis](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/22701ff/docs/Gento%E7%9C%9F%E6%9C%BA%E5%85%A8%E8%BA%AB%E5%AE%9E%E6%97%B6%E9%80%86%E8%A7%A3%E6%B5%8B%E8%AF%95%E7%BB%93%E6%9E%9C_20261221.md).

| Measure | Default SDK | Scheme 5 |
|---|---:|---:|
| Failed arm solves, left / right | 204 / 65 | 0 / 0 |
| Largest joint step, left / right | 109.65° / 16.41° | 7.60° / 3.39° |
| Peak model position residual | 168.09 mm | 0.000222 mm |
| Mean hand position error from feedback, left / right | 90.2 / 73.3 mm | 24.9 / 24.4 mm |

The mean feedback error fell **72% on the left and 67% on the right** in this one comparison. The difference between model residual and feedback error shows how much error remained after IK.

For the later Flip 307 dataset, the unloaded hardware logs document completed runs for **034, 068 and 170** with the deployed P1 worker. These runs used retimed inputs. They establish neither task success with objects nor hardware performance of Adaptive or Reserve.

## Paired Flip 307 results

All three full scans used the same target streams and retimed step counts. Each hand had to stay within 1 mm and 0.5° of its filtered target. Checks retained the 570 mm reach limit, 109° coupled wrist limit and minimum modeled clearances of 20 mm for the body and 5 mm between hands. A strict run ends at the first rejected step.

| Full scan | Start accepted | Stopped during motion | Complete IK | Accepted steps before stopping, out of 605,686 |
|---|---:|---:|---:|---:|
| P1 | 79 | 54 | 25 (8.1%) | 111,748 |
| Adaptive | 175 | 119 | 56 (18.2%) | 246,296 |
| Reserve | 175 | 117 | 58 (18.9%) | 247,407 |

* **Startup explains most of the gain.** Among episodes that started, completion was 31.6%, 32.0% and 33.1% respectively. The mix of episodes changed. Of 132 remaining start failures, 82 have geometric exclusions under this model. The remaining 50 are unresolved.
* **Reserve has a trade-off.** It retained all 56 Adaptive completions and added 112 and 232. It ran longer on 35 episodes, tied on 237 and stopped earlier on 35. Episode 144 fell from 1,760 to 862 accepted steps out of 2,260. Workspace diagnostics found a reach or inward-arm conflict in 48 of 117 mid-motion failures. A conflict can occur after the first rejected step.
* **Path checks are stricter.** The nominal 200 Hz checker tests alignment, interpolation, velocity, acceleration, clearance and braking. Adaptive passed 47 paths. Buffered retries added seven. Reserve alone passed 54. The episode-specific choices use smoother shoulder motion for 074, Adaptive for 081 and Buffered for 146, bringing coverage to **57/307**. These choices were made using this dataset. Episode 020 still stopped on clearance correction.
* **Timing remains open.** In parallel batch testing, 53 of the 54 Reserve path passes had at least one IK step over 20 ms. The five separate rechecks all passed the path check, with steps above 20 ms on 074 and 081. The nominal checker omits computation waits, servo response and external obstacles. A useful next comparison would time each solver in isolation on the same episodes, then test one fixed configuration on unseen recordings.

## Verification and data guide

The review checked all 307 file hashes, Cartesian stream hashes and retimed lengths, recomputed episode 71 solver metrics from saved arrays and joined saved full scans by episode ID. Seventeen tests in the original workspace passed.

The packaged code also completed five offline spot checks using the original target streams. The table reports peak model error against the filtered fingertip targets. No hardware was operated during this review.

| Episode | Profile | Accepted steps | Position (mm) | Orientation (°) |
|---|---|---:|---:|---:|
| 068 | Adaptive | 1,574 | 0.010582 | 0.001310 |
| 074 | Motion | 2,261 | 0.870228 | 0.493701 |
| 112 | Reserve | 1,761 | 0.958914 | 0.490827 |
| 146 | Buffered | 1,651 | 0.551824 | 0.269525 |
| 232 | Reserve | 2,338 | 0.133487 | 0.139042 |

In [flip307.csv](flip307.csv), step counts end at the first rejection. A blank path field means no result was recorded for that configuration. The last two columns contain geometry findings, and `unresolved` means the diagnostic could not exclude a solution. The timing column counts accepted Reserve steps above 20 ms and excludes initialization.
