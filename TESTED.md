# Last tested on a robot

**103b5f8** (tag `tested-2026-11-28-lab`): three-wheel tuner with the % change column, Refined screen, cards
clickable from Results.

- **AlphaBot, Saturday Nov 28 2026, at the lab:** installed in the afternoon and the Three Wheel Tuner was run
  start to finish (forward, strafe, turn, results). Those results are the AlphaBot numbers Ethan committed in
  cc8f2d0. TeleOp on this build uses BetaBot's TeleOp code and AlphaBot's older odometry numbers.
- **BetaBot:** installed Saturday Nov 28; whether it was driven or tuned at the lab that day isn't recorded.

## Newer, not tested on a robot yet

| Commit | What |
|---|---|
| c2ccf2a | Tuner uses the running robot's own settings (AlphaBot or BetaBot) |
| 6582568 | + Ethan's cc8f2d0 (AlphaBot tuner numbers, flower servo fix) |
| a695acd | Robots recognized by Control Hub; Solomon ramp setup |
| ce76d7f | Solomon's flywheel options |
| 1404e9a | Solomon's One Controller TeleOp, unchanged |
| 36e4018 | Control maps (Normal, Solo) and the Controls page (port 10160) |
| 688f4ef | Controls preview version fix (laptop tool only) |

Update this file (and add a `tested-<date>-<place>` tag) after each robot test.
