# sim/

Data for the MuJoCo physics bench. The code that uses it is in `benchpilot/sim/`.

| File | What it is |
|---|---|
| `taught_poses.yaml` | the SO-101's joint angles for each nest on the standard bench (hotel, OT-2 slot 1, reader tray), solved by inverse kinematics |
| `taught_poses_centrifuge.yaml` | the same for the bench with the centrifuge, where the arm stands on a short rail |
| `menagerie/robotstudio_so101/` | the SO-101 arm model from MuJoCo Menagerie, unchanged (Apache 2.0; see its `LICENSE` and `SOURCE.txt`) |

The pose files are generated. After changing the bench layout (`benchpilot/sim/layout.py`),
solve them again instead of editing them:

```bat
python -m benchpilot.sim teach                    :: standard bench
python -m benchpilot.sim teach --setup centrifuge :: bench with the centrifuge
```

All values are simulation numbers.
