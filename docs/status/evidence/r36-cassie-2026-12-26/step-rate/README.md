# Cassie step rate (R3.6, 2026-12-26)

The apex project trains its walking policy at step rates of 1 to 2. The lab first used 1.0 and now
uses **1.5**. These are hand-stepped MuJoCo probes of the lab's controller
(`robot_lab_mujoco/cassie_policy.py`) without ROS. The simulator screens have not run yet.

| Test | rate 1.0 | rate 1.25 | rate 1.5 |
| --- | --- | --- | --- |
| Stays up after a 10 N·s shove | 79/80 | 80/80 | 79/80 |
| Stays up after a 20 N·s shove | 66/80 | 77/80 | 76/80 |
| Stays up after a 30 N·s shove | 41/80 | 61/80 | 66/80 |
| Walks 12 s on a floor of friction 0.3 | 3/7 commands | 7/7 | 7/7 |
| Stops on a floor of friction 0.3 | 10/28 | 28/28 | 28/28 |
| Stops on floors of friction 0.5, 0.7 and 1.0 | 84/84 | 84/84 | 84/84 |
| Speed at 1.0 m/s, friction 1.0 | 1.02 | 0.98 | 0.98 |
| Speed at −0.3 m/s, friction 1.0 | −0.28 | −0.24 | −0.25 |

The higher rates walk backwards about 0.05 m/s too slowly. That is the price of the change.
At all three rates every stop and every reversal of direction on the normal floor ended without a fall.

A shove acts on the pelvis for 0.1 s, forwards, backwards, left and right, at four times in the gait,
while standing, walking at 0.5 and 1.0 m/s, reversing and turning.

**Void rows.** The `friction` rows in `steps_*.txt` don't measure a slippery floor. MuJoCo uses the
larger friction of the two touching shapes, and Cassie's feet have 1.0. Those rows also average after the
stop command. `steps_friction.py` gives the floor priority, checks the friction in force, and replaces them.

## Reproduce

```bash
python3 shove.py <store>/.../locomotion.yaml 1.5 <empty directory>          # shoves.txt
python3 steps.py <store>/.../locomotion.yaml 1.5 <empty directory>          # steps_1.5.txt
python3 steps_friction.py <store>/.../locomotion.yaml 1.5 <empty directory> # friction_1.5.txt
```
