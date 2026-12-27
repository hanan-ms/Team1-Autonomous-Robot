# AMR controller and estimator evaluation

- Simulink model: `autonomous_amr`
- Sensor-noise seed: `17` (shared by all configurations)
- Stop time: `39.99 s`
- Configurations in table: 12

## Evaluation interpretation

A run is marked as a course-pass by the evaluator when it reaches the completed state, performs the required number of lane changes, has no detected collision, and does not violate the outer road boundary. Tape contacts are reported separately as navigation-quality penalties.

The tape penalty equivalent is `TapeContactPoints / 3` marks. The whole-mark column counts only complete groups of three points. The project brief does not specify rounding of partial groups, so no additional rounding rule is assumed here.

This file summarizes one simulation per Task/Controller/Estimator combination. It is not an official course mark or a substitute for the required physical runs.

## Task 1

- Evaluated configurations: 6/6
- Course-pass configurations: 6
- Collision cases: 0
- Outer-road-boundary violations: 0

Best passing completion time: **16.750 s** (Pure Pursuit + EKF).

| Controller | Estimator | Status | Course pass | Lane changes | Tape points | Penalty equivalent (marks) | Lane RMSE (m) | Completion (s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Pure Pursuit | EKF | OK | YES | 0 | 0 | 0.000 | 0.0053 | 16.750 |
| Pure Pursuit | Markov | OK | YES | 0 | 0 | 0.000 | 0.0047 | 16.800 |
| Stanley | EKF | OK | YES | 0 | 0 | 0.000 | 0.0039 | 16.750 |
| Stanley | Markov | OK | YES | 0 | 0 | 0.000 | 0.0038 | 16.850 |
| PID | EKF | OK | YES | 0 | 0 | 0.000 | 0.0043 | 16.750 |
| PID | Markov | OK | YES | 0 | 0 | 0.000 | 0.0044 | 16.950 |

## Task 2

- Evaluated configurations: 6/6
- Course-pass configurations: 6
- Collision cases: 0
- Outer-road-boundary violations: 0

Best passing completion time: **17.200 s** (Pure Pursuit + EKF).

| Controller | Estimator | Status | Course pass | Lane changes | Tape points | Penalty equivalent (marks) | Lane RMSE (m) | Completion (s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Pure Pursuit | EKF | OK | YES | 2 | 4 | 1.333 | 0.0121 | 17.200 |
| Pure Pursuit | Markov | OK | YES | 2 | 4 | 1.333 | 0.0125 | 17.200 |
| Stanley | EKF | OK | YES | 2 | 4 | 1.333 | 0.0116 | 17.200 |
| Stanley | Markov | OK | YES | 2 | 4 | 1.333 | 0.0117 | 17.250 |
| PID | EKF | OK | YES | 2 | 4 | 1.333 | 0.0137 | 17.300 |
| PID | Markov | OK | YES | 2 | 4 | 1.333 | 0.0142 | 17.300 |


Simulation data only; no physical-robot performance is inferred.
