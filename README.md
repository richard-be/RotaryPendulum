# Build and Control a Rotary Inverted Pendulum
Group project for Robot Perception and Learning at NTU. We built a rotary inverted pendulum and compared PID, LQR, iLQR, MPC, PPO, SAC, and DQN in simulation and on the real rig. **All seven methods completed the full task on hardware at least once.** Classical controllers transferred with their simulation settings; learned policies were less consistent, and every method showed larger arm motion on hardware. The trials are illustrative, not a controlled ranking or a hardware success-rate comparison.

## Demo

<table>
<tr><th>Simulator: 15 s hanging start</th><th>Real pendulum: PPO trial</th></tr>
<tr>
<td><img src="resources/gifs/ppo.gif" width="320" alt="PPO hanging-start simulation, seed 0"></td>
<td><img src="resources/gifs/ppo_comp.gif" width="320" alt="PPO real-world trial"></td>
</tr>
</table>

## Results

One representative successful hardware run per method is shown below. Balance error is pendulum-angle RMS where the report provides it; DQN's hardware run took 1.75 s to swing up. The reported success/failure counts are included where available.

| Method | Simulation | Real hardware |
| ------ | ---------- | ------------- |
| PID | Success; pendulum RMS 0.6° | Success; 2/2 recorded runs; pendulum RMS 1.2–1.3° |
| LQR | Success; hanging-start pendulum RMS 0.37° | Success; one final recorded trial; 1.27° RMS |
| iLQR | Success; hanging-start pendulum RMS 0.37° | Success; one final recorded trial; 0.89° RMS |
| MPC | Success; hanging-start pendulum RMS 0.33° | Success; one final recorded trial; 0.74° RMS |
| PPO | Successful simulation runs | 1/3 recorded runs succeeded; successful run balanced 90% of the trial |
| SAC | Successful; 90.4% balanced fraction | Success on first attempt; 90.1% balanced fraction; pendulum RMS 1.15° |
| DQN | Nominal model: 30 s hanging run succeeded | Nominal model: 3/3 runs succeeded; final run pendulum RMS 1.44° |

These metrics come from different trial conditions and durations, so compare them as examples rather than a head-to-head ranking. The report concludes that simulation-to-hardware differences—especially motor deadband and upright-angle offset—contributed to larger arm motion and inconsistent learned-policy results. See the [full report](Report.md) for protocols, additional trials, and per-algorithm results.

## Hardware and system identification

The rig uses the course kit's stepper motor and driver, an Arduino, and encoder feedback for the pendulum and motor arm. We assembled the printed arm and pendulum, set the motor-driver current limit, and validated the encoder and motor before testing. System identification used the supplied tools; the report describes repeated free-swing and powered-motor tests to estimate and validate the rig parameters used in simulation and control.

## Course Template and License

This project was completed for Robot Perception and Learning at National Taiwan University (NTU). The course template (MIT-licensed, provided by the TAs) is not included, and running the code requires obtaining it from the course staff. See [LICENSE](LICENSE) for the license of this repository.

## What's in this repo

The repository contains our project code and artifacts, but excludes the course template provided by the TAs. The project depends on that template to run; see the [environment](environment.txt), [configuration files](configs/), [source](src/), [scripts](scripts/), [saved runs](runs/), and [resources](resources/). The template and its documentation must be obtained separately from the course staff.

## Team

- [Johannes Roser](https://github.com/JoJoRosero)
- [Ole Behre](https://github.com/OleBehre)
- [Pavel Hyzak](https://github.com/hyzakpav-dev)
- [Richard Below](https://github.com/richard-be)
- [Tomas Novotny](https://github.com/tomnovota)




