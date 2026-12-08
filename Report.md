# Homework 1 Report

## 1. Assembly

![finished rig photo](resources/photos/finished_rig.jpg)

![assembly photos](resources/photos/collage.jpg)


(a) wiring under the protoboard, (b) motor driver and Arduino on the protoboard,
(c) the base with power switch and plugs, (d) motor with the arm,
(e) motor plate with heatsink, (f) arm with bearing and pendulum.

### 1.1 Building the rig

We built the rig from the course kit and followed the wiring guide in
[`docs/hardware.md`](docs/hardware.md) exactly. One thing confused us: the lecture sketch shows a 47 µF
capacitor, but the kit came with 22 µF. Instead of just using it, we asked the TA first, and he
confirmed that 22 µF is fine.

The electronics went quite smoothly. Only setting the current limit on the motor driver (Vref)
was fiddly and took a few tries until it was at 0.45 V.

The mechanical part was much harder than we expected:

- **No room for error in the prints.** The printed parts had no play at all, so almost nothing
  fit right away and we had to sand a lot. The maker space had no file, only old sandpaper that
  was almost worn out, and a Dremel. The Dremel was mostly too strong and melted the plastic
  instead of sanding it.
- **We broke the pendulum.** While pushing the first pendulum into the bearing it broke in two.
  We printed a new one with the NT$10 coin inside. We weighed it: 14 g, exactly what the CAD
  model says.
- **We glued the bearing (bad idea).** Later the bearing was a bit loose in the arm, so we glued
  it in. Some glue went into the bearing and it did not turn freely anymore. We had to buy a new
  bearing, and print a new arm.
- **Jumper cables.** We started very early, when only jumper cables were available (the thinner
  wires were restocked later). They are too thick for the wire channel in the arm, so we taped
  them to the outside of the arm. We kept them on purpose. The plugs let us take the arm off
  quickly, which also makes the rig easy to transport. They also add a hardware safety layer: if
  the arm ever spins out of control, the plugs pull apart instead of tearing the wires out of the
  electronics.

### 1.2 First tests

- **Heartbeat and encoder test:** Both worked. Before assembly, holding the magnet and sensor together
  by hand gave inconsistent readings. Once both were built into the rig, the readings were correct.
- **Motor check:** The arm moved about +30° as expected, without problems. This also tells us the
  driver is really set to 1/32 microstepping. With any other setting the arm would have moved
  at least twice as far.
- **Hanging zero:** The encoder is very precise. When the pendulum hangs still it reads almost
  exactly 0 (see 2.1).
- **Free swing:** The pendulum swings for a long time with very little friction (damping ratio ζ ≈ 0.007, see 2.2).
- The TA hardware check was not required anymore (see TA announcement on Discord).

After all the problems with the prints, surprisingly everything worked directly, so the rig was
ready for system identification.

## 2. System Identification

We used the supplied sysid tools without changing any code. All runs were done on 2026-10-15
with `LowLevelServer.ino`. The fitted parameters are in [`configs/my_rig.json`](configs/my_rig.json)
and all recorded data is in [`runs/`](runs/).

### 2.1 Setup and measurements

- **Mass:** We weighed the full pendulum (with the NT$10 coin): 14 g. This is the same as the CAD
  value, so we kept `pendulum_total_mass_kg = 0.014`.
- **COM:** We could not measure the center of mass because the pendulum was already mounted very
  tightly. We use the CAD value of 51 mm.
- **Arm length:** Checked on the rig, it matches the expected 65 mm.
- **Free swings:** After turning off the 12 V power supply. The arm was held from above with a (microphone) clamp so it could not move.
  We released the pendulum by laying it on a box and quickly sweeping the box away, so every
  release has the same angle and no push from the hand.
- **Encoder zero:** The tare at hanging was 0.0 rad and −0.0015 rad (−0.09°) in the two holdout
  sessions, so the encoder zero is very precise.

### 2.2 Free-swing fit (training)

<video src="resources/videos/01_Train_And_Sweep.mp4" controls width="640"></video>

Video: [01_Train_And_Sweep.mp4](resources/videos/01_Train_And_Sweep.mp4)

```bash
pendulum-lab sysid --port /dev/cu.usbserial-A5069RR4 \
  --out-dir runs/sysid_train_01 --out-json configs/my_rig.json
```

Three free swings of 10 s each, released at about 55° from the same box
([`runs/sysid_train_01`](runs/sysid_train_01)). The same run also includes the powered motor sweep (see 2.4).

| Quantity | Value | Spread over 3 runs |
|---|---|---|
| Period (large amplitude) | 0.520 s | ±0.0005 s |
| Period (small amplitude) | 0.509 s | ±0.0004 s |
| Natural frequency ω_n (small amp.) | 12.34 rad/s | ±0.01 |
| Damping ratio ζ | 0.0073 | 0.0064 – 0.0086 |
| Viscous friction | 7.9e-6 N·m·s | |
| Coulomb (dry) friction | 2.7e-5 N·m | |
| Pivot inertia (from period) | 4.60e-5 kg·m² | |
| Pivot inertia (CAD) | 4.45e-5 kg·m² | |

- The inertia from the period is only **3.4 % above CAD**, so the geometry fits our pendulum well.
- Viscous + dry friction fits the decay much better than viscous only
  (envelope RMSE 0.007 rad vs 0.045 rad). So dry friction in the bearing matters.
- The period is very repeatable. The friction values change more between runs (about ±12 %).

**First attempt.** Our first quick sysid on 2026-10-14 was a bit rushed, and as expected the
result was off (period 0.563 s, inertia 21 % above CAD). So we redid the whole identification
carefully, with the arm clamped and the box release, and got the results above. Only this second
run is used.

**Conclusion.** The fit is repeatable (period within ±0.1 % over 3 runs) and the inertia is within
3.4 % of CAD, so we use these parameters (`configs/my_rig.json`) for everything that follows.

### 2.3 Validation on new data

<video src="resources/videos/02_Validation_Different_Boxes.mp4" controls width="640"></video>

Video: [02_Validation_Different_Boxes.mp4](resources/videos/02_Validation_Different_Boxes.mp4)

```bash
pendulum-lab sysid collect --port /dev/cu.usbserial-A5069RR4 --skip-motor \
  --out-dir runs/sysid_holdout_02
pendulum-lab sysid validate --in-dir runs/sysid_holdout_02 \
  --params configs/my_rig.json --out-dir runs/sysid_validation_02
```

We recorded two holdout sets that were **not** used for fitting. For the second set we dropped the
pendulum from three objects of different height, so three different start angles (about 50°,
58° and 98°).
The tool simulates each swing with the fitted parameters (no refitting) and compares the angle.

| Holdout set | Start angles | Angle RMSE run 1 / 2 / 3 (rad) |
|---|---|---|
| [`sysid_validation_01`](runs/sysid_validation_01) | ~47°, ~55°, ~88° | 0.40 / 0.33 / 0.39 |
| [`sysid_validation_02`](runs/sysid_validation_02) | ~50°, ~58°, ~98° | 0.52 / 0.39 / 0.55 |

![validation 98 degree drop](runs/sysid_validation_02/free_run_3/freeswing_compare.png)

- The **period matches very well** (541 ms real vs 540 ms sim for the 98° drop).
- The **decay does not match at large angles**: the sim loses amplitude faster than the real
  pendulum (decay 0.128/s sim vs 0.104/s real, +24 %). So the friction model is too strong for
  big swings. The friction was fitted at ~55°, so it does not transfer perfectly to ~100°.
- The RMSE over 10 s looks large, but this is mostly the amplitude difference and small phase
  drift adding up over ~19 swings. Even on the training swings the RMSE is 0.23 rad.
- We show the 98° drop because it is the hardest case (largest start angle). It shows both
  findings at once: the period still matches (−0.1 %), but the amplitude decays 24 % too fast in
  the sim. The first set has a lower mean RMSE (0.37 vs 0.49 rad) because its start angles are
  smaller.

**Conclusion.** The period matches within 0.4 % in both large drops (88° and 98°), so we keep the
fitted parameters from 2.2 without refitting. The only clear mismatch is friction at big swings:
the real pendulum keeps swinging longer than the sim predicts (24 % slower decay). This is a
sim-to-real gap: a simple friction model fitted at ~55° does not fully transfer to ~100°.

### 2.4 Motor check

<video src="resources/videos/03_Simple_Motor_Sweep.mp4" controls width="640"></video>

Video: [03_Simple_Motor_Sweep.mp4](resources/videos/03_Simple_Motor_Sweep.mp4)

```bash
pendulum-lab sysid validate-motor --port /dev/cu.usbserial-A5069RR4 \
  --out-dir runs/sysid_motor_01
```

The motor sweeps the arm to −90° and +90°. We checked by eye that the arm really reaches both
90° marks, because the step counter cannot see missed steps. To make this easier we put the rig on a
soldering pad with grid lines. We did not see or hear any rubbing or skipped motor steps.
We did this twice: inside the training
run (video 01) and once alone ([`runs/sysid_motor_01`](runs/sysid_motor_01)). Both reached ±90°.

**Conclusion.** The arm reached ±90° both times without missed steps, so we trust the step count as
the arm angle in all later experiments.

### 2.5 Driven step and chirp response

```bash
pendulum-lab sysid accel --waveform step --skip-real \
  --params configs/my_rig.json --out-dir runs/accel_step_sim
pendulum-lab sysid accel --port /dev/cu.usbserial-A5069RR4 --waveform step \
  --params configs/my_rig.json --out-dir runs/accel_step_real
```

**Default scale fails.** With the default scale of 1/3 (pulses of 16.7, 33.3 and 50 rad/s²) the
real run stopped after 1.8 s of 3.5 s, with the error `RuntimeError: Driven experiment position guard`.

<video src="resources/videos/04_Position_Guard_Fired.mp4" controls width="640"></video>

Video: [04_Position_Guard_Fired.mp4](resources/videos/04_Position_Guard_Fired.mp4)

This is not a hardware problem. The driven experiments have a 60° position guard
(`src/pendulum_lab/sysid_driven.py`, `position_limit_deg=60.0`). But the default step sequence
moves the arm further than that: our own simulation of the same command
([`runs/accel_step_sim`](runs/accel_step_sim)) reaches 1.16 rad (67°). The real arm hit the guard
at 1.045 rad (≈ 60°). So with the supplied defaults the step test cannot finish, even in theory.

**Scaled run.** We reran with `--scale 0.2` (pulses of 10, 20, 30 rad/s²). The sim predicted
40° max, so it stays under the guard. This run finished.

```bash
pendulum-lab sysid accel --port /dev/cu.usbserial-A5069RR4 --waveform step --scale 0.2 \
  --params configs/my_rig.json --out-dir runs/accel_step_real_s02
pendulum-lab sysid accel --replay runs/accel_step_real_s02/capture.npz \
  --params configs/my_rig.json --out-dir runs/accel_step_replay
```

<video src="resources/videos/05_Scaled_Motor_Test.mp4" controls width="640"></video>

Video: [05_Scaled_Motor_Test.mp4](resources/videos/05_Scaled_Motor_Test.mp4)

![step response scale 0.2](runs/accel_step_real_s02/comparison.png)

- **Pendulum:** The sim matches the real pendulum well (RMSE 0.018 rad). Timing and size of the
  swings are close; the real swings are a bit bigger.
- **Arm:** RMSE 0.128 rad. After some pulses the real arm keeps a leftover speed of
  0.14–0.28 rad/s that the sim does not have, so the arm error grows over time (at the end
  0.33 rad real vs 0.67 rad sim). This is the motor itself, not the arm flexing, because the arm
  angle comes from the step count. It is also not the command timing: the commands arrive every
  20 ms (±1 ms), and the sim replays the exact same commands. So the difference happens between
  the firmware and the motor.

**Conclusion.** The pendulum's response to the arm matches well (RMSE 0.018 rad). For the arm we
keep the sim as it is. The leftover speed is small (at most 0.28 rad/s, about
6 % of the 5 rad/s arm speed limit) and has no fixed direction, so there is no simple correction
to add to the model. In the step test nothing corrects it. The controllers in section 3 measure
the arm angle at every step and correct it.

**Chirp.**

```bash
pendulum-lab sysid accel --waveform chirp --skip-real \
  --params configs/my_rig.json --out-dir runs/accel_chirp_sim
pendulum-lab sysid accel --port /dev/cu.usbserial-A5069RR4 --waveform chirp \
  --params configs/my_rig.json --out-dir runs/accel_chirp_real
```

**The supplied chirp cannot finish.** The real run did not finish ([`runs/accel_chirp_real`](runs/accel_chirp_real)
has `"complete": false`), so we have no real data and no RMSE. Our simulation of the same command
shows why:

![chirp in simulation, default scale 0.1](runs/accel_chirp_sim/comparison.png)

The arm drifts far away from the center: up to +125° and then to −118° at the end. It passes the
60° guard after 0.9 s. The reason is the waveform. The chirp commands an acceleration that is a
sine starting at zero. The first half wave only pushes in one direction, so the arm is left with a
leftover speed and keeps drifting. The faster waves after that only add small wiggles on top.

**A smaller scale does not help.** For the step test a smaller `--scale` fixed the problem. Here
it does not, because a weaker push also gives a slower drift, but the drift is still there. We
checked this in simulation:

| Scale | Peak accel (rad/s²) | Guard (60°) reached after |
|---|---|---|
| 0.1 (default) | 10 | 0.9 s |
| 0.05 | 5 | 1.2 s |
| 0.03 | 3 | 1.8 s |
| 0.02 | 2 | 2.4 s |

So with the supplied chirp the test cannot pass the 60° guard on our rig at any scale.

**Fix: fade the chirp in and out.** We copied the script to
[`src/pendulum_lab/sysid_accel_fade.py`](src/pendulum_lab/sysid_accel_fade.py) (command
`sysid accel-fade`). Only the chirp is different: its size ramps up smoothly over the first 2 s
and back down over the last 2 s (`CHIRP_FADE_S = 2.0`). The middle 4 s are the same as before.
The supplied `sysid_accel.py` is unchanged. In simulation the arm now stays within 33°. We ran it
five times on the rig, and all five runs finished. Run 5 is the one in the video.

```bash
pendulum-lab sysid accel-fade --waveform chirp --skip-real \
  --params configs/my_rig.json --out-dir runs/chirp/accel_chirp_fade_sim
pendulum-lab sysid accel-fade --port /dev/cu.usbserial-A5069RR4 --waveform chirp \
  --params configs/my_rig.json --out-dir runs/chirp/accel_chirp_fade_real   # also _2, _3, _4, _film
```

<video src="resources/videos/08_Chirp_Fade.mp4" controls width="640"></video>

Video: [08_Chirp_Fade.mp4](resources/videos/08_Chirp_Fade.mp4) (run 5)

![faded chirp, real run 1](runs/chirp/accel_chirp_fade_real/comparison.png)

| Run | Pendulum RMSE (rad) | Arm RMSE (rad) | Arm in first 1 s | Arm at end | Real/sim swing size (2.3–4.3 s → 6.3–8.3 s) |
|---|---|---|---|---|---|
| [1](runs/chirp/accel_chirp_fade_real) | 0.068 | 0.34 | 0.1° | −45° | 1.14 → 1.48 |
| [2](runs/chirp/accel_chirp_fade_real_2) | 0.068 | 0.15 | 0.1° | −27° | 1.18 → 1.48 |
| [3](runs/chirp/accel_chirp_fade_real_3) | 0.069 | 0.45 | 0.1° | −56° | 1.14 → 1.50 |
| [4](runs/chirp/accel_chirp_fade_real_4) | 0.045 | 0.45 | 0.1° | −56° | 1.12 → 1.33 |
| [5 (video)](runs/chirp/accel_chirp_fade_real_film) | 0.042 | 0.27 | 0.1° | −40° | 1.12 → 1.32 |

- **Pendulum:** The timing matches in every run. After about 4 s the pendulum swings at about
  2 Hz (period 0.49 s, real and sim), even though the command goes up to 5.5 Hz. The sweep passes
  the pendulum's natural frequency, and the pendulum keeps ringing at it. This confirms the period
  from the free-swing fit (2.2). The real swings are bigger, and the gap grows over the run
  (1.1–1.2× early, 1.3–1.5× late): the real pendulum rings down more slowly than the sim. The
  step test showed the same thing.
- **Arm: small commands do nothing.** In all five runs the arm does not move for the first
  ~1.1 s (at most 0.1°, one microstep), while the sim moves it by 0.15 rad. In this part the
  command is at most 1.2 rad/s². The arm only starts moving once the command reaches about
  1.7–2 rad/s². The firmware passes the command straight to the stepper library
  (`moveByAcceleration`) with no minimum, so we think the library does not start the motor from
  standstill at such small accelerations. We did not prove this, but the video shows the arm
  standing still at the start, so the motor really does not move. The step test could not show it,
  because its smallest pulse was 16.7 rad/s². The missed first push leaves the real arm lower than
  the sim for the rest of the run, which gives most of the arm RMSE. After that, the arm wiggles
  have the same shape in real and sim.
- **Arm drift:** The arm still drifts slowly and ends at −27° to −56°. Runs 3 and 4 came within
  4° of the 60° guard.

**Conclusion.** With the fade the chirp gives real data. It confirms the pendulum's natural
frequency, but the sim underestimates the swing size at higher frequencies. It also shows a
deadband that the sim does not have: acceleration commands below about 1.5 rad/s² do not move the
arm from standstill. This could matter for the balancing controllers in section 3, which send
small commands near the top.

### 2.6 Motor envelope and coupling

```bash
pendulum-lab sysid motor-envelope --port /dev/cu.usbserial-A5069RR4 \
  --speeds 1.5 --accels 25 --cycles 2 --out-dir runs/envelope_01
pendulum-lab sysid motor-envelope --port /dev/cu.usbserial-A5069RR4 \
  --out-dir runs/envelope_ladder
pendulum-lab sysid fit-coupling runs/envelope_ladder \
  --params configs/my_rig.json --output runs/coupling_ladder.json
```

First we did one small trial (1.5 rad/s, 25 rad/s², [`runs/envelope_01`](runs/envelope_01), video 06). Then we
ran the default ladder: speeds 1.5, 2.5, 3.5 rad/s, each at 25 and 50 rad/s².

<video src="resources/videos/07_Ladder.mp4" controls width="640"></video>

Video: [07_Ladder.mp4](resources/videos/07_Ladder.mp4) (single trial: [06_2_Degree_Sweep.mp4](resources/videos/06_2_Degree_Sweep.mp4))

| Speed (rad/s) | Accel (rad/s²) | Passed | Measured peak speed (rad/s) | Max arm angle (rad) |
|---|---|---|---|---|
| 1.5 | 25 | yes | 2.46 | 0.23 |
| 1.5 | 50 | yes | 3.00 | 0.20 |
| 2.5 | 25 | yes | 3.20 | 0.41 |
| 2.5 | 50 | yes | 4.14 | 0.35 |
| 3.5 | 25 | yes | 4.52 | 0.79 |
| 3.5 | 50 | yes | 5.03 | 0.53 |

- All 6 trials passed. The arm returned to center each time, with no skipped steps visible.
- The measured peak speed is always higher than the target speed, so the speed loop overshoots.
- The fastest trial that passed was 3.5 rad/s and 50 rad/s². 50 rad/s² is also the acceleration
  cap of all our controllers, so the motor was tested up to the highest acceleration they can ask
  for.

Coupling fit ([`runs/coupling_ladder.json`](runs/coupling_ladder.json)):

| | Value |
|---|---|
| Tangential coupling | −1.013 |
| Sim coupling gain | 1.004 |
| R² (both directions) | 0.81 |
| R² (positive / negative accel only) | 0.26 / 0.63 |

- A sim coupling gain of 1.004 means the simulator's arm→pendulum coupling is almost exactly
  right for our rig.
- The tangential term is stable for different smoothing windows (−0.97 to −1.02). The
  centrifugal term is not (0.70 to 1.29), so we do not trust it much.
- The fit is only a check. It does not change the parameter file or the simulator.

We also tried some faster trials (up to 5 rad/s) and a fit with a 62 mm arm length (the joint
position in `model.urdf`). They did not show anything new, so we do not use them. They are kept
as `runs/unused_*`.

**Conclusion.** The motor handled every tested combination up to 3.5 rad/s and 50 rad/s², and the
sim's arm→pendulum coupling matches our rig within 0.4 % (gain 1.004). So we keep the simulator's
motor and coupling model unchanged.

### 2.7 Limitations

From our own measurements:

- COM is taken from CAD, because the pendulum was mounted too tightly to measure it.
- Friction is fitted at ~55° and is too strong for big swings (~100°). It also changes ±12 %
  between runs.
- In the step test the real arm sometimes keeps a leftover speed of 0.14–0.28 rad/s after a
  pulse. The cause is between firmware and motor; the sim does not model it.
- Acceleration commands below about 1.5 rad/s² do not move the arm from standstill (chirp, 2.5).
  The sim does not model this.
- The real pendulum swings 1.1–1.5× bigger than the sim when the arm shakes it at higher
  frequencies (chirp, 2.5).

From the supplied tools and rig design:

- The tools do not identify motor torque or delay. The sim uses a fixed 10 ms delay
  (`transport_delay_s` in `src/pendulum_lab/environment.py`), but we did not measure it on our rig.
- There is no arm encoder. The arm angle comes from the step count, so missed steps can only be
  checked by eye (we did this with the grid pad, see 2.4).
- The default step test does not work with the supplied 60° guard; we used `--scale 0.2`.
- The supplied chirp does not work with the 60° guard at any scale; we used a faded copy
  (`sysid accel-fade`).

Overall the model gets the important part right for control: the period and inertia (within
3.4 % of CAD) and the arm→pendulum coupling (gain 1.004). The weak points are the friction at large
angles and the motor's exact motion, so we expect some sim-to-real differences there.

## 3. Algorithms

**Metrics used below.** Peak arm excursion is the largest absolute arm angle
from center during the complete run, including swing-up:

$$
\phi_{\max}=\max_k|\phi_k|.
$$

It measures how close the arm comes to the ±100° travel limits. It is not the
peak-to-peak range between the most negative and most positive positions.

RMS means **root mean square**. For $N$ samples of a quantity $z$,

$$
z_{\mathrm{RMS}}=\sqrt{\frac{1}{N}\sum_{k=1}^{N}z_k^2}.
$$

Squaring prevents positive and negative values from canceling. Arm and pendulum
RMS measure typical deviations from their zero targets; acceleration RMS measures
command magnitude. RMS retains the quantity's units: degrees for the angle
tables and rad/s² for acceleration. For example, alternating between +1° and
−1° gives 1° RMS, although the mean angle is zero. The evaluation window is
stated with each table; peak excursion always covers the complete run.

### 3.1 Swing-up (classical controllers)

**Idea.** The balancing controllers are designed for motion near upright. To
reach that region from hanging, we move the arm to add energy to the pendulum.
The direction of the push changes with the pendulum's motion, like pumping a
swing. As the pendulum approaches the target energy, the pumping becomes weaker;
above the target, it removes energy.

With $\theta=0$ upright, we estimate pendulum energy relative to upright at rest:

$$
E=\frac12J\dot\theta^2+mg\ell(\cos\theta-1).
$$

Here the first term represents the kinetic energy of the pendulum, while the second term represents the potential energy relative to the upright position. At rest, $E=-2mg\ell$ hanging and $E=0$ upright. Reaching $E=0$ alone does not
mean the pendulum is balanced: the same energy can occur while it moves through
other angles. The balancing controller must therefore take over near the top.

**Pumping direction.** From the nonlinear model presented in the assignment slides, the input's
contribution to the energy derivative is

$$
\left.\dot E\right|_u
=J\dot\theta\left(\frac{c}{J}\cos\theta\,u\right)
=c\cos\theta\,\dot\theta\,u.
$$

Since $c=mr\ell>0$, choosing $u$ with the sign of
$\cos\theta\dot\theta$ adds energy. Reversing that sign removes it. Friction
and the centrifugal term also affect energy, so this direction rule is not a
guarantee of monotonic energy change for the complete system.

**Implementation.** A small positive energy margin $\varepsilon$ raises the
target above the ideal upright energy to help offset losses. We normalize the
missing energy by the hanging-to-upright energy difference:

$$
E_{\mathrm{target}}=\varepsilon\,2mg\ell,\qquad
e_E=\frac{E_{\mathrm{target}}-E}{2mg\ell}.
$$

The pumping and arm-centering commands are

$$
\begin{aligned}
d&=\operatorname{sgn}(\cos\theta\dot\theta),\\
u_{\mathrm{pump}}&=\operatorname{clip}(k_Ee_Ed,-P,P),\\
u&=\operatorname{clip}
\left(u_{\mathrm{pump}}-k_c\phi-k_v\dot\phi,-50,50\right).
\end{aligned}
$$

Here $k_E$ converts normalized energy error into acceleration, $P$ limits the
pumping contribution, and $k_c,k_v$ pull the arm toward center and damp its
motion. Far from the target, pumping saturates; close to it, its magnitude falls
with energy error. When $e_E<0$, its direction reverses to remove excess energy.
The centering terms are added after the pumping limit, so the total command can
exceed $P$ but remains within ±50 rad/s². The returned action is $u/50$.

At exactly hanging and stationary, the direction signal vanishes. The
implementation supplies an initial kick to start motion; the small-motion
fallback conditions and gain choices are given in each algorithm section.
The energy law brings the pendulum toward the balancing region, while the
handover rule decides whether to attempt capture. Arm centering reduces drift
but does not enforce a stopping-distance constraint at the travel limit.

**Handover and fallback.** During swing-up, control passes to the balancing
algorithm when the pendulum is within 20° of upright and moving toward it
($\theta\dot\theta<0$). Once balancing is active, it remains selected while
$|\theta|<45^\circ$. If a disturbance takes the pendulum outside this chosen
operating region ($|\theta|\ge45^\circ$), the swing-up logic automatically takes
over to bring it back toward upright, where the handover condition is checked
again. The separate entry and release thresholds provide hysteresis and prevent
rapid switching near the capture angle. These are the default thresholds for
the implemented PID, LQR and iLQR controllers; the iLQR startup exception is
described in Section 3.4. The release threshold is an empirical fallback setting;
the hardware guards remain active in both modes.

![Swing-up energy, total acceleration and handover](resources/plots/swingup_energy.png)

*Figure P1.* First 2.5 s of the [LQR hanging simulation](runs/lqr/nominal_hanging).
Energy error is derived from the true pendulum state, using the 3% target margin.
The orange trace is the total issued acceleration, including pumping and arm
centering during swing-up. The green marker shows the logged switch to balancing;
red dashed lines mark command and arm-travel limits. The pendulum angle is
displayed continuously through hanging (180° ≡ −180°), with upright at both
ends of the angle axis. Other figures break angle curves at ±180° wrap crossings.

### 3.2 PID

**Controller.** Near upright we use

$$u = -\left(k_p\,\theta + k_i \int \theta\,dt + k_d\,\dot\theta\right) + \left(k_a\,\varphi + k_{ad}\,\dot\varphi\right)$$

where $\theta$ is the pendulum angle (0 = upright) and $\varphi$ the arm angle. The output $u$ is an arm
acceleration, clipped to ±50 rad/s². The **pendulum terms** $(k_p, k_i, k_d)$ balance the pendulum. The **arm terms**
$(k_a, k_{ad})$ are needed because balancing alone lets the arm drift into the 100° limit. Their
sign looks wrong but is right: to bring the arm back to the center, the controller first has to tilt the
pendulum toward the center.

**Starting values from our model.** Around upright the pendulum follows $\ddot\theta = a\,\theta + b\,u$ with

- $a = m g d / J \approx 152\ \mathrm{s^{-2}}$, which is exactly $\omega_n^2$ from our free-swing fit (2.2),
- $b = m r d / J \approx 1.01$, which matches the coupling gain of 1.004 we measured (2.6).

With the PD part this becomes $\ddot\theta + b\,k_d\,\dot\theta + (b\,k_p - a)\,\theta = 0$, a spring-damper. So:

- $k_p > a/b \approx 151$. Below this, the controller pushes back less than gravity pulls the
  pendulum over, and it falls.
- For a chosen speed $\omega$ and damping $\zeta$: $k_p = (\omega^2 + a)/b$ and $k_d = 2\zeta\omega/b$.

We started with $\omega = 15$ rad/s (a bit faster than the pendulum's own 12.3 rad/s) and $\zeta = 1$ (no
overshoot). That gives $k_p \approx 373$ and $k_d \approx 30$. The arm loop has no simple formula, so we picked
$k_a = k_{ad} = 10$ by hand in simulation.

**Random search.** Then we ran a random search around these values: 100 random candidates plus
our starting values. We drew $\omega$ from 13–20 rad/s and $\zeta$ from 0.7–1.2 and turned them into $k_p$ and $k_d$
with the formulas above, so every candidate beats gravity. $k_a$ and $k_{ad}$ were drawn from 3–20. Each
candidate ran from 20 random upright starts (15 s each). The ranking is: success rate first, then
the arm RMS over the last 10 s, then the pendulum RMS. We only score the last 10 s so that a fall
at the start, which the swing-up has to catch, does not decide the ranking. The winner was then
tested on 20 new starts it had never seen and on the hanging start.

```bash
python -m pendulum_lab.algorithms.pid --out-dir runs/pid/pid_tuned
python -m pendulum_lab.algorithms.pid --integral --out-dir runs/pid/pid_tuned_integral
```

| Gains | $k_p$ | $k_d$ | $k_i$ | $k_a$ | $k_{ad}$ |
|---|---|---|---|---|---|
| Starting values | 373 | 30 | 0 | 10 | 10 |
| Search winner (used) | 538 | 39.1 | 0 | 18.9 | 16.7 |

The winner corresponds to $\omega \approx 19.8$ rad/s and $\zeta \approx 1.0$. All poles of the full linear system
(pendulum and arm) are stable: −6.2 ± 13.9j, −9.0 and −1.4. Our starting values came 17th of 101.

**Results in simulation** (RMS over the last 10 s):

| Run | Success | Arm RMS | Pendulum RMS |
|---|---|---|---|
| Starting values, upright (20 starts) | 20/20 | 2.3° | 0.7° |
| Winner, upright (20 starts) | 20/20 | 1.6° | 0.8° |
| Winner, upright, new starts (20) | 20/20 | 1.7° | 0.8° |
| Winner, hanging start | 1/1 | 1.4° | 0.6° |

**Swing-up.** PID uses the same swing-up and handover as LQR, iLQR and MPC (settings in 3.3).
From hanging it reaches the top after about 2.2 s and PID then holds it. During the swing-up the
arm swings up to 50°. The closest call is an upright start at 14.8°: the pendulum falls, the
swing-up catches it, and the arm reaches 99.8°, just under the 100° limit.

![PID hanging start: pendulum angle, arm angle and command](resources/plots/pid_hanging_trace.png)

**Command magnitude.** During the swing-up the command briefly hits the 50 rad/s² cap (3 steps
around 0.3 s). Once PID balances (last 10 s), it stays around 7.6 rad/s² RMS with peaks of
23 rad/s², so about half of the cap, and it never saturates. The command is quite jittery even though the pendulum barely moves. Most
of this comes from $k_d$: the velocity from the encoder is coarse (one encoder step over the 8 ms
window is about 0.19 rad/s), and $k_d = 39$ turns that into steps of about 7 rad/s².

**Integral.** We ran the same search with $k_i$ between 100 and 2000 (the loop stays stable while
$k_i < k_d\,(b\,k_p - a) \approx 6000$). No candidate with $k_i > 0$ beat $k_i = 0$. The best one ($k_i \approx 270$) had
16° arm RMS instead of 1.6°, and only 9 of 100 kept the 20/20 success rate. This makes sense: the
upright position is exactly $\theta = 0$, so there is no steady error for the integral to remove. It only
adds a slow push that the arm then has to undo. So we use $k_i = 0$. The integral code is still there,
clamped at 0.2 rad·s as anti-windup, but switched off.

**Saturation.** The output is clipped at 50 rad/s². With $k_p = 538$ this happens from about 5° of
tilt. During steady balancing it never saturates (0 % of the last 10 s in the hanging run). In the
hanging run it saturates only during the swing-up.

**Real pendulum.** We ran the same gains on the rig with `pendulum-lab hardware --algorithm pid
--params configs/my_rig.json --config configs/pid_tuned.json --duration 15`.

<table>
<tr><th>Simulator</th><th>Real pendulum (Hardware 1)</th></tr>
<tr>
<td><img src="resources/gifs/pid_hanging_sim.gif" width="320" alt="PID hanging start in simulation"></td>
<td><video src="resources/videos/algorithms/PID_1.mp4" controls width="320"></video></td>
</tr>
</table>

| Run | Result | Arm RMS | Pendulum RMS | Max arm |
|---|---|---|---|---|
| Simulation, hanging start | success | 1.4° | 0.6° | 50° |
| Hardware 1 ([`pid_hardware_1`](runs/pid/pid_hardware_1), [video](resources/videos/algorithms/PID_1.mp4)) | success | 24.8° | 1.3° | 54° |
| Hardware 2 ([`pid_hardware_2`](runs/pid/pid_hardware_2), [video](resources/videos/algorithms/PID_2.mp4)) | success | 26.0° | 1.2° | 48° |

RMS is over the last 10 s of the 15 s run, like in simulation. Both runs succeeded: the pendulum is
balanced for 88 % of the run, with a longest stretch of 13.2 s. The swing-up is faster than in
simulation, 1.8 s instead of 2.2 s. This fits 2.5: the real pendulum swings bigger than the sim when
the arm shakes it. The pendulum stays almost as close to upright as in simulation (1.2–1.3° vs
0.6° RMS). The command is about twice as big: 13–14 rad/s² RMS in the last 10 s with peaks up to
46 rad/s², but it never saturates while balancing.

Two earlier trials used an older PID-only swing-up: one succeeded
([`pid_hardware_film_1`](runs/pid/old_swingup/pid_hardware_film_1)), one was stopped by a missed
command deadline ([`pid_hardware_film`](runs/pid/old_swingup/pid_hardware_film)).

**Arm offset.** The arm RMS looks bad (25° vs 1.4°), but the arm does not drift. It sits almost
still at about +25° (standard deviation 2–3°), while the pendulum angle sits at +0.9°. So the real
pendulum balances about 0.9° away from our measured zero. To hold it there, the pendulum loop needs
a push of $k_p \cdot 0.9^\circ$, and the arm loop cancels this only when the arm is at
$(k_p/k_a) \cdot 0.9^\circ \approx 28.5 \cdot 0.9^\circ \approx 25^\circ$. We measured a ratio of
28–29. LQR on the rig shows the same offset (0.7° and 18°), so it comes from the rig's zero, not
from PID. Correcting the zero by 0.9° should remove it.

### 3.3 LQR

**Controller design and configuration**

Implementation: [`lqr.py`](src/pendulum_lab/algorithms/lqr.py).

*Model.* We use the identified parameters from [`configs/my_rig.json`](configs/my_rig.json). The state is

$$
x=\begin{bmatrix}\phi&\theta&\dot\phi&\dot\theta\end{bmatrix}^{\mathsf T},
\qquad u=\ddot\phi,
$$

where $\phi$ is the arm angle and $\theta$ the pendulum angle, zero upright.
The target is $x=0$: pendulum upright, arm centered and both at rest. The input
is arm acceleration in rad/s², not motor torque. In the implemented coordinates,

$$
\ddot\theta=
\frac{c}{J}\cos\theta\,u
+\frac{D}{J}\sin\theta\cos\theta\,\dot\phi^2
+\frac{mg\ell}{J}\sin\theta
-\frac{b_\theta}{J}\dot\theta,
\qquad c=mr\ell.
$$

Here $J$ is the pendulum inertia about the pivot, $\ell$ its center-of-mass
distance and $r$ the arm length. $D$ describes the centrifugal contribution.
The positive input coupling matches the MuJoCo dynamics and the controller.

*Linearization.* Near upright, $\sin\theta\approx\theta$ and
$\cos\theta\approx1$. The remaining nonlinear term is
$h=(D/J)\theta\dot\phi^2$. At stationary upright,

$$
h_* = 0,\qquad
\left.\frac{\partial h}{\partial\theta}\right|_*
=\left.\frac{D}{J}\dot\phi^2\right|_*=0,\qquad
\left.\frac{\partial h}{\partial\dot\phi}\right|_*
=\left.\frac{2D}{J}\theta\dot\phi\right|_*=0.
$$

It therefore has no first-order contribution. The linear model is

$$
\dot x=Ax+Bu,\qquad
A=\begin{bmatrix}
0&0&1&0\\
0&0&0&1\\
0&0&0&0\\
0&mg\ell/J&0&-b_\theta/J
\end{bmatrix},\qquad
B=\begin{bmatrix}0\\0\\1\\c/J\end{bmatrix}.
$$

With our identified parameters, $mg\ell/J\approx152.3\ \mathrm{s}^{-2}$,
$c/J\approx1.009$ and $b_\theta/J\approx0.172\ \mathrm{s}^{-1}$.
These matrices are fixed at the stationary equilibrium; they are not a
linearization valid at every pendulum angle.

*Feedback.* LQR minimizes the continuous-time quadratic cost

$$
\mathcal J=\int_0^\infty\left(x^{\mathsf T}Qx+Ru^2\right)\,dt.
$$

We solve the continuous algebraic Riccati equation once during initialization:

$$
A^{\mathsf T}P+PA-PBR^{-1}B^{\mathsf T}P+Q=0,
\qquad K=R^{-1}B^{\mathsf T}P.
$$

Each control tick then only needs $u=-Kx$. Because this $u$ is physical
acceleration, the returned action is $\operatorname{clip}(u/50,-1,1)$.
Clipping limits the command to ±50 rad/s²; it does not preserve the ideal
unconstrained LQR solution when the requested acceleration exceeds that limit.

*Choice of weights.* We began with $Q=I$ and $R=0.02$ as a simple starting
point. These values were not derived from the rig's limits. We then proposed
five alternatives by changing the penalties on arm position, pendulum angle,
velocities and input. The aim was to keep the pendulum balanced while reducing
arm movement, because balance alone can still let the arm approach its travel
limit. The candidate values were chosen manually and compared in simulation.

We tested all six settings on the same upright starts, seeds 0, 1 and 2,
for 15 s each on 2026-10-26. All **18/18** runs met the full-task criterion.
Seed 1 reaches about 91.5° in every setting. Peak excursion
includes startup and any swing-up recovery. The state weights follow
$[\phi,\theta,\dot\phi,\dot\theta]$.

| Diagonal of Q | R | Peak arm, seed 0 | Peak arm, seed 1 | Peak arm, seed 2 | Success |
|---|---:|---:|---:|---:|---:|
| [1,1,1,1], original | 0.02 | 24.1° | 91.5° | 16.5° | 3/3 |
| [20,60,1,2], selected | 0.05 | 24.1° | 91.5° | 15.6° | 3/3 |
| [4,100,1,2] | 0.10 | 24.1° | 91.5° | 22.3° | 3/3 |
| [4,100,1,2] | 1.00 | 27.5° | 91.5° | 33.3° | 3/3 |
| [4,100,1,2] | 0.02 | 24.1° | 91.5° | 17.3° | 3/3 |
| [10,100,2,4] | 0.10 | 24.1° | 91.5° | 18.7° | 3/3 |

The selected weights tie several candidates on seeds 0 and 1 and give the
smallest excursion on seed 2. Their whole-run saturation fractions are 0.0%,
1.9% and 0.3% respectively. We retain them as a tested compromise; this small
comparison does not establish globally optimal weights. The large common
excursion on seed 1 also shows that changing balance weights alone does not
resolve every startup transient.

[All 18 runs and their effective weights](runs/lqr)
are saved with individual traces under `weights_*`.

The selected $Q/R=[400,1200,20,40]$, compared with the original $[50,50,50,50]$,
puts more emphasis on arm and pendulum angle errors relative to acceleration
cost. The pendulum-angle weight is three times the arm-angle weight, while the
arm penalty still discourages drift. The velocity penalties discourage motion.
Larger $R$ makes acceleration more costly when $Q$ is held fixed. These weights
multiply quantities with different units, so numerical sizes alone do not
describe their influence. Multiplying both $Q$ and $R$ by the same factor leaves
the LQR gain unchanged.

For the selected weights,

$$
K\approx\begin{bmatrix}-20.0&539.2&-11.09&43.76\end{bmatrix}.
$$

For the continuous linear closed loop $\dot x=(A-BK)x$, asymptotic stability
requires every eigenvalue of $A-BK$ to have a strictly negative real part:

$$
\operatorname{Re}\lambda_i(A-BK)<0\quad\text{for every }i.
$$

The poles are approximately $-15.84$, $-9.78$ and $-3.81\pm2.26j$, so this
criterion is met. Small perturbations decay in the ideal linear model.
This check does not prove stability with saturation, sampling or actuator delay;
their effects are evaluated in the full simulator and on the rig.

*Swing-up settings and handover.* We use the energy law in Section 3.1 with
pumping limit $P=30\ \mathrm{rad/s^2}$, margin $\varepsilon=0.03$, and centering
gains $k_c=10$, $k_v=4$. The code multiplies normalized energy error by 10 and
then by the 30 rad/s² pumping limit, equivalent to $k_E=300$ in the shared law.
These are the settings used for the current simulation and hardware tests.
When $|\cos\theta\dot\theta|<0.05$, the code selects a positive fallback
direction. This starts a stationary pendulum but also applies to small direction
signals away from hanging.

LQR uses the PID-derived approach rule: enter balancing when $|\theta|<20^\circ$
and $\theta\dot\theta<0$; return to swing-up when $|\theta|\ge45^\circ$.
The entry condition attempts capture before the pendulum crosses the top, while
the wider release angle avoids switching back during every small excursion.
The release threshold is a fallback choice, not a claim that the linear model
is accurate to 45°. This approach condition also applies after reset.

The current entry condition checks neither acceleration feasibility nor the
arm's remaining braking distance, which matters in the failed hardware catches.

**Simulation results**

*Saved nominal checks.* On 2026-10-26 we reran upright and exact-hanging
starts with the identified rig, seed 0 and 15 s duration. RMS covers the final
500 samples (10 s at 50 Hz); maximum arm excursion covers the complete run.

| Start / saved run | Result | Arm RMS | Pendulum RMS | Acceleration RMS | Max arm |
|---|---|---:|---:|---:|---:|
| [Upright](runs/lqr/nominal_upright) | Success | 1.80° | 0.39° | 7.08 rad/s² | 24.1° |
| [Hanging](runs/lqr/nominal_hanging) | Success | 1.76° | 0.37° | 6.67 rad/s² | 50.5° |

Neither run saturated during the final 10 s. The hanging run sustained balance
for 12.78 s. These checks establish nominal behavior, not robustness over
unseen plants or external perturbations.

![LQR nominal upright and hanging trajectories](resources/plots/lqr_nominal_traces.png)

*Figure P3.* Complete [upright](runs/lqr/nominal_upright)
and [hanging](runs/lqr/nominal_hanging) seed-0
trajectories. Both columns use the full pendulum-angle range: even the upright
reset initially falls before capture, so its full-task success includes recovery
by the swing-up logic. Green dotted lines mark balancing-mode entry; the faint
gray window is the final 10 s used for RMS. Red dashed lines show limits.

**Hardware results**

*Final recorded trial.* The video below matches
[`lqr_hardware_2`](runs/lqr/lqr_hardware_2). Its
[summary](runs/lqr/lqr_hardware_2/summary.json) reports a successful 15 s
trial with 13.20 s of continuous balance. RMS values below were calculated from
its saved trace over seconds 5–15; maximum arm excursion covers the whole run.

| Run | Result | Arm RMS | Pendulum RMS | Acceleration RMS | Max arm |
|---|---|---:|---:|---:|---:|
| [`lqr_hardware_2`](runs/lqr/lqr_hardware_2) | Success | 18.5° | 1.27° | 26.1 rad/s² | 51.2° |

Commands saturated in 6.2% of samples during seconds 5–15. The pendulum remained
close to upright, but arm motion and command activity were larger than in the
nominal simulation. This single illustrative trial does not establish a hardware
success rate.

<table>
<tr><th>Simulator: 15 s hanging start</th><th>Real pendulum: final LQR trial</th></tr>
<tr>
<td><img src="resources/gifs/lqr_hanging_sim.gif" width="320" alt="LQR hanging-start simulation, seed 0"></td>
<td><video src="resources/videos/algorithms/LQR_2.mp4" controls width="320"></video></td>
</tr>
</table>

Simulation: [GIF](resources/gifs/lqr_hanging_sim.gif),
[matching saved trace](runs/lqr/nominal_hanging).

Video: [LQR_2.mp4](resources/videos/algorithms/LQR_2.mp4)
(run [`lqr_hardware_2`](runs/lqr/lqr_hardware_2)).

![LQR simulation and hardware comparison](resources/plots/lqr_sim_real.png)

*Figure P7.* The [15 s hanging simulation](runs/lqr/nominal_hanging)
and [final hardware trial](runs/lqr/lqr_hardware_2) use the same plotting
layout and scales as Figure P6. The right column resolves steady balance:
hardware has larger arm offset, pendulum error and command activity. Simulation
states are ground truth; hardware states are measured feedback.

**Failures and observations**

*Representative capture failure.* The saved run
[`lqr_hardware_capture_failure`](runs/lqr/lqr_hardware_capture_failure) adds a failure case to the
successful final demonstration. It stopped after about 2.22 s with
“Non-finite feedback”; the arm had reached 96.4°. During capture, the controller
requested acceleration above the ±50 rad/s² command limit while the arm was
moving toward its travel boundary. A travel fault is consistent with this trace,
but the exact firmware fault bits were not saved. Firmware sends a NaN angle
after any latched safety fault, so this error alone does not establish a sensor
or numerical failure.

![LQR successful and failed hardware captures](resources/plots/lqr_capture_failure.png)

*Figure P4.* First 3 s of the [final successful trial](runs/lqr/lqr_hardware_2)
beside the [representative failure](runs/lqr/lqr_hardware_capture_failure). The failure
trace ends at its last valid sample around 2.22 s; the shaded area contains no
extrapolated data. Dashed lines show arm-travel, planner-speed and command limits.
Only the clipped issued command is plotted. Missing fault bits prevent identifying
the exact fault trigger.

*Conclusion.* The fixed LQR gain balances the rig after a successful catch.
The present limitation is a fringe case of excessive arm travel during swing-up.

**Evidence and reproducibility**

The selected weights are $Q=\operatorname{diag}(20,60,1,2)$ and $R=0.05$,
with state order $[\phi,\theta,\dot\phi,\dot\theta]$ and physical arm
acceleration as input. These are the controller defaults.
From the repository root with the project environment active, use the MuJoCo
command-line tool to run the hanging-start check and record a GIF:

```bash
mjpython -m pendulum_lab.cli sim --algorithm lqr \
  --params configs/my_rig.json --start hanging --seed 0 \
  --duration 15 --gif --output runs/lqr/recheck_hanging
```

Use a fresh output directory for each run. Replace `--start hanging` with
`--start upright` for the corresponding local-start check. The report GIF
uses the saved nominal hanging trajectory; hardware evidence comes from the
separately linked physical trials.

### 3.4 iLQR

**Controller design and configuration**

Implementation: [`ilqr.py`](src/pendulum_lab/algorithms/ilqr.py), using the same [identified rig parameters](configs/my_rig.json) as LQR.

*Controller.* iLQR repeatedly improves a finite control sequence using the
nonlinear model from Section 3.3. Unlike LQR, it rebuilds the linear approximation
along the predicted trajectory. We use it in a receding-horizon loop: measure the
state, optimize, apply the first input, then shift the remaining inputs to start
the next solve. Swing-up uses the energy law in Section 3.1; its settings and
handover choices are given below.

*Prediction and cost.* The prediction uses explicit Euler integration at
$\Delta t=0.02\ \mathrm{s}$:

$$
x_{t+1}=f(x_t,u_t)=x_t+\Delta t\,f_c(x_t,u_t).
$$

For the cost, define
$e_t=[\phi_t,\operatorname{wrap}(\theta_t),\dot\phi_t,\dot\theta_t]^{\mathsf T}$.
Only the pendulum angle is wrapped: arm travel is physically limited and is
penalized relative to the centered position. We minimize

$$
\mathcal J=\Delta t\sum_{t=0}^{T-1}
\left(e_t^{\mathsf T}Qe_t+Ru_t^2\right)
+e_T^{\mathsf T}Q_fe_T.
$$

The terminal cost has no $\Delta t$ factor. It penalizes leaving a large error
at the end of the prediction horizon. We use a wrapped quadratic pendulum cost,
matching LQR near upright. Its derivative is discontinuous at ±π; the balancing
controller is intended to operate near the top.

*Linearization along the trajectory.* Start from the same nonlinear
pendulum acceleration $F=\ddot\theta$ as in Section 3.3, without the small-angle
approximation. At nominal state/input $(\bar x_t,\bar u_t)$, write
$v_t=\dot{\bar\phi}_t$. Only the last dynamics row needs new derivatives:

$$
\begin{aligned}
a_{\theta,t}
&=\left.\frac{\partial F}{\partial\theta}\right|_t
=\frac{-c\bar u_t\sin\bar\theta_t
+D v_t^2\cos(2\bar\theta_t)+mg\ell\cos\bar\theta_t}{J},\\
a_{v,t}
&=\left.\frac{\partial F}{\partial\dot\phi}\right|_t
=\frac{2D v_t\sin\bar\theta_t\cos\bar\theta_t}{J},\\
b_{u,t}
&=\left.\frac{\partial F}{\partial u}\right|_t
=\frac{c\cos\bar\theta_t}{J}.
\end{aligned}
$$

The damping derivative remains $\partial F/\partial\dot\theta=-b_\theta/J$,
and $F$ is independent of arm position. Differentiating the Euler step gives

$$
A_t=\frac{\partial f}{\partial x}
=\begin{bmatrix}
1&0&\Delta t&0\\
0&1&0&\Delta t\\
0&0&1&0\\
0&\Delta t\,a_{\theta,t}&\Delta t\,a_{v,t}&1-\Delta t\,b_\theta/J
\end{bmatrix},\qquad
B_t=\frac{\partial f}{\partial u}
=\begin{bmatrix}0\\0\\\Delta t\\\Delta t\,b_{u,t}\end{bmatrix}.
$$

At stationary upright, these reduce to $A_t=I+\Delta t A$ and $B_t=\Delta t B$
using the continuous matrices derived for LQR. Away from that point, $A_t$
depends on both state and nominal input, while $B_t$ depends on pendulum angle.
We evaluate these derivatives at every predicted time step and rebuild them
after each accepted trajectory update. NumPy evaluates the time-step arrays
together; the backward recursion remains sequential.

*Backward pass and gains.* Instead of solving LQR's stationary Riccati
equation once, we propagate a local quadratic value approximation backward
from the horizon. The terminal cost gives $V_x=2Q_fe_T$ and $V_{xx}=2Q_f$.
The stage-cost derivatives use the same quadratic form as LQR, with the
$\Delta t$ factor. For the input-dependent terms,

$$
\begin{aligned}
Q_u&=2\Delta t R\bar u_t+B_t^{\mathsf T}V_x,\\
Q_{uu}&=2\Delta t R+B_t^{\mathsf T}V_{xx}B_t,\\
Q_{ux}&=B_t^{\mathsf T}V_{xx}A_t.
\end{aligned}
$$

The value derivatives on the right describe step $t+1$. These $Q$ subscripts
denote local cost derivatives, not the state weight matrix. Minimizing the local
quadratic with respect to the input correction gives
$0=Q_u+Q_{uu}\delta u+Q_{ux}\delta x$. With regularization, this becomes

$$
k_t=-(Q_{uu}+\lambda)^{-1}Q_u,\qquad
K_t=-(Q_{uu}+\lambda)^{-1}Q_{ux}.
$$

The feedforward term $k_t$ improves the nominal input; $K_t$ corrects deviations
from the nominal state. Since there is one input, the gain calculation is scalar
division. Substituting this local policy updates $V_x,V_{xx}$ for the preceding
time step. We use first-order dynamics derivatives here, rather than the
second-order dynamics expansion of full DDP.

*Forward update.* The nonlinear rollout then tries

$$
u'_t=\operatorname{clip}
\left(\bar u_t+k_t+K_t(x'_t-\bar x_t),-50,50\right),\qquad
x'_{t+1}=f(x'_t,u'_t).
$$

Pendulum-angle differences are wrapped here too. A candidate replaces the nominal
plan only if its nonlinear rollout has a lower finite cost. We use the full
correction without an $\alpha$ line search. If an update fails, regularization
is increased; the last accepted plan remains available.

*Horizon and runtime.* One control cycle lasts 20 ms at 50 Hz. We chose a
10 ms optimizer budget by reserving the other 10 ms for feedback and command
communication. This split was our design allocation, not a measured claim that
communication always takes exactly 10 ms. The complete loop must still fit
within 20 ms.

On 2026-10-26 we measured 200 cold-start and 200 shifted warm-start optimizer
calls per horizon using the current selected Q, R and Qf. The original 10-step horizon was fast, while 20 steps sometimes consumed
the complete optimizer allowance. We selected 15 steps, corresponding to 0.30 s,
to extend prediction while retaining headroom within the 10 ms allocation.

| Steps | Prediction horizon | Cold median | Warm median | Warm p95 |
|---:|---:|---:|---:|---:|
| 10 | 0.20 s | 0.55 ms | 0.55 ms | 0.56 ms |
| 15, selected | 0.30 s | 1.18 ms | 0.80 ms | 0.84 ms |
| 20 | 0.40 s | 2.46 ms | 10.24 ms | 10.48 ms |
| 30 | 0.60 s | 8.54 ms | 10.21 ms | 10.82 ms |

[Raw timings and input states](runs/ilqr/horizon_benchmark)
are saved for all 1,600 measured calls, with five warm-up calls per mode/horizon.
Cold states use RNG seed 2026; warm states replay 200 observations from an
upright LQR seed-2 simulation. These are local optimizer timings, excluding
serial communication and rendering. Longer
horizons reaching the budget did not necessarily converge. The optimizer checks
the timer between iterations, so 10 ms is a soft budget, not a strict deadline.
It also stops when an accepted cost improvement is at most 0.01. Initial
regularization is $10^{-6}$.

*Choice of weights.* We compared **three settings on six matched 20 s cases**
(18 simulations). All use Q = diag(20,60,1,2), horizon 15 and the same swing-up
settings. The cases are upright seeds 6–9 and perturbed-hanging seeds 10–11.
The perturbations and exact initial states are saved with each run.

All 18 runs met the full-task criterion. RMS values below average the individual
runs' final-ten-second RMS values; they compare iLQR weights, not different
algorithms. [The 18 traces](runs/ilqr) are named
`finalists_<setting>_<start>_<seed>`.

| Setting | R | Qf | Success | Arm RMS | Pendulum RMS | Acceleration RMS |
|---|---:|---|---|---:|---:|---:|
| LQR starting weights in iLQR | 0.05 | Q | 6/6 | 1.73° | 0.371° | 5.85 rad/s² |
| Selected | 0.10 | Q | 6/6 | 2.45° | 0.354° | 4.51 rad/s² |
| Smaller terminal penalty | 0.05 | 0.5Q | 6/6 | 2.69° | 0.352° | 4.71 rad/s² |

Increasing R from 0.05 to 0.10 reduced acceleration RMS by **22.9%**,
with more arm motion and a slightly smaller pendulum error. The smaller terminal
penalty gave similar pendulum error but more arm motion and command activity
than the selected setting. We therefore retain

$$
Q=Q_f=\operatorname{diag}(20,60,1,2),\qquad R=0.10.
$$

Using Qf = Q does not make stage and terminal costs equally strong: each stage
has the extra time-step multiplier. This is a tested choice at the selected
horizon, not a terminal stability guarantee.

*Swing-up settings and handover.* For the energy law in Section 3.1, we kept
the LQR settings: $P=30\ \mathrm{rad/s^2}$, $k_E=300$,
$\varepsilon=0.03$, $k_c=10$ and $k_v=4$, including its small-direction
fallback. Keeping these fixed during weight tuning separated balancing-cost
changes from changes to the approach trajectory. Later catches use the same
20° approach condition and 45° release threshold as LQR.

The implementation also includes a startup exception: on the first control call,
$|\theta|<20^\circ$ and $|\dot\theta|<1\ \mathrm{rad/s}$ allow balancing
immediately, even if the pendulum moves away from upright. This avoids an
unnecessary initial fall caused by mode selection; it is separate from the
weight improvement. On entry from swing-up, we clear the old input plan because
it no longer describes the current approach. Subsequent balancing calls shift
the accepted plan as described above.

**Simulation results**

*Saved verification subset.* The selected weights passed **six further 20 s
runs**: upright seeds 14–16, exact-hanging seed 0 and perturbed-hanging seeds
20–21. They also passed **two 60 s runs**, upright seed 18 and perturbed-hanging
seed 20.

The [saved verification and long-run traces](runs/ilqr)
show maximum arm excursion 65.6°. Across these eight runs, median balancing
`act()` time was 0.80 ms and maximum 11.84 ms, with no calls above 20 ms.
The alternative half-terminal-cost candidate had one 21.63 ms call in its
upright-seed-9 comparison run. The optimizer budget is soft, and successful
simulation episodes do not establish real-time hardware timing: these runs were
not paced in wall time and exclude serial communication.

*Saved nominal checks.* On 2026-10-26 we reran upright and exact-hanging
starts with the identified rig, seed 0 and 15 s duration. RMS covers the final
500 samples (10 s at 50 Hz); maximum arm excursion covers the complete run.

| Start / saved run | Result | Arm RMS | Pendulum RMS | Acceleration RMS | Max arm |
|---|---|---:|---:|---:|---:|
| [Upright](runs/ilqr/nominal_upright) | Success | 3.48° | 0.33° | 4.22 rad/s² | 50.0° |
| [Hanging](runs/ilqr/nominal_hanging) | Success | 2.24° | 0.37° | 4.41 rad/s² | 50.5° |

The upright run met the balance criterion throughout; the hanging run sustained
balance for 12.78 s. Neither saturated during the final 10 s. The upright startup
rules differ between LQR and iLQR, so that comparison does not isolate the
optimizers alone.

**Hardware results**

*Final recorded trial.* The video below matches
[`ilqr_hardware_1`](runs/ilqr/ilqr_hardware_1). Its
[summary](runs/ilqr/ilqr_hardware_1/summary.json) reports a successful 15 s
trial with 13.18 s of continuous balance. RMS values below were calculated from
its saved trace over seconds 5–15; maximum arm excursion covers the whole run.

| Run | Result | Arm RMS | Pendulum RMS | Acceleration RMS | Max arm |
|---|---|---:|---:|---:|---:|
| [`ilqr_hardware_1`](runs/ilqr/ilqr_hardware_1) | Success | 28.9° | 0.89° | 10.1 rad/s² | 52.1° |

No commands saturated during seconds 5–15. Compared with the final recorded LQR
trial, this run used less acceleration and allowed more arm motion. These were
separate trials, so the comparison does not establish that iLQR captures more
reliably.

<table>
<tr><th>Simulator: 15 s hanging start</th><th>Real pendulum: final iLQR trial</th></tr>
<tr>
<td><img src="resources/gifs/ilqr_hanging_sim.gif" width="320" alt="iLQR hanging-start simulation, seed 0"></td>
<td><video src="resources/videos/algorithms/iLQR_1.mp4" controls width="320"></video></td>
</tr>
</table>

Simulation: [GIF](resources/gifs/ilqr_hanging_sim.gif),
[matching saved trace](runs/ilqr/nominal_hanging).

Video: [iLQR_1.mp4](resources/videos/algorithms/iLQR_1.mp4)
(run [`ilqr_hardware_1`](runs/ilqr/ilqr_hardware_1)).

![iLQR simulation and hardware comparison](resources/plots/ilqr_sim_real.png)

*Figure P6.* The [15 s hanging simulation](runs/ilqr/nominal_hanging)
and [final hardware trial](runs/ilqr/ilqr_hardware_1), overlaid on common
axes. The right column zooms into the final-ten-second window and uses a ±5°
pendulum-error range. Hardware allows substantially more arm motion; these are
separate runs, without time-warping or amplitude normalization.

**Failures and observations**

*Limitations and conclusion.* The internal prediction omits dry friction,
actuator delay and the planner speed limit, although these are present in the
full test simulator. Inputs are clipped during rollout, but the backward pass
does not solve a constrained problem, and arm travel is penalized rather than
enforced inside the optimizer. The supplied guards remain necessary.

iLQR produced successful simulation and hardware balance with lower command
activity at the selected weights. The cost was more arm motion and substantially
more computation than fixed-gain LQR. The current evidence supports it as a
working alternative, while model mismatch, capture reliability and worst-case
timing still limit stronger conclusions.

**Evidence and reproducibility**

The selected weights are $Q=Q_f=\operatorname{diag}(20,60,1,2)$ and
$R=0.10$, with state order $[\phi,\theta,\dot\phi,\dot\theta]$ and physical
arm acceleration as input. The controller defaults use these weights, a
15-step horizon (0.30 s), a 10 ms optimizer budget, initial regularization
$10^{-6}$ and cost-improvement tolerance 0.01

From the repository root with the project environment active, use the MuJoCo
command-line tool to run the selected controller and record a GIF:

```bash
mjpython -m pendulum_lab.cli sim --algorithm ilqr \
  --params configs/my_rig.json --start hanging --seed 0 \
  --duration 15 --gif --output runs/ilqr/recheck_hanging
```

Use a fresh output directory for each run. Replace `--start hanging` with
`--start upright` for the corresponding local-start check. The report GIF
uses the saved nominal hanging trajectory; the paired video and hardware
metrics use the separately linked physical trial.

### 3.5 MPC

#### Controller design and configuration

Implementation: [`mpc.py`](src/pendulum_lab/algorithms/mpc.py). MPC replans
at every 20 ms control tick and, like LQR and iLQR, uses the separate
energy-based swing-up from Section 3.1. It has no learned parameters.

*Prediction model.* The state and input are the same as in Section 3.3,

$$
x=\begin{bmatrix}\phi&\theta&\dot\phi&\dot\theta\end{bmatrix}^{\mathsf T},
\qquad u=\ddot\phi,
$$

and the predicted pendulum acceleration is the nonlinear model without the
small-angle approximation,

$$
\ddot\theta=
\frac{c\cos\theta\,u+D\sin\theta\cos\theta\,\dot\phi^2
+mg\ell\sin\theta-b_\theta\dot\theta}{J},
\qquad c=mr\ell,\quad D=J-m\ell^2.
$$

The MPC integrates it with explicit Euler at the control period,

$$
x_{t+1}=x_t+\Delta t\,f_c(x_t,u_t),\qquad \Delta t=0.02\ \mathrm{s}.
$$

All physical constants ($m$, $\ell$, $J$, $b_\theta$) are read from
[`configs/my_rig.json`](configs/my_rig.json) at start-up.

The prediction deliberately omits three effects that are present in the plant:
the 10 ms transport delay, the planner speed limit and dry friction. The
controller compensates for the delay only indirectly, through the reduced
internal acceleration limit described below.

*Cost.* The stage cost uses the wrapped pendulum angle; the arm angle is not
wrapped because arm travel is physically limited and is penalized relative to
the centered position,

$$
\mathcal J=\Delta t\sum_{t=0}^{T-1}
\left(\phi_t^2q_\phi+\operatorname{wrap}(\theta_t)^2q_\theta
+\dot\phi_t^2q_{\dot\phi}+\dot\theta_t^2q_{\dot\theta}+Ru_t^2\right)
+x_T^{\mathsf T}Q_fx_T+P_{\mathrm{soft}},
$$

with $Q=\operatorname{diag}(20,75,1,2)$, $Q_f=\operatorname{diag}(30,110,2,4)$
and $R=0.08$. The terminal term has no $\Delta t$ factor, so with
$Q_f\approx1.5Q$ one unit of terminal error costs 73–100 times as much as one
stage sample. The end of the 0.24 s horizon is therefore priced like 1.5–2 s of
tracking error and dominates the 12-step stage sum: a strong terminal bias, but
not a terminal constraint, and it gives no stability guarantee.

Soft barrier terms penalize predicted violations of the hardware envelope,

$$
P_{\mathrm{soft}}=2000\sum_t\left[
\max(|\phi_t|-100^\circ,0)^2+\max(|\dot\phi_t|-5\ \mathrm{rad/s},0)^2\right].
$$

*Limits.* The optimizer works with physical acceleration in a narrower range
than the interface allows, $|u|\le25\ \mathrm{rad/s^2}$ instead of 50. The
reason was model mismatch: with the full ±50 range the optimizer's plans were
too aggressive for the simulator's 10 ms transport delay, so we limited the
input. The cap is a design choice rather than a measured result. The applied command then passes a hard one-step
rule that is independent of the
optimizer: if the arm is within 5° of the ±100° travel limit and still moving
outward, or already at 5 rad/s and the command would accelerate it further, the
command is replaced by full braking at 25 rad/s².

*Solver.* Each tick warm-starts the plan from the previous tick, shifts it by
one sample and runs two sequential-quadratic (iLQR-style) iterations: roll out
the plan through the nonlinear model, linearize along the rollout, run a
backward Riccati-style pass to obtain feedforward and feedback terms, and try
step sizes $\alpha\in\{1,\tfrac12,\tfrac14\}$. A candidate is accepted only if
its nonlinear rollout has a strictly lower finite cost; inputs are clipped to
±25 rad/s² inside the rollout. The input curvature is floored at $10^{-6}$
instead of using a regularisation schedule, and the 5 ms wall-clock budget is
checked between iterations, so a tick can finish with fewer than two
iterations. Only the first acceleration of the accepted plan is applied; the
rest is kept as the next warm start. On handover from swing-up the plan is
discarded, because it describes the wrong operating region.

*Handover.* Swing-up, energy target, pumping limit and hysteresis are identical
to LQR and iLQR (Section 3.1: $P=30\ \mathrm{rad/s^2}$, $k_E=300$,
$\varepsilon=0.03$, $k_c=10$, $k_v=4$; enter balancing when $|\theta|<20^\circ$
and $\theta\dot\theta<0$, release when $|\theta|\ge45^\circ$). MPC adds the same
startup exception as iLQR: on the first control call, $|\theta|<20^\circ$ and
$|\dot\theta|<1\ \mathrm{rad/s}$ select balancing even if the pendulum moves
away from upright.

| Setting | Value |
|---|---|
| Horizon $T$ | 12 steps (0.24 s) |
| Optimizer iterations | 2 per tick |
| Optimizer budget | 5 ms |
| Internal acceleration limit | 25 rad/s² (interface ±50) |
| Stage weights $Q$ | diag(20, 75, 1, 2) |
| Terminal weights $Q_f$ | diag(30, 110, 2, 4) |
| Input weight $R$ | 0.08 |
| Arm envelope / speed (soft) | 100° / 5 rad/s |
| Swing-up | $P=30$, $k_E=300$, $\varepsilon=0.03$, $k_c=10$, $k_v=4$ |

*Choice of weights.* The weights are the LQR values with a slightly larger
pendulum weight and a larger input penalty. We did not run a weight sweep for
MPC, so these are a hand-tuned starting point carried over from a tested
controller, not a tuned optimum. This is the main difference from LQR and iLQR,
where we compared several settings on matched starts.

#### Simulation results

<table>
<tr><th>Upright</th><th>Hanging</th></tr>
<tr>
<td><img src="runs/mpc/mpc_success_upright/episode_000.gif" width="320" alt="MPC upright-start simulation, seed 0"></td>
<td><img src="runs/mpc/mpc_success_hanging/episode_000.gif" width="320" alt="MPC hanging-start simulation, seed 0"></td>
</tr>
</table>

Both runs use the identified rig, same seed and a 20 s duration, so they are longer
than the 15 s required by the full-task criterion. RMS covers the final 500
samples (10 s at 50 Hz); maximum arm excursion covers the complete run.

| Start / saved run | Result | Arm RMS | Pendulum RMS | Acceleration RMS | Max arm | Balanced fraction | Longest balance |
|---|---|---:|---:|---:|---:|---:|---:|
| [Upright](runs/mpc/mpc_success_upright) | Success | 3.18° | 0.33° | 5.72 rad/s² | 58.9° | 97.6% | 19.38 s |
| [Hanging](runs/mpc/mpc_success_hanging) | Success | 1.98° | 0.33° | 5.15 rad/s² | 50.5° | 88.9% | 17.78 s |

- In the **hanging** run the energy swing-up hands over to MPC at about 2.2 s
  and the pendulum stays inside the ±15° window for the remaining 17.78 s. The
  command reaches the 50 rad/s² interface limit during swing-up only; in the
  last 10 s it peaks at 16.0 rad/s² and never reaches the internal 25 rad/s²
  limit.
- In the **upright** run the reset is a random tilt of up to ±17°, and seed 0
  starts at −8.6° with −0.65 rad/s. MPC takes over on the first tick, but the
  pendulum falls, the mode releases just after 0.3 s when $|\theta|$ passes
  45°, and the swing-up recaptures it at about 0.6 s. The 58.9° peak arm
  excursion happens during this initial recovery; in the last 10 s the arm
  stays within 7.6° of center and the pendulum within 0.9° of upright.
- In both runs the largest acceleration in the final 10 s is 19.8 rad/s²
  (upright) and 16.0 rad/s² (hanging), so no sample saturates the internal
  25 rad/s² cap. The cap is reached only in the first 2.3 s of each run, during
  swing-up and handover. The command is nevertheless jittery
  (mean $|u|$ 4.1–4.6 rad/s²) while the pendulum moves by less than a degree,
  because the plan is rebuilt from scratch every tick with a very short horizon.

![MPC nominal upright and hanging trajectories](resources/plots/mpc_nominal_traces.png)

*Figure P8.* Complete [upright](runs/mpc/mpc_success_upright) and
[hanging](runs/mpc/mpc_success_hanging) seed-0 trajectories, 20 s each. Green
dotted lines mark the switch to balancing, the faint gray window is the final
10 s used for the RMS values, and the red dashed lines show the arm-travel and
command limits. Angle curves are broken at ±180° wrap crossings.

*Computation time.* We timed 1,000 controller calls by replaying the state
sequence of the hanging run through `act()`: 890 were balancing calls and 110
swing-up calls. On the development machine balancing calls took a median of 0.58 ms, a 95th percentile of
0.79 ms and a maximum of 2.08 ms; swing-up calls took about 0.01 ms because
they only evaluate the energy law. This leaves most of the 5 ms budget and most
of the 20 ms tick unused. Longer horizons or more iterations were not needed at
this horizon, but the timing is not a worst-case bound: a tick where the first
iteration overruns the budget returns the shifted warm-start plan unchanged.

#### Hardware results

The successful trial is [`runs/mpc/hw_002`](runs/mpc/hw_002), with the default configuration (`"config": null` in
[`run.json`](runs/mpc/hw_002/run.json)), the identified parameters. RMS covers seconds 5–15, like the PID, LQR and iLQR hardware
tables, and the states are encoder and step-count feedback rather than ground
truth. The run finished with `stop_reason: duration`, without a deadline
exception or a safety fault, and the arm speed stayed below 4.98 rad/s.

| Run | Result | Arm RMS | Pendulum RMS | Acceleration RMS | Max arm | Balanced fraction | Longest balance |
|---|---|---:|---:|---:|---:|---:|---:|
| [`mpc/hw_002`](runs/mpc/hw_002) | Success | 16.6° | 0.74° | 13.3 rad/s² | 52.3° | 85.1% | 12.76 s |

The run swings up in about 2.3 s, captures the pendulum and never loses it. In
the last 10 s the pendulum stays within 1.8° of upright and 1.12 rad/s, so the
full-task criteria hold with a wide margin. The command averages 10.9 rad/s²
in magnitude and reaches the internal 25 rad/s² cap in 8.0% of the samples; it
stays below the 50 rad/s² interface limit after swing-up. Earlier trials are
summarised in the next subsection.

<table>
<tr><th>Simulator: 20 s hanging start</th><th>Real pendulum: hw_002</th></tr>
<tr>
<td><img src="runs/mpc/mpc_success_hanging/episode_000.gif" width="320" alt="MPC hanging-start simulation, seed 0"></td>
<td><video src="resources/videos/algorithms/MPC_final_task.mp4" controls width="320"></video></td>
</tr>
</table>

Simulation: [GIF](runs/mpc/mpc_success_hanging/episode_000.gif),
[matching saved trace](runs/mpc/mpc_success_hanging).

Video: [MPC_final_task.mp4](resources/videos/algorithms/MPC_final_task.mp4)
(run [`mpc/hw_002`](runs/mpc/hw_002)).

*Simulation-to-real differences.* The pendulum stays close to upright in both
(0.74° vs 0.33° RMS), but the arm moves much more (16.6° vs 1.98°) and the
command is 2.6 times larger (13.3 vs 5.15 rad/s² RMS).

- **Arm offset, not drift.** The arm sits at a mean of −16.0° with a standard
  deviation of 4.3°, while the pendulum sits at −0.28°. This is the same
  standing-offset pattern as for PID (0.9° and 25°) and LQR (0.7° and 18°):
  without integral action, the controller can only hold a slightly biased
  upright angle by keeping the arm away from center. The offset is nearly
  constant over the last 10 s, so the arm is not drifting. In the same window
  the simulation has the arm at −0.5° and the pendulum at 0.0°, so the offset
  is not inherent to the controller.
- **The internal limit is active.** The controller requests its own ±25 rad/s²
  cap in 8.0% of the balanced samples, with a mean $|u|$ of 10.9 rad/s². In
  simulation the command never exceeds 16.0 rad/s² in the same window. The
  larger command is consistent with the standing offset, the unmodeled deadband
  and delay from Section 2.5, and the encoder velocity quantisation (one step
  over 8 ms is about 0.19 rad/s), none of which the prediction model contains.
- **No gross timing problem.** The successful run finished its 750 ticks
  without a deadline exception, so the controller did not overrun the 20 ms loop
  by more than the 40 ms tolerance the runner allows. Without logged per-tick
  timing we cannot say how much of the loop the optimizer used on the rig.

![MPC simulation and hardware comparison](resources/plots/mpc_sim_real.png)

*Figure P9.* First 15 s of the [hanging
simulation](runs/mpc/mpc_success_hanging) and the [successful hardware
trial](runs/mpc/hw_002) on the same axes. The right column zooms into
seconds 5–15, where both are balancing, and uses a ±5° pendulum range. Angle
curves are broken at ±180° wrap crossings. The simulation lasts 20 s and is
truncated at 15 s to match the hardware run. Simulation states are ground
truth; hardware states are measured feedback.

#### Failures and observations

*Other trials.* Besides the run above, one
earlier trial met the full-task criterion
([`mpc_hardware_3`](runs/mpc/mpc_hardware_3): 12.54 s of balance
but 24.6° arm RMS and 2.0° pendulum RMS); we report `hw_002` because we captured it in the video. The other four failed:

- [`mpc_hardware_7`](runs/mpc/mpc_hardware_7) and
  [`mpc_hardware_8`](runs/mpc/mpc_hardware_8) (2026-10-25) ran the full 15 s but
  briefly lost the pendulum inside the last 10 s. It fell to hanging and was
  swung back up within 0.4–0.5 s, so they fail the strict criterion although
  each balanced about 91% of the last 10 s. The controller was already at its
  ±25 rad/s² cap when the pendulum escaped; near upright the gravity term is
  about $152\,\theta\ \mathrm{s^{-2}}$, so 25 rad/s² offsets only
  $|\theta|\lesssim9.4^\circ$, and beyond that the arm cannot catch it.
- On 2026-11-05 one attempt was aborted by hand at start-up before the first
  sample ([`mpc/hw_local_01`](runs/mpc/hw_local_01)), and one stopped after
  0.6 s with `Non-finite feedback` ([`mpc/hw_001`](runs/mpc/hw_001)), the
  error the runner raises when the firmware sends NaN after a latched safety
  fault (the arm was at 53°).

We did not change the controller between these attempts and the successful run.
Raising the internal limit from 25 to 50 rad/s², which is what LQR and iLQR use,
is the obvious next experiment.

*Limitations.*

- The prediction omits the transport delay, the planner speed limit, dry
  friction and the low-acceleration deadband measured in Section 2.5, so the
  plan is systematically optimistic about how fast the arm responds.
- Arm travel and arm speed are soft penalties inside the optimization and a
  one-step rule outside it; neither is a hard constraint over the horizon. The
  hardware safety limits remain necessary.
- The 25 rad/s² internal cap is a tuning choice that trades robustness against
  model mismatch. It is conservative compared with LQR and iLQR, which use the
  full ±50 rad/s² range.
- The terminal cost is not scaled by $\Delta t$ and there is no terminal
  constraint, so the finite-horizon problem has no recursive-feasibility or
  stability guarantee.
- The weights were not swept, so we cannot say how much of the hardware arm
  motion and command activity is caused by the weights and how much by the
  model mismatch.

*Conclusion.* MPC balances both simulation starts and the successful hardware
trial. In simulation it uses less command than LQR (5.15 vs 6.67 rad/s² RMS on
the hanging start) at the cost of more arm motion (1.98° vs 1.76°). On hardware
it keeps the pendulum within 0.74° RMS, compared with 1.2–1.3° for PID and LQR,
with less arm motion (16.6° vs 18.5–26.0°) and command activity of 13.3 rad/s²,
similar to PID (13–14) and below LQR (26.1). These were separate trials, so this
is not a controlled comparison. The remaining risk is the internal 25 rad/s²
cap: it is active in 8% of the samples of the successful run, and two earlier
trials briefly lost the pendulum. The main practical lesson is that a
short-horizon MPC with a conservative acceleration cap is sensitive to exactly
the plant effects we could not model.

### 3.6 PPO

Implementation: [`ppo.py`](src/pendulum_lab/algorithms/ppo.py), using [identified rig parameters](configs/my_rig.json) for training. Implementation uses Stable-Baselines3’s MlpPolicy.

*Controller*

PPO's MlpPolicy receives a 24-value observation formed by stacking four frames.
It outputs a continuous action that is bounded to the normalized range
$[-1, 1]$, corresponding to arm accelerations in $[-50, 50]$ rad/s$^2$.
With deterministic inference enabled, Stable-Baselines3 uses the distribution
mean, clipped to the action bounds, as the action.

**Training setup and configuration**

*Choice of hyperparameters*

Learning Rate: At default learning rate 0.0003, performance frequently decreased. To stabilize learning, we decreased the learning rate until this behaviour was no longer observed.

![PPO training: episode rewards](resources/plots/ppo_rewards.png)

Reward: To speed up training and train policies that perform well in reality, we tuned the training rewards. At default settings, the model achieved high reward while still failing most of the runs in simulation. Occasional full rotations of the pendulum were the most common cause of failed runs. Thus, we increased the general velocity penalty and added a the stillness bonus. Additionally, we enabled terminate on swing-loop setting but started counting after 2 seconds to not interfere with the normal swing-up. The following table shows the rewards and penalties used.

| Name | Default Value | PPO Value | Reason
|------|-----|-------|-------|
| k_pen_vel | 0.001 | 0.003 | Higher Penalty for full Loops after Swingup
| stillness bonus | 0.0 | 0.8 | Encourage stable Balance for Sim2Real
| upright overspeed penalty | 0.0 | 0.4 | Higher Penalty for full Loops after Swingup
| exponential motor position | - | 0.3 | More risk informed loss landscape
| small action penalty | - | 10 | Discourage unrecognized actions

The given implementation includes a quadratic motor position loss. As the model had more difficulties balancing than staying inside the allowed boundary, we changed this to a exponential of the square. This results in near zero loss in a large interval in the center, with higher loss at the boundaries.

$L(\theta_{motor}) = w_{\theta_{motor}} * (exp(\theta_{motor}^2) - 1)$

In the chirp test, we recognized that small acceleration commands were not registered by the motor.
Thus, a fixed penalty for small non-zero actions was added, as this behaviour is not modeled in the simulation and the model will not learn it without penalization.

$L(u) = w_{u_{small}} * 1_{[\epsilon_0,\epsilon_{u}]}(|u|)$

Training starts from the hanging position, so each episode is intended to teach
the policy to swing up and then balance. 

*Domain Randomization*
After policies perform well in simulation, we use them to control the real pendulum arm.
However, as the simulation is not perfect, they are not able to achieve success.
To close this gap in performance, we add domain randomization.
This is intended to account for modelling errors by exposing the policy to
plausible variations during training, rather than assuming that the simulator
perfectly matches reality. Whether this improves transfer depends on which
effects are varied and whether their ranges cover meaningful differences
between simulation and hardware.

We create 24 different environments with parameters drawn from a normal distribution centered around the values we got from the system identification.
The following values are randomized:
| Parameter | Configured standard deviation |
|---|---:|
| Mass | 0.05 |
| Centre of Mass Position | 0.05 |
| Moment of Inertia | 0.10 |
| Viscous Friction | 0.10 |
| Coulomb Friction | 0.10 |
| Motor Tracking Gain | 0.20 (absolute) |

The physical-parameter spreads are percentages of their nominal values, not
fractions such as 0.03 meaning 3%. Thus, these particular physical variations
were very narrow. This matters when interpreting the result: the experiment
does not establish that domain randomization in general cannot improve
transfer, only that the tested setup did not improve our hardware performance.

*Training Effort*
As the environment is not overly complex, models generally achieve high episodic rewards between 1 and 2 million global steps.
Continued training improves simulation reward but not real robot performance.

*Final Checkpoint*
Against our expectations, domain randomization did not help in improving performance on the real pendulum.
Thus, the final model was trained with zero parameter spreads and after 1e6 global steps we set the learning rate from 0.0003 to 0.00005 for more stable learning and continued to train for 1.5e6 global steps.

**Simulation results**

The current model was evaluated for 15 episodes of 15 s each from the hanging
start in the zero-spread simulation:

| Start | Result | Longest Balance | Balanced Fraction | Max arm angle |
|---|---|---:|---:|---:|
| Hanging | 15/15 successes | 13.6 s | 0.9 | 40.4° |

The episode-to-episode standard deviations were effectively zero (for
example, 3.6e-15 s for longest balance). With zero parameter spreads, a fixed
hanging reset and deterministic policy actions, these episodes repeat
essentially the same simulated trajectory. They show repeatability under this
nominal setup, but should not be interpreted as 15 independent tests of
robustness.

**Hardware results**

Out of three recorded 15 s PPO runs, one completed successfully. RMS
values below cover seconds 5–15, and maximum arm angle covers the complete run.

| Run | Result| Longest Balance | Balanced Fraction | Max arm angle|
|---|---:|---:|---:|---:|
| [`ppo_hardware`](runs/ppo_hardware) | Arm Guard Fail | 0.9s | 0.33 | 99.5° |
| [`ppo_hardware_1`](runs/ppo_hardware_1) | Balance Fail | 2.8 s | 0.47 | 89.7° |
| [`ppo_hardware_2`](runs/ppo_hardware_2) | Success | 13.5 s | 0.90 | 50.7° |

It can be seen that real pendulum performance is worse, out of three runs only 1 succeeded.
Additionally, the maximum arm angle was larger than in simulation and lead to failure in once case.
However, the swing-up seen in the successful trial is faster than the one we used for classical control algorithms, which leads to a higher balanced fraction.

<table>
<tr><th>Simulator: 15 s hanging start</th><th>Real pendulum: final PPO trial</th></tr>
<tr>
<td><img src="resources/gifs/ppo.gif" width="320" alt="PPO hanging-start simulation, seed 0"></td>
<td><video src="resources/videos/algorithms/ppo_comp_720.mp4" controls width="320"></video></td>
</tr>
</table>

Simulation: [GIF](resources/gifs/ppo.gif).

Video: [ppo_comp_720.mp4](resources/videos/algorithms/ppo_comp_720.mp4)
(run [`runs/ppo_hardware_2`](runs/ppo_hardware_2)).

![PPO sim to real comparison](resources/plots/ppo_comparison.png)


**Failures and observations**

The main limitation is the sim-to-real gap. The
policy completed all 15 nominal simulation episodes, but only one of three 15 s
hardware trials succeeded. The inconsistent outcomes show that
simulation success does not yet transfer reliably.

Additionally, the learned policy often produced large, rapidly changing actions. This may increase actuator effort and be undesirable on hardware. Future work could look at the effect of changing the penalty on consecutive action changes and, separately, action magnitude, while checking that control performance is preserved.

Domain randomization did not improve the observed hardware results, so the
final checkpoint used zero parameter spreads. The tested physical spreads
were very small percentages, however, and the experiments do not identify
which hardware-model differences caused failure.

**Evidence and Reproducibility**

The final checkpoint is in [final ppo model](runs\ppo\train\no_rand_action_10\policy.zip). Training logs,
simulation runs and hardware runs are in [`runs/ppo/`](runs/ppo/). The full
list of installed packages is in [`environment.txt`](environment.txt). From
the repository root, the final model was trained with the following bash commands, where the second one produces the final model:

```bash
pendulum-lab train --algorithm ppo --params configs/my_rig.json --config configs/ppo_old.json --exp-motor-pos-loss --start hanging --seed 0 --output runs/ppo/train/basic_1e6 --total_steps 1000000
```

```bash
pendulum-lab train --algorithm ppo --params configs/my_rig.json --config configs/ppo.json --exp-motor-pos-loss --start hanging --seed 0 --output runs/ppo/train/no_rand_action_10 --from-weight basic_1e6 --total-steps 1500000
```

**Conclusion**

PPO can balance the real pendulum, but is not yet reliable. Future evaluation
should use broader, physically justified variations, multiple training seeds
and more hardware trials; domain randomization should be tested as a method,
not assumed to solve the sim-to-real gap.

### 3.7 SAC

Implementation: [`sac.py`](src/pendulum_lab/algorithms/sac.py), built on
Stable-Baselines3 2.9 with the `MlpPolicy`.

#### Controller design and configuration

*Algorithm.* SAC is an off-policy, maximum-entropy actor–critic method. A
squashed-Gaussian actor draws $u\sim\mathcal N(\mu_\theta(s),\sigma_\theta^2)$
and maps it to $a=\tanh u\in[-1,1]$, which is exactly the bounded scalar action
this assignment uses. Two Q-critics are trained on the clipped double-Q target
$\min_j Q_{\bar\phi_j}(s',\tilde a')-\alpha\log\pi_\theta(\tilde a'\mid s')$,
and the temperature $\alpha$ is tuned automatically towards a target entropy of
$-1$ (one action dimension). Because every transition is kept in a replay
buffer, one sample supports many gradient steps.

*Controller.* `Controller` is deliberately minimal: it loads the checkpoint on
CPU, forces PyTorch to a single thread, switches the policy to evaluation mode,
and runs one warm-up forward pass in `__init__`. `reset()` is a no-op and
`act()` is a single deterministic `predict` clipped to $[-1,1]$. The single
thread removes the OpenMP wake-up jitter that caused the early `Command
deadline missed` failures; the warm-up hides the first-call latency.

The policy consumes the same 24-dimensional observation (four 6-value frames,
oldest to newest) and writes the same normalized acceleration as the other
algorithms, so the contract in Section 2 and the guards are unchanged.

*Inference cost.* 3,000 timed `act()` calls on CPU with the final checkpoint:
median 0.102 ms, mean 0.118 ms, p95 0.196 ms, p99 0.341 ms, maximum 0.891 ms.
That is faster than iLQR's 0.80 ms
median (Section 3.4). For SAC the computation cost sits in training, not in
control.

#### Training setup and configuration

*Environment.* Training and evaluation use the same environment,
`make_env(params, duration=15, start=...)`, with nothing switched off: the
firmware observation model (12-bit AS5600, 8 ms velocity window, 4 ms snapshot
staleness), the 10 ms transport delay with queued acceleration commands, the
5 rad/s planner speed limit, the ±100° arm guard and the shared reward in
`plant/reward.py`. The reward per tick is

$$
\begin{aligned}
r ={}& 15 + 5\cdot\mathbb 1[|\theta|\le15^\circ,\ |\dot\theta|\le2\ \mathrm{rad/s}]
+5\,e^{-\theta^2/0.3^2}e^{-\dot\phi^2} \\
&- \bigl(\theta^2+0.001\dot\theta^2+0.5\phi^2+0.005\dot\phi^2+0.2a^2\bigr)
- 0.02\,e^{-\theta^2/0.5236^2}\max(|\dot\theta|-2,0)^2,
\end{aligned}
$$

with $-100$ added if the arm guard trips (all angles in rad). The theoretical
ceiling is about $25$ per tick — 15 alive, 5 upright, 5 stillness — i.e.
≈18,750 per full 15 s episode.

*What changed.* Three decisions differ from the earlier failed runs:

- **Train from scratch, from hanging only.** The earlier runs used `--start
  mixed` (half upright, half hanging). The final run trains purely from the
  exact-hanging reset, which is the start used by the graded full task, so the
  swing-up is learned rather than diluted.
- **One clean configuration.** All hyperparameters live in
  [`configs/sac_final.json`](configs/sac_final.json); there is no
  randomization schedule and no fine-tune stage.

| Hyperparameter | Value |
|---|---|
| Environment steps | 600,000 |
| Learning rate | $3\cdot10^{-4}$ |
| Replay buffer | $10^6$ |
| Batch size | 256 |
| Discount $\gamma$ | 0.99 |
| Soft-update $\tau$ | 0.005 |
| `learning_starts` | 1,000 |
| `ent_coef` | `"auto"` |
| Actor/critic MLP | $256\times256$ ReLU |
| Eval | every 10,000 steps, 8 episodes, deterministic |
| Device | auto (CUDA) |

*Training progress.* By 410,000 steps the mean deterministic evaluation return
had plateaued around 17,400 (of the ≈18,750 ceiling) with every evaluation
episode reaching the full 750 steps and the temperature settled around
$\alpha\approx0.31$. Training was stopped once the policy passed on hardware,
so the policy used for the trials below is the mid-training checkpoint, kept in the repository as
[`runs/sac/sac_final/selected_model.zip`](runs/sac/sac_final/selected_model.zip).

#### Simulation results

<img src="resources/gifs/sac_final_hanging.gif" width="320" alt="SAC hanging-start simulation, final checkpoint">

Simulation GIF: [sac_final_hanging.gif](resources/gifs/sac_final_hanging.gif)
([saved run](runs/sac/sac_final_gif)).

*Table S1 — full-task check, nominal plant (`configs/my_rig.json`), 15 s
hanging start, true simulator state.* RMS values cover the final 500 samples
(10 s at 50 Hz); the peak arm excursion covers the complete run.

| Run | Result | Balanced fraction | Longest balance | Swing-up | Arm RMS | Pendulum RMS | Accel RMS | Saturated | Peak arm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| [`sac_preview`](runs/sac/sac_preview) (seed 0) | pass | 90.4 % | 13.56 s | 1.46 s | 22.8° | 0.25° | 8.5 rad/s² | 0 % | 56.6° |

- "Swing-up" is the first tick inside the ±15°, 4 rad/s band; the policy swings
  up faster than the energy-based swing-up of PID/LQR (2.2 s, Section 3.2–3.3)
  because it does not wait for a pump cycle.
- The three saved episodes are identical: the exact-hanging reset fixes the arm
  at 0 rad with zero velocities, and the deterministic policy reproduces one
  trajectory for a fixed seed. This table is therefore a single roll-out; the
  multi-seed confidence comes from the selection tool.

#### Hardware results

The powered trial [`runs/sac/rich003`](runs/sac/rich003) met the full-task
criterion on the first attempt with the simplified controller.

<table>
<tr><th>Simulator: 15 s hanging start</th><th>Real pendulum: successful SAC trial</th></tr>
<tr>
<td><img src="resources/gifs/sac_final_hanging.gif" width="320" alt="SAC hanging-start simulation"></td>
<td><video src="resources/videos/algorithms/SAC_final.mp4" controls width="320"></video></td>
</tr>
</table>

Simulation: [GIF](resources/gifs/sac_final_hanging.gif),
[matching saved trace](runs/sac/sac_final_gif).

Video: [SAC_final.mp4](resources/videos/algorithms/SAC_final.mp4)
(run [`runs/sac/rich003`](runs/sac/rich003)).

*Table S2 — successful hardware trial, measured encoder and step-count feedback,
15 s hanging start.* RMS values cover the final 500 samples; the peak arm angle
covers the whole run.

| Run | Result | Balanced fraction | Longest balance | Swing-up | Arm RMS | Pendulum RMS | Accel RMS | Saturated | Peak arm | Final θ |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| [`runs/sac/rich003`](runs/sac/rich003) | pass | 90.1 % | 13.52 s | 1.50 s | 54.9° | 1.15° | 30.0 rad/s² | 0 % | 68.7° | −1.23° |

The pendulum is held almost as tightly as with LQR on the same rig (1.15° vs
1.27° RMS, Section 3.3), and the command never saturates. The arm, however,
sits at a large offset: 54.9° RMS and 68.7° peak, against 22.8° / 56.6° in
simulation. The policy found a balancing solution that leans on a large, steady
arm angle rather than recentring, which the reward permits because the
arm-position term carries only half the weight of the pendulum-angle term. It
stays well inside the ±100° travel guard, but it is the main sim-to-real
difference and leaves less travel margin than the classical controllers.

#### Failures and observations

*Earlier attempts were abandoned.* The previous approach fine-tuned a nominal
policy with randomized plants and a smaller learning rate to close
the sim-to-real gap, but nine powered trials never held 15 s of balance (best:
9.72 s, `sac_hardware_1`). The conclusion was to start training over rather than tune further.

*What the final version changed, and why it worked.*

1. **Timing.** The minimal `Controller` runs one PyTorch thread and warms up in
   `__init__`, removing the `Command deadline missed` failures of the first two
   trials at a measured median cost of
   0.102 ms per `act()`.
2. **Hanging-only training.** Training purely from the exact-hanging reset
   matches the graded task and produced a policy whose swing-up time (≈1.5 s)
   is stable in both simulation and hardware.

*Honest limits.* This is a single successful hardware pass and a single
simulation seed; the multi-seed selection step had not completed when the trial
was recorded. The arm offset is much larger than in simulation (54.9° vs 22.8°
RMS), which leaves less travel margin than the other algorithms. Training was
stopped early (at ≈410,000 of the 600,000 budgeted steps), so no final
selection was conducted; the deployed checkpoint is the from that point.

### 3.8 DQN

**Training setup and configuration**

*Method.* DQN learns the action-value function $Q(s,a)$, the expected
discounted return after taking action $a$ in state $s$. A neural network $Q_w$
outputs one value per action in a fixed, discrete set, and the policy takes
$a_t=\arg\max_a Q_w(s_t,a)$. It is trained on random minibatches $\mathcal{B}$
of transitions $(s,a,r,s',d)$ from a replay buffer:

$$
y=r+\gamma\,(1-d)\max_{a'}Q_{\bar w}(s',a'),\qquad
L(w)=\frac{1}{|\mathcal{B}|}\sum_{\mathcal{B}}\ell\big(y-Q_w(s,a)\big),\qquad
w\leftarrow w-\alpha\nabla_w L(w),
$$

where $Q_{\bar w}$ is a target network updated every 5,000 steps, $\ell$ is the
Huber loss and $d=1$ only when a guard ends the episode. Training actions are
ε-greedy. DQN gets no swing-up code and no
pendulum model: one network learns both swing-up and balancing.

*Implementation.* The code is in [`dqn.py`](src/pendulum_lab/algorithms/dqn.py).
It uses the Stable-Baselines3 DQN with a fully connected neural network (MLP) of two hidden layers of 256 units, trained on the CPU. 
Its input is the standard observation of the assignment: the last four frames of arm angle, sine and cosine of the pendulum angle, both velocities and the previous action (24 values).
The environment expects one continuous action in [−1, 1], so a wrapper
(`DiscreteActions`) maps the chosen index to this range during training. The
`Controller` does the same in `sim` and on the rig and always takes the greedy
action. A checkpoint is saved after each evaluation, every 20,000 steps. The metadata is checked when a model is loaded, and the action
list is always read from it.

*Environment and reward.* DQN uses the shared environment and reward with the
identified parameters in [`configs/my_rig.json`](configs/my_rig.json). An
action $a$ commands $50a$ rad/s² of arm acceleration at 50 Hz, and an episode
lasts 15 s or ends at the arm guard with −100. Training uses `--start mixed`
(half of the episodes start hanging, half near upright). The reward gives
about 25 per step for a still upright pendulum and about 5 for a hanging one,
with $-\theta^2$ as the main penalty. DQN also uses
three options of the shared environment:

- *Exponential arm penalty* (`--exp-motor-pos-loss`): $0.5\,(e^{\phi^2}-1)$
  instead of $0.5\,\phi^2$, similar near the center but five times larger at
  95° (7.3 instead of 1.4).
- *Spin-loop termination*, which ends an episode after about three pendulum
  turns without holding it upright. It is off for training, because a swing-up
  already uses much of this budget, and is used as a test instead.
- *Domain randomization*: 16 randomized rigs are drawn at the start, and each
  episode runs on one of them chosen at random. They differ from the identified
  values with the ranges of the shared configuration (1 std): mass 1 %, center
  of mass 5 %, inertia 10 %, friction 20 %, motor tracking gain 1.0 ± 0.2,
  arm-pendulum coupling 1.02 ± 0.2, and the time between commands 15–16 ms
  (70 %) or 31–47 ms (30 %) instead of 20 ms.

*Development path.* Each run changed one main thing based on the run
before. Three checkpoints are kept and named in the rest of this section: the
**nominal model** (trained only on the nominal rig), the **randomized model**
(trained with domain randomization) and the **fine-action model** (trained with
domain randomization and 13 finer actions). "Randomized rigs" are the same 40 simulated hanging starts with
randomized parameters (seeds 9000–9039).

| Run | Main change | Steps | Result |
|---|---|---|---|
| R1 ([`upright_01`](runs/dqn/train/upright_01)) | balancing only, 11 actions | 300k | 12/20 upright starts |
| R2 ([`swingup_01`](runs/dqn/train/swingup_01)) | mixed starts | 1M | swing-up works, arm reaches 95.4°, collapses after 720k steps |
| R3 ([`swingup_02`](runs/dqn/train/swingup_02)) | + exponential arm penalty | 1M | **nominal model** (700k): arm 36.7°, 9/40 randomized rigs |
| R4a, R4b ([`swingup_03`](runs/dqn/train/swingup_03), [`swingup_04`](runs/dqn/train/swingup_04)) | + domain randomization | 1.5M | learns only after 1.2M steps, best 22/40 |
| R5 ([`swingup_05_ft`](runs/dqn/train/swingup_05_ft)) | warm start from R3, randomized | 0.8M | weak |
| R6 ([`swingup_06_cont`](runs/dqn/train/swingup_06_cont)) | continue R4b, randomized | 1M | **randomized model** (300k): 26/40 |
| R7a, R7b ([`swingup_07_fine_s0`](runs/dqn/train/swingup_07_fine_s0), [`_s1`](runs/dqn/train/swingup_07_fine_s1)) | 13 finer actions, decaying learning rate, 1M buffer | 5M | **fine-action model** (R7a, 3.54M): 36/40 (R7b: 32/40) |

The exponential arm penalty alone cut the arm excursion from 95.4° to 36.7°.
The randomized model failed mostly on rigs with a motor gain outside 0.85–1.0
(see the simulation results). Its smallest command, ±0.2 or ±10 rad/s², is a large step for small
corrections. R7 therefore uses 13 actions that are denser near zero,
$\{0,\pm0.04,\pm0.1,\pm0.2,\pm0.35,\pm0.6,\pm1\}$. R7 also changed other
settings, so the gain cannot be credited to the actions alone.

*Hyperparameters.* The nominal and fine-action models use γ = 0.995, batch size 128, 10k learning starts, one gradient
step every 4 steps, a target update every 5k steps, ε from 1 to 0.05 and seed
0. The nominal model uses 11 actions, a fixed learning rate of 1e-4, a 500k
buffer and 200k exploration steps. The fine-action model uses 13 actions, a
learning rate falling linearly from 1e-4 to 1e-5, a 1M buffer and 500k
exploration steps. The randomized model continues R4b with the nominal
settings, a learning rate of 1e-5 and a fixed ε of 0.05. Other settings are
Stable-Baselines3 defaults.

*Checkpoint selection.* The last checkpoint is often not the best one, and
a training evaluation has only 6 episodes. Checkpoints were therefore picked
with `select_checkpoints` in `dqn.py`: candidates are checkpoints where at
least 5 of 6 training evaluation episodes had a return above a fixed
threshold. Each candidate is then tested on new seeds and ranked first by a
15 s swing-up, then by 12 randomized rigs, a 30 s swing-up, a swing-up with
spin-loop termination on and 20 upright starts, and last by the smaller arm
excursion. The best few were tested once more on new seeds. Only these
results are reported below. The ranking of each run is saved in its
`selection.json`.

*Training effort and sample efficiency.* All runs together took about 17M
steps and 11 h on a laptop CPU. The nominal model took 0.56 h of training, the
randomized model 1.9 h (R4b and R6) and the fine-action model 3.4 h. The
smoothed evaluation return first stayed above 12,000 after 0.56M, 1.44M and
1.58M steps, so with randomization DQN needed about three times more samples,
and the return kept jumping (Figure P10).

*Final checkpoint.* The final DQN model is the nominal model, because it was
the only one that met the full-task criterion on the real rig. The fine-action
model is reported as the most robust model in simulation.

![DQN learning curves](resources/plots/dqn_learning_curves.png)

*Figure P10.* Mean evaluation return during training (moving average over 5
evaluations). Dots mark the selected checkpoints. R6 continues R4b from the
dotted line. The nominal run is evaluated on the nominal rig and the others on
randomized rigs, where the maximum return is lower, so the levels are not
directly comparable.

**Simulation results**

Simulation tests use `pendulum-lab sim` and the true state. The main test is
the full task from a hanging start: once for 30 s on the nominal rig and once
on each of 40 randomized rigs (seeds 9000–9039). 50 upright starts (seeds
5000–5049) check the balancing alone.

- *Success*: the full-task criterion, at least 15 s, and in the last 10 s the
  pendulum within 15° of upright and below 4 rad/s, with no guard stop. On
  randomized rigs the time between commands changes, so an episode does not
  have exactly 750 steps. There success means no guard stop and the pendulum
  within 15° and below 4 rad/s for the last 400 steps.
- *Swing-up time*: the first time the pendulum is within 15° of upright and
  below 4 rad/s.
- *RMS* covers the final 10 s and *max arm* the whole run, both from the 30 s
  hanging run.

| Model | Hanging, 30 s | 40 randomized rigs | Upright starts | Swing-up | Arm RMS | Pendulum RMS | Accel. RMS | Max arm |
|---|---|---|---|---:|---:|---:|---:|---:|
| [Nominal](runs/dqn/eval/swingup_02_700k_hanging30s) | Success | 9/40 | [50/50](runs/dqn/eval/swingup_02_700k_upright50) | 1.78 s | 11.2° | 0.57° | 25.3 rad/s² | 36.7° |
| [Randomized](runs/dqn/eval/swingup_06_cont_300k_hanging30s) | Success | 26/40 | [50/50](runs/dqn/eval/swingup_06_cont_300k_upright50) | 1.74 s | 11.9° | 0.37° | 28.5 rad/s² | 46.9° |
| [Fine-action](runs/dqn/eval/swingup_07_fine_s0_3540k_hanging30s) | Success | 36/40 | [49/50](runs/dqn/eval/swingup_07_fine_s0_3540k_upright50) | 1.46 s | 16.4° | 0.38° | 12.8 rad/s² | 48.7° |

All three models swing up in under 2 s and balance for the rest of the 30 s,
also with spin-loop termination on. The fine-action model needs only half the
acceleration, because it can make small corrections instead of switching
between ±10 rad/s². Choosing one action takes about 0.06 ms on the
laptop CPU (99 % of 2,000 timed calls below 0.2 ms), far below the 20 ms
control step.

On 60 further randomized rigs (seeds 9100–9159) the fine-action model
succeeded 52 times and the randomized model 38 times. Both almost always
succeeded with a motor gain between 0.85 and 1.0, and the difference came from
the other rigs.

**Hardware results**

All three models were tested in one session with 15 s runs from a hanging
start ([`runs/dqn/hardware/testing_hw`](runs/dqn/hardware/testing_hw)). Real-rig
metrics use encoder and step-count feedback. Every
saved trial is counted:

| Model | Trials | Successful | Failed trials |
|---|---|---|---|
| Nominal | 3 | 3 | – |
| Randomized | 4 | 0 | arm reached the travel limit after 6–10 s |
| Fine-action | 2 | 0 | pendulum not held, arm travel limit at 14.7 s |

*Final recorded trial.* The video matches
[`swingup_02_700k_hw15s_03`](runs/dqn/hardware/testing_hw/swingup_02_700k_hw15s_03).
RMS covers seconds 5–15.

| Run | Result | Swing-up | Arm RMS | Pendulum RMS | Accel. RMS | Max arm |
|---|---|---:|---:|---:|---:|---:|
| Nominal model, real rig | Success | 1.75 s | 28.2° | 1.44° | 33.1 rad/s² | 72.6° |
| Nominal model, simulation | Success | 1.78 s | 11.2° | 0.57° | 25.3 rad/s² | 36.7° |

<table>
<tr><th>Simulator: 30 s hanging start</th><th>Real pendulum: final DQN trial</th></tr>
<tr>
<td><img src="resources/gifs/dqn_nominal_hanging_sim.gif" width="320" alt="DQN nominal model, hanging start in simulation"></td>
<td><video src="resources/videos/algorithms/DQN_1.mp4" controls width="320"></video></td>
</tr>
</table>

Video: [DQN_1.mp4](resources/videos/algorithms/DQN_1.mp4).

The swing-up takes the same time as in simulation, but on the real rig the arm
moves about 2.5 times more, the pendulum error is about 2.5 times larger and
15 % of the commands are saturated (1 % in simulation).

![DQN simulation and real rig](resources/plots/dqn_sim_real.png)

*Figure P11.* The [nominal 30 s hanging simulation](runs/dqn/eval/swingup_02_700k_hanging30s)
(first 15 s) and the [final hardware trial](runs/dqn/hardware/testing_hw/swingup_02_700k_hw15s_03)
of the nominal model. The command is shown as a moving RMS over 0.5 s,
because the raw command switches between actions at every step. Red dashed
lines are the arm limit and the command limit.

**Failures and observations**

*Randomized model: arm drift.* In all four trials the model swung up and
balanced, but the arm drifted in one direction (5–34 °/s) until it reached
the travel limit. The runner then reported "Non-finite feedback" or "Firmware motor
disabled", which the firmware sends after a travel fault. In every
trial the pendulum was held about 0.8° away from the measured upright, and
holding it slightly tilted needs a constant arm acceleration. The nominal
model had the same offset but kept the arm in place.

<table>
<tr><th>Randomized model: simulator</th><th>Randomized model: real pendulum</th></tr>
<tr>
<td><img src="resources/gifs/dqn_randomized_hanging_sim.gif" width="320" alt="DQN randomized model, hanging start in simulation"></td>
<td><video src="resources/videos/algorithms/DQN_2.mp4" controls width="320"></video></td>
</tr>
</table>

Video: [DQN_2.mp4](resources/videos/algorithms/DQN_2.mp4)
(run [`swingup_06_cont_300k_hw15s_03`](runs/dqn/hardware/testing_hw/swingup_06_cont_300k_hw15s_03)).

*Fine-action model: no steady balance.* The model caught the pendulum but
lost it again and swung it up again. In the last 10 s the pendulum was on
average 29–62° away from upright (RMS), and 37–39 % of the commands were at
the ±50 rad/s² limit. A likely reason is the motor deadband from Section 2.5: commands
below about 1.5 rad/s² do not move the arm from standstill, and the smallest
actions of this model (±2 rad/s²) are close to this limit. This was not proven.

<table>
<tr><th>Fine-action model: simulator</th><th>Fine-action model: real pendulum</th></tr>
<tr>
<td><img src="resources/gifs/dqn_fine_hanging_sim.gif" width="320" alt="DQN fine-action model, hanging start in simulation"></td>
<td><video src="resources/videos/algorithms/DQN_3.mp4" controls width="320"></video></td>
</tr>
</table>

Video: [DQN_3.mp4](resources/videos/algorithms/DQN_3.mp4)
(run [`swingup_07_fine_s0_3540k_hw15s_01`](runs/dqn/hardware/testing_hw/swingup_07_fine_s0_3540k_hw15s_01)).

*Simulation to real rig.* On the real rig all models used larger commands
(32–36 rad/s² RMS instead of 13–29). Domain randomization covered motor gain,
coupling, friction and command timing, but not the upright offset or the
deadband, and these two effects decided the hardware results. The most robust
model in simulation was therefore not the best on the real rig. A next step
would be to add an angle offset and a deadband to the training simulator.

**Evidence and reproducibility**

The final checkpoints are the [nominal model](runs/dqn/train/swingup_02/checkpoints/checkpoint_000700000.zip),
the [randomized model](runs/dqn/train/swingup_06_cont/checkpoints/checkpoint_000300000.zip)
and the [fine-action model](runs/dqn/train/swingup_07_fine_s0/checkpoints/checkpoint_003540000.zip),
trained with [`dqn_swingup.json`](configs/dqn_swingup.json),
[`dqn_swingup_dr_cont.json`](configs/dqn_swingup_dr_cont.json) and
[`dqn_swingup_dr_fine.json`](configs/dqn_swingup_dr_fine.json). Each
checkpoint has a `.meta.json` file with the action list, the SHA-256 of
`my_rig.json`, the library versions (Stable-Baselines3 2.9.0, PyTorch 2.14.1,
Gymnasium 1.4.0, NumPy 2.4.6) and the full training config. Training logs,
simulation runs and hardware runs are in [`runs/dqn`](runs/dqn). The full
list of installed packages is in [`environment.txt`](environment.txt). From
the repository root, the nominal model was trained with:

```bash
pendulum-lab train --algorithm dqn --params configs/my_rig.json --config configs/dqn_swingup.json --exp-motor-pos-loss --start mixed --seed 0 --output runs/dqn/train/retrain_nominal
```

The hanging-start check of the nominal model is (the `--config` turns
spin-loop termination off, as in training):

```bash
pendulum-lab sim --algorithm dqn --params configs/my_rig.json --config configs/dqn_swingup.json --checkpoint runs/dqn/train/swingup_02/checkpoints/checkpoint_000700000.zip --start hanging --duration 30 --gif --output runs/dqn/eval/recheck_hanging
```

Use a fresh output directory for each run. For the upright check, use
`--start upright --duration 15 --seed 5000 --episodes 50`.

## 4. AI Usage and Reflection

### 4.1 Representative interactions with AI

**Understanding the algorithms**

AI helped to understand the algorithms in more depth. It was used to go
through the lecture notes in more detail, to clarify why parts of an algorithm
work the way they do and how they affect training. It also helped to connect
the theory with the code, for example which parts are handled by the library
and which must be set by hand.

> *"Why does DQN need a target network? What would happen during training
> without it?"*

**Robot assembly**

During the assembly, AI was used when the guide was not clear or when
something did not work as expected. It helped to find possible causes of a
problem and what to check first. The answers were checked on the rig before
relying on them.

> *"I am testing the encoder by moving the pendulum by hand, holding it close
> to the encoder. The readings do not seem accurate. Is the problem in the
> encoder or in the way it is tested? How can I check it properly?"*

**Implementation of the algorithm baseline**

AI wrote the first working version of the training and control code. This
version covered the standard parts that are similar in most projects, such as
loading the configuration, starting the training and saving the model. The
code was then reviewed line by line and modified by hand to fit the shared
environment, the controller interface and the real rig. The final structure
and details are our own work.

> *"Write a DQN training script for this Gymnasium
> environment. The environment expects a continuous action in [−1, 1], so add
> a wrapper that maps a discrete action index to this range."*

**Consultation of the training setup**

When training did not give the expected results, the problem was described to
AI with a request for possible changes to the reward, hyperparameters or
environment. AI gave several options, and they were tested one at a time in
separate training runs. Some suggestions improved the results, and others were
rejected after the experiments.

> *"With domain randomization, the DQN model cannot catch the pendulum when
> the motor is too fast or too slow. How can I fix this?"*

**Formatting and improving the report**

AI helped to format the report and to make the text shorter and clearer. The
content and results were written by the team, and AI was used mainly for
language and structure. After the changes, the meaning and all numbers were
checked to stay the same.

> *"Make this paragraph shorter and clearer. Keep all numbers and technical
> terms, and do not add new information."*

### 4.2 What AI helped with

AI helped to understand the algorithms more deeply, to write a first version
of the code, to find possible causes of problems on the rig and in training,
and to improve the text of the report.

### 4.3 Verification and correction

*Manual review.* All AI outputs were checked by hand. Explanations were
compared with the lecture materials and documentation. Code was read and
understood before it was run, and it was tested in simulation before it was
used on the real rig. Numbers in the report were checked against the saved
logs.

*Empirical verification.* Training advice was verified by experiments. A
training run usually changed one main thing from the run before, so the effect
of a suggestion could be measured. Suggestions that did not improve the
results were rejected. Some changes improved the results in simulation but
not on the real rig.

### 4.4 What we learned

*Technical.* Good results in simulation do not guarantee good results on the
real rig. Small effects that the simulator does not model can decide whether a
controller works on hardware. In training, a small change in the reward can
change the behavior a lot, and a more robust policy needs much more training
time.


*Working with AI.* AI was most useful for explaining theory, writing a first
version of code and improving text. It was less useful for problems on the
physical rig, because it can read the code and logs but cannot see how the
hardware actually behaves. The answers were much better with concrete numbers,
logs and a clear description of the problem. Overall, AI made the work faster,
but every result still had to be checked and tested.


## 5. Conclusion

*Final results.* All seven algorithms met the full-task criterion on the real
rig at least once. On the classical side these are PID, LQR, iLQR and MPC, and
on the learning side PPO, SAC and DQN. The classical controllers use the
identified model and the shared energy-based swing-up from Section 3.1. The
learning-based controllers learned swing-up and balancing in one policy by
training in the simulator with the identified parameters, but the policy
itself does not use the model equations.

*Simulation and real rig.* On the real rig the arm moved much more than in
simulation for all algorithms, but the pendulum was still held close to
upright. The classical controllers worked on the rig with the same settings as
in simulation. Several trained policies that worked in simulation failed on
the rig, so the learning-based controllers were more sensitive to the
differences between simulation and the rig.

*Most important lessons.* A good system identification was the base of the
whole project. The main differences between simulation and the rig came from
effects that are missing in the simulator, for example the motor deadband and
a small offset of the upright position. Because of the offset, several
controllers held the arm away from the center, and many failed trials ended at
the arm travel limit. Domain randomization did not improve the hardware
results, and for all three learning-based methods the final model was trained
without it. The learning-based methods needed many training runs, and the
reward or the training setup had to be changed several times before a policy
worked on the rig.

*Future improvements.* The simulator could be extended with the motor deadband
and an angle offset, and the motor delay and the friction at large angles
could be measured on the rig. The learning-based controllers could then be
trained again with these effects. More hardware trials would give a real
success rate and show how robust each controller is to external perturbations.

