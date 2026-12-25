# Subterranean Navigation: EKF State Estimation

A six-state Extended Kalman Filter that estimates a ground robot's 2D position and yaw inside an arena of about 2.4 m × 2.4 m, with no GPS. It fuses an IMU (accelerometer and gyroscope), a magnetometer and three Time-of-Flight (ToF) range sensors pointing right, forward and left. Ground truth from motion capture is used only to score the results. The filter never sees it while running, not even to set its starting pose.

Built for the UCL COMP0217 Subterranean Navigation Project by Aryan Rishi, Arzaan Kapadia, Mehul Chourasia and Peter Neville.

[Project page](https://www.aryanrishi.com/projects/subterranean) · [Technical report (PDF)](https://www.aryanrishi.com/reports/subterranean-ekf.pdf)

<p align="center">
  <img src="docs/figures/dataCollectionRobot.webp" alt="Mecanum-wheel mobile base carrying an STM32 Nucleo board with IMU, magnetometer and three Time-of-Flight sensors" width="480">
  <br>
  <em>The test platform: an STM32 Nucleo sensor stack on a mecanum-wheel base.</em>
</p>

| **10.2 mm** | **15.1 mm** | **0** |
|:---:|:---:|:---:|
| mean position error (RMSE) on the straight-line runs | mean position error on the circuit runs, including full 360° turns | ground-truth inputs at runtime: the filter initialises itself from its own sensors |

## Results

On the eight training datasets, the filter runs forward only, with no smoother:

| Dataset  | RMSE X (m) | RMSE Y (m) | RMSE yaw (rad) | RMSE position (m) |
|----------|-----------:|-----------:|---------------:|------------------:|
| Task 1-1 | 0.0049 | 0.0095 | 0.0386 | 0.0106 |
| Task 1-2 | 0.0054 | 0.0080 | 0.0321 | 0.0096 |
| Task 1-3 | 0.0052 | 0.0082 | 0.0490 | 0.0097 |
| Task 1-4 | 0.0049 | 0.0096 | 0.0567 | 0.0108 |
| Task 2-1 | 0.0084 | 0.0080 | 0.1039 | 0.0117 |
| Task 2-2 | 0.0094 | 0.0088 | 0.0539 | 0.0129 |
| Task 2-3 | 0.0115 | 0.0131 | 0.0827 | 0.0175 |
| Task 2-4 | 0.0126 | 0.0132 | 0.0124 | 0.0182 |

- **Task 1** (straight-line runs, 5–14 s): mean position RMSE of **10.2 mm**
- **Task 2** (circuit runs with full 360° turns, about 34–52 s): mean position RMSE of **15.1 mm**

The same estimator handles both tasks. Nothing in it branches on which task is running.

### Trajectory plots

Each plot compares the EKF estimate (red dashed line) with ground truth (blue solid line).

**Task 1: straight-line runs**

<table>
  <tr>
    <td align="center"><img src="docs/figures/task1_1.png" width="400" alt="Task 1-1 trajectory"><br>Task 1-1: RMSE 10.6 mm</td>
    <td align="center"><img src="docs/figures/task1_2.png" width="400" alt="Task 1-2 trajectory"><br>Task 1-2: RMSE 9.6 mm</td>
  </tr>
  <tr>
    <td align="center"><img src="docs/figures/task1_3.png" width="400" alt="Task 1-3 trajectory"><br>Task 1-3: RMSE 9.7 mm</td>
    <td align="center"><img src="docs/figures/task1_4.png" width="400" alt="Task 1-4 trajectory"><br>Task 1-4: RMSE 10.8 mm</td>
  </tr>
</table>

**Task 2: circuit runs**

<table>
  <tr>
    <td align="center"><img src="docs/figures/task2_1.png" width="400" alt="Task 2-1 trajectory"><br>Task 2-1: RMSE 11.7 mm</td>
    <td align="center"><img src="docs/figures/task2_2.png" width="400" alt="Task 2-2 trajectory"><br>Task 2-2: RMSE 12.9 mm</td>
  </tr>
  <tr>
    <td align="center"><img src="docs/figures/task2_3.png" width="400" alt="Task 2-3 trajectory with estimated arena box"><br>Task 2-3: RMSE 17.5 mm. This plot also shows the arena box estimated from the sensors.</td>
    <td align="center"><img src="docs/figures/task2_4.png" width="400" alt="Task 2-4 trajectory"><br>Task 2-4: RMSE 18.2 mm. The largest errors come on gentle corners.</td>
  </tr>
</table>

## Repository contents

```
.
├── ekf_simu2.slx        # Simulink model; the EKF is the "MATLAB Function3" block (myEKF)
├── docs/figures/        # trajectory plots from the project report, robot and arena images
└── Training Data v2/
    ├── calib1_rotate.mat, calib2_straight.mat   # calibration recordings
    ├── task1_*.mat                              # Task 1: straight-line runs
    └── task2_*.mat                              # Task 2: circuit runs
```

## Running it

You need MATLAB and Simulink. The model was saved in **R2025b**.

1. Load one of the datasets into the workspace. The model's *From Workspace* blocks read a struct called `sensorLog`:
   ```matlab
   load("Training Data v2/task2_1 1.mat")   % provides sensorLog
   ```
2. Open and run the model:
   ```matlab
   open_system("ekf_simu2.slx")
   out = sim("ekf_simu2");
   ```
3. The model writes the estimates to the workspace:
   - `X_Est`: the state `[x, y, ψ, vx, vy, b_gx]` at every step
   - `P_Est`: the state covariance

   It also writes the ground truth (`GT_position`, `GT_rotation`, `GT_time`) and the raw sensor channels, so you can compare the estimate with ground truth and compute RMSE. The *XY Graph* block plots the trajectory while the model runs.

The EKF block takes one sample per call with a fixed 5 ms timestep (200 Hz), so it can run in real time. It has no batch processing and no backward pass.

## How it works

<p align="center">
  <img src="docs/figures/filter_loop.svg" alt="Filter loop: IMU, predict, magnetometer gate, magnetometer update, ToF update against the wall model, heading constraints, zero-velocity update, state (x, y, ψ)" width="800">
</p>

<p align="center">
  <img src="docs/figures/arenaMapping.webp" alt="Plan of the arena showing the walls and the robot's Time-of-Flight sensor rays" width="380">
  <br>
  <em>The arena: range sensors measure distance to known walls.</em>
</p>

### State and motion model

```
x = [x, y, ψ, vx, vy, b_gx]ᵀ
```

`x` and `y` are the world-frame position, `ψ` is yaw, `vx` and `vy` are the world-frame velocity, and `b_gx` is the yaw-gyro bias, which the filter estimates as it runs. Prediction uses constant-velocity kinematics driven by bias-corrected IMU readings. The accelerometer readings are rotated into the world frame using the current heading, and the velocity is lightly damped. Every covariance update uses the Joseph stabilised form, and the covariance is forced back to symmetric after each update.

### Startup without ground truth

- **Startup calibration window:** the filter keeps extending its stationary calibration window, up to 600 samples, until the IMU variance shows the robot has started moving. The gyro and accelerometer biases are the means over this window.
- **Magnetometer correction:** an affine hard-iron and soft-iron correction, with parameters calibrated offline, cleans up the raw heading.
- **Initial heading:** the corrected magnetometer heading is snapped to the nearest 90° direction, because every run starts with the robot facing square to a wall. The leftover difference is stored as `mag_offset` and subtracted from all later magnetometer readings.
- **Initial position:** the median of each ToF sensor over the startup window, combined with the initial heading, is traced back against the wall model to give the starting x and y.

### Measurement updates

<details>
<summary>Magnetometer checks, ToF gating and heading constraints, zero-velocity updates and arena bounding</summary>

1. **Magnetometer:** a heading update that fires only when a new magnetometer reading arrives. Three checks decide whether the magnetometer can be trusted:
   - how much the innovation varies over a rolling buffer
   - whether the heading change from the magnetometer matches the change from the gyro
   - how far the magnetometer heading has drifted from a gyro-only reference, against a limit that widens over time (0.008t + 0.12 rad)

   If any check fails, the magnetometer is switched off for 2 s and its buffers are reset. This hold stops the filter from flipping the magnetometer on and off rapidly.
2. **ToF range:** the expected range comes from tracing each sensor's ray to the arena walls, with an analytical Jacobian. Readings that fail a Mahalanobis gate or an absolute-error gate are rejected. When the heading is very uncertain, the filter stops these updates from correcting heading. When the magnetometer is off, two ToF-based heading constraints take over:
   - **Rate constraint:** the rate of change of each range has to match the velocity projected onto that sensor's direction.
   - **Wall-parallel constraint:** if a side sensor's reading stays constant while the robot moves, the robot must be driving parallel to that wall.
3. **Zero-velocity update (ZUPT):** when the robot is stationary, the filter applies a zero-velocity update, a gyro-bias update and a soft constraint on heading rate.
4. **Soft arena bounding:** a pseudo-measurement pushes the estimate back inside the arena if it drifts outside the walls.

Every sensor is logged at 200 Hz using zero-order hold (each value is repeated until the next real reading), but the real sensor rates are lower: IMU 104 Hz, magnetometer 50 Hz, ToF 10 Hz. The filter detects new readings by checking whether the value has changed. A helper, `updateAwareVar`, ignores repeated samples when it computes variances. Without it, the variance comes out too low and the ZUPT fires during slow motion.

</details>

### Key finding: the wall model matters most

Task 2-4 originally had a position RMSE of 0.55 m. Starting the filter from the true pose changed almost nothing. Replacing the ideal ±1.22 m wall box with the measured wall positions brought the error down to 0.035 m. The walls were only 2–3 cm off, but because the filter trusts the ToF model so heavily, that small offset acted as a constant bias on the position estimate. Estimating the walls from the startup pose while running made things worse, because errors in the startup pose leaked into the wall estimate. The final model uses a fixed wall box calibrated offline, `[-1.2004, 1.1994, -1.1961, 1.1962]` m, which varies by only 5–7 mm per wall across runs.

## Limitations

- All eight datasets were used both for tuning and for evaluation; no data was held out. The magnetometer soft-iron parameters and the wall box were also calibrated on this training data.
- The ToF heading constraints only help during straight motion near a wall. They give no heading information in open space or during fast turns. This is why Task 2-1, where the magnetometer is off for most of the run, has the highest yaw error.
- Task 2-4 still has the largest position error. The cause is a remaining mismatch between the wall model and that run's actual geometry.
