# SO-101 Robot Arm: Serial Control with a Geometric Inverse Model

MATLAB and Simulink code that moves a 5-joint SO-101 arm and its gripper to a position given in metres, on the real arm or in a MuJoCo simulation.

Team project for a robotics course at the Technical University of Cluj-Napoca, 2026. I did most of the technical work.

## Tools

MATLAB, Simulink, MuJoCo, Feetech STS3215 serial servos

## How it works

```mermaid
flowchart LR
    T["Target<br/>x, y, z, tool angles"] --> IK["Inverse kinematics"]
    IK --> C["Radians to servo steps<br/>and joint limits"]
    C --> D["Serial driver"]
    D <--> R["SO-101 arm"]
    D --> FK["Forward kinematics"]
    FK --> S["Measured position"]
```

The arm has five rotating joints, and a gripper with its own motor.

![Kinematic diagram, side and front view](images/kinematic-diagram.png)

The inverse model is solved geometrically, without iterations:

1. Step back from the tool tip to the wrist (O₄).
2. The base angle q₁ comes from the wrist position seen from above.
3. The law of cosines in the triangle O₂O₃O₄ gives the shoulder and elbow angles, q₂ and q₃.
4. The wrist angles q₄ and q₅ give the tool the requested orientation.

![Geometric solution in the vertical plane of the arm](images/inverse-kinematics.png)

If the requested tool angle is not possible, the nearest one that works is used. A target out of reach does not stop the arm: each angle stays within its limits. The motion between targets is smoothed.

The driver builds the serial packets directly in MATLAB, at 1 Mbaud. All motors receive their targets in one synchronised write, and send back position, load, current, voltage and temperature.

## Simulation

Commands were checked in MuJoCo before running them on the real arm. The simulation uses the same inverse kinematics.

![Simulink model with the MuJoCo plant](images/simulink-mujoco.png)

## Problems solved

- **Mirrored motion:** the motors are mounted opposite to the model's convention, and the axes differ by 90°. Changing one coordinate moved the others too, until both were corrected.
- **Small working area with the gripper pointing down:** solved by searching for a nearby tool angle.
- **Arm stuck on one side:** joint limits were set in three places. The profile file was cutting commands silently, so all three were set to the measured values.

## Results

- I passed five target positions through the inverse model and back through the forward one. Four matched exactly and one was 4.4 mm off.
- The real arm reaches its targets, but sags 1 to 2 cm under its own weight. The servos have no gravity compensation.
- The USB adapter limits the control rate to about 6.7 Hz.

## Use it

Clone the repository and open the folder in MATLAB. No compiler is needed. The models were last saved in MATLAB R2026b.

**Real arm, from a script** (`robot/example_move.m`):

```matlab
targets = so101_targets(0, 0.30, 0.10);   % x, y, z in metres
arm = so101_arm("auto");                  % finds the serial port
arm.torqueOn();
arm.moveTo(targets, 300);
```

Set `dryRun = false` in the example to move the arm. The joint limits and the base offset in `robot/` were measured on our arm, so check them against yours first. Keep the area clear and hold the arm before releasing the motors.

**Real arm, from Simulink:** open `robot/so101_manual.slx` from the `robot` folder and press Run. The arm moves to the stored targets at start.

**Simulation:** open `simulation/so101_mujoco.slx` from the `simulation` folder and press Run. The compiled MuJoCo block for 64-bit Windows is included.

## Files

| Folder | Contents |
|---|---|
| `kinematics/` | Forward (`MGD_SO101.m`) and inverse (`MGI_SO101.m`) geometric models |
| `robot/` | Serial driver, port detection, example and Simulink models for the real arm |
| `simulation/` | MuJoCo model of the arm, its Simulink model and the compiled C++ block |
| `docs/` | Full derivation of the model in Romanian, [PDF](docs/geometric-model.pdf) and LaTeX source |

## Credits

The 3D model in `simulation/menagerie` comes from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), under its Apache 2.0 licence. The copies ending in `_marked` add a marker at the gripper tip. The MuJoCo block is the [MuJoCo Simulink Blockset](https://github.com/mathworks-robotics/mujoco-simulink-blockset) by MathWorks; see its [licences](simulation/mujoco_blockset/README.md).

**Victor-Samuel Cîmpean**
