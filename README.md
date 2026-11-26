# Joint Control of a 3-DOF Robotic Arm (Simulink / Simscape Multibody)

Final course project, Control and Automation Engineering, UNESP Sorocaba (2024).

A 3-joint robotic arm is modeled in **Simscape Multibody**, and each revolute joint is position-controlled by a **2-DOF PID**. The three controllers are tuned together with `looptune` for step tracking. Each closed loop is then reduced to a second-order model, and a frequency-domain controller is designed for the first joint.

![Joint 1 design check](joint1_design_check.png)

## Files

| File | Content |
|---|---|
| `T1.slx` | Main model: Simscape arm (base, 3 links, end effector), PID controllers `PD1`–`PD3`, step references |
| `script_T1.m` | Tuning, simulation, performance metrics, model reduction and joint-1 controller design |
| `robo.slx`, `robo_script.m` | Earlier 2-DOF version of the arm, imported as a rigid body tree with `importrobot` |

## Method

1. **Plant**: rigid-body arm in Simscape Multibody; torque inputs, joint angle outputs.
2. **Joint controllers**: one 2-DOF PID per joint (reference + measured angle → torque, saturated at ±200 N·m).
3. **Tuning**: `slTuner` + `looptune` with a step-tracking goal (response time 0.05 s) on the three joints at once.
4. **Analysis**: closed-loop transfer functions, step metrics (`stepinfo`), steady-state error.
5. **Model reduction**: each closed loop fitted to `wn²/(s² + 2ζwn·s + wn²)` by matching Bode curves (`fminsearch`).
6. **Frequency-domain design (joint 1)**: requirements overshoot ≤ 5 %, settling time ≤ 0.3 s and zero steady-state error, translated into damping, phase margin and bandwidth. Lead-lag controller with an integrator designed in `sisotool`:

   `C(s) = 23.343 (s + 7.6)(s + 47.11) / (s (s + 80.02))`

   On the reduced model this gives about **4.9 % overshoot** and **0.24 s settling time**.

## How to run

Requires MATLAB R2025b (or newer) with Simulink, Simscape Multibody, Simulink Control Design and Control System Toolbox.

```matlab
open_system('T1')   % optional: inspect the model
script_T1           % tunes PD1–PD3, simulates and runs the design steps
```

## Results

Step references: 0.2 rad on joint 1 at 0.5 s, 0.4 rad on joint 2 at 1.5 s and 0.3 rad on joint 3 at 2.0 s. Controllers tuned with `looptune`, which met the tracking goal (objective 0.98 ≤ 1):

| Joint | Overshoot | Settling time (2 %) | Steady-state error |
|---|---|---|---|
| q1 | 0.0 % | 0.35 s | 0 |
| q2 | 0.9 % | 0.32 s | 0 |
| q3 | 0.0 % | 0.40 s | 0 |

![Joint step responses](resposta_juntas.png)

## Team

Group 4, Laboratório de Controle I (UNESP Sorocaba, 2024): Vinicius Zancheta, Marcos, Daniel and Vitoria.
