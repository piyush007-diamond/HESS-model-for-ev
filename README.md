# HESS-model-for-ev# EV Powertrain Simulation with Hybrid Energy Storage System (HESS)

> **Extension of:** `navin_model` (BEV baseline)
> **Research status:** Ongoing — architecture defined, subsystem modelling in progress.
> This document describes the HESS powertrain architecture derived from the system-level block diagram. It is intended as a living reference and will be updated as subsystem models are implemented.

---

## Table of Contents

1. [What is HESS and Why Does It Matter](#1-what-is-hess-and-why-does-it-matter)
2. [Architectural Differences from the BEV Baseline](#2-architectural-differences-from-the-bev-baseline)
3. [System Architecture and Signal Flow](#3-system-architecture-and-signal-flow)
4. [Subsystem Reference](#4-subsystem-reference)
   - [Drive Cycle](#41-drive-cycle)
   - [Driver Model](#42-driver-model)
   - [Electric Motor and Power Electronics Model](#43-electric-motor-and-power-electronics-model)
   - [Transmission Model](#44-transmission-model)
   - [Longitudinal Vehicle Dynamics Model](#45-longitudinal-vehicle-dynamics-model)
   - [Regenerative Braking Controller and Friction Brake System](#46-regenerative-braking-controller-and-friction-brake-system)
   - [Energy Management System](#47-energy-management-system-ems)
   - [Battery Pack](#48-battery-pack)
   - [Battery Management System](#49-battery-management-system-bms)
   - [DC/DC Controller](#410-dcdc-controller)
   - [Supercapacitor](#411-supercapacitor)
   - [Auxiliary Systems](#412-auxiliary-systems)
5. [Key Signal Dictionary](#5-key-signal-dictionary)
6. [Key Parameters](#6-key-parameters)
7. [EMS Strategy Notes](#7-ems-strategy-notes)
8. [Research Roadmap](#8-research-roadmap)
9. [How to Run](#9-how-to-run)
10. [References](#10-references)

---

## 1. What is HESS and Why Does It Matter

A **Hybrid Energy Storage System (HESS)** combines two or more energy storage technologies — in this case a **lithium-ion battery pack** and a **supercapacitor (SC)** — to exploit the complementary strengths of each:

| Property | Battery pack | Supercapacitor |
|----------|-------------|----------------|
| Energy density | High (~150–250 Wh/kg) | Low (~5–10 Wh/kg) |
| Power density | Moderate (~300–500 W/kg) | Very high (~3000–10 000 W/kg) |
| Cycle life | ~1 000–3 000 cycles | ~500 000+ cycles |
| Charge/discharge speed | Slow (limited by chemistry) | Near-instantaneous |
| Degradation sensitivity | High at high C-rates | Negligible |
| Best role | Steady cruising energy supply | Peak power bursts and regen capture |

By routing **transient power demands** (hard acceleration, regenerative braking pulses) through the supercapacitor and reserving the battery for **steady-state energy delivery**, a HESS architecture:

- Reduces peak C-rate stress on the battery, extending its cycle life.
- Captures high-power regen pulses that a battery alone cannot absorb quickly enough.
- Improves overall system efficiency by reducing internal resistance losses in the battery.
- Enables a smaller, lighter battery pack without sacrificing peak performance.

---

## 2. Architectural Differences from the BEV Baseline

The HESS model retains all subsystems from the BEV baseline (`navin_model`) and adds three new components plus a rearchitected energy path:

| Component | BEV baseline | HESS extension |
|-----------|-------------|----------------|
| Energy storage | Battery pack only | Battery pack + supercapacitor |
| Energy path | Motor → Battery (direct) | Motor → EMS → Battery / SC (split) |
| Regen path | Regen Controller → Battery | Regen Controller → EMS → Battery / SC |
| Battery supervision | Implicit (SoC integration only) | Explicit BMS block with protection logic |
| DC bus management | Not needed | DC/DC controller for SC voltage matching |
| New blocks | — | EMS, BMS, DC/DC Controller, Supercapacitor |

---

## 3. System Architecture and Signal Flow

```
                          ┌─────────────┐
                          │  Auxiliary  │
                          │   systems   │
                          └──────┬──────┘
                     Aux power demand │
                                      ▼
┌───────────┐  Desired  ┌──────────┐  Torque  ┌──────────────────┐  Motor   ┌──────────────┐
│   Drive   │──speed───►│  Driver  │──demand─►│  Motor & power   │──torque─►│ Transmission │
│   cycle   │           │  model   │          │   electronics    │          │    model     │
└───────────┘           └────┬─────┘          └────────┬─────────┘          └──────┬───────┘
                             │ Brake                   │ Regen                     │ Trans.
                             │ demand                  │ braking                   │ torque/speed
                             ▼                         │ force                     ▼
                    ┌─────────────────┐                │              ┌──────────────────────┐
                    │  Regen & fric.  │────────────────┴─────────────►│  Longitudinal vehicle│
                    │   brake ctrl    │  Friction & regen braking     │  dynamics model      │
                    └─────────────────┘  force                        └──────────┬───────────┘
                                                                                 │ Actual speed
                                          Motor power demand / regen             │ (feedback)
                          ┌──────────────────────────────────────────────────────┘
                          ▼
                   ┌─────────────────┐
                   │  Energy mgmt.   │◄── BMS data & control ──────────┐
                   │  system (EMS)   │                                  │
                   └────────┬────────┘                                  │
              ┌─────────────┼──────────────────┐                       │
              │ SC status   │ Batt power        │ DCDC ctrl signal      │
              │ (SoC, V)    │ demand/regen       │                       │
              ▼             ▼                   ▼                       │
   ┌──────────────┐  ┌─────────────┐  ┌──────────────┐         ┌───────┴──────┐
   │Supercapacitor│◄─│  DC/DC ctrl │  │ Battery pack │──SoC,V─►│     BMS      │
   └──────────────┘  └─────────────┘  └─────────────-┘  ,I     └──────────────┘
        SC pwr/regen ─►              ◄─ Batt pwr/regen
```

**Primary energy flow (motoring):**
Drive Cycle → Driver Model → Motor → Transmission → Vehicle Dynamics
↳ Motor requests electrical power from EMS
↳ EMS splits request: battery supplies baseline, SC supplies transient spike
↳ DC/DC converter steps SC voltage to match DC bus

**Primary energy flow (regenerative braking):**
Vehicle Dynamics → Regen Controller → Motor (generating) → EMS
↳ EMS directs recovered power to SC first (fast absorption), overflow to battery
↳ Excess beyond both storage capacities diverted to friction brakes

---

## 4. Subsystem Reference

### 4.1 Drive Cycle

Identical to the BEV baseline. A 1-D lookup table outputs reference vehicle speed `Vel_Ref` (m/s) as a function of simulation time. Standard cycles (WLTP, UDDS, FTP-75, custom) are stored as time–speed vectors in the workspace and loaded by `init_params_hess.m`.

**Output:** `Vel_Ref` (m/s) → Driver Model

---

### 4.2 Driver Model

Identical to the BEV baseline. A PID controller closes the velocity tracking loop and separates the signed control output into mutually exclusive accelerator and brake pedal commands.

**Inputs:** `Vel_Ref`, `Vel_Actual`
**Outputs:** `Accel_Cmd` (0–1), `Brake_Cmd` (0–1)

Internal logic summary: velocity error → PID → saturation → sign-based switch. Positive output → `Accel_Cmd`. Negative output (negated) → `Brake_Cmd`. Both are always ≥ 0 and never simultaneously non-zero.

---

### 4.3 Electric Motor and Power Electronics Model

Identical to the BEV baseline with one change: the electrical power output `P_elec` now routes to the **EMS** rather than directly to the battery pack. This is the key architectural boundary between the BEV and HESS models.

**Inputs:** `T_demand` (summed accel + regen torque commands), `Speed_rads` (motor shaft speed)
**Outputs:** `T_actual` (N·m), `P_elec` (W) → EMS

Internal logic: speed-dependent torque limit via `Max_Torque_Map` → clamped torque × speed = `P_mech` → efficiency map `Eff_Map` (2-D: speed × torque) determines electrical power. Motoring: `P_elec = P_mech / η`. Generating: `P_elec = P_mech × η` (negative, representing power returned to bus).

---

### 4.4 Transmission Model

Identical to the BEV baseline. Purely algebraic single-speed gearbox.

**Inputs:** `Motor_Torque`, `Veh_Speed`
**Outputs:** `Tractive_Force` (N), `Motor_Speed` (rad/s)

Gains: `Calc_Force = GearRatio / WheelRadius`, `Calc_Motor_Speed = GearRatio / WheelRadius`.

---

### 4.5 Longitudinal Vehicle Dynamics Model

Identical to the BEV baseline. Point-mass Newton's second law model integrating net longitudinal force to produce velocity and distance.

**Inputs:** `F_Tractive` (N), `F_Brake` (N)
**Outputs:** `Velocity` (m/s), `Distance` (m)

Road loads: aerodynamic drag `= 0.5 × ρ × Cd × Af × V²`, rolling resistance `= m × g × Crr`. Both subtracted from tractive force before integration through `Inv_Mass`.

---

### 4.6 Regenerative Braking Controller and Friction Brake System

Identical to the BEV baseline in structure, but the available regen force calculation now accounts for the combined absorption capacity of both the battery and supercapacitor as communicated by the EMS. In the HESS model, `P_regen_max` is a dynamic signal from the EMS rather than a fixed constant, allowing real-time adjustment based on the current SoC of both storage units.

**Inputs:** `Brake_Cmd`, `Velocity`, `SoC` (composite or battery SoC from EMS)
**Outputs:** `T_regen_cmd` (N·m, to motor), `F_friction` (N, to vehicle dynamics)

Internal logic:
1. `F_demand = Brake_Cmd × F_demand_gain`
2. `F_avail = (P_regen_max / max(V, V_min)) × Speed_Factor(V) × SoC_Factor(SoC)`
3. `F_regen = min(F_demand, F_avail)`
4. `F_friction = F_demand − F_regen`
5. `T_regen_cmd = F_regen × WheelRadius / GearRatio`

---

### 4.7 Energy Management System (EMS)

**This is the central new block of the HESS architecture.**

The EMS receives the total electrical power demand from the motor (`P_motor`), the auxiliary load (`P_aux`), and state feedback from both storage units. It then computes how much power each storage unit should supply or absorb.

**Inputs:**
- `P_motor` — motor electrical power demand/regen (W); signed: positive = discharge, negative = regen
- `P_aux` — auxiliary systems power demand (W); always positive
- `SoC_batt`, `V_batt`, `I_batt` — battery status from BMS
- `SoC_sc`, `V_sc` — supercapacitor status

**Outputs:**
- `P_batt_demand` — power command to battery pack (W)
- `P_sc_demand` — power command to DC/DC controller → supercapacitor (W)
- `DCDC_ctrl` — control signal to the DC/DC converter (duty cycle or current reference)

**EMS power balance:**

```
P_total = P_motor + P_aux

P_total = P_batt + P_sc    (at every timestep)
```

**Splitting strategy (rule-based baseline — to be extended):**

The baseline strategy implemented in the model is a **rule-based low-pass filter** approach:

- The battery supplies the **low-frequency component** of `P_total` (steady-state demand).
- The supercapacitor supplies the **high-frequency component** (transient peaks and regen pulses).
- A first-order low-pass filter with time constant `τ_EMS` separates the two:

```
P_batt = LPF(P_total, τ_EMS)
P_sc   = P_total − P_batt
```

The time constant `τ_EMS` is a tunable parameter. Larger values push more transient load to the SC; smaller values let the battery follow faster dynamics.

**Protection limits applied by EMS:**
- `P_batt` is clamped to `[−P_batt_regen_max, P_batt_discharge_max]`
- `P_sc` is clamped based on `V_sc` limits communicated from the DC/DC model
- If `SoC_batt > SoC_batt_max`, battery charging is inhibited; regen diverted to SC or friction
- If `SoC_sc > SoC_sc_max`, SC charging is inhibited; regen diverted to battery or friction

**Future EMS strategies (research scope):**
- Fuzzy logic controller
- Model Predictive Control (MPC) with drive cycle preview
- Pontryagin's Minimum Principle (PMP) — offline optimal benchmark
- Reinforcement Learning (RL) — adaptive online strategy

---

### 4.8 Battery Pack

Identical to the BEV baseline (first-order RC Thevenin equivalent circuit model), except the power input now comes from the EMS (`P_batt_demand`) rather than directly from the motor.

**Inputs:** `P_batt_demand` (W), `P_aux` — note: in the HESS, `P_aux` may be routed through the EMS before reaching the battery; implementation detail TBD.
**Outputs:** `SoC_batt` (0–1), `V_term_batt` (V), `I_batt` (A) → BMS

Internal model: open-circuit voltage `V_oc(SoC)` − ohmic drop `I × R0(SoC)` − RC polarisation voltage `V1` = terminal voltage `V_term`. SoC integrated from coulomb counting: `dSoC/dt = −I / (3600 × Q_nom)`.

---

### 4.9 Battery Management System (BMS)

**New block in HESS.** The BMS is the supervisory monitor for the battery pack. In the BEV baseline, battery protection was implicit (SoC limits inside the battery block). In the HESS, the BMS is an explicit block that communicates battery health status to the EMS and provides protection commands.

**Inputs:** `SoC_batt`, `V_term_batt`, `I_batt` (from Battery Pack)
**Outputs:** `BMS_data` → EMS, protection commands (cell balancing, thermal, over-current flags)

**Functions modelled:**
- **SoC estimation:** Coulomb counting (primary), optionally extended Kalman filter (EKF) for correction.
- **State of Health (SoH) monitoring:** Tracks capacity fade over cycles (research extension).
- **Protection logic:** Flags over-voltage (`V > V_max`), under-voltage (`V < V_min`), over-current (`|I| > I_max`), and over-temperature (if thermal model present). These flags are sent to the EMS to restrict power commands.
- **Cell balancing:** Passive or active balancing logic (modelled as a binary enable signal in the current implementation).

**BMS data packet to EMS:**

```
BMS_data = {SoC_batt, V_term_batt, I_batt, OV_flag, UV_flag, OC_flag}
```

---

### 4.10 DC/DC Controller

**New block in HESS.** The supercapacitor terminal voltage varies significantly with its SoC (since `V_sc = Q_sc / C_sc`, which drops as charge is depleted). The DC/DC converter steps this variable voltage up or down to match the fixed DC bus voltage required by the motor inverter and battery.

**Inputs:** `DCDC_ctrl` — control signal from EMS (target current or duty cycle), `V_sc` — supercapacitor terminal voltage
**Outputs:** `P_sc_actual` — actual power delivered/absorbed by supercapacitor (W)

**Model type:** The DC/DC is currently modelled as an **ideal power converter with efficiency factor `η_dcdc`**:

```
P_sc_actual = P_sc_demand × η_dcdc     (discharging)
P_sc_actual = P_sc_demand / η_dcdc     (charging)
```

A fixed efficiency of `η_dcdc = 0.95` is used in the baseline. A switching-model or averaged small-signal model can replace this for more detailed power electronics research.

**Current/voltage limits enforced:**
- SC current limited to `|I_sc| ≤ I_sc_max`
- SC voltage bounded to `[V_sc_min, V_sc_max]` — operation below `V_sc_min` is prevented as usable energy drops to zero

---

### 4.11 Supercapacitor

**New block in HESS.** Models the supercapacitor pack as an ideal capacitor with series resistance (RC model — simpler than the battery ECM since supercapacitor dynamics are primarily capacitive, not electrochemical).

**Inputs:** `P_sc_demand` (W, from DC/DC controller)
**Outputs:** `SoC_sc` (0–1), `V_sc` (V) → EMS and DC/DC Controller

**Model equations:**

The supercapacitor is modelled as a series combination of capacitance `C_sc` and equivalent series resistance `R_esr`:

```
I_sc   = P_sc_demand / V_sc          (current from power demand)
V_sc   = V_sc_oc − I_sc × R_esr     (terminal voltage)
dV_sc_oc/dt = I_sc / C_sc           (capacitor voltage dynamics)
SoC_sc = (V_sc_oc − V_sc_min) / (V_sc_max − V_sc_min)
```

Note: unlike a battery, SoC of a supercapacitor maps directly and linearly to terminal voltage — no lookup table required for `V_oc(SoC)`.

**Energy stored:**

```
E_sc = 0.5 × C_sc × (V_sc² − V_sc_min²)    (usable energy in Joules)
```

Only energy above `V_sc_min` is usable because the DC/DC converter has a minimum input voltage requirement.

---

### 4.12 Auxiliary Systems

Identical to the BEV baseline. Represents fixed auxiliary electrical loads (HVAC, lighting, power steering, infotainment). Currently modelled as a constant power sink `P_aux` (W) that is added to motor electrical demand before being processed by the EMS.

**Output:** `P_aux` (W) → EMS

In future work, `P_aux` can be replaced with a dynamic thermal load model that varies with cabin temperature setpoint and ambient conditions.

---

## 5. Key Signal Dictionary

| Signal | From | To | Unit | Description |
|--------|------|----|------|-------------|
| `Vel_Ref` | Drive Cycle | Driver Model | m/s | Reference speed from drive cycle |
| `Vel_Actual` | Vehicle Dynamics | Driver Model | m/s | Measured vehicle speed (feedback) |
| `Accel_Cmd` | Driver Model | Motor | 0–1 | Normalised accelerator command |
| `Brake_Cmd` | Driver Model | Regen Controller | 0–1 | Normalised brake pedal command |
| `T_demand` | Motor | — | N·m | Total torque demand (accel + regen) |
| `T_actual` | Motor | Transmission | N·m | Torque delivered after limits |
| `P_elec` | Motor | EMS | W | Electrical power demand (signed) |
| `P_aux` | Auxiliary Systems | EMS | W | Auxiliary power demand |
| `P_total` | EMS (internal) | — | W | Total power demand |
| `P_batt_demand` | EMS | Battery Pack | W | Power command to battery (signed) |
| `P_sc_demand` | EMS | DC/DC Controller | W | Power command to SC (signed) |
| `DCDC_ctrl` | EMS | DC/DC Controller | — | Converter control reference |
| `SoC_batt` | Battery Pack | BMS, EMS | 0–1 | Battery state of charge |
| `V_term_batt` | Battery Pack | BMS | V | Battery terminal voltage |
| `I_batt` | Battery Pack | BMS | A | Battery current (+ = discharge) |
| `BMS_data` | BMS | EMS | struct | SoC, V, I, protection flags |
| `SoC_sc` | Supercapacitor | EMS | 0–1 | Supercapacitor state of charge |
| `V_sc` | Supercapacitor | EMS, DC/DC | V | SC terminal voltage |
| `T_regen_cmd` | Regen Controller | Motor | N·m | Regen torque command (negative) |
| `F_friction` | Regen Controller | Vehicle Dynamics | N | Friction brake force |
| `Tractive_Force` | Transmission | Vehicle Dynamics | N | Wheel-level traction force |
| `Motor_Speed` | Transmission | Motor | rad/s | Motor shaft speed |

---

## 6. Key Parameters

All parameters defined in `init_params_hess.m`.

### Vehicle and Mechanical

| Parameter | Symbol | Typical Value | Unit |
|-----------|--------|--------------|------|
| Vehicle mass | `m_veh` | 1800 | kg |
| Drag coefficient | `Cd` | 0.28 | — |
| Frontal area | `Af` | 2.4 | m² |
| Rolling resistance | `Crr` | 0.012 | — |
| Wheel radius | `r_wheel` | 0.33 | m |
| Gear ratio | `GR` | 9.5 | — |

### Motor

| Parameter | Symbol | Typical Value | Unit |
|-----------|--------|--------------|------|
| Peak motor power | `P_motor_max` | 150 | kW |
| Motor efficiency (fixed fallback) | `eta_motor` | 0.90 | — |

### Battery Pack

| Parameter | Symbol | Typical Value | Unit |
|-----------|--------|--------------|------|
| Nominal capacity | `Q_nom_batt` | 50 | Ah |
| Initial SoC | `SoC_batt_init` | 0.90 | — |
| Max SoC (charge limit) | `SoC_batt_max` | 0.95 | — |
| Min SoC (discharge limit) | `SoC_batt_min` | 0.15 | — |
| Max discharge power | `P_batt_max_dis` | 100 | kW |
| Max regen power | `P_batt_max_chg` | 60 | kW |

### Supercapacitor

| Parameter | Symbol | Typical Value | Unit |
|-----------|--------|--------------|------|
| Capacitance | `C_sc` | 100 | F |
| Max voltage | `V_sc_max` | 48 | V |
| Min voltage (usable) | `V_sc_min` | 24 | V |
| ESR | `R_esr_sc` | 0.005 | Ω |
| Initial SoC | `SoC_sc_init` | 0.80 | — |
| Max current | `I_sc_max` | 500 | A |

### DC/DC Converter

| Parameter | Symbol | Typical Value | Unit |
|-----------|--------|--------------|------|
| Efficiency | `eta_dcdc` | 0.95 | — |
| Max power | `P_dcdc_max` | 30 | kW |

### EMS

| Parameter | Symbol | Typical Value | Unit |
|-----------|--------|--------------|------|
| LPF time constant | `tau_EMS` | 5 | s |
| Auxiliary load | `P_aux` | 1500 | W |

---

## 7. EMS Strategy Notes

The EMS is the primary **research variable** in this project. The baseline low-pass filter strategy is a well-understood reference, but it is not optimal. The following strategies are planned for comparison:

**Baseline — Low-pass filter (LPF):**
Simple, causal, real-time implementable. `τ_EMS` is the only tuning knob. Does not account for future power demands or SoC constraints directly.

**Rule-based with SoC correction:**
Adds SoC-dependent correction terms that push more load to the SC when `SoC_sc` is high and more to the battery when `SoC_sc` is low. Maintains the LPF as the base split but modifies the output with piecewise linear correction gains.

**Fuzzy logic:**
Membership functions defined over `P_demand`, `SoC_batt`, and `SoC_sc`. Output is the SC power fraction. More flexible than rule-based and handles non-linearity without a plant model.

**Model Predictive Control (MPC):**
Uses a short prediction horizon (typically 5–30 s) and a simplified power demand preview (e.g., from GPS-based speed prediction or look-ahead from the drive cycle). Minimises a cost function balancing battery stress (C-rate squared) and SC SoC deviation.

**Offline benchmark — Pontryagin's Minimum Principle (PMP):**
Assumes full knowledge of the drive cycle. Computes the globally optimal power split using the Hamiltonian. Used as a performance ceiling — not implementable in real time, but gives the best possible result to compare all other strategies against.

**Performance metrics for strategy comparison:**

```matlab
% Battery cycle stress (C-rate RMS — lower is better)
C_rate_rms = rms(out.i_batt / Q_nom_batt);

% SC utilisation (fraction of SC capacity used)
SC_util = (SoC_sc_init - out.soc_sc(end)) / SoC_sc_init;

% Energy consumption (kWh per 100 km)
E_consumed = trapz(out.sim_time, max(out.p_batt, 0)) / 3.6e6;
dist_km = out.distance(end) / 1000;
E_per_100km = E_consumed / dist_km * 100;

% Regen recovery efficiency
E_regen = trapz(out.sim_time, abs(min(out.p_elec, 0))) / 3.6e6;
E_regen_captured = trapz(out.sim_time, abs(min(out.p_batt + out.p_sc, 0))) / 3.6e6;
eta_regen = E_regen_captured / E_regen;
```

---



---

## 8. How to Run

```matlab
% 1. Navigate to the project folder
cd('path/to/navin_model_hess')

% 2. Load HESS parameters into workspace
run('init_params_hess.m')

% 3. Open and simulate
open_system('navin_model_hess')
sim('navin_model_hess')

% 4. Compare EMS strategies
strategies = {'LPF', 'RuleBased', 'Fuzzy'};
for k = 1:length(strategies)
    EMS_strategy = strategies{k};   % switch in init_params
    run('init_params_hess.m')
    results.(strategies{k}) = sim('navin_model_hess');
end
```

---



*This README is part of ongoing research. Architecture, parameters, and EMS strategies will be updated as the model develops.*
