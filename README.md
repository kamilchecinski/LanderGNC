# Autonomous Rocket Powered-Landing Computer (`lander_gnc`)

A real-time autonomous rocket powered-landing simulator written in **Ada**, adhering to the **Ravenscar** hard real-time profile. It is modeled after a Falcon 9 first-stage **hover-slam (suicide burn)**, the flight computer guides a booster from 1,000 m altitude to a soft vertical touchdown using a throttle-limited bipropellant engine ( modeled after Merlin engine), cold-gas RCS thrusters for horizontal control, triple-redundant altimeters, and an event-driven Black Box recorder.

## Features & Ada Concepts

* **Strong Physical Typing:** Distinct floating-point types for `Mass_Kg`, `RP1_Mass_Kg`, `LOX_Mass_Kg`, `Altitude`, `Velocity_X`, and `Velocity_Y`, plus a constrained `Active_Throttle` subtype (`40 .. 100%`) enforcing the engine's minimum throttle floor.
* **Discriminated (Variant) Records:** Type-safe `Flight_Event` records whose fields vary by `Event_Kind` (`Phase_Change`, `Sensor_Fault`, `Low_Propellant`, `Propellant_Depleted`, `Touchdown_Report`).
* **Bit-Level Representation Clauses:** A 16-bit packed `Hardware_Status.Status_Word` register mapped down to exact bit positions (`for ... use record`) and converted to `Interfaces.Unsigned_16` via `Ada.Unchecked_Conversion`.
* **Triple Modular Redundancy (TMR):** `Sensor_Voter` compares three altimeter channels, isolates single-sensor faults, falls back to a median on total disagreement, and enforces health invariants with quantified `Post` contracts (`for all` / `for some`).
* **Generic Fixed-Capacity Ring Buffer:** A reusable, zero-heap `Ring_Buffers` generic package using circular wrap-around indexing, an overwrite-oldest policy, an overflow counter, and `Pre`/`Post` contracts using `'Old`.
* **Hover-Slam Guidance & Bipropellant Physics:** Closed-form suicide burn deceleration law, 2.36:1 LOX-to-RP-1 mass burn with realistic single-tank flameout, and deadband-controlled cold-gas RCS lateral stabilization.
* **Ravenscar Real-Time Concurrency:** Rate Monotonic periodic tasks, ceiling-locked `protected` objects (`Flight_Bus` and `Flight_Log`), and a sporadic `Black_Box_Task` that sleeps with zero CPU usage on a protected `entry` barrier (`when Has_Items`).

## Project Structure

```text
lander_gnc/
├── alire.toml                  # Alire crate manifest
├── lander_gnc.gpr              # GNAT project file
├── gnat.adc                    # Global pragmas (Ravenscar, Assertion_Policy)
└── src/
    ├── lander_gnc.adb          # Entry point
    ├── lander_types.ads        # Physical types, enums, and Flight_Event variant record
    ├── hardware_status.ads     # 16-bit bit-packed Status_Word telemetry register
    ├── sensor_voter.ads/.adb   # Triple-redundant altimeter voter with Post contracts
    ├── ring_buffers.ads/.adb   # Generic fixed-size circular buffer
    ├── rocket_sim.ads/.adb     # 1D + RCS kinematics, bipropellant burn, fault injection
    ├── guidance.ads/.adb       # Hover-slam state machine and actuator contracts
    ├── flight_log.ads/.adb     # Protected Black Box queue with Ravenscar entry barrier
    ├── flight_bus.ads/.adb     # Protected shared bus for atomic telemetry snapshots
    └── flight_tasks.ads/.adb   # Periodic and sporadic Ravenscar tasks
```

## Task Architecture

| Task | Trigger / Period | Priority | Role |
| :--- | :--- | :---: | :--- |
| `Physics_Task` | Periodic (50 ms) | 20 | Steps `Rocket_Sim`, injects Sensor 2 fault at Tick 120, publishes sensors to `Flight_Bus` |
| `Guidance_Task` | Periodic (100 ms) | 15 | Runs `Sensor_Voter` and `Guidance.Update`, updates commands, pushes events to `Flight_Log` |
| `Black_Box_Task` | Sporadic (`entry Pop`) | 10 | Blocks until an event is pushed, then immediately logs `Flight_Event` alerts |
| `Telemetry_Task` | Periodic (300 ms) | 5 | Captures atomic `Flight_Bus` snapshots and prints live telemetry and packed hex status |

## Prerequisites

* [Alire](https://alire.ada.dev/) (`alr` 2.x) — automatically manages the GNAT compiler (`gnat_native`) and `gprbuild`.

## Build & Run

```bash
alr build
```

Because `gnat.adc` enables `pragma Profile (Ravenscar);` (which uses Linux `SCHED_FIFO` real-time priorities), run the binary with `sudo` on Linux/WSL:

```bash
sudo ./bin/lander_gnc
```

Press `Ctrl+C` to exit after touchdown.

### What to Expect in the Output

1. **Coast (~Ticks 1–85):** The booster freefalls from `1,000 m` at `-80 m/s` while cold-gas `RCS = LEFT` cancels the `12 m/s` horizontal drift.
2. **Landing Burn (~Tick 86):** Required throttle crosses 75%, lighting the Merlin engine (`COAST -> LANDING_BURN`) and flipping the `Engine_Lit` bit in the packed hex `Status` word.
3. **Mid-Burn Sensor Fault (Tick 120):** Altimeter 2 jumps by `+150 m`. `Black_Box_Task` wakes immediately to log the fault, `Sensor_Voter` isolates Channel 2, and the burn continues smoothly.
4. **Touchdown (~Tick 275–280):** The engine cuts right above the pad (`LANDING_BURN -> TOUCHDOWN`), settling softly onto the legs at roughly `-2.7 m/s` with RP-1 and LOX to spare and zero log overflows.