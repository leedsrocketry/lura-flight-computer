# LURA Flight Computer Architecture

This project is split into two distinct parts:

1. The onboard firmware (`/onboard`)
2. The ground station (`/ground`)

Some crates within this repo are shared between these two parts (`/proto`).

The onboard flight computer is an STM32-based custom flight computer.
It is responsible for both primary and secondary avionics tasks.

The ground station is a Raspberry Pi that can receive onboard RF transmissions on either
2.4 GHz or 868 MHz. It hosts a web server bound to a self-hosted 5 GHz Wi-Fi access point.
Mobile devices and laptops can connect to this access point to access the web server, which
displays received radio transmissions such as GPS and IMU data.

## Configuration

- **`board.yaml`**: Defines what devices are connected to what peripheral on the STM32 chip.
  - This includes configuration parameters of specific devices such as radios and sensors.
  - This should only need modifying if hardware changes are made.
- **`mission.yaml`**: Defines the behaviour of the computer to adhere to mission paramaters.
  - This includes defining a finite-state-machine for primary avionics behaviour.

The YAML is read at runtime by (`/ground`) so it does not require recompilation. 
This is fine to do as a Raspberry Pi has a lot more computing power and we have Rust's stdlib.

To ensure correctness, the YAML will be parsed using the YAML 1.2 spec.

## Onboard computer

The onboard code is split into two crates:

- **`onboard/core`** (`onboard-core`): hardware-independent `no_std` logic — sensor data processing,
  the mission finite-state-machine and RF framing. It has no Embassy/HAL dependencies, so it is a
  member of the root workspace and is unit-tested on the host with `cargo test`.
- **`onboard/firmware`** (`onboard`): the STM32 binary. Owns everything board-specific — Embassy
  executor and tasks, `embassy-stm32` peripherals, pin assignments, radio/sensor drivers and defmt
  logging — and feeds `onboard-core` through traits such as `onboard_core::rf::Radio`.

The two configuration files are read at compile-time to conditionally compile the necessary drivers,
and define the structures of the finite-state-machine. This reduces runtime overhead on the embedded
microcontroller, and ensures correctness before flashing onto the board.

### Primary Avionics

Behaviour will be defined in `mission.yaml`. 
Arbitrary states can be defined and an initial state is set.

The computer acts based on what state it is currently in, both during and
at the instant the transition happened. For example:

```yaml
states:
  drogue_descent:
    on_enter: [{ fire: 'drogue' }]
    rf_strategy: 'round_robin'
    
  main_descent:
    on_enter: [{ fire: 'main' }]
    rf_strategy: 'round_robin'
    
  splashdown:
    rf_strategy: 'up'
```

- When the computer enters the `drogue_descent` state, it immediately fires the drogue parachute.
- While in the `drouge_descent` state, it uses the RF strategy of `round_robin`.
- When the computer enters the `main_descent` state, it immediately fires the main parachute.
- While in the `main_descent` state, it uses the RF strategy of `round_robin`.
- While in the `splashdown` state, it uses the RF strategy `up`.

Transitions are defined which provide strict rules for when the computer moves
between its states:

```yaml
transitions:
  - from: 'ascent'
    to: 'drogue_descent'
    when: { event: 'apogee' }
  # safety trigger; if drogue hasn't been triggered from above transition after 1290s DEPLOY
  - from: 'ascent'
    to: 'drogue_descent'
    when: { time_in_state: '120s' }
  # trigger main parachute if altitude falls below 300m
  - from: 'drogue_descent'
    to: 'main_descent'
    when: { signal: 'altitude_agl', below: '300m', for: '250ms' }
```

- If the computer is currently in the `ascent` state, and the `apogee` event is fired,
  transition to the `drogue_descent` state.
- If the computer is currently in the `ascent` state, and it has been in that state for
  120 seconds or more, transition to the `drogue_descent` state.
- If the computer is currently in the `drogue_descent` state, and the altitude has been
  below 300 metres for at least 250 milliseconds, transition to the `main_descent` state.

This approach has many benefits:

1. It is very clear for a non-technical person - they could modify it.
2. Doesn't require modification to the Rust code to change mission behaviour.
3. Logically separates sensor processing and apogee detection from behaviour,
   allowing the two systems to be tested separately and developed independently and concurrently.
4. It absolutely prevents some cases of potentially dangerous behaviour;
   - In the example shown above, it is impossible for the drogue parachute to fire until
     it was first in its initial state, transitioned to `ascent`, then detected apogee,
     in that order.

Because `mission.yaml` defines what events and sensors it needs to process, the computer
can optionally skip the work required to process other unused sensor data.

### Radio Transmition
