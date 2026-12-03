# EEP55C21 Assignment 4: Crazyflie A* navigation

## Status

This implementation provides an independently tested offline path planner, coordinate tools, surface-calibration utilities, non-flying diagnostics and a simulated waypoint/safety state machine. The Assignment 4 brief's pages 22 to 27 were inspected. Physical radio, LPS, flight and laboratory measurements remain outstanding and must be supplied separately.

## Scenario mapping

Figure 8 was inspected. The left B2-style map blocks the lower and middle crossings. The right B3-style map blocks the lower and upper crossings. This implementation names these `B2` and `B3` accordingly. The original grid is restored before every scenario.

Verified offline costs are 25 moves for ORIGINAL, 39 for B2 and 33 for B3. These are measured by A* and independently checked against BFS. The supplied material appears to contain a checklist numbering inconsistency. This implementation follows the inspected Figure 8 and the existing MATLAB implementation: B2 blocks the lower and middle crossings and B3 blocks the lower and upper crossings.

## Design

A* is retained from Assignment 3. Horizontal and vertical unit moves and the Manhattan heuristic remain appropriate for the prescribed maze. Heap entries use `(f, g, -g, r, c)` so lower `f` wins and larger `g` is favoured among equal `f` scores. Stale heap entries are skipped when `g` differs from the stored score.

BFS would also be optimal on this unweighted grid. A* is retained because the assignment requires the Assignment 3 general-purpose approach and goal-directed search remains extensible. Moore movement could offer shorter paths but would introduce corner-cutting and diagonal-clearance concerns. Four-connected movement is the safer, simpler choice.

Grid coordinates use `(r,c)` with row zero at the top. Cell centres use `(c + 0.5)L` and `(16-r-0.5)L` in the grid frame, then rotate and translate into the LPS frame. This is different from Assignment 3's one-based plotting but preserves the same maze.

A valid grid route is not automatically executable. The software additionally requires laboratory-approved cell size, origin, rotation, altitude, flight envelope, drone radius, localisation uncertainty and tracking error. `validate_flight_route` rejects incomplete or insufficient configuration. Its conservative radius sum is deliberately stricter than a nominal clearance value.

Absolute `PositionHlCommander` waypoints are preferable to open-loop relative commands because the route is expressed in the LPS world frame. Python first checks Euclidean position error, telemetry age, settling time and timeout. A fixed sleep or sent command does not prove arrival.

LPS supplies absolute position. The Flow Deck supplies local evidence that the drone is on the expected light route marking. They complement rather than replace each other. A shutter sample alone cannot indicate marking direction.

Calibration uses a median filter over five readings and hysteresis thresholds. The median suppresses isolated noise but introduces at most the filter's smoothing delay. Entry and exit thresholds suppress chatter while avoiding one-sample flip-flopping. `squal` indicates surface-feature reliability and is not used as brightness. Missing readings and low-quality readings return `UNKNOWN`. Saturation is tracked separately; the default policy returns `UNKNOWN`, while an explicit laboratory-approved policy may classify valid saturated readings as DARK.

Obstacles are selected before take-off. The software validates or replans before any flight command. Dynamic detection and search are outside the core scope.

## Installation

From this directory:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

## Offline commands

```powershell
python main.py
python main.py --mode dry-run
python main.py --mode simulate
python -m unittest discover -s tests -v
python plot_routes.py
python calibration_analysis.py --light data/light.csv --dark data/dark.csv --output data/calibration
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface light --duration 60
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface dark --duration 60
python diagnostics.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --duration 10
```

Use only placeholder addresses until the assigned radio address is supplied. Flight mode is intentionally refused by `main.py`.

## Laboratory verification still required

- Assigned Crazyradio URI
- Final cell size and grid origin
- Grid rotation and LPS axis agreement
- Floor-height reference and approved flight altitude
- Approved X/Y/Z flight envelope
- Drone radius, localisation uncertainty and tracking tolerance
- Position tolerance, speed, acceleration and timeout
- Static floor marking and lighting
- Separate light and dark shutter calibration CSV files
- cflib-compatible logging names in installed firmware
- Battery threshold and staff-approved landing/abort procedure

Do not fly until demonstrator approval is recorded in the configuration and the pre-flight checklist is complete.

## Supervised laboratory procedure

1. Ensure the Crazyflie Client is closed and the floor area is clear.
2. Record the assigned radio URI and configure it outside the repository.
3. Run `diagnostics.py` for a stationary check only. Close it before any client or flight session.
4. Verify the LPS estimate matches the known S position and that telemetry is fresh and plausible.
5. Collect separate light and dark non-flying calibration recordings.
6. Run `calibration_analysis.py`, review overlap and classification accuracy, and set entry/exit thresholds.
7. Run `main.py --mode dry-run` and `plot_routes.py` for all three scenarios.
8. Obtain demonstrator approval for the coordinate values, route clearance and floor marking.
9. With staff supervision, adapt the hardware adapter only after these checks pass.
10. Test landing and abort behaviour before route execution.
11. Demonstrate ORIGINAL, B2 and B3 independently from the original map.

A controlled landing must be used whenever radio contact remains available. A verified staff-approved onboard/manual failsafe is required for complete radio loss. Python cannot guarantee landing after radio loss.

## Hardware implementation status

`crazyflie_interface.py` contains the real cflib adapter for `SyncCrazyflie`, telemetry logging and `PositionHlCommander`. It is gated by `preflight.py` and `mission_supervisor.py`. `go_to()` runs the installed blocking cflib call in a worker thread, while the main loop continues polling telemetry and can abort. This is software supervision, not proof of physical flight behaviour.

## Laboratory commands

```powershell
cd Assignment4

# 1. Display planned routes offline
python plot_routes.py

# 2. Run automated tests
python -m unittest discover -s tests -v

# 3. Test Crazyradio without flight
python diagnostics.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --duration 10

# 4. Collect calibration data without motors
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface light --duration 60
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface dark --duration 60

# 5. Analyse calibration and generate plots
python calibration_analysis.py --light data/shutter_light_TIMESTAMP.csv --dark data/shutter_dark_TIMESTAMP.csv --output data/calibration

# 6. Offline dry run and simulated mission
python main.py --mode dry-run --config config.example.json
python main.py --mode simulate --config config.example.json

# 7. Validate and execute a supervised flight
python main.py --mode flight --config lab_config.json

# 8. Plot actual recorded evidence
python plot_flight_data.py --mission data/telemetry.csv --planned data/mission.json --output data/plots
```

Copy `config.example.json` to `lab_config.json` and enter only values measured or approved in the laboratory. Never place a placeholder URI or null coordinate in a configuration used for flight.

## Safety behavior

Flight requires explicit `flight_mode`, demonstrator name and approval, an emergency procedure flag, a valid radio URI, both decks, fresh position and battery telemetry, valid calibration thresholds and a clear approved route. The worker suppresses subsequent commands after abort. Complete radio loss causes the staff-approved onboard or manual failsafe to remain responsible; the Python process cannot guarantee a landing if it cannot transmit.

## Flow Deck calibration

We collected non-flying measurements at 100 ms on 20 November 2026. The light and dark recordings are preserved under `data/calibration/`. The original CSV `label` columns remain `UNCALIBRATED`; the filenames provide the known surface labels for offline analysis. Dark surfaces produced higher shutter readings in these data.

A five-sample median filter reduces isolated noise. Hysteresis prevents repeated boundary chatter. We use candidate entry and exit thresholds of 5000 and 4000 shutter cycles. A state changes to DARK above 5000 and to LIGHT below 4000. The 4620 midpoint is the simple preliminary threshold between the medians.

![Real calibration histogram](assets/calibration_histogram.png)

| Surface | Samples | Median | Mean | Minimum | Maximum | Standard deviation | IQR |
|---|---:|---:|---:|---:|---:|---:|---:|
| Light | 149 | 1049 | 1064.61 | 915 | 1625 | 99.14 | 87 |
| Dark | 149 | 8191 | 7738.74 | 5564 | 8191 | 732.83 | 1441 |

The observed distributions do not overlap and have midpoint threshold 4620. The dark recording contains 105 readings exactly at 8191, 70.47 percent of that recording. These readings are exposure-saturated, but saturation is recorded separately from sensor validity. The saturated readings have squal from 78 to 144 and median 116. The conservative default policy is `UNKNOWN`, so saturated readings do not advance waypoint verification. An optional `accept_saturated_dark=true` policy would classify valid, sufficiently featured saturated readings as DARK while retaining `surface_saturated=true` in telemetry. This policy is not enabled in `config.example.json` and remains subject to laboratory validation at the approved flight altitude. Missing readings and low `squal` readings remain `UNKNOWN` in both policies.

Against the 149 actual samples, the conservative policy produces 149 LIGHT for light and 44 DARK plus 105 UNKNOWN for dark. The candidate saturated-DARK policy produces 149 LIGHT for light and 149 DARK for dark. These are calibration-sample results only, not independently validated flight accuracy.

The candidate thresholds remain preliminary. Flight-altitude validation and surface-transition validation are required. When the waypoint controller settles within position tolerance, the mission advances only after valid filtered telemetry classifies the marking as `LIGHT`. Unreliable or lost marking evidence pauses progression and reaches the bounded abort procedure.

## cflib 0.1.34 hardware review

Telemetry is divided into three independent 100 ms log blocks. The position block contains six floats and uses 24 of the 26-byte payload limit. The surface block contains one 16-bit shutter value and one 8-bit squal value and uses 3 bytes. The battery block contains one float and uses 4 bytes. This avoids one 31-byte block exceeding cflib's payload limit. Position, surface and battery freshness are timestamped independently.

Logging variables are checked with `Toc.get_element_by_complete_name()`. Flow and Loco deck parameters are read separately from `deck.bcFlow2` and `deck.bcLoco`, rather than by mixing grouped TOC entries.

The radio supervisor subscribes to cflib `connection_lost`, `disconnected` and `disconnected_link_error` callbacks. A lost link aborts mission progression. A controlled landing is attempted only while the radio state remains usable. Complete radio loss requires the staff-approved onboard or manual failsafe.

`PositionHlCommander` receives the verified S xy position and an absolute LPS floor-height reference. The flight altitude is an absolute approved Z waypoint, not an extra offset unless the laboratory convention explicitly defines it that way. Stationary localisation is sampled before take-off and must remain plausible and agree with S. The landing and close paths use the approved floor-height reference and never routine motor cutoff.
