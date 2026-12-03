# Laboratory checklist

Complete this checklist in order. No item grants permission to fly by itself. A demonstrator must approve the final flight.

## 1. Before entering the flight area

- [ ] Close Crazyflie Client and any existing radio process.
- [ ] Inspect propellers, motors, battery, antenna and both decks.
- [ ] Clear people, bags and loose objects from the designated flight volume.
- [ ] Confirm the staff-approved take-off, landing, abort and communication-loss procedures.
- [ ] Record the assigned Crazyradio URI and a spare landing area.

## 2. Connection diagnostics

```powershell
cd Assignment4
python diagnostics.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --duration 10
```

- [ ] Connection succeeds.
- [ ] No lost-packet or packet-loss error is present.
- [ ] Position, battery, shutter and squal variables are available in the actual firmware TOC.
- [ ] Close diagnostics before any client or other radio process uses the drone.

## 3. Stationary LPS check

```powershell
python main.py --mode simulate
```

Use the hardware diagnostics output and the LPS display only to verify the following:

- [ ] Flow Deck V2 is detected.
- [ ] Loco Positioning Deck is detected.
- [ ] Six-anchor LPS configuration was supplied by staff and unchanged.
- [ ] Position estimate is stable while stationary.
- [ ] Position estimate agrees with the marked S cell.
- [ ] Battery voltage is above the approved minimum.

## 4. Surface calibration, non-flying

Place the drone stationary above the actual floor marking at the approved test height. Motors remain off.

```powershell
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface light --duration 60
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface dark --duration 60
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface validation --duration 60
python calibration_analysis.py --light data/shutter_light_TIMESTAMP.csv --dark data/shutter_dark_TIMESTAMP.csv --output data/calibration
```

- [ ] Separate light and dark recordings exist.
- [ ] Histograms show little or no overlap.
- [ ] Median and IQR are recorded.
- [ ] Shutter ordering is experimentally determined.
- [ ] Entry and exit thresholds are chosen conservatively.
- [ ] Separate validation accuracy is recorded where available.
- [ ] Set `calibration_validated` to `true` only after demonstrator approval.

## 5. Configure `config.example.json`

Copy it to `lab_config.json`, enter only verified laboratory values and keep `flight_mode: false` until the supervised procedure begins.

| Value | Obtain it from | Enter in |
|---|---|---|
| Radio URI | Assigned Crazyradio and printed URI on drone | `radio_uri` |
| Scenario | Selected ORIGINAL, B2 or B3 | `scenario` |
| B2 geometry | Staff floor map: lower and middle crossings blocked | Scenario name only |
| B3 geometry | Staff floor map: lower and upper crossings blocked | Scenario name only |
| Cell side length | Demonstrator measurement | `coordinates.cell_size_m` |
| Grid origin | Measured LPS world coordinate at bottom-left grid corner | `coordinates.grid_origin_x_m/y_m` |
| Grid rotation | Measured LPS-to-grid rotation | `coordinates.grid_rotation_deg` |
| Floor reference | Staff/LPS measurement | `coordinates.floor_height_m` |
| Flight altitude | Demonstrator approval | `coordinates.flight_altitude_m` |
| Approved X/Y/Z envelope | Demonstrator approval | `coordinates.approved_*_range_m` |
| Drone radius | Physical drone measurement plus staff margin | `coordinates.drone_radius_m` |
| Localisation uncertainty | Staff estimate or stationary test | `coordinates.localisation_uncertainty_m` |
| Tracking error | Staff-supervised verification | `coordinates.tracking_error_m` |
| Position tolerance | LPS accuracy and demonstrator approval | `navigation.position_tolerance_m` |
| Settling time | Flight tests and demonstrator approval | `navigation.position_settle_s` |
| Waypoint timeout | Demonstrator approval | `navigation.waypoint_timeout_s` |
| Surface timeout | Demonstrator approval | `navigation.loss_of_marking_timeout_s` |
| Flight speed | Conservative supervised setting | `navigation.flight_speed_mps` |
| Acceleration constraint | Demonstrator approval | `navigation.acceleration_mps2` |
| Maximum telemetry age | Based on 100 ms logging and margin | `navigation.maximum_position_age_s` |
| Minimum battery | Staff-approved battery threshold | `navigation.minimum_battery_v` |
| Threshold, dark ordering | Calibration analysis | `calibration.*` |
| Entry/exit thresholds | Histograms and hysteresis review | `calibration.entry_dark/exit_dark` |
| Demonstrator name | Demonstrator | `demonstrator_name` |
| Demonstrator approval | Verbal approval immediately before flight | `demonstrator_approval` |
| Emergency procedure | Staff demonstration | `emergency_procedure_verified` |

## 6. Offline validation

```powershell
python main.py --mode dry-run --config lab_config.json
python plot_routes.py
python -m unittest discover -s tests -v
```

The route cost must be 25 for ORIGINAL, 39 for B2 and 33 for B3 using the laboratory grid convention. Record any discrepancy for the demonstrator rather than changing the map silently.

## 7. Pre-flight confirmation

- [ ] Recheck propellers and deck connections.
- [ ] Confirm the physical floor marking matches the planned white route.
- [ ] Confirm the selected scenario obstacles are present before take-off.
- [ ] Confirm there are no loose objects or people inside the flight volume.
- [ ] Confirm the radio is connected and telemetry is fresh.
- [ ] Confirm LPS estimate is at S.
- [ ] Confirm both decks and battery are adequate.
- [ ] Confirm entry/exit thresholds are reliable.
- [ ] Confirm take-off, controlled landing and packet-loss abort procedures.
- [ ] Set `flight_mode: true` only immediately before approved flight.

## 8. Supervised flight

```powershell
python main.py --mode flight --config lab_config.json
```

- [ ] Demonstrator remains in control of the emergency procedure.
- [ ] Software reports pre-flight gate failure and does not take off if any gate fails.
- [ ] ORIGINAL route is demonstrated independently.
- [ ] B2 route is demonstrated independently from a freshly restored original map.
- [ ] B3 route is demonstrated independently from a freshly restored original map.
- [ ] Marking loss is demonstrated and produces a bounded abort or controlled landing.
- [ ] Complete radio loss is handled with the staff-approved onboard or manual failsafe, not assumed to be guaranteed by Python.

## 9. Evidence after each flight

- [ ] Save selected scenario and grid path.
- [ ] Save physical waypoints.
- [ ] Save estimated LPS trajectory. Label it estimated, not ground truth.
- [ ] Save timestamps and position errors.
- [ ] Save raw shutter, filtered shutter, squal and classification.
- [ ] Save threshold values and calibration JSON.
- [ ] Save waypoint completion events and settling time.
- [ ] Save termination reason.
- [ ] Generate plots only from actual recorded data.

## 10. Evidence plots

```powershell
python plot_flight_data.py --mission data/telemetry.csv --planned data/mission.json --output data/plots
```

Physical demonstration is complete only when the demonstrator observes and records the result. This software does not establish a successful flight until laboratory evidence exists.
