# Laboratory configuration guide

Copy `config.example.json` to `lab_config.json`. All values marked `null`, false or a placeholder require laboratory verification. The package does not infer or fabricate them.

## Top-level fields

| Field | Units | Purpose | How to obtain | Current value |
|---|---|---|---|---|
| `radio_uri` | Crazyradio URI | Assigned drone link | Record the URI assigned in the laboratory. Do not use another group's URI | Placeholder |
| `scenario` | Name | Independent obstacle scenario | Select ORIGINAL, B2 or B3 from Figure 8 | `ORIGINAL` |
| `flight_mode` | Boolean | Explicitly allows the flight entry point | Set true only after all gates pass and staff approval is given | false |
| `demonstrator_approval` | Boolean | Records demonstrator approval | Ask the demonstrator to confirm immediately before flight | false |
| `demonstrator_name` | Text | Identifies the approving staff member | Staff-entered name | Empty |
| `emergency_procedure_verified` | Boolean | Confirms tested take-off, landing and abort procedure | Demonstrator-supervised verification | false |

## Calibration fields

| Field | Units | Purpose | How to obtain | Current value |
|---|---|---|---|---|
| `light_csv` | File path | Real light-surface recording | Preserve measured CSV | 20 November light file |
| `dark_csv` | File path | Real dark-surface recording | Preserve measured CSV | 20 November dark file |
| `classification_threshold` | shutter cycles | Preliminary midpoint | 4620 from the real medians | 4620 |
| `dark_higher` | Boolean | Dark is higher or lower | Established experimentally | true |
| `entry_dark` | shutter cycles | DARK entry hysteresis | Candidate 5000, verify in laboratory | 5000 |
| `exit_dark` | shutter cycles | DARK exit hysteresis | Candidate 4000, verify in laboratory | 4000 |
| `minimum_squal` | squal unit | Minimum optical-feature quality | Staff-approved surface test | 10 |
| `calibration_validated` | Boolean | Overall calibration approval | Requires flight-altitude and transition validation | false |
| `saturated_limit` | shutter cycles | Recorded sensor upper limit | Observed 8191 in data | 8191 |
| `saturation_policy` | Text | Saturated-reading policy | Default UNKNOWN | `UNKNOWN` |
| `accept_saturated_dark` | Boolean | Enables saturated readings to classify DARK | Only after separate laboratory validation | false |
| `saturation_validated_at_flight_altitude` | Boolean | Proves accepted saturated DARK at flight altitude | Separate approved test | false |
| `saturation_validated_on_transition` | Boolean | Proves accepted policy across surface transitions | Separate approved test | false |

## Coordinate fields

| Field | Units | Purpose | How to obtain | Current value |
|---|---|---|---|---|
| `cell_size_m` | metres | One grid cell | Demonstrator/staff measurement | null |
| `grid_origin_x_m` | metres in LPS x | Bottom-left grid origin | Staff-measured LPS coordinate | null |
| `grid_origin_y_m` | metres in LPS y | Bottom-left grid origin | Staff-measured LPS coordinate | null |
| `grid_rotation_deg` | degrees | Grid-to-LPS rotation | Verify axis directions in LPS | null |
| `floor_height_m` | metres absolute LPS z | Floor or landing reference | Staff-measured LPS coordinate | null |
| `flight_altitude_m` | metres absolute LPS z | Approved waypoint altitude | Staff-approved altitude above floor reference | null |
| `approved_x_range_m` | `[min,max]` metres | X flight envelope | Staff-approved volume | null |
| `approved_y_range_m` | `[min,max]` metres | Y flight envelope | Staff-approved volume | null |
| `approved_z_range_m` | `[min,max]` metres | Z flight envelope | Staff-approved absolute Z volume | null |
| `drone_radius_m` | metres | Physical drone envelope radius | Staff-approved measurement | null |
| `localisation_uncertainty_m` | metres | Position uncertainty allowance | Laboratory/staff estimate | null |
| `tracking_error_m` | metres | Expected tracking error | Staff-supervised test | null |

## Navigation fields

| Field | Units | Purpose | How to obtain | Current value |
|---|---|---|---|---|
| `position_tolerance_m` | metres Euclidean | Waypoint arrival tolerance | Staff-approved test | 0.08 candidate |
| `position_settle_s` | seconds | Minimum position settling time | Staff-approved test | 0.5 |
| `waypoint_timeout_s` | seconds | Per-waypoint limit | Demonstrator approval | 12 |
| `surface_timeout_s` | seconds | Surface-verification wait | Demonstrator approval | 5 |
| `flight_speed_mps` | metres/second | Conservative waypoint velocity | Demonstrator approval | 0.15 candidate |
| `acceleration_mps2` | metres/second squared | Acceleration requirement | Demonstrator approval | 0.2 candidate |
| `maximum_position_age_s` | seconds | Maximum accepted position telemetry age | Logging period plus conservative margin | 0.25 |
| `minimum_battery_v` | volts | Minimum battery for take-off/navigation | Staff-approved threshold | 3.3 candidate |
| `loss_of_marking_timeout_s` | seconds | Marking-loss abort wait | Demonstrator approval | 5 |

Candidate values are software examples, not laboratory approval. The flight gate rejects missing values and requires explicit demonstrator approval.
