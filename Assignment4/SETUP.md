# Assignment 4 setup on Windows

This package does not modify the Crazyflie GUI or firmware. Close Crazyflie Client before any Python radio connection.

## 1. Install Python dependencies

Use Python 3.12 or 3.13 and PowerShell:

```powershell
cd Assignment4
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

The dependencies are NumPy, Matplotlib and cflib.

## 2. Run offline work

```powershell
python plot_routes.py
python main.py --mode dry-run --config config.example.json
python main.py --mode simulate --config config.example.json
python -m unittest discover -s tests -v
```

## 3. Configure the radio

Copy `config.example.json` to `lab_config.json`. Replace `radio_uri` with the assigned URI, for example `radio://0/80/2M/ASSIGNED_ADDRESS`. Do not reuse another group's illustrative URI.

## 4. Check the radio without flight

Close Crazyflie Client first:

```powershell
python diagnostics.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --duration 10
```

This mode sends no flight commands.

## 5. Reproduce calibration analysis

```powershell
python calibration_analysis.py --light data/calibration/light_20261120_144935_204199.csv --dark data/calibration/dark_20261120_145031_658054.csv --output data/calibration
python plot_calibration.py --light data/calibration/light_20261120_144935_204199.csv --dark data/calibration/dark_20261120_145031_658054.csv --output assets
```

## 6. Collect additional calibration

Static collection is non-flying:

```powershell
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface light --duration 60 --output data/calibration
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface dark --duration 60 --output data/calibration
python shutter_calibration.py --uri "radio://0/80/2M/ASSIGNED_ADDRESS" --surface validation --duration 60 --output data/calibration
```

Do not set `calibration_validated` until separate measurements confirm the threshold at the approved flight altitude and surface transitions.

## 7. Complete the laboratory configuration

Copy `config.example.json` to `lab_config.json`. Enter only staff-approved or measured values in `coordinates`, `navigation`, `calibration`, `radio_uri`, `demonstrator_name` and `emergency_procedure_verified`. `config.example.json` deliberately leaves physical values unset and has both approval flags false.

## 8. Validate without flight

```powershell
python validate_config.py --config lab_config.json
```

This validates static configuration and route clearance. It does not connect to the Crazyflie.

Hardware pre-flight validation is also performed after the supervised flight command is invoked.

## 9. Execute supervised scenarios

With demonstrator approval and `flight_mode: true` in `lab_config.json`:

```powershell
python main.py --mode flight --config lab_config.json
```

Set `scenario` to `ORIGINAL`, `B2` or `B3` for each independent demonstration. Do not rely on scenario numbering from the checklist. Figure 8 meanings are:

- B2: lower and middle crossings blocked.
- B3: lower and upper crossings blocked.

## 10. Generate plots from actual flight telemetry

```powershell
python plot_flight_data.py --mission data/telemetry.csv --planned data/mission.json --output data/plots
```

The estimated trajectory is an LPS estimate, not independently measured ground truth.
