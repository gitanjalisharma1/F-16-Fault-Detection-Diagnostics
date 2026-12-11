# F-16 control surface jam diagnosis

Simulation of elevator, aileron and rudder jams on an F-16 model in Simulink.
A Kalman filter produces residuals. Small test inputs (doublets) are added to help tell the faults apart.

**Status: work in progress. See Known issues before using any results.**

## Requirements

MATLAB R2026a with Simulink, Simulink Control Design and Aerospace Blockset.

## How to run

1. Open this folder in MATLAB.
2. Open `Monte_carlo_script.m` and set `MODE`:
   - `smoke`: quick check
   - `healthycal`: threshold calibration on healthy runs
   - `full`: the full sweep
3. Run it. Output goes to a new `F16v4_...` folder.

## Files

| File | Purpose |
|---|---|
| `Monte_carlo_script.m` | Main script |
| `Avionics_Fault_Detection.slx` | Simulink model |
| `get_F16_forces.m` | Aerodynamic forces and moments |
| `load_f16.m` | Loads data when the model starts |
| `load_aerodynamics.m`, `load_F16_params.m` | Data and parameter loaders |
| `F16AeroDataInterpolants.mat` | Aerodynamic tables |
| `trim_baseline_u350.mat` | Trim point at 350 ft/s |
| `find_trim.m` | Trim search |

## Results

Files in `results/` come from an earlier passive version, with no test inputs. The current main script does not produce these columns.

| File | Runs |
|---|---|
| `F16_Isolation_Dataset.csv` | 2500 |
| `F16_Isolation_Dataset_Batch1.xlsx` | 500 |

## Known issues

- Angle of attack and sideslip are converted to degrees twice (model, then `get_F16_forces.m`).
- `load_F16_params.m` returns SI units, but the model uses English units.
- The model does not apply gravity.
- Aileron and rudder terms in `get_F16_forces.m` do not subtract the baseline coefficient.

## Credits

`load_aerodynamics.m` and `load_F16_params.m` were developed by Prof. Raktim Bhattacharya, Texas A&M University.
