# Effect of Vehicle Size on Planner and Controller Performance in LiDAR-Based Agricultural Robot Navigation

Simulation code, per-mission results and analysis script for the article of the same title
(A. Sobitov, H. Güçlü, Bursa Uludağ University).

The study compares two global planners (RRT\*, D\* Lite) and two path-tracking controllers
(Pure Pursuit, linear tracking-error MPC) on a small 4WD skid-steer robot (0.255 m) and a medium
robot with the dimensions of a Clearpath Husky A200 (0.99 m). Each robot navigates unknown
50 m × 50 m fields with 5, 10 or 15 % obstacle cover, building its map online from a simulated
2D LiDAR. All 8 vehicle–planner–controller combinations run on the same 90 fields (720 missions).

## Repository structure

| Folder | Contents |
|---|---|
| `matlab/` | Complete simulator, written from scratch in MATLAB (no toolboxes) |
| `matlab/ayarlar/` | Vehicle parameters (`arac_parametreleri.m`) and scenario settings (`senaryo_ayar.m`) |
| `matlab/ortam/` | Field generator, obstacle rasterisation, inflation, reachability analysis, plotting |
| `matlab/planlayici/` | RRT\* (`rrt_yildiz.m`), D\* Lite (`dstar_lite.m`), line-of-sight simplification |
| `matlab/kontrol/` | Pure Pursuit and MPC (`kontrol_adim.m`, `kontrol_ayar.m`), reference preparation |
| `matlab/model/` | Differential-drive kinematics with first-order motor lag, RK4 integration, wheel saturation |
| `matlab/sensor/` | LiDAR ray casting with range-proportional noise, log-odds occupancy mapping |
| `matlab/sim/` | Single mission (`tek_kosu.m`) and resumable batch experiment (`toplu_deney.m`) |
| `results/experiment_results.csv` | One row per mission, 720 rows (column dictionary below) |
| `analysis/analysis_and_figures.py` | Statistical tests and the result figures of the article |

Code comments and identifiers are in Turkish; the main names are explained below.

## Reproducing the results

**Simulation (MATLAB R2026a, no toolboxes required; Parallel Computing Toolbox optional):**

```matlab
cd matlab
calistir_deney          % set DENEME = false inside the file for the full 720-mission run
```

The full run takes about 110 minutes on a single core. Results are written to `matlab/sonuclar/`
and the run resumes where it stopped if interrupted. The scripts `test_asama1.m` … `test_asama4.m`
reproduce the illustrative figures (fields, planner demo, controller test, example missions).

**Statistics and figures (Python 3 with numpy, pandas, scipy, statsmodels, matplotlib):**

```bash
python analysis/analysis_and_figures.py results/experiment_results.csv
```

This writes `stats_tests.csv` and the figures next to the script.

Random seeds: each field is generated with `rng(seed*100 + attempt - 1)`, seeds 1–30 per density.
MATLAB and GNU Octave use different random-number streams, so fields generated in Octave differ.

## Column dictionary (`results/experiment_results.csv`)

| Column | Meaning |
|---|---|
| `yogunluk` | Obstacle density: `dusuk` = 5 %, `orta` = 10 %, `yuksek` = 15 % |
| `tohum` | Field seed (1–30) |
| `arac` | Vehicle: `kucuk` = small (0.255 m), `orta` = medium (0.99 m) |
| `plan_tur` | Planner: `rrtstar`, `dstarlite` |
| `kont_tur` | Controller: `purepursuit`, `mpc` |
| `durum` | Outcome: `basari` success, `eksik` incomplete, `carpisma` collision, `zaman_asimi` time-out |
| `basari_erisilebilir` | 1 if all waypoints reachable for this vehicle were reached without collision (success metric of the article) |
| `carpisma` | 1 if a collision occurred |
| `ulasilan`, `atlanan` | Waypoints reached / skipped |
| `atla_yolyok`, `atla_sikisma` | Waypoints skipped because no path was found on the online map / because the robot was stuck |
| `harita_hedef_erisim` | Waypoints reachable for this vehicle on the ground-truth map |
| `gorev_sure` | Mission time (s) |
| `yol_L`, `tur_L` | Distance travelled / straight-line tour length (m) |
| `yol_oran` | Path length ratio = `yol_L / tur_L` |
| `sure_oran` | Mission time × v_max / tour length |
| `n_plan`, `n_kesildi` | Number of planner calls / number of path blockages |
| `plan_top`, `plan_max`, `plan_ort` | Total / longest / mean planning time per mission (s) |
| `rmse_ey`, `max_ey` | RMS / maximum lateral tracking error (m) |
| `ey_W` | RMS lateral error divided by track width |
| `rmse_epsi` | RMS heading error (deg) |
| `efor` | Steering effort Σω²Δt |
| `hiza_oran` | Fraction of time in the in-place alignment mode |
| `hesap_ms` | Controller computation time per control step (ms) |
| `min_aciklik` | Minimum clearance between vehicle centre and obstacles (m) |
| `harita_serbest`, `harita_doluluk` | Free-space fraction and obstacle cover of the field |
| `hayalet_oran` | Fraction of mapped obstacle cells with no real obstacle within 0.15 m |
| `duvar_s` | Wall-clock time of the mission (s) |

## Licence

Code: MIT licence (see `LICENSE`). Data in `results/`: CC BY 4.0.

## Citation

If you use this code or data, please cite the article (full reference to be added on publication).
