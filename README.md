# INDI Controller for the PX4 Quad-Tailsitter (SITL + Gazebo)

Thesis code: an Incremental Nonlinear Dynamic Inversion (INDI) attitude/rate controller for the
`gz_quadtailsitter` vehicle. It runs as a PX4 module (`tailsitter_indi`) and **replaces
`mc_rate_control` and `fw_rate_control`**. It publishes hover-frame torque/thrust setpoints to the
same `*_virtual_mc` / `*_virtual_fw` topics the stock controllers use, so `vtol_att_control`
(transitions) and `control_allocator` (motor mixing) are untouched.

Tested against PX4-Autopilot `main` at commit `cbc6a6f7abbd`, with the Gazebo (`gz`) simulator.

## Repository layout

```
tailsitter_indi/                  PX4 module (copied into PX4-Autopilot/src/modules/)
px4_changes/
  px4_core_changes.patch          the two edits to stock PX4 files (apply with git apply)
  boards/px4/sitl/default.px4board        patched file, for reference
  ROMFS/px4fmu_common/init.d/rc.vtol_apps patched file, for reference
scripts/
  lissajous_trajectory.py         MAVSDK offboard test flight: 3-D Lissajous figure-8
  plot_ulog_attitude.py           plot and score attitude tracking from a .ulg log
```

## 1. Install into PX4

From the root of this repo:

```bash
cp -r tailsitter_indi ~/PX4-Autopilot/src/modules/
git -C ~/PX4-Autopilot apply "$PWD/px4_changes/px4_core_changes.patch"
```

The patch changes two stock PX4 files:

| File | Change |
|------|--------|
| `boards/px4/sitl/default.px4board` | enables the module in the SITL build |
| `ROMFS/px4fmu_common/init.d/rc.vtol_apps` | if parameter `INDI_EN` = 1, starts `tailsitter_indi` and skips `mc_rate_control` / `fw_rate_control`; otherwise starts the stock controllers |

If the patch does not apply (different PX4 version), make those two small edits by hand; they are
shown in full in `px4_changes/px4_core_changes.patch`.

## 2. Build and run the simulation

```bash
cd ~/PX4-Autopilot
PX4_PARAM_INDI_EN=1 make px4_sitl gz_quadtailsitter
```

`INDI_EN` selects the controller and is read at boot by `rc.vtol_apps`:

| `INDI_EN` | Controller |
|-----------|------------|
| `0` (default) | stock PX4 rate controllers |
| `1` | `tailsitter_indi` |

`PX4_PARAM_<NAME>=<value>` is applied by PX4's SITL startup script before the apps start. Changing
`INDI_EN` needs a restart of PX4. PX4 stores parameters in
`build/px4_sitl_default/rootfs/parameters.bson`, so run `param show INDI_EN` in the `px4>` shell if
you are unsure which controller is active, and pass `PX4_PARAM_INDI_EN=0` to go back to stock.

Check that INDI is the one running (in the `px4>` shell):

```
px4> tailsitter_indi status      # running
px4> mc_rate_control status      # not running
px4> fw_rate_control status      # not running
```

Do **not** run `tailsitter_indi start` by hand: the boot script does it, and two controllers
publishing the same torque topics will fight each other.

Optional: fly in the windy world.

```bash
PX4_GZ_WORLD=windy PX4_PARAM_INDI_EN=1 make px4_sitl gz_quadtailsitter
```

### Tuning

All gains are PX4 parameters (group "Tailsitter INDI") and are re-read while the module is running,
so they can be changed from the `px4>` shell, e.g. `param set INDI_RATE_K_X 12`. Defaults, limits
and descriptions are in `tailsitter_indi/tailsitter_indi_params.yaml`.

| Parameters | Meaning |
|------------|---------|
| `INDI_MC_ATT_{X,Y,Z}`, `INDI_FW_ATT_{R,P,Y}` | attitude gains, multicopter / fixed-wing mode |
| `INDI_RATE_K_{X,Y,Z}` | rate-loop gains |
| `INDI_GI_MC_{X,Y,Z}`, `INDI_GI_FW_{X,Y,Z}` | inverse control effectiveness, multicopter / fixed-wing |
| `INDI_G2_Z` | rotor spin-up effectiveness (hover z) |
| `INDI_ACT_TAU`, `INDI_LPF_HZ` | actuator time constant, synchronised filter cutoff |
| `INDI_FW_TC_EN` | coordinated-turn yaw-rate feed-forward in fixed-wing mode |

## 3. Fly a test trajectory

With PX4 + Gazebo running (step 2), open a second terminal:

```bash
pip install mavsdk pyulog numpy matplotlib
python3 scripts/lissajous_trajectory.py
```

The script connects to PX4 on `udpin://0.0.0.0:14540`, arms, enters Offboard mode at 15 m, flies a
3-D Lissajous figure-8 (A = B = 20 m, C = 10 m, ω = 0.5 rad/s), then returns and lands.

## 4. Logs and plots

PX4 writes one `.ulg` per run to:

```
~/PX4-Autopilot/build/px4_sitl_default/rootfs/log/<YYYY-MM-DD>/<HH_MM_SS>.ulg
```

```bash
ls -lt ~/PX4-Autopilot/build/px4_sitl_default/rootfs/log/$(date +%F)/    # newest first
cp ~/PX4-Autopilot/build/px4_sitl_default/rootfs/log/$(date +%F)/<HH_MM_SS>.ulg ~/logs/indi_nowind.ulg

python3 scripts/plot_ulog_attitude.py --log ~/logs/indi_nowind.ulg
python3 scripts/plot_ulog_attitude.py --log ~/logs/indi_nowind.ulg --start-s 20 --end-s 50   # zoom
```

`plot_ulog_attitude.py` compares `vehicle_attitude` against `vehicle_attitude_setpoint`, writes
`ulog_attitude_plot.png` and `ulog_attitude.csv`, and prints the attitude RMSE (geodesic error, in
degrees) for the selected window. Keep logs outside this repo: they are tens to hundreds of MB, and
`*.ulg` is git-ignored.

## Reverting to stock PX4

Either run with `INDI_EN=0`, or remove the integration completely:

```bash
git -C ~/PX4-Autopilot apply -R "$PWD/px4_changes/px4_core_changes.patch"
rm -rf ~/PX4-Autopilot/src/modules/tailsitter_indi
```
