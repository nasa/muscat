---
name: muscat-new-mission
description: Build a new MuSCAT mission simulation (MATLAB) from a mission concept - folder layout, mission initialization file, mission-specific functions, test phases and checks. Covers Earth Science (including multi-spacecraft formations, constellations and proximity operations), Astrophysics (space telescopes) and Planetary (orbiters, flyby tours, and Planetary Defense). Use when asked to create, set up or extend a MuSCAT mission.
---

# Building a New Mission in MuSCAT

This guide is both a human-readable manual and a Claude Code skill. To use it as a skill, copy it to
`.claude/skills/muscat-new-mission/SKILL.md` in the workspace that holds `MuSCAT_Matlab_v2`.

It distils the patterns of the existing MuSCAT mission simulations. It is anonymized on purpose: it describes
mission *archetypes*, not specific missions, and every number in it is a generic example or a typical range.

Placeholders used below:
- `<Name>`: the mission name, e.g. `MyMission` (no spaces, see Pitfalls).
- `<Name>_<Role>`: a per-spacecraft role suffix when the spacecraft of one mission behave differently (e.g. `<Name>_DS` for a daughtership).
- `i_SC`: spacecraft index. `i_HW`: hardware index. `i_GS`: ground-station index.

---

## 0. Ground rules

1. **Plan first, build after approval.** Read the source documents, write a short plan (archetype, spacecraft,
   modes, hardware list, orbit source, test phases, open questions), and get the user's approval before writing code.
2. **Never edit the core (`MuSCAT_Matlab_v2`) to make a mission work.** Put everything in the mission folder and use
   the `'mission specific'` hooks (Section 4). If a core change is really needed (a bug, a missing feature), stop
   and ask the user, and describe it as a separate core fix.
3. **Every number needs a source.** Tag each value in a comment:
   - a short source tag (`pg12` for a slide deck, `XLSX <sheet>` or `(Excel: C106)` for a spreadsheet, `doc §3.2`), or
   - `ASSUMPTION: <reason>` when it is not in a source, or
   - the formula when it is derived (`% = P/(1361*A*packing)`), so it can be re-checked.

   Put the list of source documents and their precedence (which one wins a conflict) in the mission file header and
   the mission `README.md`.
4. **Ask before choices that matter**: number of spacecraft simulated, time step and run length, which instrument
   modes are modelled, what is out of scope, and any value you had to assume that drives the result.
5. **Do not run long simulations unasked.** Short test phases are fine if the user agreed to them.

---

## 1. Inputs to collect before writing code

- Mission objective and the questions the simulation must answer (data volume? power margin? coverage? ΔV? pointing?).
- Concept of operations: the list of spacecraft modes and what triggers each.
- Spacecraft: mass (dry, propellant, payload), size or CAD model, power (array area/power at 1 AU, battery capacity),
  memory, antenna and data rates, propulsion (type, thrust, Isp, propellant), attitude hardware.
- Instruments: type, field of view, resolution, data rate or data per image, power, pointing needs, duty cycle.
- Trajectory: orbit elements, or a SPICE kernel, or a trajectory/burn list from a trajectory tool, plus the epoch.
- Targets: central body, moons, small bodies (shape, gravity, rotation, ephemeris), or a star / science-target list.
- Ground segment: which ground stations (latitude, longitude), minimum elevation, pass schedule, link rates.
- Output wanted: plots, dashboard video, Excel tables, summary prints.

A useful opening checklist is also in the core `README.md` ("Getting started with your mission concept").

---

## 2. Folder layout

```
MuSCAT_2026/
├── MuSCAT_Matlab_v2/            core (read-only for mission work)
├── MuSCAT_Supporting_Files/     shared data
│   ├── SPICE/                   leap seconds, planetary/satellite ephemerides, PCK
│   ├── SB_data/<body>/          small-body shape (.obj), gravity file, kernels, README with sources
│   ├── SC_data/<Name>/          spacecraft kernels, trajectory/burn files, CAD, target lists, ConOps tables
│   ├── Science_points/          unit-sphere point sets used by coverage (picked by num_points)
│   └── Stars/                   star catalogs ('SAO' default, 'Tycho-2')
└── MuSCAT_<Name>/               the new mission
    ├── README.md                purpose, sources and precedence, how to run, phases, outputs
    ├── Mission/
    │   ├── Mission_<Name>.m     the initialization file (Section 3)
    │   └── <Name>_<Pre>.m       optional pre-processing (e.g. visibility table)
    ├── Supporting_Functions/    all func_*_<Name>.m files (Section 4)
    └── Output/                  created by Storage: <Name>_<datetime> (SimTime = X days)/
```

Optional: a separate helper folder (outside the mission folder) for tools that are not part of the simulation,
e.g. video-making scripts. Keep them out of `Supporting_Functions`.

Put mission data in `MuSCAT_Supporting_Files/SC_data/<Name>/` and new small bodies in `SB_data/<body>/` (with a
README listing every value's source and every assumption).

---

## 3. The mission initialization file

The mission file is a plain script. It builds one `mission` struct holding every object, then runs the core loop
`main_v3.m`. **Object order matters**: hardware registers itself with power, data handling and the ground station,
so those must exist first.

### 3.1 Skeleton (section order)

```matlab
%% <Name> Mission
% Initialization file. One paragraph: concept, spacecraft, what is simulated.
% Sources (and which wins a conflict): ...
% Everything not in a source is marked ASSUMPTION.

clear all
close all, clc

mfile_name = mfilename('fullpath');            % cd to this file: core SPICE paths are relative to Mission/
[pathstr,~,~] = fileparts(mfile_name);
cd(pathstr);
clear mfile_name pathstr

addpath(genpath('../../MuSCAT_Supporting_Files'))
addpath(genpath('../../MuSCAT_Matlab_v2'))
addpath(genpath('../.'))                       % this mission's Supporting_Functions

path_SC_data = '../../MuSCAT_Supporting_Files/SC_data/<Name>/';

%% Class: Mission
mission = [];
mission.name = '<Name>';          % [string] No spaces: it is the suffix of every mission-specific function
mission.num_SC = 1;               % [integer]
mission.num_target = 1;           % [integer]
mission.frame = 'Relative';       % 'Relative' (target-centred) or 'Absolute' (Sun-centred J2000)
mission.flag_stop_sim = 0;        % [Boolean] Set by the core after the run. To stop early: mission.storage.flag_stop_sim = 1
mission.this_phase = 'Full Run';  % Test phases, see Section 6
```

Mission-level data that other sections need (e.g. a trajectory/burn file that sets `num_target` and the start
epoch) is read **before** `True_Time`, into its own struct (`mission.<tour> = ...`). Load the leap-seconds kernel
(`MuSCAT_Supporting_Files/SPICE/naif0012.tls`) first if that reader calls `cspice_str2et`.

Then, in this order:

| # | Section | Object |
|---|---|---|
| 1 | Time | `mission.true_time = True_Time(init_data)` (first: it loads the leap-seconds kernel) |
| 2 | Storage | `mission.storage = Storage(init_data, mission)`, then `func_initialize_time_store(mission.true_time, mission)` |
| 3 | Stars | `mission.true_stars = True_Stars(mission, init_data)` (note the argument order) |
| 4 | Solar system | `mission.true_solar_system = True_Solar_System(init_data, mission)` |
| 5 | Targets | `mission.true_target{i} = True_Target_SPICE(...)` or `True_Target_Computed(...)` |
| 6 | Ground stations | `True_Ground_Station`, then `mission.true_GS_radio_antenna{i_GS} = True_GS_Radio_Antenna(...)` |
| 7 | (optional) GS enterprise | `mission.software_GS_enterprise{i} = Software_GS_Enterprise(...)` |
| 8 | Per SC: body | `mission.true_SC{i_SC} = []`, `run init_num_hardware_exists`, `True_SC_Body` |
| 9 | Per SC: core models | `True_SC_Orbit_Propagation`, `True_SC_ADC`, `True_SC_Power`, `True_SC_Data_Handling` |
| 10 | Per SC: hardware | solar panels, batteries, memory, clock, fuel tanks, thrusters, attitude sensors/actuators, instruments, generic sensors, radio antenna, comm links, onboard computer |
| 11 | Per SC: environment | `True_SC_SRP` (`enable_SRP`), `True_SC_Gravity_Gradient` (`enable_G2`): always create them, 0 switches off |
| 12 | Per SC: software | Executive, Estimate Attitude, Estimate Orbit, Control Attitude, Control Orbit, Communication, Power, Data Handling (build the Executive earlier, before the hardware, if a hardware constructor reads it: Section 3.9) |
| 13 | Final setup | mass/COM/MI update, power and data stores, GS store |
| 14 | Run | pre-run view, `run main_v3.m` (no try/catch), save `-v7.3` |
| 15 | Post-processing | core plots, mission plots, summary prints |

Every per-SC object that `main_v3.m` calls unconditionally must exist even if it does nothing: body, orbit
propagation, ADC, power, data handling, SRP, gravity gradient, and all 8 software objects.

Reset `init_data = [];` at the start of **every** section. Leftover fields leak into the next constructor.

### 3.2 Time, storage, stars, solar system

```matlab
init_data = [];
init_data.t_initial = 0;                                  % [sec]
init_data.t_initial_date_string = 'DD-MMM-YYYY HH:MM:SS'; % [string] Any format cspice_str2et accepts (UTC); append ' TDB' for ephemeris time
init_data.t_final = 3*86400;                              % [sec]
init_data.time_step = 60;                                 % [sec]
init_data.time_step_attitude = init_data.time_step;      % [sec] Must divide time_step
init_data.time_step_position_array = init_data.time_step; % [sec] Optional, must divide time_step (crash-check grid)
mission.true_time = True_Time(init_data);

init_data = [];
init_data.time_step_storage = 0;            % [sec] 0 = every time step
init_data.time_step_storage_attitude = 0;   % [sec]
init_data.flag_realtime_plotting = 0;       % [Boolean] Off for long runs
init_data.wait_time_realtime_plotting = 3600; % [sec]
init_data.flag_save_plots = 1;              % [Boolean]
init_data.flag_save_video = 0;              % [Boolean]
init_data.flag_write_report = 0;            % [Boolean]
init_data.mode_storage_viz_selector = 'mission specific'; % Uses func_visualize_SC_<Name> (or 'generic')
init_data.num_viz_SC = mission.num_SC;      % [integer] Optional: number of SC shown in the core plots
mission.storage = Storage(init_data, mission);
% mission.storage.viz_update_interval [sec] starts at wait_time_realtime_plotting; the executive may change it
% (0 = every step during events). flag_save_video only drives the core attitude video; mission dashboards save
% their own PNG frames (Section 4.7).
func_initialize_time_store(mission.true_time, mission);

init_data = [];
init_data.star_catalog = 'SAO';             % 'SAO' (default) or 'Tycho-2' (fainter stars, for narrow-FOV cameras)
init_data.maximum_magnitude = 6;            % [mag] Faintest star drawn
mission.true_stars = True_Stars(mission, init_data);

init_data = [];
init_data.SS_body_names = ["Sun", "Moon"];  % Add every body that can block the view or matters for gravity
mission.true_solar_system = True_Solar_System(init_data, mission);
```

**Earth must be either the target or in `SS_body_names`**: Earth visibility (and so all communication) needs it.

- **Valid `SS_body_names`:**
  - `'Sun'`, `'Mercury'`, `'Venus'`, `'Earth'`, `'Moon'`;
  - `'Mars'`, `'Jupiter'`, `'Saturn'`, `'Uranus'`, `'Neptune'`;
  - all nine barycenters: `'Mercury Barycenter'`, `'Venus Barycenter'`, `'Earth Barycenter'` (Earth-Moon),
    `'Mars Barycenter'` to `'Neptune Barycenter'`, `'Pluto Barycenter'`. A barycenter uses its planet's radius, so
    for the Earth and Pluto barycenters (4,670 km and 2,100 km from the planet center) use the planet itself when its
    surface matters (crash check, plots);
  - the Saturnian moons `'Mimas'`, `'Enceladus'`, `'Tethys'`, `'Dione'`, `'Rhea'`, `'Titan'`, `'Hyperion'`,
    `'Iapetus'`, `'Phoebe'`, `'Helene'`.

  Any other name errors ("Solar System Body name not found!"). Moons of the other planets are not in the list: a
  mission that needs one must ask for a core addition. Leaving out `'Sun'` only gives a warning (for a mission
  whose target is the Sun), but SRP, solar panels, Sun sensors, star trackers, cameras and telescopes need it.
- **Kernels:** the class loads the satellite kernels and then `de442.bsp`, so the Sun, planet, barycenter and Moon
  states are from DE442. SPICE uses the last loaded kernel that has a body: a mission kernel loaded **after**
  `True_Solar_System` that also contains the Sun or the planets (many designed spacecraft trajectory kernels do)
  replaces those states. Load such kernels before `True_Solar_System`, or load
  `../../MuSCAT_Supporting_Files/SPICE/de442.bsp` again after them.
- **Never list the target itself** (the relative dynamics then divides by zero), and never a planet together with its
  barycenter (its gravity is counted twice).
- Every listed body pulls on the SC (point mass) and can block the Sun or Earth (`flag_visible_Sun` /
  `flag_visible_Earth`), so add the central planet and the large moons around a moon target.

### 3.3 Targets

- **A built-in body:** `init_data.target_name` = `'Earth'`, `'Moon'`, `'Uranus'`, `'Enceladus'`, `'Bennu'` or
  `'Apophis'`.
  - Optional `target_spice_file` / `target_spice_name` use another kernel.
  - Gravity degree: only `'Earth'` reads `gravity_degree_harmonics` (default 20; lower it for long LEO runs).
    The others are fixed (Moon 4, Uranus 4, Enceladus, Bennu and Apophis 8, cut to the degree of the file); change it
    after construction with `mission.true_target{1}.gravity_degree_harmonics = n`.
  - Rotation: Earth, Moon, Uranus and Enceladus use their SPICE IAU frames, and Bennu the OSIRIS-REx PCK
    `bennu_v17.tpc`; for these, `pole_RA` / `pole_Dec` / `prime_meridian` are informational (evaluated from the PCK at the
    start). Apophis (and `'mission specific'`) use a uniform rotation about `pole_RA` / `pole_Dec` (J2000 equatorial,
    not ecliptic) with a constant `rotation_period`. Apophis tumbles: it is modeled as a spin about its angular
    momentum vector (Pravec et al. 2014), so its orientation at a given date is not real.
  - The trajectory kernel must cover the whole run: otherwise the constructor stops with the run dates and the kernel
    coverage (Bennu's kernel covers 2015-2023, Apophis's 2025-2032).
  - The class loads `pck00011.tpc`, then the body PCK, then the target kernel, then `de442.bsp`. Do not load
    `pck00011.tpc` again after an Enceladus target (it breaks `IAU_ENCELADUS`).
  - Planets are drawn as a textured sphere.
  - The body radius (crash check, limb, altitude) is the gravity file's reference radius `R`:
    `altitude = norm(position_relative_target) - mission.true_target{i}.radius`.
  - Any other planet or moon (Jupiter, Saturn, Titan, ...) needs `'mission specific'`, with a sphere `.obj` as its
    shape.
- **A small body or any other body (data driven):** `mission.true_target{i} = True_Target_SPICE(init_data, mission)`
  with `init_data.target_name = 'mission specific';` plus
  `mission_specific_target_name`, `rotation_period` [sec], `gravity_filename` (R and GM; degree 0 = point mass),
  `gravity_degree_harmonics`, `shape_filename` (.obj, scaled to R), `spice_filename`, `spice_name` (NAIF ID as a
  string, e.g. `'2000433'`), `pole_RA` / `pole_Dec` / `prime_meridian` [deg]. `pole_RA` / `pole_Dec` are J2000
  equatorial: a pole published in ecliptic longitude/latitude (common for asteroid light-curve models) must be converted
  first (`cspice_pxform('ECLIPJ2000', 'J2000', 0)` on the unit vector, then `cspice_recrad`). Without pole data use RA 0 /
  Dec 90 and mark it `ASSUMPTION`. Cite the source of every value (paper or NAIF file) in a comment. Several targets may share one kernel file (it can also hold the SC trajectory).
- **Gravity file** (`GravityField`):
  - small bodies: 3 header lines (degree, R [km], GM [km³/s²]), then rows `n m C S`;
  - planets: one header line `R,GM,degree,degree`.

  Coefficients are **fully normalized**: C̄n0 = −J_n/√(2n+1); degree-1 terms are 0. Degree 0 (R and GM only) is a
  point mass.
- **Small-body data folder** `SB_data/<number>_<designation>/`: copy the gravity-file layout and a shape `.obj` from
  an existing body folder; when no shape is known, copy one from `SB_data/Random_SB_Shape_Files/` (generic and
  radar-based shapes) and say so in the README. The core scales the shape to R.
- **Kernel coverage per body:** a trajectory kernel often has a short SC segment but long target segments. Check
  each body with `cspice_spkobj` / `cspice_spkcov`: targets must cover the whole run, the SC only where it is read.
- **A target whose orbit must change** (deflection): `True_Target_Computed` integrates the body (Sun and the
  `SS_body_names` bodies, SRP and Yarkovsky on the body) with `ode45` and accepts a `control_force`.
  - Its cases are hard-coded (`'Apophis'`, `'Apophis 25-meter-radius'`, `'Apophis 41-meter-radius'`); there is no
    `'mission specific'` case, so another body needs a core addition (ask the user).
  - `control_force` [N, J2000] is reset after each integration: every contributor adds to it each step
    (`mission.true_target{1}.control_force = ... + F`), and it acts in the next step's integration.
  - `control_torque` is stored but does not change the spin (constant rotation rate).
  - No relativity (the Sun's 1PN term moves an asteroid near 1 AU by ~0.5 km in 30 days): for runs longer than weeks,
    compare with the SPICE state (`position_SPICE`, stored) before trusting the absolute trajectory.
  - `radius` is the gravity-file R (crash check); SRP and Yarkovsky use `radius_SRP_Yarkovsky`; `area_weighted_mean_radius`,
    `volume_equivalent_radius`, `min_radius`, `max_radius` are in km.
  - Deflection = `store.position - store.position_SPICE`. These differ even with no push, because the force models
    differ, so subtract a no-push reference run.
- **Several targets** (a flyby tour): one `true_target{i}` per body, built from a table
  `{SPICE ID, folder, shape file, rotation period}` in a loop.
- Science targets that are only directions on the sky (stars, galaxies) are **not** `true_target` objects; they
  live inside the telescope (Section 5.2).

### 3.4 Ground stations

```matlab
init_data = [];
init_data.num_GS_radio_antenna = 3;                 % [integer]
mission.true_ground_station = True_Ground_Station(init_data, mission);

for i_HW = 1:1:mission.true_ground_station.num_GS_radio_antenna
    init_data = [];
    init_data.antenna_type = 'High Gain';
    init_data.mode_true_GS_radio_antenna_selector = 'RX';
    init_data.min_elevation_angle = 10;             % [deg] SC must be this far above the horizon
    switch i_HW
        case 1
            init_data.name = '<Station 1>';
            init_data.latitude = 0;                 % [deg]
            init_data.longitude = 0;                % [deg] East positive
        % case 2, case 3 ...
        otherwise
            error('GS antenna not defined!')
    end
    mission.true_GS_radio_antenna{i_HW} = True_GS_Radio_Antenna(init_data, mission, i_HW);
end
```

- **Always give latitude and longitude.** A station without them is "always visible", which makes every
  visibility plot flat at 1.
- For deep space, use the three deep-space-network complexes (about 120° apart in longitude), so one is almost
  always in view. For LEO, use a network of many stations at high latitude.
- Link-budget fields (`antenna_gain`, `noise_temperature`, `beamwidth`, `energy_bit_required`, `line_loss`,
  `coding_gain`) are all-or-nothing and are currently not used to compute the rate (use `given_data_rate`).

### 3.5 Spacecraft body

```matlab
i_SC = 1;
init_data = [];
init_data.i_SC = i_SC;
init_data.name = '<Spacecraft name>';
init_data.shape_model{1}.Vertices = V;              % [m] body frame (any triangle mesh, e.g. from CAD)
init_data.shape_model{1}.Faces = F;                 % triangles
init_data.shape_model{1}.Face_reflectance_factor = 0.6*ones(size(F,1),1);
init_data.shape_model{1}.type = 'cuboid';           % label only (optional): mass properties come from the mesh
init_data.shape_model{1}.mass = 500;                % [kg] dry mass of this part
init_data.mass.supplement{1}.mass = 100;            % [kg] optional point masses (payloads, carried probes)
init_data.mass.supplement{1}.location = [0 0 0];    % [m]
init_data.mass.supplement{1}.MI_over_m = zeros(3,3);% [m^2]
init_data.mode_COM_selector = 'update';             % 'update' (from parts) or 'given' (total_mass, location_COM)
init_data.mode_MI_selector = 'update';              % 'update' or 'given' (total_MI)

run init_num_hardware_exists                        % all counts = 0
init_data.num_hardware_exists = num_hardware_exists;
clear num_hardware_exists
init_data.num_hardware_exists.num_onboard_clock = 1; % Needed: the executive reads time from the clock
init_data.num_hardware_exists.num_solar_panel = 2;
% ... one line per hardware type used
mission.true_SC{i_SC}.true_SC_body = True_SC_Body(init_data, mission);
```

- **`'given'` mass properties:**
  - `mode_COM_selector = 'given'` needs `total_mass` [kg] and `location_COM` [m];
  - `mode_MI_selector = 'given'` needs `total_MI` [kg m²].

  With `'given'` the values are taken from `init_data` and never changed: hardware (panels, wheels, tanks with their
  propellant, ...) and supplement masses are not added, and fuel use does not change the mass, COM or MI (the thrusters' ΔV and the orbit
  propagation use the initial mass for the whole run), so include everything in `total_mass` and say so. Use `'update'`
  when burns or deployments must change the mass.
- **How `'update'` computes the mass properties** (`func_compute_shape_mass_properties`, in the core): each shape is
  of uniform density, its COM and inertia computed from the triangles, in any orientation (rotated booms and
  reflectors are exact). A closed mesh is a solid; a flat mesh (a plate) is a thin shell (mass over its faces);
  an open, non-flat part of a mesh (e.g. a CAD bus without end caps) is replaced by its convex hull, and the
  constructor prints how many parts it replaced. Separate closed parts in one shape share its mass in proportion
  to their volumes, and flat parts mixed with closed ones get no mass. So: give each part with its own mass its own
  shape, close the meshes when you can, and check the printed messages.
- **Hardware masses (`'update'` mode):** every sensor and actuator has an optional `mass` [kg] (default 0) and
  `location` [m, body frame], added by the body as a point mass (solar panels at their shape COM with their
  thin-plate inertia; fuel tanks with their wet mass, `dry_mass` + fuel). Without a `location` the unit is taken to
  be at the SC COM: its mass adds to `total_mass` only, not to the COM or MI. The chemical, EP and RCS thrusters
  require a `location`. Do not count a mass twice (in a shape's dry `mass` and on the hardware). The propellant has
  no inertia of its own (point mass at the tank). The mass-budget plot (`func_plot_mass_budget`, called by
  `func_visualize_simulation_data`) lists every part and counts the hardware with no mass.
- Shape options: hand-built boxes, the helpers in `Supporting_Functions/Shapes/` (`create_shape_cuboid`,
  `_panel`, `_cylinder`, `_cone`, `_prism`), or a CAD `.obj` read by a small mission reader that splits body
  groups from solar-array groups.
- Hardware counts used by the main loop: `num_onboard_clock`, `num_sun_sensor`, `num_star_tracker`, `num_imu`,
  `num_RCS_thruster`, `num_reaction_wheel`, `num_magnetorquer`, `num_camera`, `num_telescope`,
  `num_chemical_thruster`, `num_ep_thruster`, `num_solar_panel`, `num_RPS`, `num_battery`, `num_radio_antenna`,
  `num_communication_link`, `num_onboard_memory`, `num_science_radar`, `num_generic_sensor`,
  `num_science_processor`, `num_fuel_tank`, `num_onboard_computer`, `num_remote_sensing`.

### 3.6 Orbit, attitude, power, data

- **Orbit selectors** (`mode_true_SC_orbit_propagation_dynamics_selector`):
  - `'Relative Dynamics'`: integrate relative to the target. Give `position_relative_target`,
    `velocity_relative_target` [km, km/s] (e.g. from `Coe2Rv(oe, mu)` with `oe = [a; e; i; RAAN; w; M]`: a in km,
    angles in rad, M = **mean** anomaly, `mu` in km³/s²; the result is in the target's J2000 frame) and
    `name_relative_target`.
    - Force model: the target's gravity field plus the `SS_body_names` bodies as point masses (third-body terms),
      plus SRP and thrust.
    - For a body whose pole is far from J2000 z (outer planets, moons), give the elements in the **body-equatorial**
      frame and rotate: `R = mission.true_target{1}.rotation_matrix_pole_RA_Dec; r = (R*rv(1:3))'; v = (R*rv(4:6))'`.
      Inclinations typed in J2000 mean nothing there.
    - Alternatively give the absolute `position` / `velocity`: the core then computes the relative state itself (it
      takes the absolute branch whenever `init_data.position` exists or the frame is `'Absolute'`).
    - Relative to a `True_Target_Computed` body, the target's own non-gravitational accelerations (push, SRP,
      Yarkovsky) are not in the SC's relative equation: for a hovering SC their effect is small but not zero.
  - `'Absolute Dynamics'`: integrate in Sun-centred J2000. Give `position` [km], `velocity` [km/s], and
    `name_relative_target` (the target used for relative quantities; it can be switched during the run). Use when
    thrusters must really change the orbit far from a central body.
  - If the run starts before the SC's kernel segment, propagate the kernel's first state (1 s inside the coverage)
    backward with a mission helper using the same force model as the simulation (`ode45`, Sun + the
    `SS_body_names` bodies), and check it by propagating forward again.
  - `'SPICE'`: read the trajectory from a kernel (`spice_filename`, `spice_name`); forces have no effect.
    Initial state from `cspice_spkezr(spice_name, mission.true_time.date, 'J2000', 'NONE', 'SUN')`. The core loads the
    kernel itself; visibility flags and the crash check still run.
  - `'mission specific'`: your own propagator (`func_true_SC_orbit_prop_constructor_<Name>(obj, init_data, mission)`,
    `func_update_true_SC_orbit_prop_<Name>(obj, mission, i_SC)`, Section 4.1). Parameters for the main function go in
    `init_data.data` (copied to `obj.data`).
    - It must fill `position`, `velocity` and `position_array` (on `time_position_array`) and the relative state.
      The core then does visibility, crash check and store.
    - External tools (a navigation propagator run through files and `unix(...)`) fit here. Use per-run file names so
      parallel runs do not collide, and no `keyboard` on errors (it blocks batch runs).
  - **Platform switch:** a `mission.computer_option` (or similar) at the top of the mission file can choose between a
    core propagator and an external one, as long as both branches build the same objects.
- **Attitude:** `True_SC_ADC` with `attitude` (quaternion, scalar **last**, pass through `func_quaternion_properize`),
  `angular_velocity` [rad/s], `mode_true_SC_attitude_dynamics_selector = 'Rigid'`.
- **Power:** `True_SC_Power` (`power_loss_rate` >= 0: the SC total consumed is (1 + `power_loss_rate`) × the sum the
  hardware reports; the per-hardware energy record excludes it and starts at 0). A `'mission specific'` power function
  does not need to reset the step totals (`func_main_true_SC_power` does it for all modes). **Data:** `True_SC_Data_Handling`
  (`mode_true_SC_data_handling_selector = 'generic'`, or `'mission specific'` for several memory banks).
- **Several memory banks** (e.g. bus, processed products, raw data):
  - `func_update_instantaneous_data_generated(dh, equipment, mission, i_memory, i_SC)` (and `..._removed`) writes
    straight into `true_SC_onboard_memory{i_memory}.instantaneous_capacity` (kept within [0, `maximum_capacity`],
    with one `MuSCAT:memory_capacity` warning per memory when data is lost), and the amount does not appear in
    `instantaneous_data_generated`.
  - A `'mission specific'` data handling (`func_update_true_SC_data_handling_<N>`) and SoDS
    (`func_update_sw_SC_data_handling_<N>`) then fill and empty the banks and decide which ones count in the percentage.
  - Size the banks so the warning does not appear, or treat lost data as a result.

### 3.7 Hardware (common fields)

Most hardware takes `instantaneous_power_consumed` [W] and `instantaneous_data_rate_generated` [kbps] (or
`..._per_sample` [kb]), plus `orientation` [unit vector] and the optional `mass` [kg] (default 0) and `location` [m]
in the body frame (required for thrusters; without it the unit sits at the SC COM, Section 3.5). Build each type in a
`for i_HW = 1:num_<type>` loop and store it in `mission.true_SC{i_SC}.true_SC_<type>{i_HW}`.

| Hardware | Key fields | Notes |
|---|---|---|
| Solar panel | `shape_model` (`Vertices`, `Faces`, `Face_orientation_solar_cell_side` [unit vector], reflectance per side with one value per face; `shape_model.type` is not used), `mass`, `type` (`'passive_deployed'` / `'body_mounted'`), `packing_fraction`, `solar_cell_efficiency` | P = 1361·(AU/d)²·A·packing·η·cos(incidence), 0 in eclipse (Sun center hidden, no penumbra). If only the power at 1 AU is known, back out η and show the formula. The panel must be flat: one normal is used for all faces (a message is printed if a face is more than 1° off); the run stops if the normal is not a unit vector or if packing or η is outside [0, 1]. Its mass properties are those of a uniform thin plate. `type` only matters for SRP (`'body_mounted'`: cell side only, replacing the body face below it); no gimbal is modeled (`'active_deployed_gimballed'` = `'passive_deployed'`). |
| Battery | `maximum_capacity` [Wh] (> 0), `charging_efficiency`, `discharging_efficiency` (both in (0, 1]), optional `initial_state_of_charge` [%] (default 100) | Capacity = V·Ah, or mass × Wh/kg (ASSUMPTION). `True_SC_Power` charges and discharges it each step: net energy E = (generated − consumed·(1 + `power_loss_rate`))·Δt; charging adds η_c·E (last battery first, up to full; the rest is `instantaneous_energy_unused`), discharging removes \|E\|/η_d (first battery first, down to 0; the rest is `power_deficit` with `power_emergency` = true, and the loads keep running). The battery store holds the values after that step's charge or discharge. Not modeled: shared (parallel) discharge, depth-of-discharge limit, charge/discharge rate limits, capacity fade, temperature, voltage. |
| Onboard memory | `maximum_capacity` [kb] | |
| Onboard clock | `mode_true_SC_onboard_clock_selector = 'generic'`, `measurement_wait_time` | **Required** (executive time). `'generic'` = exact true time. `'noise and bias'` adds a time bias `frequency_bias*(t - t0)` and a random-walk time noise (white frequency noise, 1-sigma `measurement_noise*sqrt(t - t0)`); optional `measurement_noise` [Allan deviation at 1 s, default 3e-10], `frequency_bias` [default 5e-11, ~4.3 us/day], `rng_seed` (defaults: Microchip SA.45s CSAC datasheet). The executive reads the clock once per main step (last clock if several). |
| Onboard computer | `processor_utilization` [%] | Set `flag_executive = 1` in the final setup. |
| Generic sensor | power and data only, optional `data.instantaneous_power_consumed_per_SC_mode` | Power "buckets": bus, thermal, avionics, hosted loads, in-situ instruments. |
| RPS (radioisotope power) | `instantaneous_power_consumed`, `instantaneous_data_rate_generated`, `mass`, `power_BOL` [W], optional `half_life` [yr, default 87.7], `BOL_date_string` (UTC, default = start) | P = `power_BOL · 2^(−t/half_life)`: no Sun or attitude dependence, no converter degradation (lower `power_BOL`, ASSUMPTION). Optional `location` [m] (default: the SC COM, Section 3.5): its mass is added to the body as a point mass there (with `'update'` mass properties). |
| Fuel tank | `maximum_capacity`, `initial_fuel_mass` [kg], `location`, optional `dry_mass` [kg] (default 0) | Its `mass` is the wet mass (`dry_mass` + fuel), added to the body by the core; do not set `true_SC_body.mass.propellant` (no longer read). One tank per thruster type (a biprop pair is one combined tank: the thruster draws from a single `desired_fuel_tank`). |
| Chemical thruster | `chemical_thruster_ISP` [s], `maximum_thrust` / `minimum_thrust` [N], `chemical_thruster_noise` [N], `instantaneous_power_consumption`, `thruster_warm_up_power_consumed`, `command_actuation_power_consumed` [W], `desired_fuel_tank`, `orientation` = force direction on the SC | Run-time fields: `thruster_state` (`'idle'`, `'warming_up'`, `'ready'`, `'firing'`), `flag_warming_up` (set true to start warming up), `commanded_thrust` [N] and `flag_executive` (set both to fire). 30 s warm-up; goes back to `'idle'` if not fired within 300 s of becoming ready (or of its last firing). The first command in `'ready'` latches `pending_fire`, so force starts one step later (plus the usual one-step force lag). Helpers: `func_start_warm_up(mission)` (does nothing if `flag_warming_up` is already true), `func_is_thruster_ready()`. |
| EP thruster | `thruster_ISP`, max/min thrust [N], `thrust_vector_direction`, `maximum_gimbal` [deg], `Phi0` [rad, plume half-angle], `thruster_noise`, `thruster_bias` [N], `gimbal_noise` [deg], `thruster_noise_model` / `gimbal_noise_model` (`'Uniform'`, `'Normal'`, `'Normal Pct'`), `instantaneous_power_consumption`, `command_actuation_power_consumed`, `desired_fuel_tank`, optional `beam_radius_pct`, `swirl_torque_sf` / `swirl_torque_polarity`, `flag_power_scales_with_throttle` | Starts `'ready'`, no warm-up. Fire with `commanded_thrust` [N] + `commanded_gimbal` [deg, az/el relative to `orientation_polar`] + `flag_executive` from the orbit control. While firing, the offset and swirl torques go into `true_SC_adc.disturbance_torque` (seen by the attitude one step later). Failure: set `health = 0` (the thruster then stays `'idle'`). Thrust and gimbal noise use the global RNG, so `rng(seed)` controls them. |
| RCS thruster | `mode_true_SC_RCS_thruster_selector`, `RCS_thruster_ISP`, `maximum_thrust` / `minimum_thrust`, `thruster_noise`, `instantaneous_power_consumption` (note the name), `instantaneous_data_generated_per_sample`, `location`, `orientation`, `desired_fuel_tank` (**default 1** when not given: it shares the main tank; give a separate tank if needed) | Attitude loop. Command: `commanded_thrust` [N] + `command_actuation = 1`; torque = `cross(location − COM, orientation·thrust)`. The RCS force also perturbs the orbit (scaled by `time_step_attitude/time_step`). |
| Reaction wheel | `location`, `orientation` (spin axis), `max_angular_velocity` [rad/s], `max_torque` [N m], `angular_velocity` (initial, **required**), `angular_velocity_noise`, `instantaneous_data_generated_per_sample`, `power_consumed_angular_velocity_array` = [P; ω]; inertia from `moment_of_inertia`, or `radius` + `mass`; optional `maximum_acceleration` | 3 to 6 wheels (3 orthogonal or 4 in a pyramid). Command: `commanded_angular_acceleration` [rad/s²] + `flag_executive`; the body torque is −I·α along the axis. `saturated` at ≥ 80 % of the maximum speed. |
| Magnetorquer | `maximum_dipole_moment` [A·m²], `moment_noise`, power table | Earth target only. |
| Sun sensor / star tracker / IMU | selector (`'Truth'`, `'generic'` (truth plus noise), `'Simple with Sun in FOV'` / `'... outside FOV'`, `'Bias + First Order Gauss Markov'`, `'Rate bias'`), `measurement_noise`, `measurement_wait_time`, `field_of_view` | Only needed for closed-loop attitude, and only measure when switched on (by the executive or the attitude estimator). Star tracker `'Bias + First Order Gauss Markov'`: `measurement_noise_cross_boresight` / `_about_boresight`, `alignment_BF_SF`, `boresight_SF`, `bias_sigma_cross` / `_boresight`, `bias_SF`, `fogm_tau`, `fogm_sigma_cross` / `_boresight`, `initial_fogm_SF`, `rng_seed`. IMU `'Rate bias'`: `arw_psd`, `rrw_psd`, `bias_long_term_stab`, `initial_bias`, `rng_seed`. |
| Camera | `resolution` [x y px], `field_of_view` [deg, full angle], `instantaneous_data_generated_per_pixel` [kb], `instantaneous_data_compression` (not `compression_factor`), `measurement_wait_time`, `orientation`, `orientation_up`, `flag_show_camera_plot`, `flag_show_stars`, `num_points`, optional `flag_save_camera_video` | Images exist only with `flag_show_camera_plot = 1` (otherwise no figure, no relit image and no dashboard copy, but data is still generated). `flag_target_visible` = 1 when any part of the relative target is in the image: angle to its centre ≤ `field_of_view`/2 + its angular radius. The orbit estimator uses it. `'generic'` draws only the relative target (no moons or other bodies), lit from the Sun; the image figure is `plot_handle_camera_image` (copy it into a dashboard with `getframe`). `'mission specific'` + `mode_selector_name` for a custom renderer `func_update_true_SC_camera_<N>(obj, mission, i_SC, i_HW)`: it can call the core `func_update_true_SC_camera_generic` and change the lighting; otherwise it must set `instantaneous_data_generated_per_sample` and do its own coverage / target-visible checks. The core camera store runs after it. |
| Telescope | `mode_true_SC_telescope_selector` (`'generic'` or `'mission specific'`), `resolution`, `field_of_view` [deg], `instantaneous_data_generated_per_pixel` [kb], `instantaneous_data_compression` (optional, default 1), `measurement_wait_time` [sec], `location`, `orientation` (boresight), `orientation_up`, `flag_show_telescope_plot` (**required**), `flag_show_stars`, `data` (target list, visibility table) | Not the same fields as the camera (no `num_points`; image handle `plot_handle_telescope_image`). For a scheduler, see the telescope contract in Section 5.2. |
| Remote sensing | `mode_true_SC_remote_sensing_selector` (`'generic'` / `'mission specific'`), `instantaneous_power_consumed` [W], `instantaneous_data_rate_generated` [kbps], `measurement_wait_time` [sec], `location`, `orientation` (boresight), `field_of_view` [deg, **half-angle** of the cone], `flag_show_coverage_plot`, `num_points`, optional `wait_time_visualize_SC_remote_sensing_coverage_during_sim`, `data` | `'generic'` coverage: mesh points inside the Earth limb **and** within `field_of_view` of the boresight (uses the attitude). Also usable for non-imaging in-situ instruments (placeholder FOV, ASSUMPTION). See "Coverage instruments" below. |
| Science radar | as remote sensing, but `mode_true_SC_science_radar_selector` and `flag_show_radar_plot` (required) + `wait_time_visualize_SC_radar_coverage_during_sim` | `'generic'` coverage ignores attitude and `orientation`: `field_of_view` is the **Earth-central angle** around the sub-spacecraft point; `field_of_view = 0` = the nearest point only. |
| Science processor | `mode_true_SC_science_processor_selector` (`'generic'`: reports its power, data generated and data removed when switched on; or `'mission specific'`), `instantaneous_power_consumed`, `instantaneous_data_rate_generated`, `instantaneous_data_removed_per_sample`, optional `data` (with `instantaneous_power_consumed_per_SC_mode`) | Runs after the thrusters, **only when the executive switched it on** (`flag_executive = 1`, every step it is wanted). Main `func_update_true_SC_science_processor_<N>(obj, mission, i_SC, i_HW)`, constructor `func_true_SC_science_processor_constructor_<N>(obj, init_data, mission, i_SC, i_HW)`. The core only applies per-mode power: the function resets its own rates at entry and calls the power / data generated / data removed updates itself. Uses: onboard product pipelines, or custom physics (e.g. a beam force added to `mission.true_target{1}.control_force`). |
| Radio antenna | `antenna_type`, `TX_power_consumed`, `RX_power_consumed`, `base_data_rate_generated` | |

**Coverage instruments** (remote sensing and science radar):
- `num_points` must match a file `MuSCAT_Supporting_Files/Science_points/pos_point_sphere_v3_<N>.mat`, else
  `error('File doesnt exist!')`. Available N: 10, 20, 30, 40, 50, 100, 200, 300, 400, 500, 1000, 2500, 5000, 10000,
  15000, 50000, 100000, 200000, 400000, 500000, 600000, 1000000. Large meshes are slow: about 50000 is plenty for
  global maps, and the cost grows with the number of SC.
- Outputs:
  - `pos_points` (unit vectors, body-fixed) and `spherical_points` (`[lon lat]` deg);
  - `monostatic_observed_point` (1 × N counts);
  - `monostatic_num_point_observed`.

  Counts are **measurement steps** with the point in view, not passes. Union over SC: sum the
  `monostatic_observed_point` arrays. Map: `scatter(spherical_points(:,1), spherical_points(:,2), 20, counts)`, or
  color the mesh `R*(rotation_matrix*pos_points')'` in a 3D view.
- Data: `instantaneous_data_rate_generated` is a true rate. Each measurement adds `rate × measurement_interval`,
  where `measurement_interval` is the time since the previous measurement (`time_step` when
  `measurement_wait_time <= time_step`). So the total data does not depend on `measurement_wait_time`; only the
  coverage sampling does.
- Per mode: `data.instantaneous_power_consumed_per_SC_mode` and `data.instantaneous_data_rate_generated_per_SC_mode`.
- `'mission specific'` (`func_update_true_SC_remote_sensing_<N>(obj, mission, i_SC)`):
  - It runs only on measurement steps while the instrument is on.
  - It must update `monostatic_observed_point` and `monostatic_num_point_observed`.
  - It must call `func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission)`
    itself (the core adds power, not data). That call adds `rate × time_step`; for a wait time longer than the step,
    scale the rate by `obj.measurement_interval / time_step` for the call, as the `'generic'` mode does.
  - Sliding-window coverage (current footprint or revisit): keep the last K rows in `obj.data`, shift them each call,
    and sum.
- Coverage plots:
  - With `flag_show_coverage_plot = 1` the coverage figure is redrawn every
    `wait_time_visualize_SC_remote_sensing_coverage_during_sim` (0 = every step, which is slow for long runs).
  - The end-of-run coverage figure is always drawn.
- The `'generic'` remote sensing observes nothing when no visible point (inside the limb) is inside the cone, e.g.
  while pointing at space. With `field_of_view = 0` it observes the visible point closest to the boresight.

### 3.8 Communication links

Make **two links per ground station**, ordered per station:

```matlab
% num_communication_link = 2*mission.true_ground_station.num_GS_radio_antenna (set in the body section)
for i_HW = 1:1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_communication_link
    init_data = [];
    if mod(i_HW,2) == 1                                   % odd = downlink to station ceil(i_HW/2)
        init_data.TX_spacecraft = i_SC;   init_data.TX_spacecraft_Radio_HW = 1;
        init_data.RX_spacecraft = 0;      init_data.RX_spacecraft_Radio_HW = ceil(i_HW/2); % 0 = ground station
        init_data.given_data_rate = 100;                  % [kbps]
    else                                                  % even = uplink from station i_HW/2
        init_data.TX_spacecraft = 0;      init_data.TX_spacecraft_Radio_HW = i_HW/2;
        init_data.RX_spacecraft = i_SC;   init_data.RX_spacecraft_Radio_HW = 1;
        init_data.given_data_rate = 2;                    % [kbps] Low, so commands do not fill the memory
    end
    init_data.flag_compute_data_rate = 0;                 % 1 is not implemented yet
    init_data.mode_true_SC_communication_link_selector = 'generic'; % 'Multi-SC per GS' if SC share stations
    mission.true_SC{i_SC}.true_SC_communication_link{i_HW} = True_SC_Communication_Link(init_data, mission, i_SC, i_HW);
end
```

- A link is visible only when Earth is not blocked **and** the SC is above the station's minimum elevation.
- The downlink is capped at the data stored onboard.
- `'generic'` errors if two links use the same station antenna in one step; use `'Multi-SC per GS'` when several
  spacecraft share the stations. With it:
  - several SC can downlink to one station in the same step: the station adds all their rates;
  - a station has **one transmitter** per step: a second uplink from the same station in the same step is skipped
    (a warning `MuSCAT:GS_TX_busy`, no data sent or received). The station's `flag_TX_this_time_step` is 1 once a link
    transmits from it, so check it and skip the uplink for a second SC to avoid the warning;
  - a station may transmit and receive in the same step (full duplex);
  - SC are processed in index order, so SC 1 gets the uplink first; give a priority SC the lower index or choose
    stations in a shared helper.
- Data rates are in **kbps**: 1 Mbps = 1e3, 1 Gbps = 1e6. An uplink rate of 0 is fine for downlink-only studies.
- Different rates per network: branch on the station name inside the link loop
  (`strfind(mission.true_GS_radio_antenna{ceil(i_HW/2)}.name, '<tag>')`) and end with `else error(...)`, or keep a
  station table with a rate column.
- Spacecraft-to-spacecraft links are not implemented in the core.

### 3.9 Software

```matlab
init_data = [];
init_data.sc_modes = {'Cruise', 'Science', 'DTE Comm', 'Safe'};  % {1} is the initial mode
init_data.mode_software_SC_executive_selector = 'mission specific';
init_data.flag_slew_sc_mode_exists = 0;  % [Boolean] 1 if a mode is literally called 'Slew' (memory/power use it)
init_data.data = [];                     % mission parameters used by your executive (periods, thresholds...)
mission.true_SC{i_SC}.software_SC_executive = Software_SC_Executive(init_data, mission, i_SC);

init_data = [];
init_data.mode_software_SC_estimate_attitude_selector = 'Truth';   % or 'mission specific' (Kalman filter, see below)
mission.true_SC{i_SC}.software_SC_estimate_attitude = Software_SC_Estimate_Attitude(init_data, mission, i_SC);

init_data = [];
init_data.mode_software_SC_estimate_orbit_selector = 'Truth';      % or 'TruthWithErrorGrowth', 'mission specific'
mission.true_SC{i_SC}.software_SC_estimate_orbit = Software_SC_Estimate_Orbit(init_data, mission, i_SC);

init_data = [];
init_data.mode_software_SC_control_attitude_selector = 'mission specific';
init_data.data.submode_software_SC_control_attitude_selector = 'Oracle'; % a string your function switches on: 'Oracle', 'Simple Slew', ...
init_data.max_slew_rate = deg2rad(0.05); % [rad/sec] Only used by the core Slew function (Section 4.4)
mission.true_SC{i_SC}.software_SC_control_attitude = Software_SC_Control_Attitude(init_data, mission, i_SC);

init_data = [];
init_data.mode_software_SC_control_orbit_selector = 'mission specific'; % or 'Inactive'
init_data.max_time_before_control = 0;   % [sec]
% plus any field your orbit-control constructor reads from init_data (targeting parameters...)
mission.true_SC{i_SC}.software_SC_control_orbit = Software_SC_Control_Orbit(init_data, mission, i_SC);

init_data = [];
init_data.mode_software_SC_communication_selector = 'mission specific'; % or 'generic' (Section 4.5)
init_data.instantaneous_data_generated_per_sample = (1e-3)*8*2; % [kb]
init_data.attitude_error_threshold_deg = 1;                     % [deg] downlink only if the antenna is this close to Earth
mission.true_SC{i_SC}.software_SC_communication = Software_SC_Communication(init_data, mission, i_SC);

init_data = [];
init_data.mode_software_SC_power_selector = 'generic';
init_data.instantaneous_data_generated_per_sample = (1e-3)*8*2; % [kb]
mission.true_SC{i_SC}.software_SC_power = Software_SC_Power(init_data, mission, i_SC);

init_data = [];
init_data.mode_software_SC_data_handling_selector = 'generic';
init_data.instantaneous_data_generated_per_sample = (1e-3)*8*2; % [kb]
mission.true_SC{i_SC}.software_SC_data_handling = Software_SC_Data_Handling(init_data, mission, i_SC);

% Environment (always create them)
init_data = [];  init_data.enable_SRP = 1;
mission.true_SC{i_SC}.true_SC_SRP = True_SC_SRP(init_data, mission, i_SC);
init_data = [];  init_data.enable_G2 = 0;
mission.true_SC{i_SC}.true_SC_gravity_gradient = True_SC_Gravity_Gradient(init_data, mission, i_SC);
```

`mode_selector_name` is accepted by every class with a `'mission specific'` option, and is set per object: e.g.
both SC can share `<Name>` for attitude control while their executives use `<Name>` and `<Name>_<Role>`.

Build the executive before Estimate Attitude. If a hardware constructor reads the executive (e.g. a telescope
constructor that reads a scheduling option from `software_SC_executive.data`), build the executive **before that
hardware**. Set `mode_selector_name = '<Name>_<Role>'` on any object whose mission-specific functions differ
between spacecraft.

- **Kalman-filter attitude estimation** is not in the core: use `'mission specific'` with the attitude-GNC add-on's
  functions on the path (`mode_selector_name = 'KF_354GNC'`; its constructor sets up the filter), or use `'Truth'`.
  - Required `init_data` (read by that constructor): `gyro_sigma`, `bias_sigma`, `startracker_sigma_SF`,
    `initial_est_q_BF_IF`, `initial_est_omega_BF`, `initial_est_gyro_bias_BF`, `initial_sigma_theta_BF`,
    `initial_sigma_gyro_bias_BF`, `startracker_C_BF_SF`.
  - It reads `star_tracker{1}` and `imu{1}` and switches them on itself.
- **Control Attitude, closed-loop fields:** `init_data.control_gain` (stored in `obj.data.control_gain`, default
  `[0.1 1]`), `init_data.reaction_wheel_attitude_control_threshold` [rad, default 0.1].
  - The constructor precomputes the RCS and wheel allocation (`thruster_contribution_matix`, `optim_data`,
    `pinv_reaction_wheel_contribution_matrix`, `max_rw_torque`, `max_mt_torque`) from the hardware and the body COM
    at that moment. So build the RCS thrusters, wheels and the body mass properties before Control Attitude, and
    rebuild nothing later: the allocation does not follow the COM as fuel burns.

Mode names are free text, with two exceptions: a mode called `'Slew'` is used by generic sensors and memory (with
`flag_slew_sc_mode_exists = 1`) for slew power, and the core `'generic'` communication needs a mode called
`'Telecom'`. Per-mode power: `init_data.data.instantaneous_power_consumed_per_SC_mode` on generic sensors, memory,
remote sensing and science processors, indexed by `this_sc_mode_value` (same order as `sc_modes`).

### 3.10 Final setup, run, save

```matlab
for i_SC = 1:1:mission.num_SC
    for i_HW = 1:1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_onboard_computer
        mission.true_SC{i_SC}.true_SC_onboard_computer{i_HW}.flag_executive = 1;
    end
    func_update_SC_body_mass(mission.true_SC{i_SC}.true_SC_body, mission, i_SC); % pull tank and panel masses in
    func_update_SC_body_total_mass_COM_MI(mission.true_SC{i_SC}.true_SC_body);
    func_initialize_store_HW_power_consumed_generated(mission.true_SC{i_SC}.true_SC_power, mission);
    func_initialize_store_HW_data_generated_removed(mission.true_SC{i_SC}.true_SC_data_handling, mission);
end
func_initialize_store_HW_data_transmitted_received(mission.true_ground_station, mission);

clear init_data i_HW                                   % keep the workspace small
func_visualize_SC_<Name>(mission.storage, mission, false); % optional pre-run view

run main_v3.m

close all
save([mission.storage.output_folder, 'all_data.mat'], '-v7.3')

func_visualize_simulation_data(mission.storage, mission); % core plots
% mission plots and summary prints here
```

Do not wrap `main_v3` in try/catch: a failing run should stop with its error. Do not `save` before the run either
(the post-run save writes everything).

- Hardware masses (panels, tanks, wheels, instruments, ...) are added to the body at its first update in the main
  loop (every hardware constructor sets the body's update flag). A final-setup call to `func_update_SC_body_mass` plus
  `func_update_SC_body_total_mass_COM_MI` gives the full mass before the run (for a pre-run plot or printout).
- `func_initialize_store_HW_data_transmitted_received` preallocates the ground-station store (otherwise it grows
  every step). Call it after all hardware exists.
- `func_visualize_simulation_data` gives the core plots and, with `flag_write_report = 1` (plus
  `init_data.report_authors` in Storage), a Word report and `<Name>_output_with_headers.xlsx`. Call it
  unconditionally (not only when saving video).

---

## 4. Mission-specific code

### 4.1 How dispatch works

Every `True_SC_*` and `Software_SC_*` class has a **`'generic'`** mode (the core behaviour) and a **`'mission specific'`**
mode, chosen with its `mode_<...>_selector`. A few classes keep named modes too (Orbit propagation `'SPICE'` /
`'Absolute Dynamics'` / `'Relative Dynamics'`, ADC `'Rigid'`, Estimate orbit / attitude `'Truth'`, Control orbit
`'Inactive'`, sensor variants such as `'Simple with Sun in FOV'`); these four have no `'generic'`. Radio antennas use
`'TX'` / `'RX'` (a role, not a mode). The selectors of the classes that had none before (Body, Gravity gradient, Power,
SRP, Battery, Fuel tank, Generic sensor, Magnetorquer, Onboard computer, Onboard memory, Reaction wheel, RPS, Solar
panel, Chemical / EP / RCS thrusters) are optional and default to `'generic'`.

In `'mission specific'` mode the class calls three functions named after a short class name `<cls>` and
`mode_selector_name` `<N>`:

| Function | When | Required? |
|---|---|---|
| `func_<cls>_constructor_<N>(obj, init_data, mission, <index args>)` | once, at the end of the class constructor | optional |
| `func_update_<cls>_store_<N>(obj, mission)` | in the class store function (storage steps only) | optional |
| `func_update_<cls>_<N>(obj, mission, i_SC, <i_HW>)` | every time step, from `func_main_<...>` (`func_update_*` = every step) | **required** |

- `<index args>` are those of the class constructor: none (Body, Power, Data handling, ADC, Orbit propagation),
  `i_SC` (Gravity gradient, SRP, all `Software_SC_*`) or `i_SC, i_HW` (hardware).
- `<cls>` is the class name in lower case with `True_SC_` → `true_SC_` and `Software_SC_` → `sw_SC_` (acronyms stay in
  capitals: `true_SC_IMU`, `true_SC_ADC`, `true_SC_RPS`, `true_SC_SRP`, `true_SC_EP_thruster`, `true_SC_RCS_thruster`).
  `True_SC_Orbit_Propagation` is `true_SC_orbit_prop`.
- `mode_selector_name` defaults to `mission.name` with spaces replaced by `_`; set it per object
  (`init_data.mode_selector_name = '<Name>_<Role>'`) to reuse functions or give two objects different ones.
- When the object is built, `func_check_mission_specific_functions` checks the names once: it stops with an error if
  a name is not a valid MATLAB name, is longer than 63 characters (the limit before MATLAB R2025a), or if the main
  function does not exist. The log prints "exists" / "does NOT exist" for the optional ones. Keep
  `mode_selector_name` short: with the longest class names (`true_SC_communication_link`,
  `true_SC_science_processor`) about 18 characters are left.
- In `'mission specific'` mode, the classes that had no modes before (list above) call the main function **instead of**
  the generic update, then their store; the generic update is a class method `func_update_<cls>_generic` that the
  mission function may call itself.

| Class | `<cls>` | Extra |
|---|---|---|
| Executive | `sw_SC_executive` | `'generic'` does nothing |
| Control attitude | `sw_SC_control_attitude` | `'generic'` does nothing |
| Control orbit | `sw_SC_control_orbit` | main only when `flag_executive` (for code that must run every step, the executive sets `software_SC_control_orbit.flag_executive = 1` every step) |
| Estimate orbit / attitude | `sw_SC_estimate_orbit` / `sw_SC_estimate_attitude` | |
| Communication | `sw_SC_communication` | `'generic'` = `func_update_sw_SC_communication_generic` (Section 4.5) |
| Power / Data handling (software) | `sw_SC_power` / `sw_SC_data_handling` | |
| Orbit propagation | `true_SC_orbit_prop` | modes `'SPICE'`, `'Absolute Dynamics'`, `'Relative Dynamics'` (no `'generic'`) |
| ADC, Body, Data handling, Power, SRP, Gravity gradient | `true_SC_ADC`, `true_SC_body`, `true_SC_data_handling`, `true_SC_power`, `true_SC_SRP`, `true_SC_gravity_gradient` | |
| Camera, Telescope, Remote sensing, Science radar, Science processor | `true_SC_camera`, `true_SC_telescope`, `true_SC_remote_sensing`, `true_SC_science_radar`, `true_SC_science_processor` | Science processor `'generic'` only reports its power and data |
| Other hardware | `true_SC_<hardware>` (e.g. `true_SC_star_tracker`, `true_SC_onboard_clock`, `true_SC_communication_link`) | |
| Storage (dashboard) | `func_visualize_SC_<N>(storage, mission, is_realtime_update)` | not a class of this list |

Helper functions that are not dispatched (file readers, targeting, plots) follow the same suffix:
`func_<what>_<Name>.m`.

- **Ground-station enterprise** (`Software_GS_Enterprise`): `init_data.mode_software_GS_enterprise_selector`
  (`'Generic'` = nothing, or `'mission specific'`), optional `init_data.mode_selector_name` (default `mission.name`),
  so each enterprise can have its own suffix.
  - Main `func_software_GS_enterprise_<N>(obj, mission, i_HW)`; optional constructor
    `func_software_GS_enterprise_constructor_<N>(obj, mission)` and store `func_software_GS_enterprise_store_<N>(obj, mission)`
    (existence-checked once).
  - The older selectors `'Blue'` / `'Red'` still work: they use the suffixes `blue` / `red`.
- Some generic helpers used by every mission live in sub-folders of `Supporting_Functions/` in the core (find them
  with `which <function name>`):
  - `func_compute_desired_attitude_Array_Search`, `func_update_sw_SC_control_attitude_Oracle`,
    `func_update_sw_SC_control_attitude_Slew`, the closed-loop helpers of Section 4.4, the attitude-allocation
    set-up called by every Control Attitude constructor (`func_initialize_optimization_data`,
    `func_initialize_RCS_thruster_contribution`, `func_initialize_reaction_wheel_contribution`,
    `func_calculate_max_reaction_wheel_torque`, `func_calculate_max_thruster_torque`),
    `func_update_sw_SC_estimate_attitude_Truth`, `func_coverage_Generic` and `func_find_this_sc_mode_value`
    (under `mission_specific/`);
  - the `'Multi-SC per GS'` link function `func_communication_link_MultiSC_per_GS`, and the `'generic'`
    communication function `func_update_sw_SC_communication_generic` (in `communication/`).

  They are found because the mission adds the whole core tree to the path. Do not remove those folders from the path.
- Reusing another mission's functions: set `mode_selector_name = '<OtherName>'` on that object. The borrowed functions
  then decide the contract: the mode names their `switch` expects, and the `data` fields they read (e.g.
  `executive.data.Telecom_GS_index`).

### 4.2 Main-loop order (what the executive can rely on)

Per main step: time → solar system → targets → (per SC) SRP, gravity gradient, body, **orbit propagation**, clock,
computer → (per SC) **executive**, estimate orbit → attitude loop (sensors, estimate attitude, **control
attitude**, actuators) → (per SC) instruments, **communication software**, links, antennas, generic sensors, power
sources, **control orbit**, thrusters, tanks, batteries, power and data software → ground-station antennas →
ground-station enterprises → ground station → real-time plot → stop check.

Consequences:
- The executive runs **before** the communication software. If both need the same derived quantity (e.g. which
  station sees the SC), compute it in one helper that caches the result per time step.
- Thruster forces are applied in the next step's propagation (one-step lag, total impulse kept).
- `flag_executive` of most hardware and software is reset every step: **the executive must switch on everything it
  wants each step** (estimators, **power software** (otherwise `mean_state_of_charge` never updates and SoC modes
  never trigger), communication, instruments, generic sensors).
  - Exceptions: Control Attitude starts on and is never reset (inside the attitude loop); the Data Handling software
    runs every step whatever its flag.
  - Switching them on anyway is harmless.
- Instruments run **after** the executive: what the executive reads from an instrument (e.g. the telescope's
  current target or "observation finished") is from the previous step.
- All SC are propagated before any executive runs, so an executive or estimator may read another SC's state of the
  same step.
- Ground-station enterprises run after all SC: a command generated and uplinked at step k is executed by the SC
  executive at step k + 1 at the earliest.

### 4.3 Executive (the heart of the mission)

```matlab
%% [ ] Methods: <Name> Executive
% Mode logic for <spacecraft>. Priority: Safe > Burn > Science > DTE Comm > Cruise.

function obj = func_update_sw_SC_executive_<Name>(obj, mission, i_SC)

sc = mission.true_SC{i_SC};
t = mission.true_time.time; % [sec]

%% Switch on softwares and always-on hardware
sc.software_SC_estimate_attitude.flag_executive = 1;
sc.software_SC_control_attitude.flag_executive = 1;
sc.software_SC_estimate_orbit.flag_executive = 1;
sc.software_SC_power.flag_executive = 1;
sc.software_SC_data_handling.flag_executive = 1;
sc.software_SC_communication.flag_executive = 1;
sc.software_SC_control_orbit.flag_executive = 1; % only if the orbit control (e.g. a burn sequencer) must run every step
for i_HW = 1:1:sc.true_SC_body.num_hardware_exists.num_generic_sensor
    sc.true_SC_generic_sensor{i_HW}.flag_executive = 1;
end

%% Bookkeeping (pass timers, event windows, latches)
% ...

%% Update SC mode (highest priority first)
if sc.software_SC_power.mean_state_of_charge < 30
    obj.this_sc_mode = 'Safe';
elseif <science condition>
    obj.this_sc_mode = 'Science';
    sc.true_SC_camera{1}.flag_executive = 1;
elseif <a ground station sees the SC> && <downlink wanted>
    obj.this_sc_mode = 'DTE Comm';
else
    obj.this_sc_mode = 'Cruise';
end

end
```

- The core updates `obj.this_sc_mode_value` from `obj.this_sc_mode` after your function returns, and reads
  the executive time from the onboard clock (`obj.time`, `obj.date`); `mission.true_time.time` is the same truth
  time and is fine for simulation bookkeeping.
- All MuSCAT classes are handle classes: `sc = mission.true_SC{i_SC}; sc.x.flag_executive = 1;` changes the
  mission object directly. Functions still return `obj` by convention.
- Useful fields: `sc.software_SC_power.mean_state_of_charge` [%], `sc.software_SC_data_handling.mean_state_of_data_storage` [%]
  and `.total_data_storage` [kb], `sc.true_SC_orbit_propagation.flag_visible_Sun` / `flag_visible_Earth`,
  `sc.software_SC_estimate_orbit.position` / `velocity` [km, km/s, Sun-centred J2000],
  `mission.true_target{i}.position`, `mission.true_solar_system.SS_body{mission.true_solar_system.index_Earth}.position`
  (and `index_Sun`), `[flag_visible, elevation_angle] = func_check_GS_SC_visibility(mission.true_GS_radio_antenna{i_GS}, mission, i_SC)`.
- Use `if/elseif` chains with explicit priority, and **latches with hysteresis** (enter Recharge at SoC ≤ 40 %,
  leave at ≥ 80 %; start downlink above X % memory, stop below Y %) so modes do not chatter. A short lockout after
  a mode change also helps.
- Keep the per-mode power arrays (`data.instantaneous_power_consumed_per_SC_mode`) in the same order as
  `sc_modes`, with a comment line listing the mode names above each array.
- If the executive switches generic sensors on by index, check their `name` with `strcmp` (hardware order matters).
- Executive constructor: set the initial mode, `this_sc_mode_value = func_find_this_sc_mode_value(obj, obj.this_sc_mode)`,
  all `obj.data.*` state, and preallocate `obj.store.<x> = zeros(mission.storage.num_storage_steps, n)`.
  Executive store: `obj.store.<x>(mission.storage.k_storage,:) = obj.data.<x>;`.

### 4.4 Attitude control (Oracle pattern)

```matlab
function obj = func_update_sw_SC_control_attitude_<Name>(obj, mission, i_SC)
obj = func_set_pointing_vectors_<Name>(obj, mission, i_SC);   % per-mode primary/secondary vectors (any helper name)
obj = func_compute_desired_attitude_Array_Search(obj);        % -> obj.desired_attitude from the two vector pairs
obj.desired_angular_velocity = zeros(1,3); % [rad/sec]
switch obj.data.submode_software_SC_control_attitude_selector
    case 'Oracle'
        obj = func_update_sw_SC_control_attitude_Oracle(obj, mission, i_SC);      % jumps to desired_attitude
    case 'Simple Slew'
        obj = func_update_sw_SC_control_attitude_Slew(obj, mission, i_SC);        % rate-limited, sets obj.flag_slew
    otherwise
        error('<Name> Attitude Control submode not defined!')
end
end
```

The pointing-vector function sets, per mode, a body-frame `obj.data.primary_vector` and its inertial target
`obj.data.desired_primary_vector`, plus a `secondary_vector` / `desired_secondary_vector` pair (e.g. instrument →
target with arrays → Sun; antenna → Earth with arrays → Sun; engine → ΔV direction with arrays → Sun). Use the
**estimated** orbit (`software_SC_estimate_orbit.position`) for directions. End the `switch` with
`otherwise error(...)` so a new mode without pointing is caught.

- An instrument's target reaches the attitude only through this function: e.g. read the telescope's
  `desired_RA` / `desired_Dec` [deg] and point `true_SC_telescope{1}.orientation` along
  `[cosd(Dec)*cosd(RA), cosd(Dec)*sind(RA), sind(Dec)]`.
- Array normal in the body frame: `true_SC_solar_panel{i}.shape_model.Face_orientation_solar_cell_side` (average
  the panels if there are several).
- **Simple Slew** (core, no actuators): rotates at most `max_slew_rate` [rad/s] per attitude step toward
  `desired_attitude` and sets `obj.flag_slew = 1` while slewing. Use a 10 s attitude step for it. Oracle is
  instantaneous: model slew time in the instrument instead (Section 5.2).
- **Side-looking instrument** (off-nadir look angle θ): primary = the body boresight, desired = `cosd(θ)*(-r̂) +
  sind(θ)*ĥ` (ĥ = orbit normal, or −ĥ for the other side). Pointing a tilted boresight straight at nadir cancels the
  tilt.
- **Attitude set directly** (nadir with yaw steering, roll profiles), without the vector pairs:
  1. Build the body→J2000 DCM `R = [x_b, y_b, z_b]` (columns = body axes in J2000).
  2. Convert it to a quaternion (scalar last) and pass it through `func_quaternion_properize`.
  3. Set `mission.true_SC{i_SC}.true_SC_adc.attitude = q`, then call
     `func_update_true_SC_ADC_rotation_matrix(mission.true_SC{i_SC}.true_SC_adc)` and
     `func_update_true_SC_adc_store_attitude(mission.true_SC{i_SC}.true_SC_adc, mission)` (the ADC has already stored
     this attitude step; without it `store.attitude` keeps the attitude before the move). The core Oracle and Slew
     functions do both.
  4. Also set `obj.desired_attitude = q`.

  Evaluate time-varying profiles at `mission.true_time.time_attitude` (the attitude loop time).
- **Sun-tracking arrays (single-axis drive):** the executive may update
  `true_SC_solar_panel{i}.shape_model.Face_orientation_solar_cell_side` (body frame) every step. Solar power and SRP
  read it each step, but the panel's vertices, face centers and mass properties do not turn with it (no gimbal
  model yet).

Oracle sets the attitude directly (no actuators). Closed-loop control (PD to reaction wheels/thrusters, Kalman
filter, momentum dumping) is a separate sub-mode with sensors, actuators and a much smaller attitude step.
- The primary and secondary body vectors must not be parallel (e.g. instrument, antenna and array normal all on +Z),
  or the roll about them is arbitrary.

**Closed-loop attitude recipe** (the reusable helpers are in the core, under `mission_specific/`; find them with
`which`):
1. Time: `time_step_attitude = 0.1` s (and a short `time_step`, 1-5 s); runs of hours. The crash check then runs on
   `time_step_position_array` = min(10, step, attitude step) by default.
2. Hardware: reaction wheels and RCS thrusters (fields in Section 3.7), star tracker and IMU if the attitude is
   estimated.
3. Executive: `data.inertia_BF` (flight-software knowledge of the inertia), and the sensors / power software on.
4. Desired torque, into `obj.desired_control_torque`:
   - `function_update_desired_control_torque_asymptotically_stable(obj, mission, i_SC)` (core); or
   - a mission PD law: `J·(Kd·Δω + Kp·Δθ) + J·α_ff + ω × Jω − τ_disturbance_ff`, with `J = executive.data.inertia_BF`.

   The core `function_update_desired_control_torque_PD` calls a function that is not in the core and needs
   `executive.data.inertia_BF`; write your own PD until it is fixed.
5. Actuator selection, in priority order:
   - **desaturate** (`func_is_desaturation_needed` / `func_handle_desaturation`) when a wheel is saturated;
   - **RCS** (`func_decompose_control_torque_into_thrusters_optimization_kkt(obj, mission, i_SC, torque)`) when the
     error is above `reaction_wheel_attitude_control_threshold` or the torque exceeds `max_rw_torque`;
   - otherwise **wheels** (`func_compute_rw_command_pinv(obj, mission, i_SC)`).

   `func_actuator_selection_<Name>` wraps this. Direct alternative for checks: write
   `true_SC_adc.control_torque` (no actuators).
6. Slews: a slew planner that gives a desired quaternion, rate and acceleration profile (rate and acceleration
   limits), fed to the PD as feedforward. Stop translational thrusting while slewing if it disturbs the attitude.
7. Momentum management in the executive: trigger a desaturation mode when the wheel momentum exceeds about 80 % of
   `I·ω_max`, and latch it until the momentum is below a done threshold.
8. If generic sensors carry an "attitude control" power bucket, set it to 0 when the real actuators consume power.
9. Seeds: one master `rng(seed)`, and a derived `init_data.rng_seed` per sensor (e.g. `uint32(seed*1000 + k)`).
   Each star tracker and IMU has its own random stream (seeded from `rng_seed`, or seed 0 without it).

### 4.5 Communication software

```matlab
function obj = func_update_sw_SC_communication_<Name>(obj, mission, i_SC)
sc = mission.true_SC{i_SC};
[~, i_GS] = func_visible_GS_<Name>(mission, i_SC);   % station in use, 0 = none
if strcmp(sc.software_SC_executive.this_sc_mode, 'DTE Comm')
    sc.true_SC_radio_antenna{1}.mode_true_SC_radio_antenna_selector = "TX";
    antenna_J2000 = (sc.true_SC_adc.rotation_matrix * sc.true_SC_radio_antenna{1}.orientation')';
    to_Earth = func_normalize_vec(mission.true_solar_system.SS_body{mission.true_solar_system.index_Earth}.position ...
        - sc.software_SC_estimate_orbit.position);
    obj.this_attitude_error = func_angle_between_vectors(antenna_J2000', to_Earth'); % [rad]
    % obj.attitude_error_threshold [rad] is set by the core from init_data.attitude_error_threshold_deg
    if (i_GS > 0) && (obj.this_attitude_error <= obj.attitude_error_threshold)
        mission.true_GS_radio_antenna{i_GS}.mode_true_GS_radio_antenna_selector = "RX";
        sc.true_SC_communication_link{2*i_GS - 1}.flag_executive = 1;   % downlink
    end
else
    sc.true_SC_radio_antenna{1}.mode_true_SC_radio_antenna_selector = "RX";
    if (i_GS > 0) && (mission.true_GS_radio_antenna{i_GS}.flag_executive == 0)
        mission.true_GS_radio_antenna{i_GS}.mode_true_GS_radio_antenna_selector = "TX";
        sc.true_SC_communication_link{2*i_GS}.flag_executive = 1;       % uplink
    end
end
end
```

For a target-centred (Earth-orbit) mission, `position_target` replaces the Earth position: `to_Earth =
normalize(software_SC_estimate_orbit.position_target - position)`.

The station-selection helper, `[flag_GS_visible, i_GS] = func_visible_GS_<Name>(mission, i_SC)` (a 1 × N_GS logical
and the station in use): for each station, visible = `flag_visible_Earth` AND
`func_check_GS_SC_visibility(mission.true_GS_radio_antenna{i_GS}, mission, i_SC)`. Use this check (with
`min_elevation_angle` set on the station), not a hand-made zenith-angle test: if the executive's threshold differs
from the station's, the SC enters the downlink mode while the link sends nothing, or the other way round. Keep the current station while
it is visible, otherwise hand over to the first visible one (or the highest elevation). Cache the result in the
communication software's `data` with the time of the last update, so the executive and the communication software
share one computation per step. The executive should enter 'DTE Comm' only when at least one station sees the SC.

**Core shortcut, `'generic'`:** no mission communication function. The executive names its downlink mode
`'Telecom'`, stores the station in `obj.data.Telecom_GS_index` (> 0 only when a station sees the SC), and switches
on `software_SC_communication.flag_executive` **only in 'Telecom'** (the function errors in any other mode). It
switches on the downlink `2*i_GS-1` only: no uplink, and no antenna-pointing check, so the 'Telecom' pointing case
must point the antenna to Earth.

- The communication selector must be `'mission specific'` or `'generic'`; anything else stops with an
  error when the object is built.
- `'generic'` does nothing in a step where `Telecom_GS_index` is 0.
- Downlink without pointing the antenna (science during passes, an omni or gimballed antenna): drop the pointing
  check in your communication function and say so with `ASSUMPTION`.

### 4.6 Orbit control with burns

- `Software_SC_Control_Orbit` has two properties for burns, both 3×1, [m/s], J2000, created as zeros and stored every
  storage step by the class itself: `obj.desired_control_DeltaV` (what your controller wants) and
  `obj.total_DeltaV_executed` (the thrusters **add** what they actually delivered). Do not create or store them in
  your constructor or store function; just read and set them from your functions.
- Orbit-control constructor (`func_sw_SC_control_orbit_constructor_<Name>(obj, init_data, mission, i_SC)`) creates the
  rest of your state in `obj.data` (burn log, burn state, parameters copied from `init_data`) and its stores.
- Put a burn sequencer in the main function `func_update_sw_SC_control_orbit_<Name>` (the constructor stops if it is
  missing), and have the executive set `software_SC_control_orbit.flag_executive = 1` every time step so that it runs
  every step: state machine `'none'` → `'warming up'` → `'firing'`.
  - `'warming up'`: if the engine `thruster_state` is `'idle'`, set `flag_warming_up = true`; when it is `'ready'`,
    compute the ΔV from the current state and go to `'firing'`.
  - `'firing'`: remaining ΔV = planned − (`obj.total_DeltaV_executed` − its value at burn start); command
    `commanded_thrust = min(maximum_thrust, |ΔV_remaining|·m/Δt)` and `flag_executive = true`; end when the
    remaining ΔV is below ~1e-3 m/s; if the engine fell back to `'idle'` (timeout), warm it up again.
  - Log each burn `[date, event, |ΔV|, aim error, propellant]`.
- **300 s rule:** the engine leaves `'ready'` when more than 300 s pass without firing. With `time_step ≤ 300 s`
  the sequencer fires on the step after it becomes ready; above 300 s the engine times out in between.
- The executive keeps `software_SC_control_orbit.flag_executive = 1` and reports a 'Burn' mode while the burn
  state is not `'none'`, so the attitude points the engine along ΔV.
- **Lambert targeting:** the core solvers are in `Supporting_Functions/lambert/`:
  - `[v1, v2] = LAMBERTBATTIN_v2(r1, r2, dm, dt, mu)`: any consistent units (km with km³/s², or m with m³/s²);
    `dt` in s; `dm = 'pro'` or `'retro'`; `mu` of the central body;
  - `LAMBERTBATTIN(r1, r2, dm, dt)`: SI units (m, m/s) with the Sun's `mu` built in (heliocentric only).
  It is two-body only: wrap it in a mission helper that propagates the full model, moves the aim point passed to
  Lambert by the predicted miss, and iterates to a tolerance (e.g. ≤ 8 iterations, ~50 m).
- Trajectory-design burn lists are a **guide**: replace them with burns the controller computes from the actual
  state (legs and trajectory-correction maneuvers), unless the user wants the listed burns replayed.

### 4.7 Visualization and post-processing

- Real-time plotting must be on (`flag_realtime_plotting = 1`) for the dashboard, `viz_update_interval` and the
  video frames to be produced during the run; with it off, nothing is drawn until the end.
- `func_visualize_SC_<Name>(storage, mission, is_realtime_update)`: the dashboard (3D attitude, orbit view,
  instrument image, memory/power, mode). The core calls it during the run (if real-time plotting is on, every
  `viz_update_interval` or on a mode change). At the end, `func_visualize_simulation_data` draws the **generic**
  dashboard: call `func_visualize_SC_<Name>(mission.storage, mission, false)` yourself before and after the run.
- The core end-of-run plots include a telescope observations figure per telescope (target index vs time, where an
  index above `num_telescope_target` is Standby, and observed time per target). It reads
  `obj.data.total_Standby_time` when there was Standby. Mission plots should save under their own file names.
- For videos, save numbered PNG frames (`<Name>_Video_<k>.png`) and assemble them afterwards (ffmpeg or
  `VideoWriter`, sorting frames numerically). Use `drawnow` (not `limitrate`) before grabbing a frame. The
  executive can change `mission.storage.viz_update_interval` to get more frames during events.
- Post-run: summaries printed to the command window (event table, burn log, downlink log), mission plots exported
  as `.svg`/`.pdf`, optional Excel timelines (`writecell`).
- `main_v3` calls `cspice_kclear` at the end: **reload the kernels** you need in post-processing
  (`if cspice_ktotal('ALL') == 0, cspice_furnsh(...), end`).

---

## 5. Recipes by science domain

### 5.1 Earth Science

**Typical archetypes:**

| Archetype | Orbit | Instrument | Science trigger |
|---|---|---|---|
| Radar mapper (event response) | ~750 km sun-synchronous | One or two SAR bands on a reflector (remote sensing) | Always on; second band inside a lat/lon box |
| Altimeter / ocean pair | Two SC in close tandem | Narrow-beam radar | Latitude band + near coast or ocean grid |
| Polar ice sounder (1 to N SC) | ~600 km near-polar | Nadir radar (science radar) | abs(latitude) > 60° |
| Constellation | Several planes, LEO | One radar per SC | Always on, union coverage |
| Stereo / optical imager | ~500 km sun-synchronous | Fixed telescopes as Earth imagers | Planned collects over target tiles |
| Proximity operations | GEO or LEO pair | Wide-field camera | Point at the other SC |

| Item | Typical choice |
|---|---|
| Frame / target | `mission.frame = 'Relative'`, target `'Earth'`, `SS_body_names = ["Sun", "Moon"]`. Earth gravity is degree 20 by default: lower `gravity_degree_harmonics` (2-8) for multi-day runs at 10-60 s. |
| Orbit | Keplerian elements → `Coe2Rv` → `'Relative Dynamics'` (recipe below); or a SPICE kernel (`'SPICE'`, one kernel per SC or one kernel with an ID per SC, e.g. `spice_name = num2str(-(8000+i_SC))`). A switch (`'Compute Trajectory'` / `'Use SPICE Trajectory'`) lets one file do both. |
| Instruments | `True_SC_Remote_Sensing` (boresight cone, uses attitude) or `True_SC_Science_Radar` (central angle around the sub-SC point, no attitude), see "Coverage instruments" in Section 3.7. A radar and its reflector antenna share `location`/`orientation` (copy them from `true_SC_radio_antenna{1}`). Telescope for imagers. Generic sensors for payload electronics (per-mode power). |
| Science trigger | In the executive (recipe below): latitude band, lat/lon box, near-coast or ocean grid, orbit counter, lit/dark side, or a collect plan. Switch on a second instrument only inside its region: `true_SC_remote_sensing{2}.flag_executive = 1` (every step: flags reset). |
| Modes | `{'Science Mode', 'Telecom', 'Maximize SP Power'}`. Science usually continues during passes, so switch on the instruments in 'Telecom' too, or use a combined `'Science Mode + Telecom'` mode with a mission communication function. Add an SoC latch for 'Maximize SP Power' (it is easy to write an unreachable condition). |
| Pointing | Instrument → nadir or a side-looking off-nadir direction (Section 4.4), arrays → Sun; antenna → station or Earth in 'Telecom'. Roll slews to ground targets with a planner that respects slew-rate and acceleration limits. |
| Ground | Many stations (10-20, high latitude for polar orbits), `min_elevation_angle` set, downlink rate per network (Section 3.8, kbps), downlink only is common. |
| Time step | 1-10 s for short events and imaging, 10-60 s for multi-day mapping. Runs of hours to a week. |
| Outputs | Ground tracks with a region-of-interest box and the first UTC over it, coverage maps (single SC and union), station pass tracks, Excel timeline, data/power budgets, mode-time table, a report (`flag_write_report`). |

**Sun-synchronous orbit recipe** (mission helper, e.g. `func_sso_orbit_<Name>`):
```matlab
R_E = 6378.1363; mu = 398600.4415; J2 = 1.0826358e-3;      % [km, km^3/s^2, -]
a = R_E + h;  n = sqrt(mu/a^3);                             % [km, rad/s]
Omega_dot = 2*pi/(365.2422*86400);                          % [rad/s] Sun-synchronous precession
i = acos(-Omega_dot / (1.5*n*J2*(R_E/a)^2 / (1-e^2)^2));    % [rad]
s = cspice_spkezr('SUN', mission.true_time.t_initial_date, 'J2000', 'NONE', 'EARTH');
RA_Sun = atan2(s(2), s(1));                                 % [rad]
RAAN = RA_Sun + (LTAN_hours - 12)*pi/12;                    % [rad] LTAN 6 = dawn-dusk, 12 = noon
oe = mean2osc([a; e; i; RAAN; w; M], 1);                    % optional: mean -> osculating (J2, Earth constants only), Supporting_Functions/mean_osc
rv = Coe2Rv(oe, mission.true_target{1}.mu);                 % 6x1 [km; km/s], Earth-centred J2000
init_data.position_relative_target = rv(1:3)';
init_data.velocity_relative_target = rv(4:6)';
```
- Print the beta angle `asind(dot(s_hat, h_hat))` and the Sun-orbit-normal angle, to check the dawn-dusk (beta near
  ±90°) or noon (near 0°) geometry.
- The apparent Sun RA gives true (not mean) solar time, up to ~16 min off; mark it ASSUMPTION or apply the equation
  of time.
- When a study needs a given local time over a region at a given date, put the start date, `t_final` **and** RAAN in
  the `this_phase` table, and `error` on an unknown phase name.

**Science trigger recipe** (executive):
- Latitude and longitude:
  `[r, lon, lat] = cspice_reclat(mission.true_target{1}.rotation_matrix' * sc.true_SC_orbit_propagation.position_relative_target')`.
  - `rotation_matrix` is body-fixed → J2000, hence the transpose. `lon` and `lat` are in rad, geocentric.
  - Use `cspice_recgeo` with the Earth flattening when geodetic latitude matters.
- Boxes and coast distances: wrap longitude differences into [−180, 180)
  (`mod(dlon + 180, 360) - 180`), or boxes across the date line fail.
- Coast and ocean grids: precompute them once (a `<Name>_Pre.m` script writing a `.mat` in `SC_data/<Name>/`) and load
  them in the executive constructor.
- Orbit counter: `prev_lat <= 0 && lat >= 0` increments `data.orbit_plane`. Gate science with `mod(orbit_plane, N)`.
- Lit side: angle between SC and Sun seen from the Earth centre ≤ 90°, or the core `flag_visible_Sun`.
- Preallocate every executive store field in the constructor (e.g. latitude, longitude, altitude, orbit counter,
  station index), so the stores do not grow each step.

**Collect planning to ground targets** (optical imagers):
- Targets become tiles (swath × strip) on the Earth from a CSV (name, lat, lon, extent, priority).
- Every few hours, an onboard predictor (a simpler model than the truth, e.g. J2-J6 zonal; keep it separate and
  report its error) finds passes.
- A greedy scorer chooses collects:
  - score by priority, never imaged, age, and roll penalty;
  - feasibility: rest-to-rest slew trapezoid (max rate and acceleration) to and from the neighbours;
  - a daily collect budget and a minimum revisit time per tile.
- The plan becomes a roll timeline; the attitude function evaluates it at `time_attitude` (direct-DCM recipe, Section 4.4).
- Events shorter than a time step (a 14 s scan at a 10 s step): use the overlap of the event window with
  `[t − dt, t]` to set the mode, a time-weighted power, and the data fraction.
- A telescope used as a fixed Earth imager: one dummy target (`num_telescope_target = 1`, RA/Dec 0). The executive
  switches it on only while imaging. The main function sets the data from the overlap. Carry the payload power on
  one object only (telescope or generic sensor), not both.

**Multi-spacecraft in Earth orbit:**
- **Formations and constellations:** wrap the whole spacecraft block in `for i_SC = 1:mission.num_SC` with
  `if i_SC == ...` branches for the differences, and per-SC `mode_selector_name = '<Name>_<Role>'` where the logic
  differs. Each SC gets its own **absolute** initial state:
  - Same plane, half an orbit apart: same RAAN, mean anomaly (or argument of latitude) + 180°.
  - Separate planes: RAAN offsets.
  - Walker constellation `i: T/P/F` (T SC, P planes, phasing F): plane `p = floor((i_SC-1)/(T/P))`, slot
    `s = mod(i_SC-1, T/P)`, `RAAN = RAAN_0 + p*360/P`, `M = s*360*P/T + p*360*F/T` [deg].
    - A square grid (`f = ceil(sqrt(N))`) gives uneven planes when N is not a square; use Walker instead.
  - One kernel per SC, or one kernel with an ID per SC.
  - Note: `'Relative Dynamics'` is relative to the *target body*, not to another SC.
- **Proximity operations / inspection / rendezvous:**
  - Orbits: near-identical, with a small semi-major-axis offset Δa for a slow along-track drift (about 3πΔa per
    orbit).
  - Estimator: a mission orbit estimator (`'mission specific'`, its own `mode_selector_name`) copies the core Truth
    fields (`position`, `velocity`, `position_relative_target`, `position_target`, `index_relative_target`, ...) plus
    the other SC's `data.other_SC_position` / `_velocity`. All SC are propagated before any estimator runs.
  - Pointing: primary = camera → other SC, secondary = antenna → Earth.
  - Rendering the other SC: a `'mission specific'` camera draws each `true_SC_body.shape_model{k}` and solar panel of
    the other SC.
    - Vertices to km: `1e-3*((R*(V - location_COM)')' + location_COM) + position_relative_target`, with `trisurf` and
      `true_SC_body.rgb_color` (optional body field).
    - Camera: `campos` = own position, `camtarget = campos + d*boresight` (offset by `campos`), `camup`,
      `camva(FOV)`, a local light from the Sun.
- **Shared ground stations:** every SC gets 2 × N_GS links to the same station list, with `'Multi-SC per GS'`
  (its rules are in Section 3.8).
  - Competing networks: keep team index ranges in `True_Ground_Station` `init_data.data` (e.g. `Blue_start_GS`,
    `Blue_end_GS`). The executive's station search must apply them: no core class reads them.
- **Ground-station enterprise** (command and latency studies):
  - Set `num_GS_enterprise` in `True_Ground_Station`, and create `mission.software_GS_enterprise{i}` with
    `Software_GS_Enterprise(init_data, mission, i)` (`'mission specific'`, function names in Section 4.1).
  - Protocol, all in mission code:
    1. The enterprise function creates commands (struct `{name, id, generation_time, uplink_time, execution_time}`)
       in its `data.command_array`.
    2. When its SC is in a pass, it stamps the uplink time and appends them to
       `mission.true_SC{i}.software_SC_executive.data.Enterprise_command_array`.
    3. The executive runs one command per step (`switch cmd.name ... otherwise error`), stamps the execution time back
       in the enterprise's `data.command_timing_array`, and moves the command to a past-commands list.
  - Latency = execution − generation time. Seed the random generator.
- **Dashboards for many SC:** `Storage` `num_viz_SC` limits the **core** panels; a mission dashboard must apply it
  itself. Keep real-time plotting off or slow for 10+ SC.
- **Checks for shared stations:** per-station received data vs the sum of the data removed by the SC, and the number
  of SC per station per step.

### 5.2 Astrophysics

**Typical archetypes:**

| Archetype | Orbit | Targets | Scheduling style |
|---|---|---|---|
| Large observatory | Sun-Earth L2 (kernel, `'SPICE'`) | Hundreds of targets in science cases, several instruments | Fixed horizons (e.g. 12 h), least-served science case first, rate-limited slew + thermal settling |
| Small pointed telescope | Sun-synchronous LEO (kernel) or Earth-trailing heliocentric | A few primary stars with time goals + secondary fillers | Short blocks (e.g. 30 min), primaries first, fixed slew charge |
| Survey telescope | Dawn-dusk LEO (Keplerian, `'Relative Dynamics'`) | Hundreds of fields in programs, required exposure each | Hold a target until it sets, fixed slew charge |

| Item | Typical choice |
|---|---|
| Frame / target | Earth as the only `true_target` (`'Earth'`; communication and relative frame); `SS_body_names = ["Sun", "Moon"]`. `'Relative'` for LEO; `'Absolute'` or `'Relative'` for L2. |
| Orbit | L2 / heliocentric / LEO kernel: `cspice_furnsh` the kernel and use `'SPICE'` with `name_relative_target = 'Earth'` (a stand-in kernel is fine, marked ASSUMPTION); paste the kernel coverage in a comment and check the run lies inside it. LEO from elements: `Coe2Rv` → `'Relative Dynamics'`; print the Sun-orbit-normal angle to check the dawn-dusk geometry (RAAN follows from the Sun's RA at the epoch). |
| Environment | SRP and gravity gradient usually off (`enable_SRP = 0`, `enable_G2 = 0`) with Oracle attitude; lower `gravity_degree_harmonics` for long LEO runs. |
| Instrument | One `True_SC_Telescope` with `'mission specific'` (contract below). Several instruments behind one telescope: one telescope object, with an instrument column in the target table that sets data rate and overheads. `True_Stars` with `maximum_magnitude` ~10 for narrow fields. |
| Visibility | A separate pre-processing script `<Name>_Visibility.m` (below), loaded into the telescope's `init_data.data`. |
| Scheduler | In `func_update_true_SC_telescope_<Name>` (below). |
| Attitude | Oracle, plus slew time counted in the telescope; or `'Simple Slew'` (`max_slew_rate` ~0.05-0.1 deg/s for large observatories, 10 s attitude step). Boresight → target; secondary: arrays → Sun (best for power), or `orientation_up` → celestial north `[0 0 1]` (fixed image orientation; undefined for targets near Dec ±90°). |
| Modes | `{'Science Mode', 'Maximize SP Power', 'Telecom'}` (or `'Science Mode + Telecom'` when the antenna can downlink while observing). |
| Ground | 3 deep-space stations for L2 / heliocentric (~28 Mbps class); near-Earth networks of 5-15 commercial stations for LEO (hundreds of Mbps). Usually downlink only (uplink rate 0). |
| Time step | 300 s for L2 (months to a year), 60 s for LEO (days to years); the visibility table must use **exactly** the simulation start date and step. |
| Outputs | Target index vs time, observed vs desired time per target and per science case, slew/settle/Standby totals, memory with downlink markers, daily downlink table. |

**Telescope contract** (`'mission specific'`): three functions, all with `obj` = the telescope.

- **Constructor** `func_true_SC_telescope_constructor_<Name>(obj, init_data, mission, i_SC, i_HW)`. It runs inside
  `True_SC_Telescope` after `init_data.data` has been copied to `obj.data`. It **must** set:
  - `obj.num_telescope_target` [integer];
  - `obj.names_of_telescope_targets` {1×N cell of strings};
  - `obj.RA_Dec_of_telescope_targets` [N×2, deg];
  - `obj.this_telescope_target_idx` [integer] (the initial target);
  - `obj.desired_RA`, `obj.desired_Dec` [deg].

  The core then sets `obj.obs_time_telescope_target = zeros(1, N)` [sec]. Without a constructor these stay empty,
  and the error appears much later.
  Also initialize the scheduler state in `obj.data`: `total_Standby_time` (the core plot reads it),
  `total_Slew_time`, `this_Slew_time`, `threshold_Slew_time` [sec]; settling totals if modelled; time per science
  case. Preallocate `obj.store.<x> = zeros(mission.storage.num_storage_steps, n)` for each.
- **Main** `func_update_true_SC_telescope_<Name>(obj, mission, i_SC, i_HW)`:
  - It runs only when the executive switched the telescope on, and only when `measurement_wait_time` has passed
    (use 0 so it runs every step).
  - It **must set** `obj.instantaneous_data_generated_per_sample` [kb] every call: the core does not compute it in
    `'mission specific'` mode. Use `instantaneous_data_compression * instantaneous_data_generated_per_pixel *
    prod(resolution)` per image, or a per-instrument rate × time step. Set it to 0 while slewing, settling or in
    Standby.
  - It sets `desired_RA` / `desired_Dec` (read by the pointing function), `this_telescope_target_idx` (N + 1 =
    Standby), and adds `time_step` to `obs_time_telescope_target(idx)` only while observing.
- **Store** `func_update_true_SC_telescope_store_<Name>(obj, mission)`: called after the core store. The core stores
  target index, observed time and RA/Dec **only while the telescope is on**. Rows from Telecom or Recharge steps
  stay 0 (account for that in plots), so store running totals every step in the mission store.

**Scheduler pattern** (inside the telescope main function):
1. **Re-plan** when a counter kept by the executive reaches a horizon boundary:
   `mod(executive.data.Science_index, ceil(threshold_time_horizon/time_step)) == 0`.
   - The executive adds 1 to `Science_index` in each science step and sets it to −1 in other modes.
   - The telescope sets it to −1 when a target is finished or it goes to Standby, so the next science step re-plans.
   - Hold-until-set variant: re-plan only at −1 (target lost or done).
2. **Look up the visibility row** with `k = find(obj.data.time_array <= mission.true_time.time, 1, 'last')`.
3. **Choose** among targets with `time_horizon_visibility(k, j)` true (or ≥ the slew time when it holds the
   remaining visible time) that are **not yet finished**:
   - Lowest `obs_time_telescope_target ./ desired_obs_time_telescope_target`.
   - Science-case priority: first the case with the least accumulated observed time, then its least-complete target.
   - Tiered: primaries first, then secondaries, then keep the current target while it is instantaneously visible.
4. **Between re-plans**, drop to Standby if `instantaneous_visibility(k, idx)` is lost.
5. **Slew → settle → observe accounting** each step:
   - Slew while `this_Slew_time < threshold_Slew_time` (e.g. 300 s), or while the Slew controller's `flag_slew == 1`.
   - Settle for a per-instrument time (it may grow with the change in Sun angle, for thermal settling).
   - Observe: add `time_step` to the observed time and generate data.
   - Reset `this_Slew_time` only when the target **changes**: re-selecting the same target at a horizon must not
     charge a new slew.
   - Count science-case time only while observing.
6. **Standby** (index N + 1, no data): keep the previous direction if it still passes all keep-outs (live Sun,
   Earth, Moon positions; include an anti-Sun limit if there is one), otherwise draw random directions until one
   passes. Draw `Dec = asind(2*rand-1)` for a uniform sky, use a seeded RNG, and cap the number of tries.
7. **Stop** the run when every target is done: `mission.storage.flag_stop_sim = 1`.
8. **Optional schedule replay:** a pre-computed schedule (target index vs time, e.g. from a scheduling tool) is
   resampled onto the visibility time grid and read instead of choosing, for a dynamic-vs-planned comparison.

Keep the choice options in `init_data.data` (e.g. `suboption`), not hard-coded in the function. Make the initial
target explicit (`ASSUMPTION`).

**Executive pattern:**
- **Station check:** `[flag, ~] = func_check_GS_SC_visibility(mission.true_GS_radio_antenna{i_GS}, mission, i_SC)`
  for each station, with `min_elevation_angle` set on the station.
  - Keep the current station while it is visible (hand-over rule), and store it in `obj.data.Telecom_GS_index`
    (0 = none).
  - The check is geometric only. For L2 or heliocentric orbits also require `flag_visible_Earth`.
- **Recharge latch:** enter 'Maximize SP Power' at SoC ≤ 30 %, leave at ≥ 60 %.
- **Telecom latch:** enter when a station is visible and memory > 50 %, leave at memory ≤ 1 %.
  - If the latch is set but no station is visible, go back to Science; do not hold the spacecraft in Recharge.
- **Daily downlink:** reset `downlink_time_today` at each new day (`floor((t - t_initial)/86400)`), and latch Telecom
  until at least `threshold_daily_downlink_time` (e.g. 3600 s) is reached.
  - Start a daily pass only between observations (the step before a re-plan: `mod(Science_index + 1, n_horizon) == 0`,
    or after the previous target finished), so a target is not cut.
  - The communication function adds `time_step` to `downlink_time_today` while the link is on. The executive sees
    it one step later.
- **Science:** switch on `true_SC_telescope{1}.flag_executive` and add 1 to `Science_index`.
- **Telecom:** switch on `software_SC_communication.flag_executive`. In 'Science Mode + Telecom' switch on both.

**Visibility pre-processing script** (run once for a time span ≥ the simulation):
1. Load `naif0012.tls`, the planetary ephemeris (`de442.bsp`) and the SC kernel.
   - Build `time_array = (0:time_step:t_final)'` and `date_array = cspice_str2et(t_initial_date_string) + time_array`,
     with the **same** start string and step as the mission file.
2. SC, Earth and Moon positions relative to the Sun (`cspice_spkezr(..., 'J2000', 'NONE', 'SUN')`).
   - LEO from elements: run the mission first in an orbit-only phase for the full span (Oracle attitude, no
     instruments, `time_step_storage` = the visibility step).
   - Then interpolate its `true_SC{1}.true_SC_orbit_propagation.store.position` (Sun-centred J2000 [km]) at
     `true_time.store.date` onto `date_array`. Check for NaN outside the run.
3. Read the target table (`readtable(xlsx, 'Sheet', ..., 'Range', ...)`): names, RA/Dec [deg], magnitude, required
   time, science case, instrument.
   - Galactic coordinates: convert with the J2000 galactic rotation (e.g. `cspice_pxform('GALACTIC', 'J2000', 0)`).
   - Required time from an exposure-time calculator, with clamps (min/max per target) in the same script.
   - Put the sheet name and range in variables at the top, not inline.
4. Per target and time, compute the angles between the boresight direction
   `[cosd(Dec)*cosd(RA), cosd(Dec)*sind(RA), sind(Dec)]` and the directions to the Sun, Earth and Moon.
   - Typical keep-outs: Sun > 45-90° (and < 135° for a sunshade); Earth > `asind(R_E/d)` + 0-60°; Moon > its own
     limb (`asind(1737.4/d_Moon)`) + 0-30°.
   - Compute the limb angles per step, not once (non-circular orbits, Moon distance).
   - `instantaneous_visibility(k, j)` = AND of all (logical, `num_time_step × N`).
5. Time-horizon visibility, one of:
   - Logical: `time_horizon_visibility(k, j) = all(instantaneous_visibility(k:k+n, j))`, with `n = ceil(horizon/time_step)`.
   - Remaining visible time [sec], by a backward pass:
     `T(k, j) = instantaneous_visibility(k, j) * (T(k+1, j) + time_step)`.

   Index with `(k, j)`, never `(k*j)`.
6. Save `<Name>_visibility_<days>days_<N>targets_<step>sec.mat` with:
   - `time_array`, `date_array`, `time_step`, `t_final`, `t_initial_date_string`;
   - `instantaneous_visibility`, `time_horizon_visibility`, `threshold_time_horizon`;
   - the thresholds `threshold_Sun_angle`, `threshold_anti_Sun_angle`, `threshold_Earth_angle`, `threshold_Moon_angle`;
   - the target list (`num_telescope_target`, `names_of_telescope_targets`, `RA_Dec_of_telescope_targets`,
     `desired_obs_time_telescope_target`, a target data matrix, science-case names).

   Then make check plots (visibility vs time, percent of time visible per target, RA/Dec map).
   - Size: N × steps grows fast (350 targets × 3 years at 60 s ≈ 5·10⁸ values). Keep `logical`, store the
     remaining-time table as `single`, or use a coarser step.

**In the mission file:**
- Load the file into a struct (`vis = load(file)`; a bare `load` overwrites workspace variables like `time_step`),
  copy its fields into the telescope's `init_data.data`, and error if any of these fail:
  - `vis.time_step == mission.true_time.time_step`;
  - `vis.t_final >= mission.true_time.t_final`;
  - `abs(vis.date_array(1) - mission.true_time.t_initial_date) < 1` (or compare the start strings).
- Also keep `mission.storage` storing every step: plots that index the visibility table by storage row need it.

### 5.3 Planetary

**Typical archetypes:**

| Archetype | Target and frame | Orbit source | Main events |
|---|---|---|---|
| Outer-planet orbiter | Built-in planet or `'mission specific'` sphere; `'Relative'` | Elements in the body-equatorial frame, `'Relative Dynamics'`, or a kernel | Rev counter, lit side, latitude, Telecom on Earth visibility |
| Icy-moon orbiter (mapping, radar) | Moon as target; planet and large moons in `SS_body_names`; `'Relative'` | Designed kernel (`'SPICE'`), one per campaign | Latitude band on a pass direction, revisit stride over orbit planes, ConOps table, daily ground-time cap |
| Icy-moon flyby campaign | As above | Designed kernel (`'SPICE'`) | Altitude below a threshold (flyby), plume crossing (latitude, altitude, outbound), eclipse |
| Multi-asteroid flyby tour (carrier + probe) | `'mission specific'` small bodies, one per flyby; `'Absolute'` | `'Absolute Dynamics'` from the kernel state (back-propagated if needed) | Flyby window and apparent size, burns, post-flyby downlink |

| Item | Typical choice |
|---|---|
| Frame | `'Relative'` for orbiters around one body; `'Absolute'` for heliocentric cruises and tours. |
| Solar system | Sun + Earth always (Section 3.2 for valid names). Around a moon: the central planet and the other large moons (gravity, occultation of the Sun and Earth). For a tour: the main perturbers (Moon, Mars, Jupiter). Never the target itself. |
| Targets | Built-in names, or `'mission specific'` (Section 3.3): SB_data folder per body, borrowed generic shape when none exists, H→diameter with an assumed albedo, assumed density and rotation, all flagged. Around a moon, the moon is the target and the planet an `SS_body`. Tours: one target per flyby body. |
| Orbit | Orbiters: elements in the body-equatorial frame (Section 3.6), or the SC kernel with `'SPICE'`. Tours with maneuvers: `'Absolute Dynamics'` started from the kernel state, the kernel used as a guide. If the run starts before the kernel, propagate the kernel's first state backward (`ode45`, Sun + loaded bodies, same force model; leave SRP off in the simulation if the helper has no SRP). No atmospheric drag model exists: low orbits around an atmosphere need a mission `disturbance_force` (ASSUMPTION). |
| Trajectory input | SC kernels (check coverage with `cspice_spkcov`, start 1 s inside), text files of encounter epochs and burns (a mission reader; trajectory tools usually write ephemeris time, so convert with `cspice_str2et([date ' TDB'])` after loading the leap-seconds kernel; burns are ΔV vectors in J2000, check km/s vs m/s). **Verify the listed encounters against the kernel** (which body is actually closest). Several kernels with the same NAIF ID overwrite each other: load only the one for the phase. |
| Maneuvers | Lambert targeting (core Battin solvers, Section 4.6) to an aim point (e.g. k diameters off the body on the sunlit side, perpendicular to the relative velocity), corrected by propagating the full model and iterating (check convergence; do not fire on a large aim error); leg burns after each event plus trajectory-correction burns at fixed lead times, skipped if too close to the previous burn. Burn sequencer in the orbit control main function, run every step (Section 4.6). |
| Events | See the recipes below. |
| Instruments | Camera (`'generic'`, or a mission renderer that relights the body for a "well lit" view, marked unrealistic; `'Tycho-2'` stars to magnitude ~12 for a ~1° narrow-angle camera; `flag_show_camera_plot = 1` for any image); remote sensing for spectrometers and in-situ instruments (gate them by event in the executive, not by FOV: with a placeholder FOV the coverage counts mean nothing); science radar with a custom coverage; science processor for onboard products (Section 3.7). |
| Power | Far from the Sun the flux is 1361/d² W/m² (about 15 W/m² at 9.5 AU, 3.6 W/m² at 19.5 AU): print the array power at the operating distance before the run and compare it with the loads. Back out cell efficiency from a reference power. RPS for radioisotope power. Recharge latch with hysteresis (enter ≤ 40 %, leave ≥ 80 %). Do not count the radio TX power both in the antenna and in a per-mode bus bucket. |
| Modes | Cruise, Burn, Flyby/Science, Eclipse, DTE Comm (periodic passes), Safe, Recharge; after each flyby a post-event downlink until memory is below a small threshold (logged), then reset the periodic pass timer. Put science above Eclipse if the science must happen in shadow. |
| Ground | 3 deep-space stations with coordinates, `'Multi-SC per GS'` if several SC. |
| Time step | 60 s for camera and burn tests, ≤ 300 s for the full multi-year run, 10 s or less around one flyby (rule below). Closest approach at a coarse step: estimate after the run from the nearest sample, `t* = -(r·v)/(v·v)`. |
| Outputs | Dashboard video frames (only drawn with real-time plotting on, Section 4.7), orbit plot (`.svg`/`.pdf`), event and burn tables, downlink log, ground tracks for orbiters, Excel timeline. Stored histories: `true_SC{i}.true_SC_orbit_propagation.store.position`, `true_target{i}.store.position`, `true_time.store.date` (rows `1:mission.storage.k_storage`). |

**Event recipes** (executive):
- **Body-fixed position:** `[r, lon, lat] = cspice_reclat(mission.true_target{i}.rotation_matrix' * sc.true_SC_orbit_propagation.position_relative_target')`; `alt = r - mission.true_target{i}.radius`.
- **Rev counter and lit side:** `prev_lat <= 0 && lat >= 0` increments `data.orbit_plane`; lit side if the angle between SC−target and Sun−target is ≤ 90°. Store `prev_lat` and preallocate every stored field in the constructor.
- **Latitude band on one pass direction:** e.g. enter science when `lat` is inside the band and decreasing (`prev_lat > lat`), stay latched while inside. Revisit stride across orbit planes: `mod(orbit_plane - prev_plane, stride) == bias`.
- **Daily ground-time budget:** reset `ground_time_today` when `floor(t/86400)` changes, add `time_step` per pass step, stop passes at the cap.
- **ConOps table from Excel:** `init_data.data.ConOps_table = readcell(xlsx)` into the executive; look up the mode by (cycle, lit/dark side, rev), updated on each side change; `ismissing(cell)` → a default mode; `error` on an unknown string or a cycle past the last row.
- **Altitude-triggered flyby:** `alt <= h_threshold`. Time spent below the threshold ≈ `2*sqrt((R+h_th)^2 - (R+h_CA)^2) / v_rel` (e.g. 30 s for a 50 km closest approach, a 60 km threshold and 5 km/s): use `time_step` ≤ that/5, or an event phase at a fine step, or the flyby is missed.
- **Plume crossing:** latitude below a limit, altitude below the plume height, and moving away from the moon (`dot(r_rel, v_rel) > 0`).
- **Tour flyby window:** ± hours around the epoch (e.g. ±6 h) AND target large enough in the image (apparent size in pixels = (D/dist)/(deg2rad(FOV)/resolution(1)), e.g. ≥ 2 px). After closest approach, when the body drops below the threshold, switch `index_relative_target` / `name_relative_target` on both the propagator and the orbit estimator so the camera follows the next body.

**Mothership with deployed probes** (one carrier, one or more daughterships):
- Simulate only the probes that act; carry the others as `mass.supplement` point masses on the carrier.
- At t = 0 both SC start from the same state (the probe's trajectory state). The crash check is against targets
  and solar-system bodies only, so co-located SC are fine. The deployed probe is a separate SC from the start
  (its mass is not in the carrier's supplements).
- Separate them with a small carrier burn shortly after deployment (e.g. anti-Sun direction, a few m/s), as a
  ΔV-terminated burn in the carrier's orbit control. Report the separation distance at the end. Keep the burn state
  in the orbit control's own `data` (the executive reads it), not in the executive's.
- Give each SC its own `mode_selector_name` role suffix where the logic differs (`<Name>` for the carrier,
  `<Name>_DS` for the probe).
- **Shorter test phases that start later** (e.g. one leg) need the state at their start: either start them from
  the probe's kernel state (the carrier is then less meaningful), or restart from a saved run. Take their epochs
  from the tour reader, not typed in.

#### 5.3.1 Planetary Defense

**Typical archetypes:** kinetic impactor with terminal guidance; ion-beam (or other slow-push) deflection with a
spacecraft hovering near the asteroid.

| Item | Kinetic impactor | Slow-push deflection (hover) |
|---|---|---|
| Frame | `'Absolute'` | `'Absolute'` |
| Target | `True_Target_SPICE`: a built-in small body, or `'mission specific'` (shape, gravity, rotation); its radius is the gravity-file R | `True_Target_Computed` (integrated, accepts `control_force`; hard-coded cases, Section 3.3) so the push really changes its orbit |
| Solar system | Sun, Earth | All planets as barycenters + Moon (accurate relative motion over long hovers) |
| SC orbit | `'Absolute Dynamics'` from a designed approach kernel (`cspice_spkezr(..., 'SUN')`) | `'Relative Dynamics'` at the hover point (target position − d·v̂ + offset), or absolute `position`/`velocity`; optional external propagator through `'mission specific'` |
| Guidance | Below | Below |
| Physics model | Impact = core crash check against the target radius; it sets `mission.storage.flag_stop_sim`. The default `time_step_position_array` (≤ the attitude step) gives a fine crash-check grid | A science processor on the pushing thruster (below) |
| Attitude | Closed loop (Section 4.4): wheels for small errors, RCS for large errors or high torque, desaturation with RCS | Closed loop with a Kalman filter (attitude-GNC add-on), slew planner, PD with EP-torque feedforward; desaturation with EP thrusters or RCS |
| Modes | Point camera to target / Point engine along ΔV / DTE Comm / Maximize SP Power, with a mode-change lockout (e.g. 100 s) | Point beam to target / DTE Comm (gimballed antenna, beam pointing continues) / Desaturate / Maximize SP Power |
| Time step | 1-5 s, attitude 0.1 s, runs of hours to days | 5 s, attitude 0.1 s, position array 1 s, runs of hours |
| Extras | | Random-seed section first; dispersions of flight-software mass/COM/inertia knowledge vs truth; knowledge-error histories; configuration and failure-case switches; Monte Carlo runner |

**Terminal guidance (kinetic impactor):**
1. Every `max_time_before_control` (e.g. 45 min), unless a burn is pending or the SC has crashed: predict the closest
   approach by propagating the estimated SC and target states (e.g. `ode113` two-body over a horizon of days).
2. Skip if too close and closing (e.g. < 3 km), less than a minimum time before impact (e.g. 60 s), or short of fuel.
3. Lambert from the SC state at `t + lead` (e.g. 30 min) to the target position at the predicted intercept:
   `desired_control_DeltaV = v1 − v(t+lead)` [m/s]; fuel `m·|ΔV|/(g0·Isp)`. Keep the intercept time and point
   consistent (adjust both together).
4. Start the engine warm-up `warm_up + margin` before the burn; burn when the time has come, the engine is pointed
   (attitude error from `func_get_attitude_error` below e.g. 0.03 rad) and the fuel suffices (× margin).
5. Thrust = `min(max_thrust, |ΔV_remaining|·m/Δt)`; end when `|ΔV_remaining|` < e.g. 0.01 m/s or at a time limit;
   then reset the two ΔV vectors and record the time of the last control.
6. The pointing function aims the engine `orientation` along `desired_control_DeltaV` in the burn mode.

This archetype is single-shot per correction (no full-model iteration), with the heliocentric `LAMBERTBATTIN`.

**Hover control (slow push):**
- Always-on orbit control: desired relative position `−d·v̂_target`, its velocity, and the position and velocity
  errors every step (and the EP desaturation logic if used).
- Main orbit control (when the executive allows: not while slewing, not on the first step after a mode change):
  a PID on the errors (anti-windup; integrate once per step) → commanded acceleration × the flight-software mass.
  Gains e.g. `kp = m·wn²`, `kd = 2·m·wn·ζ` with `wn` a few mHz; use the current mass, not a typed constant.
- Allocation over gimballed thrusters: a simple split (along and across the target line, capped by the gimbal
  limit and quantized), or a constrained optimizer (cone limits, gimbal-rate and throttle-rate limits, a per-thruster
  health mask, warm start), setting `commanded_thrust`, `commanded_gimbal` and `flag_executive` per thruster.

**Beam physics on the target (science processor, one per pushing thruster):**
- Runs after the thrusters in the steps the executive switches it on (every step while pushing). Fidelity options: off, point force, uniform cone, Gaussian cone (`Phi0`,
  `beam_radius_pct`) projected onto the target's shape silhouette from the SC attitude and relative position.
- Output: momentum-transfer efficiency, force and torque; add the force to `mission.true_target{1}.control_force`.
  Skip the update when the efficiency is outside [0, 1] or NaN.
- Read the thruster's `force_inertial` [N, J2000]: it is zero in any step the thruster did not fire.

**Knowledge errors:** flight-software mass, COM and inertia = truth × (1 ± error) in the executive `data`
(compute after one `func_main_true_SC_body` so panels and tanks are in); orbit knowledge = truth + an error history
(e.g. interpolated from a navigation-analysis file, with its own `RandStream` when spliced past its end).

**Monte Carlo runner** (`Run_MC_<Name>.m`):
- Nested loops over parameter arrays. For each case: set the parameters, build the mission, run `main_v3`, and keep
  the metrics (not the whole mission) in a results array.
- Save a resumable `MC_data_<x>.mat` (skip cases already done) and an Excel summary.
- The mission file's `clear all` wipes loop variables and arrays: pass parameters through a function argument or
  `setappdata(0, ...)` (and `rmappdata` after use), and make the mission file read them instead of hard-coding the
  values.
- Keep the runner a thin wrapper around the mission file, not a copy of it (copies go stale).
- Seed each case (`rng(seed_case)`) and record the seed.

---

## 6. Testing strategy

1. **`checkcode`** on every new or edited file (no MATLAB run needed). For mission helpers with math
   (quaternions, J2 accelerations, pass finders, planners), add a small `test_<Name>_units.m` that compares them
   with a core function or a brute-force result and counts failures.
2. **Test phases** in the mission file: a `switch mission.this_phase` block that sets the start date, `t_final`
   and time step, e.g. `'Full Run'`, `'Short Test'` (hours to 3 days), `'Burn Test'`, `'Event N'` (a window around
   one event at a fine step), `'Leg i-j'`. Document each phase in a comment and the README. Run the short phases
   before the full run.
3. **Time-step limits:**
   - `time_step_attitude` and `time_step_position_array` must divide `time_step`.
   - Chemical thrusters leave `'ready'` after 300 s without firing: keep `time_step ≤ 300 s` when burns are used.
   - Coarse steps miss short events (flybys, passes): use an event phase or a post-run estimate.
   - Closed-loop attitude needs 0.1-1 s attitude steps and short runs; Oracle attitude allows 60-300 s.
4. **Long runs:** real-time plotting off (or a long `wait_time_realtime_plotting`), save `-v7.3` after the run,
   expect GB-size `all_data.mat` at small steps.
5. **Check the results, not just "no error":** load `all_data.mat` and verify the mode timeline, power (SoC never
   negative), data (memory drops during passes, never exceeds capacity), link visibility per station (not flat at
   1), ΔV executed vs planned, event geometry (closest approach, coverage). For Earth missions: every mode
   appears, region-gated instruments are on only inside their region, coverage > 0, and with shared stations the
   station totals equal the data the SC sent. For telescopes: observed time per target
   > 0 and never above its goal, the shares of science / slew / settle / Standby / Telecom / Recharge, every
   selected target visible at the time it was observed (cross-check with the table), and the daily downlink met.
6. **MATLAB version:** use a MATLAB release that loads the SPICE MICE toolkit on your machine (on Apple-silicon
   Macs, a recent release with the arm64 MICE build).

---

## 7. Common pitfalls

- **Spaces in `mission.name`** break the function-suffix dispatch. Use a name without spaces, or set
  `mode_selector_name` on every dispatching object.
- **Stale selector strings** (e.g. `'<Name> Oracle'` as the *main* attitude selector, or `'<Name>'` as the
  communication selector) fail: some classes stop when the object is built, others at the first call. Use
  `'mission specific'` and put mission sub-modes in `data`.
- **Ground stations without latitude/longitude** are always visible. Check station coordinates against the names
  (copied blocks keep the previous station's latitude and longitude).
- **Units of data rates:** `given_data_rate` and instrument rates are in kbps. A "4 Gbps" link is `4e6`, not `4e9`;
  a 1000× error empties the memory in one step and hides any data-budget problem.
- **Mass:** give the dry mass once (one shape part, or split it across parts), and do not add a boom or reflector
  both as a shape part and as a `mass.supplement`.
- **Unreachable conditions** (`lat > 91`, a power mode no rule enters): list each mode's entry condition in a
  comment, and check in a short run that every mode appears.
- **Planetary set-up:**
  - The target listed again in `SS_body_names` divides by zero in the relative dynamics.
  - Earth-orbit elements copied to another body (an SSO inclination around an ice giant) mean nothing: use the
    body-equatorial frame.
  - A `gravity_degree_harmonics` set in `init_data` for a built-in body other than Earth is ignored.
  - With `'given'` mass properties the mass never changes.
  - Several kernels with one NAIF ID: the last loaded wins.
- **Closed loop that cannot run:** stale names (`num_micro_thruster`, `True_SC_Micro_Thruster`; the core uses
  `num_RCS_thruster`), a missing `executive.data.inertia_BF`, a missing initial wheel `angular_velocity`, or a PD
  submode that only allocates (no torque computed first). Build it with a 10-minute test before long runs.
- **Rates in a mission-specific instrument function** must follow the core rule (rate × `measurement_interval`) if
  the instrument has a wait time.
- **Copied hardware blocks** for counts that are 0 may use undefined variables or classes that do not exist; delete
  them instead of leaving them inert.
- **Two links on one ground-station antenna in one step** error with `'generic'` links: use `'Multi-SC per GS'`,
  and only one uplink per station per step.
- **Hardware flags** reset every step: if the executive forgets to switch something on, it silently does nothing
  (e.g. an instrument that never records data, or a commented-out "switch on the telescope" line). Check in the
  first short test that the observed time and the data generated are above 0.
- **Telescope scheduling:**
  - A visibility table from another start date or step gives wrong visibility without an error: check both.
  - Standby uses index N + 1: dashboards and plots must not index `names_of_telescope_targets{N+1}`.
  - Re-picking a finished target, or charging a new slew when the same target is kept, wastes time silently.
  - The `xlim([0 1.5*max(x)])` style fails when nothing has been observed yet.
- **No onboard clock** → executive time never updates.
- **`exist()` inside per-step code** is slow in long sessions: check existence once in a constructor and cache it.
- **SPICE:**
  - load the leap-seconds kernel before the first `cspice_str2et` (it may be needed before `True_Time`);
  - append `' TDB'` to ephemeris-time date strings;
  - check kernel coverage; two kernels with the same NAIF ID overwrite each other;
  - core kernel paths are relative to `Mission/`, so `cd` there first;
  - `main_v3` clears all kernels at the end (reload for post-processing).
- **Crash check** stops the run when the SC passes inside any target or solar-system body radius: a crash usually
  means a skipped or wrong burn, or a test phase that starts too close to an event.
- **Camera / telescope images:** stars and bodies must be drawn from the spacecraft position, and the image axes
  must fill the figure (`Position [0 0 1 1]`) or the field of view is wrong.
- **Graphics in long runs** can time out: wrap `saveas`/`getframe` in a retry, close large figures after events.
- **Dead or copy-pasted code** from another mission (wrong names in comments, template hardware blocks with
  undefined variables, unreachable conditions such as `lat > 91`): clean it up when you copy a block.
- **Unseeded random numbers** make runs irreproducible: set `rng(seed)` and record it.
- **Overrides that survive `clear all`** (`setappdata(0, ...)`, used for batch runs): remove them with `rmappdata`
  after reading, or a later interactive run silently inherits the test settings.
- **`pause` or `input`** in a mission file blocks batch runs.
- **Editor clutter** (`.asv`, Excel `~$` lock files) does not belong in the mission folders.

---

## 8. Code style

### 8.1 Class style (MuSCAT classes)

The style to use when writing or cleaning up a MuSCAT class. Reference examples in the core:
`True_Environment/True_Time.m` and `True_Environment/True_Stars.m`.

**Class header**
- `%% Class: <name>` followed by one or two comment lines saying what the class models and which classes use it.

**Properties**
- Grouped under `%% [ ] Properties: Initialized Variables`, `%% [ ] Properties: Variables Computed Internally`
  and, if the class stores data, `%% [ ] Properties: Storage Variables`.
- One property per line, with **an empty line between every two properties**.
- Each property has a comment on the same line in the form `name % [unit] : description`:
  - **Unit** in square brackets: a physical unit (`[sec]`, `[km]`, `[deg]`, `[mag]`, ...) or the type
    (`[string]`, `[integer]`, `[Boolean]`, `[unit vector]`, `[struct]`).
  - **Description:** what it is, and its size or layout if it is an array (e.g. "one row per star").
  - Initialized variables that may be left out end with `(Optional, default = ...)`.
  - Variables computed internally end with ` #` (marker for "not initialized, computed internally").
- For a selector, the allowed values go on the lines directly below the property, one per line, as
  `% - 'value' : meaning`.

**Modes (`True_SC_*` and `Software_SC_*` classes)**
- Every class has a `'generic'` mode (the core behaviour; "does nothing" is allowed) and a `'mission specific'` mode.
  Named physics modes may stay alongside (e.g. `'Truth'`, `'SPICE'`, `'Rigid'`). Do not use `'Simple'` or `'Generic'`.
- Properties: the selector, `data`, `mode_selector_name` (default `strrep(mission.name, ' ', '_')`) and
  `flag_mission_specific_storage_variables_exists` (computed, ` #`).
- Constructor, in `'mission specific'` mode: call `func_check_mission_specific_functions('<cls>', obj.mode_selector_name,
  '<Description>')` once (it checks the names and that the main function exists, and returns whether the constructor
  and store functions exist), then call `func_<cls>_constructor_<N>(obj, init_data, mission, <index args>)` if it
  exists. Keep the `disp('Additional <Description> constructor mode not defined!')` line in the `otherwise` case.
- Store function: call `func_update_<cls>_store_<N>(obj, mission)` when the flag is set, inside the storage-step test.
- Main function: `case 'mission specific'` calls `func_update_<cls>_<N>`; the `otherwise` case stops with
  `error('<Description> mode not defined!')`.
- Function names must be at most 63 characters (MATLAB before R2025a): `<cls>` is the short class name of Section 4.1.

**Methods**
- Before each function, a `%% [ ] Methods: <short name>` line, followed by **one or more comment lines explaining
  what the function does**: what it computes or updates, and when it is called (e.g. "Called every main loop time
  step").
- The `function` line follows directly, with no empty line after the comment.

**Example**

```matlab
%% Class: True_Example
% What this class models, and which classes use it

classdef True_Example < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_example_selector % [string] : How the example is computed
        % - 'generic' : constant value
        % - 'mission specific' : func_update_example_<mode_selector_name>

        wait_time % [sec] : Time between two updates (Optional, default = 0)

        %% [ ] Properties: Variables Computed Internally

        value % [km] : Computed value, one row per target #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored value #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: read init_data, set the defaults and allocate the store
        function obj = True_Example(init_data, mission)
            ...
        end

    end
end
```

### 8.2 Mission-specific functions and mission files

- Function files start with `%% [ ] Methods: <short name>` and comment lines saying what the function does and
  which hook calls it, with the `function` line directly after.
- Mission files: one `%% Class: ...` or `%% Initialize ...` cell per object, `init_data = [];` first, and a comment
  with unit and source (or `ASSUMPTION`) on every value.

---

## 9. Final checklist

- [ ] Mission folder, `README.md` (purpose, sources and precedence, how to run, phases, outputs) and data in
      `MuSCAT_Supporting_Files`.
- [ ] No core files edited (or the core change was agreed and documented separately).
- [ ] Every value has a source tag, a formula, or `ASSUMPTION`.
- [ ] `mission.name` has no spaces; every `'mission specific'` object has its functions with the exact prefixes.
- [ ] Executive switches on everything it needs every step; every mode has a pointing case.
- [ ] Planetary missions: target not in `SS_body_names`, orbit elements in the body frame, array power checked at
      the operating distance, flyby time step checked against the time below the threshold, power software switched
      on by the executive.
- [ ] Telescope missions: the constructor sets the target fields, the main function sets the data per sample, the
      visibility table matches the start date and step, and Standby (index N + 1) is handled in every plot.
- [ ] Ground stations have latitude/longitude; links are 2 per station; shared stations use `'Multi-SC per GS'`.
- [ ] Time step respects the thruster and divisibility limits; test phases exist and the short ones were run.
- [ ] `checkcode` clean on all new files.
- [ ] Results checked (modes, power, data, link visibility, ΔV, events), not only "ran without error".
- [ ] Long runs save on error, real-time plotting off, post-processing reloads SPICE kernels.
- [ ] Summary for the user: what was built, what was tested, what was assumed, what is left open.
