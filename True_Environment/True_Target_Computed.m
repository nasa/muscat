%% Class: True_Target_Computed
% Main target body (a small body) whose position and velocity are integrated with ode45 (Sun and solar-system point-mass
% gravity, SRP, Yarkovsky, and control forces from the SC), instead of read from SPICE as in True_Target_SPICE.
% Used by the SC classes (orbit propagation, gravity gradient, sensors) through mission.true_target{i}; the control
% force is added by mission code (e.g. the IBEAM science processor)

classdef True_Target_Computed < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        name % [string] : Name of the target, from init_data.target_name ('Apophis', 'Apophis 25-meter-radius' or 'Apophis 41-meter-radius')

        ode_options % [struct] : Options for ode45, from init_data.ode_options (Optional, default = odeset('RelTol',1e-10,'AbsTol',[1e-6 1e-6 1e-6 1e-9 1e-9 1e-9]), i.e. 1e-6 km in position and 1e-9 km/sec in velocity)

        %% [ ] Properties: Variables Computed Internally

        rotation_period % [sec] : Period of one rotation about the pole (set for each target) #

        rotation_rate % [deg/sec] : Rotation rate = 360/rotation_period #

        gravity_filename % [string] : Gravity field file (small-body layout read by GravityField: degree, R [km], GM [km^3/sec^2], then n m C S) #

        gravity_field % [GravityField] : Gravity field read from gravity_filename #

        gravity_degree_harmonics % [integer] : Degree of the gravity field used by the SC orbit propagation #

        shape_model % [struct] : Shape model of the target, in the body frame #
        % - Vertices [m] : Position of the vertices, one row per vertex
        % - Faces [integer] : Vertex indices of each triangular face, one row per face

        shape_model_type % [string] : Type of shape model ('trisurf') #

        radius % [km] : Reference radius R of the gravity field (used by the SC orbit propagation and the crash check) #

        volume_equivalent_radius % [km] : Radius of the sphere with the volume of the shape model #

        radius_SRP_Yarkovsky % [km] : Radius of the sphere used for the SRP area and the Yarkovsky density (set for each target) #

        area_weighted_mean_radius % [km] : Face-area-weighted mean distance of the face centroids from the centre of mass #

        min_radius % [km] : Minimum distance of a face centroid from the centre of mass #

        max_radius % [km] : Maximum distance of a face centroid from the centre of mass #

        pole_RA % [deg] : Right ascension of the pole (J2000) #

        pole_Dec % [deg] : Declination of the pole (J2000) #

        prime_meridian % [deg] : Prime meridian angle at t_initial #

        rotation_matrix_pole_RA_Dec % [3x3 matrix] : Rotation from the pole frame to J2000 (from pole_RA, pole_Dec; constant) #

        rotation_matrix % [3x3 matrix] : Rotation from the body frame to J2000 at the current time #

        spice_filename % [string] : SPICE kernel of the target (initial state, and the SPICE reference trajectory) #

        spice_name % [string] : SPICE name or ID of the target #

        mu % [km^3 sec^-2] : Standard gravitational parameter GM, from the gravity field #

        mass % [kg] : Mass = mu/G #

        position % [km] : Current position, Sun-centred J2000 (integrated) #

        velocity % [km/sec] : Current velocity, Sun-centred J2000 (integrated) #

        position_array % [km] : Integrated positions at the times mission.true_time.time_position_array of the current step, one row per time #

        prev_velocity % [km/sec] : Velocity at the previous main time step #

        acceleration % [km/sec^2] : Mean acceleration over the last main time step = (velocity - prev_velocity)/time_step #

        acceleration_SS_body % [km/sec^2] : Acceleration of the target relative to the Sun due to each solar-system body (direct term, and indirect term for the bodies other than the Sun), [1 x 3*num_SS_body]; for analysis only #

        position_SPICE % [km] : Current position from the SPICE kernel, Sun-centred J2000 (for comparison) #

        velocity_SPICE % [km/sec] : Current velocity from the SPICE kernel, Sun-centred J2000 (for comparison) #

        prev_velocity_SPICE % [km/sec] : SPICE velocity at the previous main time step #

        position_array_SPICE % [km] : SPICE positions at the times mission.true_time.time_position_array, one row per time #

        acceleration_SPICE % [km/sec^2] : Mean SPICE acceleration over the last main time step #

        control_force % [N] : Control force through the centre of mass (J2000), added by mission code; applied in the next integration, then reset to 0 #

        control_torque % [Nm] : Control torque (J2000), added by mission code; stored only (the target rotation is not integrated), reset to 0 every step #

        disturbance_force % [N] : Total disturbance force through the centre of mass = SRP + Yarkovsky (J2000) #

        SRP_disturbance_force % [N] : SRP force through the centre of mass (J2000) #

        Yarkovsky_disturbance_force % [N] : Yarkovsky force through the centre of mass (J2000, along the velocity) #

        Bond_Albedo % [dimensionless] : Bond albedo A (SRP and Yarkovsky) #

        SRP_reflectance_factor % [dimensionless] : SRP factor of a sphere with Lambertian (diffuse) reflection = 1 + (4/9) A #

        Gamma % [J m^-2 K^-1 sec^-0.5] : Surface thermal inertia (Yarkovsky) #

        eps % [dimensionless] : Thermal emissivity (Yarkovsky) #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored position, velocity, acceleration, acceleration_SS_body, the SPICE values, and the control, disturbance, SRP and Yarkovsky forces, one row per storage step #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Set the target's constants (gravity field, shape model, pole, rotation, thermal and optical properties), load the
        % SPICE kernels, take the initial state from SPICE, compute the shape-model radii and initialize the store
        function obj = True_Target_Computed(init_data, mission)

            path_body_data = '../../MuSCAT_Supporting_Files/SB_data/';

            obj.name = init_data.target_name;

            switch obj.name

                case 'Apophis'
                    % obj.name = 'Apophis';

                    obj.rotation_period = 27.38*3600; % [sec] : Precession period P_phi of the tumbling rotation (Pravec et al. 2014, Icarus 233, 48-60, doi:10.1016/j.icarus.2014.01.026, Table 2)

                    % Gravity Model
                    obj.gravity_filename = [path_body_data 'Apophis/Apophis_CMoffset.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 8;

                    % Shape Model
                    obj_shape = readObj([path_body_data 'Apophis/ApophisModel1.obj']);
                    obj.shape_model = [];
                    obj.shape_model_type = 'trisurf';
                    obj.shape_model.Vertices = obj.gravity_field.R * 1e3 * obj_shape.v; % [m]
                    obj.shape_model.Faces = obj_shape.f.v;

                    % SPICE
                    % obj.spice_filename = [path_body_data 'Apophis/apophis.bsp'];
                    % obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 JAN 01 00:00:00.000            2030 JAN 01 00:00:00.000


                    % obj.spice_filename = [path_body_data 'Apophis/apophis_v2.bsp'];
                    % obj.spice_name = '20099942';
                    % % Summary for: ../../../SB_data/Apophis/apophis_v2.bsp
                    % %
                    % % Body: 20099942
                    % %       Start of Interval (ET)              End of Interval (ET)
                    % %       -----------------------------       -----------------------------
                    % %       2025 AUG 07 00:00:00.000            2032 SEP 06 00:00:00.000

                    
                    % TRIAL
                    % obj.spice_filename = [path_body_data 'Apophis/apophis1_Shyam.bsp'];
                    % obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis1_Shyam.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000
                    %


                    % obj.spice_filename = [path_body_data 'Apophis/apophis2_Shyam.bsp'];
                    % obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis2_Shyam.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000

                    % obj.spice_filename = [path_body_data 'Apophis/apophis3_Shyam.bsp'];
                    % obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis3_Shyam.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000

                    % obj.spice_filename = [path_body_data 'Apophis/apophis4_Shyam.bsp'];
                    % obj.spice_name = '2099942';
                    %                     Summary for: ../../../SB_data/Apophis/apophis4_Shyam.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000

                    % obj.spice_filename = [path_body_data 'Apophis/apophis5_Shyam.bsp'];
                    % obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis5_Shyam.bsp
                    % 
                    % Body: 2099942
                    % Start of Interval (ET)              End of Interval (ET)
                    % -----------------------------       -----------------------------
                    % 2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000

                    % obj.spice_filename = '../../MuSCAT_Supporting_Files/SB_data/Apophis/apophis6_Shyam_jup.bsp';
                    % obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis6_Shyam_jup.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000

                    obj.spice_filename = '../../MuSCAT_Supporting_Files/SB_data/Apophis/apophis7_Shyam_allbodies.bsp';
                    obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis7_Shyam_allbodies.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000


                    % obj.spice_filename = '../../MuSCAT_Supporting_Files/SB_data/Apophis/apophis8_Shyam_scmerged.bsp';
                    % obj.spice_name = '20099942';
                    % Summary for: ../../../SB_data/Apophis/apophis8_Shyam_scmerged.bsp
                    %
                    % Body: -100
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2027 APR 27 16:00:00.000
                    %
                    % Body: 20099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 JAN 01 00:01:09.183            2031 JAN 31 00:01:09.184


                    % Pole Data: Apophis tumbles; modeled as a uniform rotation about its angular momentum vector, at ecliptic
                    % longitude 250 deg, latitude -75 deg (ecliptic J2000; Pravec et al. 2014, Icarus 233, 48-60,
                    % doi:10.1016/j.icarus.2014.01.026, Table 2), converted here to J2000 RA/Dec (118.79, -79.41 deg)
                    pole_J2000 = cspice_pxform('ECLIPJ2000', 'J2000', 0) * [cosd(-75)*cosd(250), cosd(-75)*sind(250), sind(-75)]';
                    [~, pole_RA_rad, pole_Dec_rad] = cspice_recrad(pole_J2000);
                    obj.pole_RA = rad2deg(pole_RA_rad); % [deg]
                    obj.pole_Dec = rad2deg(pole_Dec_rad); % [deg]
                    obj.prime_meridian = 0; % [deg] : Arbitrary rotation phase at t_initial (not defined for a tumbling body)

                    % Size used for SRP and Yarkovsky: R of this gravity file (222 m) is the reference radius of a degree-8
                    % field (the maximum radius), so the volume-equivalent radius of the shape model is used instead (set below)
                    flag_SRP_Yarkovsky_volume_equivalent = true;

                    % Thermal and optical properties of Apophis (Muller et al. 2014, "Thermal infrared observations of asteroid
                    % (99942) Apophis with Herschel", A&A 566, A22, doi:10.1051/0004-6361/201423841, arXiv:1404.5847, Sect. 5-6)
                    obj.Bond_Albedo = 0.14; % [dimensionless] : Bond albedo A = q*pV = 0.14 (+0.03/-0.04)
                    obj.SRP_reflectance_factor = 1 + ((4/9)*obj.Bond_Albedo); % [dimensionless] : Sphere with Lambertian reflection of albedo A (Montenbruck & Gill 2000, Satellite Orbits, eq. 3.75 integrated over a sphere)
                    obj.Gamma = 600; % [J m^-2 K^-1 sec^-0.5] : Thermal inertia, best fit 600 (+200/-350)
                    obj.eps = 0.9; % [dimensionless] : Emissivity used in the thermophysical model

                case 'Apophis 25-meter-radius'
                    % obj.name = 'Apophis 25-meter-radius';

                    obj.rotation_period = 27.38*3600; % [sec] : Precession period P_phi of the tumbling rotation (Pravec et al. 2014, Icarus 233, 48-60, doi:10.1016/j.icarus.2014.01.026, Table 2)

                    % Gravity Model
                    obj.gravity_filename = [path_body_data 'Apophis/Apophis_CMoffset_25m_radius.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 0;

                    % Shape Model
                    % Original scaling: ApophisModel1.obj is normalized so that its FARTHEST vertex is at 1,
                    % so scaling by R makes R the longest half-axis of the body.
                    obj_shape = readObj([path_body_data 'Apophis/ApophisModel1.obj']);
                    obj.shape_model = [];
                    obj.shape_model_type = 'trisurf';
                    obj.shape_model.Vertices = obj.gravity_field.R * 1e3 * obj_shape.v; % [m]
                    obj.shape_model.Faces = obj_shape.f.v;

                    % Alternative (volume-equivalent scaling, from commit 24f0fae), kept as comments:
                    % ApophisModel1.obj is normalized so that its FARTHEST vertex is at 1. Scaling it by R
                    % alone would make R the longest half-axis of the body, so its mean radius would only be
                    % ~0.7*R (~17 m here) and the density from GM ~3x too high. Instead it is scaled so that
                    % the VOLUME-EQUIVALENT radius (radius of a sphere with the same volume) equals R = 25 m.
                    % unit_volume = abs(sum(dot(obj_shape.v(obj_shape.f.v(:,1),:), cross(obj_shape.v(obj_shape.f.v(:,2),:), obj_shape.v(obj_shape.f.v(:,3),:), 2), 2))/6); % Volume of the unscaled shape model
                    % unit_volume_equivalent_radius = (3*unit_volume/(4*pi))^(1/3); % (~0.679 for ApophisModel1.obj)
                    % obj.shape_model.Vertices = (obj.gravity_field.R * 1e3 / unit_volume_equivalent_radius) * obj_shape.v; % [m]

                    % SPICE
                    obj.spice_filename = '../../MuSCAT_Supporting_Files/SB_data/Apophis/apophis7_Shyam_allbodies.bsp';
                    obj.spice_name = '2099942';
                    % Summary for: ../../../SB_data/Apophis/apophis7_Shyam_allbodies.bsp
                    %
                    % Body: 2099942
                    %       Start of Interval (ET)              End of Interval (ET)
                    %       -----------------------------       -----------------------------
                    %       2027 APR 27 00:00:00.000            2029 APR 10 00:00:00.000


                    % Pole Data: Apophis tumbles; modeled as a uniform rotation about its angular momentum vector, at ecliptic
                    % longitude 250 deg, latitude -75 deg (ecliptic J2000; Pravec et al. 2014, Icarus 233, 48-60,
                    % doi:10.1016/j.icarus.2014.01.026, Table 2), converted here to J2000 RA/Dec (118.79, -79.41 deg)
                    pole_J2000 = cspice_pxform('ECLIPJ2000', 'J2000', 0) * [cosd(-75)*cosd(250), cosd(-75)*sind(250), sind(-75)]';
                    [~, pole_RA_rad, pole_Dec_rad] = cspice_recrad(pole_J2000);
                    obj.pole_RA = rad2deg(pole_RA_rad); % [deg]
                    obj.pole_Dec = rad2deg(pole_Dec_rad); % [deg]
                    obj.prime_meridian = 0; % [deg] : Arbitrary rotation phase at t_initial (not defined for a tumbling body)

                    % Size used for SRP and Yarkovsky: R of the point-mass gravity file (the stated size of the body)
                    flag_SRP_Yarkovsky_volume_equivalent = false;

                    % Thermal and optical properties of Apophis (Muller et al. 2014, "Thermal infrared observations of asteroid
                    % (99942) Apophis with Herschel", A&A 566, A22, doi:10.1051/0004-6361/201423841, arXiv:1404.5847, Sect. 5-6)
                    obj.Bond_Albedo = 0.14; % [dimensionless] : Bond albedo A = q*pV = 0.14 (+0.03/-0.04)
                    obj.SRP_reflectance_factor = 1 + ((4/9)*obj.Bond_Albedo); % [dimensionless] : Sphere with Lambertian reflection of albedo A (Montenbruck & Gill 2000, Satellite Orbits, eq. 3.75 integrated over a sphere)
                    obj.Gamma = 600; % [J m^-2 K^-1 sec^-0.5] : Thermal inertia, best fit 600 (+200/-350)
                    obj.eps = 0.9; % [dimensionless] : Emissivity used in the thermophysical model

                case 'Apophis 41-meter-radius'
                    % obj.name = 'Apophis 41-meter-radius';
                    % PDC2027 scenario asteroid "2026 PDC27" (CNEOS, Planetary Defense Conference Exercise 2027,
                    % https://cneos.jpl.nasa.gov/pd/cs/pdc27/: diameter most likely 80-85 m, S-type, Earth impact 10 July 2038).
                    % Diameter 82 m and mass 651084637.7 kg (density 2255 kg/m^3) are the values of the scenario data
                    % supplied with traj-pdc27.bsp (source document not recorded)
                    % Rotation, pole and thermal properties are assumed to be the same as Apophis (Pravec et al. 2014)

                    obj.rotation_period = 27.38*3600; % [sec] : Precession period P_phi of the tumbling rotation (Pravec et al. 2014, Icarus 233, 48-60, doi:10.1016/j.icarus.2014.01.026, Table 2)

                    % Gravity Model (point mass: R = 0.041 km, GM = G * 651084637.7 kg)
                    obj.gravity_filename = [path_body_data 'Apophis/Apophis_CMoffset_41m_radius.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 0;

                    % Shape Model
                    % ApophisModel1.obj is normalized so that its FARTHEST vertex is at 1. Scaling it by R
                    % alone would make 82 m the longest dimension of the body, so its mean radius would only be
                    % ~28.5 m and the density from GM ~7200 kg/m^3 (unrealistic). Instead it is scaled so that
                    % the VOLUME-EQUIVALENT diameter (diameter of a sphere with the same volume) equals 82 m,
                    % which gives a density of ~2250 kg/m^3.
                    obj_shape = readObj([path_body_data 'Apophis/ApophisModel1.obj']);
                    obj.shape_model = [];
                    obj.shape_model_type = 'trisurf';
                    unit_volume = abs(sum(dot(obj_shape.v(obj_shape.f.v(:,1),:), cross(obj_shape.v(obj_shape.f.v(:,2),:), obj_shape.v(obj_shape.f.v(:,3),:), 2), 2))/6); % Volume of the unscaled shape model
                    unit_volume_equivalent_radius = (3*unit_volume/(4*pi))^(1/3); % (~0.679 for ApophisModel1.obj)
                    obj.shape_model.Vertices = (obj.gravity_field.R * 1e3 / unit_volume_equivalent_radius) * obj_shape.v; % [m]
                    obj.shape_model.Faces = obj_shape.f.v;

                    % SPICE
                    obj.spice_filename = '../../MuSCAT_Supporting_Files/SB_data/Apophis/traj-pdc27.bsp';
                    obj.spice_name = '-100';
                    % Summary for: ../../../SB_data/Apophis/traj-pdc27.bsp (created by Monte 179.1, 2026/11/18)
                    %
                    % Body: -100 (PDC2027 asteroid; impacts Earth at the end of the kernel)
                    %       Start of Interval (UTC)             End of Interval (UTC)
                    %       -----------------------------       -----------------------------
                    %       2033 JUL 09 23:58:51                2038 JUL 10 05:29:35
                    %
                    % NOTE: Body -100 is also used by the IBEAM spacecraft kernel
                    % (SC_data/IBEAM/traj_5_1_DarkSide_PGM.spk). Do not load both kernels together.


                    % Pole Data: Apophis tumbles; modeled as a uniform rotation about its angular momentum vector, at ecliptic
                    % longitude 250 deg, latitude -75 deg (ecliptic J2000; Pravec et al. 2014, Icarus 233, 48-60,
                    % doi:10.1016/j.icarus.2014.01.026, Table 2), converted here to J2000 RA/Dec (118.79, -79.41 deg)
                    pole_J2000 = cspice_pxform('ECLIPJ2000', 'J2000', 0) * [cosd(-75)*cosd(250), cosd(-75)*sind(250), sind(-75)]';
                    [~, pole_RA_rad, pole_Dec_rad] = cspice_recrad(pole_J2000);
                    obj.pole_RA = rad2deg(pole_RA_rad); % [deg]
                    obj.pole_Dec = rad2deg(pole_Dec_rad); % [deg]
                    obj.prime_meridian = 0; % [deg] : Arbitrary rotation phase at t_initial (not defined for a tumbling body)

                    % Size used for SRP and Yarkovsky: R of the point-mass gravity file (the stated size of the body)
                    flag_SRP_Yarkovsky_volume_equivalent = false;

                    % Thermal and optical properties of Apophis (Muller et al. 2014, "Thermal infrared observations of asteroid
                    % (99942) Apophis with Herschel", A&A 566, A22, doi:10.1051/0004-6361/201423841, arXiv:1404.5847, Sect. 5-6)
                    obj.Bond_Albedo = 0.14; % [dimensionless] : Bond albedo A = q*pV = 0.14 (+0.03/-0.04)
                    obj.SRP_reflectance_factor = 1 + ((4/9)*obj.Bond_Albedo); % [dimensionless] : Sphere with Lambertian reflection of albedo A (Montenbruck & Gill 2000, Satellite Orbits, eq. 3.75 integrated over a sphere)
                    obj.Gamma = 600; % [J m^-2 K^-1 sec^-0.5] : Thermal inertia, best fit 600 (+200/-350)
                    obj.eps = 0.9; % [dimensionless] : Emissivity used in the thermophysical model

                otherwise
                    error('Invalid Target type')
            end

            cspice_furnsh('../../MuSCAT_Supporting_Files/SPICE/de442.bsp'); % Same planetary kernel as True_Solar_System (a different one loaded later would replace its states)
            cspice_furnsh(obj.spice_filename);

            obj.rotation_rate = 360/obj.rotation_period; % [deg/sec]

            % Rotation Matrix to Target's Body-fixed Inertial Frame.
            % See details here: https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/MATLAB/req/pck.html#Orientation%20Models%20used%20by%20PCK%20Software
            Rot_Z_pole_RA = [
                cosd(90 + obj.pole_RA) -sind(90 + obj.pole_RA) 0;
                sind(90 + obj.pole_RA)  cosd(90 + obj.pole_RA) 0;
                0 0 1];
            Rot_X_pole_Dec = [
                1 0 0;
                0 cosd(90 - obj.pole_Dec) -sind(90 - obj.pole_Dec);
                0 sind(90 - obj.pole_Dec)  cosd(90 - obj.pole_Dec)];

            obj.rotation_matrix_pole_RA_Dec = Rot_Z_pole_RA * Rot_X_pole_Dec;

            % Other Parameters
            obj.mu = obj.gravity_field.GM; % [km^3 sec^-2]
            obj.radius = obj.gravity_field.R ; % [km]
            obj.mass = obj.mu/mission.true_solar_system.gravitational_constant; % [kg]


            % Initialize position, velocity, and rotation matrix

            target_pos_vel_this_time = cspice_spkezr(obj.spice_name,mission.true_time.date,'J2000','NONE','SUN');
            obj.position_SPICE = target_pos_vel_this_time(1:3)'; % [km]
            obj.velocity_SPICE = target_pos_vel_this_time(4:6)'; % [km/sec]
            obj.acceleration_SPICE = [0 0 0]; % [km/sec^2]
            obj.prev_velocity_SPICE = obj.velocity_SPICE; % [km/sec]

            target_pos_vel_array = (cspice_spkezr(obj.spice_name, mission.true_time.prev_date + mission.true_time.time_position_array' ,'J2000','NONE','SUN'))';
            obj.position_array_SPICE = target_pos_vel_array(:,1:3); % [km]

            obj.position = obj.position_SPICE; % [km]
            obj.velocity = obj.velocity_SPICE; % [km/sec]
            obj.position_array = obj.position_array_SPICE; % [km]
            obj.acceleration = [0 0 0]; % [km/sec^2]
            obj.prev_velocity = obj.velocity; % [km/sec]
            
            % Update Acceleration due to Solar System Bodies
            obj.acceleration_SS_body = zeros(1,3*mission.true_solar_system.num_SS_body); % [km/sec^2]
            obj= func_update_SS_Body_disturbance_force(obj, mission);

            % Rotation Matrix
            obj.rotation_matrix = func_update_target_rotation_matrix(obj, mission);

            % Compute the average radius from the shape model faces
            % Extract Vertices and Faces
            V = obj.shape_model.Vertices;
            F = obj.shape_model.Faces; % Nx3 array of vertex indices

            % Extract the coordinates for the three vertices of every triangular face
            v1 = V(F(:, 1), :);
            v2 = V(F(:, 2), :);
            v3 = V(F(:, 3), :);

            % 1. Calculate the signed volume of the tetrahedron formed by the origin and each face
            % Volume = 1/6 * scalar triple product of the vertices: v1 dot (v2 cross v3)
            cross_v2_v3 = cross(v2, v3, 2);
            tetra_volumes = dot(v1, cross_v2_v3, 2) / 6;

            % Sum the signed volumes to get the total volume of the asteroid
            total_volume_signed = sum(tetra_volumes);

            % 2. Calculate the centroid of each individual tetrahedron
            % Centroid of a tetrahedron is the average of its 4 vertices (v1, v2, v3, and Origin(0,0,0))
            tetra_centroids = (v1 + v2 + v3) / 4;

            % 3. Calculate the overall Center of Mass (Volume Centroid)
            % Weight each tetrahedron's centroid by its volume, sum them, and divide by total volume
            COM_SB = sum(tetra_centroids .* tetra_volumes, 1) / total_volume_signed;

            % Shift vertices so the origin is exactly at the centroid (COM)
            % Note: If your COM was computed via mean(V), that is technically mesh-density dependent too.
            % The true volume-centroid is better, but shifting by your existing COM works for this step.
            V = V - COM_SB;

            % Extract the 3D coordinates for the 3 vertices of every face
            v1 = V(F(:, 1), :);
            v2 = V(F(:, 2), :);
            v3 = V(F(:, 3), :);

            % Compute the normal vector (cross product of two edges) for every face
            cross_prods = cross(v2 - v1, v3 - v1, 2);

            % Compute the Surface Area of each face (1/2 * magnitude of cross product)
            face_areas = 0.5 * vecnorm(cross_prods, 2, 2);
            total_area = sum(face_areas);

            %% METHOD 1: Area-Weighted Average Radius
            % Find the center point of each triangle
            face_centroids = (v1 + v2 + v3) / 3;

            % Find distance from Asteroid COM to each face centroid
            face_radii = vecnorm(face_centroids, 2, 2);

            % Weight each radius by the physical area of its face
            obj.area_weighted_mean_radius = sum(face_radii .* face_areas) / total_area * 1e-3; % [km]
            obj.min_radius = min(face_radii) * 1e-3; % [km]
            obj.max_radius = max(face_radii) * 1e-3; % [km]

            % Radius of the sphere with the volume of the shape model
            obj.volume_equivalent_radius = (3*abs(total_volume_signed)/(4*pi))^(1/3) * 1e-3; % [km]

            % Radius used for the SRP area and the Yarkovsky density
            if flag_SRP_Yarkovsky_volume_equivalent
                obj.radius_SRP_Yarkovsky = obj.volume_equivalent_radius; % [km]
            else
                obj.radius_SRP_Yarkovsky = obj.radius; % [km]
            end

            % Variables for Integration
            % ode45 tolerances: relative 1e-10, absolute 1e-6 km in position and 1e-9 km/sec in velocity
            if isfield(init_data, 'ode_options')
                obj.ode_options = init_data.ode_options;
            else
                obj.ode_options = odeset('RelTol',1e-10,'AbsTol',[1e-6 1e-6 1e-6 1e-9 1e-9 1e-9]);
            end
            obj.control_force = [0 0 0]; % [N]
            obj.control_torque = [0 0 0]; % [Nm]
            obj.disturbance_force = [0 0 0]; % [N]
            obj.SRP_disturbance_force = [0 0 0]; % [N]
            obj.Yarkovsky_disturbance_force = [0 0 0]; % [N]


            % Initialize Variables to store position and velocity of target
            obj.store = [];

            obj.store.name = obj.name;
            obj.store.position = zeros(mission.storage.num_storage_steps, length(obj.position));
            obj.store.velocity = zeros(mission.storage.num_storage_steps, length(obj.velocity));
            obj.store.acceleration = zeros(mission.storage.num_storage_steps, length(obj.acceleration));
            obj.store.acceleration_SS_body = zeros(mission.storage.num_storage_steps, length(obj.acceleration_SS_body));

            obj.store.position_SPICE = zeros(mission.storage.num_storage_steps, length(obj.position_SPICE));
            obj.store.velocity_SPICE = zeros(mission.storage.num_storage_steps, length(obj.velocity_SPICE));
            obj.store.acceleration_SPICE = zeros(mission.storage.num_storage_steps, length(obj.acceleration_SPICE));

            obj.store.control_force = zeros(mission.storage.num_storage_steps, length(obj.control_force));
            obj.store.control_torque = zeros(mission.storage.num_storage_steps, length(obj.control_torque));
            obj.store.disturbance_force = zeros(mission.storage.num_storage_steps, length(obj.disturbance_force));
            obj.store.SRP_disturbance_force = zeros(mission.storage.num_storage_steps, length(obj.SRP_disturbance_force));
            obj.store.Yarkovsky_disturbance_force = zeros(mission.storage.num_storage_steps, length(obj.Yarkovsky_disturbance_force));

            obj = func_update_target_store(obj, mission);

        end

        %% [ ] Methods: Store
        % Store the state, accelerations and forces, if this time step is stored
        function obj = func_update_target_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.position(mission.storage.k_storage,:) = obj.position; % [km]
                obj.store.velocity(mission.storage.k_storage,:) = obj.velocity; % [km/sec]
                obj.store.acceleration(mission.storage.k_storage,:) = obj.acceleration; % [km/sec^2]
                obj.store.acceleration_SS_body(mission.storage.k_storage,:) = obj.acceleration_SS_body; % [km/sec^2]

                obj.store.position_SPICE(mission.storage.k_storage,:) = obj.position_SPICE; % [km]
                obj.store.velocity_SPICE(mission.storage.k_storage,:) = obj.velocity_SPICE; % [km/sec]
                obj.store.acceleration_SPICE(mission.storage.k_storage,:) = obj.acceleration_SPICE; % [km/sec^2]

                obj.store.control_force(mission.storage.k_storage,:) = obj.control_force; % [N]
                obj.store.control_torque(mission.storage.k_storage,:) = obj.control_torque; % [Nm]
                obj.store.disturbance_force(mission.storage.k_storage,:) = obj.disturbance_force; % [N]
                obj.store.SRP_disturbance_force(mission.storage.k_storage,:) = obj.SRP_disturbance_force; % [N]
                obj.store.Yarkovsky_disturbance_force(mission.storage.k_storage,:) = obj.Yarkovsky_disturbance_force; % [N]
            end

        end


        %% [ ] Methods: Main
        % Read the SPICE state (for comparison), update the rotation matrix, compute SRP, solar-system and Yarkovsky
        % accelerations at the start of the step, integrate the state over the step with ode45 (forces held constant),
        % store, and reset the forces. Called every main loop time step, after the solar system and before the SC
        function obj = func_main_true_target(obj,mission)

            this_time_array = mission.true_time.time_position_array;

            % Pos and Velocity from SPICE
            target_pos_vel_this_time = cspice_spkezr(obj.spice_name,mission.true_time.date,'J2000','NONE','SUN');
            obj.position_SPICE = target_pos_vel_this_time(1:3)'; % [km]
            obj.velocity_SPICE = target_pos_vel_this_time(4:6)'; % [km/sec]
            obj.acceleration_SPICE = (obj.velocity_SPICE - obj.prev_velocity_SPICE)/mission.true_time.time_step; % [km/sec^2]

            target_pos_vel_array = (cspice_spkezr(obj.spice_name, mission.true_time.prev_date + this_time_array',...
                'J2000','NONE','SUN'))';
            obj.position_array_SPICE = target_pos_vel_array(:,1:3);

            % Rotation Matrix
            obj.rotation_matrix = func_update_target_rotation_matrix(obj, mission);

            % Update SRP Disturbance Force
            obj = func_update_SRP_disturbance_force(obj, mission);
            obj.disturbance_force = obj.disturbance_force + obj.SRP_disturbance_force; % [N]

            % Update Acceleration due to Solar System Bodies
            obj= func_update_SS_Body_disturbance_force(obj, mission);
            
            % Update Yarkovsky Disturbance Force
            obj = func_update_Yarkovsky_disturbance_force(obj, mission);
            obj.disturbance_force = obj.disturbance_force + obj.Yarkovsky_disturbance_force; % [N]

            % Compute Pos and Velocity using Integration
            this_SB_pos_vel_t0 = [obj.position, obj.velocity];

            % Integrate with ode45 (adaptive step, tolerances in ode_options). X has one row per time in
            % this_time_array (if it has only 2 times, ode45 returns its own steps instead, but only the first
            % and last rows are used below)
            [~,X] = ode45(@(t,X) func_orbit_inertial_static_SB_v6_Sun_centered(t, X, obj, mission), ...
                this_time_array, this_SB_pos_vel_t0', obj.ode_options);
            obj.position = X(end,1:3); % [km]
            obj.velocity = X(end,4:6); % [km/sec]

            obj.acceleration = (obj.velocity - obj.prev_velocity)/mission.true_time.time_step; % [km/sec^2]

            if length(mission.true_time.time_position_array) == 2
                obj.position_array(1,1:3) = X(1,1:3); % [km]
                obj.position_array(2,1:3) = X(end,1:3); % [km]
            else
                obj.position_array = X(:,1:3); % [km]
            end

            %             obj.position = obj.position_SPICE; % [km]
            %             obj.velocity = obj.velocity_SPICE; % [km/sec]
            %             obj.position_array = obj.position_array_SPICE; % [km]

            % Store
            obj = func_update_target_store(obj, mission);

            % Reset Forces and Previous Velocity
            obj.control_force = [0 0 0]; % [N]
            obj.control_torque = [0 0 0]; % [Nm]
            obj.disturbance_force = [0 0 0]; % [N]
            obj.SRP_disturbance_force = [0 0 0]; % [N]
            obj.Yarkovsky_disturbance_force = [0 0 0]; % [N]
            
            obj.prev_velocity = obj.velocity; % [km/sec]
            obj.prev_velocity_SPICE = obj.velocity_SPICE; % [km/sec]

        end

        %% [ ] Methods: Update Rotation Matrix
        % Rotation matrix from the body frame to J2000 at the current time: uniform rotation about the pole at rotation_rate
        function rot = func_update_target_rotation_matrix(obj, mission)

            theta_PM = obj.prime_meridian + obj.rotation_rate * (mission.true_time.time - mission.true_time.t_initial); % [deg]
            Rot_Z_PM = [
                cosd(theta_PM) sind(theta_PM) 0;
                -sind(theta_PM) cosd(theta_PM) 0;
                0 0 1];
            % rotation_matrix_pole_RA_Dec takes the body's pole frame to J2000, and
            % Rot_Z_PM' spins the body about its own pole (body z) by theta_PM,
            % so the spin must be applied first (on the right).
            rot = obj.rotation_matrix_pole_RA_Dec * Rot_Z_PM'; % From Body frame to J2000
        end


        %% [ ] Methods: Update SRP Disturbance Force
        % SRP force on a sphere of radius radius_SRP_Yarkovsky with Lambertian reflection, away from the Sun, at the start
        % of the step (no shadowing). Called by func_main_true_target
        function obj = func_update_SRP_disturbance_force(obj, mission)

            R_Sun_to_SB = obj.position - mission.true_solar_system.SS_body{mission.true_solar_system.index_Sun}.position; % [km]
            distance_SB_Sun = norm(R_Sun_to_SB); % [km]
            SB_projected_area = pi*((obj.radius_SRP_Yarkovsky * 1e3)^2); % [m^2]

            F_SRP_magnitude = obj.SRP_reflectance_factor * (mission.true_solar_system.solar_constant_AU / mission.true_solar_system.light_speed) * (mission.true_solar_system.AU_distance / distance_SB_Sun)^2 * SB_projected_area; % [N]

            obj.SRP_disturbance_force = F_SRP_magnitude * func_normalize_vec(R_Sun_to_SB); % [N]

        end


        %% [ ] Methods: Update Acceleration due to Solar System Bodies
        % Acceleration of the target relative to the Sun due to each solar-system body (the same terms as the equation of
        % motion, func_orbit_inertial_static_SB_v6_Sun_centered: direct term, plus the indirect term for the bodies other
        % than the Sun), with the target at the start of the step and the bodies at the end of the step
        % (mission.true_solar_system, already updated). Stored for analysis only; not used by the integration
        function obj= func_update_SS_Body_disturbance_force(obj, mission)

            for i_SS_body = 1:1:mission.true_solar_system.num_SS_body

                R_SS_Body = mission.true_solar_system.SS_body{i_SS_body}.position; % [km] wrt the Sun
                R_SS_Body_to_Ast = (obj.position - R_SS_Body); % [km]
                dist_SS_Body_to_Ast = norm(R_SS_Body_to_Ast); % [km]
                mu_SS_body = mission.true_solar_system.SS_body{i_SS_body}.mu; % [km^3 sec^-2]

                acc = - (mu_SS_body * R_SS_Body_to_Ast / dist_SS_Body_to_Ast^3); % [km/sec^2] Direct term
                if i_SS_body ~= mission.true_solar_system.index_Sun
                    acc = acc - (mu_SS_body * R_SS_Body / norm(R_SS_Body)^3); % [km/sec^2] Indirect term (acceleration of the Sun)
                end
                obj.acceleration_SS_body(1,(i_SS_body-1)*3+1:(i_SS_body-1)*3+3) = acc; % [km/sec^2]
            end

        end


        %% [ ] Methods: Update Yarkovsky Disturbance Force
        % Yarkovsky force from the linear theory for a sphere in the large-body limit (Vokrouhlicky et al. 2015, "The
        % Yarkovsky and YORP effects", in Asteroids IV, Univ. of Arizona Press, 509-531, arXiv:1502.01249, eqs. 1-3):
        % the diurnal and seasonal secular drifts da/dt are converted into a constant transverse (along-velocity)
        % acceleration a_T = (n/2) da/dt (Gauss equation for a circular orbit), at the start of the step.
        % Called by func_main_true_target
        function obj = func_update_Yarkovsky_disturbance_force(obj, mission)

            %==== Constants ==================================
            S0 = mission.true_solar_system.solar_constant_AU; % [W/m^2] at 1 AU
            AU = mission.true_solar_system.AU_distance; % [km]
            c  = mission.true_solar_system.light_speed; % [m/sec]
            sigma = mission.true_solar_system.sigma; % [W m^-2 K^-4] Stefan-Boltzmann constant
            muSun = mission.true_solar_system.SS_body{mission.true_solar_system.index_Sun}.mu; % [km^3 sec^-2]

            %==== Obliquity gamma: angle between the spin axis and the orbit normal ==================================
            rv_SB = [obj.position, obj.velocity]';
            coe_SB = Rv2Coe(rv_SB, muSun);
            inc = coe_SB(3); % [rad]
            Omega = coe_SB(4); % [rad]

            % Orbit normal (J2000)
            si = sin(inc); ci = cos(inc);
            sO = sin(Omega); cO = cos(Omega);
            n_hat = func_normalize_vec([si*sO; -si*cO; ci]);

            % Spin axis (J2000)
            ca = cosd(obj.pole_RA);  sa = sind(obj.pole_RA);
            cd = cosd(obj.pole_Dec);  sd = sind(obj.pole_Dec);
            s_hat = func_normalize_vec([cd*ca; cd*sa; sd]);

            cang = max(-1,min(1, dot(s_hat, n_hat) ));
            obliq_rad = acos(cang); % [rad]

            omega = 2*pi/obj.rotation_period; % [rad/sec] Rotation frequency (diurnal)

            %==== Geometry / kinematics ==================================
            r_vec = obj.position - mission.true_solar_system.SS_body{mission.true_solar_system.index_Sun}.position; % [km]
            v_vec = obj.velocity - mission.true_solar_system.SS_body{mission.true_solar_system.index_Sun}.velocity; % [km/sec]

            r = norm(r_vec); % [km]
            v = norm(v_vec); % [km/sec]
            that = v_vec / v; % Along-track unit vector

            a = 1 / (2/r - (v^2)/muSun); % [km] Semi-major axis (vis-viva)
            n = sqrt(muSun / a^3); % [rad/sec] Mean motion (seasonal frequency)

            %==== Solar flux, radiation force factor, sub-solar temperature ==================================
            F_Sun = S0 * (AU/r)^2; % [W/m^2] Solar flux at r
            alpha = 1 - obj.Bond_Albedo; % [dimensionless] Absorbed fraction
            R_m = obj.radius_SRP_Yarkovsky * 1000; % [m] Radius of the sphere
            Phi = pi * R_m^2 * F_Sun / (obj.mass * c); % [m/sec^2] Radiation force factor Phi = pi R^2 F/(m c)
            Tstar = (alpha * F_Sun / (obj.eps * sigma))^(1/4); % [K] Sub-solar temperature, eps sigma T*^4 = alpha F

            %==== Thermal parameters and W function (large-body limit, kappa_1 = kappa_2 = kappa_3 = 1/2) ==========
            Theta_d = (obj.Gamma * sqrt(omega)) / (obj.eps * sigma * Tstar^3); % [dimensionless] Diurnal
            Theta_s = (obj.Gamma * sqrt(n))     / (obj.eps * sigma * Tstar^3); % [dimensionless] Seasonal
            W = @(Th) -(0.5*Th) ./ (1 + Th + 0.5*Th.^2); % eq. 3

            %==== Secular drifts (eqs. 1, 2) and transverse acceleration ==================================
            dadt_diurnal  = -(8/9) * alpha * Phi / n * W(Theta_d) * cos(obliq_rad); % [m/sec]
            dadt_seasonal =  (4/9) * alpha * Phi / n * W(Theta_s) * sin(obliq_rad)^2; % [m/sec]
            a_t_mps2 = (n/2) * (dadt_diurnal + dadt_seasonal); % [m/sec^2]

            obj.Yarkovsky_disturbance_force = a_t_mps2 * obj.mass * that; % [N]

        end

    end



end


