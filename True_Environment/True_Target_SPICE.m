%% Class: True_Target_SPICE
% Main target body whose trajectory is read from SPICE (not integrated): position and velocity wrt the Sun in J2000,
% body-fixed-to-J2000 rotation matrix, gravity field, shape model, radius, GM and mass. Read by True_SC_Orbit_Propagation,
% the sensors and science instruments, True_GS_Radio_Antenna, the orbit estimator, the mission executives and the plots

classdef True_Target_SPICE < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        name % [string] : Name of the target, from init_data.target_name (for 'mission specific', from init_data.mission_specific_target_name)
        % - 'Bennu' : (101955) Bennu, rotation from the OSIRIS-REx PCK bennu_v17.tpc
        % - 'Apophis' : (99942) Apophis, uniform rotation about its angular momentum vector (Pravec et al. 2014)
        % - 'Earth' : Earth, rotation from IAU_EARTH (pck00011.tpc)
        % - 'Enceladus' : Enceladus, rotation from IAU_ENCELADUS (enceladus_ssd_230702_v1.tpc)
        % - 'Uranus' : Uranus, rotation from IAU_URANUS (pck00011.tpc)
        % - 'Moon' : Moon, rotation from IAU_MOON (pck00011.tpc)
        % - 'mission specific' : Body whose data are all given in init_data (see the constructor), uniform rotation

        gravity_degree_harmonics % [integer] : Degree of the gravity field used, from init_data.gravity_degree_harmonics ('Earth' (Optional, default = 20) and 'mission specific' only; fixed for the other targets)

        %% [ ] Properties: Variables Computed Internally

        rotation_period % [sec] : Sidereal rotation period (for Apophis the precession period of its tumbling rotation) #

        rotation_rate % [deg/sec] : Mean rotation rate, 360/rotation_period #

        gravity_filename % [string] : Gravity field file in GravityField format (GM, reference radius, normalized harmonics) #

        gravity_field % [GravityField] : Gravity field loaded from gravity_filename #

        shape_model % [struct] : Shape model; 'trisurf': Vertices [m] (one row per vertex) and Faces (vertex indices, one row per face); 'sphere': img (texture file) #

        shape_model_type % [string] : 'trisurf' (polyhedron) or 'sphere' (sphere of radius, with a texture) #

        radius % [km] : Reference radius of the gravity field file (used for the crash check, SRP and plots) #

        flag_rotation_from_PCK % [Boolean] : 1 if the rotation matrix comes from a SPICE PCK body frame (Bennu, Earth, Enceladus, Uranus, Moon), 0 if from the uniform rotation model (Apophis, 'mission specific') #

        pole_RA % [deg] : Right ascension of the pole (J2000) at the start date; for PCK targets evaluated from the PCK (informational) #

        pole_Dec % [deg] : Declination of the pole (J2000) at the start date; for PCK targets evaluated from the PCK (informational) #

        prime_meridian % [deg] : Prime meridian angle at the start date; for PCK targets evaluated from the PCK (informational) #

        rotation_matrix_pole_RA_Dec % [3x3] : Rotation from the body pole frame to J2000 from pole_RA, pole_Dec (uniform rotation model only) #

        rotation_matrix % [3x3] : Rotation from the body-fixed frame to J2000 at mission.true_time.date #

        spice_filename % [string] : SPICE kernel with the target trajectory (init_data.target_spice_file overrides it) #

        spice_name % [string] : SPICE ID of the target (init_data.target_spice_name overrides it) #

        mu % [km^3 sec^-2] : Gravitational parameter GM, from the gravity field file #

        mass % [kg] : Mass, mu/G with G from True_Solar_System #

        position % [km] : Position wrt the Sun in J2000 at mission.true_time.date, 1 x 3 #

        velocity % [km/sec] : Velocity wrt the Sun in J2000 at mission.true_time.date, 1 x 3 #

        position_array % [km] : Positions wrt the Sun in J2000 at prev_date + mission.true_time.time_position_array, one row per time #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored name, position [km] and velocity [km/sec], one row per storage step #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: set the data of the selected target (gravity field, shape, SPICE kernel and
        % ID, orientation), load the kernels (body PCKs first, the planetary kernel last), check that the target kernel
        % covers the whole run, compute the mass, allocate the store, and compute and store the state at the start time
        function obj = True_Target_SPICE(init_data, mission)

            path_body_data = '../../MuSCAT_Supporting_Files/SB_data/';

            obj.name = init_data.target_name;

            % Generic PCK (IAU WGCCRE 2015: Archinal et al. 2018, Celest. Mech. Dyn. Astron. 130, 22, doi:10.1007/s10569-017-9805-5).
            % Loaded first, so that a body-specific PCK loaded below takes precedence (enceladus_ssd_230702_v1.tpc must be loaded after it)
            cspice_furnsh('../../MuSCAT_Supporting_Files/SPICE/pck00011.tpc')

            switch obj.name

                case 'Bennu'

                    % Gravity Model: OSIRIS-REx particle-tracking field, degree 10, R = 290 m, GM = 4.89045 m^3/s^2, normalized
                    % (JPL SSD, 2019-12-17; Chesley et al. 2020, JGR Planets 125, e2019JE006363, doi:10.1029/2019JE006363;
                    % Scheeres et al. 2020, Sci. Adv. 6, eabc3350, doi:10.1126/sciadv.abc3350; data doi:10.6084/m9.figshare.11328398)
                    obj.gravity_filename = [path_body_data 'Bennu/bennu_harmonics_jpl5.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 8;

                    % Shape Model: OSIRIS-REx Approach-phase SPC global model ALTWG-SPC-v20181125, 6.29 m
                    % (Barnouin et al. 2019, Nat. Geosci. 12, 247-252, doi:10.1038/s41561-019-0330-x)
                    % readObj.m from https://www.mathworks.com/matlabcentral/fileexchange/18957-readobj
                    obj_shape = readObj([path_body_data 'Bennu/bennu_g_06290mm_spc_obj_0000n00000_v008.obj']);

                    obj.shape_model_type = 'trisurf';
                    obj.shape_model = [];
                    obj.shape_model.Vertices = (1e3)*obj_shape.v; % [m]
                    obj.shape_model.Faces = obj_shape.f.v;

                    % SPICE: JPL SSD trajectory (Monte 155.1, 2022-02-07)
                    obj.spice_filename = [path_body_data 'Bennu/sb-101955-118.bsp'];
                    obj.spice_name = '2101955';

                    % Orientation: OSIRIS-REx PCK v1.7 (Nolan, Leonard, Geeraert; NAIF PDS4 OSIRIS-REx SPICE archive), pole
                    % 85.45864/-60.36468 deg, PM = 150.48977 + 2011.143058731885 d + 2.0e-6 d^2 deg (d = days from J2000)
                    cspice_furnsh([path_body_data 'Bennu/bennu_v17.tpc'])
                    obj.flag_rotation_from_PCK = 1;
                    obj.rotation_period = 360/2011.143058731885*86400; % [sec] : From BODY2101955_PM in bennu_v17.tpc

                case 'Apophis'

                    % Gravity Model: degree 8, R = 222.4 m, GM = 2.646 m^3/s^2, normalized. Constant-density field of the
                    % Brozovic et al. 2018 radar shape (Icarus 300, 115-128, doi:10.1016/j.icarus.2017.08.032) for an assumed
                    % 2 g/cm^3: its GM and degree-2 terms match those of that shape to 0.2 % (as in Scheeres 2022, J. Astronaut.
                    % Sci. 69, 1514-1536, doi:10.1007/s40295-022-00360-w, Table 1: mu = 2.650 m^3/s^2). Apophis has no measured
                    % gravity field
                    obj.gravity_filename = [path_body_data 'Apophis/Apophis_CMoffset.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 8;

                    % Shape Model: convex model of Pravec et al. 2014 (Icarus 233, 48-60, doi:10.1016/j.icarus.2014.01.026),
                    % normalized so that its farthest vertex is at 1, scaled by R
                    obj_shape = readObj([path_body_data 'Apophis/ApophisModel1.obj']);
                    obj.shape_model = [];
                    obj.shape_model_type = 'trisurf';
                    obj.shape_model.Vertices = obj.gravity_field.R * 1e3 * obj_shape.v; % [m]
                    obj.shape_model.Faces = obj_shape.f.v;

                    % SPICE: JPL SSD trajectory
                    % apophis_v2.bsp reproduces the 13 April 2029 Earth flyby (~38,000 km);
                    % apophis.bsp (ID 2099942) put Apophis ~24.6 million km from Earth at that time
                    obj.spice_filename = [path_body_data 'Apophis/apophis_v2.bsp'];
                    obj.spice_name = '20099942';

                    % Orientation: Apophis tumbles (non-principal-axis rotation, Pravec et al. 2014). It is modeled as a uniform
                    % rotation about its angular momentum vector, with the precession period. Pravec et al. 2014, Table 2:
                    % angular momentum vector at ecliptic longitude 250 deg, latitude -75 deg (ecliptic J2000), precession
                    % period P_phi = 27.38 +/- 0.07 h (the rotation period P_psi = 263 +/- 6 h is not modeled)
                    obj.flag_rotation_from_PCK = 0;
                    obj.rotation_period = 27.38*3600; % [sec] : P_phi, Pravec et al. 2014, Table 2
                    pole_ecliptic = [cosd(-75)*cosd(250), cosd(-75)*sind(250), sind(-75)]'; % Pravec et al. 2014, Table 2
                    pole_J2000 = cspice_pxform('ECLIPJ2000', 'J2000', 0) * pole_ecliptic;
                    [~, pole_RA_rad, pole_Dec_rad] = cspice_recrad(pole_J2000);
                    obj.pole_RA = rad2deg(pole_RA_rad); % [deg] : 118.79 deg
                    obj.pole_Dec = rad2deg(pole_Dec_rad); % [deg] : -79.41 deg
                    obj.prime_meridian = 0; % [deg] : Arbitrary rotation phase at t_initial (not defined for a tumbling body)

                case 'Earth'

                    % Gravity Model: GGM02C, degree 200, R = 6378.1363 km, GM = 398600.4415 km^3/s^2
                    % (Tapley et al. 2005, J. Geodesy 79, 467-478, doi:10.1007/s00190-005-0480-z)
                    obj.gravity_filename = [path_body_data 'Earth/ggm02c.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    if isfield(init_data,'gravity_degree_harmonics')
                        obj.gravity_degree_harmonics = init_data.gravity_degree_harmonics;
                    else
                        obj.gravity_degree_harmonics = 20;
                    end

                    % Shape Model
                    obj.shape_model = [];
                    obj.shape_model_type = 'sphere';
                    obj.shape_model.img = [path_body_data 'Earth/earth_surface.jpg'];

                    % SPICE: DE442
                    obj.spice_name = '399';
                    obj.spice_filename = '../../MuSCAT_Supporting_Files/SPICE/de442.bsp';

                    % Orientation: IAU_EARTH from pck00011.tpc (loaded above)
                    obj.flag_rotation_from_PCK = 1;
                    obj.rotation_period = 360/360.9856235*86400; % [sec] : From BODY399_PM in pck00011.tpc

                case 'Enceladus'

                    % Gravity Model: Cassini, J2 = 5435.2e-6, C22 = 1549.8e-6, J3 = -115.3e-6, GM = 7.2104 km^3/s^2, R = 252 km
                    % (Iess et al. 2014, Science 344, 78-80, doi:10.1126/science.1250551); normalized in the file, see its README.md
                    obj.gravity_filename = [path_body_data 'Enceladus/enceladus_harmonics.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 8;

                    % Shape Model
                    obj.shape_model = [];
                    obj.shape_model_type = 'sphere';
                    obj.shape_model.img = [path_body_data 'Enceladus/Enceladus_surface_color.jpg'];

                    % SPICE: NAIF Saturn satellite ephemeris SAT441
                    obj.spice_filename = '../../MuSCAT_Supporting_Files/SPICE/sat441.bsp';
                    obj.spice_name = '602';

                    % Orientation: IAU_ENCELADUS from the JPL SSD 2023 Enceladus PCK (must be loaded after pck00011.tpc)
                    cspice_furnsh([path_body_data 'Enceladus/enceladus_ssd_230702_v1.tpc'])
                    obj.flag_rotation_from_PCK = 1;
                    obj.rotation_period = 360/262.7318870466*86400; % [sec] : From BODY602_PM in enceladus_ssd_230702_v1.tpc

                case 'Uranus'

                    % Gravity Model: J2 = 3510.7e-6, J4 = -34.2e-6, R = 25559 km, GM = 5793951.3 km^3/s^2
                    % (Jacobson 2014, Astron. J. 148, 76, doi:10.1088/0004-6256/148/5/76); normalized in the file, see its README.md
                    obj.gravity_filename = [path_body_data 'Uranus/uranus_harmonics_reza.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 4; % J2 and J4 (file degree 4)

                    % Shape Model
                    obj.shape_model = [];
                    obj.shape_model_type = 'sphere';
                    obj.shape_model.img = [path_body_data 'Uranus/uranusmap-10x5k-CC.jpg'];

                    % SPICE: NAIF Uranus satellite ephemeris URA182
                    obj.spice_filename = '../../MuSCAT_Supporting_Files/SPICE/ura182.bsp';
                    obj.spice_name = '799';

                    % Orientation: IAU_URANUS from pck00011.tpc (loaded above). Its 17.24 h period is the IAU one; the newer
                    % 17.2479 h (Lamy et al. 2025, Nat. Astron. 9, 658-665, doi:10.1038/s41550-025-02492-z) is not used
                    obj.flag_rotation_from_PCK = 1;
                    obj.rotation_period = 360/501.1600928*86400; % [sec] : From BODY799_PM in pck00011.tpc

                case 'Moon'

                    % Gravity Model: GLGM-3, degree 150, R = 1738 km, GM = 4902.800238 km^3/s^2
                    % (Mazarico et al. 2010, J. Geophys. Res. 115, E05001, doi:10.1029/2009JE003472)
                    obj.gravity_filename = [path_body_data 'Moon/glgm3_150.txt'];
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = 4;

                    % Shape Model
                    obj.shape_model = [];
                    obj.shape_model_type = 'sphere';
                    obj.shape_model.img = [path_body_data 'Moon/lroc_color_poles_1k.jpg'];

                    % SPICE: DE442
                    obj.spice_filename = '../../MuSCAT_Supporting_Files/SPICE/de442.bsp';
                    obj.spice_name = '301';

                    % Orientation: IAU_MOON from pck00011.tpc (loaded above)
                    obj.flag_rotation_from_PCK = 1;
                    obj.rotation_period = 360/13.17635815*86400; % [sec] : From BODY301_PM in pck00011.tpc

                case 'mission specific'
                    % Small body whose data is given entirely in init_data (e.g. asteroids that are
                    % not one of the cases above). All the fields below are required:
                    %   init_data.mission_specific_target_name [string] : Actual name of the body (used as obj.name)
                    %   init_data.rotation_period [sec]
                    %   init_data.gravity_filename [string] : Gravity file in GravityField format (gives GM and radius R)
                    %   init_data.gravity_degree_harmonics [integer]
                    %   init_data.shape_filename [string] : .obj shape model, normalized so it is scaled by R (farthest vertex at 1)
                    %   init_data.spice_filename [string], init_data.spice_name [string]
                    %   init_data.pole_RA [deg], init_data.pole_Dec [deg], init_data.prime_meridian [deg] (at t_init)

                    required_fields = {'mission_specific_target_name', 'rotation_period', 'gravity_filename', 'gravity_degree_harmonics', ...
                        'shape_filename', 'spice_filename', 'spice_name', 'pole_RA', 'pole_Dec', 'prime_meridian'};
                    for i_field = 1:1:length(required_fields)
                        if ~isfield(init_data, required_fields{i_field})
                            error('True_Target_SPICE: ''mission specific'' target needs init_data.%s', required_fields{i_field})
                        end
                    end

                    obj.name = init_data.mission_specific_target_name;

                    obj.rotation_period = init_data.rotation_period; % [sec]

                    % Gravity Model
                    obj.gravity_filename = init_data.gravity_filename;
                    obj.gravity_field = GravityField(obj.gravity_filename); % Load gravity field
                    obj.gravity_degree_harmonics = init_data.gravity_degree_harmonics;

                    % Shape Model
                    obj_shape = readObj(init_data.shape_filename);
                    obj.shape_model = [];
                    obj.shape_model_type = 'trisurf';
                    obj.shape_model.Vertices = obj.gravity_field.R * 1e3 * obj_shape.v; % [m]
                    obj.shape_model.Faces = obj_shape.f.v;

                    % SPICE
                    obj.spice_filename = init_data.spice_filename;
                    obj.spice_name = init_data.spice_name;

                    % Orientation: uniform rotation
                    obj.flag_rotation_from_PCK = 0;
                    obj.pole_RA = init_data.pole_RA; % [deg]
                    obj.pole_Dec = init_data.pole_Dec; % [deg]
                    obj.prime_meridian = init_data.prime_meridian; % [deg] (at t_init)


                otherwise
                    error('Invalid Target type')
            end

            if isfield(init_data, 'target_spice_file')
                obj.spice_filename = init_data.target_spice_file;
            end
            cspice_furnsh(obj.spice_filename);

            if isfield(init_data, 'target_spice_name')
                obj.spice_name = init_data.target_spice_name;
            end

            % Same planetary kernel as True_Solar_System, loaded after the target kernel: SPICE uses the last loaded kernel
            % that has a body, and target kernels (e.g. sat441.bsp, or a trajectory kernel) may also hold the Sun and the
            % planets, so this keeps all Sun, planet and Moon states from DE442. The target itself comes from its own kernel
            cspice_furnsh('../../MuSCAT_Supporting_Files/SPICE/de442.bsp');

            % The target kernel must cover the whole run (a date outside it would stop the run with a SPICE error later)
            spice_id = cspice_bods2c(obj.spice_name);
            run_start_end = [mission.true_time.date, mission.true_time.date + mission.true_time.num_time_steps*mission.true_time.time_step]; % [sec from J2000, TDB] : Start and last date of the run
            try
                cspice_spkezr(obj.spice_name, run_start_end, 'J2000', 'NONE', 'SUN');
            catch
                coverage = cspice_spkcov(obj.spice_filename, spice_id, 1000);
                if isempty(coverage)
                    error('True_Target_SPICE: the run (%s to %s) is not covered for %s (SPICE ID %s), which is not in %s', ...
                        cspice_et2utc(run_start_end(1), 'C', 0), cspice_et2utc(run_start_end(2), 'C', 0), obj.name, obj.spice_name, obj.spice_filename)
                end
                error('True_Target_SPICE: the run (%s to %s) is outside the coverage of %s for %s (SPICE ID %s): %s to %s', ...
                    cspice_et2utc(run_start_end(1), 'C', 0), cspice_et2utc(run_start_end(2), 'C', 0), obj.spice_filename, obj.name, obj.spice_name, ...
                    cspice_et2utc(coverage(1), 'C', 0), cspice_et2utc(coverage(end), 'C', 0))
            end

            obj.rotation_rate = 360/obj.rotation_period; % [deg /sec]

            if obj.flag_rotation_from_PCK == 1
                % Pole and prime meridian at the start date, from the PCK (informational: the rotation matrix comes from SPICE)
                rotation_J2000_to_body = cspice_tipbod('J2000', spice_id, mission.true_time.t_initial_date);
                [prime_meridian_rad, colatitude_pole_rad, longitude_node_rad] = cspice_m2eul(rotation_J2000_to_body, 3, 1, 3);
                obj.pole_RA = mod(rad2deg(longitude_node_rad) - 90, 360); % [deg]
                obj.pole_Dec = 90 - rad2deg(colatitude_pole_rad); % [deg]
                obj.prime_meridian = mod(rad2deg(prime_meridian_rad), 360); % [deg] (at t_init)
                obj.rotation_matrix_pole_RA_Dec = [];
            else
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
            end

            % Other Parameters
            obj.mu = obj.gravity_field.GM; % [km^3 sec^-2]
            obj.radius = obj.gravity_field.R ; % [km] Reference radius of the gravity field file
            obj.mass = obj.mu/mission.true_solar_system.gravitational_constant; % [kg]

            % Initialize position, velocity, and rotation matrix
            obj.position = zeros(1,3); % [km]
            obj.velocity = zeros(1,3); % [km/sec]
            obj.position_array = zeros( mission.true_time.num_time_steps_position_array,3); % [km]

            % Initialize Variables to store position and velocity of target
            obj.store = [];

            obj.store.name = obj.name;
            obj.store.position = zeros(mission.storage.num_storage_steps, length(obj.position));
            obj.store.velocity = zeros(mission.storage.num_storage_steps, length(obj.velocity));

            % State at the start time (also stores it)
            obj = func_main_true_target(obj, mission);

        end

        %% [ ] Methods: Store
        % Store the position and velocity at the current storage index. Called every main loop time step; stores only in
        % the storage time steps
        function obj = func_update_target_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.position(mission.storage.k_storage,:) = obj.position; % [km]
                obj.store.velocity(mission.storage.k_storage,:) = obj.velocity; % [km/sec]
            end

        end

        %% [ ] Methods: Main
        % Update the state from SPICE (wrt the Sun, J2000, no aberration correction): position and velocity at
        % mission.true_time.date (the end of the current step), and position_array over the current step
        % (prev_date + time_position_array); then the rotation matrix and the store. Called every main loop time step
        function obj = func_main_true_target(obj,mission)

            % Pos and Velocity from SPICE
            target_pos_vel_this_time = cspice_spkezr(obj.spice_name,mission.true_time.date,'J2000','NONE','SUN');
            obj.position = target_pos_vel_this_time(1:3)'; % [km]
            obj.velocity = target_pos_vel_this_time(4:6)'; % [km/sec]

            target_pos_vel_array = (cspice_spkezr(obj.spice_name, mission.true_time.prev_date + mission.true_time.time_position_array' ,'J2000','NONE','SUN'))';
            obj.position_array = target_pos_vel_array(:,1:3);

            % Rotation Matrix
            obj.rotation_matrix = func_update_target_rotation_matrix(obj, mission);

            % Store
            obj = func_update_target_store(obj, mission);
        end

        %% [ ] Methods: Update Rotation Matrix
        % Rotation matrix from the body-fixed frame to J2000 at mission.true_time.date: from the SPICE PCK body frame
        % (cspice_tipbod) if flag_rotation_from_PCK, else from the uniform rotation model (pole RA/Dec, prime meridian at
        % t_initial, rotation_rate). Called every main loop time step by func_main_true_target
        function rot = func_update_target_rotation_matrix(obj, mission)

            if obj.flag_rotation_from_PCK == 1
                % IAU_<body> frame (or the body's PCK frame, e.g. Bennu) to J2000
                rot = cspice_tipbod('J2000', cspice_bods2c(obj.spice_name), mission.true_time.date)'; % From Body frame to J2000

            else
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
        end

    end
end
