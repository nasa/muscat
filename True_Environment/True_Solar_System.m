%% Class: True_Solar_System
% Sun, planets, Moon, planetary barycenters and the main Saturnian moons: their positions and velocities relative to the
% Sun in J2000 from the JPL DE442 ephemeris (SPICE), their radius, GM and mass, and the physical constants used by the
% SRP, solar panel, thermal and gravity models. Read by True_SC_Orbit_Propagation, True_SC_SRP, True_Target_Computed,
% the sensors and solar panels (Sun direction), True_GS_Radio_Antenna and the mission executives and plots

classdef True_Solar_System < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        num_SS_body % [integer] : Number of solar-system bodies tracked, the length of init_data.SS_body_names (the names must be in func_load_all_SS_body_data)

        %% [ ] Properties: Variables Computed Internally

        SS_body % [cell] : One struct per tracked body, in the order of init_data.SS_body_names, with the fields below #
        % - name [string] : Body name, as in init_data.SS_body_names
        % - spice_name [string] : Body's SPICE ID
        % - radius [km] : Mean radius (a barycenter uses its planet's radius)
        % - mu [km^3 sec^-2] : Gravitational parameter GM
        % - mass [kg] : mu/gravitational_constant
        % - rgb_color [string] : Color used for plotting
        % - position [km] : Position wrt the Sun in J2000 at mission.true_time.date, 1 x 3
        % - velocity [km/sec] : Velocity wrt the Sun in J2000 at mission.true_time.date, 1 x 3
        % - position_array [km] : Positions wrt the Sun in J2000 at prev_date + mission.true_time.time_position_array, one row per time

        solar_constant_AU % [W/m^2] : Total solar irradiance at 1 AU, 1361 W/m^2 (IAU 2015 Resolution B3 nominal value) #

        AU_distance % [km] : Astronomical unit, 149,597,870.7 km (exact, IAU 2012 Resolution B2) #

        light_speed % [m/sec] : Speed of light in vacuum, 299,792,458 m/s (exact, SI) #

        gravitational_constant % [km^3 kg^-1 sec^-2] : Newtonian constant of gravitation, 6.67430e-20 km^3/(kg s^2) (CODATA 2018) #

        sigma % [W m^-2 K^-4] : Stefan-Boltzmann constant, 5.670374419e-8 (exact, CODATA 2018) #

        index_Sun % [integer] : Index of the Sun in SS_body (0 if the Sun is not tracked) #

        index_Earth % [integer] : Index of the Earth in SS_body (0 if the Earth is not tracked) #

        index_Moon % [integer] : Index of the Moon in SS_body (0 if the Moon is not tracked) #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored name, position [km] and velocity [km/sec] of each body, store.SS_body{i}, one row per storage step #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: set the physical constants, pick the requested bodies from the catalog
        % (warn if the Sun is not one of them), load the SPICE ephemeris kernels, allocate the store, and compute and
        % store the states at the start time
        function obj = True_Solar_System(init_data, mission)

            obj.solar_constant_AU = 1361; % [W/m^2] : IAU 2015 Resolution B3
            obj.AU_distance = 1.495978707e8; % [km] : IAU 2012 Resolution B2
            obj.light_speed = 299792458; % [m/sec] : exact (SI)
            obj.gravitational_constant = 6.67430e-20; % [km^3 kg^-1 sec^-2] : CODATA 2018
            obj.sigma = 5.670374419e-8; % [W m^-2 K^-4] : exact (CODATA 2018)

            obj.index_Sun = 0;
            obj.index_Earth = 0;
            obj.index_Moon = 0;
            
            obj.num_SS_body = length(init_data.SS_body_names);
            obj.SS_body = [];

            all_SS_body_data = func_load_all_SS_body_data(obj);

            for i = 1:1:obj.num_SS_body

                this_SS_body_name = convertStringsToChars(init_data.SS_body_names(i));
                flag_name_found = 0;

                for j = 1:1:length(all_SS_body_data)

                    if strcmp(this_SS_body_name, all_SS_body_data{j}.name)
                        obj.SS_body{i} = all_SS_body_data{j};
                        flag_name_found = 1;
                    end

                end

                if flag_name_found == 0
                    error('Solar System Body name not found!')
                end

                obj.SS_body{i}.position = zeros(1,3); % [km]
                obj.SS_body{i}.velocity = zeros(1,3); % [km/sec]
                obj.SS_body{i}.position_array = zeros( mission.true_time.num_time_steps_position_array,3); % [km]


                if strcmp(obj.SS_body{i}.name, 'Sun')
                    obj.index_Sun = i;
                end

                if strcmp(obj.SS_body{i}.name, 'Earth')
                    obj.index_Earth = i;
                end

                if strcmp(obj.SS_body{i}.name, 'Moon')
                    obj.index_Moon = i;
                end

            end

            % The Sun is needed by the SRP, solar panel, Sun sensor, star tracker, camera and telescope classes, which
            % use SS_body{index_Sun}; a mission without them (e.g. one where the Sun is the target) can leave it out
            if obj.index_Sun == 0
                warning('Sun is not in SS_body_names: index_Sun = 0, so classes that use the Sun (SRP, solar panels, Sun sensors, star trackers, cameras, telescopes) will fail')
            end
                        
            % Update Position and Velocity of Solar System Bodies
            % Download latest SPICE kernels from here: https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/
            % The paths are built from the location of this file, so they do not depend on the current folder.
            % Leap seconds kernel (naif0012.tls) is loaded by True_Time, which is always constructed first.
            %
            % Load order matters: SPICE uses the last loaded kernel that has a body. The satellite kernels below also
            % hold the Sun, the planets and the barycenters (copied from DE440, or from DE442 for jup347 and ura182), so
            % de442.bsp is loaded last, and the Sun, planet, barycenter and Moon states all come from DE442. The
            % satellite kernels then supply only the moons (wrt their planet's barycenter) and the planet centers that
            % de442.bsp does not have (Mars, Jupiter, Saturn, Uranus, Neptune wrt their barycenters).
            path_SPICE = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'MuSCAT_Supporting_Files', 'SPICE');

            cspice_furnsh(fullfile(path_SPICE, 'mar099.bsp'))
            % Summary for: mar099.bsp
            %
            % Bodies: EARTH BARYCENTER (3)  EARTH (399)           MARS (499)
            %         MARS BARYCENTER (4)   PHOBOS (401)
            %         SUN (10)              DEIMOS (402)
            %         Start of Interval (ET)              End of Interval (ET)
            %         -----------------------------       -----------------------------
            %         1600 JAN 01 00:00:00.000            2600 JAN 02 00:00:00.000

            cspice_furnsh(fullfile(path_SPICE, 'jup347.bsp'))
            % Summary for: jup347.bsp
            %
            % Bodies: EARTH BARYCENTER (3)    KALE (537)              569
            %         JUPITER BARYCENTER (5)  PASITHEE (538)          570
            %         SUN (10)                HEGEMONE (539)          571
            %         EARTH (399)             MNEME (540)             572
            %         HIMALIA (506)           AOEDE (541)             JUPITER (599)
            %         ELARA (507)             THELXINOE (542)         55501
            %         PASIPHAE (508)          ARCHE (543)             55502
            %         SINOPE (509)            KALLICHORE (544)        55503
            %         LYSITHEA (510)          HELIKE (545)            55504
            %         CARME (511)             CARPO (546)             55505
            %         ANANKE (512)            EUKELADE (547)          55506
            %         LEDA (513)              CYLLENE (548)           55507
            %         CALLIRRHOE (517)        KORE (549)              55508
            %         THEMISTO (518)          HERSE (550)             55509
            %         MEGACLITE (519)         551                     55510
            %         TAYGETE (520)           552                     55511
            %         CHALDENE (521)          DIA (553)               55512
            %         HARPALYKE (522)         554                     55513
            %         KALYKE (523)            555                     55514
            %         IOCASTE (524)           556                     55515
            %         ERINOME (525)           557                     55516
            %         ISONOE (526)            558                     55517
            %         PRAXIDIKE (527)         559                     55518
            %         AUTONOE (528)           560                     55519
            %         THYONE (529)            561                     55520
            %         HERMIPPE (530)          562                     55521
            %         AITNE (531)             563                     55522
            %         EURYDOME (532)          564                     55523
            %         EUANTHE (533)           565                     55524
            %         EUPORIE (534)           566                     55525
            %         ORTHOSIE (535)          567                     55526
            %         SPONDE (536)            568
            %         Start of Interval (ET)              End of Interval (ET)
            %         -----------------------------       -----------------------------
            %         1799 DEC 21 00:00:00.000            2200 JAN 10 00:00:00.000

            cspice_furnsh(fullfile(path_SPICE, 'sat441.bsp'))
            % Summary for: sat441.bsp
            %
            % Bodies: EARTH BARYCENTER (3)   DIONE (604)            TELESTO (613)
            %         SATURN BARYCENTER (6)  RHEA (605)             CALYPSO (614)
            %         SUN (10)               TITAN (606)            METHONE (632)
            %         EARTH (399)            HYPERION (607)         POLYDEUCES (634)
            %         MIMAS (601)            IAPETUS (608)          SATURN (699)
            %         ENCELADUS (602)        PHOEBE (609)
            %         TETHYS (603)           HELENE (612)
            %         Start of Interval (ET)              End of Interval (ET)
            %         -----------------------------       -----------------------------
            %         1749 DEC 30 00:00:00.000            2250 JAN 06 00:00:00.000

            cspice_furnsh(fullfile(path_SPICE, 'ura182.bsp'))
            % Summary for: ura182.bsp
            %
            % Bodies: EARTH BARYCENTER (3)   ARIEL (701)            MIRANDA (705)
            %         URANUS BARYCENTER (7)  UMBRIEL (702)          PUCK (715)
            %         SUN (10)               TITANIA (703)          URANUS (799)
            %         EARTH (399)            OBERON (704)
            %         Start of Interval (ET)              End of Interval (ET)
            %         -----------------------------       -----------------------------
            %         1550 JAN 10 00:00:00.000            2650 JAN 03 00:00:00.000

            cspice_furnsh(fullfile(path_SPICE, 'nep105.bsp'))
            % Summary for: nep105.bsp
            %
            % Bodies: EARTH BARYCENTER (3)    SUN (10)                NEREID (802)
            %         NEPTUNE BARYCENTER (8)  EARTH (399)             NEPTUNE (899)
            %         Start of Interval (ET)              End of Interval (ET)
            %         -----------------------------       -----------------------------
            %         1600 JAN 04 00:00:00.000            2400 JAN 02 00:00:00.000

            cspice_furnsh(fullfile(path_SPICE, 'de442.bsp'))
            % Summary for: de442.bsp
            %
            % Bodies: MERCURY BARYCENTER (1)  SATURN BARYCENTER (6)   MERCURY (199)
            %         VENUS BARYCENTER (2)    URANUS BARYCENTER (7)   VENUS (299)
            %         EARTH BARYCENTER (3)    NEPTUNE BARYCENTER (8)  MOON (301)
            %         MARS BARYCENTER (4)     PLUTO BARYCENTER (9)    EARTH (399)
            %         JUPITER BARYCENTER (5)  SUN (10)
            %         Start of Interval (ET)              End of Interval (ET)
            %         -----------------------------       -----------------------------
            %         1549 DEC 31 00:00:00.000            2650 JAN 25 00:00:00.000

            % Initialize Variables to store position and velocity of each body
            obj.store = [];

            for i = 1:1:obj.num_SS_body

                obj.store.SS_body{i}.name = obj.SS_body{i}.name;
                obj.store.SS_body{i}.position = zeros(mission.storage.num_storage_steps, length(obj.SS_body{i}.position));
                obj.store.SS_body{i}.velocity = zeros(mission.storage.num_storage_steps, length(obj.SS_body{i}.velocity));

            end

            % States at the start time (also stores them)
            obj = func_main_true_solar_system(obj, mission);

        end

        %% [ ] Methods: Store
        % Store the position and velocity of each body at the current storage index. Called every main loop time
        % step; stores only in the storage time steps
        function obj = func_update_solar_system_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                for i = 1:1:obj.num_SS_body
                    obj.store.SS_body{i}.position(mission.storage.k_storage,:) = obj.SS_body{i}.position; % [km]
                    obj.store.SS_body{i}.velocity(mission.storage.k_storage,:) = obj.SS_body{i}.velocity; % [km/sec]
                end
            end            

        end

        %% [ ] Methods: Main
        % Update the state of each body from SPICE (wrt the Sun, J2000, no aberration correction): position and
        % velocity at mission.true_time.date (the end of the current step), and position_array over the current step
        % (prev_date + time_position_array); then update the store. Called every main loop time step
        function obj = func_main_true_solar_system(obj, mission)            

            for i = 1:1:obj.num_SS_body

                body_pos_vel_this_time = cspice_spkezr(obj.SS_body{i}.spice_name, mission.true_time.date,'J2000','NONE','SUN');

                obj.SS_body{i}.position = body_pos_vel_this_time(1:3,1)'; % [km]
                obj.SS_body{i}.velocity = body_pos_vel_this_time(4:6,1)'; % [km/sec]

                body_pos_vel_array = (cspice_spkezr(obj.SS_body{i}.spice_name, mission.true_time.prev_date + mission.true_time.time_position_array' ,'J2000','NONE','SUN'))';
                obj.SS_body{i}.position_array = body_pos_vel_array(:,1:3);

            end

            % Store 
            obj = func_update_solar_system_store(obj, mission);
            
        end

        %% [ ] Methods: Load Data
        % Catalog of every body that can be tracked (name, SPICE ID, radius, GM, mass, plot color); called once by
        % the constructor. Sources (copies in MuSCAT_Supporting_Files/SPICE):
        % - GM of the Sun, Earth, Moon and all barycenters: the DE442 values in the de442.bsp header
        %   (AU^3/day^2, converted to km^3/sec^2 with the IAU AU and 86400 sec/day)
        % - GM of the planets alone (Mars to Neptune) and of the moons: gm_de440.tpc (NAIF); their system totals
        %   in that file equal the DE442 values, so they are consistent with de442.bsp
        % - Radius: mean radius (a*b*c)^(1/3) of the tri-axial radii in pck00011.tpc (IAU WGCCRE 2015)
        % - Mass: GM / gravitational_constant
        function all_SS_body_data = func_load_all_SS_body_data(obj)            

            all_SS_body_data = [];
            k = 0;

            % Sun's Data
            this_data = [];
            this_data.name = 'Sun';
            this_data.spice_name = '10'; % [string] : Body's SPICE ID
            this_data.radius = 695700; % [km] : BODY10_RADII in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 1.327124400412533e11; % [km^3 sec^-2] : DE442 value, GMS in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits)
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gold'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Mercury's Data
            this_data = [];
            this_data.name = 'Mercury';
            this_data.spice_name = '199'; % [string] : Body's SPICE ID
            this_data.radius = 2439.8; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY199_RADII = (2440.53, 2440.53, 2438.26) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 2.203186855140001e4; % [km^3 sec^-2] : DE442 value, GM1 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits) (Mercury has no moons, so this is also the Mercury Barycenter GM)
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Silver'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Mercury Barycenter's Data
            this_data = [];
            this_data.name = 'Mercury Barycenter';
            this_data.spice_name = '1'; % [string] : Body's SPICE ID
            this_data.radius = 2439.8; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY199_RADII = (2440.53, 2440.53, 2438.26) km in pck00011.tpc (IAU WGCCRE 2015), of Mercury (no moons, so the barycenter is the planet center)
            this_data.mu = 2.203186855140001e4; % [km^3 sec^-2] : DE442 value, GM1 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits)
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Silver'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Venus's Data
            this_data = [];
            this_data.name = 'Venus';
            this_data.spice_name = '299'; % [string] : Body's SPICE ID
            this_data.radius = 6051.8; % [km] : BODY299_RADII in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 3.248585920000001e5; % [km^3 sec^-2] : DE442 value, GM2 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits) (Venus has no moons, so this is also the Venus Barycenter GM)
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Yellow'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Venus Barycenter's Data
            this_data = [];
            this_data.name = 'Venus Barycenter';
            this_data.spice_name = '2'; % [string] : Body's SPICE ID
            this_data.radius = 6051.8; % [km] : BODY299_RADII in pck00011.tpc (IAU WGCCRE 2015), of Venus (no moons, so the barycenter is the planet center)
            this_data.mu = 3.248585920000001e5; % [km^3 sec^-2] : DE442 value, GM2 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits)
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Yellow'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Earth's Data
            this_data = [];
            this_data.name = 'Earth';
            this_data.spice_name = '399'; % [string] : Body's SPICE ID
            this_data.radius = 6371; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY399_RADII = (6378.1366, 6378.1366, 6356.7519) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 3.986004355435309e5; % [km^3 sec^-2] : DE442 value, GM3 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits)
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Navy'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Moon's Data
            this_data = [];
            this_data.name = 'Moon';
            this_data.spice_name = '301'; % [string] : Body's SPICE ID
            this_data.radius = 1737.4; % [km] : BODY301_RADII in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 4.90280010414135e3; % [km^3 sec^-2] : DE442 value, GMM in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits)
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Silver'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Earth Barycenter's Data
            this_data = [];
            this_data.name = 'Earth Barycenter';
            this_data.spice_name = '3'; % [string] : Body's SPICE ID
            this_data.radius = 6371; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY399_RADII = (6378.1366, 6378.1366, 6356.7519) km in pck00011.tpc (IAU WGCCRE 2015), of Earth; the Earth-Moon barycenter is about 4,670 km from the Earth center, so a sphere of this radius around it is offset from the Earth
            this_data.mu = 4.035032356476722e5; % [km^3 sec^-2] : DE442 value, GMB in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits), Earth + Moon
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Navy'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Mars's Data
            this_data = [];
            this_data.name = 'Mars';
            this_data.spice_name = '499'; % [string] : Body's SPICE ID
            this_data.radius = 3389.5; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY499_RADII = (3396.19, 3396.19, 3376.20) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 4.282837362069909e4; % [km^3 sec^-2] : BODY499_GM in gm_de440.tpc (NAIF); DE442 lists only the Mars system GM (GM4), which equals BODY4_GM in gm_de440.tpc, so the two are consistent
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'DarkRed'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Mars Barycenter's Data
            this_data = [];
            this_data.name = 'Mars Barycenter';
            this_data.spice_name = '4'; % [string] : Body's SPICE ID
            this_data.radius = 3389.5; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY499_RADII = (3396.19, 3396.19, 3376.20) km in pck00011.tpc (IAU WGCCRE 2015), of Mars
            this_data.mu = 4.282837581575611e4; % [km^3 sec^-2] : DE442 value, GM4 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits), Mars + Phobos + Deimos
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'DarkRed'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Jupiter's Data
            this_data = [];
            this_data.name = 'Jupiter';
            this_data.spice_name = '599'; % [string] : Body's SPICE ID
            this_data.radius = 69911.3; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY599_RADII = (71492, 71492, 66854) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 1.266865319003704e8; % [km^3 sec^-2] : BODY599_GM in gm_de440.tpc (NAIF); DE442 lists only the Jupiter system GM (GM5), which equals BODY5_GM in gm_de440.tpc, so the two are consistent
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Orange'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Jupiter Barycenter's Data
            this_data = [];
            this_data.name = 'Jupiter Barycenter';
            this_data.spice_name = '5'; % [string] : Body's SPICE ID
            this_data.radius = 69911.3; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY599_RADII = (71492, 71492, 66854) km in pck00011.tpc (IAU WGCCRE 2015), of Jupiter
            this_data.mu = 1.267127641e8; % [km^3 sec^-2] : DE442 value, GM5 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits), Jupiter system
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Orange'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Saturn's Data
            this_data = [];
            this_data.name = 'Saturn';
            this_data.spice_name = '699'; % [string] : Body's SPICE ID
            this_data.radius = 58232; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY699_RADII = (60268, 60268, 54364) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 3.793120623436167e7; % [km^3 sec^-2] : BODY699_GM in gm_de440.tpc (NAIF); DE442 lists only the Saturn system GM (GM6), which equals BODY6_GM in gm_de440.tpc, so the two are consistent
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Goldenrod'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Saturn Barycenter's Data
            this_data = [];
            this_data.name = 'Saturn Barycenter';
            this_data.spice_name = '6'; % [string] : Body's SPICE ID
            this_data.radius = 58232; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY699_RADII = (60268, 60268, 54364) km in pck00011.tpc (IAU WGCCRE 2015), of Saturn
            this_data.mu = 3.79405848418e7; % [km^3 sec^-2] : DE442 value, GM6 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits), Saturn system
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Goldenrod'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Mimas's Data
            this_data = [];
            this_data.name = 'Mimas';
            this_data.spice_name = '601'; % [string] : Body's SPICE ID
            this_data.radius = 198.2; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY601_RADII = (207.8, 196.7, 190.6) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 2.503488768152587e0; % [km^3 sec^-2] : BODY601_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Enceladus's Data
            this_data = [];
            this_data.name = 'Enceladus';
            this_data.spice_name = '602'; % [string] : Body's SPICE ID
            this_data.radius = 252.1; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY602_RADII = (256.6, 251.4, 248.3) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 7.210366688598896e0; % [km^3 sec^-2] : BODY602_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Tethys's Data
            this_data = [];
            this_data.name = 'Tethys';
            this_data.spice_name = '603'; % [string] : Body's SPICE ID
            this_data.radius = 531; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY603_RADII = (538.4, 528.3, 526.3) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 4.121352885489587e1; % [km^3 sec^-2] : BODY603_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Dione's Data
            this_data = [];
            this_data.name = 'Dione';
            this_data.spice_name = '604'; % [string] : Body's SPICE ID
            this_data.radius = 561.4; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY604_RADII = (563.4, 561.3, 559.6) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 7.311607172482067e1; % [km^3 sec^-2] : BODY604_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Rhea's Data
            this_data = [];
            this_data.name = 'Rhea';
            this_data.spice_name = '605'; % [string] : Body's SPICE ID
            this_data.radius = 763.5; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY605_RADII = (765.0, 763.1, 762.4) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 1.539417519146563e2; % [km^3 sec^-2] : BODY605_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Titan's Data
            this_data = [];
            this_data.name = 'Titan';
            this_data.spice_name = '606'; % [string] : Body's SPICE ID
            this_data.radius = 2574.8; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY606_RADII = (2575.15, 2574.78, 2574.47) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 8.978137095521046e3; % [km^3 sec^-2] : BODY606_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Hyperion's Data
            this_data = [];
            this_data.name = 'Hyperion';
            this_data.spice_name = '607'; % [string] : Body's SPICE ID
            this_data.radius = 135; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY607_RADII = (180.1, 133.0, 102.7) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 3.704913747932265e-1; % [km^3 sec^-2] : BODY607_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Iapetus's Data
            this_data = [];
            this_data.name = 'Iapetus';
            this_data.spice_name = '608'; % [string] : Body's SPICE ID
            this_data.radius = 734.3; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY608_RADII = (745.7, 745.7, 712.1) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 1.205151060137642e2; % [km^3 sec^-2] : BODY608_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Phoebe's Data
            this_data = [];
            this_data.name = 'Phoebe';
            this_data.spice_name = '609'; % [string] : Body's SPICE ID
            this_data.radius = 106.5; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY609_RADII = (109.4, 108.5, 101.8) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 5.547860052791678e-1; % [km^3 sec^-2] : BODY609_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Helene's Data
            this_data = [];
            this_data.name = 'Helene';
            this_data.spice_name = '612'; % [string] : Body's SPICE ID
            this_data.radius = 18; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY612_RADII = (22.5, 19.6, 13.3) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 4.757419551776972e-4; % [km^3 sec^-2] : BODY612_GM in gm_de440.tpc (NAIF); DE442 lists no satellite GMs, and the Saturn system GM in gm_de440.tpc (BODY6_GM) equals DE442's GM6
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Gray'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Uranus's Data
            this_data = [];
            this_data.name = 'Uranus';
            this_data.spice_name = '799'; % [string] : Body's SPICE ID
            this_data.radius = 25362.2; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY799_RADII = (25559, 25559, 24973) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 5.793951256527211e6; % [km^3 sec^-2] : BODY799_GM in gm_de440.tpc (NAIF); DE442 lists only the Uranus system GM (GM7), which equals BODY7_GM in gm_de440.tpc, so the two are consistent
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Green'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Uranus Barycenter's Data
            this_data = [];
            this_data.name = 'Uranus Barycenter';
            this_data.spice_name = '7'; % [string] : Body's SPICE ID
            this_data.radius = 25362.2; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY799_RADII = (25559, 25559, 24973) km in pck00011.tpc (IAU WGCCRE 2015), of Uranus
            this_data.mu = 5.794556399999999e6; % [km^3 sec^-2] : DE442 value, GM7 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits), Uranus system
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Green'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Neptune's Data
            this_data = [];
            this_data.name = 'Neptune';
            this_data.spice_name = '899'; % [string] : Body's SPICE ID
            this_data.radius = 24622.2; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY899_RADII = (24764, 24764, 24341) km in pck00011.tpc (IAU WGCCRE 2015)
            this_data.mu = 6.835103145462294e6; % [km^3 sec^-2] : BODY899_GM in gm_de440.tpc (NAIF); DE442 lists only the Neptune system GM (GM8), which equals BODY8_GM in gm_de440.tpc, so the two are consistent
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Green'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Neptune Barycenter's Data
            this_data = [];
            this_data.name = 'Neptune Barycenter';
            this_data.spice_name = '8'; % [string] : Body's SPICE ID
            this_data.radius = 24622.2; % [km] : Mean radius (a*b*c)^(1/3), to 0.1 km, of BODY899_RADII = (24764, 24764, 24341) km in pck00011.tpc (IAU WGCCRE 2015), of Neptune
            this_data.mu = 6.836527100580401e6; % [km^3 sec^-2] : DE442 value, GM8 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits), Neptune system
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'Green'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

            % Pluto Barycenter's Data
            this_data = [];
            this_data.name = 'Pluto Barycenter';
            this_data.spice_name = '9'; % [string] : Body's SPICE ID
            this_data.radius = 1188.3; % [km] : BODY999_RADII in pck00011.tpc (IAU WGCCRE 2015), of Pluto; the Pluto-Charon barycenter is about 2,100 km from the Pluto center (outside Pluto), so a sphere of this radius around it does not cover Pluto
            this_data.mu = 9.755000000000001e2; % [km^3 sec^-2] : DE442 value, GM9 in the de442.bsp header (AU^3/day^2, converted with the IAU AU, 16 digits), Pluto + Charon + small moons
            this_data.mass = this_data.mu/obj.gravitational_constant; % [kg] : GM/G
            this_data.rgb_color = 'RosyBrown'; % [string] : Color used for plotting
            k = k + 1;
            all_SS_body_data{k} = this_data;

        end
        
    end
end
