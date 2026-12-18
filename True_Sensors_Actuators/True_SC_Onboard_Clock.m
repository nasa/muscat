%% Class: True_SC_Onboard_Clock
% Onboard clock of a SC: reads the true time and date (mission.true_time), with or without a clock error.
% Software_SC_Executive takes its time and date from this clock; its power and data are counted by True_SC_Power and
% True_SC_Data_Handling

classdef True_SC_Onboard_Clock < handle
    
    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        name % [string] : Name of the clock, from init_data.name (Optional, default = 'Clock i')

        instantaneous_power_consumed % [W] : Instantaneous power consumed

        instantaneous_data_rate_generated % [kbps] : Data rate generated during the current time step, in kilo bits (kb) per sec

        instantaneous_data_type = 0 % [integer] : 0 = data rate, 1 = data per sample (used by True_SC_Data_Handling instead of a slow isprop() call every time step)

        mode_true_SC_onboard_clock_selector % [string] : Clock mode
        % - 'generic' : true time and date (mission.true_time), no error
        % - 'noise and bias' : true time and date plus a time bias (from frequency_bias) and a random-walk time noise (from measurement_noise)
        % - 'mission specific' : func_update_true_SC_onboard_clock_<mode_selector_name>

        measurement_wait_time % [sec] : Minimum true time between two clock readings

        % Parameters used by the 'noise and bias' mode (Optional). Defaults are from the Microchip SA.45s Chip Scale Atomic
        % Clock (CSAC) datasheet, 900-00744-000 Rev E (DS00002985A), Microchip Technology, 2019
        measurement_noise % [sec/sqrt(sec)] : Short-term stability of the clock, given as its Allan deviation at tau = 1 sec, from init_data.measurement_noise (Optional, default = 3e-10 in 'noise and bias' mode, 0 in the other modes: Allan deviation 3e-10 at tau = 1 sec)
        % The time noise is a random walk (white frequency noise, Allan deviation = measurement_noise/sqrt(tau)): each reading
        % adds a Gaussian step of 1-sigma measurement_noise*sqrt(dt) [sec], dt = true time since the previous reading [sec],
        % so after a time t the 1-sigma time noise is measurement_noise*sqrt(t) [sec] (e.g. 8.8e-8 sec after 1 day)

        frequency_bias % [dimensionless] : Constant fractional frequency offset of the clock oscillator, from init_data.frequency_bias (Optional, default = 5e-11 in 'noise and bias' mode, 0 in the other modes: maximum frequency offset at shipment +/- 5e-11, i.e. about 4.3e-6 sec per day)

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        rng_seed % [integer] : Seed of the random number stream of this clock, from init_data.rng_seed (Optional, default = stream default seed 0)

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mass % [kg] : Mass of this hardware, added to the SC by True_SC_Body (Optional, default = 0)

        location % [m] : Location in body frame B, where its mass is added to the SC (Optional, default = the SC center of
        % mass: then its mass is added to total_mass only, not to the COM or MI)

        %% [ ] Properties: Variables Computed Internally

        flag_location_at_COM % [Boolean] : 1 if init_data.location was not given (the hardware is taken to be at the SC
        % center of mass and location is set to the body location_COM at construction) #

        health % [integer] : Health of the clock #
        % - 0 : Switched off (no new reading, no power or data counted)
        % - 1 : Switched on, works nominally

        temperature % [deg C] : Temperature of the clock (set to 10, not used) #

        measurement_vector % [sec] : Latest clock reading [time, date], date in sec from J2000 (TDB) #

        measurement_time % [sec] : True time of the latest clock reading #

        time_bias % [sec] : Current time offset of the clock = frequency_bias * (true time - t_initial) ('noise and bias' mode only) #

        time_noise % [sec] : Current random-walk time noise of the clock (see measurement_noise) ('noise and bias' mode only) #

        t_initial % [sec] : True time when the clock was built (start of the time bias) ('noise and bias' mode only) #

        rand_stream % [RandStream] : Random number stream of this clock (Mersenne Twister), created in the constructor so every clock has its own ('noise and bias' mode only) #

        flag_executive % [Boolean] : 1 if the executive has asked for a reading this time step (reset to 0 at the end of the main function) #

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_onboard_clock_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored measurement_vector, measurement_time and measurement_noise; also time_bias, time_noise and frequency_bias in 'noise and bias' mode #

    end
    
    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct the clock from init_data, take the first reading, initialize the store and register the clock with
        % the power and data-handling classes
        function obj = True_SC_Onboard_Clock(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['Clock ',num2str(i_HW)];
            end

            % Mass and location (optional; added to the SC by True_SC_Body)
            obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC);
            
            obj.health = 1;
            obj.temperature = 10; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]
            
            obj.mode_true_SC_onboard_clock_selector = init_data.mode_true_SC_onboard_clock_selector; % [string]

            if isfield(init_data, 'mode_selector_name')
                obj.mode_selector_name = init_data.mode_selector_name;
            else
                obj.mode_selector_name = strrep(mission.name, ' ', '_');
            end
            obj.measurement_wait_time = init_data.measurement_wait_time; % [sec]

            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end

            % Error parameters ('noise and bias' mode only)
            if strcmp(obj.mode_true_SC_onboard_clock_selector, 'noise and bias')

                if isfield(init_data, 'measurement_noise')
                    obj.measurement_noise = init_data.measurement_noise; % [sec/sqrt(sec)]
                else
                    obj.measurement_noise = 3e-10; % [sec/sqrt(sec)] SA.45s CSAC datasheet: Allan deviation 3e-10 at tau = 1 sec
                end

                if isfield(init_data, 'frequency_bias')
                    obj.frequency_bias = init_data.frequency_bias; % [dimensionless]
                else
                    obj.frequency_bias = 5e-11; % [dimensionless] SA.45s CSAC datasheet: maximum frequency offset at shipment +/- 5e-11
                end

                % Random number stream of this clock (the shared MATLAB stream is not used)
                obj.rand_stream = RandStream('twister'); % Default seed 0
                if isfield(init_data, 'rng_seed') && ~isempty(init_data.rng_seed)
                    obj.rng_seed = init_data.rng_seed;
                    reset(obj.rand_stream, uint32(obj.rng_seed)); % Must be uint32
                end

                obj.t_initial = mission.true_time.time; % [sec]
                obj.time_bias = 0; % [sec]
                obj.time_noise = 0; % [sec]

            else
                % No clock error in the other modes
                obj.measurement_noise = 0; % [sec/sqrt(sec)]
                obj.frequency_bias = 0; % [dimensionless]
                if isfield(init_data, 'measurement_noise') || isfield(init_data, 'frequency_bias')
                    disp(['Onboard Clock ', obj.name, ': measurement_noise and frequency_bias are ignored in ''', obj.mode_true_SC_onboard_clock_selector, ''' mode (use ''noise and bias'')'])
                end
            end

            obj.flag_executive = 1;

            % First measurement
            obj = func_update_true_SC_onboard_clock_measurement(obj, mission);


            % Initialize Variables to store: measurement_vector measurement_time
            obj.store = [];

            obj.store.measurement_vector = zeros(mission.storage.num_storage_steps, length(obj.measurement_vector));
            obj.store.measurement_time = zeros(mission.storage.num_storage_steps, length(obj.measurement_time));
            obj.store.measurement_noise = obj.measurement_noise; % [sec/sqrt(sec)]
            if strcmp(obj.mode_true_SC_onboard_clock_selector, 'noise and bias')
                obj.store.time_bias = zeros(mission.storage.num_storage_steps, length(obj.time_bias));
                obj.store.time_noise = zeros(mission.storage.num_storage_steps, length(obj.time_noise));
                obj.store.frequency_bias = obj.frequency_bias; % [dimensionless]
            end

            % Additional Mission-Specific Onboard Clock Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_onboard_clock_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_onboard_clock', obj.mode_selector_name, 'Onboard Clock');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_onboard_clock_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic', 'noise and bias'}
                    % Do nothing!

                otherwise
                    disp('Additional Onboard Clock constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_true_SC_onboard_clock_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end


        %% [ ] Methods: Store
        % Store the latest reading (and the time bias and noise in 'noise and bias' mode), if this time step is stored
        function obj = func_update_true_SC_onboard_clock_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.measurement_vector(mission.storage.k_storage,:) = obj.measurement_vector; % [sec]
                obj.store.measurement_time(mission.storage.k_storage,:) = obj.measurement_time; % [sec]
                if strcmp(obj.mode_true_SC_onboard_clock_selector, 'noise and bias')
                    obj.store.time_bias(mission.storage.k_storage,:) = obj.time_bias; % [sec]
                    obj.store.time_noise(mission.storage.k_storage,:) = obj.time_noise; % [sec]
                end

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_onboard_clock_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

                
        %% [ ] Methods: Main
        % If the executive asked for it and the clock is healthy: take a new reading once measurement_wait_time has
        % passed since the last one, and count the power and data of this time step. Then store, and reset
        % flag_executive. Called every main loop time step, before the executive
        function obj = func_main_true_SC_onboard_clock(obj, mission, i_SC)

            if (obj.flag_executive == 1) && (obj.health == 1)
                % Take measurement

                if (mission.true_time.time - obj.measurement_time) >= obj.measurement_wait_time
                    % Sufficient time has elasped for a new measurement

                    switch obj.mode_true_SC_onboard_clock_selector

                        case {'generic', 'noise and bias'}
                            obj = func_update_true_SC_onboard_clock_measurement(obj, mission);

                        case 'mission specific'
                            func_name = ['func_update_true_SC_onboard_clock_', obj.mode_selector_name];
                            this_func_handle = str2func(func_name);
                            obj = this_func_handle(obj, mission, i_SC);

                        otherwise
                            error('Clock mode not defined!')
                    end

                end
        
                % Update Power Consumed
                func_update_instantaneous_power_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);
                

                % Update Data Generated
                func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            else
                % Do nothing

            end
            
            % Update Storage
            obj = func_update_true_SC_onboard_clock_store(obj, mission);

            % Reset Variables
            obj.flag_executive = 0;

        end

        %% [ ] Methods: Measurement
        % Clock reading [time, date]: the true time and date in 'generic' mode (also used for the first reading in
        % 'mission specific' mode), plus the time bias and the random-walk time noise in 'noise and bias' mode.
        % Called by the constructor (first reading) and by func_main_true_SC_onboard_clock (every new reading).
        % The same error is added to time and date. Both are doubles: their resolution (eps) is ~1e-7 sec for date
        % (~8e8 sec from J2000) and grows with time (2.3e-10 sec at 2e6 sec, ~23 days), so errors smaller than eps
        % are not seen (with the defaults the time bias reaches 1e-7 sec after about 40 min, the 1-sigma time noise after about 2 days)
        function obj = func_update_true_SC_onboard_clock_measurement(obj, mission)

            if strcmp(obj.mode_true_SC_onboard_clock_selector, 'noise and bias')
                % Time bias from the constant frequency offset
                obj.time_bias = obj.frequency_bias*(mission.true_time.time - obj.t_initial); % [sec]

                % Random-walk time noise: Gaussian step of 1-sigma measurement_noise*sqrt(dt) since the previous reading
                this_dt = mission.true_time.time - obj.measurement_time; % [sec]
                if ~isempty(this_dt) && (this_dt > 0)
                    obj.time_noise = obj.time_noise + obj.measurement_noise*sqrt(this_dt)*randn(obj.rand_stream, 1); % [sec]
                end

                this_clock_error = obj.time_bias + obj.time_noise; % [sec]
            else
                this_clock_error = 0; % [sec]
            end

            obj.measurement_vector = [(mission.true_time.time + this_clock_error) (mission.true_time.date + this_clock_error)]; % [sec] [Time, Date]
            obj.measurement_time = mission.true_time.time; % [sec]

        end

    end
end

