%% Class: True_SC_RPS
% SC's Radioisotope Power Source (RPS)

classdef True_SC_RPS < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_RPS_selector % [string] : RPS mode
        % - 'generic' : func_update_true_SC_RPS_generic
        % - 'mission specific' : func_update_true_SC_RPS_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        instantaneous_power_consumed % [Watts] : Instantaneous housekeeping power consumed by this unit (e.g. controller/heater), irrespective of power generated

        instantaneous_data_rate_generated % [kbps] : Data rate generated during current time step, in kilo bits (kb) per sec

        instantaneous_data_type = 0 % [integer] : 0 = data rate (instantaneous_data_rate_generated), read by True_SC_Data_Handling #

        mass % [kg] : Mass of this hardware, added to the SC by True_SC_Body (Optional, default = 0)

        power_BOL % [Watts] : Electrical power output at Beginning Of Life (BOL)

        location % [m] : Location in body frame B, where its mass is added to the SC (Optional, default = the SC center of
        % mass: then its mass is added to total_mass only, not to the COM or MI)

        half_life % [years] : Effective half-life used to decay power_BOL over time
        % This can be set to the radioisotope's physical half-life (e.g. 87.7 years for Pu-238),
        % or to an empirical "effective" half-life that also captures thermocouple degradation,
        % as is common practice for RPS power budgeting at low mission-fidelity (e.g. GPHS-RTG,
        % MMRTG). Defaults to 87.7 years (Pu-238) if not specified.

        BOL_date_string % [string] : Calendar date of Beginning Of Life, format = [DD-MMM-YYYY HH:MM:SS] (Optional)
        % If not specified, BOL is assumed to coincide with mission.true_time.t_initial_date_string,
        % i.e. the RPS is fresh at the start of the simulation.

        %% [ ] Properties: Variables Computed Internally

        flag_location_at_COM % [Boolean] : 1 if init_data.location was not given (the hardware is taken to be at the SC
        % center of mass and location is set to the body location_COM at construction) #

        name % [string] 'RPS i'

        health % [integer] Health of sensor/actuator
        % - 0. Switched off
        % - 1. Switched on, works nominally

        temperature % [deg C] : Temperature of sensor/actuator

        BOL_date % [sec] : Beginning Of Life date, in the same time base as mission.true_time.date #

        instantaneous_power_generated % [Watts] : Instantaneous electrical power produced by ith RPS

        maximum_power % [Watts] : Maximum power this RPS could produce at the current time, i.e. power_BOL decayed to the current date (irrespective of health)

        decay_fraction % [float] ∈ [0, 1] : Fraction of BOL power still available at the current time, due to radioisotope decay (and, if lumped into half_life, thermocouple degradation)

        elapsed_time % [sec] : Time elapsed since Beginning Of Life

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_RPS_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_RPS(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'mode_true_SC_RPS_selector')
                obj.mode_true_SC_RPS_selector = init_data.mode_true_SC_RPS_selector; % [string]
            else
                obj.mode_true_SC_RPS_selector = 'generic';
            end

            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end

            if isfield(init_data, 'mode_selector_name')
                obj.mode_selector_name = init_data.mode_selector_name;
            else
                obj.mode_selector_name = strrep(mission.name, ' ', '_');
            end

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['RPS ',num2str(i_HW)];
            end

            obj.health = 1;
            obj.temperature = 10; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]

            % Mass and location (optional; added to the SC by True_SC_Body)
            obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC);

            obj.power_BOL = init_data.power_BOL; % [W]

            if isfield(init_data, 'half_life')
                obj.half_life = init_data.half_life; % [years]
            else
                obj.half_life = 87.7; % [years] Pu-238 physical half-life
            end

            if isfield(init_data, 'BOL_date_string')
                obj.BOL_date = cspice_str2et(init_data.BOL_date_string); % [sec from J2000, TDB] : UTC string, same time system as mission.true_time.date
            else
                obj.BOL_date = mission.true_time.t_initial_date; % [sec] : BOL == simulation start
            end

            obj.elapsed_time = 0; % [sec]
            obj.decay_fraction = 1; % [float]
            obj.maximum_power = obj.power_BOL; % [W]
            obj.instantaneous_power_generated = 0; % [W]

            obj = func_update_RPS_instantaneous_power_generated(obj, mission);

            % Initialize Variables to store: instantaneous_power_generated maximum_power decay_fraction
            obj.store = [];

            obj.store.instantaneous_power_generated = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_power_generated));
            obj.store.maximum_power = zeros(mission.storage.num_storage_steps, length(obj.maximum_power));
            obj.store.decay_fraction = zeros(mission.storage.num_storage_steps, length(obj.decay_fraction));

            % Additional Mission-Specific RPS Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_RPS_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_RPS', obj.mode_selector_name, 'RPS');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_RPS_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional RPS constructor mode not defined!')
            end

            obj = func_update_true_SC_RPS_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);
            func_initialize_list_HW_energy_generated(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            % Update SC Body: add this RPS mass at the first body update (func_update_SC_body_mass)
            mission.true_SC{i_SC}.true_SC_body.flag_update_SC_body_total_mass_COM_MI = 1;

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_RPS_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.instantaneous_power_generated(mission.storage.k_storage,:) = obj.instantaneous_power_generated; % [W]
                obj.store.maximum_power(mission.storage.k_storage,:) = obj.maximum_power; % [W]
                obj.store.decay_fraction(mission.storage.k_storage,:) = obj.decay_fraction; % [float]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_RPS_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_RPS_generic), or the mission-specific update
        % (func_update_true_SC_RPS_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_RPS(obj, mission, i_SC)

            switch obj.mode_true_SC_RPS_selector

                case 'generic'
                    obj = func_update_true_SC_RPS_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_RPS_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_RPS_store(obj, mission);

                otherwise
                    error('RPS mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Update RPS's instantaneous_power_generated
        function obj = func_update_true_SC_RPS_generic(obj, mission, i_SC)

            obj = func_update_RPS_instantaneous_power_generated(obj, mission);

            obj = func_update_true_SC_RPS_store(obj, mission);

            % Update Power Generated Consumed
            func_update_instantaneous_power_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);
            func_update_instantaneous_power_generated(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update Data Generated
            func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end


        %% [ ] Methods: Instantaneous Power Generated
        % Update RPS's instantaneous_power_generated based on radioisotope decay since BOL
        % Note: unlike solar panels, RPS output does not depend on Sun visibility, incidence
        % angle, or spacecraft attitude -- it decays monotonically with elapsed time since BOL.        

        function obj = func_update_RPS_instantaneous_power_generated(obj, mission)

            obj.elapsed_time = max(mission.true_time.date - obj.BOL_date, 0); % [sec]

            half_life_sec = obj.half_life * 365.25 * 86400; % [sec]

            obj.decay_fraction = 2^( -obj.elapsed_time / half_life_sec ); % [float] ∈ [0, 1]

            obj.maximum_power = obj.power_BOL * obj.decay_fraction; % [W]

            if obj.health == 1              

                obj.instantaneous_power_generated = obj.maximum_power; % [W]

            else
                % Unhealthy RPS
                
                obj.instantaneous_power_generated = 0; % [W]

            end

        end

    end
end
