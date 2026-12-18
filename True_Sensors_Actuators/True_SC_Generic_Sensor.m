%% Class: True_SC_Generic_Sensor
% Generic Sensor class

classdef True_SC_Generic_Sensor < handle
    
    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_generic_sensor_selector % [string] : Generic Sensor mode
        % - 'generic' : func_update_true_SC_generic_sensor_generic
        % - 'mission specific' : func_update_true_SC_generic_sensor_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        instantaneous_power_consumed % [Watts] : Instantaneous power consumed

        instantaneous_data_rate_generated % [kbps] : Data rate, in kilo bits per sec (kbps)

        instantaneous_data_type = 0 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow
                
        mass % [kg] : Mass of this hardware, added to the SC by True_SC_Body (Optional, default = 0)

        location % [m] : Location in body frame B, where its mass is added to the SC (Optional, default = the SC center of
        % mass: then its mass is added to total_mass only, not to the COM or MI)

        %% [ ] Properties: Variables Computed Internally

        flag_location_at_COM % [Boolean] : 1 if init_data.location was not given (the hardware is taken to be at the SC
        % center of mass and location is set to the body location_COM at construction) #

        name % [string] 'Generic Sensor i'

        health % [integer] Health of sensor/actuator
        % - 0. Switched off
        % - 1. Switched on, works nominally

        temperature % [deg C] : Temperature of sensor/actuator

        flag_executive % [Boolean] Executive has told this sensor/actuator to do its job

        data % Other useful data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_generic_sensor_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store
    end
    
    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Generic_Sensor(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'mode_true_SC_generic_sensor_selector')
                obj.mode_true_SC_generic_sensor_selector = init_data.mode_true_SC_generic_sensor_selector; % [string]
            else
                obj.mode_true_SC_generic_sensor_selector = 'generic';
            end

            if isfield(init_data, 'mode_selector_name')
                obj.mode_selector_name = init_data.mode_selector_name;
            else
                obj.mode_selector_name = strrep(mission.name, ' ', '_');
            end
            
            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['Generic Sensor ',num2str(i_HW)];
            end

            % Mass and location (optional; added to the SC by True_SC_Body)
            obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC);

            obj.health = 1;
            obj.temperature = 10; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]

            obj.flag_executive = 0;
           
            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end

            % Initialize Variables to store: measurement_vector
            obj.store = [];
            obj.store.flag_executive = zeros(mission.storage.num_storage_steps, length(obj.flag_executive));
            obj.store.instantaneous_data_rate_generated = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_data_rate_generated)); % [kbps]
            obj.store.instantaneous_power_consumed = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_power_consumed)); % [W]

            % Additional Mission-Specific Generic Sensor Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_generic_sensor_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_generic_sensor', obj.mode_selector_name, 'Generic Sensor');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_generic_sensor_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Generic Sensor constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_true_SC_generic_sensor_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end
        
        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_generic_sensor_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage,:) = obj.flag_executive; % [Boolean]

                if obj.flag_executive == 1
                    obj.store.instantaneous_data_rate_generated(mission.storage.k_storage,:) = obj.instantaneous_data_rate_generated; % [kbps]
                    obj.store.instantaneous_power_consumed(mission.storage.k_storage,:) = obj.instantaneous_power_consumed; % [W]
                end

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_generic_sensor_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_generic_sensor_generic), or the mission-specific update
        % (func_update_true_SC_generic_sensor_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_generic_sensor(obj, mission, i_SC)

            switch obj.mode_true_SC_generic_sensor_selector

                case 'generic'
                    obj = func_update_true_SC_generic_sensor_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_generic_sensor_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_generic_sensor_store(obj, mission);

                otherwise
                    error('Generic Sensor mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Update Generic Sensor
        function obj = func_update_true_SC_generic_sensor_generic(obj, mission, i_SC)

            if (obj.flag_executive == 1) && (obj.health == 1)
                % Take measurement

                if isfield(obj.data, 'instantaneous_power_consumed_per_SC_mode')
                    obj.instantaneous_power_consumed = obj.data.instantaneous_power_consumed_per_SC_mode(mission.true_SC{i_SC}.software_SC_executive.this_sc_mode_value); % [W]

                    % Update power value for Slew only
                    if (mission.true_SC{i_SC}.software_SC_executive.flag_slew_sc_mode_exists == 1) && (mission.true_SC{i_SC}.software_SC_control_attitude.flag_slew == 1)
                        obj.instantaneous_power_consumed = obj.data.instantaneous_power_consumed_per_SC_mode( func_find_this_sc_mode_value(mission.true_SC{i_SC}.software_SC_executive, 'Slew') ); % [W]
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
            obj = func_update_true_SC_generic_sensor_store(obj, mission);

            % Reset Variables
            obj.flag_executive = 0;

        end

    end
end

