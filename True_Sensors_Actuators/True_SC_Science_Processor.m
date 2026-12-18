%% Class: True_SC_Science_Processor
% Tracks the Science Processor

classdef True_SC_Science_Processor < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        instantaneous_power_consumed % [Watts] : Instantaneous power consumed

        instantaneous_data_rate_generated % [kbps] : Data rate, in kilo bits per sec (kbps)

        instantaneous_data_type = 0 % 0 = Data rate, 1 = Data per sample
        % used to avoid calling isprop() every time
        % step to determine if using instantaneous_data_rate_generated or
        % instantaneous_data_generated_per_sample, which is slow

        instantaneous_data_removed_per_sample % [kb] : Data in kilo bits (kb)

        mode_true_SC_science_processor_selector % [string] : Select which Mode to run
        % - 'generic' : report instantaneous_power_consumed, the data generated (instantaneous_data_rate_generated) and
        %   the data removed (instantaneous_data_removed_per_sample) to True_SC_Power and True_SC_Data_Handling, when
        %   commanded (flag_executive) and switched on
        % - 'mission specific' : func_update_true_SC_science_processor_<mode_selector_name> (which must report the power
        %   and data itself)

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

        data % Other useful mission specific data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_science_processor_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store
    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Science_Processor(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['Science Processor ',num2str(i_HW)];
            end

            % Mass and location (optional; added to the SC by True_SC_Body)
            obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC);

            obj.health = 1;
            obj.temperature = 10; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]
            obj.instantaneous_data_removed_per_sample = init_data.instantaneous_data_removed_per_sample; % [kb]
            obj.mode_true_SC_science_processor_selector = init_data.mode_true_SC_science_processor_selector; % [string]

            obj.flag_executive = 0;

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

            % Initialize Variables to store: measurement_vector
            obj.store = [];
            obj.store.flag_executive = zeros(mission.storage.num_storage_steps, length(obj.flag_executive));
            obj.store.instantaneous_data_rate_generated = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_data_rate_generated)); % [kbps]
            obj.store.instantaneous_data_removed_per_sample = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_data_removed_per_sample)); % [kb]
            obj.store.instantaneous_power_consumed = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_power_consumed)); % [W]


            % Additional Mission-Specific Science Processor Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_science_processor_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_science_processor', obj.mode_selector_name, 'Science Processor');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_science_processor_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Science Processor constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_true_SC_science_processor_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);
            func_initialize_list_HW_data_removed(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_science_processor_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage,:) = obj.flag_executive; % [Boolean]

                if obj.flag_executive == 1
                    obj.store.instantaneous_data_rate_generated(mission.storage.k_storage,:) = obj.instantaneous_data_rate_generated; % [kbps]
                    obj.store.instantaneous_data_removed_per_sample(mission.storage.k_storage,:) = obj.instantaneous_data_removed_per_sample; % [kb]
                    obj.store.instantaneous_power_consumed(mission.storage.k_storage,:) = obj.instantaneous_power_consumed; % [W]
                    
                    % Additional Mission-Specific Storage Variables
                    if obj.flag_mission_specific_storage_variables_exists
                        func_name = ['func_update_true_SC_science_processor_store_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission);
                    end

                end
            end

        end

        %% [ ] Methods: Main
        % When commanded (flag_executive) and switched on: set the power of the SC mode (if given), then report the power
        % and data ('generic') or run the mission-specific update; store and reset flag_executive. Called every main step

        function obj = func_main_true_SC_science_processor(obj, mission, i_SC, i_HW)

            if (obj.flag_executive == 1) && (obj.health == 1)
                % Take measurement

                if isfield(obj.data, 'instantaneous_power_consumed_per_SC_mode')
                    obj.instantaneous_power_consumed = obj.data.instantaneous_power_consumed_per_SC_mode(mission.true_SC{i_SC}.software_SC_executive.this_sc_mode_value); % [W]
                end

                switch obj.mode_true_SC_science_processor_selector

                    case 'mission specific'
                        func_name = ['func_update_true_SC_science_processor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission, i_SC, i_HW);

                    case 'generic'
                        % Update Power Consumed
                        func_update_instantaneous_power_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

                        % Update Data Generated and Removed
                        func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);
                        func_update_instantaneous_data_removed(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

                    otherwise
                        error('Science Processor mode not defined!')

                end

            end

            % In 'mission specific' mode the power and data are reported by the mission function

            % Update Storage
            obj = func_update_true_SC_science_processor_store(obj, mission);

            % Reset Variables
            obj.flag_executive = 0;

        end

    end
end


