%% Class: True_SC_Onboard_Memory
% Tracks the onboard Memory state

classdef True_SC_Onboard_Memory < handle
    
    %% Properties
    properties
        
        %% [ ] Properties: Initialized Variables

        mode_true_SC_onboard_memory_selector % [string] : Onboard Memory mode
        % - 'generic' : func_update_true_SC_onboard_memory_generic
        % - 'mission specific' : func_update_true_SC_onboard_memory_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        instantaneous_power_consumed % [Watts] : Instantaneous power consumed 

        instantaneous_data_rate_generated % [kbps] : Data rate generated during current time step, in kilo bits (kb) per sec

        instantaneous_data_type = 0 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow

        maximum_capacity % [kb] : Maximum data storage capacity of the Memeory

        mass % [kg] : Mass of this hardware, added to the SC by True_SC_Body (Optional, default = 0)

        location % [m] : Location in body frame B, where its mass is added to the SC (Optional, default = the SC center of
        % mass: then its mass is added to total_mass only, not to the COM or MI)

        %% [ ] Properties: Variables Computed Internally

        flag_location_at_COM % [Boolean] : 1 if init_data.location was not given (the hardware is taken to be at the SC
        % center of mass and location is set to the body location_COM at construction) #

        name % [string] 'Memory i'

        health % [integer] Health of sensor/actuator
        % - 0. Switched off
        % - 1. Switched on, works nominally

        temperature % [deg C] : Temperature of sensor/actuator

        instantaneous_capacity % [kb] : Instantaneous capacity of Memeory

        state_of_data_storage % [percentage] : SoDS is defined by = 100× instantaneous_capacity / maximum_capacity

        data % Other useful data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_onboard_memory_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store


    end
    
    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Onboard_Memory(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'mode_true_SC_onboard_memory_selector')
                obj.mode_true_SC_onboard_memory_selector = init_data.mode_true_SC_onboard_memory_selector; % [string]
            else
                obj.mode_true_SC_onboard_memory_selector = 'generic';
            end

            if isfield(init_data, 'mode_selector_name')
                obj.mode_selector_name = init_data.mode_selector_name;
            else
                obj.mode_selector_name = strrep(mission.name, ' ', '_');
            end

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['Memory ',num2str(i_HW)]; 
            end

            % Mass and location (optional; added to the SC by True_SC_Body)
            obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC);
            
            obj.health = 1;
            obj.temperature = 10; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]

            obj.maximum_capacity = init_data.maximum_capacity; % [kb]
            obj.instantaneous_capacity = 0; % [kb]
            obj.state_of_data_storage = 100*obj.instantaneous_capacity/obj.maximum_capacity; % [percentage]

            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end

            % Initialize Variables to store: instantaneous_capacity state_of_charge
            obj.store = [];

            obj.store.instantaneous_capacity = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_capacity));
            obj.store.state_of_data_storage = zeros(mission.storage.num_storage_steps, length(obj.state_of_data_storage));
            obj.store.maximum_capacity = obj.maximum_capacity; % [kb]

            % Additional Mission-Specific Onboard Memory Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_onboard_memory_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_onboard_memory', obj.mode_selector_name, 'Onboard Memory');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_onboard_memory_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Onboard Memory constructor mode not defined!')
            end

            obj = func_update_true_SC_onboard_memory_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_onboard_memory_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.instantaneous_capacity(mission.storage.k_storage,:) = obj.instantaneous_capacity; % [kb]
                obj.store.state_of_data_storage(mission.storage.k_storage,:) = obj.state_of_data_storage; % [percentage]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_onboard_memory_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_onboard_memory_generic), or the mission-specific update
        % (func_update_true_SC_onboard_memory_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_onboard_memory(obj, mission, i_SC)

            switch obj.mode_true_SC_onboard_memory_selector

                case 'generic'
                    obj = func_update_true_SC_onboard_memory_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_onboard_memory_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_onboard_memory_store(obj, mission);

                otherwise
                    error('Onboard Memory mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Update Memory SoDS
        function obj = func_update_true_SC_onboard_memory_generic(obj, mission, i_SC)

            %             if obj.instantaneous_capacity <= 0
            %                 obj.instantaneous_capacity = 1e-3; % [kb]
            %             end

            obj.state_of_data_storage = 100*obj.instantaneous_capacity/obj.maximum_capacity; % [percentage]

            obj = func_update_true_SC_onboard_memory_store(obj, mission);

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

            % Check Memory is Non-negative
            if obj.instantaneous_capacity < 0
                error('Data in memory is negative!')
            end

        end

        
    end
end

