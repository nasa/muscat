%% Class: True_SC_Onboard_Computer
% Onboard Computer class for spacecraft

classdef True_SC_Onboard_Computer < handle
    
    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_onboard_computer_selector % [string] : Onboard Computer mode
        % - 'generic' : func_update_true_SC_onboard_computer_generic
        % - 'mission specific' : func_update_true_SC_onboard_computer_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        instantaneous_power_consumed % [Watts] : Instantaneous power consumed

        instantaneous_data_rate_generated % [kbps] : Data rate, in kilo bits per sec (kbps)

        instantaneous_data_type = 0 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow
        
        processor_utilization % [%] : CPU usage (0-100%)
                
        mass % [kg] : Mass of this hardware, added to the SC by True_SC_Body (Optional, default = 0)

        location % [m] : Location in body frame B, where its mass is added to the SC (Optional, default = the SC center of
        % mass: then its mass is added to total_mass only, not to the COM or MI)

        %% [ ] Properties: Variables Computed Internally

        flag_location_at_COM % [Boolean] : 1 if init_data.location was not given (the hardware is taken to be at the SC
        % center of mass and location is set to the body location_COM at construction) #

        name % [string] 'Onboard Computer i'

        health % [integer] Health of computer
        % - 0. Switched off
        % - 1. Switched on, works nominally

        temperature % [deg C] : Temperature of computer

        flag_executive % [Boolean] Executive has told this computer to do its job

        data % Other useful data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_onboard_computer_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store
    end
    
    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Onboard_Computer(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'mode_true_SC_onboard_computer_selector')
                obj.mode_true_SC_onboard_computer_selector = init_data.mode_true_SC_onboard_computer_selector; % [string]
            else
                obj.mode_true_SC_onboard_computer_selector = 'generic';
            end

            if isfield(init_data, 'mode_selector_name')
                obj.mode_selector_name = init_data.mode_selector_name;
            else
                obj.mode_selector_name = strrep(mission.name, ' ', '_');
            end
            
            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['Onboard Computer ',num2str(i_HW)];
            end

            % Mass and location (optional; added to the SC by True_SC_Body)
            obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC);

            obj.health = 1;
            obj.temperature = 15; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]
            
            if isfield(init_data, 'processor_utilization')
                obj.processor_utilization = init_data.processor_utilization; % [%]
            else
                obj.processor_utilization = 10; % [%] default utilization
            end

            obj.flag_executive = 0;
           
            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end

            % Initialize Variables to store
            obj.store = [];
            obj.store.flag_executive = zeros(mission.storage.num_storage_steps, length(obj.flag_executive));
            obj.store.instantaneous_data_rate_generated = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_data_rate_generated)); % [kbps]
            obj.store.instantaneous_power_consumed = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_power_consumed)); % [W]
            obj.store.processor_utilization = zeros(mission.storage.num_storage_steps, 1); % [%]

            % Additional Mission-Specific Onboard Computer Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_onboard_computer_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_onboard_computer', obj.mode_selector_name, 'Onboard Computer');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_onboard_computer_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Onboard Computer constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_true_SC_onboard_computer_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end
        
        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_onboard_computer_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage_attitude,:) = obj.flag_executive; % [Boolean]

                if obj.flag_executive == 1
                    obj.store.instantaneous_data_rate_generated(mission.storage.k_storage,:) = obj.instantaneous_data_rate_generated; % [kbps]
                    obj.store.instantaneous_power_consumed(mission.storage.k_storage,:) = obj.instantaneous_power_consumed; % [W]
                    obj.store.processor_utilization(mission.storage.k_storage,:) = obj.processor_utilization; % [%]
                end

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_onboard_computer_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_onboard_computer_generic), or the mission-specific update
        % (func_update_true_SC_onboard_computer_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_onboard_computer(obj, mission, i_SC)

            switch obj.mode_true_SC_onboard_computer_selector

                case 'generic'
                    obj = func_update_true_SC_onboard_computer_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_onboard_computer_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_onboard_computer_store(obj, mission);

                otherwise
                    error('Onboard Computer mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Update Onboard Computer
        function obj = func_update_true_SC_onboard_computer_generic(obj, mission, i_SC)

            if (obj.flag_executive == 1) && (obj.health == 1)
                % Operate computer - constant power and data rate regardless of processor utilization
                
                % Update power consumed for spacecraft power budget
                func_update_instantaneous_power_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

                % Update data generated for spacecraft data handling
                func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            else
                % Computer is off or malfunctioning               
            end

            % Update Storage
            obj = func_update_true_SC_onboard_computer_store(obj, mission);

            % Do not reset flag_executive because computer is always on

        end

    end
end 