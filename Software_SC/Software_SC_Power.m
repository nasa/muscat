%% Class: Software_SC_Power
% Track the power status onboard the spacecraft

classdef Software_SC_Power < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        instantaneous_data_generated_per_sample % [kb] : Data generated per sample, in kilo bits (kb)

        instantaneous_data_type = 1 % 0 = Data rate, 1 = Data per sample
        % used to avoid calling isprop() every time
        % step to determine if using instantaneous_data_rate_generated or
        % instantaneous_data_generated_per_sample, which is slow

        mode_software_SC_power_selector % [string] : Different power modes
        % - 'generic' : mean_state_of_charge from the batteries (func_update_mean_SoC)
        % - 'mission specific' : func_update_sw_SC_power_<mode_selector_name>

        %% [ ] Properties: Variables Computed Internally

        name % [string] =  SC j for jth SC + SW Power

        flag_executive % [Boolean] Executive has told this sensor/actuator to do its job

        mean_state_of_charge % [percentage] : Mean SoC is defined by = 100× Sum (instantaneous_capacity) / Sum(maximum_capacity)

        data % Other useful data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_sw_SC_power_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store
    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = Software_SC_Power(init_data, mission, i_SC)

            obj.name = [mission.true_SC{i_SC}.true_SC_body.name, ' SW Power']; % [string]
            obj.flag_executive = 0;

            obj.instantaneous_data_generated_per_sample = init_data.instantaneous_data_generated_per_sample; % [kb]

            obj.mode_software_SC_power_selector = init_data.mode_software_SC_power_selector;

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

            % Update Mean SoC
            obj = func_update_mean_SoC(obj, mission, i_SC);

            % Initialize Variables to store
            obj.store = [];

            obj.store.flag_executive = zeros(mission.storage.num_storage_steps, length(obj.flag_executive));
            obj.store.mean_state_of_charge = zeros(mission.storage.num_storage_steps, length(obj.mean_state_of_charge));

            % Additional Mission-Specific Power Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_software_SC_power_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('sw_SC_power', obj.mode_selector_name, 'Power');

                    if flag_constructor_exists
                        func_name = ['func_sw_SC_power_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case 'generic'
                    % Do nothing!

                otherwise
                    disp('Additional Power constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_software_SC_power_store(obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variables

        function obj = func_update_software_SC_power_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage,:) = obj.flag_executive; % [Boolean]
                obj.store.mean_state_of_charge(mission.storage.k_storage,:) = obj.mean_state_of_charge; % [percentage]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_sw_SC_power_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Main Function

        function obj = func_main_software_SC_power(obj, mission, i_SC)

            if (obj.flag_executive == 1)

                switch obj.mode_software_SC_power_selector

                    case 'mission specific'
                        func_name = ['func_update_sw_SC_power_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission, i_SC);

                    case 'generic'
                        % Update Mean SoC
                        obj = func_update_mean_SoC(obj, mission, i_SC);
                    
                    otherwise
                        error('Power mode not defined!')
                end

                % Update Data Generated
                func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            end

            % Update Storage
            obj = func_update_software_SC_power_store(obj, mission);

            % Reset Variables
            obj.flag_executive = 0;

        end

        %% [ ] Methods: Update Mean SoC
        % Updates mean_state_of_charge 

        function obj = func_update_mean_SoC(obj, mission, i_SC)

            total_instantaneous_capacity = 0; % [Watts * hr]
            total_maximum_capacity = 0; % [Watts * hr]

            for i_batt = 1:1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_battery

                total_instantaneous_capacity = total_instantaneous_capacity + mission.true_SC{i_SC}.true_SC_battery{i_batt}.instantaneous_capacity; % [Watts * hr]
                total_maximum_capacity = total_maximum_capacity + mission.true_SC{i_SC}.true_SC_battery{i_batt}.maximum_capacity; % [Watts * hr]

            end

            obj.mean_state_of_charge = 100 * total_instantaneous_capacity / total_maximum_capacity; % [percentage]

        end





    end
end

