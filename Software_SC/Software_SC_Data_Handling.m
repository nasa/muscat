%% Class: Software_SC_Data_Handling
% Track the data_handling status onboard the spacecraft

classdef Software_SC_Data_Handling < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        instantaneous_data_generated_per_sample % [kb] : Data generated per sample, in kilo bits (kb)

        instantaneous_data_type = 1 % 0 = Data rate, 1 = Data per sample
        % used to avoid calling isprop() every time
        % step to determine if using instantaneous_data_rate_generated or
        % instantaneous_data_generated_per_sample, which is slow

        mode_software_SC_data_handling_selector % [string] : Different Data Handling modes
        % - 'generic' : mean_state_of_data_storage and total_data_storage from the onboard memories (func_update_mean_SoDS)
        % - 'mission specific' : func_update_sw_SC_data_handling_<mode_selector_name>

        %% [ ] Properties: Variables Computed Internally

        name % [string] =  SC j for jth SC + SW Data Handling

        flag_executive % [Boolean] Executive has told this sensor/actuator to do its job

        total_data_storage % [kb] : Total data in all memories

        mean_state_of_data_storage % [percentage] : SoDS is defined by = 100× Sum (instantaneous_capacity) / Sum (maximum_capacity)

        data % Other useful data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_sw_SC_data_handling_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = Software_SC_Data_Handling(init_data, mission, i_SC)

            obj.name = [mission.true_SC{i_SC}.true_SC_body.name, ' SW Data Handling']; % [string]
            obj.flag_executive = 0;

            obj.instantaneous_data_generated_per_sample = init_data.instantaneous_data_generated_per_sample; % [kb]

            if isfield(init_data, 'mode_software_SC_data_handling_selector')
                obj.mode_software_SC_data_handling_selector = init_data.mode_software_SC_data_handling_selector;
            else
                obj.mode_software_SC_data_handling_selector = 'generic';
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

            % Initialize
            obj.mean_state_of_data_storage = 0;
            obj.total_data_storage = 0; % [kb]

            % Initialize Variables to store
            obj.store = [];

            obj.store.flag_executive = zeros(mission.storage.num_storage_steps, length(obj.flag_executive));
            obj.store.mean_state_of_data_storage = zeros(mission.storage.num_storage_steps, length(obj.mean_state_of_data_storage));
            obj.store.total_data_storage = zeros(mission.storage.num_storage_steps, length(obj.total_data_storage));

            % Additional Mission-Specific Data Handling Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_software_SC_data_handling_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('sw_SC_data_handling', obj.mode_selector_name, 'Data Handling');

                    if flag_constructor_exists
                        func_name = ['func_sw_SC_data_handling_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case 'generic'
                    % Do nothing!

                otherwise
                    disp('Additional Data Handling constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_software_SC_data_handling_store(obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variables

        function obj = func_update_software_SC_data_handling_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage,:) = obj.flag_executive; % [Boolean]
                obj.store.mean_state_of_data_storage(mission.storage.k_storage,:) = obj.mean_state_of_data_storage; % [percentage]
                obj.store.total_data_storage(mission.storage.k_storage,:) = obj.total_data_storage; % [kb]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_sw_SC_data_handling_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Main Function

        function obj = func_main_software_SC_data_handling(obj, mission, i_SC)


            switch obj.mode_software_SC_data_handling_selector

                case 'mission specific'
                        func_name = ['func_update_sw_SC_data_handling_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission, i_SC);

                case 'generic'
                    % Update Mean SoDS
                    obj = func_update_mean_SoDS(obj, mission, i_SC);

                otherwise
                    error('Data Handling mode not defined!')
            end

            % Update Data Generated
            func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            % Update Storage
            obj = func_update_software_SC_data_handling_store(obj, mission);

            % Reset Variables
            obj.flag_executive = 0;

        end

        %% [ ] Methods: Update Mean SoDS
        % Updates mean_state_of_data_storage

        function obj = func_update_mean_SoDS(obj, mission, i_SC)

            total_instantaneous_capacity = 0; % [kb]
            total_maximum_capacity = 0; % [kb]

            for i_memory = 1:1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_onboard_memory

                total_instantaneous_capacity = total_instantaneous_capacity + mission.true_SC{i_SC}.true_SC_onboard_memory{i_memory}.instantaneous_capacity; % [kb]
                total_maximum_capacity = total_maximum_capacity + mission.true_SC{i_SC}.true_SC_onboard_memory{i_memory}.maximum_capacity; % [kb]

            end

            obj.mean_state_of_data_storage = 100 * total_instantaneous_capacity / total_maximum_capacity; % [percentage]

            obj.total_data_storage = total_instantaneous_capacity; % [kb]

        end


    end
end

