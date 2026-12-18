%% Class: Software_SC_Communication
% Tracks the Communication Links of the Spacecraft

classdef Software_SC_Communication  < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        instantaneous_data_generated_per_sample % [kb] : Data generated per sample, in kilo bits (kb)

        instantaneous_data_type = 1 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow

        mode_software_SC_communication_selector % [string] : Communication mode
        % - 'generic' : func_update_sw_SC_communication_generic (downlink in mode 'Telecom' to executive.data.Telecom_GS_index)
        % - 'mission specific' : func_update_sw_SC_communication_<mode_selector_name>

        attitude_error_threshold % [rad]

        %% [ ] Properties: Variables Computed Internally

        name % [string] =  SC j for jth SC + SW Communication

        flag_executive % [Boolean] Executive has told this sensor/actuator to do its job

        this_attitude_error % [rad] current attitude error

        data % Other useful data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_sw_SC_communication_store_<mode_selector_name> exists ('mission specific' mode only) #

        last_communication_time % [sec]
        wait_time_comm_dte  % [sec] time to wait for communicating info to earth

        %% [ ] Properties: Storage Variables

        store

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = Software_SC_Communication(init_data, mission, i_SC)
            
            obj.name = [mission.true_SC{i_SC}.true_SC_body.name, ' SW Communication']; % [string]
            obj.flag_executive = 0;

            obj.instantaneous_data_generated_per_sample = init_data.instantaneous_data_generated_per_sample; % [kb]
            obj.mode_software_SC_communication_selector = init_data.mode_software_SC_communication_selector; % [string]
            if ~any(strcmp(obj.mode_software_SC_communication_selector, {'mission specific', 'generic'}))
                error('Communication mode ''%s'' not defined! Use ''mission specific'' (with mode_selector_name) or ''generic''.', obj.mode_software_SC_communication_selector)
            end

            obj.attitude_error_threshold = deg2rad(init_data.attitude_error_threshold_deg); % [rad]

            obj.this_attitude_error = inf;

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

            % Initialize communication time tracker
            if isfield(init_data, 'last_communication_time')
                obj.last_communication_time = init_data.last_communication_time;
            else
                obj.last_communication_time = 0; % Start at 0 so first check will attempt communication
            end
            
            % Initialize wait time for DTE communications if provided
            if isfield(init_data, 'wait_time_comm_dte')
                obj.wait_time_comm_dte = init_data.wait_time_comm_dte;
            else
                obj.wait_time_comm_dte = 3600; % Default to 1 hour (3600 seconds)
            end

            % Initialize Variables to store
            obj.store = [];

            obj.data.transmission_complete = false;


            obj.store.flag_executive = zeros(mission.storage.num_storage_steps, length(obj.flag_executive));
            obj.store.this_attitude_error = zeros(mission.storage.num_storage_steps, length(obj.this_attitude_error));

            % Additional Mission-Specific Communication Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_software_SC_communication_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('sw_SC_communication', obj.mode_selector_name, 'Communication');

                    if flag_constructor_exists
                        func_name = ['func_sw_SC_communication_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case 'generic'
                    % Do nothing!

                otherwise
                    disp('Additional Communication constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_software_SC_communication_store(obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variables

        function obj = func_update_software_SC_communication_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage,:) = obj.flag_executive; % [Boolean]
                obj.store.this_attitude_error(mission.storage.k_storage,:) = obj.this_attitude_error; % [rad]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_sw_SC_communication_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Main Function

        function obj = func_main_software_SC_communication(obj, mission, i_SC)

            if (obj.flag_executive == 1)

                switch obj.mode_software_SC_communication_selector

                    case 'mission specific'
                        func_name = ['func_update_sw_SC_communication_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission, i_SC);

                    case 'generic'
                        obj = func_update_sw_SC_communication_generic(obj, mission, i_SC);

                    otherwise
                        error('Communication mode not defined!')
                end

                % Update Data Generated
                func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            end

            % Update Storage
            obj = func_update_software_SC_communication_store(obj, mission);

            % Reset Variables
            obj.flag_executive = 0;
            obj.this_attitude_error = inf;

        end

        

    end
end

