%% Class: Software_GS_Enterprise
% Tracks the status of the Ground Station Enterprise software (e.g. a ground team that generates commands for its SC).
% Created by the mission file when True_Ground_Station num_GS_enterprise > 0; called every main loop time step by main_v3,
% after all SC and the ground-station antennas, and before the ground station.

classdef Software_GS_Enterprise < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        name % [string] : Name of the enterprise (Optional, default = 'SW GS Enterprise i')

        mode_software_SC_enterprise_selector % [string] : Enterprise mode (init_data.mode_software_GS_enterprise_selector is also accepted)
        % - 'Generic' : does nothing
        % - 'mission specific' : func_software_GS_enterprise_<mode_selector_name>(obj, mission, i_HW), with optional
        %   func_software_GS_enterprise_constructor_<mode_selector_name>(obj, mission) and func_software_GS_enterprise_store_<mode_selector_name>(obj, mission)
        % - 'Blue' : same as 'mission specific' with mode_selector_name = 'blue' (kept for existing missions)
        % - 'Red' : same as 'mission specific' with mode_selector_name = 'red' (kept for existing missions)

        mode_selector_name % [string] : Suffix of the mission-specific functions (Optional, default = mission.name)

        data % [struct] : Other useful data (Optional, default = [])

        %% [ ] Properties: Variables Computed Internally

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_software_GS_enterprise_store_<mode_selector_name> exists #

        %% [ ] Properties: Storage Variables

        store % [struct] : Mission-specific stored variables #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: read init_data, set the mode and suffix, and call the mission-specific
        % constructor if it exists

        function obj = Software_GS_Enterprise(init_data, mission, i_HW)

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['SW GS Enterprise ',num2str(i_HW)];
            end

            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end

            if isfield(init_data, 'mode_software_SC_enterprise_selector')
                obj.mode_software_SC_enterprise_selector = init_data.mode_software_SC_enterprise_selector;
            elseif isfield(init_data, 'mode_software_GS_enterprise_selector')
                obj.mode_software_SC_enterprise_selector = init_data.mode_software_GS_enterprise_selector;
            else
                error('Enterprise Mode: init_data.mode_software_GS_enterprise_selector is required!')
            end

            % 'Blue' and 'Red' call the functions with the suffix 'blue' and 'red'
            switch obj.mode_software_SC_enterprise_selector
                case 'Generic'
                    obj.mode_selector_name = '';
                case 'mission specific'
                    if isfield(init_data, 'mode_selector_name')
                        obj.mode_selector_name = init_data.mode_selector_name;
                    else
                        obj.mode_selector_name = mission.name;
                    end
                case 'Blue'
                    obj.mode_selector_name = 'blue';
                case 'Red'
                    obj.mode_selector_name = 'red';
                otherwise
                    error('Enterprise Mode: Not defined!')
            end

            % Initialize Variables to store:
            obj.store = [];

            obj.flag_mission_specific_storage_variables_exists = false;

            if ~strcmp(obj.mode_software_SC_enterprise_selector, 'Generic')

                % Additional Mission-Specific Constructor
                func_name = ['func_software_GS_enterprise_constructor_', obj.mode_selector_name];
                if exist(func_name, 'file') == 2 || exist(func_name, 'builtin') == 5
                    disp('Additional Mission-Specific GS Enterprise constructor function exists!');
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                else
                    disp('Additional Mission-Specific GS Enterprise constructor function does NOT exist.');
                end

                % Additional Mission-Specific Storage Variables
                func_name = ['func_software_GS_enterprise_store_', obj.mode_selector_name];
                if exist(func_name, 'file') == 2 || exist(func_name, 'builtin') == 5
                    disp('Additional Mission-Specific GS Enterprise storage function exists!');
                    obj.flag_mission_specific_storage_variables_exists = true;
                else
                    disp('Additional Mission-Specific GS Enterprise storage function does NOT exist.');
                end

            end

        end

        %% [ ] Methods: Main
        % Update Software GS Enterprise. Called every main loop time step

        function obj = func_main_software_GS_enterprise(obj, mission, i_HW)

            if ~strcmp(obj.mode_software_SC_enterprise_selector, 'Generic')
                func_name = ['func_software_GS_enterprise_', obj.mode_selector_name];
                this_func_handle = str2func(func_name);
                obj = this_func_handle(obj, mission, i_HW);
            end

            % Update Storage
            obj = func_update_software_GS_enterprise_store(obj, mission);

        end


        %% [ ] Methods: Store
        % Update the store variable: calls the mission-specific store function, if it exists

        function obj = func_update_software_GS_enterprise_store(obj, mission)

            if (mission.storage.flag_store_this_time_step == 1) && obj.flag_mission_specific_storage_variables_exists
                func_name = ['func_software_GS_enterprise_store_', obj.mode_selector_name];
                this_func_handle = str2func(func_name);
                obj = this_func_handle(obj, mission);
            end

        end


    end
end
