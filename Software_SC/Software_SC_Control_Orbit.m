%% Class: Software_SC_Control_Orbit
% Onboard orbit control of one spacecraft: a dispatcher that calls the mission-specific orbit-control functions (maneuver
% design, targeting, thruster commands), which live in the mission folder. The class itself holds the executive flag, a
% free-form data struct for the mission functions, the desired and executed Delta-V, and the store; it plans no maneuvers.
% Called by the mission executives (flag_executive). The thrusters (True_SC_Chemical_Thruster, True_SC_EP_Thruster) add
% what they deliver to total_DeltaV_executed, and the mission-specific functions set desired_control_DeltaV.
% Modes: 'mission specific' (call func_update_sw_SC_control_orbit_<mode_selector_name>) or 'Inactive' (do nothing).

classdef Software_SC_Control_Orbit < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_software_SC_control_orbit_selector % [string] : How the orbit is controlled, from init_data.mode_software_SC_control_orbit_selector
        % - 'mission specific' : Use the func_*sw_SC_control_orbit_*<mode_selector_name> functions of the mission
        % - 'Inactive' : No orbit control

        max_time_before_control % [sec] : Time between two orbit control checks, read by the mission executive, from init_data.max_time_before_control (Optional, default = 0)

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        data % [struct] : Mission-specific values, from init_data.data (Optional, default = []); the mission-specific constructor adds its own fields (e.g. DART: last_time_control, desired_DeltaV_needs_to_be_executed)

        %% [ ] Properties: Variables Computed Internally

        name % [string] : Name of this software, '<SC name> SW Control Orbit' #

        desired_control_DeltaV % [m/s] : Delta-V that the mission-specific functions want the thrusters to deliver, in J2000, 3 x 1; set by the mission-specific functions, read by the chemical thruster #

        total_DeltaV_executed % [m/s] : Delta-V delivered so far by the chemical and EP thrusters, in J2000, 3 x 1; added to by the thrusters each time they fire, reset by the mission-specific functions #

        flag_executive % [Boolean] : Executive has told this software to run the mission-specific update function in this time step; reset to 0 after every time step #

        instantaneous_data_generated_per_sample % [kb] : Data generated per sample, in kilo bits #

        instantaneous_data_type = 1 % [integer] : 0 = data rate, 1 = data per sample. Used by True_SC_Data_Handling to avoid calling isprop() every time step, which is slow #

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_sw_SC_control_orbit_store_<mode_selector_name> exists ('mission specific' mode only); checked once in the constructor #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored flag_executive, desired_control_DeltaV (one row of 3 per storage step) and total_DeltaV_executed (one row of 3 per storage step), plus any mission-specific variables #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: read init_data, call the mission-specific constructor function if it exists,
        % check once whether the mission-specific storage function exists, initialize the store, and register
        % with the SC data handling
        function obj = Software_SC_Control_Orbit(init_data, mission, i_SC)

            obj.name = [mission.true_SC{i_SC}.true_SC_body.name, ' SW Control Orbit']; % [string]

            obj.mode_software_SC_control_orbit_selector = init_data.mode_software_SC_control_orbit_selector;

            if isfield(init_data, 'max_time_before_control')
                obj.max_time_before_control = init_data.max_time_before_control;
            else
                obj.max_time_before_control = 0; % [sec]
            end

            obj.flag_executive = 0;

            obj.desired_control_DeltaV = zeros(3, 1); % [m/s]
            obj.total_DeltaV_executed = zeros(3, 1); % [m/s]

            obj.instantaneous_data_generated_per_sample = 0; % [kb]

            % Initialize generic data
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

            % Initialize Storage Variables
            obj.store = [];
            obj.store.flag_executive = zeros(mission.storage.num_storage_steps,length(obj.flag_executive));
            obj.store.desired_control_DeltaV = zeros(mission.storage.num_storage_steps, length(obj.desired_control_DeltaV));
            obj.store.total_DeltaV_executed = zeros(mission.storage.num_storage_steps, length(obj.total_DeltaV_executed));

            % Additional Mission-Specific Control Orbit Variables, and check once which mission-specific functions exist
            % (exist() searches the MATLAB path, which is slow, and much slower if a folder on the path has been removed)
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_software_SC_control_orbit_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = ...
                        func_check_mission_specific_functions('sw_SC_control_orbit', obj.mode_selector_name, 'Control Orbit');

                    if flag_constructor_exists
                        func_name = ['func_sw_SC_control_orbit_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case 'Inactive'
                    % Do nothing!

                otherwise
                    disp('Additional Control Orbit constructor mode not defined!')
            end

            % Update Storage
            obj.func_update_software_SC_control_orbit_store(mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);
        end

        %% [ ] Methods: Store
        % Store flag_executive at the current storage index, and call the mission-specific storage function if it exists.
        % Called every main loop time step; stores only in the storage time steps
        function obj = func_update_software_SC_control_orbit_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage,:) = obj.flag_executive;
                obj.store.desired_control_DeltaV(mission.storage.k_storage,:) = obj.desired_control_DeltaV'; % [m/s]
                obj.store.total_DeltaV_executed(mission.storage.k_storage,:) = obj.total_DeltaV_executed'; % [m/s]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_sw_SC_control_orbit_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Run the mission-specific update function if the executive set flag_executive ('Inactive' does nothing) and update
        % the data generated; then update the store and reset flag_executive. Called every main loop time step. Code that
        % must run every time step goes in the mission-specific update function, with the executive setting flag_executive = 1
        % every time step
        function func_main_software_SC_control_orbit(obj, mission, i_SC)

            if (obj.flag_executive == 1)

                switch obj.mode_software_SC_control_orbit_selector

                    case 'mission specific'
                        func_name = ['func_update_sw_SC_control_orbit_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission, i_SC);

                    case 'Inactive'
                        % Do nothing!

                    otherwise
                        error('Orbit Control mode not defined!')
                end

                % Update Data Generated
                func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            end

            % Update Storage
            obj.func_update_software_SC_control_orbit_store(mission);

            % Reset Variables
            obj.flag_executive = 0;

        end

    end
end
