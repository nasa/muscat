%% Class: Software_SC_Estimate_Orbit
% Onboard orbit knowledge of one spacecraft: estimated position and velocity of the spacecraft (absolute and relative to
% its target) and of the target, with their uncertainties. Read by the mission executives, pointing, communication and
% maneuver-planning functions; registers its data volume with True_SC_Data_Handling.
% The estimate is updated only in time steps where the executive sets flag_executive = 1; in other time steps it keeps
% its last value (it is not propagated), so the executive should set the flag every time step if guidance, pointing or
% communication read the estimate.
% The built-in modes copy the true state; only the reported uncertainty differs. No built-in flight software reads the
% uncertainty. Mission-specific modes can add errors (e.g. IBEAM adds MONTE knowledge errors).

classdef Software_SC_Estimate_Orbit < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_software_SC_estimate_orbit_selector % [string] : How the orbit estimate is computed, from init_data.mode_software_SC_estimate_orbit_selector
        % - 'Truth' : Use True values, zero uncertainty
        % - 'TruthWithErrorGrowth' : Use True values; the reported uncertainty grows while no camera sees the target
        % - 'mission specific' : Use func_update_sw_SC_estimate_orbit_<mode_selector_name>

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        compute_wait_time % [sec] : Not used yet, from init_data.compute_wait_time (Optional, default = 0)

        data % [struct] : Mode inputs and mode data, from init_data.data (Optional, default = [])
        % 'TruthWithErrorGrowth' needs these fields in init_data.data (no defaults, there is no generally valid value):
        % - position_uncertainty_visible [km] : sigma_p0, per-axis position uncertainty while the target is visible
        % - velocity_uncertainty_visible [km/sec] : sigma_v0, per-axis velocity uncertainty while the target is visible
        % - unmodeled_acceleration [km/sec^2] : a, per-axis bound on the unmodeled acceleration
        % and these optional fields:
        % - target_uncertainty_scale : fraction of the growth applied to the target's own state (Optional, default = 0.5)
        % - initial_time_since_target_visible [sec] : time since the target was last seen, at the start (Optional, default = 3600)
        % It also keeps last_target_visible_time [sec] : time when a camera last saw the target

        %% [ ] Properties: Variables Computed Internally

        name % [string] : Name of this software, '<SC name> SW Estimate Orbit' #

        flag_executive % [Boolean] : Executive has told this software to update the estimate; if 0, the estimate keeps its last value #

        instantaneous_data_generated_per_sample % [kb] : Data generated per sample, in kilo bits #

        instantaneous_data_type = 1 % [integer] : 0 = data rate, 1 = data per sample. Used by True_SC_Data_Handling to avoid calling isprop() every time step, which is slow #

        compute_time % [sec] : SC time when this estimate was computed #

        position % [km] : Estimated position of SC in inertial frame I (Sun-centered J2000) #

        position_uncertainty % [km] : Per-axis uncertainty of position, 1 x 3 #

        velocity % [km/sec] : Estimated velocity of SC in inertial frame I (Sun-centered J2000) #

        velocity_uncertainty % [km/sec] : Per-axis uncertainty of velocity, 1 x 3 #

        name_relative_target % [string] : Name of the target relative to which position_relative_target and velocity_relative_target are specified #

        index_relative_target % [integer] : Index in mission.true_target of the target relative to which position_relative_target and velocity_relative_target are specified #

        position_relative_target % [km] : Estimated position of SC relative to the target-centered J2000 inertial frame #

        position_relative_target_uncertainty % [km] : Per-axis uncertainty of position_relative_target, 1 x 3 #

        velocity_relative_target % [km/sec] : Estimated velocity of SC relative to the target-centered J2000 inertial frame #

        velocity_relative_target_uncertainty % [km/sec] : Per-axis uncertainty of velocity_relative_target, 1 x 3 #

        position_target % [km] : Estimated position of the target in the Sun-centered J2000 frame #

        position_target_uncertainty % [km] : Per-axis uncertainty of position_target, 1 x 3 #

        velocity_target % [km/sec] : Estimated velocity of the target in the Sun-centered J2000 frame #

        velocity_target_uncertainty % [km/sec] : Per-axis uncertainty of velocity_target, 1 x 3 #

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_sw_SC_estimate_orbit_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored position, velocity, position_relative_target, velocity_relative_target, position_target and velocity_target with their uncertainties, one row per storage step, plus any mission-specific variables #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: read init_data, set the target to follow, copy the true state, set up the
        % error-growth inputs ('TruthWithErrorGrowth' only), allocate the store, call the mission-specific constructor
        % function if it exists, and register with the SC data handling
        function obj = Software_SC_Estimate_Orbit(init_data, mission, i_SC)

            obj.name = [mission.true_SC{i_SC}.true_SC_body.name, ' SW Estimate Orbit']; % [string]
            obj.flag_executive = 1;

            obj.instantaneous_data_generated_per_sample = 0; % [kb]
            obj.mode_software_SC_estimate_orbit_selector = init_data.mode_software_SC_estimate_orbit_selector; % [string]

            obj.name_relative_target = mission.true_SC{i_SC}.true_SC_orbit_propagation.name_relative_target; % [string]
            obj.index_relative_target = mission.true_SC{i_SC}.true_SC_orbit_propagation.index_relative_target; % [integer]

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

            if isfield(init_data, 'compute_wait_time')
                obj.compute_wait_time = init_data.compute_wait_time; % [sec]
            else
                obj.compute_wait_time = 0; % [sec]
            end

            obj.compute_time = -inf; % [sec]

            obj = func_update_sw_SC_estimate_orbit_Truth(obj, mission, i_SC);

            % Initialize data fields for error growth mode
            if strcmp(obj.mode_software_SC_estimate_orbit_selector, 'TruthWithErrorGrowth')

                for this_field = {'position_uncertainty_visible', 'velocity_uncertainty_visible', 'unmodeled_acceleration'}
                    if ~isfield(obj.data, this_field{1})
                        error(['TruthWithErrorGrowth needs init_data.data.', this_field{1}, ' (see Software_SC_Estimate_Orbit.m)'])
                    end
                end
                if ~isfield(obj.data, 'target_uncertainty_scale')
                    obj.data.target_uncertainty_scale = 0.5; % Target's own state known better than the SC state
                end
                if ~isfield(obj.data, 'initial_time_since_target_visible')
                    obj.data.initial_time_since_target_visible = 3600; % [sec]
                end

                obj.data.last_target_visible_time = obj.compute_time - obj.data.initial_time_since_target_visible; % [sec]

                disp(['TruthWithErrorGrowth: sigma_p0 = ', num2str(obj.data.position_uncertainty_visible), ' km, sigma_v0 = ', ...
                    num2str(obj.data.velocity_uncertainty_visible), ' km/sec, unmodeled acceleration = ', num2str(obj.data.unmodeled_acceleration), ...
                    ' km/sec^2, target uncertainty scale = ', num2str(obj.data.target_uncertainty_scale), ', initial time since target visible = ', ...
                    num2str(obj.data.initial_time_since_target_visible), ' sec'])

                if mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_camera == 0
                    warning('TruthWithErrorGrowth: this SC has no camera, so the orbit uncertainty grows for the whole simulation.')
                end

                obj = func_update_sw_SC_estimate_orbit_TruthWithErrorGrowth(obj, mission, i_SC);
            end

            % Initialize Variables to store: position velocity of SC and Target
            obj.store = [];

            obj.store.position = zeros(mission.storage.num_storage_steps, length(obj.position));
            obj.store.position_uncertainty = zeros(mission.storage.num_storage_steps, length(obj.position_uncertainty));

            obj.store.velocity = zeros(mission.storage.num_storage_steps, length(obj.velocity));
            obj.store.velocity_uncertainty = zeros(mission.storage.num_storage_steps, length(obj.velocity_uncertainty));

            obj.store.position_relative_target = zeros(mission.storage.num_storage_steps, length(obj.position));
            obj.store.position_relative_target_uncertainty = zeros(mission.storage.num_storage_steps, length(obj.position_relative_target_uncertainty));

            obj.store.velocity_relative_target = zeros(mission.storage.num_storage_steps, length(obj.velocity));
            obj.store.velocity_relative_target_uncertainty = zeros(mission.storage.num_storage_steps, length(obj.velocity_relative_target_uncertainty));

            obj.store.position_target = zeros(mission.storage.num_storage_steps, length(obj.position_target));
            obj.store.position_target_uncertainty = zeros(mission.storage.num_storage_steps, length(obj.position_target_uncertainty));

            obj.store.velocity_target = zeros(mission.storage.num_storage_steps, length(obj.velocity_target));
            obj.store.velocity_target_uncertainty = zeros(mission.storage.num_storage_steps, length(obj.velocity_target_uncertainty));

            % Additional Mission-Specific Estimate Orbit Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_software_SC_estimate_orbit_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('sw_SC_estimate_orbit', obj.mode_selector_name, 'Estimate Orbit');

                    if flag_constructor_exists
                        func_name = ['func_sw_SC_estimate_orbit_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case {'Truth', 'TruthWithErrorGrowth'}
                    % Do nothing!

                otherwise
                    disp('Additional Estimate Orbit constructor mode not defined!')
            end

            % Update Storage
            obj = func_update_software_SC_estimate_orbit_store(obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Copy the current estimate and uncertainty into the store, and call the mission-specific storage function if it
        % exists. Called every main loop time step; stores only in the storage time steps
        function obj = func_update_software_SC_estimate_orbit_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.position(mission.storage.k_storage,:) = obj.position; % [km]
                obj.store.position_uncertainty(mission.storage.k_storage,:) = obj.position_uncertainty;

                obj.store.velocity(mission.storage.k_storage,:) = obj.velocity; % [km/sec]
                obj.store.velocity_uncertainty(mission.storage.k_storage,:) = obj.velocity_uncertainty;

                obj.store.position_relative_target(mission.storage.k_storage,:) = obj.position_relative_target; % [km]
                obj.store.position_relative_target_uncertainty(mission.storage.k_storage,:) = obj.position_relative_target_uncertainty;

                obj.store.velocity_relative_target(mission.storage.k_storage,:) = obj.velocity_relative_target; % [km/sec]
                obj.store.velocity_relative_target_uncertainty(mission.storage.k_storage,:) = obj.velocity_relative_target_uncertainty;

                obj.store.position_target(mission.storage.k_storage,:) = obj.position_target; % [km]
                obj.store.position_target_uncertainty(mission.storage.k_storage,:) = obj.position_target_uncertainty;

                obj.store.velocity_target(mission.storage.k_storage,:) = obj.velocity_target; % [km/sec]
                obj.store.velocity_target_uncertainty(mission.storage.k_storage,:) = obj.velocity_target_uncertainty;

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_sw_SC_estimate_orbit_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end

            end

        end

        %% [ ] Methods: Main
        % Update the orbit estimate with the selected mode, but only if the executive set flag_executive (otherwise the
        % estimate keeps its last value), then update the data generated and the store, and reset flag_executive.
        % Called every main loop time step
        function obj = func_main_software_SC_estimate_orbit(obj, mission, i_SC)

            if (obj.flag_executive == 1)

                switch obj.mode_software_SC_estimate_orbit_selector

                    case 'mission specific'
                        func_name = ['func_update_sw_SC_estimate_orbit_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission, i_SC);

                    case 'Truth'
                        obj = func_update_sw_SC_estimate_orbit_Truth(obj, mission, i_SC);

                    case 'TruthWithErrorGrowth'
                        obj = func_update_sw_SC_estimate_orbit_TruthWithErrorGrowth(obj, mission, i_SC);

                    otherwise
                        error('Orbit Estimation mode not defined!')
                end

                % Update Data Generated
                func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            end

            % Update Storage
            obj = func_update_software_SC_estimate_orbit_store(obj, mission);

            % Reset Variables
            obj.flag_executive = 0;

        end

        %% [ ] Methods: Estimate Orbit Truth
        % Copy the true state of the SC (absolute and relative to the target) and of the target, with zero uncertainty,
        % and set the compute time and the data generated per sample. Called by the main method in 'Truth' mode, by the
        % constructor in every mode (to initialize the state), and by the error-growth method
        function obj = func_update_sw_SC_estimate_orbit_Truth(obj, mission, i_SC)

            % Update compute time
            obj.compute_time = mission.true_SC{i_SC}.software_SC_executive.time;

            obj.instantaneous_data_generated_per_sample = (1e-3)*8*36; % [kb] i.e. 36 Bytes per sample

            obj.position = mission.true_SC{i_SC}.true_SC_orbit_propagation.position; % [km]
            obj.position_uncertainty = zeros(1,3);

            obj.velocity = mission.true_SC{i_SC}.true_SC_orbit_propagation.velocity; % [km/sec]
            obj.velocity_uncertainty = zeros(1,3);

            obj.position_relative_target = mission.true_SC{i_SC}.true_SC_orbit_propagation.position_relative_target; % [km]
            obj.position_relative_target_uncertainty = zeros(1,3);

            obj.velocity_relative_target = mission.true_SC{i_SC}.true_SC_orbit_propagation.velocity_relative_target; % [km/sec]
            obj.velocity_relative_target_uncertainty = zeros(1,3);

            obj.position_target = mission.true_target{obj.index_relative_target}.position; % [km]
            obj.position_target_uncertainty = zeros(1,3);

            obj.velocity_target = mission.true_target{obj.index_relative_target}.velocity; % [km/sec]
            obj.velocity_target_uncertainty = zeros(1,3);

        end

        %% [ ] Methods: Estimate Orbit Truth With Error Growth
        % State = truth. Per-axis uncertainty = sigma_0 while a camera sees the target; otherwise it grows with the
        % time dt since the target was last seen, as for a velocity error sigma_v0 plus an unmodeled acceleration a:
        %   sigma_v = sigma_v0 + a*dt,  sigma_p = sigma_p0 + sigma_v0*dt + a*dt^2/2
        % The SC and SC-relative-to-target uncertainties get the full growth, the target's own state
        % target_uncertainty_scale times the growth. The camera flag is the one from the previous time step
        % (cameras are updated after this class in main_v3). Called by the main method in 'TruthWithErrorGrowth' mode
        function obj = func_update_sw_SC_estimate_orbit_TruthWithErrorGrowth(obj, mission, i_SC)

            % State, compute time and data generated, as in Truth
            obj = func_update_sw_SC_estimate_orbit_Truth(obj, mission, i_SC);

            % Check if any camera has the target in view
            target_is_visible = false;
            for i_HW = 1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_camera
                if mission.true_SC{i_SC}.true_SC_camera{i_HW}.flag_target_visible == 1
                    target_is_visible = true;
                    break;
                end
            end

            if target_is_visible
                obj.data.last_target_visible_time = obj.compute_time; % [sec]
            end

            time_since_target_visible = obj.compute_time - obj.data.last_target_visible_time; % [sec], 0 if visible now

            sigma_p0 = obj.data.position_uncertainty_visible; % [km]
            sigma_v0 = obj.data.velocity_uncertainty_visible; % [km/sec]
            a = obj.data.unmodeled_acceleration; % [km/sec^2]

            position_uncertainty_growth = sigma_v0*time_since_target_visible + 0.5*a*time_since_target_visible^2; % [km]
            velocity_uncertainty_growth = a*time_since_target_visible; % [km/sec]

            obj.position_uncertainty = [1, 1, 1] * (sigma_p0 + position_uncertainty_growth); % [km]
            obj.velocity_uncertainty = [1, 1, 1] * (sigma_v0 + velocity_uncertainty_growth); % [km/sec]
            obj.position_relative_target_uncertainty = obj.position_uncertainty; % [km]
            obj.velocity_relative_target_uncertainty = obj.velocity_uncertainty; % [km/sec]
            obj.position_target_uncertainty = [1, 1, 1] * (sigma_p0 + obj.data.target_uncertainty_scale*position_uncertainty_growth); % [km]
            obj.velocity_target_uncertainty = [1, 1, 1] * (sigma_v0 + obj.data.target_uncertainty_scale*velocity_uncertainty_growth); % [km/sec]

        end

    end
end
