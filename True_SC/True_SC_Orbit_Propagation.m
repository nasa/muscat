%% Class: True_SC_Orbit_Propagation
% Tracks the true position and velocity of the SC (absolute and relative to a target), propagates
% them each time step (SPICE, absolute or relative dynamics, or a mission-specific mode), and
% updates the Sun/Earth visibility and crash flags

classdef True_SC_Orbit_Propagation < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        position % [km] : Current position of SC wrt Sun-centered J2000. Initialized from init_data.position, or computed from position_relative_target

        velocity % [km/sec] : Current velocity of SC wrt Sun-centered J2000. Initialized from init_data.velocity, or computed from velocity_relative_target

        position_relative_target % [km] : Current position of SC wrt target-centered J2000 (non-rotating). Initialized from init_data.position_relative_target, or computed from position

        velocity_relative_target % [km/sec] : Current velocity of SC wrt target-centered J2000 (non-rotating). Initialized from init_data.velocity_relative_target, or computed from velocity

        name_relative_target % [string] : Name of the target relative to which position_relative_target and velocity_relative_target are specified (Optional for absolute initialization, default = first target)

        spice_filename % [string] : SC's SPICE kernel file name (only in 'SPICE' mode)

        spice_name % [string] : SC's SPICE name or ID (only in 'SPICE' mode)

        mode_true_SC_orbit_propagation_dynamics_selector % [string] : Orbit propagation mode
        % - 'SPICE' : Use pre-computed SPICE trajectory
        % - 'Absolute Dynamics' : Integrate n-body dynamics in Sun-centered J2000
        % - 'Relative Dynamics' : Integrate dynamics relative to the target, including the target's gravity field
        % - 'mission specific' : Use func_update_true_SC_orbit_prop_<mode_selector_name> from the mission folder

        mode_selector_name % [string] : Suffix of the mission-specific functions in 'mission specific' mode, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        data % [struct] : Other mission-specific values (Optional)

        ode_options % [struct] : Options for ode45 in 'Absolute Dynamics' and 'Relative Dynamics', from init_data.ode_options (Optional, default = odeset('RelTol',1e-10,'AbsTol',[1e-6 1e-6 1e-6 1e-9 1e-9 1e-9]), i.e. 1e-6 km in position and 1e-9 km/sec in velocity)

        %% [ ] Properties: Variables Computed Internally

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_orbit_prop_store_<mode_selector_name> exists ('mission specific' mode only) #

        index_relative_target % [integer] : Index in mission.true_target of the target named name_relative_target #

        flag_visible_Sun % [Boolean] : 1 if the Sun is visible from the SC (not blocked by any target or solar-system body), else 0 #

        flag_visible_Earth % [Boolean] : 1 if the Earth is visible from the SC (not blocked by any target or solar-system body), else 0 #

        flag_SC_crashed % [Boolean] : 1 if the SC has come within the radius of any target or solar-system body, else 0 #

        position_array % [km] : SC positions wrt Sun-centered J2000 at the times prev_date + mission.true_time.time_position_array, i.e. across the current time step #

        control_force % [N] : Sum of control forces in J2000 (from the chemical and EP thrusters), through the SC center of mass; reset to zero after each propagation #

        disturbance_force % [N] : Sum of disturbance forces in J2000 (from SRP and the RCS thrusters), through the SC center of mass; reset to zero after each propagation #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored position, velocity, position_relative_target, velocity_relative_target [km, km/sec], flag_visible_Sun, flag_visible_Earth, control_force and disturbance_force [N] #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: set the initial absolute and target-relative position and
        % velocity (from either one), find the target index, set the propagation mode (loading the SC kernel
        % in 'SPICE' mode), compute the initial visibility flags, call the mission-specific constructor if
        % one exists, and initialize the store
        function obj = True_SC_Orbit_Propagation(init_data, mission)

            if strcmp(mission.frame,'Absolute') || isfield(init_data, 'position')
                obj.position = init_data.position; % [km]
                obj.velocity = init_data.velocity; % [km/sec]

                if isfield(init_data, 'name_relative_target')
                    obj.name_relative_target = init_data.name_relative_target;
                else
                    obj.name_relative_target = mission.true_target{1}.name;
                end

                for i_target = 1:1:mission.num_target
                    if strcmp(mission.true_target{i_target}.name, obj.name_relative_target)
                        obj.index_relative_target = i_target;
                        position_target = mission.true_target{i_target}.position;
                        velocity_target = mission.true_target{i_target}.velocity;
                    end
                end

                obj.position_relative_target = obj.position - position_target; % [km]
                obj.velocity_relative_target = obj.velocity - velocity_target; % [km/sec]


            elseif strcmp(mission.frame,'Relative') || isfield(init_data, 'position_relative_target')
                obj.position_relative_target = init_data.position_relative_target; % [km]
                obj.velocity_relative_target = init_data.velocity_relative_target; % [km/sec]
                obj.name_relative_target = init_data.name_relative_target; % [string]

                for i_target = 1:1:mission.num_target
                    if strcmp(mission.true_target{i_target}.name, obj.name_relative_target)
                        obj.index_relative_target = i_target;
                        position_target = mission.true_target{obj.index_relative_target}.position; % [km]
                        velocity_target = mission.true_target{obj.index_relative_target}.velocity; % [km/sec]
                    end
                end

                obj.position = position_target + obj.position_relative_target; % [km]
                obj.velocity = velocity_target + obj.velocity_relative_target; % [km/sec]


            else
                error('Navigation initialization incorrect!')
            end

            obj.control_force = [0 0 0]; % [N]
            obj.disturbance_force = [0 0 0]; % [N]
            obj.flag_SC_crashed = 0;


            % Select Dynamics Mode
            obj.mode_true_SC_orbit_propagation_dynamics_selector = init_data.mode_true_SC_orbit_propagation_dynamics_selector; % [string]

            if strcmp( obj.mode_true_SC_orbit_propagation_dynamics_selector, 'SPICE' )
                % Use SPICE trajectory
                obj.spice_filename = init_data.spice_filename;
                obj.spice_name = init_data.spice_name;
                cspice_furnsh(obj.spice_filename)
            end

            % ode45 tolerances: relative 1e-10, absolute 1e-6 km in position and 1e-9 km/sec in velocity
            if isfield(init_data, 'ode_options')
                obj.ode_options = init_data.ode_options;
            else
                obj.ode_options = odeset('RelTol',1e-10,'AbsTol',[1e-6 1e-6 1e-6 1e-9 1e-9 1e-9]);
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

            % Update flag visible
            obj = func_update_visible_Sun_Earth(obj, mission);

            % Initialize store
            obj.store = [];

            % Additional Mission-Specific Orbit Propagation Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_orbit_propagation_dynamics_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_orbit_prop', obj.mode_selector_name, 'Orbit Propagation');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_orbit_prop_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission);
                    end

                case {'SPICE', 'Absolute Dynamics', 'Relative Dynamics'}
                    % Do nothing!

                otherwise
                    disp('Additional Orbit Propagation constructor mode not defined!')
            end

            % Initialize Variables to store: position and velocity of SC

            obj.store.position = zeros(mission.storage.num_storage_steps, length(obj.position));
            obj.store.velocity = zeros(mission.storage.num_storage_steps, length(obj.velocity));
            obj.store.position_relative_target = zeros(mission.storage.num_storage_steps, length(obj.position_relative_target));
            obj.store.velocity_relative_target = zeros(mission.storage.num_storage_steps, length(obj.velocity_relative_target));
            obj.store.flag_visible_Sun = zeros(mission.storage.num_storage_steps, length(obj.flag_visible_Sun));
            obj.store.flag_visible_Earth = zeros(mission.storage.num_storage_steps, length(obj.flag_visible_Earth));

            obj.store.control_force = zeros(mission.storage.num_storage_steps, length(obj.control_force));
            obj.store.disturbance_force = zeros(mission.storage.num_storage_steps, length(obj.disturbance_force));


            obj = func_update_true_SC_orbit_propagation_store(obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable: store position, velocity, visibility flags and forces at the
        % current storage index, if Storage flags this time step for storage
        function obj = func_update_true_SC_orbit_propagation_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.position(mission.storage.k_storage,:) = obj.position; % [km]
                obj.store.velocity(mission.storage.k_storage,:) = obj.velocity; % [km/sec]
                obj.store.position_relative_target(mission.storage.k_storage,:) = obj.position_relative_target; % [km]
                obj.store.velocity_relative_target(mission.storage.k_storage,:) = obj.velocity_relative_target; % [km/sec]
                obj.store.flag_visible_Sun(mission.storage.k_storage,:) = obj.flag_visible_Sun; % [Boolean]
                obj.store.flag_visible_Earth(mission.storage.k_storage,:) = obj.flag_visible_Earth; % [Boolean]
                obj.store.control_force(mission.storage.k_storage,:) = obj.control_force; % [N]
                obj.store.disturbance_force(mission.storage.k_storage,:) = obj.disturbance_force; % [N]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_orbit_prop_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end


        %% [ ] Methods: Main
        % Select method to update position and velocity: propagate the SC over one main time step with the
        % selected mode, then update the visibility flags and crash flag, store, and reset the control and
        % disturbance forces to zero. Called every main loop time step
        function obj = func_main_true_SC_orbit_propagation(obj, mission, i_SC)

            switch obj.mode_true_SC_orbit_propagation_dynamics_selector

                case 'mission specific'
                    func_name = ['func_update_true_SC_orbit_prop_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                case 'SPICE'
                    % Use SPICE trajectory
                    obj = func_update_true_SC_orbit_prop_SPICE(obj, mission, i_SC);

                case 'Absolute Dynamics'
                    % Use Absolute Dynamics
                    obj = func_update_true_SC_orbit_prop_absolute_dynamics(obj, mission, i_SC);

                case 'Relative Dynamics'
                    % Use Relative Dynamics
                    obj = func_update_true_SC_orbit_prop_relative_dynamics(obj, mission, i_SC);            

                otherwise
                    error('Orbit Propagation mode not defined!')
            end

            % Update flag visible
            obj = func_update_visible_Sun_Earth(obj, mission);

            % Update SC crash
            obj = func_update_flag_SC_crashed(obj, mission, i_SC);

            % Store
            obj = func_update_true_SC_orbit_propagation_store(obj, mission);

            % Reset Forces
            obj.control_force = [0 0 0]; % [N]
            obj.disturbance_force = [0 0 0]; % [N]

        end

        %% [ ] Methods: Update Position Velocity SPICE
        % Update position and velocity using SPICE: read the SC state at the current date from the SC
        % kernel (control and disturbance forces have no effect in this mode), and fill position_array
        function obj = func_update_true_SC_orbit_prop_SPICE(obj, mission, i_SC)

            SC_pos_vel = cspice_spkezr(obj.spice_name,mission.true_time.date,'J2000','NONE','SUN');

            obj.position = SC_pos_vel(1:3)'; % [km]
            obj.velocity = SC_pos_vel(4:6)'; % [km/sec]

            position_target = mission.true_target{obj.index_relative_target}.position;
            velocity_target = mission.true_target{obj.index_relative_target}.velocity;

            obj.position_relative_target = obj.position - position_target; % [km]
            obj.velocity_relative_target = obj.velocity - velocity_target; % [km/sec]

            SC_pos_vel_array = (cspice_spkezr(obj.spice_name, mission.true_time.prev_date + mission.true_time.time_position_array' ,'J2000','NONE','SUN'))';
            obj.position_array = SC_pos_vel_array(:,1:3);

        end


        %% [ ] Methods: Update Position Velocity Absolute Dynamics
        % Update position and velocity using Absolute dynamics: integrate the Sun-centered state over one
        % main time step with ode45 (adaptive step, tolerances in ode_options) over mission.true_time.time_position_array
        % (point-mass gravity of all solar-system bodies and targets, plus forces), then update the target-relative
        % state and position_array
        function obj = func_update_true_SC_orbit_prop_absolute_dynamics(obj, mission, i_SC)

            this_time_array = mission.true_time.time_position_array;

            SC_pos_vel_current = [obj.position'; obj.velocity']; % [km, km/sec] in (6,1) format

            % X has one row per time in this_time_array (if it has only 2 times, ode45 returns its own steps
            % instead, but only the first and last rows are used below)
            [~,X] = ode45(@(t,X) func_ode_orbit_inertial_absolute_dynamics_v2(t, X, mission, i_SC), ...
                this_time_array, SC_pos_vel_current, obj.ode_options);

            new_SC_pos_vel_current = X(end,:);

            obj.position = new_SC_pos_vel_current(1:3); % [km]
            obj.velocity = new_SC_pos_vel_current(4:6); % [km/sec]

            position_target = mission.true_target{obj.index_relative_target}.position;
            velocity_target = mission.true_target{obj.index_relative_target}.velocity;

            obj.position_relative_target = obj.position - position_target; % [km]
            obj.velocity_relative_target = obj.velocity - velocity_target; % [km/sec]

            if length(mission.true_time.time_position_array) == 2
                obj.position_array(1,1:3) = X(1,1:3); % [km]
                obj.position_array(2,1:3) = X(end,1:3); % [km]
            else
                obj.position_array = X(:,1:3); % [km]
            end

        end


        %% [ ] Methods: Update Position Velocity Relative Dynamics
        % Update position and velocity using Relative dynamics: integrate the target-relative state over one
        % main time step with ode45 (adaptive step, tolerances in ode_options) over mission.true_time.time_position_array
        % (the target's gravity field, point-mass third bodies, plus forces), then update the absolute state and
        % position_array
        function obj = func_update_true_SC_orbit_prop_relative_dynamics(obj, mission, i_SC)

            this_time_array = mission.true_time.time_position_array;

            SC_pos_vel_current_relative = [obj.position_relative_target'; obj.velocity_relative_target']; % [km, km/sec] in (6,1) format

            % X has one row per time in this_time_array (if it has only 2 times, ode45 returns its own steps
            % instead, but only the first and last rows are used below)
            [~,X] = ode45(@(t,X) func_orbit_inertial_static_relative_Target_v2(t, X, mission, i_SC, obj.index_relative_target), ...
                this_time_array, SC_pos_vel_current_relative, obj.ode_options);
            new_SC_pos_vel_current_relative = X(end,:);

            obj.position_relative_target = new_SC_pos_vel_current_relative(1:3); % [km]
            obj.velocity_relative_target = new_SC_pos_vel_current_relative(4:6); % [km/sec]

            position_target = mission.true_target{obj.index_relative_target}.position; % [km]
            velocity_target = mission.true_target{obj.index_relative_target}.velocity; % [km/sec]

            obj.position = position_target + obj.position_relative_target; % [km]
            obj.velocity = velocity_target + obj.velocity_relative_target; % [km/sec]

            if length(mission.true_time.time_position_array) == 2
                obj.position_array(1,1:3) = mission.true_target{obj.index_relative_target}.position_array(1,1:3) + X(1,1:3); % [km]
                obj.position_array(2,1:3) = mission.true_target{obj.index_relative_target}.position_array(2,1:3) + X(end,1:3); % [km]
            else
                obj.position_array = mission.true_target{obj.index_relative_target}.position_array + X(:,1:3); % [km]
            end

        end


        %% [ ] Methods: Update Visible Sun Earth
        % Update flag_visible_Sun and flag_visible_Earth: for each of the Sun and the Earth, check whether any
        % target or solar-system body (treated as a sphere) lies on the line segment between it and the SC
        function obj = func_update_visible_Sun_Earth(obj, mission)

            % Use lins math: https://mathworld.wolfram.com/Point-LineDistance3-Dimensional.html

            for i_vis = 1:1:2

                flag_visible = 1;

                if i_vis == 1
                    % Sun
                    x1 = mission.true_solar_system.SS_body{mission.true_solar_system.index_Sun}.position; % [km]

                elseif (i_vis == 2) && (mission.true_solar_system.index_Earth ~= 0)
                    % Earth is a SS Body
                    x1 = mission.true_solar_system.SS_body{mission.true_solar_system.index_Earth}.position; % [km]

                elseif (i_vis == 2) && (mission.true_solar_system.index_Earth == 0) && strcmp(mission.true_target{obj.index_relative_target}.name, 'Earth')
                    % Earth is the Target Body
                    x1 = mission.true_target{obj.index_relative_target}.position; % [km]

                else
                    error('Shouldnt reach here')
                end

                % SC Position
                x2 = obj.position; % [km]

                % Check all Targets
                for i_target = 1:1:mission.num_target

                    if (i_vis == 2) && (mission.true_solar_system.index_Earth == 0) && strcmp(mission.true_target{i_target}.name, 'Earth')
                        % Skip this!

                    else
                        x0 = mission.true_target{i_target}.position; % [km]

                        d = norm(cross(x0 - x1, x0 - x2))/norm(x2 - x1);
                        if d >= mission.true_target{i_target}.radius % [km]
                            % No chance of eclipse
                        else
                            % Check t
                            t = - dot(x1 - x0, x2 - x1 )/ (norm(x2  - x1))^2;
                            if (t >= 0) && (t <= 1)
                                flag_visible = 0;
                            else
                                % Body is outside the line of sight
                            end
                        end

                    end
                end

                % Check all SS Bodies
                for i_SS_body = 1:1:mission.true_solar_system.num_SS_body

                    if (i_vis == 1) && (i_SS_body == mission.true_solar_system.index_Sun)
                        % Skip this!

                    elseif (i_vis == 2) && (i_SS_body == mission.true_solar_system.index_Earth)
                        % Skip this!

                    else

                        x0 = mission.true_solar_system.SS_body{i_SS_body}.position; % [km]

                        d = norm(cross(x0 - x1, x0 - x2))/norm(x2 - x1);
                        if d >= mission.true_solar_system.SS_body{i_SS_body}.radius % [km]
                            % No chance of eclipse
                        else
                            % Check t
                            t = - dot(x1 - x0, x2 - x1 )/ (norm(x2  - x1))^2;
                            if (t >= 0) && (t <= 1)
                                flag_visible = 0;
                            else
                                % Body is outside the line of sight
                            end
                        end

                    end
                end


                if i_vis == 1
                    % Sun
                    obj.flag_visible_Sun = flag_visible;
                elseif i_vis == 2
                    % Earth
                    obj.flag_visible_Earth = flag_visible;
                else
                    error('Shouldnt reach here')
                end


            end

        end


        %% [ ] Methods: Check SC Crashed
        % Update flag_SC_crashed: at every time in position_array, check whether the SC is within the radius
        % of any target or any solar-system body; if so, set flag_SC_crashed and stop the simulation.
        % Targets use true_target.radius (the gravity file's reference radius); solar-system bodies use
        % SS_body.radius (mean radius; a barycenter uses its planet's radius, the two are within 0.5% of a radius).
        function obj = func_update_flag_SC_crashed(obj, mission, i_SC)

            for t = 1:1:length(mission.true_time.time_position_array)

                % SC position
                x1 = obj.position_array(t,:);

                % Check all Targets
                for i_target = 1:1:mission.num_target

                    x0 = mission.true_target{i_target}.position_array(t,:); % [km]

                    if norm(x0 - x1) <= mission.true_target{i_target}.radius % [km]
                        obj = func_set_SC_crashed(obj, mission, i_SC, ['target ', mission.true_target{i_target}.name]);
                        return
                    end

                end

                % Check all Solar System bodies
                for i_SS_body = 1:1:mission.true_solar_system.num_SS_body

                    x0 = mission.true_solar_system.SS_body{i_SS_body}.position_array(t,:); % [km]

                    if norm(x0 - x1) <= mission.true_solar_system.SS_body{i_SS_body}.radius % [km]
                        obj = func_set_SC_crashed(obj, mission, i_SC, ['solar-system body ', mission.true_solar_system.SS_body{i_SS_body}.name]);
                        return
                    end

                end

            end

        end

        %% [ ] Methods: Set SC Crashed
        % Set flag_SC_crashed, report which body, and stop the simulation
        function obj = func_set_SC_crashed(obj, mission, i_SC, body_description)
            obj.flag_SC_crashed = 1;
            disp('-----------------------------------------------')
            disp(['SC ',num2str(i_SC),' crashed into ',body_description])
            disp('-----------------------------------------------')
            mission.storage.flag_stop_sim = 1;
        end

    end
end

