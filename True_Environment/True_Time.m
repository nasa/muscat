%% Class: True_Time
% Keeps track of all the time variables in the simulation: the main and attitude time steps,
% the current time and date, the loop counters, and the time grid used for orbit propagation

classdef True_Time < handle


    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        t_initial % [sec] : Simulation time at the start of the simulation (0 in all current missions)

        t_final % [sec] : Simulation time at the end of the simulation

        time_step % [sec] : Time step of the main simulation loop

        t_initial_date_string % [string] : Start date of simulation in UTC, at time = 0 (any format accepted by SPICE, e.g. 'DD-MMM-YYYY HH:MM:SS')

        time_step_attitude % [sec] : Time step of the attitude dynamics loop; must divide time_step (Optional, default = time_step)

        print_progress_steps % [integer] : Number of main loop steps between progress messages (Optional, default = ceil(num_time_steps/1000))

        time_step_position_array % [sec] : Time step of time_position_array, used for orbit propagation; must divide time_step (Optional, default = min(10, time_step, time_step_attitude))

        data % [struct] : Other mission-specific values (Optional)

        %% [ ] Properties: Variables Computed Internally

        t_initial_date % [sec from J2000, TDB] : Start date of simulation (ephemeris time of t_initial_date_string) #

        num_time_steps % [integer] : Number of main loop time steps = ceil((t_final - t_initial)/time_step) #

        time % [sec] : Current simulation time (end of the current main loop time step) #

        date % [sec from J2000, TDB] : Current date = t_initial_date + time #

        num_time_steps_attitude % [integer] : Number of attitude dynamics loop time steps within one main loop time step #

        time_attitude % [sec] : Current simulation time within the attitude dynamics loop #

        k % [integer] : Main loop counter #

        k_attitude % [integer] : Attitude dynamics loop counter, within the current main loop time step #

        num_time_steps_position_array % [integer] : Number of points in time_position_array = time_step/time_step_position_array + 1 #

        time_position_array % [sec] : Times from the start of the current main loop time step, [0 : time_step_position_array : time_step]' #

        prev_time % [sec] : Simulation time at the start of the current main loop time step #

        prev_date % [sec from J2000, TDB] : Date at the start of the current main loop time step #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored time [sec], date [sec from J2000, TDB] and time_attitude [sec] #

    end
    

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: set the time steps and their defaults, check that the
        % attitude and position time steps divide the main time step, load the leap seconds kernel,
        % convert the start date to ephemeris time, and build time_position_array
        function obj = True_Time(init_data)
                       
            obj.t_initial = init_data.t_initial;
            obj.time = obj.t_initial;
            
            obj.t_final = init_data.t_final;
            obj.time_step = init_data.time_step;

            % Check the main time step and the run length (a zero or negative step would never reach t_final)
            if ~(isscalar(obj.time_step) && isfinite(obj.time_step) && obj.time_step > 0)
                error('time_step must be a positive number!');
            end
            if ~(obj.t_final > obj.t_initial)
                error('t_final must be greater than t_initial!');
            end

            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end
            
            obj.num_time_steps = ceil((obj.t_final - obj.t_initial)/obj.time_step);
            
            % Load the leap seconds kernel (needed for any UTC <-> ephemeris time conversion).
            % True_Time is the first class constructed in every mission, so SPICE time
            % conversions are available to all classes after this point.
            path_this_file = fileparts(mfilename('fullpath'));
            cspice_furnsh(fullfile(path_this_file, '..', '..', 'MuSCAT_Supporting_Files', 'SPICE', 'naif0012.tls'))

            % Start date: the string is UTC (any format accepted by SPICE, e.g. 'DD-MMM-YYYY HH:MM:SS'),
            % converted to ephemeris time (TDB) for all SPICE look-ups
            obj.t_initial_date_string = init_data.t_initial_date_string;
            obj.t_initial_date = cspice_str2et(obj.t_initial_date_string); % [sec from J2000 (2000-01-01 12:00:00 TDB)]
            obj.date = obj.t_initial_date + obj.time; % [sec from J2000, TDB]

            if isfield(init_data, 'time_step_attitude')
                % time_step_attitude has been specified
                obj.time_step_attitude = init_data.time_step_attitude; 
            else
                obj.time_step_attitude = obj.time_step;
            end

            if ~(isscalar(obj.time_step_attitude) && isfinite(obj.time_step_attitude) && obj.time_step_attitude > 0)
                error('time_step_attitude must be a positive number!');
            end

            if obj.time_step_attitude > obj.time_step
                error('time_step_attitude must not be larger than time_step!')
            end

            obj.num_time_steps_attitude = (obj.time_step/obj.time_step_attitude);

            % Check divisibility with a tolerance (e.g. 0.3/0.1 = 2.9999999999999996),
            % then store the exact integer so the attitude loop runs the right number of times
            if abs(obj.num_time_steps_attitude - round(obj.num_time_steps_attitude)) > 1e-9
                error('time_step must be divisible by time_step_attitude!');
            end
            obj.num_time_steps_attitude = round(obj.num_time_steps_attitude);

            obj.time_attitude = obj.time;

            obj.k = 0;
            obj.k_attitude = 0;


            if isfield(init_data, 'print_progress_steps')
                % print_progress_steps has been specified
                obj.print_progress_steps = init_data.print_progress_steps;
            else
                obj.print_progress_steps = ceil((obj.num_time_steps)/1000);
            end

            
            % Create Time Array for Position Dynamics

            if isfield(init_data, 'time_step_position_array')
                obj.time_step_position_array = init_data.time_step_position_array;
            else
                obj.time_step_position_array = min([10, obj.time_step, obj.time_step_attitude]); % [sec]
            end

            if ~(isscalar(obj.time_step_position_array) && isfinite(obj.time_step_position_array) && obj.time_step_position_array > 0)
                error('time_step_position_array must be a positive number!');
            end

            obj.num_time_steps_position_array = (obj.time_step/obj.time_step_position_array) + 1;

            % Check divisibility with a tolerance, then store the exact integer
            if abs(obj.num_time_steps_position_array - round(obj.num_time_steps_position_array)) > 1e-9
                error('time_step must be divisible by time_step_position_array!');
            end
            obj.num_time_steps_position_array = round(obj.num_time_steps_position_array);

            obj.time_position_array = [0: obj.time_step_position_array : obj.time_step]';


            obj.prev_time = obj.time; % [sec]
            obj.prev_date = obj.date; % [sec from J2000, TDB]

        end

        %% [ ] Methods: Initialize Store
        % Initialize the store variable: allocate store.time, store.date and store.time_attitude to the
        % sizes set by Storage, and store the initial values. Called once from the mission script, after Storage is created
        function obj = func_initialize_time_store(obj, mission)

            % Variables to store: time, date, time_attitude
            obj.store.time = zeros(mission.storage.num_storage_steps, length(obj.time));
            obj.store.date = zeros(mission.storage.num_storage_steps, length(obj.date));
            obj.store.time_attitude = zeros(mission.storage.num_storage_steps_attitude, length(obj.time_attitude));            

            % Store first set of variables
            obj = func_update_time_store(obj, mission);
            obj = func_update_time_store_attitude(obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable: store time and date at the current storage index, if Storage
        % flags this main loop time step for storage. Called every main loop time step
        function obj = func_update_time_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.time(mission.storage.k_storage,:) = obj.time; % [sec]
                obj.store.date(mission.storage.k_storage,:) = obj.date; % [sec from J2000, TDB]
            end            

        end

        %% [ ] Methods: Store Attitude
        % Update the attitude store variable: store time_attitude at the current attitude storage index,
        % if Storage flags this attitude loop time step for storage. Called every attitude loop time step
        function obj = func_update_time_store_attitude(obj, mission)

            if mission.storage.flag_store_this_time_step_attitude == 1
                obj.store.time_attitude(mission.storage.k_storage_attitude,:) = obj.time_attitude; % [sec]
            end            

        end



        %% [ ] Methods: Main
        % Update current time and date within main loop: save the start of the step in prev_time and
        % prev_date, advance time and date by one time_step (to the end of the step), and print
        % progress (with memory usage every 100 messages). Called at the start of every main loop time step
        function obj = func_update_true_time_date(obj, k) 

            obj.k = k;

            obj.prev_time = obj.time; % [sec]
            obj.prev_date = obj.date; % [sec from J2000, TDB]

            obj.time = obj.time + obj.time_step; % [sec]
            obj.date = obj.t_initial_date + obj.time; % [sec from J2000, TDB]
            
            % Print progress
            if mod(obj.k, obj.print_progress_steps) == 0

                % Expected time left
                time_elap = seconds(toc);
                time_per_loop = time_elap / obj.k;
                time_left = time_per_loop * (obj.num_time_steps - obj.k);

                time_sim_elapsed = seconds(obj.time - obj.t_initial);
                time_sim_total = seconds(obj.t_final - obj.t_initial);

                perc = round(time_sim_elapsed / time_sim_total * 100, 1);

                format = 'dd:hh:mm:ss';
                time_elap.Format = format;
                time_left.Format = format;
                time_sim_elapsed.Format = format;
                time_sim_total.Format = format;

                % Base progress message
                progress_msg = ['- Simulation: ', char(time_sim_elapsed), ' / ', char(time_sim_total), ' (', num2str(perc),'%),' ...
                    ' Elapsed: ', char(time_elap), ', Left: ', char(time_left), ', Total: ', char(time_elap + time_left)];

                % Add memory info every 100 progress messages
                if mod(obj.k, obj.print_progress_steps * 100) == 0
                    memoryInfo = evalc('dispmemory()');
                    progress_msg = [progress_msg, '  |  Current Memory Usage By Matlab: ', strtrim(memoryInfo)];
                end

                disp(progress_msg)
            end
            
        end

        %% [ ] Methods: Main Attitude
        % Update current time within attitude dynamics loop: advance time_attitude by one
        % time_step_attitude. Called at the start of every attitude loop time step; after the last one,
        % time_attitude equals time (to within floating-point rounding)
        function obj = func_update_true_time_attitude(obj, k_attitude) 

            obj.k_attitude = k_attitude;            
            obj.time_attitude = obj.time_attitude + obj.time_step_attitude;

        end

    end
end
