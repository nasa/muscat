%% Class: Software_SC_Estimate_Attitude
% Estimates the Attitude of the Spacecraft

classdef Software_SC_Estimate_Attitude < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        instantaneous_data_generated_per_sample % [kb] : Data generated per sample, in kilo bits (kb)

        instantaneous_data_type = 1 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow

        mode_software_SC_estimate_attitude_selector % [string] : Different attitude estimation modes
        % - 'Truth' : Use True_SC_ADC values
        % - 'mission specific' : func_update_sw_SC_estimate_attitude_<mode_selector_name> (e.g. the Kalman filter of MuSCAT_iBeam_GNC, mode_selector_name = 'KF_354GNC')

        %% [ ] Properties: Variables Computed Internally

        name % [string] =  SC j for jth SC + SW Estimate Attitude

        flag_executive % [Boolean] Executive has told this sensor/actuator to do its job

        attitude % [quaternion] : Orientation of inertial frame I with respect to the body frame B

        angular_velocity % [rad/sec] : Angular velocity of inertial frame I with respect to the body frame B

        angular_momentum_BF % [kg m^2 /sec] : Angular momentum of Body Frame

        gyro_bias % [rad/sec] : Estimated gyro rate bias in body frame B

        dot_angular_velocity % [rad/sec^2] : Time derivative of angular_velocity (needed by RWA)

        attitude_uncertainty % [error in quaternion]

        angular_velocity_uncertainty % [rad/sec]

        gyro_bias_uncertainty % [rad/sec]

        dot_angular_velocity_uncertainty % [rad/sec^2]

        data % Other useful data

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_sw_SC_estimate_attitude_store_<mode_selector_name> exists ('mission specific' mode only) #

        attitude_filter % Attitude filter object, set by the mission-specific constructor (e.g. AttitudeKalmanFilter)


        %% [ ] Properties: Storage Variables

        store
    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = Software_SC_Estimate_Attitude(init_data, mission, i_SC)

            obj.name = [mission.true_SC{i_SC}.true_SC_body.name, ' SW Estimate Attitude']; % [string]
            obj.flag_executive = 1;

            obj.instantaneous_data_generated_per_sample = 0; % [kb]
            obj.mode_software_SC_estimate_attitude_selector = init_data.mode_software_SC_estimate_attitude_selector; % [string]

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

            obj = func_update_sw_SC_estimate_attitude_Truth(obj, mission, i_SC);

            % Initialize the Estimator
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_software_SC_estimate_attitude_selector

                case 'mission specific'
                    % Additional Mission-Specific Estimate Attitude Variables (e.g. the filter and its initial state)
                    obj.gyro_bias = zeros(1,3); % [rad/sec] (the mission-specific constructor may change it)
                    obj.gyro_bias_uncertainty = zeros(1,3);

                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('sw_SC_estimate_attitude', obj.mode_selector_name, 'Estimate Attitude');

                    if flag_constructor_exists
                        func_name = ['func_sw_SC_estimate_attitude_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case 'Truth'
                    obj.attitude = zeros(1,4);
                    obj.attitude_uncertainty = zeros(1,3);

                    obj.angular_velocity = zeros(1,3);
                    obj.angular_velocity_uncertainty = zeros(1,3);

                    obj.gyro_bias = zeros(1,3);
                    obj.gyro_bias_uncertainty = zeros(1,3);

                    obj.dot_angular_velocity = zeros(1,3);
                    obj.dot_angular_velocity_uncertainty = zeros(1,3);

                otherwise
                    disp('Additional Estimate Attitude constructor mode not defined!')
            end

            % Initialize momentum
            obj = func_update_angular_momentum(obj, mission, i_SC);

            % Initialize Variables to store: attitude angular_velocity dot_angular_velocity and uncertainties
            obj.store = [];

            obj.store.flag_executive = zeros(mission.storage.num_storage_steps_attitude, length(obj.flag_executive));

            obj.store.attitude = zeros(mission.storage.num_storage_steps_attitude, length(obj.attitude));
            obj.store.attitude_uncertainty = zeros(mission.storage.num_storage_steps_attitude, length(obj.attitude_uncertainty));

            obj.store.angular_velocity = zeros(mission.storage.num_storage_steps_attitude, length(obj.angular_velocity));
            obj.store.angular_velocity_uncertainty = zeros(mission.storage.num_storage_steps_attitude, length(obj.angular_velocity_uncertainty));

            obj.store.dot_angular_velocity = zeros(mission.storage.num_storage_steps_attitude, length(obj.dot_angular_velocity));
            obj.store.dot_angular_velocity_uncertainty = zeros(mission.storage.num_storage_steps_attitude, length(obj.dot_angular_velocity_uncertainty));

            obj.store.gyro_bias = zeros(mission.storage.num_storage_steps_attitude, 3);
            obj.store.gyro_bias_uncertainty = zeros(mission.storage.num_storage_steps_attitude, 3);

            % Update Storage
            obj = func_update_software_SC_estimate_attitude_store(obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_software_SC_estimate_attitude_store(obj, mission)

            if mission.storage.flag_store_this_time_step_attitude == 1
                obj.store.flag_executive(mission.storage.k_storage_attitude,:) = obj.flag_executive; 

                obj.store.attitude(mission.storage.k_storage_attitude,:) = obj.attitude; % [quaternion]
                obj.store.attitude_uncertainty(mission.storage.k_storage_attitude,:) = obj.attitude_uncertainty;

                obj.store.angular_velocity(mission.storage.k_storage_attitude,:) = obj.angular_velocity; % [rad/sec]
                obj.store.angular_velocity_uncertainty(mission.storage.k_storage_attitude,:) = obj.angular_velocity_uncertainty;

                obj.store.dot_angular_velocity(mission.storage.k_storage_attitude,:) = obj.dot_angular_velocity; % [rad/sec^2]
                obj.store.dot_angular_velocity_uncertainty(mission.storage.k_storage_attitude,:) = obj.dot_angular_velocity_uncertainty;

                obj.store.gyro_bias(mission.storage.k_storage_attitude,:) = obj.gyro_bias; % [rad/sec^2]
                obj.store.gyro_bias_uncertainty(mission.storage.k_storage_attitude,:) = obj.gyro_bias_uncertainty;

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_sw_SC_estimate_attitude_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Main Function

        function obj = func_main_software_SC_estimate_attitude(obj, mission, i_SC)

            if (obj.flag_executive == 1)

                switch obj.mode_software_SC_estimate_attitude_selector

                    case 'Truth'
                        obj = func_update_sw_SC_estimate_attitude_Truth(obj, mission, i_SC);
                        
                        % % Enable star tracker/IMU execution
                        % for i_HW = 1:1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_star_tracker
                        %     mission.true_SC{i_SC}.true_SC_star_tracker{i_HW}.flag_executive = 1;
                        % end
                        % for i_HW = 1:1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_imu
                        %     mission.true_SC{i_SC}.true_SC_imu{i_HW}.flag_executive = 1;
                        % end

                    case 'mission specific'
                        func_name = ['func_update_sw_SC_estimate_attitude_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, mission, i_SC);

                    otherwise
                        error('Attitude Estimation mode not defined!')
                end

                % Update momentum estimate
                obj = func_update_angular_momentum(obj, mission, i_SC);

                % Update Data Generated
                func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            end

            % Update Storage
            obj = func_update_software_SC_estimate_attitude_store(obj, mission);
            
            % Reset Variables
            if abs(mission.true_time.time - mission.true_time.time_attitude) <= 1e-6
                obj.flag_executive = 0;
            else
                % DONOT SWITCH OFF FUNCTIONS USING flag_executive INSIDE Attitude Dynamics Loop (ADL)
            end
           
        end


        %% [ ] Methods: Update Angular Momentum
        % Compute the angular momentum of the spacecraft

        function obj = func_update_angular_momentum(obj, mission, i_SC)
            % TODO: Include solar array momentum when they are actively changing orientation 

            rwa_mom_BF = zeros(1,3);
            for ii = 1:mission.true_SC{i_SC}.true_SC_body.num_hardware_exists.num_reaction_wheel
                rwa_mom_BF = rwa_mom_BF + mission.true_SC{i_SC}.true_SC_reaction_wheel{ii}.total_momentum(:).';
            end

            % Use the flight-software inertia estimate when the executive provides one, so inertia
            % knowledge error propagates into the momentum estimate; otherwise fall back to truth.
            exec_data = mission.true_SC{i_SC}.software_SC_executive.data;
            if isfield(exec_data, 'inertia_BF') && ~isempty(exec_data.inertia_BF)
                J_est = exec_data.inertia_BF;
            else
                J_est = mission.true_SC{i_SC}.true_SC_body.total_MI;
            end

            obj.angular_momentum_BF = (rwa_mom_BF + (J_est*obj.angular_velocity(:))' );
        end

    end
end

