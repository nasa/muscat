%% Class: True_SC_Gravity_Gradient
% Computes Gravity Gradient disturbance torque

classdef True_SC_Gravity_Gradient < handle
    
    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_gravity_gradient_selector % [string] : Gravity Gradient mode
        % - 'generic' : func_update_true_SC_gravity_gradient_generic
        % - 'mission specific' : func_update_true_SC_gravity_gradient_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        enable_G2 % [boolean]

        %% [ ] Properties: Variables Computed Internally
        
        disturbance_torque_G2 % [Nm]

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_gravity_gradient_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables
        
        store 
    end
    
    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Gravity_Gradient(init_data, mission, i_SC)

            if isfield(init_data, 'mode_true_SC_gravity_gradient_selector')
                obj.mode_true_SC_gravity_gradient_selector = init_data.mode_true_SC_gravity_gradient_selector; % [string]
            else
                obj.mode_true_SC_gravity_gradient_selector = 'generic';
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

            % Optional parameters
            obj.disturbance_torque_G2 = [0 0 0]; % [N]
            obj.enable_G2 = init_data.enable_G2;

            % Additional Mission-Specific Gravity Gradient Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_gravity_gradient_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_gravity_gradient', obj.mode_selector_name, 'Gravity Gradient');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_gravity_gradient_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Gravity Gradient constructor mode not defined!')
            end

            % Calculate GG before first iteration of ADL
            obj.func_main_true_SC_gravity_gradient(mission, i_SC);

            % Initialize storage
            obj.store.disturbance_torque_G2 = zeros(mission.storage.num_storage_steps, length(obj.disturbance_torque_G2));
            
        end
        
        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_gravity_gradient_store(obj, mission)
            if mission.storage.flag_store_this_time_step == 1
                obj.store.disturbance_torque_G2(mission.storage.k_storage,:) = obj.disturbance_torque_G2;                

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_gravity_gradient_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end
        end
    

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_gravity_gradient_generic), or the mission-specific update
        % (func_update_true_SC_gravity_gradient_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_gravity_gradient(obj, mission, i_SC)

            switch obj.mode_true_SC_gravity_gradient_selector

                case 'generic'
                    obj = func_update_true_SC_gravity_gradient_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_gravity_gradient_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_gravity_gradient_store(obj, mission);

                otherwise
                    error('Gravity Gradient mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Compute GG Disturbance torque
        function obj = func_update_true_SC_gravity_gradient_generic(obj, mission, i_SC)
            
            % Reset disturbance torque and force
            obj.disturbance_torque_G2 = [0 0 0]; % [N]

            if obj.enable_G2 == 1
                % Gravity direction from SB
                Rc = 1e3*(mission.true_SC{i_SC}.true_SC_orbit_propagation.position_relative_target);     %[m]
                Rc_sc = (mission.true_SC{i_SC}.true_SC_adc.rotation_matrix') * Rc';         %[m]
                
                % Gravity gradient torque [Nm]
                obj.disturbance_torque_G2 = ( (3*(mission.true_target{mission.true_SC{i_SC}.true_SC_orbit_propagation.index_relative_target}.mu * 1e9)/(norm(Rc_sc)^5)) * cross(Rc_sc, mission.true_SC{i_SC}.true_SC_body.total_MI *Rc_sc) )';
                
                % Accumulate disturbances
                mission.true_SC{i_SC}.true_SC_adc.disturbance_torque = mission.true_SC{i_SC}.true_SC_adc.disturbance_torque + obj.disturbance_torque_G2;

            else
                % Don't do anything!
                
            end
            
            % Update storage after calculation
            obj.func_update_true_gravity_gradient_store(mission);

        end
    end
end