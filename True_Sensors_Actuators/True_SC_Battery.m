%% Class: True_SC_Battery
% One battery of the SC: its stored energy (instantaneous_capacity) and state of charge. The charge and discharge are
% computed by True_SC_Power (func_update_true_SC_power_generic), which changes instantaneous_capacity and then calls
% func_update_true_SC_battery_state_of_charge_store, so the stored values are those at the end of the time step.
% This class reports its own power and data to True_SC_Power and True_SC_Data_Handling; its mass is added to the SC
% by True_SC_Body.

classdef True_SC_Battery < handle
    
    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_battery_selector % [string] : Battery mode
        % - 'generic' : func_update_true_SC_battery_generic
        % - 'mission specific' : func_update_true_SC_battery_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        instantaneous_power_consumed % [Watts] : Instantaneous power consumed 

        instantaneous_data_rate_generated % [kbps] : Data rate generated during current time step, in kilo bits (kb) per sec

        instantaneous_data_type = 0 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow

        maximum_capacity % [Watts * hr] : Maximum energy storage capacity of the battery (a finite number > 0)

        charging_efficiency % [float] ∈ (0, 1] : Fraction of the charging energy that is stored

        discharging_efficiency % [float] ∈ (0, 1] : Fraction of the stored energy that is delivered when discharging

        initial_state_of_charge % [percentage] ∈ [0, 100] : State of charge at the start (Optional, default = 100)

        mass % [kg] : Mass of this hardware, added to the SC by True_SC_Body (Optional, default = 0)

        location % [m] : Location in body frame B, where its mass is added to the SC (Optional, default = the SC center of
        % mass: then its mass is added to total_mass only, not to the COM or MI)

        %% [ ] Properties: Variables Computed Internally

        flag_location_at_COM % [Boolean] : 1 if init_data.location was not given (the hardware is taken to be at the SC
        % center of mass and location is set to the body location_COM at construction) #

        name % [string] : Name of the battery, from init_data.name (Optional, default = 'Battery <i_HW>')

        health % [integer] Health of sensor/actuator
        % - 0. Switched off
        % - 1. Switched on, works nominally

        temperature % [deg C] : Temperature of sensor/actuator (set to 10, not used)

        instantaneous_capacity % [Watts * hr] : Energy stored in the battery, in [0, maximum_capacity] (changed by True_SC_Power)

        state_of_charge % [percentage] : SoC is defined by = 100× instantaneous_capacity / maximum_capacity

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_battery_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store


    end

    %% Methods
    methods
        
        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Battery(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'mode_true_SC_battery_selector')
                obj.mode_true_SC_battery_selector = init_data.mode_true_SC_battery_selector; % [string]
            else
                obj.mode_true_SC_battery_selector = 'generic';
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

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['Battery ',num2str(i_HW)]; 
            end

            % Mass and location (optional; added to the SC by True_SC_Body)
            obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC);
            
            obj.health = 1;
            obj.temperature = 10; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]

            obj.maximum_capacity = init_data.maximum_capacity; % [W hr]
            if ~(isscalar(obj.maximum_capacity) && isnumeric(obj.maximum_capacity) && isfinite(obj.maximum_capacity) && obj.maximum_capacity > 0)
                error([obj.name, ': maximum_capacity must be a finite number > 0 [W hr]!'])
            end

            obj.charging_efficiency = init_data.charging_efficiency; % [float]
            obj.discharging_efficiency = init_data.discharging_efficiency; % [float]
            % True_SC_Power divides by both efficiencies, so 0 is not allowed
            if ~(isscalar(obj.charging_efficiency) && isnumeric(obj.charging_efficiency) && obj.charging_efficiency > 0 && obj.charging_efficiency <= 1)
                error([obj.name, ': charging_efficiency must be in (0, 1]!'])
            end
            if ~(isscalar(obj.discharging_efficiency) && isnumeric(obj.discharging_efficiency) && obj.discharging_efficiency > 0 && obj.discharging_efficiency <= 1)
                error([obj.name, ': discharging_efficiency must be in (0, 1]!'])
            end

            if isfield(init_data, 'initial_state_of_charge') && ~isempty(init_data.initial_state_of_charge)
                obj.initial_state_of_charge = init_data.initial_state_of_charge; % [percentage]
            else
                obj.initial_state_of_charge = 100; % [percentage] full
            end
            if ~(isscalar(obj.initial_state_of_charge) && isnumeric(obj.initial_state_of_charge) && obj.initial_state_of_charge >= 0 && obj.initial_state_of_charge <= 100)
                error([obj.name, ': initial_state_of_charge must be in [0, 100] [percentage]!'])
            end

            obj.instantaneous_capacity = obj.maximum_capacity*obj.initial_state_of_charge/100; % [W hr]
            obj.state_of_charge = 100*obj.instantaneous_capacity/obj.maximum_capacity; % [percentage]

            % Initialize Variables to store: instantaneous_capacity state_of_charge
            obj.store = [];

            obj.store.instantaneous_capacity = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_capacity));
            obj.store.state_of_charge = zeros(mission.storage.num_storage_steps, length(obj.state_of_charge));

            % Additional Mission-Specific Battery Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_battery_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_battery', obj.mode_selector_name, 'Battery');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_battery_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Battery constructor mode not defined!')
            end

            obj = func_update_true_SC_battery_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_battery_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.instantaneous_capacity(mission.storage.k_storage,:) = obj.instantaneous_capacity; % [W hr]
                obj.store.state_of_charge(mission.storage.k_storage,:) = obj.state_of_charge; % [percentage]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_battery_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Store State of Charge
        % Recompute state_of_charge and store instantaneous_capacity and state_of_charge again. Called by True_SC_Power
        % after it charges or discharges the battery (the battery update runs before True_SC_Power in the main loop,
        % so its own store holds the values before this time step's charge or discharge)

        function obj = func_update_true_SC_battery_state_of_charge_store(obj, mission)

            obj.state_of_charge = 100*obj.instantaneous_capacity/obj.maximum_capacity; % [percentage]

            if mission.storage.flag_store_this_time_step == 1
                obj.store.instantaneous_capacity(mission.storage.k_storage,:) = obj.instantaneous_capacity; % [W hr]
                obj.store.state_of_charge(mission.storage.k_storage,:) = obj.state_of_charge; % [percentage]
            end

        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_battery_generic), or the mission-specific update
        % (func_update_true_SC_battery_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_battery(obj, mission, i_SC)

            switch obj.mode_true_SC_battery_selector

                case 'generic'
                    obj = func_update_true_SC_battery_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_battery_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_battery_store(obj, mission);

                otherwise
                    error('Battery mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Update the battery SoC from instantaneous_capacity (as left by True_SC_Power at the previous time step), store
        % it, and report the battery's own power and data
        function obj = func_update_true_SC_battery_generic(obj, mission, i_SC)

            obj.state_of_charge = 100*obj.instantaneous_capacity/obj.maximum_capacity; % [percentage]

            obj = func_update_true_SC_battery_store(obj, mission);

            % Update Power Consumed
            func_update_instantaneous_power_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update Data Generated
            func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            % Check Battery is Non-negative
            if obj.instantaneous_capacity < 0
                error('Battery SoC is negative!')
            end

        end

    end
end

