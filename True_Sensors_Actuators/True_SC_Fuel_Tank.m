%% Class: True_SC_Fuel_Tank
% Tracks the fuel state of the spacecraft propellant tank

classdef True_SC_Fuel_Tank < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_fuel_tank_selector % [string] : Fuel Tank mode
        % - 'generic' : func_update_true_SC_fuel_tank_generic
        % - 'mission specific' : func_update_true_SC_fuel_tank_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        name                    % [string] 'Fuel Tank i'

        instantaneous_power_consumed      % [Watts] Power consumed by the fuel tank (e.g., heaters)

        instantaneous_data_rate_generated % [kbps] Data rate generated during current time step

        instantaneous_data_type = 0 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow

        maximum_capacity        % [kg] Maximum fuel mass capacity

        instantaneous_fuel_mass % [kg] Current fuel mass in the tank
        
        dry_mass % [kg] : Mass of the empty tank, from init_data.dry_mass (Optional, default = 0)

        location % [m] : Location in body frame B, where its mass is added to the SC (Optional, default = the SC center of
        % mass: then its mass is added to total_mass only, not to the COM or MI)
                
        %% [ ] Properties: Variables Computed Internally

        mass % [kg] : Wet mass of the tank = dry_mass + instantaneous_fuel_mass, added to the SC by True_SC_Body #

        flag_location_at_COM % [Boolean] : 1 if init_data.location was not given (the hardware is taken to be at the SC
        % center of mass and location is set to the body location_COM at construction) #

        health                  % [integer] Health of fuel tank (0: Off, 1: On)

        temperature             % [deg C] Temperature of fuel tank

        flag_update_SC_body     % [Boolean] Flag to signal when SC body mass needs to be updated

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_fuel_tank_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store                   % Structure to store historical data
    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Fuel_Tank(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'mode_true_SC_fuel_tank_selector')
                obj.mode_true_SC_fuel_tank_selector = init_data.mode_true_SC_fuel_tank_selector; % [string]
            else
                obj.mode_true_SC_fuel_tank_selector = 'generic';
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

            % Constructor for the fuel tank class

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['Fuel Tank ', num2str(i_HW)];
            end

            obj.health = 1; % Default to healthy
            obj.temperature = 20; % Default temperature in Celsius

            % Power and data parameters
            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed;
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated;

            % Fuel parameters
            obj.maximum_capacity = init_data.maximum_capacity;
            obj.instantaneous_fuel_mass = init_data.initial_fuel_mass;
            
            % Dry mass and location (optional; the wet mass is added to the SC by True_SC_Body)
            init_data_dry = init_data;
            if isfield(init_data, 'dry_mass'), init_data_dry.mass = init_data.dry_mass; else, init_data_dry.mass = 0; end
            obj = func_initialize_hardware_mass_location(obj, init_data_dry, mission, i_SC);
            obj.dry_mass = obj.mass; % [kg]
            obj.mass = obj.dry_mass + obj.instantaneous_fuel_mass; % [kg] wet mass

            % Flag for body update
            obj.flag_update_SC_body = 0;

            % Initialize storage variables
            obj.store = [];
            obj.store.instantaneous_fuel_mass = zeros(mission.storage.num_storage_steps, 1);
            obj.store.instantaneous_power_consumed = zeros(mission.storage.num_storage_steps, 1);

            % Additional Mission-Specific Fuel Tank Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_fuel_tank_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_fuel_tank', obj.mode_selector_name, 'Fuel Tank');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_fuel_tank_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Fuel Tank constructor mode not defined!')
            end

            % Update storage
            obj = func_update_true_SC_fuel_tank_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);
        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_fuel_tank_store(obj, mission)
            % Update storage variables for the fuel tank

            if mission.storage.flag_store_this_time_step == 1
                obj.store.instantaneous_fuel_mass(mission.storage.k_storage, :) = obj.instantaneous_fuel_mass;
                obj.store.instantaneous_power_consumed(mission.storage.k_storage, :) = obj.instantaneous_power_consumed;

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_fuel_tank_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end
        end

        %% [ ] Methods: Consume Fuel

        function obj = func_consume_fuel(obj, fuel_mass_consumed)
            % Consume fuel from the tank

            % Check if there's enough fuel
            if fuel_mass_consumed > obj.instantaneous_fuel_mass
                % warning('Fuel tank %s: Attempted to consume more fuel than available!', obj.name);
                fuel_mass_consumed = obj.instantaneous_fuel_mass;
            end

            % Update fuel mass
            obj.instantaneous_fuel_mass = obj.instantaneous_fuel_mass - fuel_mass_consumed;
            obj.mass = obj.dry_mass + obj.instantaneous_fuel_mass; % [kg] wet mass

            % Set flag to update SC body
            obj.flag_update_SC_body = 1;
        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_fuel_tank_generic), or the mission-specific update
        % (func_update_true_SC_fuel_tank_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_fuel_tank(obj, mission, i_SC)

            switch obj.mode_true_SC_fuel_tank_selector

                case 'generic'
                    obj = func_update_true_SC_fuel_tank_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_fuel_tank_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_fuel_tank_store(obj, mission);

                otherwise
                    error('Fuel Tank mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Generic Fuel Tank update
        function obj = func_update_true_SC_fuel_tank_generic(obj, mission, i_SC)
            % Main function for the fuel tank

            % Update propellant mass in the spacecraft body
            if obj.flag_update_SC_body == 1
                % Instead of directly updating the mass, just set the flag for the body to update
                % The body's func_update_SC_body_mass will grab the latest fuel mass
                mission.true_SC{i_SC}.true_SC_body.flag_update_SC_body_total_mass_COM_MI = 1;

                % Reset update flag
                obj.flag_update_SC_body = 0;
            end

            % Update power system with this tank's power consumption (heaters, valves, etc.)
            func_update_instantaneous_power_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update storage
            obj = func_update_true_SC_fuel_tank_store(obj, mission);
        end
    end
end