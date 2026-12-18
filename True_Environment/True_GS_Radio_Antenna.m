%% Class: True_GS_Radio_Antenna
% Tracks the GS's Radio Antennas

classdef True_GS_Radio_Antenna < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        name % [string] 'GS Radio Antenna i' (Optional)        

        antenna_type % [string]
        % - 'Dipole'
        % - 'High Gain'

        mode_true_GS_radio_antenna_selector % [string]
        % - TX
        % - RX
        
        % Optional (only for Link Margin Calculations)

        antenna_gain % [dB] gain of Earth receiver

        noise_temperature % [K] temperature noise

        beamwidth % [MHz] receiver beamwidth

        energy_bit_required % [dB] Minimum energy bit required

        line_loss % [dB] Loss due to pointing or others

        coding_gain % [dB] Coding gain


        %% [ ] Properties: Variables Computed Internally

        health % [integer] Health of sensor/actuator
        % - 0. Switched off
        % - 1. Switched on, works nominally

        flag_executive % [Boolean] Executive has told this sensor/actuator to do its job

        instantaneous_data_rate_transmitted % [kbps] : Data rate, in kilo bits per sec (kbps) due to TX

        instantaneous_data_rate_received % [kbps] : Data rate, in kilo bits per sec (kbps) due to RX (sum over all links received in this time step)

        flag_TX_this_time_step = 0 % [Boolean] : 1 if a link already transmits from this antenna in this time step (one transmitter per time step)

        latitude % [deg] between [-90 to 90]

        longitude % [deg] between [-180 to 180] (East is positive, West is negative)

        position % [km] position on Earth's surface

        min_elevation_angle % [deg] Minimum SC elevation above GS horizon for visibility (only used if latitude, longitude are given; default 10 deg)

        flag_Earth_from_solar_system = 0 % [Boolean] 1 if Earth is not the target, so Earth's position and rotation come from the solar system and SPICE

        data % Other useful data

        %% [ ] Properties: Storage Variables

        store
    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_GS_Radio_Antenna(init_data, mission, i_HW)

            if isfield(init_data, 'name')
                obj.name = init_data.name;
            else
                obj.name = ['GS Radio Antenna ',num2str(i_HW)];
            end

            obj.health = 1;
            obj.flag_executive = 0;

            obj.antenna_type = init_data.antenna_type;

            obj.mode_true_GS_radio_antenna_selector = init_data.mode_true_GS_radio_antenna_selector;
            
            if isfield(init_data, 'antenna_gain')

                obj.antenna_gain = init_data.antenna_gain; % [dB]
                obj.noise_temperature = init_data.noise_temperature; % [K]
                obj.beamwidth = init_data.beamwidth; % [MHz]
                obj.energy_bit_required = init_data.energy_bit_required; % [dB]
                obj.line_loss = init_data.line_loss; % [dB]
                obj.coding_gain = init_data.coding_gain; % [dB]

            end

            obj.instantaneous_data_rate_transmitted = 0; % [kbps]
            obj.instantaneous_data_rate_received = 0; % [kbps]

            if isfield(init_data, 'latitude') && isfield(init_data, 'longitude')
                obj.latitude = init_data.latitude; % [deg]
                obj.longitude = init_data.longitude; % [deg]

                if strcmp(mission.true_target{1}.name, 'Earth')
                    obj.position = cspice_latrec(mission.true_target{1}.radius, deg2rad(obj.longitude), deg2rad(obj.latitude))'; % [km]

                elseif mission.true_solar_system.index_Earth ~= 0
                    % Earth is not the target: use Earth from the solar system and its IAU_EARTH body-fixed frame
                    obj.flag_Earth_from_solar_system = 1;
                    obj.position = cspice_latrec(mission.true_solar_system.SS_body{mission.true_solar_system.index_Earth}.radius, deg2rad(obj.longitude), deg2rad(obj.latitude))'; % [km]
                    % Earth orientation for IAU_EARTH: load pck00011.tpc only if it is not loaded yet. True_Target_SPICE loads it
                    % before any body PCK; loading it again after a body PCK (e.g. enceladus_ssd_230702_v1.tpc) would replace that
                    % PCK's data and break its frame (SPICE(INSUFFICIENTANGLES) for IAU_ENCELADUS)
                    if ~cspice_bodfnd(399, 'PM')
                        cspice_furnsh(fullfile(fileparts(mfilename('fullpath')), '..', '..', 'MuSCAT_Supporting_Files', 'SPICE', 'pck00011.tpc'))
                    end
                end

                if isfield(init_data, 'min_elevation_angle')
                    obj.min_elevation_angle = init_data.min_elevation_angle; % [deg]
                else
                    obj.min_elevation_angle = 10; % [deg]
                end
            end



            if isfield(init_data, 'data')
                obj.data = init_data.data;
            else
                obj.data = [];
            end

            % Initialize Variables to store: flag_executive mode_TX_RX
            obj.store = [];

            obj.store.flag_executive = zeros(mission.storage.num_storage_steps, length(obj.flag_executive)); % [integer]
            obj.store.mode_TX_RX = zeros(mission.storage.num_storage_steps, 1); % [integer]
            obj.store.instantaneous_data_rate_transmitted = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_data_rate_transmitted)); % [kbps]
            obj.store.instantaneous_data_rate_received = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_data_rate_received)); % [kbps]

            % Update Storage
            obj = func_update_true_GS_radio_antenna_store(obj, mission);

            % Update Ground Station Class (Transmitted and Received)
            func_initialize_list_HW_data_transmitted(mission.true_ground_station, obj, mission);

            func_initialize_list_HW_data_received(mission.true_ground_station, obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_GS_radio_antenna_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.flag_executive(mission.storage.k_storage,:) = obj.flag_executive; % [integer]
                obj.store.instantaneous_data_rate_transmitted(mission.storage.k_storage,:) = obj.instantaneous_data_rate_transmitted; % [kbps]
                obj.store.instantaneous_data_rate_received(mission.storage.k_storage,:) = obj.instantaneous_data_rate_received; % [kbps]

                switch obj.mode_true_GS_radio_antenna_selector
                    case 'TX'
                        obj.store.mode_TX_RX(mission.storage.k_storage,1) = 1;
                    case 'RX'
                        obj.store.mode_TX_RX(mission.storage.k_storage,1) = 2;
                    otherwise
                        error('Should not reach here!')
                end

            end

        end

        %% [ ] Methods: Main
        % Update GS Radio Antenna

        function obj = func_main_true_GS_radio_antenna(obj, mission, i_HW)

            if (obj.flag_executive == 1) && (obj.health == 1)
                % TX or RX Data

                % Update Ground Station Class (Transmitted and Received)
                func_update_instantaneous_data_transmitted(mission.true_ground_station, obj, mission);

                func_update_instantaneous_data_received(mission.true_ground_station, obj, mission);

            else
                % Do nothing

            end

            % Update Storage
            obj = func_update_true_GS_radio_antenna_store(obj, mission);

            % Reset All Variables
            obj.flag_executive = 0;
            obj.flag_TX_this_time_step = 0;
            obj.instantaneous_data_rate_transmitted = 0; % [kbps]
            obj.instantaneous_data_rate_received = 0; % [kbps]

        end

        %% [ ] Methods: Check GS-SC Visibility
        % Check if SC is at least min_elevation_angle above this GS's horizon.
        % If GS position (latitude, longitude) is not given, SC is always visible.

        function [flag_visible, elevation_angle] = func_check_GS_SC_visibility(obj, mission, i_SC)

            if isempty(obj.position)
                flag_visible = 1;
                elevation_angle = 90; % [deg]
                return
            end

            if obj.flag_Earth_from_solar_system == 1
                Earth_rotation_matrix = cspice_pxform('IAU_EARTH', 'J2000', mission.true_time.date);
                Earth_position = mission.true_solar_system.SS_body{mission.true_solar_system.index_Earth}.position; % [km]
            else
                Earth_rotation_matrix = mission.true_target{1}.rotation_matrix;
                Earth_position = mission.true_target{1}.position; % [km]
            end

            this_GS_position = (Earth_rotation_matrix * obj.position')'; % [km] wrt Earth-centered J2000
            this_SC_position = mission.true_SC{i_SC}.true_SC_orbit_propagation.position - Earth_position; % [km] wrt Earth-centered J2000

            zenith_angle = func_angle_between_vectors( func_normalize_vec(this_GS_position)', func_normalize_vec(this_SC_position - this_GS_position)' ); % [rad]
            elevation_angle = 90 - rad2deg(zenith_angle); % [deg]

            flag_visible = double(elevation_angle >= obj.min_elevation_angle);

        end

    end
end

