%% Class: True_SC_Solar_Panel
% One flat solar panel of the SC. Each time step it computes the power generated from the Sun incidence angle on its
% solar cell side (true SC attitude), the solar flux at the SC (inverse square of the Sun distance), its face area,
% packing fraction and cell efficiency; no power in eclipse or when switched off. Reports its power and data to
% True_SC_Power and True_SC_Data_Handling. Its mass, COM and inertia (uniform thin plate, computed once from the
% vertices) are added to the SC by True_SC_Body; its faces are used by True_SC_SRP.
% The panel is fixed in the body frame B: a mission may rotate Face_orientation_solar_cell_side during the run, but
% the vertices, face centers and mass properties do not move with it

classdef True_SC_Solar_Panel < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_solar_panel_selector % [string] : Solar Panel mode
        % - 'generic' : func_update_true_SC_solar_panel_generic
        % - 'mission specific' : func_update_true_SC_solar_panel_<mode_selector_name>, then the store (that function
        %   must itself report the power and data to True_SC_Power and True_SC_Data_Handling, as the generic update does)
        % (Optional, default = 'generic')

        instantaneous_power_consumed % [Watts] : Instantaneous power consumed (irrespective of whether it is generating power or not)

        instantaneous_data_rate_generated % [kbps] : Data rate generated during current time step, in kilo bits (kb) per sec

        instantaneous_data_type = 0 % 0 = Data rate, 1 = Data per sample 
                                    % used to avoid calling isprop() every time
                                    % step to determine if using instantaneous_data_rate_generated or
                                    % instantaneous_data_generated_per_sample, which is slow

        mass % [kg] : Mass of this solar panel, added to the SC at shape_model.r_CM with its thin-plate inertia (Optional, default = 0)

        shape_model % : Shape model of Solar Panel
        % - Vertices [m] : Position of vertices in body frame B
        % - Faces : Triplet of vertex indices define a face
        % - Face_reflectance_factor_solar_cell_side : ∈ [0, 1] for ith face (used for SRP)
        % - Face_reflectance_factor_opposite_side : ∈ [0, 1] for ith face (used for SRP)
        % - Face_orientation_solar_cell_side [unit vector] : Normal vector of the solar cell side in body frame B, one
        %   for all the faces (must have unit length; a warning is shown if a face is not perpendicular to it)
        % - # Face_center [m] : Center of each Face
        % - # Face_area [m^2] : Area of each face
        % - # Face_total_area [m^2] : Total area of all the faces (used for the power and SRP)
        % - type [string] : Shape type, e.g. 'cuboid' (Optional, not used: the mass properties are computed from the vertices)
        % - # r_CM [m] : COM of the panel in body frame B (area-weighted center of the faces)
        % - # I_through_r_CM [m^2] : Inertia matrix of the panel about r_CM, divided by its mass (uniform thin plate over the faces)

        type % [string] : Solar panel type (only used by True_SC_SRP: 'body_mounted' or not)
        % 'body_mounted' : Stuck to SC side (only solar cell side is used for SRP, and it replaces the body face below it)
        % 'passive_deployed' : Passively deployed (both sides are used for SRP)
        % 'active_deployed_gimballed' : Actively gimballed (same as 'passive_deployed': no gimbal is modeled in this class)

        packing_fraction % [float] ∈ [0, 1] Packing fraction of solar cells in solar panel

        solar_cell_efficiency % [float] ∈ [0, 1] Efficiency of each solar cell


        %% [ ] Properties: Variables Computed Internally

        name % [string] : Name of the panel, from init_data.name (Optional, default = 'Solar Panel <i_HW>')

        health % [integer] Health of sensor/actuator
        % - 0. Switched off
        % - 1. Switched on, works nominally

        temperature % [deg C] : Temperature of sensor/actuator (set to 10, not used)

        instantaneous_power_generated % [Watts] : Instantaneous power produced by this solar panel

        maximum_power % [Watts] : Maximum power that could have been produced by this solar panel if the Sun was exactly along the panel's orientation (0 in eclipse or when switched off)

        Sun_incidence_angle % [deg] : Angle between Sun vector and Face_orientation_solar_cell_side (inf in eclipse or when switched off)

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_solar_panel_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Solar_Panel(init_data, mission, i_SC, i_HW)

            if isfield(init_data, 'mode_true_SC_solar_panel_selector')
                obj.mode_true_SC_solar_panel_selector = init_data.mode_true_SC_solar_panel_selector; % [string]
            else
                obj.mode_true_SC_solar_panel_selector = 'generic';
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
                obj.name = ['Solar Panel ',num2str(i_HW)];
            end
            
            obj.health = 1;
            obj.temperature = 10; % [deg C]

            obj.instantaneous_power_consumed = init_data.instantaneous_power_consumed; % [W]
            obj.instantaneous_data_rate_generated = init_data.instantaneous_data_rate_generated; % [kbps]

            % Initialize Shape
            obj.shape_model = init_data.shape_model;

            % The solar cell side normal must be a unit vector (it is used as one for the power and SRP)
            if abs(norm(obj.shape_model.Face_orientation_solar_cell_side) - 1) > 1e-6
                error([obj.name, ': shape_model.Face_orientation_solar_cell_side must be a unit vector!'])
            end

            % Face centers and areas (half the norm of the cross product of two edges)
            V1 = obj.shape_model.Vertices(obj.shape_model.Faces(:,1),:);
            V2 = obj.shape_model.Vertices(obj.shape_model.Faces(:,2),:);
            V3 = obj.shape_model.Vertices(obj.shape_model.Faces(:,3),:);
            Face_cross = cross(V2 - V1, V3 - V1, 2);
            obj.shape_model.Face_center = (V1 + V2 + V3)/3; % [m]
            obj.shape_model.Face_area = 0.5*vecnorm(Face_cross, 2, 2); % [m^2]
            obj.shape_model.Face_total_area = sum(obj.shape_model.Face_area); % [m^2]

            % One normal is used for all the faces, so each face should be perpendicular to it (within 1 deg)
            flag_face = obj.shape_model.Face_area > 1e-12*max(obj.shape_model.Face_total_area, eps);
            cos_face = abs(Face_cross(flag_face,:) * obj.shape_model.Face_orientation_solar_cell_side(:)) ./ (2*obj.shape_model.Face_area(flag_face));
            if any(cos_face < cosd(1))
                disp([obj.name, ': ', num2str(sum(cos_face < cosd(1))), ' face(s) not perpendicular to Face_orientation_solar_cell_side (up to ', num2str(acosd(min(cos_face)), 3), ' deg); the power and SRP use Face_orientation_solar_cell_side for all faces'])
            end

            % COM and inertia per unit mass, exact for any triangulated panel and orientation (a flat panel is a uniform
            % thin plate: its mass is spread over the face area)
            [obj.shape_model.r_CM, obj.shape_model.I_through_r_CM] = func_compute_shape_mass_properties(obj.shape_model.Vertices, obj.shape_model.Faces); % [m], [m^2]

            if isfield(init_data, 'mass') && ~isempty(init_data.mass)
                obj.mass = init_data.mass; % [kg]
            else
                obj.mass = 0; % [kg]
            end
            if ~(isscalar(obj.mass) && isnumeric(obj.mass) && isfinite(obj.mass) && obj.mass >= 0)
                error([obj.name, ': mass must be a finite number >= 0 [kg]!'])
            end

            obj.packing_fraction = init_data.packing_fraction;

            obj.type = init_data.type;

            obj.solar_cell_efficiency = init_data.solar_cell_efficiency;

            if ~(obj.packing_fraction >= 0 && obj.packing_fraction <= 1)
                error([obj.name, ': packing_fraction must be in [0, 1]!'])
            end
            if ~(obj.solar_cell_efficiency >= 0 && obj.solar_cell_efficiency <= 1)
                error([obj.name, ': solar_cell_efficiency must be in [0, 1]!'])
            end

            obj.instantaneous_power_generated = 0; % [W]

            obj.maximum_power = 0; % [W]

            obj.Sun_incidence_angle = 180; % [deg]

            obj = func_update_SP_instantaneous_power_generated(obj, mission, i_SC);

            % Initialize Variables to store: instantaneous_power_generated maximum_power Sun_incidence_angle
            obj.store = [];

            obj.store.instantaneous_power_generated = zeros(mission.storage.num_storage_steps, length(obj.instantaneous_power_generated));
            obj.store.maximum_power = zeros(mission.storage.num_storage_steps, length(obj.maximum_power));
            obj.store.Sun_incidence_angle = zeros(mission.storage.num_storage_steps, length(obj.Sun_incidence_angle));

            % Additional Mission-Specific Solar Panel Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_solar_panel_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_solar_panel', obj.mode_selector_name, 'Solar Panel');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_solar_panel_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC, i_HW);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional Solar Panel constructor mode not defined!')
            end

            obj = func_update_true_SC_SP_store(obj, mission);

            % Update SC Power Class
            func_initialize_list_HW_energy_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);
            func_initialize_list_HW_energy_generated(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update SC Data Handling Class
            func_initialize_list_HW_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

            % Update SC Body: add this panel's mass and inertia at the first body update (func_update_SC_body_mass)
            mission.true_SC{i_SC}.true_SC_body.flag_update_SC_body_total_mass_COM_MI = 1;

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_SP_store(obj, mission)

            if mission.storage.flag_store_this_time_step == 1
                obj.store.instantaneous_power_generated(mission.storage.k_storage,:) = obj.instantaneous_power_generated; % [W]
                obj.store.maximum_power(mission.storage.k_storage,:) = obj.maximum_power; % [W]
                obj.store.Sun_incidence_angle(mission.storage.k_storage,:) = obj.Sun_incidence_angle; % [deg]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_solar_panel_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end

        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_solar_panel_generic), or the mission-specific update
        % (func_update_true_SC_solar_panel_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_solar_panel(obj, mission, i_SC)

            switch obj.mode_true_SC_solar_panel_selector

                case 'generic'
                    obj = func_update_true_SC_solar_panel_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_solar_panel_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_SP_store(obj, mission);

                otherwise
                    error('Solar Panel mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Update SP's instantaneous_power_generated
        function obj = func_update_true_SC_solar_panel_generic(obj, mission, i_SC)

            obj = func_update_SP_instantaneous_power_generated(obj, mission, i_SC);

            obj = func_update_true_SC_SP_store(obj, mission);

            % Update Power Generated Consumed
            func_update_instantaneous_power_consumed(mission.true_SC{i_SC}.true_SC_power, obj, mission);
            func_update_instantaneous_power_generated(mission.true_SC{i_SC}.true_SC_power, obj, mission);

            % Update Data Generated
            func_update_instantaneous_data_generated(mission.true_SC{i_SC}.true_SC_data_handling, obj, mission);

        end


        %% [ ] Methods: Instantaneous Power Generated
        % Update SP's maximum_power, Sun_incidence_angle and instantaneous_power_generated (cosine law, inverse
        % square of the Sun distance; 0 in eclipse or when switched off)

        function obj = func_update_SP_instantaneous_power_generated(obj, mission, i_SC)

            if (obj.health == 1) && (mission.true_SC{i_SC}.true_SC_orbit_propagation.flag_visible_Sun == 1)

                Sun_vector = mission.true_solar_system.SS_body{mission.true_solar_system.index_Sun}.position - mission.true_SC{i_SC}.true_SC_orbit_propagation.position; % [km]
                
                Sun_vector_normalized = func_normalize_vec(Sun_vector); % [unit vector]

                obj.Sun_incidence_angle = real(acosd(dot(Sun_vector_normalized', mission.true_SC{i_SC}.true_SC_adc.rotation_matrix * obj.shape_model.Face_orientation_solar_cell_side'))); % [deg]

                obj.maximum_power = mission.true_solar_system.solar_constant_AU * (mission.true_solar_system.AU_distance/norm(Sun_vector))^2 * obj.shape_model.Face_total_area * obj.packing_fraction * obj.solar_cell_efficiency; % [W]

                if obj.Sun_incidence_angle <= 90 % [deg]

                    obj.instantaneous_power_generated = obj.maximum_power * cosd(obj.Sun_incidence_angle); % [W]

                else
                    % No power generated
                    obj.instantaneous_power_generated = 0; % [W]
                    
                end

            else
                % Unhealthy Solar Panel, or SC in eclipse

                obj.maximum_power = 0; % [W]

                obj.instantaneous_power_generated = 0; % [W]

                obj.Sun_incidence_angle = inf; % [deg]

            end

        end

        

    end
end

