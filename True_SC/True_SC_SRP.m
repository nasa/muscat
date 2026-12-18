%% Class: True_SC_SRP
% Tracks the Solar Radiation Pressure (SRP) effects on spacecraft.
% Flat-plate model with specular and diffuse reflection (Montenbruck & Gill, Satellite Orbits, 2000, eq. 3.75):
% F = -P A cos(theta) [ (1 - rho_s) s + 2 (rho_s cos(theta) + rho_d/3) n ], s = SC-to-Sun unit vector, n = outward normal.
% Applied only when the Sun is visible (True_SC_Orbit_Propagation.flag_visible_Sun); no self-shadowing between faces.

classdef True_SC_SRP < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_SRP_selector % [string] : SRP mode
        % - 'generic' : func_update_true_SC_SRP_generic
        % - 'mission specific' : func_update_true_SC_SRP_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        enable_SRP % [Boolean] : 1 = compute SRP, 0 = SRP off, from init_data.enable_SRP

        %% [ ] Properties: Variables Computed Internally

        disturbance_torque_SRP_body % [N m] : SRP torque about the SC center of mass in body frame B, summed over all lit faces #

        disturbance_force_SRP_inertial % [N] : SRP force in J2000, summed over all lit faces #

        num_faces % [integer] : Number of spacecraft body faces in face_data, after removing the faces covered by body-mounted solar panels #

        face_data % [struct] : Data for spacecraft body faces (fixed in body frame B), one element per face, with the fields below #
        % - reflectance_factor [-] : ∈ [0, 1] specular reflectivity rho_s of ith face (Face_reflectance_factor)
        % - diffuse_reflectance_factor [-] : ∈ [0, 1] diffuse reflectivity rho_d of ith face (Face_diffuse_reflectance_factor, Optional, default = 0)
        % - area [m^2] : Area of face
        % - orientation [unit vector] : Normal vector in body frame B
        % - location_center_of_pressure [m] : Center of pressure

        num_solar_panel_faces % [integer] : Number of solar panel faces (both sides of each 'passive_deployed' or 'active_deployed_gimballed' face, cell side only for 'body_mounted') #

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_SRP_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store % [struct] : Stored disturbance_torque_SRP_body and disturbance_force_SRP (the force in J2000), one row per storage step #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: set the enable flag, build face_data from the body shapes (removing the faces
        % covered by body-mounted solar panels), count the solar panel faces, and initialize the store
        function obj = True_SC_SRP(init_data, mission, i_SC)

            if isfield(init_data, 'mode_true_SC_SRP_selector')
                obj.mode_true_SC_SRP_selector = init_data.mode_true_SC_SRP_selector; % [string]
            else
                obj.mode_true_SC_SRP_selector = 'generic';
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

            % Initialize SRP enable flag
            obj.enable_SRP = init_data.enable_SRP;

            % Initialize disturbance vectors
            obj.disturbance_torque_SRP_body = zeros(1,3);
            obj.disturbance_force_SRP_inertial = zeros(1,3);

            % Process spacecraft body faces
            obj.num_faces = 0;
            obj.face_data = struct('reflectance_factor', {}, 'diffuse_reflectance_factor', {}, 'area', {}, 'orientation', {}, 'location_center_of_pressure', {});
            for i_shape = 1:length(mission.true_SC{i_SC}.true_SC_body.shape_model)
                shape_i = mission.true_SC{i_SC}.true_SC_body.shape_model{i_shape};

                for i_face = 1:size(shape_i.Faces,1)
                    obj.num_faces = obj.num_faces + 1;
                    obj.face_data(obj.num_faces).reflectance_factor = shape_i.Face_reflectance_factor(i_face);
                    if isfield(shape_i, 'Face_diffuse_reflectance_factor')
                        obj.face_data(obj.num_faces).diffuse_reflectance_factor = shape_i.Face_diffuse_reflectance_factor(i_face);
                    else
                        obj.face_data(obj.num_faces).diffuse_reflectance_factor = 0;
                    end
                    obj.face_data(obj.num_faces).area = shape_i.Face_area(i_face);
                    obj.face_data(obj.num_faces).orientation = shape_i.Face_normal(i_face,:);
                    obj.face_data(obj.num_faces).location_center_of_pressure = shape_i.Face_center(i_face,:);
                end
            end

            % Body faces covered by a body-mounted solar panel are replaced by the panel's solar cell side
            if isfield(mission.true_SC{i_SC}, 'true_SC_solar_panel')
                flag_covered = false(1, obj.num_faces);
                for i_SP = 1:length(mission.true_SC{i_SC}.true_SC_solar_panel)
                    SP = mission.true_SC{i_SC}.true_SC_solar_panel{i_SP};
                    if strcmp(SP.type, 'body_mounted')
                        for j = 1:size(SP.shape_model.Faces,1)
                            for i = 1:obj.num_faces
                                if (norm(obj.face_data(i).location_center_of_pressure - SP.shape_model.Face_center(j,:)) < 1e-6) && ...
                                        (abs(abs(dot(obj.face_data(i).orientation, SP.shape_model.Face_orientation_solar_cell_side)) - 1) < 1e-6)
                                    flag_covered(i) = true;
                                end
                            end
                        end
                    end
                end
                obj.face_data(flag_covered) = [];
                obj.num_faces = length(obj.face_data);
            end

            % Count solar panel faces (their data is read every time step, as gimballed panels can turn)
            obj.num_solar_panel_faces = 0;
            if isfield(mission.true_SC{i_SC}, 'true_SC_solar_panel')
                for i_SP = 1:length(mission.true_SC{i_SC}.true_SC_solar_panel)
                    SP = mission.true_SC{i_SC}.true_SC_solar_panel{i_SP};
                    if strcmp(SP.type, 'body_mounted')
                        obj.num_solar_panel_faces = obj.num_solar_panel_faces + size(SP.shape_model.Faces,1); % Solar cell side only
                    else
                        obj.num_solar_panel_faces = obj.num_solar_panel_faces + 2*size(SP.shape_model.Faces,1); % Both sides
                    end
                end
            end

            % Calculate SRP before first iteration of ADL
            % [BWT] Commented this out because it causes the SRP to be
            % double-counted in the first time step
            % obj.func_main_true_SC_SRP(mission, i_SC);

            % Initialize storage
            obj.store.disturbance_torque_SRP_body = zeros(mission.storage.num_storage_steps, length(obj.disturbance_torque_SRP_body));
            obj.store.disturbance_force_SRP = zeros(mission.storage.num_storage_steps, length(obj.disturbance_force_SRP_inertial));

            % Additional Mission-Specific SRP Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_SRP_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_SRP', obj.mode_selector_name, 'SRP');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_SRP_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission, i_SC);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional SRP constructor mode not defined!')
            end

        end

        %% [ ] Methods: Store
        % Store the SRP torque and force at the current storage index, if Storage flags this time step for storage
        function obj = func_update_true_SC_SRP_store(obj, mission)
            if mission.storage.flag_store_this_time_step == 1
                obj.store.disturbance_torque_SRP_body(mission.storage.k_storage,:) = obj.disturbance_torque_SRP_body;
                obj.store.disturbance_force_SRP(mission.storage.k_storage,:) = obj.disturbance_force_SRP_inertial;

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_SRP_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end
        end

        %% [ ] Methods: Solar Panel Face Data
        % Current solar panel faces, read from each panel's shape model (so a gimballed panel's orientation is
        % up to date). Both sides of each face, or the solar cell side only for 'body_mounted' panels.
        % Called every main loop time step by func_main_true_SC_SRP
        function SP_face_data = func_get_solar_panel_face_data(obj, mission, i_SC)

            SP_face_data = struct('reflectance_factor', {}, 'diffuse_reflectance_factor', {}, 'area', {}, 'orientation', {}, 'location_center_of_pressure', {});
            idx = 0;
            for i_SP = 1:length(mission.true_SC{i_SC}.true_SC_solar_panel)
                SP = mission.true_SC{i_SC}.true_SC_solar_panel{i_SP};

                if strcmp(SP.type, 'body_mounted')
                    sides = 1; % Solar cell side only
                else
                    sides = [1 2]; % Both sides
                end

                for this_side = sides
                    for j = 1:size(SP.shape_model.Faces,1)
                        idx = idx + 1;
                        if this_side == 1
                            % Solar cell side
                            SP_face_data(idx).reflectance_factor = SP.shape_model.Face_reflectance_factor_solar_cell_side(j);
                            if isfield(SP.shape_model, 'Face_diffuse_reflectance_factor_solar_cell_side')
                                SP_face_data(idx).diffuse_reflectance_factor = SP.shape_model.Face_diffuse_reflectance_factor_solar_cell_side(j);
                            else
                                SP_face_data(idx).diffuse_reflectance_factor = 0;
                            end
                            SP_face_data(idx).orientation = SP.shape_model.Face_orientation_solar_cell_side;
                        else
                            % Opposite side
                            SP_face_data(idx).reflectance_factor = SP.shape_model.Face_reflectance_factor_opposite_side(j);
                            if isfield(SP.shape_model, 'Face_diffuse_reflectance_factor_opposite_side')
                                SP_face_data(idx).diffuse_reflectance_factor = SP.shape_model.Face_diffuse_reflectance_factor_opposite_side(j);
                            else
                                SP_face_data(idx).diffuse_reflectance_factor = 0;
                            end
                            SP_face_data(idx).orientation = -SP.shape_model.Face_orientation_solar_cell_side;
                        end
                        SP_face_data(idx).area = SP.shape_model.Face_area(j);
                        SP_face_data(idx).location_center_of_pressure = SP.shape_model.Face_center(j,:);
                    end
                end
            end
        end

        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_SRP_generic), or the mission-specific update
        % (func_update_true_SC_SRP_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_SRP(obj, mission, i_SC)

            switch obj.mode_true_SC_SRP_selector

                case 'generic'
                    obj = func_update_true_SC_SRP_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_SRP_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_SRP_store(obj, mission);

                otherwise
                    error('SRP mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Update SRP Disturbance Force and Torque (zero when the Sun is not visible). Called every main loop
        % time step, before the orbit propagation
        function obj = func_update_true_SC_SRP_generic(obj, mission, i_SC)

            % Reset disturbance terms
            obj.disturbance_torque_SRP_body = [0 0 0];
            obj.disturbance_force_SRP_inertial = [0 0 0];

            if (obj.enable_SRP == 1) && (mission.true_SC{i_SC}.true_SC_orbit_propagation.flag_visible_Sun == 1)

                % Sun direction, the same for every face (sunlight is parallel across the SC)
                SC_sun_inertial = (mission.true_solar_system.SS_body{mission.true_solar_system.index_Sun}.position - ...
                    mission.true_SC{i_SC}.true_SC_orbit_propagation.position)'; % [km]
                SC_sun_normalized_inertial = SC_sun_inertial/norm(SC_sun_inertial);

                % Solar radiation pressure at the SC
                SRP_pressure = (mission.true_solar_system.solar_constant_AU / mission.true_solar_system.light_speed) * ...
                    (mission.true_solar_system.AU_distance / norm(SC_sun_inertial))^2; % [N/m^2]

                % Current faces (spacecraft body + solar panels)
                all_face_data = obj.face_data;
                if obj.num_solar_panel_faces > 0
                    all_face_data = [all_face_data, func_get_solar_panel_face_data(obj, mission, i_SC)];
                end

                for i = 1:length(all_face_data)

                    % Get face data
                    face_i_body = all_face_data(i).orientation';
                    faceCP_sc_body = all_face_data(i).location_center_of_pressure';
                    face_area = all_face_data(i).area;
                    face_reflectance_factor = all_face_data(i).reflectance_factor; % specular
                    face_diffuse_reflectance_factor = all_face_data(i).diffuse_reflectance_factor;

                    SC_face_normal_inertial = mission.true_SC{i_SC}.true_SC_adc.rotation_matrix * face_i_body;
                    SC_face_normal_normalized_inertial = SC_face_normal_inertial/norm(SC_face_normal_inertial);

                    % Cosine of the incidence angle
                    cos_incidence = dot(SC_face_normal_normalized_inertial, SC_sun_normalized_inertial);

                    % Calculate force and torque if face is illuminated
                    if cos_incidence > 0
                        % Force: absorbed and specularly reflected light push along -Sun, reflected light along -normal
                        F_SRP_vector_J2000 = -SRP_pressure * face_area * cos_incidence * ( ...
                            (1 - face_reflectance_factor) * SC_sun_normalized_inertial + ...
                            2 * (face_reflectance_factor * cos_incidence + face_diffuse_reflectance_factor/3) * SC_face_normal_normalized_inertial); % [N]

                        % Torque calculation
                        force_on_surface_at_cp_body = (mission.true_SC{i_SC}.true_SC_adc.rotation_matrix)' * F_SRP_vector_J2000;
                        this_face_lever_arm_body = faceCP_sc_body - mission.true_SC{i_SC}.true_SC_body.location_COM';
                        this_face_torque_body = cross(this_face_lever_arm_body, force_on_surface_at_cp_body);

                        % Accumulate disturbances
                        obj.disturbance_torque_SRP_body = obj.disturbance_torque_SRP_body + this_face_torque_body';

                        obj.disturbance_force_SRP_inertial = obj.disturbance_force_SRP_inertial + F_SRP_vector_J2000';
                    end
                end

                % Update disturbance Force and Torque
                mission.true_SC{i_SC}.true_SC_orbit_propagation.disturbance_force = mission.true_SC{i_SC}.true_SC_orbit_propagation.disturbance_force + obj.disturbance_force_SRP_inertial;
                mission.true_SC{i_SC}.true_SC_adc.disturbance_torque = mission.true_SC{i_SC}.true_SC_adc.disturbance_torque + obj.disturbance_torque_SRP_body;

            else
                % Don't do anything! (SRP disabled, or SC in eclipse)
            end



            % Update storage
            obj = func_update_true_SC_SRP_store(obj, mission);
        end
    end
end
