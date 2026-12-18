%% Class: True_SC_Body
% Tracks the SC Body: shape model, total mass, center of mass (COM) and moment of inertia (MI). Read by the orbit
% propagation, attitude dynamics, thrusters, SRP and gravity gradient. In 'update' mode the mass properties are summed
% from the parts (shapes, supplement, and the mass of every sensor and actuator, fuel tanks wet); in 'given' mode they
% are taken from init_data. Hardware without a location is taken to be at the SC COM: its mass is added to total_mass
% only, not to the COM or MI sums

classdef True_SC_Body < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        mode_true_SC_body_selector % [string] : SC Body mode
        % - 'generic' : func_update_true_SC_body_generic
        % - 'mission specific' : func_update_true_SC_body_<mode_selector_name>, then the store
        % (Optional, default = 'generic')

        name % [string] : Name of the SC, from init_data.name (Optional, default = 'SC <init_data.i_SC>', or 'SC')

        mass % : Mass of the SC
        % – # dry : Dry mass of the SC, one cell per shape in shape_model (from shape_model{i}.mass), that doesn't change position/attitude
        % - - mass [kg] : Actual mass
        % - - location [m] : Location of this mass in body frame B
        % - - MI_over_m [m^2] : Inertia about its own COM divided by its mass, computed once during initialization (NOTE: NOT MULTIPLIED BY MASS)

        % – supplement : Positive/negative mass that is added/removed from the SC (e.g. sample collection or projectile), cells with the same fields as dry, from init_data.mass.supplement (Optional)

        % – # hardware : Mass of every sensor and actuator (all True_SC_* hardware with a mass property; fuel tanks with
        % their wet mass), read by func_update_SC_body_mass. One cell per object, with the fields of dry, plus
        % - - name [string] : Name of the object
        % - - class [string] : Field of mission.true_SC{i_SC} it comes from, e.g. 'true_SC_reaction_wheel'
        % - - flag_location_at_COM [Boolean] : 1 if no location was given: added to total_mass only (at the SC COM)
        % Solar panels are at their shape COM with their thin-plate MI_over_m; all other hardware are point masses

        total_mass % [kg] : Total mass of the SC (from init_data.total_mass in 'given' COM mode, else computed)

        mode_COM_selector % [string] : How total_mass and location_COM are set
        % - 'given' : Taken from init_data.total_mass and init_data.location_COM, and never updated (not even when fuel is used)
        % - 'update' : Computed from the parts, and updated when a part changes (e.g. fuel used)

        location_COM % [m] : COM of the SC in body frame B (from init_data.location_COM in 'given' COM mode, else computed)

        shape_model % [cell] : Cell of SC shape models (triangulated, of uniform density)
        % – Vertices [m] : Position of vertices in body frame B
        % – Faces [integer] : Triplet of vertex indices define a face
        % – Face_reflectance_factor in [0, 1] : Used for ith face (used for SRP)
        % - mass [kg] : Dry mass of this shape (needed in 'update' mode)
        % - type [string] : Shape type, e.g. 'cuboid' (Optional, not used: the mass properties are computed from the vertices)
        % - # r_CM [m] : COM of this shape
        % - # I_through_r_CM [m^2] : Inertia matrix of this shape about its COM, divided by its mass
        % - # Face_center [m] : Center of each Face
        % – # Face_normal [unit vector] : Outward normal of each face, out of each closed part of the shape (used for SRP)
        % - # Face_area [m^2] : Area of each face

        mode_MI_selector % [string] : How total_MI is set
        % - 'given' : Taken from init_data.total_MI, and never updated (not even when fuel is used)
        % - 'update' : Computed from the parts about location_COM, and updated when a part changes (e.g. fuel used)

        total_MI % [kg m^2] : Total MI of the SC about location_COM, in body frame B (from init_data.total_MI in 'given' MI mode, else computed)

        num_hardware_exists % Data structure that denotes if a hardware exists on a SC or not (1 >= HW exists, 0 = It doesn t exist)
        % Initialized to zero using init_num_hardware_exists.m file
        % - num_onboard_clock [integer]
        % - num_sun_sensor [integer]
        % - num_star_tracker [integer]
        % - num_imu [integer]
        % - num_RCS_thruster [integer]
        % - num_reaction_wheel [integer]
        % - num_magnetorquer [integer]
        % - num_camera [integer]
        % - num_telescope [integer]
        % - num_chemical_thruster [integer]
        % - num_ep_thruster [integer]
        % - num_solar_panel [integer]
        % - num_RPS [integer]
        % - num_battery [integer]
        % - num_PDC [integer]
        % - num_radio_antenna [integer]
        % - num_communication_link [integer]
        % - num_onboard_memory [integer]
        % - num_science_radar [integer]
        % - num_science_altimeter [integer]
        % - num_science_telescope [integer]
        % - num_science_camera [integer]
        % - num_generic_sensor [integer]
        % - num_science_processor [integer]
        % - num_fuel_tank [integer]
        % - num_onboard_computer [integer]
        % - num_remote_sensing [integer]

        rgb_color % [string] Used for plotting


        %% [ ] Properties: Variables Computed Internally

        flag_update_SC_body_total_mass_COM_MI % [Boolean] : 1 if the 'update' mass properties should be computed again at the next body update (set by every hardware constructor and by the fuel tanks when their fuel changes) #

        data % [struct] : Other useful mission-specific data, from init_data.data (Optional, default = [])

        mode_selector_name % [string] : Suffix of the mission-specific functions, from init_data.mode_selector_name (Optional, default = mission.name with spaces replaced by '_')

        flag_mission_specific_storage_variables_exists % [Boolean] : 1 if func_update_true_SC_body_store_<mode_selector_name> exists ('mission specific' mode only) #

        %% [ ] Properties: Storage Variables

        store

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class

        function obj = True_SC_Body(init_data, mission)

            if isfield(init_data, 'mode_true_SC_body_selector')
                obj.mode_true_SC_body_selector = init_data.mode_true_SC_body_selector; % [string]
            else
                obj.mode_true_SC_body_selector = 'generic';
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
            elseif isfield(init_data, 'i_SC')
                obj.name = ['SC ',num2str(init_data.i_SC)];
            else
                obj.name = 'SC';
            end

            if isfield(init_data, 'rgb_color')
                obj.rgb_color = init_data.rgb_color;
            else
                obj.rgb_color = 'Cyan';
            end

            % mass
            obj.mass = [];
            obj.mass.dry{1}.mass = 0; % [kg]
            obj.mass.dry{1}.location = [0 0 0]; % [m]
            obj.mass.dry{1}.MI_over_m = zeros(3,3); % [m^2]

            if isfield(init_data, 'mass') && isfield(init_data.mass, 'supplement')
                obj.mass.supplement = init_data.mass.supplement;
            else
                obj.mass.supplement{1}.mass = 0;
                obj.mass.supplement{1}.location = [0 0 0]; % [m]
                obj.mass.supplement{1}.MI_over_m = zeros(3,3); % [m^2]
            end

            obj.mass.hardware = {}; % filled by func_update_SC_body_mass

            obj.mode_COM_selector = init_data.mode_COM_selector;

            % shape model
            obj.shape_model = init_data.shape_model;

            % COM and inertia per unit mass of each shape, of uniform density, from its triangles, in any orientation
            % (closed parts are exact solids, open non-flat parts their convex hull, a flat shape a thin shell)
            for i_shape = 1:length(obj.shape_model)
                [r_CM, I_through_r_CM, flag_solid, num_part_approximated] = func_compute_shape_mass_properties(obj.shape_model{i_shape}.Vertices, obj.shape_model{i_shape}.Faces);
                if ~flag_solid
                    disp([obj.name, ' Body shape ', num2str(i_shape), ': flat, so its mass is spread over its faces (thin shell)'])
                elseif num_part_approximated > 0
                    disp([obj.name, ' Body shape ', num2str(i_shape), ': ', num2str(num_part_approximated), ' open part(s) replaced by their convex hull for the mass properties'])
                end
                obj.shape_model{i_shape}.r_CM = r_CM; % [m]
                obj.shape_model{i_shape}.I_through_r_CM = I_through_r_CM; % [m^2]
            end

            % 'given': total mass and COM from init_data, never updated. 'update': computed below from the parts
            if strcmp(obj.mode_COM_selector, 'given')
                obj.total_mass = init_data.total_mass; % [kg]
                obj.location_COM = init_data.location_COM; % [m]
            elseif strcmp(obj.mode_COM_selector, 'update')
                obj.total_mass = 0; % [kg]
                obj.location_COM = [0 0 0]; % [m]
            else
                error('SC Body COM mode not defined!')
            end

            % Face center, outward normal and area of each face (used by True_SC_SRP)
            for i_shape = 1:length(obj.shape_model)

                shape = obj.shape_model{i_shape};
                V1 = shape.Vertices(shape.Faces(:,1),:); V2 = shape.Vertices(shape.Faces(:,2),:); V3 = shape.Vertices(shape.Faces(:,3),:);

                obj.shape_model{i_shape}.Face_center = (V1 + V2 + V3)/3; % [m]
                % Outward normal: out of each closed part of the shape (any shape); centroid rule for open or flat parts
                obj.shape_model{i_shape}.Face_normal = func_compute_shape_face_normals(shape.Vertices, shape.Faces); % [unit vector]
                obj.shape_model{i_shape}.Face_area = 0.5*vecnorm(cross(V2 - V1, V3 - V1, 2), 2, 2); % [m^2]
            end

            % Add all HW on SC
            obj.num_hardware_exists = init_data.num_hardware_exists;

            % Moment of Intertia
            obj.mode_MI_selector = init_data.mode_MI_selector;

            if strcmp(obj.mode_MI_selector, 'given')
                obj.total_MI = init_data.total_MI; % [kg m^2] never updated
            elseif strcmp(obj.mode_MI_selector, 'update')
                obj.total_MI = zeros(3,3); % [kg m^2] computed below from the parts
            else
                error('SC Body MI mode not defined!')
            end

            % Compute dry mass (needed when the mass/COM or the MI is computed from the parts)
            if ~strcmp(obj.mode_COM_selector, 'given') || ~strcmp(obj.mode_MI_selector, 'given')
   
                for i_shape = 1:length(obj.shape_model)
                    obj.mass.dry{i_shape}.mass = obj.shape_model{i_shape}.mass; % [kg]
                    obj.mass.dry{i_shape}.location = obj.shape_model{i_shape}.r_CM; % [m]
                    obj.mass.dry{i_shape}.MI_over_m = obj.shape_model{i_shape}.I_through_r_CM; % [m^2]
                end
    
                % Compute total mass and COM and MI
                obj = func_update_SC_body_total_mass_COM_MI(obj);
            end
            
            % Reset Flag
            obj.flag_update_SC_body_total_mass_COM_MI = 0;

            % Initialize Variables to store: total_mass location_COM total_MI
            obj.store = [];

            obj.store.total_mass = zeros(mission.storage.num_storage_steps, length(obj.total_mass));
            obj.store.location_COM = zeros(mission.storage.num_storage_steps, length(obj.location_COM));
            obj.store.total_MI = zeros(mission.storage.num_storage_steps, 9);

            % Additional Mission-Specific SC Body Variables
            obj.flag_mission_specific_storage_variables_exists = false;
            switch obj.mode_true_SC_body_selector

                case 'mission specific'
                    [flag_constructor_exists, obj.flag_mission_specific_storage_variables_exists] = func_check_mission_specific_functions('true_SC_body', obj.mode_selector_name, 'SC Body');

                    if flag_constructor_exists
                        func_name = ['func_true_SC_body_constructor_', obj.mode_selector_name];
                        this_func_handle = str2func(func_name);
                        obj = this_func_handle(obj, init_data, mission);
                    end

                case {'generic'}
                    % Do nothing!

                otherwise
                    disp('Additional SC Body constructor mode not defined!')
            end

            obj = func_update_true_SC_body_store(obj, mission);

        end

        %% [ ] Methods: Store
        % Update the store variable

        function obj = func_update_true_SC_body_store(obj, mission)
            if mission.storage.flag_store_this_time_step == 1
                obj.store.total_mass(mission.storage.k_storage,:) = obj.total_mass; % [kg]
                obj.store.location_COM(mission.storage.k_storage,:) = obj.location_COM; % [m]
                obj.store.total_MI(mission.storage.k_storage,:) = reshape(obj.total_MI,1,9); % [kg m^2]

                % Additional Mission-Specific Storage Variables
                if obj.flag_mission_specific_storage_variables_exists
                    func_name = ['func_update_true_SC_body_store_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission);
                end
            end
        end


        %% [ ] Methods: Main
        % Run the generic update (func_update_true_SC_body_generic), or the mission-specific update
        % (func_update_true_SC_body_<mode_selector_name>) followed by the store. Called every main loop time step
        function obj = func_main_true_SC_body(obj, mission, i_SC)

            switch obj.mode_true_SC_body_selector

                case 'generic'
                    obj = func_update_true_SC_body_generic(obj, mission, i_SC);

                case 'mission specific'
                    func_name = ['func_update_true_SC_body_', obj.mode_selector_name];
                    this_func_handle = str2func(func_name);
                    obj = this_func_handle(obj, mission, i_SC);

                    % Update Storage
                    obj = func_update_true_SC_body_store(obj, mission);

                otherwise
                    error('SC Body mode not defined!')
            end

        end

        %% [ ] Methods: Generic Update
        % Main function
        function obj = func_update_true_SC_body_generic(obj, mission, i_SC)

            % First update the hardware masses if needed
            if obj.flag_update_SC_body_total_mass_COM_MI == 1
                % Update the hardware mass list first
                obj = func_update_SC_body_mass(obj, mission, i_SC);
                
                % Then compute total mass and COM and MI
                obj = func_update_SC_body_total_mass_COM_MI(obj);

                % Reset Flag (set again by a fuel tank when its fuel changes)
                obj.flag_update_SC_body_total_mass_COM_MI = 0;
            end

            % Update Store
            obj = func_update_true_SC_body_store(obj, mission);
            
        end


        %% [ ] Methods: Update Total Mass, COM, MI
        % Sum the parts (dry, supplement, hardware) into total_mass and location_COM ('update' COM mode) and total_MI
        % ('update' MI mode, about location_COM, parallel axis theorem). A hardware mass without a location
        % (flag_location_at_COM = 1) is taken to be at the SC COM: it is added to total_mass only, so it moves neither
        % the COM nor the MI. Quantities in 'given' mode are not touched. Called by the constructor, by
        % func_update_true_SC_body_generic when the flag is set, and by mission files

        function obj = func_update_SC_body_total_mass_COM_MI(obj)

            all_mass = [obj.mass.dry(:); obj.mass.supplement(:); obj.mass.hardware(:)];
            flag_at_COM = cellfun(@(x) isfield(x, 'flag_location_at_COM') && x.flag_location_at_COM == 1, all_mass);
            m = cellfun(@(x) x.mass, all_mass); % [kg]

            % Update Total Mass and COM
            if strcmp(obj.mode_COM_selector, 'update')

                obj.total_mass = sum(m); % [kg]

                % COM from the masses with a location (kept at the last value if they sum to 0)
                m_located = sum(m(~flag_at_COM)); % [kg]
                if m_located ~= 0
                    first_moment = [0 0 0]; % [kg m]
                    for i = find(~flag_at_COM(:))'
                        first_moment = first_moment + m(i) * all_mass{i}.location; % [kg m]
                    end
                    obj.location_COM = first_moment / m_located; % [m]
                end

            end

            % Update MI
            if strcmp(obj.mode_MI_selector, 'update')

                obj.total_MI = zeros(3,3); % [kg m^2]

                for i = find(~flag_at_COM(:))'

                    % Displacement vector from the part's COM to the SC COM
                    r_CM_i = obj.location_COM - all_mass{i}.location;

                    % Parallel Axis Theorem: I_cm_sc = I_cm_part + m * (r' * r * I_3 - r * r')
                    I_i = (m(i) * all_mass{i}.MI_over_m) + (m(i) * ( (r_CM_i * r_CM_i' * eye(3)) - (r_CM_i' * r_CM_i)));

                    % Add inertia matrix to the total inertia matrix
                    obj.total_MI = obj.total_MI + I_i;

                end

            end

        end



        %% [ ] Methods: Update Mass
        % Fill the hardware mass list from every True_SC_* hardware object of this SC that has a mass property: name,
        % mass, location and flag_location_at_COM of each (solar panels at their shape COM with their thin-plate
        % inertia; fuel tanks with their wet mass, dry_mass + instantaneous_fuel_mass). Called by
        % func_update_true_SC_body_generic when the flag is set

        function obj = func_update_SC_body_mass(obj, mission, i_SC)

            sc = mission.true_SC{i_SC};
            hardware = {};
            all_fields = fieldnames(sc);
            for i_field = 1:1:length(all_fields)
                if ~startsWith(all_fields{i_field}, 'true_SC_') || ~iscell(sc.(all_fields{i_field}))
                    continue
                end
                list_HW = sc.(all_fields{i_field});
                for i_HW = 1:1:length(list_HW)
                    HW = list_HW{i_HW};
                    if ~isobject(HW) || ~isprop(HW, 'mass') || isempty(HW.mass)
                        continue
                    end
                    this_mass = [];
                    this_mass.name = HW.name;
                    this_mass.class = all_fields{i_field};
                    this_mass.mass = HW.mass; % [kg]
                    if isa(HW, 'True_SC_Solar_Panel')
                        this_mass.location = HW.shape_model.r_CM; % [m]
                        this_mass.MI_over_m = HW.shape_model.I_through_r_CM; % [m^2]
                        this_mass.flag_location_at_COM = 0;
                    else
                        this_mass.location = HW.location; % [m]
                        this_mass.MI_over_m = zeros(3,3); % [m^2] Point mass
                        this_mass.flag_location_at_COM = HW.flag_location_at_COM;
                    end
                    hardware{end+1} = this_mass; %#ok<AGROW>
                end
            end
            obj.mass.hardware = hardware;

        end

    end

end
