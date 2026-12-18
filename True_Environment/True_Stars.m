%% Class: True_Stars
% Stars in the sky: loads a star catalog (SAO by default, or Tycho-2) and computes the J2000 direction of every
% star at the simulation start year. Used by True_SC_Camera and True_SC_Telescope to draw the background stars

classdef True_Stars < handle

    %% Properties
    properties

        %% [ ] Properties: Initialized Variables

        star_catalog % [string] : Star catalog to load, from init_data.star_catalog (Optional, default = 'SAO')
        % - 'SAO' : Smithsonian Astrophysical Observatory Star Catalog (Stars/saoNAN.txt), 257,530 stars
        % - 'Tycho-2' : Tycho-2 Catalogue, main catalogue + supplement 1 (Stars/Tycho2/Tycho2.mat), 2,557,501 stars, 99% complete to V ~ 11

        maximum_magnitude % [mag] : Faintest star drawn by the camera and telescope, from init_data.maximum_magnitude (Optional, default = faintest star in the catalog)

        %% [ ] Properties: Variables Computed Internally

        num_stars % [integer] : Number of stars in the catalog #

        sao_name % [integer] : SAO catalog number of each star, one row per star ('SAO' only, empty for 'Tycho-2') #

        star_ID % [integer] : Catalog identifier of each star, one row per star: SAO number ('SAO', 1 column) or TYC1 TYC2 TYC3 ('Tycho-2', 3 columns) #

        magnitude_visible % [mag] : Visual magnitude of each star, one row per star: SAO m(vis) ('SAO'), or Johnson V from BT and VT ('Tycho-2') #

        all_stars_unit_vector % [unit vector] : Direction of each star in J2000 at the simulation start year (proper motion applied), one row per star #

    end

    %% Methods
    methods

        %% [ ] Methods: Constructor
        % Construct an instance of this class: read the selected catalog (SAO or Tycho-2), apply each star's proper
        % motion from epoch 2000.0 to the start year of the simulation, compute the J2000 unit vector of every star,
        % and set the magnitude limit
        function obj = True_Stars(mission, init_data)

            if (nargin >= 2) && isfield(init_data, 'star_catalog')
                obj.star_catalog = init_data.star_catalog;
            else
                obj.star_catalog = 'SAO';
            end

            % Start of the simulation as a fractional year (Julian years of 365.25 days from J2000, the catalog epoch).
            % Taken from t_initial_date (TDB seconds past J2000), so it works for every date format SPICE accepts
            YYYY = 2000 + mission.true_time.t_initial_date/(365.25*86400); % [yr]

            switch obj.star_catalog

                case 'SAO'
                    % SAO Star Catalog : http://tdc-www.harvard.edu/catalogs/sao.html
                    fid=fopen('saoNAN.txt');
                    if fid < 0
                        error('saoNAN.txt not found on the MATLAB path: add MuSCAT_Supporting_Files/Stars')
                    end
                    M=textscan(fid, '%f %f %f %f %f %f %f %f', 'headerlines', 1);
                    fclose(fid);

                    obj.sao_name=M{1};
                    obj.star_ID=M{1};
                    obj.magnitude_visible=M{3};

                    % Proper motion [deg/yr] from J2000 to the start year. A few catalog stars have no proper motion (NaN): use 0
                    RA_change = M{7}; RA_change(isnan(RA_change)) = 0; % [deg/yr]
                    DEC_change = M{8}; DEC_change(isnan(DEC_change)) = 0; % [deg/yr]
                    RA = M{5} + RA_change*(YYYY-2000); % [deg]
                    DEC = M{6} + DEC_change*(YYYY-2000); % [deg]

                    % Unit vector of each star in J2000 (RA measured from +X toward +Y, Dec toward +Z)
                    obj.all_stars_unit_vector = [cosd(DEC).*cosd(RA), cosd(DEC).*sind(RA), sind(DEC)];

                case 'Tycho-2'
                    % Tycho-2 Catalogue (Hog et al. 2000, CDS I/259), built into Tycho2.mat by Stars/Tycho2/build_Tycho2_mat.m
                    catalog_file = which('Tycho2.mat');
                    if isempty(catalog_file)
                        error('Tycho2.mat not found on the MATLAB path: run MuSCAT_Supporting_Files/Stars/Tycho2/build_Tycho2_mat.m')
                    end
                    T = load(catalog_file, 'RA', 'DEC', 'pmRA', 'pmDE', 'magnitude_V', 'TYC');

                    obj.star_ID = T.TYC;
                    obj.magnitude_visible = double(T.magnitude_V); % [mag] Johnson V from BT and VT

                    % Unit vector of each star in J2000 at epoch 2000.0 (RA measured from +X toward +Y, Dec toward +Z)
                    s = [cosd(T.DEC).*cosd(T.RA), cosd(T.DEC).*sind(T.RA), sind(T.DEC)];

                    % Proper motion [mas/yr] from epoch 2000.0 to the start year, as a small step along East and North on
                    % the sky (pmRA is already RA*cos(Dec), so this stays well behaved near the poles)
                    East = [-sind(T.RA), cosd(T.RA), zeros(size(T.RA))];
                    North = [-sind(T.DEC).*cosd(T.RA), -sind(T.DEC).*sind(T.RA), cosd(T.DEC)];
                    mas_to_rad = pi/(180*3600*1000);
                    s = s + (YYYY-2000)*mas_to_rad*(double(T.pmRA).*East + double(T.pmDE).*North);
                    obj.all_stars_unit_vector = s./vecnorm(s, 2, 2);

                otherwise
                    error('Star catalog not defined!')
            end

            obj.num_stars = length(obj.magnitude_visible);

            if (nargin >= 2) && isfield(init_data, 'maximum_magnitude')
                obj.maximum_magnitude = init_data.maximum_magnitude; % [mag]
            else
                obj.maximum_magnitude = max(obj.magnitude_visible); % [mag]
            end

        end

    end
end

