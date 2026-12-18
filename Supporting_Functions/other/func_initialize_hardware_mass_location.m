%% [ ] Methods: Initialize Hardware Mass and Location
% Set the mass and location of a True_SC_* sensor or actuator from init_data, and ask True_SC_Body to add it to the
% SC mass properties at its next update. Called once by the hardware class constructor.
% - mass [kg] : init_data.mass (Optional, default = 0). Must be a finite number >= 0.
% - location [m] : init_data.location, in body frame B (Optional unless flag_location_required). Must be a finite
%   1 x 3 vector. If it is not given, the hardware is taken to sit at the SC center of mass: True_SC_Body adds its
%   mass to total_mass only (not to the COM or MI sums), and location is set to the current body location_COM.
% Inputs:
% - obj : hardware object, with properties mass, location and flag_location_at_COM
% - init_data : constructor input
% - mission, i_SC : mission and SC index (the body must already exist)
% - flag_location_required [Boolean] : 1 if init_data.location must be given (e.g. thrusters) (Optional, default = 0)
% Output:
% - obj : with mass, location and flag_location_at_COM set

function obj = func_initialize_hardware_mass_location(obj, init_data, mission, i_SC, flag_location_required)

if nargin < 5
    flag_location_required = 0;
end

% Mass
if isfield(init_data, 'mass') && ~isempty(init_data.mass)
    obj.mass = init_data.mass; % [kg]
else
    obj.mass = 0; % [kg]
end
if ~(isscalar(obj.mass) && isnumeric(obj.mass) && isfinite(obj.mass) && obj.mass >= 0)
    error([obj.name, ': mass must be a finite number >= 0 [kg]!'])
end

% Location
if isfield(init_data, 'location') && ~isempty(init_data.location)
    obj.location = init_data.location; % [m]
    if ~(isnumeric(obj.location) && numel(obj.location) == 3 && all(isfinite(obj.location)))
        error([obj.name, ': location must be a finite 1 x 3 vector [m]!'])
    end
    obj.location = reshape(obj.location, 1, 3); % [m]
    obj.flag_location_at_COM = 0;
elseif flag_location_required
    error([obj.name, ': location is required [m]!'])
else
    obj.location = mission.true_SC{i_SC}.true_SC_body.location_COM; % [m] at the SC COM
    obj.flag_location_at_COM = 1;
end

% Add this mass to the SC at the next body update
mission.true_SC{i_SC}.true_SC_body.flag_update_SC_body_total_mass_COM_MI = 1;

end
