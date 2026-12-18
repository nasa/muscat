%% [ ] Methods: Check Mission-Specific Functions
% Check the names of the mission-specific functions of a True_SC_* or Software_SC_* class, and which of them exist.
% Called once by the class constructor when its selector is 'mission specific'. The functions are:
% - func_<class_short_name>_constructor_<mode_selector_name> : optional, called once by the class constructor
% - func_update_<class_short_name>_store_<mode_selector_name> : optional, called by the class store function
% - func_update_<class_short_name>_<mode_selector_name> : required, called every time step by func_main_*
% - <extra_prefixes{i}><mode_selector_name> : optional extra functions
% Inputs:
% - class_short_name : [string] class name used in the function names (e.g. 'true_SC_camera', 'sw_SC_power', 'true_SC_orbit_prop')
% - mode_selector_name : [string] suffix of the mission-specific functions
% - class_description : [string] class description used in the log (e.g. 'Camera')
% - extra_prefixes : [cell of strings] prefixes of the optional extra functions (Optional, default = {})
% Outputs:
% - flag_constructor_exists, flag_store_exists : [Boolean]
% - flag_extra_exists : [Boolean array] one per extra prefix
% Stops with an error if a name is not a valid MATLAB name or is longer than 63 characters (the limit of MATLAB releases
% before R2025a), or if the main function does not exist.

function [flag_constructor_exists, flag_store_exists, flag_extra_exists] = func_check_mission_specific_functions(class_short_name, mode_selector_name, class_description, extra_prefixes)

if nargin < 4
    extra_prefixes = {};
end

max_name_length = 63; % [characters] Limit of MATLAB releases before R2025a (later releases allow 2048)

func_name_main = ['func_update_', class_short_name, '_', mode_selector_name];
func_name_constructor = ['func_', class_short_name, '_constructor_', mode_selector_name];
func_name_store = ['func_update_', class_short_name, '_store_', mode_selector_name];
func_name_extra = cellfun(@(x) [x, mode_selector_name], extra_prefixes, 'UniformOutput', false);

% Check the names
all_names = [{func_name_main, func_name_constructor, func_name_store}, func_name_extra];
for i = 1:1:length(all_names)
    if ~isvarname(all_names{i})
        error('%s: mission-specific function name %s is not a valid MATLAB name (check mode_selector_name = ''%s'').', class_description, all_names{i}, mode_selector_name)
    end
    if length(all_names{i}) > max_name_length
        error('%s: mission-specific function name %s has %d characters (more than %d). Use a shorter mode_selector_name.', class_description, all_names{i}, length(all_names{i}), max_name_length)
    end
end

% Main function (required)
if func_exists(func_name_main)
    disp(['Mission-Specific ', class_description, ' main function ', func_name_main, ' exists!']);
else
    error('%s: mission-specific main function %s does not exist.', class_description, func_name_main)
end

% Constructor and store functions (optional)
flag_constructor_exists = func_exists(func_name_constructor);
if flag_constructor_exists
    disp(['Additional Mission-Specific ', class_description, ' constructor function exists!']);
else
    disp(['Additional Mission-Specific ', class_description, ' constructor function does NOT exist.']);
end

flag_store_exists = func_exists(func_name_store);
if flag_store_exists
    disp(['Additional Mission-Specific ', class_description, ' storage function exists!']);
else
    disp(['Additional Mission-Specific ', class_description, ' storage function does NOT exist.']);
end

% Extra functions (optional)
flag_extra_exists = false(1, length(func_name_extra));
for i = 1:1:length(func_name_extra)
    flag_extra_exists(i) = func_exists(func_name_extra{i});
    if flag_extra_exists(i)
        disp(['Additional Mission-Specific ', class_description, ' function ', func_name_extra{i}, ' exists!']);
    else
        disp(['Additional Mission-Specific ', class_description, ' function ', func_name_extra{i}, ' does NOT exist.']);
    end
end

end

%% [ ] Methods: Function Exists
% True if func_name is a function file on the MATLAB path or a built-in function
function flag = func_exists(func_name)
flag = (exist(func_name, 'file') == 2) || (exist(func_name, 'builtin') == 5);
end
