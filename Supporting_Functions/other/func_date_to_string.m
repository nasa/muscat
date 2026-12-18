function date_string = func_date_to_string(date)
% Converts a MuSCAT date (mission.true_time.date / store.date, [sec from J2000, TDB])
% into a UTC calendar string, e.g. '24-SEP-2024 00:00:00.000'.
% Works on a scalar or a vector of dates (returns a char row or a cell array).

% The leap seconds kernel is loaded by True_Time, but main_v3 unloads all kernels
% (cspice_kclear) before post-processing, so load it again here if needed
if cspice_ktotal('TEXT') == 0
    path_this_file = fileparts(mfilename('fullpath'));
    cspice_furnsh(fullfile(path_this_file, '..', '..', '..', 'MuSCAT_Supporting_Files', 'SPICE', 'naif0012.tls'))
end

if isscalar(date)
    date_string = cspice_timout(date, 'DD-MON-YYYY HR:MN:SC.### ::UTC ::RND');
else
    date_string = cellstr(cspice_timout(date(:)', 'DD-MON-YYYY HR:MN:SC.### ::UTC ::RND'));
end

end
