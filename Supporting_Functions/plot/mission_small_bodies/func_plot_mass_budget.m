%% [ ] Methods: Plot Mass Budget
% Mass budget of one SC after the run: the mass of every body shape, supplement and hardware object (start and end of
% the run), the share of each category, the total mass over time, and a summary (modes, start/end mass, propellant used,
% final COM and MI, hardware without a mass). Called by Storage.func_visualize_simulation_data for each SC.
% Hardware without a location (taken to be at the SC COM: it adds to the mass only, not to the COM or MI) is hatched.
% In 'given' COM mode the parts are listed for information and compared with the given total_mass, which is the one
% the simulation uses.
% Inputs:
% - mission : the mission structure after the run
% - i_SC [integer] : SC index
% The total mass over time starts at the first main time step (store row 2): row 1 is stored by the True_SC_Body
% constructor, before the hardware is built.

function func_plot_mass_budget(mission, i_SC)

kd = mission.storage.k_storage;
sc = mission.true_SC{i_SC};
body = sc.true_SC_body;
fs = mission.storage.plot_parameters.standard_font_size;
ft = mission.storage.plot_parameters.standard_font_type;

%% Parts: name, category, start mass, end mass, flag at COM
parts = struct('name', {}, 'category', {}, 'mass_start', {}, 'mass_end', {}, 'flag_location_at_COM', {});
flag_update = strcmp(body.mode_COM_selector, 'update') || strcmp(body.mode_MI_selector, 'update');
if flag_update
    for i = 1:1:length(body.mass.dry)
        parts(end+1) = struct('name', ['Body shape ', num2str(i)], 'category', 'Structure (body shapes)', ...
            'mass_start', body.mass.dry{i}.mass, 'mass_end', body.mass.dry{i}.mass, 'flag_location_at_COM', 0); %#ok<AGROW>
    end
end
for i = 1:1:length(body.mass.supplement)
    if body.mass.supplement{i}.mass ~= 0
        parts(end+1) = struct('name', ['Supplement ', num2str(i)], 'category', 'Supplement', ...
            'mass_start', body.mass.supplement{i}.mass, 'mass_end', body.mass.supplement{i}.mass, 'flag_location_at_COM', 0); %#ok<AGROW>
    end
end
num_zero_mass = 0;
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
        flag_at_COM = isprop(HW, 'flag_location_at_COM') && isequal(HW.flag_location_at_COM, 1);
        if isa(HW, 'True_SC_Fuel_Tank')
            % Wet mass: dry mass + fuel at the start (store row 1) and now; the propellant is its own category
            fuel_start = HW.store.instantaneous_fuel_mass(1);
            parts(end+1) = struct('name', [HW.name, ' (dry)'], 'category', 'Tanks (dry)', ...
                'mass_start', HW.dry_mass, 'mass_end', HW.dry_mass, 'flag_location_at_COM', flag_at_COM); %#ok<AGROW>
            parts(end+1) = struct('name', [HW.name, ' (propellant)'], 'category', 'Propellant', ...
                'mass_start', fuel_start, 'mass_end', HW.instantaneous_fuel_mass, 'flag_location_at_COM', flag_at_COM); %#ok<AGROW>
        elseif HW.mass > 0
            parts(end+1) = struct('name', HW.name, 'category', local_category(all_fields{i_field}), ...
                'mass_start', HW.mass, 'mass_end', HW.mass, 'flag_location_at_COM', flag_at_COM); %#ok<AGROW>
        else
            num_zero_mass = num_zero_mass + 1;
        end
    end
end
parts = parts([parts.mass_start] ~= 0 | [parts.mass_end] ~= 0);

% Group identical hardware (same name stem, category, masses and flag): 'Reaction Wheel 1-3 (x3)'
groups = struct('name', {}, 'stem', {}, 'last', {}, 'numbers', {}, 'category', {}, 'mass_start', {}, 'mass_end', {}, 'flag_location_at_COM', {}, 'count', {});
for i = 1:1:length(parts)
    stem = strtrim(regexprep(parts(i).name, '\s*\d+(\s*\(.*\))?$', '$1'));
    found = 0;
    for g = 1:1:length(groups)
        if strcmp(groups(g).stem, stem) && strcmp(groups(g).category, parts(i).category) && groups(g).mass_start == parts(i).mass_start ...
                && groups(g).mass_end == parts(i).mass_end && groups(g).flag_location_at_COM == parts(i).flag_location_at_COM
            groups(g).count = groups(g).count + 1; groups(g).last = parts(i).name; groups(g).numbers{end+1} = local_number(parts(i).name); found = 1; break
        end
    end
    if ~found
        groups(end+1).name = parts(i).name; %#ok<AGROW>
        groups(end).stem = stem; groups(end).last = parts(i).name; groups(end).numbers = {local_number(parts(i).name)}; groups(end).category = parts(i).category;
        groups(end).mass_start = parts(i).mass_start; groups(end).mass_end = parts(i).mass_end;
        groups(end).flag_location_at_COM = parts(i).flag_location_at_COM; groups(end).count = 1;
    end
end
for g = 1:1:length(groups)
    if groups(g).count > 1
        nums = str2double(groups(g).numbers);
        if all(~isnan(nums))
            groups(g).name = sprintf('%s %s (x%d)', strtrim(regexprep(groups(g).stem, '\s*\(.*\)$', '')), local_ranges(nums), groups(g).count);
            suffix = regexp(groups(g).stem, '\(.*\)$', 'match');
            if ~isempty(suffix), groups(g).name = [groups(g).name, ' ', suffix{1}]; end
        else
            groups(g).name = sprintf('%s (x%d)', groups(g).name, groups(g).count);
        end
    end
end

%% Figure
plot_handle = figure('Name', ['SC ', num2str(i_SC), ' Mass Budget']);
clf
set(plot_handle, 'Color', [1 1 1]);
set(plot_handle, 'units', 'normalized', 'outerposition', [0 0 1 1])
set(plot_handle, 'PaperPositionMode', 'auto');

%% (1) Mass by component, start and end of the run
subplot(2, 2, 1)
if isempty(groups)
    text(0.5, 0.5, 'No mass given for any part', 'HorizontalAlignment', 'center', 'FontSize', fs, 'FontName', ft); axis off
else
    total_start = [groups.mass_start] .* [groups.count];
    [~, order] = sort(total_start, 'ascend');
    G = groups(order);
    y = 1:length(G);
    hold on
    for k = 1:length(G)
        m0 = G(k).mass_start*G(k).count; m1 = G(k).mass_end*G(k).count;
        if G(k).flag_location_at_COM
            barh(y(k), m0, 0.7, 'FaceColor', 'none', 'EdgeColor', [0.3 0.3 0.3], 'LineStyle', '--', 'LineWidth', 1.5);
        else
            barh(y(k), m0, 0.7, 'FaceColor', [0.30 0.50 0.80], 'EdgeColor', 'none');
        end
        if m1 ~= m0
            barh(y(k), m1, 0.35, 'FaceColor', [0.85 0.45 0.10], 'EdgeColor', 'none');
            lbl = sprintf('  %.6g \\rightarrow %.6g', m0, m1);
        else
            lbl = sprintf('  %.4g', m0);
        end
        text(max(m0, m1), y(k), lbl, 'VerticalAlignment', 'middle', 'FontSize', fs, 'FontName', ft);
    end
    hold off
    set(gca, 'YTick', y, 'YTickLabel', {G.name}, 'TickLabelInterpreter', 'none', 'FontSize', fs, 'FontName', ft)
    xlim([0, 1.25*max(max([G.mass_start].*[G.count]), max([G.mass_end].*[G.count]))])
    ylim([0.3, length(G) + 0.7])
    xlabel('Mass [kg]', 'FontSize', fs, 'FontName', ft)
    title({'Mass by component [kg]', 'blue: start, orange: end of run; dashed: no location (at the SC COM, adds mass only)'}, ...
        'FontSize', fs, 'FontName', ft)
    grid on
end

%% (2) Share of the start mass by category
subplot(2, 2, 2)
if isempty(parts)
    axis off
else
    cats = unique({parts.category}, 'stable');
    cat_mass = cellfun(@(c) sum([parts(strcmp({parts.category}, c)).mass_start]), cats);
    keep = cat_mass > 0;
    cats = cats(keep); cat_mass = cat_mass(keep);
    small = cat_mass < 0.02*sum(cat_mass);
    if sum(small) > 1
        cats = [cats(~small), {'Other (< 2% each)'}]; cat_mass = [cat_mass(~small), sum(cat_mass(small))];
    end
    if ~isempty(cat_mass)
        labels = arrayfun(@(k) sprintf('%s: %.1f%%', cats{k}, 100*cat_mass(k)/sum(cat_mass)), 1:length(cats), 'UniformOutput', false);
        p = pie(cat_mass);
        for k = 1:length(cats), p(2*k).String = ''; end
        legend(labels, 'Location', 'eastoutside', 'FontSize', fs, 'FontName', ft, 'Interpreter', 'none')
    end
    title(sprintf('Share of the start mass (%.4g kg of parts)', sum(cat_mass)), 'FontSize', fs, 'FontName', ft)
end

%% (3) Total mass over time
subplot(2, 2, 3)
% Row 1 is stored by the body constructor, before the hardware is built: start at the first main step
k0 = min(2, kd);
t = mission.true_time.store.time(k0:kd);
m_total = body.store.total_mass(k0:kd);
if t(end) > 2*86400
    t_plot = t/86400; t_label = 'Time [day]';
else
    t_plot = t/3600; t_label = 'Time [hr]';
end
plot(t_plot, m_total, '-', 'LineWidth', 2, 'Color', [0.30 0.50 0.80])
grid on
xlabel(t_label, 'FontSize', fs, 'FontName', ft)
ylabel('Total mass [kg]', 'FontSize', fs, 'FontName', ft)
title('Total mass of the SC (as used by the simulation)', 'FontSize', fs, 'FontName', ft)
set(gca, 'FontSize', fs, 'FontName', ft)
if max(m_total) > min(m_total)
    ylim([min(m_total) - 0.05*(max(m_total) - min(m_total)), max(m_total) + 0.05*(max(m_total) - min(m_total))])
end

%% (4) Summary
subplot(2, 2, 4)
axis off
propellant_start = sum([parts(strcmp({parts.category}, 'Propellant')).mass_start]);
propellant_end = sum([parts(strcmp({parts.category}, 'Propellant')).mass_end]);
I = body.total_MI;
lines = {
    sprintf('Modes: COM ''%s'', MI ''%s''', body.mode_COM_selector, body.mode_MI_selector)
    sprintf('Total mass: start %.6g kg, end %.6g kg', m_total(1), m_total(end))
    sprintf('Propellant: start %.6g kg, end %.6g kg (used %.6g kg)', propellant_start, propellant_end, propellant_start - propellant_end)
    sprintf('COM at the end [m]: [%.4g  %.4g  %.4g]', body.location_COM)
    sprintf('MI at the end, diagonal [kg m^2]: [%.5g  %.5g  %.5g]', I(1,1), I(2,2), I(3,3))
    sprintf('Hardware with no mass given (0 kg): %d', num_zero_mass)
    sprintf('Hardware with a mass but no location (at the SC COM): %d', sum([parts.flag_location_at_COM]))
    };
if ~strcmp(body.mode_COM_selector, 'update')
    sum_parts = sum([parts.mass_start]);
    lines{end+1} = sprintf('''given'' total mass %.6g kg; parts listed %.6g kg; not allocated %.6g kg', body.total_mass, sum_parts, body.total_mass - sum_parts);
    lines{end+1} = '(in ''given'' mode the simulation uses the given total, not the parts)';
end
text(0.02, 0.95, lines, 'VerticalAlignment', 'top', 'FontSize', fs, 'FontName', ft, 'Interpreter', 'none')
title('Summary', 'FontSize', fs, 'FontName', ft)

sgtitle(['SC ', num2str(i_SC), ' Mass Budget'], 'FontSize', mission.storage.plot_parameters.title_font_size, 'FontName', ft)

%% Save Image
plot_file_name = [mission.storage.output_folder, mission.name, '_SC', num2str(i_SC), '_Mass_Budget.png'];
if mission.storage.plot_parameters.flag_save_plots == 1
    saveas(plot_handle, plot_file_name)
end

%% Write Report
if mission.storage.report_parameters.flag_write_report == 1

    import mlreportgen.report.*
    import mlreportgen.dom.*

    ch = Chapter;
    ch.Title = ['Results: SC ', num2str(i_SC), ' Mass Budget'];

    sec = Section;
    sec.Title = 'Mass Budget';

    fig = Figure(plot_handle);
    fig.Scaling = "auto";
    fig.Snapshot.Caption = plot_file_name;
    append(sec, fig);

    para = Paragraph('Explanation of this plot:');
    para.Bold = true;
    append(sec, para)
    para = Paragraph(['Mass of every body shape, supplement and hardware object at the start and end of the run, their ', ...
        'share by category, the total mass used by the simulation over time, and a summary. Hardware without a location ', ...
        'is taken to be at the SC center of mass: it adds to the total mass but not to the center of mass or the inertia.']);
    append(sec, para)

    append(ch, sec)
    append(mission.storage.report_parameters.report_handle, ch);
end

end

%% Local functions

function n = local_number(name)
% Trailing unit number of a part name ('Reaction Wheel 3' -> '3', 'Fuel Tank 2 (dry)' -> '2'), '' if none
t = regexp(name, '(\d+)(\s*\(.*\))?$', 'tokens', 'once');
if isempty(t), n = ''; else, n = t{1}; end
end

function s = local_ranges(nums)
% Compact list of unit numbers: [1 4 5 6] -> '1, 4-6'
nums = sort(nums(:))'; s = ''; k = 1;
while k <= numel(nums)
    j = k;
    while j < numel(nums) && nums(j+1) == nums(j) + 1, j = j + 1; end
    if j > k, piece = sprintf('%d-%d', nums(k), nums(j)); else, piece = sprintf('%d', nums(k)); end
    if isempty(s), s = piece; else, s = [s, ', ', piece]; end %#ok<AGROW>
    k = j + 1;
end
end

function category = local_category(field_name)
% Category of a hardware list of mission.true_SC{i_SC}, for the share plot
switch field_name
    case 'true_SC_solar_panel'
        category = 'Solar panels';
    case {'true_SC_battery', 'true_SC_RPS'}
        category = 'Power (batteries, RPS)';
    case {'true_SC_reaction_wheel', 'true_SC_magnetorquer'}
        category = 'Attitude actuators';
    case {'true_SC_chemical_thruster', 'true_SC_ep_thruster', 'true_SC_RCS_thruster'}
        category = 'Thrusters';
    case {'true_SC_sun_sensor', 'true_SC_star_tracker', 'true_SC_imu'}
        category = 'Attitude sensors';
    case {'true_SC_camera', 'true_SC_telescope', 'true_SC_science_radar', 'true_SC_remote_sensing', 'true_SC_generic_sensor', 'true_SC_science_processor'}
        category = 'Instruments';
    case {'true_SC_radio_antenna'}
        category = 'Telecom';
    case {'true_SC_onboard_computer', 'true_SC_onboard_memory', 'true_SC_onboard_clock'}
        category = 'Avionics';
    otherwise
        category = 'Other hardware';
end
end
