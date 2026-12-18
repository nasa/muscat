%% [ ] Methods: Communication for Multi-GS Generic
% Generic downlink for missions with several ground stations (Software_SC_Communication, selector 'Multi-GS Generic').
% Called every time step in which the executive switched on the communication software. Needs, from the executive:
% - this_sc_mode = 'Telecom' (the only mode in which the executive may switch on the communication software)
% - data.Telecom_GS_index : [integer] station to downlink to (0 = no station visible: nothing is done this step)
% Switches the SC antenna to TX, the station antenna to RX, and the downlink 2*Telecom_GS_index-1 on.
% No antenna-pointing check and no uplink.

function obj = func_update_sw_SC_communication_generic(obj, mission, i_SC)

    if strcmp(mission.true_SC{i_SC}.software_SC_executive.this_sc_mode, 'Telecom')

        Telecom_GS_index = mission.true_SC{i_SC}.software_SC_executive.data.Telecom_GS_index;

        if Telecom_GS_index == 0
            % No station visible this time step
            return
        end

        % Switch SC communication from Rx to Tx, and the contrary for GS
        mission.true_SC{i_SC}.true_SC_radio_antenna{1}.mode_true_SC_radio_antenna_selector = "TX"; % Switching SC Antenna to TX
        mission.true_GS_radio_antenna{Telecom_GS_index}.mode_true_GS_radio_antenna_selector = "RX"; % Switching GS Antenna to RX

        % Switch on Communication Link
        mission.true_SC{i_SC}.true_SC_communication_link{2*Telecom_GS_index-1}.flag_executive = 1;

    else

        error('SC Executive mode incorrect... Should not reach here!')

    end

end
