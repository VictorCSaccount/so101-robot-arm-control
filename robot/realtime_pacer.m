function realtime_pacer(block)
% Level-2 MATLAB S-Function pentru pacing real-time (1:1) fără lag la Slider
setup(block);
end

function setup(block)
block.NumInputPorts  = 0;
block.NumOutputPorts = 0;
block.NumDialogPrms  = 1; % Parametru: pasul de sincronizare (ex: 0.01)

% Setăm rata discretă la care se sincronizează cu ceasul real
block.SampleTimes = [block.DialogPrm(1).Data 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('Start',   @Start);
block.RegBlockMethod('Outputs', @Outputs);
end

function Start(block)
% Memorăm momentul de start real în UserData
set_param(block.BlockHandle, 'UserData', tic);
end

function Outputs(block)
t_start = get_param(block.BlockHandle, 'UserData');
t_sim   = block.CurrentTime;
t_real  = toc(t_start);

asteptare = t_sim - t_real;
if asteptare > 0.001
    % pause() cedează procesorul către Dashboard Slider și procesează evenimentele GUI!
    pause(asteptare);
end
end