% SO101_INIT_MUJOCO  Script de init pentru so101_mujoco.slx
%
% Regenereaza din XML bus-ul de senzori al plantei MuJoCo si defineste
% variabilele de care are nevoie blocul (masca blocului e oprita - blocul
% e configurat direct, ca sa nu-si mai recalculeze singur latimea intrarii).
%
% Se cheama automat din InitFcn al modelului; nu trebuie rulat manual.

here = fileparts(mfilename("fullpath"));
addpath(fullfile(here, "mujoco_blockset"));
addpath(fullfile(here, "mujoco_blockset", "blocks"));   % MEX-urile + mj_busExist

xml = char(fullfile(here, "menagerie", "robotstudio_so101", "scene_sim_marked.xml"));
if ~isfile(xml)
    error("lipseste %s", xml);
end

% direct din MEX; daca pica, prin wrapper-ul cu mexhost
try
    [cBus, sBus, ~, ~, lungimi] = mj_initbus_mex(xml);
    fprintf("[so101_init] bus generat de mj_initbus_mex\n");
catch ME
    fprintf("[so101_init] mj_initbus_mex a esuat (%s), folosesc wrapper-ul\n", ME.message);
    clear mj_initbus
    [cBus, sBus] = mj_initbus(xml);
    lungimi = [6; 6; 0; 0];
end

% comanda implicita (nu e folosita de model, dar e utila la verificari)
so101_cmd = Simulink.Bus.createMATLABStruct(cBus);
so101_cmd.gripper = 0.5;

% variabilele pe care le citea masca blocului, acum direct in workspace
xmlFile            = xml;
controlInterfaceType = "Vector";
controlLength      = lungimi(1);      % 6 actuatoare
sensorLength       = lungimi(2);
rgbLength          = lungimi(3);
depthLength        = lungimi(4);
sampleTime         = 0.05;            % pasul intern al simularii MuJoCo
cameraSampleTime   = 0.05;            % multiplu de sampleTime (pas fix)
znear              = 0.02;
zfar               = 100;
visualFPS          = 30;
zoomLevel          = 1;
vsync              = 'off';          % char, nu string: asa il citeste MEX-ul
renderingType      = 'Local';        % fereastra MuJoCo se deschide la Start
rgbOutOption       = "off";
depthOutOption     = "off";

fprintf("[so101_init] control=%s  senzori=%s  (%d actuatoare)\n", ...
        cBus, sBus, controlLength);
