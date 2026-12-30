%% Move the real SO-101 arm to a point given in metres
% Connect the arm over USB and keep the area around it clear.
% Set dryRun = false to move the arm. With true, only the targets are shown.
dryRun = true;

[targets, tip] = so101_targets(0, 0.30, 0.10);
disp(targets)
fprintf("Expected tip position: %.3f %.3f %.3f m\n", tip)

if ~dryRun
    arm = so101_arm("auto");            % finds the serial port
    arm.torqueOn();
    arm.moveTo(targets, 300);           % 300 ticks/s, slow
    arm.waitUntil(targets, 30, 10);
    disp(arm.readPos())                 % measured positions, in ticks
    input("Support the arm, then press Enter to release it. ", "s");
    delete(arm)                         % motors off
end
