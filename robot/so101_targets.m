function [targets, tip] = so101_targets(x, y, z, opts)
%SO101_TARGETS  Position in metres -> servo targets for SO101_ARM.
%
%   targets = so101_targets(0, 0.30, 0.10)
%   [targets, tip] = so101_targets(0, 0.30, 0.10, Phi=-pi/4, Gripper=0.7)
%
%   x, y, z   target of the tool tip, in the frame used by so101_manual.slx
%   Phi       tool pitch [rad]; the nearest possible one is used
%   Psi       tool roll [rad]
%   Gripper   opening [rad], about -0.17 closed ... 1.74 open
%   targets   struct with the position of each servo, in ticks (0..4095)
%   tip       position the arm should reach [m], from the forward model
%
%   Same steps as so101_manual.slx: inverse model, conversion, limits.
%   Does not move the arm; see example_move.m.

    arguments
        x (1,1) double
        y (1,1) double
        z (1,1) double
        opts.Phi     (1,1) double = 0
        opts.Psi     (1,1) double = 0
        opts.Gripper (1,1) double = 0.3
    end
    addpath(fullfile(fileparts(mfilename("fullpath")), "..", "kinematics"));

    clear MGI_SO101                     % forget the previous smoothed motion
    [q1, q2, q3, q4, q5] = MGI_SO101(x, y, z, opts.Phi, opts.Psi);

    k      = [repmat(4096/(2*pi), 1, 5), 635.44513];      % ticks per rad
    offset = [2048*1.5, 2048, 2048, 2048, 2048, 1930.9042];
    lo     = [ 824,  963,  916,  808,  163, 1820];
    hi     = [3422, 3248, 3022, 3053, 3875, 3040];
    n = min(max([q1 q2 q3 q4 q5 opts.Gripper].*k + offset, lo), hi);

    names   = ["shoulder_pan" "shoulder_lift" "elbow_flex" "wrist_flex" "wrist_roll" "gripper"];
    targets = cell2struct(num2cell(n), cellstr(names), 2);

    q = (n - offset)./k;
    [px, py, pz] = MGD_SO101(q(1), q(2), q(3), q(4), q(5));
    tip = [px, py, pz];
    if norm(tip - [x y z]) > 0.005
        warning("so101:reach", "Target not reachable; closest point is %.3f %.3f %.3f m", tip)
    end
end
