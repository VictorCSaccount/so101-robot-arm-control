classdef so101_arm_system < matlab.System
%SO101_ARM_SYSTEM  Bloc Simulink pentru bratul SO-101.
%
%   Se foloseste cu blocul "MATLAB System" din Simulink, cu
%   "Simulate using: Interpreted execution" (NU code generation).
%
%   INTRARE : targets - vector 6x1, pozitii dorite (ticks)
%             ordine: pan, lift, elbow, wrist_flex, wrist_roll, gripper
%
%   IESIRE  : y - vector 25x1:
%               y(1:6)   pozitiile reale (ticks)
%               y(7:12)  sarcina pe motor (Present_Load, 0.1% din cuplul max)
%               y(13:18) curentul pe motor (Present_Current, ~6.5 mA / unitate)
%               y(19:24) temperatura motorului (grade C)
%               y(25)    tensiunea de alimentare (V)
%
%   Proprietati:
%     Port   - portul serial: "auto" (implicit) sau "COM3", "COM4", ...
%     Speed  - Goal_Speed in ticks/s
%     Fake   - true = nu atinge hardware-ul, genereaza date sintetice
%              (ca sa verifici modelul fara robot)

    properties
        Port  = "auto"   % "auto" = gaseste singur portul COM ("COM3", "COM4", ...)
        Speed = 600
        Fake (1,1) double = 0      % 0 = robot real, 1 = date sintetice
        SampleTime (1,1) double = 0.15   % ~6.7 Hz - plafonul real al adaptorului CH340
    end

    properties (Access = private)
        arm
        t
        statePath
    end

    properties (Constant, Access = private)
        NAMES = {"shoulder_pan","shoulder_lift","elbow_flex", ...
                 "wrist_flex","wrist_roll","gripper"}
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.t = 0;
            obj.statePath = fullfile(fileparts(mfilename("fullpath")), ...
                                     "so101_state.json");
            if ~obj.Fake
                obj.arm = so101_arm(obj.Port);
                obj.arm.torqueOn();
                fprintf('[so101_arm_system] conectat pe %s\n', obj.Port);
            else
                obj.arm = [];
                fprintf('[so101_arm_system] mod FAKE (fara hardware)\n');
            end
        end

        function y = stepImpl(obj, targets)
            obj.t = obj.t + obj.SampleTime;

            if obj.Fake
                pos  = 2048 + 800 * sin(2*pi*0.2*obj.t + (0:5)');
                load = 120 * sin(2*pi*0.3*obj.t + (0:5)');
                curr = 40  * sin(2*pi*0.3*obj.t + (0:5)');
                temp = 32 + 6 * sin(2*pi*0.05*obj.t + (0:5)');
                volt = 8.0 * ones(6,1);
            else
                tg = struct();
                for k = 1:numel(obj.NAMES)
                    tg.(obj.NAMES{k}) = targets(k);
                end
                obj.arm.moveTo(tg, obj.Speed);

                st = obj.arm.readState();
                pos = zeros(6,1); load = zeros(6,1); curr = zeros(6,1);
                temp = zeros(6,1); volt = zeros(6,1);
                for k = 1:numel(obj.NAMES)
                    s = st.(obj.NAMES{k});
                    pos(k)  = s.pos;
                    load(k) = s.load;
                    curr(k) = s.curr;
                    temp(k) = s.temp;
                    volt(k) = s.volt;
                end
            end

            y = [pos; load; curr; temp; mean(volt)];

            % starea pentru mujoco_view.py
            try
                fid = fopen(obj.statePath, "w");
                if fid > 0
                    fprintf(fid, '{"pos":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}', pos);
                    fclose(fid);
                end
            catch
            end
        end

        function releaseImpl(obj)
            if ~isempty(obj.arm)
                delete(obj.arm);
                obj.arm = [];
            end
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, "Type", "Discrete", ...
                                   "SampleTime", obj.SampleTime);
        end

        function resetImpl(obj)
            obj.t = 0;
        end

        function [sz, dt, cp] = getOutputSizeImpl(~)
            sz = [25 1]; dt = "double"; cp = true;
        end
        function dt = getOutputDataTypeImpl(~)
            dt = "double";
        end
        function cp = isOutputComplexImpl(~)
            cp = false;
        end
        function sz = getOutputFixedSizeImpl(~)
            sz = true;
        end
    end
end
