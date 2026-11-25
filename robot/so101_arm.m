classdef so101_arm < handle
%SO101_ARM  Driver MATLAB direct pe bus-ul Feetech STS3215 (protocol 1.0).
%
%   Fara Python. `serialport` face parte din MATLAB de baza (R2025a), deci
%   nu e nevoie de Instrument Control Toolbox. Vorbim direct cu motoarele
%   pe COM3 la 1 Mbaud, scriind noi pachetele de octeti.
%
%   a = so101_arm();                  % ia port/baud/limite din robot_profile.json
%   a.torqueOn();
%   st = a.readState();               % pozitie, viteza, sarcina, tensiune, temp.
%   a.moveTo(struct("elbow_flex",1900), 600);
%   a.waitUntil(struct("elbow_flex",1900));
%   delete(a);                        % torque off + elibereaza portul
%
%   Totul e in TICKS (0..4095), 2048 = mijloc, ~11.4 ticks = 1 grad.
%
%   Protocol 1.0:  FF FF ID LEN INSTR PARAMS CHK
%     LEN = numar_parametri + 2       CHK = ~(ID+LEN+INSTR+sum(PARAMS)) & 0xFF
%     citire : INSTR=2, params = [addr_lo addr_hi len]
%     scriere: INSTR=3, params = [addr_lo addr_hi data...]
%   Raspuns:       FF FF ID LEN ERR DATA... CHK   (LEN octeti dupa ea)

    properties (SetAccess = private)
        s            % obiect serialport
        ids          % struct: nume articulatie -> motor ID
        limits       % struct: nume articulatie -> [min max] in ticks
    end

    properties (Access = private)
        lastGoal     % cache: ultima Goal_Position scrisa per articulatie
        lastSpeed    % cache: ultimul Goal_Speed scris per motor
        lastAccel    % cache: ultima acceleratie scrisa per motor
        nPachete     % contor pentru diagnostic de viteza
    end

    methods
        function obj = so101_arm(port, baud)
            obj.ids = struct("shoulder_pan",1, "shoulder_lift",2, "elbow_flex",3, ...
                             "wrist_flex",4,   "wrist_roll",5,   "gripper",6);
            obj.limits = so101_arm.defaultLimits();

            % cache-ul de comenzi: porneste "necunoscut", ca prima comanda
            % sa se scrie sigur in motoare
            nm = fieldnames(obj.ids);
            obj.lastGoal  = struct();
            obj.lastAccel = struct();
            for i = 1:numel(nm)
                obj.lastGoal.(nm{i}) = NaN;
                obj.lastAccel.(nm{i}) = NaN;
            end
            obj.lastSpeed = NaN;
            obj.nPachete  = 0;

            % profilul citit din EEPROM de driverul Python, daca exista
            folder = fileparts(mfilename("fullpath"));
            prof = "";
            for cand = [fullfile(folder, "robot_profile.json"), ...
                        fullfile(folder, "..", "robot_profile.json")]
                if isfile(cand)
                    prof = cand;
                    break
                end
            end
            try
                p = jsondecode(fileread(prof));
                if nargin < 1 && isfield(p, "port"), port = string(p.port); end
                if nargin < 2 && isfield(p, "baud"), baud = p.baud; end
                names = fieldnames(obj.ids);
                for i = 1:numel(names)
                    nm = names{i};
                    if isfield(p, "joints") && isfield(p.joints, nm)
                        j = p.joints.(nm);
                        obj.limits.(nm) = [j.min_position, j.max_position];
                    end
                end
            catch
                % fara profil: limitele implicite de mai jos
            end
            if nargin < 1, port = "COM3"; end
            if nargin < 2, baud = 1000000; end

            % numarul portului se schimba de la o conectare la alta,
            % deci acceptam si "auto" si cadem pe detectie daca nu merge
            port = string(port);
            if lower(port) == "auto" || port == ""
                port = so101_detect_port();
                if port == ""
                    error("SO101:noPort", ...
                          "Niciun port serial disponibil. Conecteaza bratul SO-101.");
                end
            end
            try
                obj.s = serialport(port, baud, "Timeout", 0.05);
            catch ME
                alt = so101_detect_port();
                if alt == "" || alt == port
                    rethrow(ME);
                end
                fprintf("[so101_arm] %s nu raspunde, folosesc %s\n", port, alt);
                obj.s = serialport(alt, baud, "Timeout", 0.05);
            end

            % Calibrarea din robot_profile.json poate fi din alta sesiune decat
            % bratul de acum. Daca pozitia reala a unei articulatii e in afara
            % limitelor din profil, moveTo ar trunchia comanda si motorul ar
            % impinge in capatul mecanic (ex: gripperul comandat la 1820, dar
            % limitat la 1024 -> statea strans). Largim intervalul ca sa
            % cuprinda pozitia reala.
            obj.widenLimitsToCurrentPosition();

            % Gripperul se "decalibreaza" pentru ca strange la maxim in
            % opritoare. Punem limitele de protectie pe care le foloseste si
            % lerobot (so_follower.py). Toate sunt registre SRAM (adresa >= 16),
            % deci NU se scrie in EEPROM si calibrarea ramane intacta.
            obj.protectGripper();
        end

        % ---------------- citire ----------------

        function p = readPos(obj)
            % Pozitiile curente (ticks) pentru toate articulatiile.
            names = fieldnames(obj.ids);
            p = struct();
            for i = 1:numel(names)
                nm = names{i};
                d = double(obj.txrx(obj.ids.(nm), 2, [56 2]));
                p.(nm) = d(1) + 256 * d(2);
            end
        end

        function st = readState(obj)
            % Telemetrie completa. Un singur pachet per motor: citim 16 octeti
            % de la adresa 56 -> pozitie, viteza, sarcina, tensiune, temperatura,
            % curent.
            %
            % Bus-ul Feetech e half-duplex: fiecare scriere primeste un ACK, iar
            % motoarele raspund pe rand. Din acest motiv cererile NU se pot
            % trimite in bloc - se desincronizeaza bufferul. Ramanem la o
            % tranzactie per motor si compensam prin faptul ca nu mai scriem
            % comenzi care nu s-au schimbat (vezi moveTo).
            names = fieldnames(obj.ids);
            st = struct();
            for i = 1:numel(names)
                nm = names{i};
                d = double(obj.txrx(obj.ids.(nm), 2, [56 16]));
                st.(nm) = struct( ...
                    "pos",   d(1) + 256 * d(2), ...    % 56 Present_Position
                    "speed", d(3) + 256 * d(4), ...    % 58 Present_Speed
                    "load",  d(5) + 256 * d(6), ...    % 60 Present_Load, 0.1% din cuplu
                    "volt",  d(7) / 10, ...            % 62 Present_Voltage, 0.1 V/LSB
                    "temp",  d(8), ...                 % 63 Present_Temperature, C
                    "curr",  d(14) + 256 * d(15));     % 69 Present_Current, ~6.5 mA/LSB
            end
        end

        % ---------------- comanda ----------------

        function torqueOn(obj)
            % Scrie intai goal = pozitia curenta, ca bratul sa nu sara.
            names = fieldnames(obj.ids);
            for i = 1:numel(names)
                nm = names{i};
                id = obj.ids.(nm);
                d = double(obj.txrx(id, 2, [56 2]));
                p = d(1) + 256 * d(2);
                obj.setReg(id, 42, p, 2);
                obj.setReg(id, 40, 1, 1);
                obj.lastGoal.(nm) = p;
                obj.lastAccel.(nm) = NaN;
            end
        end

        function torqueOff(obj)
            % Bratul devine liber, il poti misca cu mana.
            names = fieldnames(obj.ids);
            for i = 1:numel(names)
                obj.setReg(obj.ids.(names{i}), 40, 0, 1);
            end
        end

        function moveTo(obj, targets, speed)
            % targets: struct("elbow_flex", 1900, "gripper", 400)  (ticks)
            % speed  : Goal_Speed in ticks/s (600 e un mers normal)
            %
            % Scrie in motor doar ce s-a schimbat: daca tinta si viteza sunt
            % aceleasi ca la apelul anterior, nu trimite nimic. La 50 Hz asta
            % scurteaza bucla de la 18 pachete la 0.
            if nargin < 3, speed = 600; end
            names = fieldnames(targets);
            idsAll = zeros(1, numel(names));
            for i = 1:numel(names)
                idsAll(i) = obj.ids.(names{i});
            end

            % Goal_Speed comun -> un singur pachet SyncWrite
            if round(speed) ~= obj.lastSpeed
                obj.syncWrite(46, 2, idsAll, repmat(round(speed), 1, numel(idsAll)));
                obj.lastSpeed = round(speed);
            end

            % Acceleration = 0 (rampa maxima) -> un singur pachet SyncWrite
            idsAcc = [];
            for i = 1:numel(names)
                nm = names{i};
                if obj.lastAccel.(nm) ~= 0
                    idsAcc(end+1) = obj.ids.(nm); %#ok<AGROW>
                    obj.lastAccel.(nm) = 0;
                end
            end
            if ~isempty(idsAcc)
                obj.syncWrite(41, 1, idsAcc, zeros(1, numel(idsAcc)));
            end

            % Goal_Position pentru articulatiile care s-au schimbat -> un pachet
            idsPos = []; valsPos = [];
            for i = 1:numel(names)
                nm  = names{i};
                id  = obj.ids.(nm);
                lim = obj.limits.(nm);
                t   = min(lim(2), max(lim(1), round(targets.(nm))));
                if t ~= obj.lastGoal.(nm)
                    idsPos(end+1) = id; %#ok<AGROW>
                    valsPos(end+1) = t; %#ok<AGROW>
                    obj.lastGoal.(nm) = t;
                end
            end
            if ~isempty(idsPos)
                obj.syncWrite(42, 2, idsPos, valsPos);
            end
        end

        function widenLimitsToCurrentPosition(obj)
            % Daca pozitia reala e in afara limitelor din profil, largim
            % intervalul pe partea care nu acopera pozitia, cu o marja.
            % Aceeasi regula pe care o aplica si constructorii de modele
            % pentru saturatoare, ca tot lantul sa fie consecvent.
            marja = 150;
            names = fieldnames(obj.ids);
            for i = 1:numel(names)
                nm = names{i};
                try
                    d = double(obj.txrx(obj.ids.(nm), 2, [56 2]));
                catch
                    continue            % motor indisponibil: lasam limitele asa
                end
                p = d(1) + 256 * d(2);
                L = obj.limits.(nm);
                if p < L(1) || p > L(2)
                    N = [min(L(1), p - marja), max(L(2), p + marja)];
                    obj.limits.(nm) = N;
                    fprintf(['[so101_arm] %s: pozitia %d e in afara limitelor ' ...
                             '[%d %d] -> largite la [%d %d]\n'], ...
                            nm, p, L(1), L(2), N(1), N(2));
                end
            end
        end

        function protectGripper(obj)
            % Limiteaza efortul gripperului ca sa nu mai striveasca in
            % opritoare si sa nu mai piarda referinta ("decalibrare").
            %
            % Valorile sunt cele scrise de lerobot pentru gripper
            % (lerobot/robots/so_follower/so_follower.py):
            %   Max_Torque_Limit  = 500  -> 50% din cuplul maxim
            %   Protection_Current = 250 -> 50% din curentul maxim
            %   Overload_Torque    = 25  -> 25% cuplu cand e supraincarcat
            %
            % Toate sunt in SRAM (adresa >= 16). EEPROM-ul (0..15), unde stau
            % ID-ul, baud-ul, limitele de pozitie si offset-ul de calibrare,
            % NU este atins. Nu e nevoie de deblocare cu Lock/Unlock.
            if ~isfield(obj.ids, "gripper"), return, end
            id = obj.ids.gripper;
            try
                obj.setReg(id, 16, 500, 2);   % Max_Torque_Limit   (SRAM)
                obj.setReg(id, 28, 250, 2);   % Protection_Current (SRAM)
                obj.setReg(id, 36,  25, 1);   % Overload_Torque    (SRAM)

                % citire inapoi: asa se vede in Diagnostic Viewer daca
                % scrierea a prins. Nu e obligatoriu sa treaca, dar daca
                % apare "NU s-a scris" stim sigur ca adresa nu e cea buna.
                d16 = double(obj.txrx(id, 2, [16 2]));  v16 = d16(1) + 256*d16(2);
                d28 = double(obj.txrx(id, 2, [28 2]));  v28 = d28(1) + 256*d28(2);
                d36 = double(obj.txrx(id, 2, [36 1]));  v36 = d36(1);
                fprintf(['[so101_arm] gripper: protectie scrisa -> ' ...
                         'Max_Torque_Limit=%d  Protection_Current=%d  ' ...
                         'Overload_Torque=%d\n'], v16, v28, v36);
                if v16 ~= 500 || v28 ~= 250 || v36 ~= 25
                    warning("so101:protectieCitire", ...
                        ["gripper: valorile citite nu se potrivesc cu cele " ...
                         "scrise - motorul poate ignora scrierea"]);
                end
            catch ME
                % un gripper care nu raspunde nu trebuie sa impiedice
                % pornirea modelului
                warning("so101:protectie", ...
                        "nu am putut scrie protectia gripperului: %s", ME.message);
            end
        end

        function ok = waitUntil(obj, targets, tol, timeout)
            % Asteapta pana cand articulatiile ajung la tinta (sau timeout).
            if nargin < 3, tol = 10; end
            if nargin < 4, timeout = 5; end
            names = fieldnames(targets);
            t0 = tic;
            ok = false;
            while toc(t0) < timeout
                p = obj.readPos();
                err = 0;
                for i = 1:numel(names)
                    nm = names{i};
                    if isfield(p, nm)
                        err = max(err, abs(p.(nm) - targets.(nm)));
                    end
                end
                if err <= tol
                    ok = true;
                    return
                end
                pause(0.05);
            end
        end

        function delete(obj)
            try
                obj.torqueOff();
            catch
            end
            try
                delete(obj.s);
            catch
            end
        end
    end

    methods (Access = private)
        function p = packetRead(~, id, addr, n)
            % Cerere de citire, protocol 1.0: FF FF ID LEN 02 ADDR N CHK
            len = 4;                       % 2 parametri + 2
            body = mod(double(id) + len + 2 + double(addr) + double(n), 256);
            p = uint8([255 255 id len 2 addr n bitcmp(uint8(body))]);
        end

        function p = packetWrite(~, id, addr, val, nbytes)
            % Cerere de scriere, protocol 1.0: FF FF ID LEN 03 ADDR VAL.. CHK
            if nbytes == 1
                par = mod(round(val), 256);
            else
                v = mod(round(val), 65536);
                par = [mod(v, 256), floor(v / 256)];
            end
            len = numel(par) + 2;
            body = mod(double(id) + len + 3 + double(addr) + sum(par), 256);
            p = uint8([255 255 id len 3 addr par bitcmp(uint8(body))]);
        end

        function d = txrx(obj, id, instr, params, nTries)
            % Trimite un pachet si intoarce datele (fara ERR si fara CHK).
            %
            % Fara flush in calea normala - flush-ul e cel mai scump apel si
            % nu e necesar: pachetele sunt delimitate de FF FF. Flush doar
            % cand raspunsul nu se aliniaza, apoi o singura reincercare.
            if nargin < 5, nTries = 2; end
            params = uint8(params(:)');
            len = uint8(numel(params) + 2);
            body = mod(double(id) + double(len) + double(instr) + ...
                       sum(double(params)), 256);
            pkt = [uint8([255 255]), uint8(id), len, uint8(instr), params, ...
                   bitcmp(uint8(body))];

            d = uint8([]);
            for k = 1:nTries
                write(obj.s, pkt, "uint8");
                obj.nPachete = obj.nPachete + 1;

                ok = false;
                try
                    hdr = read(obj.s, 4, "uint8");             % FF FF ID LEN
                    if numel(hdr) == 4 && hdr(1) == 255 && hdr(2) == 255 ...
                            && hdr(3) == uint8(id)
                        d = read(obj.s, double(hdr(4)), "uint8");  % ERR+date+CHK
                        ok = numel(d) >= 2;
                    end
                catch
                end
                if ok
                    err = d(1);
                    d = d(2:end-1);                            % taiem ERR si CHK
                    if err ~= 0
                        warning("so101:status", ...
                                "motor %d: eroare status 0x%02X", id, err);
                    end
                    return
                end
                flush(obj.s);              % buffer desincronizat: golit si reincercat
            end
            error("so101:raspuns", ...
                  "motorul %d nu a raspuns (sursa pornita? portul corect?)", id);
        end

        function setReg(obj, id, addr, val, nbytes)
            if nbytes == 1
                obj.txrx(id, 3, [addr, mod(round(val), 256)]);
            else
                v = mod(round(val), 65536);
                obj.txrx(id, 3, [addr, mod(v, 256), floor(v / 256)]);
            end
        end

        function syncWrite(obj, addr, nbytes, ids, vals)
            % SyncWrite (instructiune 0x83): scrie acelasi registru la mai
            % multe motoare intr-un singur pachet, fara raspuns (broadcast).
            %   FF FF FE LEN 83 ADDR N  ID1 d1..  ID2 d2..  CHK
            params = [addr, nbytes];
            for k = 1:numel(ids)
                v = mod(round(vals(k)), 65536);
                if nbytes == 1
                    params = [params, ids(k), mod(v, 256)]; %#ok<AGROW>
                else
                    params = [params, ids(k), mod(v, 256), floor(v / 256)]; %#ok<AGROW>
                end
            end
            len  = numel(params) + 2;
            body = mod(254 + len + 131 + sum(params), 256);
            pkt  = uint8([255 255 254 len 131 params bitcmp(uint8(body))]);
            write(obj.s, pkt, "uint8");
            obj.nPachete = obj.nPachete + 1;
            pause(0.003);   % lasa bus-ul sa proceseze inainte de urmatoarea citire
        end
    end

    methods (Static, Access = private)
        function L = defaultLimits()
            L = struct("shoulder_pan", [1024 3072], "shoulder_lift", [1024 3072], ...
                       "elbow_flex",   [1024 3072], "wrist_flex",    [1024 3072], ...
                       "wrist_roll",   [0 4095],    "gripper",       [1820 3040]);
        end
    end
end
