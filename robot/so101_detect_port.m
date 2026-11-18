function p = so101_detect_port()
%SO101_DETECT_PORT  Gaseste automat portul serial al bratului SO-101.
%
%   p = so101_detect_port()
%
%   Returneaza primul port COM disponibil ca string, sau "" daca nu e
%   niciunul. Numerele porturilor se schimba de la o conectare la alta
%   (COM3, COM4, ...), deci codul nu trebuie sa le hardcodeze.
%
%   Serialportlist("available") nu vede uneori adaptoare CH340 desi
%   Windows le are. De aceea, daca lista e goala, intrebam direct .NET
%   (System.IO.Ports.SerialPort.GetPortNames), care citeste registrul.

    p = "";

    % 1) calea normala
    avail = strings(1,0);
    try
        avail = string(serialportlist("available"));
        avail = avail(avail ~= "");
    catch
    end

    % 2) registrul Windows, daca MATLAB nu vede nimic
    if isempty(avail)
        avail = localRegistryPorts();
    end

    if isempty(avail)
        return
    end

    % preferam un adaptor CH340/USB daca sunt mai multe porturi
    if numel(avail) > 1
        nume = localRegistryNames();
        pref = avail(contains(lower(string(nume)), ["ch340", "usb", "serial"]));
        if ~isempty(pref)
            avail = [pref(:)', setdiff(avail, pref, 'stable')];
        end
        warning("SO101:maiMultePorturi", ...
                "Mai multe porturi seriale (%s); folosesc %s.", ...
                strjoin(avail, ", "), avail(1));
    end
    p = avail(1);
end

function ports = localRegistryPorts()
    % GetPortNames citeste acelasi registru, dar .NET stie sa-l enumere.
    ports = strings(1,0);
    try
        p = System.IO.Ports.SerialPort.GetPortNames();
        ports = string(p(:))';
        ports = ports(ports ~= "");
    catch
    end
    ports = unique(ports, 'stable');
end

function names = localRegistryNames()
    names = {};
    try
        names = cellstr(System.IO.Ports.SerialPort.GetPortNames());
    catch
    end
end
