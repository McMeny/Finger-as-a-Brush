classdef FabSim < handle
    % FabSim  Connection from MATLAB to the fab_sim MuJoCo car (runs in WSL).
    %
    % You normally don't use this directly: press Run in fab_play.m (MATLAB)
    % or in the Simulink model, and they use it for you. Directly:
    %
    %     sim  = FabSim();                 % finds the WSL machine automatically
    %     sim.launchSim(fab_settings());   % start the sim in WSL (or start it yourself)
    %     info = sim.connect();            % handshake; info.path is the path to follow
    %     while true
    %         [s, done] = sim.receive();          % car state: s.x s.y s.theta s.v s.t s.k
    %         if done, break; end
    %         sim.send(s.k, steer, speed);        % steering (rad) + target speed (m/s)
    %     end
    %     sim.Summary                      % cost, errors, lap times from the sim
    %
    % The sim waits for every reply (lockstep), so runs are repeatable and it
    % doesn't matter how long your controller takes to compute.
    %
    % send(k, steer, speed)          the sim's own speed PID tracks `speed`
    % send(k, steer, [], drive)      raw motor command drive in -1..1 instead

    properties
        Host            % WSL IP address
        Port = 5010     % UDP port the sim listens on
        Info            % session details from the sim (path, rates, limits)
        Summary = struct()  % results the sim sends when it finishes
        Finished = false    % true once the sim has said it is done
        LogFile = ''    % sim's terminal output (when started with launchSim)
        PlotFile = ''   % sim's analytics figure (when started with launchSim)
    end

    properties (Access = private)
        U               % java.net.DatagramSocket. Not udpport: on Windows that only
                        % notices replies on the ~15.6 ms system timer tick (~15 ms
                        % per control step); a Java socket answers in ~0.4 ms.
        Addr            % java.net.InetAddress of the sim
        Buf             % receive buffer
        Proc            % java.lang.Process of the sim, if we started it
        LastK = -1      % last control step answered
        LastCmd         % last command sent (re-sent if the sim asks again)
    end

    methods
        function obj = FabSim(host, port)
            if nargin < 1 || isempty(host) || strcmpi(string(host), "auto")
                host = FabSim.findWsl();
            end
            if nargin >= 2 && ~isempty(port)
                obj.Port = port;
            end
            obj.Host = char(host);
            obj.U = java.net.DatagramSocket();
            obj.Addr = java.net.InetAddress.getByName(obj.Host);
            obj.Buf = zeros(1, 65536, 'int8');
        end

        % ------------------------------------------------------------ start the sim
        function launchSim(obj, s)
            % Start the MuJoCo sim in WSL with the settings from fab_settings().
            here = fileparts(mfilename('fullpath'));            % ...\src\fab_brush\matlab
            pkgWin = fileparts(here);                           % ...\src\fab_brush
            srcWin = fileparts(pkgWin);                         % ...\src
            session = fullfile(here, 'session');
            if ~isfolder(session), mkdir(session); end
            obj.LogFile = fullfile(session, 'sim_log.txt');
            obj.PlotFile = fullfile(session, 'analytics.png');
            if isfile(obj.PlotFile), delete(obj.PlotFile); end
            obj.Port = s.port;

            switch lower(s.path)
                case 'bicycle_model'   % your fab_sim/bicycle_model.py, on whatever path it loads
                    module = 'fab_sim.bicycle_model'; args = '';
                case 'demo',   module = 'fab_brush.drive_drawn_path'; args = '--demo';
                case 'stroke', module = 'fab_brush.drive_drawn_path'; args = sprintf('--csv "%s"', FabSim.wslPath(s.csv));
                otherwise
                    error('FabSim:path', 'settings.path must be bicycle_model, demo or stroke (got "%s").', s.path);
            end
            if ~s.viewer && ~strcmp(module, 'fab_sim.bicycle_model'), args = [args ' --no-viewer']; end
            cmd = sprintf(['python3 -u -m %s --controller matlab --port %d ' ...
                '--ctrl-rate %g --speed %g --save-plot "%s" %s'], module, s.port, s.ctrl_rate, ...
                s.speed, FabSim.wslPath(obj.PlotFile), args);

            % The command goes in a small script so no quoting is lost on the way to WSL.
            script = fullfile(session, 'launch_sim.sh');
            lines = {
                '#!/bin/bash'
                '# written by FabSim.launchSim (MATLAB) - recreated every run'
                'pkill -f "(fab_brush.drive_|fab_sim.bicycle_model).*--controller matlab" 2>/dev/null && sleep 0.5'
                'source /opt/ros/humble/setup.bash 2>/dev/null'
                sprintf('cd "%s"', FabSim.wslPath(pkgWin))
                sprintf('export PYTHONPATH="%s:%s:$PYTHONPATH"', FabSim.wslPath(pkgWin), ...
                        FabSim.wslPath(fullfile(srcWin, 'fab_sim')))
                'export MPLBACKEND=Agg'
                ['exec ' cmd]
                };
            fid = fopen(script, 'w');  fprintf(fid, '%s\n', lines{:});  fclose(fid);

            wslArgs = {'wsl.exe'};
            if isfield(s, 'wsl_distro') && ~isempty(s.wsl_distro)
                wslArgs = [wslArgs, {'-d', s.wsl_distro}];
            end
            pb = java.lang.ProcessBuilder([wslArgs, {'-e', 'bash', '-l', FabSim.wslPath(script)}]);
            pb.redirectErrorStream(true);
            pb.redirectOutput(java.io.File(obj.LogFile));
            obj.Proc = pb.start();
            fprintf('Starting the sim in WSL (%s, %s)...\n', module, s.path);
        end

        % ------------------------------------------------------------ session
        function info = connect(obj, waitSeconds)
            % Say hello until the sim answers with the session details.
            if nargin < 2, waitSeconds = 120; end
            t0 = tic;
            msg = [];
            while isempty(msg) || ~strcmp(msg.type, 'start')
                obj.checkAlive();
                if toc(t0) > waitSeconds
                    error('FabSim:noSim', ['No answer from the sim at %s:%d after %g s. ' ...
                        'See %s'], obj.Host, obj.Port, waitSeconds, obj.LogFile);
                end
                obj.sendMsg(struct('type', 'hello', 'name', 'MATLAB'));
                msg = obj.recvMsg(0.5);
            end
            info = msg;
            info.path = readmatrix(msg.path_file);           % N x 2, columns x, y (m)
            if size(info.path, 1) ~= msg.n_points
                error('FabSim:path', 'Path file has %d points, the sim says %d.', ...
                    size(info.path, 1), msg.n_points);
            end
            info.closed = logical(msg.closed);
            obj.Info = info;
            obj.sendMsg(struct('type', 'ready', 'name', 'MATLAB'));
            fprintf('Connected: %d-point %s path, control every %.0f ms, target %.2f m/s.\n', ...
                msg.n_points, ternary(info.closed, 'closed', 'open'), 1000 * msg.ctrl_dt, msg.speed);
        end

        function [state, done] = receive(obj, waitSeconds)
            % Wait for the next car state. done = true when the sim has finished.
            if nargin < 2, waitSeconds = 60; end
            t0 = tic;
            while toc(t0) < waitSeconds
                msg = obj.recvMsg(1.0);
                if isempty(msg)
                    obj.checkAlive();
                    continue
                end
                switch msg.type
                    case 'stop'
                        state = []; done = true;
                        obj.Finished = true;
                        if isfield(msg, 'summary'), obj.Summary = msg.summary; end
                        fprintf('Sim finished (%s).\n', msg.reason);
                        return
                    case 'state'
                        if msg.k == obj.LastK          % sim missed our reply: send it again
                            obj.sendMsg(obj.LastCmd);
                            continue
                        end
                        state = msg; done = false;
                        return
                end
            end
            error('FabSim:timeout', 'No state from the sim for %g s.', waitSeconds);
        end

        function send(obj, k, steer, speed, drive)
            % Reply to state k with a steering angle and a target speed (or raw drive).
            cmd = struct('type', 'cmd', 'k', k, 'steer', double(steer));
            if nargin >= 4 && ~isempty(speed), cmd.speed = double(speed); end
            if nargin >= 5 && ~isempty(drive), cmd.drive = double(drive); end
            obj.LastK = k;
            obj.LastCmd = cmd;
            obj.sendMsg(cmd);
        end

        % ------------------------------------------------------------ stop
        function quit(obj, reason)
            % Ask the sim to stop now (it still sends its results back).
            if nargin < 2, reason = 'stopped in MATLAB'; end
            if obj.Finished || isempty(obj.Info), return; end
            for attempt = 1:3
                obj.sendMsg(struct('type', 'quit', 'reason', reason));
                t0 = tic;
                while toc(t0) < 1.0
                    msg = obj.recvMsg(0.2);
                    if ~isempty(msg) && strcmp(msg.type, 'stop')
                        obj.Finished = true;
                        if isfield(msg, 'summary'), obj.Summary = msg.summary; end
                        return
                    end
                end
            end
        end

        function ok = waitForExit(obj, seconds)
            % Wait for the sim process to finish (it saves its plot first).
            ok = true;
            if isempty(obj.Proc), return; end
            t0 = tic;
            while obj.Proc.isAlive() && toc(t0) < seconds
                pause(0.1);
            end
            ok = ~obj.Proc.isAlive();
        end

        function delete(obj)
            try
                if ~isempty(obj.Proc) && obj.Proc.isAlive()
                    obj.quit('MATLAB closed the connection');
                    if ~obj.waitForExit(5), obj.Proc.destroy(); end
                end
            catch
            end
            if ~isempty(obj.U), obj.U.close(); end
            obj.U = [];
        end
    end

    methods (Access = private)
        function sendMsg(obj, s)
            b = typecast(unicode2native(jsonencode(s), 'UTF-8'), 'int8');
            obj.U.send(java.net.DatagramPacket(b, numel(b), obj.Addr, obj.Port));
        end

        function msg = recvMsg(obj, timeout)
            % One JSON message, or [] if nothing arrives within `timeout` seconds.
            msg = [];
            obj.U.setSoTimeout(max(1, round(1000 * timeout)));
            p = java.net.DatagramPacket(obj.Buf, numel(obj.Buf));
            try
                obj.U.receive(p);                      % blocks until a message or the timeout
            catch err
                if contains(err.message, 'SocketTimeoutException'), return; end
                rethrow(err);
            end
            d = typecast(p.getData(), 'uint8');
            msg = jsondecode(native2unicode(d(1:p.getLength())', 'UTF-8'));
        end

        function checkAlive(obj)
            % If we started the sim and it has exited unexpectedly, show why.
            if isempty(obj.Proc) || obj.Proc.isAlive() || obj.Finished, return; end
            tail = '';
            if isfile(obj.LogFile)
                txt = strsplit(fileread(obj.LogFile), newline);
                tail = strjoin(txt(max(1, end - 15):end), newline);
            end
            error('FabSim:simExited', 'The sim in WSL stopped unexpectedly:\n%s', tail);
        end
    end

    methods (Static)
        function ip = findWsl()
            % Address to reach the sim in WSL.
            % Mirrored networking (networkingMode=mirrored in .wslconfig): WSL shares
            % Windows' IP addresses, so replies to them stay inside WSL; use localhost.
            [status, mode] = system('wsl.exe -e wslinfo --networking-mode');
            if status == 0 && contains(mode, 'mirrored')
                ip = '127.0.0.1';
                return
            end
            % NAT (the default): WSL's own IP address (it changes after a reboot).
            [status, out] = system('wsl.exe hostname -I');
            parts = strsplit(strtrim(out));
            if status ~= 0 || isempty(parts{1})
                error('FabSim:wsl', ['Could not find WSL''s IP address. Pass it yourself: ' ...
                    'FabSim(''172.x.x.x'').']);
            end
            ip = parts{1};
        end

        function p = wslPath(winPath)
            % C:\Users\me\file.csv  ->  /mnt/c/Users/me/file.csv
            p = char(winPath);
            if numel(p) >= 2 && p(2) == ':'
                p = ['/mnt/' lower(p(1)) strrep(p(3:end), '\', '/')];
            else
                p = strrep(p, '\', '/');
            end
        end

        function s = current(newSession)
            % Shared session for Simulink: the model's InitFcn connects and
            % stores it here; the FabSimBlock in the model picks it up.
            persistent S
            if nargin > 0, S = newSession; end
            s = S;
        end
    end
end

function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end
