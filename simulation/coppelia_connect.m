function [client, sim] = coppelia_connect(params)
% Connects to a running CoppeliaSim (4.6+) through the ZMQ Remote API.
% Shared by CoppeliaViewer (kinematic display) and CoppeliaPlant (physics).
    add_client_path(params.coppelia.client_path);

    % The CoppeliaSim client is built on JeroMQ (Java). MATLAB R2025a+ no longer
    % bundles a Java runtime, so one must be installed and selected with jenv.
    if ~usejava('jvm')
        error(['CoppeliaSim''s MATLAB client needs Java, but MATLAB has no Java runtime.\n' ...
               'Install a JDK (e.g. Amazon Corretto 21), then run jenv("<JDK folder>") ' ...
               'in MATLAB and restart MATLAB. See https://www.mathworks.com/matlab-openjdk'], []);
    end

    % The ZMQ client blocks forever if nothing is listening, so check first.
    try
        s = java.net.Socket();
        s.connect(java.net.InetSocketAddress('127.0.0.1', 23000), 1000);
        s.close();
    catch err
        error('Cannot reach CoppeliaSim on 127.0.0.1:23000 (%s). Start it first.', err.message);
    end

    % The client downloads jeromq.jar into the current folder; keep it out of the repo.
    cache = fullfile(prefdir, 'coppelia_zmq');
    if ~isfolder(cache), mkdir(cache); end
    old = cd(cache);
    restore = onCleanup(@() cd(old));
    client = RemoteAPIClient();
    sim    = client.require('sim');
end

function add_client_path(client_path)
    if exist('RemoteAPIClient') > 0, return; end %#ok<EXIST>
    sub = fullfile('programming', 'zmqRemoteApi', 'clients', 'matlab');
    cands = [string(client_path), ...
             fullfile(getenv('COPPELIASIM_ROOT_DIR'), sub), ...
             fullfile("C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu", sub), ...
             fullfile("C:\Program Files\CoppeliaRobotics\CoppeliaSim", sub)];
    for c = cands
        if strlength(c) > 0 && isfolder(c)
            addpath(c);
            return;
        end
    end
    error('CoppeliaSim MATLAB client not found; set params.coppelia.client_path in config.m.');
end
