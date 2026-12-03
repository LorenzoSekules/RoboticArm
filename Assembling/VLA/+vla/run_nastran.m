function info = run_nastran(bdfFile, p)
%VLA.RUN_NASTRAN  Run MSC Nastran on a deck and check that it completed.
%
%   info = vla.run_nastran(bdfFile, p)
%
%   * A batch file run_<job>.bat is written next to the deck and executed
%     (it can also be double-clicked to run the job by hand). It sets
%     COMSPEC to the wmic shim (tools/nastran_shim): the Nastran 2022.2
%     launcher crashes on Windows builds without wmic. From MATLAB the
%     COMSPEC change must live in a .bat: system() refuses it inline.
%   * The licence comes from the network server 27000@licensec7, reachable
%     only from the ISAE network or VPN.
%   * Errors are explicit: launcher crash, licence missing, FATAL messages.
%   info: f06 file, elapsed time, launcher output.

[folder, job] = fileparts(bdfFile);
for ext = {'.f06', '.f04', '.log', '.xdb'}
    fo = fullfile(folder, [job ext{1}]);
    if isfile(fo), delete(fo); end
end
batFile = fullfile(folder, ['run_' job '.bat']);
fb = fopen(batFile, 'w');
fprintf(fb, '@echo off\r\nrem Runs MSC Nastran on %s.bdf (written by the VLA scripts)\r\n', job);
fprintf(fb, 'cd /d "%%~dp0"\r\n');
if isfile(p.dir.shim)
    fprintf(fb, 'rem the Nastran launcher needs the wmic shim on recent Windows builds\r\n');
    fprintf(fb, 'set "COMSPEC=%s"\r\n', p.dir.shim);
end
fprintf(fb, '"%s" %s.bdf scr=yes old=no memory=%s\r\n', p.analysis.nastranExe, job, p.analysis.memory);
fclose(fb);

tRun = tic;
f06  = fullfile(folder, [job '.f06']);  logF = fullfile(folder, [job '.log']);
for attempt = 1:3
    [st, txt] = system(['"' batFile '"']);
    t0 = tic;                                   % the launcher normally returns at the end of the job
    while toc(t0) < 3600
        if isfile(logF) && contains(fileread(logF), 'MSC Nastran finished'), break; end
        if ~isfile(logF) && toc(t0) > 90, break; end
        pause(2);
    end
    if ~isfile(f06)
        error(['Nastran did not start (no %s.f06). Launcher output:\n%s\n' ...
               'If it only shows a "wmic" message, the launcher crashed: check p.dir.shim.'], job, txt);
    end
    txt06 = fileread(f06);
    % "USER FATAL MESSAGE 1250 (BIOERS) ... access denied" on a scratch file
    % in C:\SCRATCH: a transient lock (antivirus scan of the new file). Retry.
    if contains(txt06, 'BIOERS') && attempt < 3
        fprintf('  Nastran scratch file locked (BIOERS): retrying in 10 s...\n');
        pause(10);
        continue
    end
    break
end
if contains(txt06, 'AUTHORIZATION ERROR')
    error(['Nastran could not get a licence (USER FATAL MESSAGE 3060).\n' ...
           'Connect the PC to the ISAE network / VPN and run again. The deck %s.bdf is written.'], job);
elseif contains(txt06, 'FATAL')
    k = strfind(txt06, 'FATAL');
    error('FATAL message in %s.f06:\n%s', job, txt06(max(1, k(1) - 200):min(end, k(1) + 600)));
end
info.f06 = f06;  info.time = toc(tRun);  info.status = st;  info.output = txt;
d = dir(f06);  info.MB = d.bytes/1e6;
end
