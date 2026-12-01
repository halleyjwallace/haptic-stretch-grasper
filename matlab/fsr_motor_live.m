%% fsr_motor_live.m
% Live plot + logging for fsr_motor_test.ino (Elegoo UNO R3).
% Close the Arduino Serial Monitor first - only one program can own the port.
%
% Type commands in the box at the bottom of the figure (f 150, r 100, s, m, z, t)
% and press Enter. CLOSE THE FIGURE to stop: the motor is stopped and data is
% saved to fsr_motor_log.csv in the current folder.

clear; clc;

% ---- find your port: e.g. "/dev/cu.usbmodem14101" on a Mac
ports = serialportlist("available");
disp(ports);
portName = ports(end);            % <-- change if the wrong port is picked
baud     = 115200;
windowS  = 10;                    % seconds shown on screen

sp = serialport(portName, baud);
configureTerminator(sp, "LF");
pause(2);                          % UNO resets when the port opens
flush(sp);

% ---- figure ----
fig = figure('Name', 'FSR + N20 motor', 'NumberTitle', 'off');
ax1 = subplot(3,1,1); hF = animatedline(ax1, 'Color', [0.1 0.4 0.8]);
ylabel(ax1, 'FSR raw (ADC)'); grid(ax1, 'on'); ylim(ax1, [0 1023]);
ax2 = subplot(3,1,2); hR = animatedline(ax2, 'Color', [0.8 0.3 0.1]);
ylabel(ax2, 'Output RPM'); grid(ax2, 'on');
ax3 = subplot(3,1,3); hP = animatedline(ax3, 'Color', [0.2 0.6 0.2]);
ylabel(ax3, 'PWM cmd'); xlabel(ax3, 'time (s)'); grid(ax3, 'on'); ylim(ax3, [-260 260]);
linkaxes([ax1 ax2 ax3], 'x');

uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.01 0.005 0.12 0.035], 'String', 'Command:');
uicontrol(fig, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.13 0.005 0.30 0.04], ...
    'Callback', @(src, ~) writeline(sp, string(src.String)));
uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.45 0.005 0.12 0.04], 'String', 'STOP', ...
    'Callback', @(~, ~) writeline(sp, "s"));

data = zeros(0, 8);   % ms, raw, volts, ohms, forceEst, count, rpm, pwm
t0 = [];
disp('Streaming... close the figure to stop.');

while isvalid(fig)
    if sp.NumBytesAvailable == 0
        drawnow; pause(0.005); continue;
    end
    line = strtrim(readline(sp));
    if startsWith(line, "#")              % status/help messages from Arduino
        disp(line); continue;
    end
    v = str2double(split(line, ","))';
    if numel(v) ~= 8 || any(isnan(v)), continue; end

    if isempty(t0), t0 = v(1); end
    t = (v(1) - t0) / 1000;
    data(end+1, :) = v; %#ok<SAGROW>

    addpoints(hF, t, v(2));
    addpoints(hR, t, v(7));
    addpoints(hP, t, v(8));
    xlim(ax1, [max(0, t - windowS), max(windowS, t)]);
    drawnow limitrate;
end

% ---- shutdown ----
writeline(sp, "s");                       % stop motor
clear sp
if ~isempty(data)
    T = array2table(data, 'VariableNames', ...
        {'ms','fsrRaw','fsrVolts','fsrOhms','forceEst_g','encCount','rpm','pwm'});
    writetable(T, 'fsr_motor_log.csv');
    fprintf('Saved %d rows to fsr_motor_log.csv\n', height(T));
end
