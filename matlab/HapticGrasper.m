function HapticGrasper(mode, outDir)
%HAPTICGRASPER  One-screen app for the haptic grasper (Arduino sketch: ../arduino/haptic_range).
%
%   Upload code -> Connect -> Rest, Max -> pick haptic settings -> Send -> squeeze.
%   Record / Save CSV keeps a trial (time, bend %, FSR 1 %, FSR 2 %, servo angle).

if nargin < 1, mode = ""; end
if nargin < 2, outDir = tempdir; end

appDir = fileparts(mfilename('fullpath'));
SKETCH = fullfile(appDir, '..', 'arduino', 'haptic_range');
WIN = 375;                                   % 15 s at 25 Hz
NEED_ITEMS = {'Either FSR (stronger one)','Both FSRs (weaker one)','FSR 1 only','FSR 2 only'};
MODE_ITEMS = {'Stretch follows force (QuadStretcher)','Force bands -> fixed angles','On/off: move while pressed'};
PLOT_ITEMS = {'Raw volts (troubleshoot, no calibration needed)','% of max (after Rest / Max)'};
SRC_ITEMS  = {'FSR force','Flex bend'};
DIR_ITEMS  = {'Up (90 -> 160)','Down (90 -> 20)'};
GREEN = [0.1 0.55 0.2]; RED = [0.8 0.1 0.1]; GREY = [0.4 0.4 0.4];
C1 = [0 0.45 0.74]; C2 = [0.47 0.67 0.19]; CA = [0.85 0.33 0.1];

sp = []; tmr = []; rx = ""; gotData = false; cfgAsked = false;
buf = nan(WIN, 10); rec = zeros(0, 10); recording = false;   % ms,bend%,f1%,f2%,used%,band,angle,flexV,f1V,f2V
bandH = gobjects(0);

% ------------------------------------------------------------------ layout
fig = uifigure('Name','Haptic Grasper','Position',[50 50 1160 720]);
fig.CloseRequestFcn = @onClose;
g = uigridlayout(fig,[1 2]); g.ColumnWidth = {380,'1x'};

L = uigridlayout(g,[17 2]); L.ColumnWidth = {150,'1x'}; L.RowSpacing = 6;
L.RowHeight = {30,30,'fit',8,'fit',38,'fit',8,'fit',28,28,28,28,28,'1x',32,'fit'};

ddPort = uidropdown(L,'Items',portList()); at(ddPort,1,1);
btnConn = uibutton(L,'Text','Connect','FontWeight','bold','ButtonPushedFcn',@onConnect); at(btnConn,1,2);
at(uibutton(L,'Text','Upload code','ButtonPushedFcn',@onUpload),2,1);
at(uibutton(L,'Text','Refresh ports','ButtonPushedFcn',@(~,~) set(ddPort,'Items',portList())),2,2);
lblStatus = uilabel(L,'Text','Not connected','WordWrap','on','FontColor',GREY); at(lblStatus,3,[1 2]);

at(uilabel(L,'Text',''),4,[1 2]);
at(uilabel(L,'Text',sprintf('CALIBRATE  -  open, hands off: Rest.\nThen Max and squeeze HARD 2-3 times.'), ...
    'FontWeight','bold','WordWrap','on'),5,[1 2]);
at(uibutton(L,'Text','1. Rest','FontSize',15,'ButtonPushedFcn',@(~,~) send("rest")),6,1);
at(uibutton(L,'Text','2. Max','FontSize',15,'ButtonPushedFcn',@(~,~) send("max")),6,2);
lblCal = uilabel(L,'Text','','WordWrap','on'); at(lblCal,7,[1 2]);

at(uilabel(L,'Text',''),8,[1 2]);
at(uilabel(L,'Text','HAPTICS','FontWeight','bold'),9,[1 2]);
at(uilabel(L,'Text','Mode'),10,1);
ddMode = uidropdown(L,'Items',MODE_ITEMS,'ValueChangedFcn',@(~,~) modeView()); at(ddMode,10,2);
at(uilabel(L,'Text','Input'),11,1);
ddSrc = uidropdown(L,'Items',SRC_ITEMS); at(ddSrc,11,2);
at(uilabel(L,'Text','Which FSR'),12,1);
ddNeed = uidropdown(L,'Items',NEED_ITEMS); at(ddNeed,12,2);
at(uilabel(L,'Text','Stretch direction'),13,1);
dirG = uigridlayout(L,[1 2]); dirG.Padding = [0 0 0 0]; dirG.ColumnWidth = {'1x',80}; at(dirG,13,2);
ddDir = uidropdown(dirG,'Items',DIR_ITEMS);
spMax = uispinner(dirG,'Limits',[0 70],'Value',70,'Step',5,'ValueDisplayFormat',['%.0f' char(176)],'Tooltip','max stretch');
at(uilabel(L,'Text','Ignore below (%)'),14,1);
spDead = uispinner(L,'Limits',[0 50],'Value',5,'Tooltip','force % treated as zero (removes rest noise)', ...
    'ValueChangedFcn',@(~,~) modeView()); at(spDead,14,2);
tbl = uitable(L,'Data',array2table([10 35 110; 35 65 130; 65 100 160; 0 0 0; 0 0 0], ...
    'VariableNames',{'from_pct','to_pct','angle_deg'}),'ColumnEditable',true,'RowName',{'1','2','3','4','5'}, ...
    'CellEditCallback',@(~,~) modeView());
at(tbl,15,[1 2]);
lblProp = uilabel(L,'Text',sprintf(['servo = 90 + gain x magnitude x 70  (QuadStretcher)\n' ...
    'magnitude = input %% above "Ignore below", scaled 0..1']),'WordWrap','on','FontColor',GREY,'VerticalAlignment','top');
at(lblProp,15,[1 2]);
onG = uigridlayout(L,[4 2]); onG.Padding = [0 0 0 0]; onG.ColumnWidth = {150,'1x'}; onG.RowHeight = {28,28,28,'fit'};
at(onG,15,[1 2]);
uilabel(onG,'Text','Turn ON above (V)');
spVon = uispinner(onG,'Limits',[0.05 4.9],'Value',1.0,'Step',0.1,'ValueDisplayFormat','%.2f V','ValueChangedFcn',@(~,~) modeView());
uilabel(onG,'Text','Turn OFF below (V)');
spVoff = uispinner(onG,'Limits',[0 4.8],'Value',0.3,'Step',0.1,'ValueDisplayFormat','%.2f V','ValueChangedFcn',@(~,~) modeView());
uilabel(onG,'Text','ON angle');
spAng = uispinner(onG,'Limits',[20 160],'Value',160,'Step',5,'ValueDisplayFormat',['%.0f' char(176)]);
lblOn = uilabel(onG,'Text',['Pressed above ON: servos go to the ON angle. Below OFF: back to 90' char(176) '.'], ...
    'WordWrap','on','FontColor',GREY);
lblOn.Layout.Row = 4; lblOn.Layout.Column = [1 2];
at(uibutton(L,'Text','Send settings to Arduino','FontWeight','bold','ButtonPushedFcn',@onSend),16,[1 2]);
recG = uigridlayout(L,[2 2]); recG.Padding = [0 6 0 0]; recG.RowHeight = {34,'fit'}; at(recG,17,[1 2]);
btnRec = uibutton(recG,'Text',[char(9679) ' Record'],'FontSize',14,'ButtonPushedFcn',@onRecord);
uibutton(recG,'Text','Save CSV','FontSize',14,'ButtonPushedFcn',@onSave);
lblRec = uilabel(recG,'Text','','WordWrap','on'); lblRec.Layout.Row = 2; lblRec.Layout.Column = [1 2];

R = uigridlayout(g,[4 1]); R.RowHeight = {80,'fit','2x','1x'};
big = uigridlayout(R,[1 4]); big.ColumnWidth = {'1x','1x','1x','1.2x'};
lblF1 = bigLabel(big,'FSR 1',C1); lblF2 = bigLabel(big,'FSR 2',C2); lblFx = bigLabel(big,'Flex',[0.4 0.4 0.4]); lblA = bigLabel(big,'Servo',CA);
plotG = uigridlayout(R,[1 2]); plotG.Padding = [0 0 0 0]; plotG.ColumnWidth = {300,'1x'};
ddPlot = uidropdown(plotG,'Items',PLOT_ITEMS,'ValueChangedFcn',@(~,~) modeView());
uilabel(plotG,'Text',['Check: FSR ~0 V at rest, rises when pressed. Stuck at 0 V = no 5 V reaching it. ' ...
    'Stuck at 5 V = resistor missing. Flex changes when bent.'],'WordWrap','on','FontColor',GREY,'FontSize',11);
axF = uiaxes(R); hold(axF,'on'); grid(axF,'on');
ylabel(axF,'% of max'); ylim(axF,[0 105]); xlim(axF,[-15 0]);
lnF1 = plot(axF, nan, nan, '-', 'LineWidth', 1.6, 'Color', C1, 'DisplayName', 'FSR 1');
lnF2 = plot(axF, nan, nan, '-', 'LineWidth', 1.6, 'Color', C2, 'DisplayName', 'FSR 2');
lnB  = plot(axF, nan, nan, ':', 'LineWidth', 1.4, 'Color', [0.5 0.5 0.5], 'DisplayName', 'flex bend');
legend(axF, [lnF1 lnF2 lnB], 'Location', 'northwest', 'AutoUpdate', 'off');
axA = uiaxes(R); grid(axA,'on'); hold(axA,'on');
xlabel(axA,'time (s)'); ylabel(axA,'servo (deg)'); ylim(axA,[15 165]); xlim(axA,[-15 0]);
yline(axA, 90, '--', 'neutral', 'Color', [0.6 0.6 0.6]);
lnA = stairs(axA, nan, nan, '-', 'LineWidth', 1.8, 'Color', CA);

modeView();
if mode == "selftest", selfTest(); end

% ------------------------------------------------------------------ upload
    function onUpload(~,~)
        port = string(ddPort.Value);
        if port == "(none found)", uialert(fig,'Plug in the Arduino and click Refresh ports.','No port'); return; end
        if ~isempty(sp), disconnect(); pause(0.3); end
        cli = findCli();
        if isempty(cli), uialert(fig,'arduino-cli not found. Upload from the Arduino IDE instead.','No arduino-cli'); return; end
        fqbn = detectBoard(cli, port);
        status(GREY, sprintf('Compiling and uploading to %s (about 20 s)...', fqbn)); drawnow;
        cmd = sprintf('"%s" compile --upload -b %s -p %s "%s" 2>&1', cli, fqbn, port, SKETCH);
        [st, out] = system(cmd);
        if st == 0
            status(GREEN, [char(10003) ' Code uploaded. Connecting...']); drawnow; pause(0.5);
            onConnect();
        else
            lines = splitlines(strtrim(out));
            status(RED, [char(10007) ' Upload failed']);
            uialert(fig, strjoin(lines(max(1,end-6):end), newline), 'Upload failed');
        end
    end

    function fqbn = detectBoard(cli, port)
        % ask arduino-cli which board is on this port; default to Nano Every
        fqbn = 'arduino:megaavr:nona4809';
        [st, out] = system(sprintf('"%s" board list 2>&1', cli));
        if st ~= 0, return; end
        for ln = splitlines(string(out))'
            if startsWith(ln, port)
                tok = regexp(ln, '(arduino:\w+:\w+)', 'tokens', 'once');
                if ~isempty(tok), fqbn = char(tok{1}); end
            end
        end
    end

    function cli = findCli()
        cands = {fullfile(getenv('HOME'),'.local','bin','arduino-cli'), '/opt/homebrew/bin/arduino-cli', ...
                 '/usr/local/bin/arduino-cli', 'C:\Program Files\Arduino CLI\arduino-cli.exe'};
        cli = '';
        for k = 1:numel(cands), if isfile(cands{k}), cli = cands{k}; return; end, end
        [st, p] = system('which arduino-cli');
        if st == 0, cli = strtrim(p); end
    end

% ------------------------------------------------------------------ serial
    function onConnect(~,~)
        if ~isempty(sp), disconnect(); return; end
        port = string(ddPort.Value);
        try
            sp = serialport(port, 115200); configureTerminator(sp, "LF"); flush(sp);
        catch ME
            sp = [];
            uialert(fig, sprintf('Could not open %s.\n%s\n\nClose the Arduino Serial Monitor and try again.', ...
                port, ME.message), 'Connection failed');
            return;
        end
        rx = ""; gotData = false; cfgAsked = false;
        tmr = timer('ExecutionMode','fixedSpacing','Period',0.04,'BusyMode','drop','TimerFcn',@poll);
        start(tmr);
        btnConn.Text = 'Disconnect'; status(GREY, 'Connected - waiting for the Arduino (2 s)...');
    end

    function disconnect()
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        tmr = []; sp = [];
        btnConn.Text = 'Connect'; status(GREY, 'Not connected');
    end

    function send(cmd)
        if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
        writeline(sp, cmd);
        if cmd == "rest", status(GREY, 'Rest: hands off...'); end
        if cmd == "max",  status(RED, 'SQUEEZE HARD 2-3 times now (4 s)...'); end
    end

    function poll(~,~)
        try
            if isempty(sp) || ~isvalid(fig), return; end
            n = sp.NumBytesAvailable;
            if n == 0, return; end
            parts = split(rx + string(read(sp, n, "char")), newline);
            rx = parts(end);
            for k = 1:numel(parts) - 1, handleLine(strtrim(parts(k))); end
            refreshLive();
        catch ME
            status(RED, "error: " + ME.message);
        end
    end

    function handleLine(s)
        if startsWith(s, "CFG,")
            applyCfg(str2double(split(extractAfter(s, "CFG,"), ",")));
        elseif startsWith(s, "#")
            if contains(s, "REST saved"), status(GREEN, [char(10003) ' Rest saved. Now click Max.']); end
            if contains(s, "MAX saved"),  status(GREEN, [char(10003) ' Max saved. Squeeze to test.']); end
        else
            v = str2double(split(s, ","));
            if numel(v) == 10 && all(~isnan(v))
                buf = [buf(2:end,:); v'];
                if recording, rec(end+1,:) = v'; end
                if ~gotData, gotData = true; status(GREEN, [char(10003) ' Receiving data']); end
                if ~cfgAsked && ~isempty(sp), cfgAsked = true; writeline(sp, "cfg"); end
            end
        end
    end

% ------------------------------------------------------------------ settings
    function applyCfg(v)
        % need, (lo,hi,ang)x5, cal x3, mode, src, gain*100, dead, smooth*100, von*100, voff*100, onAngle
        if numel(v) ~= 27, return; end
        ddNeed.Value = NEED_ITEMS{v(1) + 1};
        B = reshape(v(2:16), 3, 5)'; B(B(:,3) == 0, :) = 0;
        tbl.Data = array2table(B, 'VariableNames', {'from_pct','to_pct','angle_deg'});
        ok = v(17:19) == 1;
        if all(ok(2:3))
            lblCal.Text = [char(10003) ' FSRs calibrated' ternary(ok(1), ' (flex too)', '')]; lblCal.FontColor = GREEN;
        else
            nm = {'flex','FSR 1','FSR 2'};
            lblCal.Text = [char(10007) ' Not calibrated: ' strjoin(nm(~ok), ', ')]; lblCal.FontColor = RED;
        end
        ddMode.Value = MODE_ITEMS{v(20) + 1};
        ddSrc.Value  = SRC_ITEMS{v(21) + 1};
        gain = v(22) / 100;
        ddDir.Value = DIR_ITEMS{1 + (gain < 0)};
        spMax.Value = min(70, round(abs(gain) * 70));
        spDead.Value = v(23);
        spVon.Value = v(25) / 100; spVoff.Value = v(26) / 100; spAng.Value = v(27);
        modeView();
    end

    function onSend(~,~)
        if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
        modes = ["prop","bands","onoff"]; srcs = ["force","bend"]; needs = ["any","both","1","2"];
        sgn = 1 - 2 * strcmp(ddDir.Value, DIR_ITEMS{2});
        cmds = ["mode " + modes(strcmp(MODE_ITEMS, ddMode.Value)), ...
                "src " + srcs(strcmp(SRC_ITEMS, ddSrc.Value)), ...
                "need " + needs(strcmp(NEED_ITEMS, ddNeed.Value)), ...
                sprintf("gain %.2f", sgn * spMax.Value / 70), ...
                sprintf("dead %g", spDead.Value), ...
                sprintf("von %.2f", spVon.Value), sprintf("voff %.2f", min(spVoff.Value, spVon.Value - 0.05)), ...
                sprintf("angle %d", round(spAng.Value))];
        B = table2array(tbl.Data);
        for b = 1:5
            if B(b,3) > 0 && B(b,2) > B(b,1)
                cmds(end+1) = sprintf("band %d %g %g %d", b, B(b,1), B(b,2), round(B(b,3))); %#ok<AGROW>
            else
                cmds(end+1) = sprintf("band %d off", b); %#ok<AGROW>
            end
        end
        for c = cmds, writeline(sp, c); pause(0.12); end
        status(GREEN, [char(10003) ' Settings sent (saved on the Arduino)']);
        modeView();
    end

    function modeView()
        m = find(strcmp(MODE_ITEMS, ddMode.Value));       % 1 prop, 2 bands, 3 on/off
        volts = strcmp(ddPlot.Value, PLOT_ITEMS{1});
        tbl.Visible = m == 2; lblProp.Visible = m == 1; onG.Visible = m == 3;
        ddDir.Enable = m == 1; spMax.Enable = m == 1; spDead.Enable = m == 1;
        delete(bandH); bandH = gobjects(0);
        if volts
            ylabel(axF,'volts'); ylim(axF,[0 5.2]);
        else
            ylabel(axF,'% of max'); ylim(axF,[0 105]);
        end
        if volts
            if m == 3
                bandH = [yline(axF, spVon.Value, '-', 'ON', 'Color', [0.8 0.1 0.1], 'LineWidth', 1.2), ...
                         yline(axF, spVoff.Value, '--', 'OFF', 'Color', [0.4 0.4 0.4])];
            end
        elseif m == 2
            B = table2array(tbl.Data); cols = lines(5);
            for b = 1:5
                if B(b,3) > 0 && B(b,2) > B(b,1)
                    bandH(end+1) = yregion(axF, B(b,1), B(b,2), 'FaceColor', cols(b,:), 'FaceAlpha', 0.08); %#ok<AGROW>
                    bandH(end+1) = text(axF, -0.2, (B(b,1)+B(b,2))/2, sprintf('band %d: %d%s', b, round(B(b,3)), char(176)), ...
                        'Color', [0.35 0.35 0.35], 'HorizontalAlignment', 'right'); %#ok<AGROW>
                end
            end
        else
            bandH = yline(axF, spDead.Value, '--', 'ignore below', 'Color', [0.6 0.6 0.6]);
        end
    end

% ------------------------------------------------------------------ live view
    function refreshLive()
        ok = ~isnan(buf(:,1));
        if ~any(ok), return; end
        t = (buf(ok,1) - buf(end,1)) / 1000;
        if strcmp(ddPlot.Value, PLOT_ITEMS{1}), cols = [9 10 8]; else, cols = [3 4 2]; end
        set(lnF1, 'XData', t, 'YData', buf(ok,cols(1)));
        set(lnF2, 'XData', t, 'YData', buf(ok,cols(2)));
        set(lnB,  'XData', t, 'YData', buf(ok,cols(3)));
        set(lnA,  'XData', t, 'YData', buf(ok,7));
        last = buf(end,:);
        lblF1.Text = sprintf('FSR 1\n%.2f V  %.0f%%', last(9), last(3));
        lblF2.Text = sprintf('FSR 2\n%.2f V  %.0f%%', last(10), last(4));
        lblFx.Text = sprintf('Flex\n%.2f V  %.0f%%', last(8), last(2));
        if abs(last(7) - 90) > 2
            lblA.Text = sprintf('Servo\n%d%s  stretching', last(7), char(176));
        else
            lblA.Text = sprintf('Servo\n%d%s  neutral', last(7), char(176));
        end
        if recording, lblRec.Text = sprintf('Recording... %.1f s', size(rec,1) / 25); end
    end

% ------------------------------------------------------------------ record / save
    function onRecord(~,~)
        if ~recording
            rec = zeros(0, 7); recording = true;
            btnRec.Text = [char(9632) ' Stop']; lblRec.Text = 'Recording...';
        else
            recording = false; btnRec.Text = [char(9679) ' Record'];
            lblRec.Text = sprintf('Recorded %.1f s. Click Save CSV.', size(rec,1) / 25);
        end
    end

    function onSave(~,~)
        if isempty(rec), uialert(fig,'Nothing recorded yet.','No data'); return; end
        [f, p] = uiputfile('*.csv','Save recording', ['grasp_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.csv']);
        figure(fig);
        if isequal(f, 0), return; end
        T = array2table([(rec(:,1) - rec(1,1)) / 1000, rec(:,2:10)], 'VariableNames', ...
            {'time_s','bend_pct','fsr1_pct','fsr2_pct','input_pct','band','servo_deg','flex_V','fsr1_V','fsr2_V'});
        writetable(T, fullfile(p, f));
        lblRec.Text = sprintf('%s Saved %s', char(10003), fullfile(p, f));
    end

% ------------------------------------------------------------------ helpers
    function status(c, txt), lblStatus.Text = txt; lblStatus.FontColor = c; end
    function at(h, r, c), h.Layout.Row = r; h.Layout.Column = c; end

    function h = bigLabel(parent, name, c)
        h = uilabel(parent,'Text',sprintf('%s\n--',name),'FontSize',22,'FontWeight','bold', ...
            'HorizontalAlignment','center','FontColor',c,'FontSize',19);
    end

    function onClose(~,~)
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        sp = []; delete(fig);
    end

    function items = portList()
        pl = serialportlist("available");
        pl = pl(~contains(pl,"Bluetooth") & ~startsWith(pl,"/dev/tty."));
        if isempty(pl), items = {'(none found)'}; return; end
        items = cellstr(pl);
        u = find(contains(items,"usbmodem") | contains(items,"usbserial"), 1);
        if ~isempty(u), items = items([u, setdiff(1:numel(items), u)]); end
    end

    function selfTest()
        applyCfg([0 10 35 110 35 65 130 65 100 160 0 0 0 0 0 0 1 1 1 2 0 100 5 30 100 30 160]');
        on = false;
        for i = 1:WIN
            tt = i / 25; f1 = max(0, 85*sin(tt/2.2)^2 - 3) + 0.8*randn; f2 = 0;
            v1 = f1 / 100 * 4.8;
            if ~on && v1 >= 1.0, on = true; elseif on && v1 <= 0.3, on = false; end
            handleLine(sprintf('%d,%.1f,%.1f,%.1f,%.1f,%d,%d,%.3f,%.3f,%.3f', round(tt*1000), 0.6*f1, f1, f2, f1, on, ...
                90 + 70*on, 0.96 + 0.3*f1/100, v1, 0));
        end
        refreshLive(); drawnow; pause(0.5);
        exportapp(fig, fullfile(outDir, 'haptic_grasper.png'));
        fprintf('cli: %s\n', findCli());
        onClose();
    end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
