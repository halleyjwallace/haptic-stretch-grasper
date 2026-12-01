function HapticGrasper(mode, outDir)
%HAPTICGRASPER  One-screen app for the haptic grasper (Arduino sketch: haptic_range.ino).
%
%   1. Connect   2. Rest, then Max (squeeze hard)   3. Set force bands -> servo angle
%   4. Squeeze: the live plot shows FSR force % and the servo angle.  Record -> Save CSV.
%
%   Close the Arduino Serial Monitor before connecting.

if nargin < 1, mode = ""; end
if nargin < 2, outDir = tempdir; end

WIN = 300;                                   % live window: 300 samples = 15 s at 20 Hz
NEED_ITEMS = {'Either FSR is in the band','Both FSRs are in the band','FSR 1 only','FSR 2 only'};
GREEN = [0.1 0.55 0.2]; RED = [0.8 0.1 0.1]; GREY = [0.4 0.4 0.4];
C1 = [0 0.45 0.74]; C2 = [0.47 0.67 0.19]; CA = [0.85 0.33 0.1];

sp = []; tmr = []; rx = ""; gotData = false; cfgAsked = false;
buf = nan(WIN, 7);                           % ms,bend,f1,f2,used,band,angle
rec = zeros(0, 7); recording = false;
bandH = gobjects(0);

% ------------------------------------------------------------------ layout
fig = uifigure('Name','Haptic Grasper','Position',[60 60 1120 680]);
fig.CloseRequestFcn = @onClose;
g = uigridlayout(fig,[1 2]); g.ColumnWidth = {360,'1x'};

L = uigridlayout(g,[13 2]); L.ColumnWidth = {'1x','1x'};
L.RowHeight = {30,32,'fit',12,'fit',40,'fit',12,'fit',180,30,30,'1x'};
row = @(h,r) set(h,'Layout',matlab.ui.layout.GridLayoutOptions('Row',r,'Column',[1 2]));

ddPort = uidropdown(L,'Items',portList()); ddPort.Layout.Row = 1; ddPort.Layout.Column = 1;
btnConn = uibutton(L,'Text','Connect','FontWeight','bold','ButtonPushedFcn',@onConnect);
btnConn.Layout.Row = 1; btnConn.Layout.Column = 2;
row(uibutton(L,'Text','Refresh ports','ButtonPushedFcn',@(~,~) set(ddPort,'Items',portList())), 2);
lblStatus = uilabel(L,'Text','Not connected','WordWrap','on','FontColor',GREY); row(lblStatus, 3);

row(uilabel(L,'Text',''), 4);
row(uilabel(L,'Text',sprintf(['CALIBRATE  -  open grasper, hands off, click Rest.\n' ...
    'Then click Max and squeeze HARD 2-3 times (4 s).']),'FontWeight','bold','WordWrap','on'), 5);
btnRest = uibutton(L,'Text','1. Rest','FontSize',15,'ButtonPushedFcn',@(~,~) send("rest"));
btnRest.Layout.Row = 6; btnRest.Layout.Column = 1;
btnMax = uibutton(L,'Text','2. Max','FontSize',15,'ButtonPushedFcn',@(~,~) send("max"));
btnMax.Layout.Row = 6; btnMax.Layout.Column = 2;
lblCal = uilabel(L,'Text','','WordWrap','on'); row(lblCal, 7);

row(uilabel(L,'Text',''), 8);
row(uilabel(L,'Text','FORCE BANDS  -  force % -> servo angle (angle 0 = unused)','FontWeight','bold','WordWrap','on'), 9);
tbl = uitable(L,'Data',array2table([10 35 110; 35 65 130; 65 100 160; 0 0 0; 0 0 0], ...
    'VariableNames',{'from_pct','to_pct','angle_deg'}),'ColumnEditable',true,'RowName',{'1','2','3','4','5'});
row(tbl, 10);
ddNeed = uidropdown(L,'Items',NEED_ITEMS); row(ddNeed, 11);
row(uibutton(L,'Text','Send bands to Arduino','FontWeight','bold','ButtonPushedFcn',@onSendBands), 12);

recG = uigridlayout(L,[2 2]); recG.Padding = [0 10 0 0]; recG.RowHeight = {36,'fit'};
recG.Layout.Row = 13; recG.Layout.Column = [1 2];
btnRec = uibutton(recG,'Text',[char(9679) ' Record'],'FontSize',14,'ButtonPushedFcn',@onRecord);
uibutton(recG,'Text','Save CSV','FontSize',14,'ButtonPushedFcn',@onSave);
lblRec = uilabel(recG,'Text','','WordWrap','on','VerticalAlignment','top'); lblRec.Layout.Row = 2; lblRec.Layout.Column = [1 2];

R = uigridlayout(g,[3 1]); R.RowHeight = {80,'2x','1x'};
big = uigridlayout(R,[1 3]);
lblF1 = bigLabel(big,'FSR 1',C1); lblF2 = bigLabel(big,'FSR 2',C2); lblA = bigLabel(big,'Servo',CA);

axF = uiaxes(R); hold(axF,'on'); grid(axF,'on');
ylabel(axF,'force (% of max)'); ylim(axF,[0 105]); xlim(axF,[-WIN/20 0]);
lnF1 = plot(axF, nan, nan, '-', 'LineWidth', 1.6, 'Color', C1, 'DisplayName', 'FSR 1');
lnF2 = plot(axF, nan, nan, '-', 'LineWidth', 1.6, 'Color', C2, 'DisplayName', 'FSR 2');
legend(axF, [lnF1 lnF2], 'Location', 'northwest', 'AutoUpdate', 'off');
axA = uiaxes(R); grid(axA,'on'); hold(axA,'on');
xlabel(axA,'time (s)'); ylabel(axA,'servo (deg)'); ylim(axA,[80 165]); xlim(axA,[-WIN/20 0]);
lnA = stairs(axA, nan, nan, '-', 'LineWidth', 1.8, 'Color', CA);

drawBands();
if mode == "selftest", selfTest(); end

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
        tmr = timer('ExecutionMode','fixedSpacing','Period',0.05,'BusyMode','drop','TimerFcn',@poll);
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
            for k = 1:numel(parts) - 1
                handleLine(strtrim(parts(k)));
            end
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
            if contains(s, "haptic_range"), status(GREY, 'Arduino ready.'); end
        else
            v = str2double(split(s, ","));
            if numel(v) == 7 && all(~isnan(v))
                buf = [buf(2:end,:); v'];
                if recording, rec(end+1,:) = v'; end
                if ~gotData
                    gotData = true; status(GREEN, [char(10003) ' Receiving data']);
                end
                if ~cfgAsked && ~isempty(sp), cfgAsked = true; writeline(sp, "cfg"); end
            end
        end
    end

% ------------------------------------------------------------------ settings
    function applyCfg(v)
        % v = need, (lo,hi,ang) x 5, calFlex, calF1, calF2
        if numel(v) ~= 19, return; end
        ddNeed.Value = NEED_ITEMS{v(1) + 1};
        B = reshape(v(2:16), 3, 5)';
        B(B(:,3) == 0, :) = 0;
        tbl.Data = array2table(B, 'VariableNames', {'from_pct','to_pct','angle_deg'});
        ok = v(17:19) == 1; nm = {'flex','FSR 1','FSR 2'};
        if all(ok(2:3))
            lblCal.Text = [char(10003) ' Calibrated (FSR 1, FSR 2' ternary(ok(1), ', flex', '') ')']; lblCal.FontColor = GREEN;
        else
            lblCal.Text = [char(10007) ' Not calibrated: ' strjoin(nm(~ok), ', ')]; lblCal.FontColor = RED;
        end
        drawBands();
    end

    function onSendBands(~,~)
        if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
        B = table2array(tbl.Data);
        for b = 1:5
            if B(b,3) > 0 && B(b,2) > B(b,1)
                writeline(sp, sprintf('band %d %g %g %d', b, B(b,1), B(b,2), round(B(b,3))));
            else
                writeline(sp, sprintf('band %d off', b));
            end
            pause(0.15);                     % let the Arduino keep up
        end
        needArgs = ["any","both","1","2"];
        writeline(sp, "need " + needArgs(strcmp(NEED_ITEMS, ddNeed.Value)));
        status(GREEN, [char(10003) ' Bands sent']);
        drawBands();
    end

    function drawBands()
        delete(bandH); bandH = gobjects(0);
        B = table2array(tbl.Data);
        cols = lines(5);
        for b = 1:5
            if B(b,3) > 0 && B(b,2) > B(b,1)
                bandH(end+1) = yregion(axF, B(b,1), B(b,2), 'FaceColor', cols(b,:), 'FaceAlpha', 0.08); %#ok<AGROW>
                bandH(end+1) = text(axF, -0.2, (B(b,1)+B(b,2))/2, sprintf('band %d: %d%s', b, round(B(b,3)), char(176)), ...
                    'Color', [0.35 0.35 0.35], 'FontSize', 11, 'HorizontalAlignment', 'right'); %#ok<AGROW>
            end
        end
    end

% ------------------------------------------------------------------ live view
    function refreshLive()
        ok = ~isnan(buf(:,1));
        if ~any(ok), return; end
        t = (buf(ok,1) - buf(end,1)) / 1000;
        set(lnF1, 'XData', t, 'YData', buf(ok,3));
        set(lnF2, 'XData', t, 'YData', buf(ok,4));
        set(lnA,  'XData', t, 'YData', buf(ok,7));
        last = buf(end,:);
        lblF1.Text = sprintf('FSR 1\n%.0f %%', last(3));
        lblF2.Text = sprintf('FSR 2\n%.0f %%', last(4));
        if last(6) > 0
            lblA.Text = sprintf('Servo\n%d%s  (band %d)', last(7), char(176), last(6));
        else
            lblA.Text = sprintf('Servo\n%d%s  (off)', last(7), char(176));
        end
        if recording, lblRec.Text = sprintf('Recording... %.1f s', size(rec,1) / 20); end
    end

% ------------------------------------------------------------------ record / save
    function onRecord(~,~)
        if ~recording
            rec = zeros(0, 7); recording = true;
            btnRec.Text = [char(9632) ' Stop']; lblRec.Text = 'Recording...';
        else
            recording = false;
            btnRec.Text = [char(9679) ' Record'];
            lblRec.Text = sprintf('Recorded %.1f s. Click Save CSV.', size(rec,1) / 20);
        end
    end

    function onSave(~,~)
        if isempty(rec), uialert(fig,'Nothing recorded yet.','No data'); return; end
        [f, p] = uiputfile('*.csv','Save recording', ['grasp_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.csv']);
        figure(fig);
        if isequal(f, 0), return; end
        T = array2table([(rec(:,1) - rec(1,1)) / 1000, rec(:,2:7)], 'VariableNames', ...
            {'time_s','bend_pct','fsr1_pct','fsr2_pct','used_pct','band','servo_deg'});
        writetable(T, fullfile(p, f));
        lblRec.Text = sprintf('%s Saved %s', char(10003), fullfile(p, f));
    end

% ------------------------------------------------------------------ helpers
    function status(c, txt), lblStatus.Text = txt; lblStatus.FontColor = c; end

    function h = bigLabel(parent, name, c)
        h = uilabel(parent,'Text',sprintf('%s\n--',name),'FontSize',22,'FontWeight','bold', ...
            'HorizontalAlignment','center','FontColor',c);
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
        applyCfg([0 10 35 110 35 65 130 65 100 160 0 0 0 0 0 0 1 1 1]');
        for i = 1:WIN
            tt = i / 20; f1 = max(0, 80*sin(tt/2.2)^2 - 5); f2 = 0.9*f1;
            used = max(f1, f2); b = find(used >= [10 35 65], 1, 'last'); if isempty(b), b = 0; end
            angs = [90 110 130 160];
            handleLine(sprintf('%d,%.1f,%.1f,%.1f,%.1f,%d,%d', round(tt*1000), f1/2, f1, f2, used, b, angs(b+1)));
        end
        refreshLive(); drawnow; pause(0.5);
        exportapp(fig, fullfile(outDir, 'haptic_grasper.png'));
        onClose();
    end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
