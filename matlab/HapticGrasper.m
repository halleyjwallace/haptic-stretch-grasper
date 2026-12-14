function HapticGrasper(mode, outDir)
%HAPTICGRASPER  One-screen app for the haptic grasper (Arduino sketch: ../arduino/haptic_range).
%
%   1. CALIBRATE   Open (hands off), every session. Grasp is only needed for On/off mode.
%   2. MOTOR       Haptics OFF (baseline) / Compliance (soft = more stretch) / On-off.
%   3. MATERIAL    Record Soft and Hard grasps -> Analyze -> sets the flex range for the motors.
%   4. BLIND TEST  Haptics off vs on: can the user tell which object is soft?

if nargin < 1, mode = ""; end
if nargin < 2, outDir = tempdir; end

appDir = fileparts(mfilename('fullpath'));
SKETCH = fullfile(appDir, '..', 'arduino', 'haptic_range');
WIN = 375;                                   % 15 s at 25 Hz
CAP_N = 38;                                  % ~1.5 s of samples per calibration capture
NEED_ITEMS = {'Either FSR','Both FSRs','FSR 1 only','FSR 2 only'};
MODE_ITEMS = {'Haptics OFF (baseline)','Compliance: soft = more stretch','On/off: move while grasping'};
MATERIALS  = {'Soft','Medium','Hard','Other'};
GREEN = [0.1 0.55 0.2]; RED = [0.8 0.1 0.1]; GREY = [0.4 0.4 0.4]; ORANGE = [0.85 0.5 0];
C1 = [0 0.45 0.74]; C2 = [0.47 0.67 0.19]; CX = [0.45 0.45 0.45]; CA = [0.85 0.33 0.1];

sp = []; tmr = []; rx = ""; gotData = false; cfgAsked = false;
buf = nan(WIN, 11);                          % ms,bend%,f1%,f2%,used%,band,angle,flexV,f1V,f2V,dR%
sending = false; fwMode = NaN; fwHref = NaN; fwSref = NaN;
touchV = 0.15;                               % FSR volts that count as touching
capWhat = ""; capRows = zeros(0,3);
calOpen = nan(1,3); calGrasp = nan(1,3);     % [flex fsr1 fsr2] volts
rec = zeros(0,11); recording = false;
trials = struct('material',{},'data',{});
res = table(zeros(0,1), strings(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), ...
    'VariableNames', {'trial','material','grasps','peak_FSR_V','flex_from_touch_pct','flex_from_open_pct','max_stretch_deg'});
thrH = gobjects(0);

% ------------------------------------------------------------------ layout
fig = uifigure('Name','Haptic Grasper','Position',[40 40 1200 800]);
fig.CloseRequestFcn = @onClose;
g = uigridlayout(fig,[1 2]); g.ColumnWidth = {400,'1x'};

L = uigridlayout(g,[18 2]); L.ColumnWidth = {170,'1x'}; L.RowSpacing = 5;
L.RowHeight = {30,30,'fit', 10,'fit',40,'fit',100,28,'fit', 6,'fit',28,'fit',30, 10,'fit','1x'};

ddPort = uidropdown(L,'Items',portList()); at(ddPort,1,1);
btnConn = uibutton(L,'Text','Connect','FontWeight','bold','ButtonPushedFcn',@onConnect); at(btnConn,1,2);
at(uibutton(L,'Text','Upload code','ButtonPushedFcn',@onUpload),2,1);
at(uibutton(L,'Text','Refresh ports','ButtonPushedFcn',@(~,~) set(ddPort,'Items',portList())),2,2);
lblStatus = uilabel(L,'Text','Not connected','WordWrap','on','FontColor',GREY); at(lblStatus,3,[1 2]);

% 1. calibrate
at(uilabel(L,'Text',''),4,[1 2]);
at(uilabel(L,'Text','1. CALIBRATE  (each time you start)','FontWeight','bold','FontSize',14),5,[1 2]);
btnOpen  = uibutton(L,'Text','Open - hands off','FontSize',14,'ButtonPushedFcn',@(~,~) startCap("open"));  at(btnOpen,6,1);
btnGrasp = uibutton(L,'Text','Grasp - squeeze & hold','FontSize',14,'ButtonPushedFcn',@(~,~) startCap("grasp")); at(btnGrasp,6,2);
lblCal = uilabel(L,'Text','Open the grasper, hands off, click Open. Then squeeze and HOLD, click Grasp.', ...
    'WordWrap','on','FontColor',GREY); at(lblCal,7,[1 2]);
tblCal = uitable(L,'Data',calTable(),'ColumnEditable',[false false false true true], ...
    'CellEditCallback',@(~,~) onSend(), 'RowName',{});
tblCal.ColumnWidth = {50,'1x','1x','1x','1x'};
at(tblCal,8,[1 2]);
at(uilabel(L,'Text','Which FSR'),9,1);
ddNeed = uidropdown(L,'Items',NEED_ITEMS,'ValueChangedFcn',@(~,~) recompute()); at(ddNeed,9,2);
cbGate = uicheckbox(L,'Text','Motor needs the flex sensor to show "closed" too','Value',true, ...
    'ValueChangedFcn',@(~,~) onSend()); at(cbGate,10,[1 2]);

% 2. motor
at(uilabel(L,'Text',''),11,[1 2]);
at(uilabel(L,'Text','2. MOTOR','FontWeight','bold','FontSize',14),12,[1 2]);
at(uilabel(L,'Text','Mode'),13,1);
ddMode = uidropdown(L,'Items',MODE_ITEMS,'ValueChangedFcn',@(~,~) onSend()); at(ddMode,13,2);
angG = uigridlayout(L,[3 4]); angG.Padding = [0 0 0 0]; angG.RowHeight = {26,26,26}; angG.ColumnWidth = {95,'1x',80,'1x'};
angG.RowSpacing = 4; at(angG,14,[1 2]);
uilabel(angG,'Text','Soft stretch'); spSoft = mkSpin([0 70],30,5,['%.0f' char(176)],'degrees each motor turns for a SOFT object');
uilabel(angG,'Text','Hard stretch'); spHard = mkSpin([0 70],5,1,['%.0f' char(176)],'degrees each motor turns for a HARD object');
uilabel(angG,'Text','Soft flex change'); spSref = mkSpin([0 300],8,0.5,'%.1f %%','flex resistance change that counts as fully soft');
uilabel(angG,'Text','Hard flex'); spHref = mkSpin([0 300],2,0.5,'%.1f %%','flex resistance change that counts as hard');
uilabel(angG,'Text','Motor speed'); spSlew = mkSpin([20 300],120,20,['%.0f' char(176) '/s'],'lower = gentler');
uilabel(angG,'Text','Measure from'); ddBase = uidropdown(angG,'Items',{'touch','open'},'ValueChangedFcn',@(~,~) onSend());
at(uibutton(L,'Text','Test soft stretch','ButtonPushedFcn',@onTestMotor),15,1);
at(uibutton(L,'Text','Send settings','FontWeight','bold','ButtonPushedFcn',@(~,~) onSend()),15,2);

% 3. material test
at(uilabel(L,'Text',''),16,[1 2]);
at(uilabel(L,'Text','3. MATERIAL TEST','FontWeight','bold','FontSize',14),17,[1 2]);
mG = uigridlayout(L,[5 2]); mG.Padding = [0 0 0 0]; mG.RowHeight = {28,34,28,34,'fit'}; at(mG,18,[1 2]);
ddMat = uidropdown(mG,'Items',MATERIALS);
uibutton(mG,'Text','Save results (CSV)','ButtonPushedFcn',@onSave);
btnRec = uibutton(mG,'Text',[char(9679) ' Record grasp'],'FontSize',15,'FontWeight','bold','ButtonPushedFcn',@onRecord);
btnRec.Layout.Column = [1 2];
uibutton(mG,'Text','Analyze: hard vs soft','FontWeight','bold','ButtonPushedFcn',@(~,~) showAnalysis());
uibutton(mG,'Text','Load saved trials...','ButtonPushedFcn',@onLoadTrials);
btnStudy = uibutton(mG,'Text','4. BLIND TEST  (haptics off vs on)','FontWeight','bold','FontSize',14,'ButtonPushedFcn',@(~,~) showStudy());
btnStudy.Layout.Column = [1 2];
lblRec = uilabel(mG,'Text',['Click Record, grasp the object, release, click Stop. ' ...
    'Repeat 3-5 times per material.'],'WordWrap','on','FontColor',GREY,'VerticalAlignment','top');
lblRec.Layout.Column = [1 2];

% right side
R = uigridlayout(g,[4 1]); R.RowHeight = {80,'2x','1x',150};
big = uigridlayout(R,[1 4]); big.ColumnWidth = {'1x','1x','1x','1.2x'};
lblF1 = bigLabel(big,'FSR 1',C1); lblF2 = bigLabel(big,'FSR 2',C2); lblFx = bigLabel(big,'Flex',CX); lblA = bigLabel(big,'Servo',CA);
axF = uiaxes(R); hold(axF,'on'); grid(axF,'on'); xlim(axF,[-15 0]);
yyaxis(axF,'left');
lnF1 = plot(axF, nan, nan, '-', 'LineWidth', 1.6, 'Color', C1, 'DisplayName', 'FSR 1');
lnF2 = plot(axF, nan, nan, '-', 'LineWidth', 1.6, 'Color', C2, 'DisplayName', 'FSR 2');
ylabel(axF,'FSR (V)'); ylim(axF,[0 5.2]); axF.YColor = C1;
yyaxis(axF,'right');
lnX = plot(axF, nan, nan, '-', 'LineWidth', 1.4, 'Color', CX, 'DisplayName', 'flex');
ylabel(axF,'flex (V)'); axF.YColor = CX;
legend(axF, [lnF1 lnF2 lnX], 'Location', 'northwest', 'AutoUpdate', 'off');
axA = uiaxes(R); grid(axA,'on'); hold(axA,'on');
xlabel(axA,'time (s)'); ylabel(axA,'servo (deg)'); ylim(axA,[15 165]); xlim(axA,[-15 0]);
yline(axA, 90, '--', 'off / neutral', 'Color', [0.6 0.6 0.6]);
lnA = stairs(axA, nan, nan, '-', 'LineWidth', 1.8, 'Color', CA);
tblRes = uitable(R,'Data',res,'RowName',{});

drawThresholds();
if mode == "selftest", selfTest(); end
if mode == "analyzefile"                     % HapticGrasper('analyzefile', 'path/to/x_raw.csv')
    loadTrialsFile(outDir); showAnalysis();
end

% ================================================================== upload
    function onUpload(~,~)
        port = string(ddPort.Value);
        if port == "(none found)", uialert(fig,'Plug in the Arduino and click Refresh ports.','No port'); return; end
        if ~isempty(sp), disconnect(); pause(0.3); end
        cli = findCli();
        if isempty(cli), uialert(fig,'arduino-cli not found. Upload from the Arduino IDE instead.','No arduino-cli'); return; end
        fqbn = detectBoard(cli, port);
        status(GREY, sprintf('Compiling and uploading to %s (about 20 s)...', fqbn)); drawnow;
        [st, out] = system(sprintf('"%s" compile --upload -b %s -p %s "%s" 2>&1', cli, fqbn, port, SKETCH));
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

% ================================================================== serial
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

    function sendCmd(c)
        if isstring(sp), fakeNano(string(c)); elseif ~isempty(sp), writeline(sp, c); pause(0.08); end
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
        elseif startsWith(s, "# GRASP")
            status(GREEN, "Last grasp: " + extractAfter(s, "# GRASP "));
        elseif ~startsWith(s, "#")
            v = str2double(split(s, ","));
            if numel(v) == 11 && all(~isnan(v))
                buf = [buf(2:end,:); v'];
                if recording, rec(end+1,:) = v'; end
                if capWhat ~= "", captureSample(v(8:10)'); end
                if ~gotData, gotData = true; status(GREEN, [char(10003) ' Receiving data']); end
                if ~cfgAsked && ~isempty(sp), cfgAsked = true; writeline(sp, "cfg"); end
            end
        end
    end

    function applyCfg(v)
        % need,(lo,hi,ang)x5,cal x3,mode,src,gain*100,dead,smooth*100,von*100,voff*100,onAngle,fgate,fxon*1000,fxoff*1000
        %  href*10,sref*10,hdeg,sdeg,slew,touch*100,base,fopen*1000
        if numel(v) ~= 38
            status(RED, 'The Nano has older code: click Upload code.'); return;
        end
        fwMode = v(20); fwHref = v(31) / 10; fwSref = v(32) / 10;
        if sending, return; end              % do not let replies overwrite what is being sent
        ddNeed.Value = NEED_ITEMS{v(1) + 1};
        mmap = [3 3 3 2 1];                      % firmware mode 0 prop,1 bands,2 onoff,3 compliance,4 off
        ddMode.Value = MODE_ITEMS{mmap(v(20) + 1)};
        spHref.Value = fwHref; spSref.Value = fwSref; spHard.Value = v(33); spSoft.Value = v(34);
        spSlew.Value = v(35); touchV = v(36) / 100; ddBase.Value = ddBase.Items{v(37) + 1};
        cbGate.Value = v(28) == 1;
        T = tblCal.Data;
        T.ON_at(1) = v(29) / 1000; T.OFF_at(1) = v(30) / 1000;
        T.ON_at(2) = v(25) / 100;  T.OFF_at(2) = v(26) / 100;
        tblCal.Data = T;
        drawThresholds();
    end

% ================================================================== 1. calibrate
    function T = calTable()
        T = table({'Flex';'FSR'}, [NaN;NaN], [NaN;NaN], [NaN;NaN], [NaN;NaN], ...
            'VariableNames', {'sensor','Open_V','Grasp_V','ON_at','OFF_at'});
        T.sensor = categorical(T.sensor);
    end

    function startCap(what)
        if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
        capWhat = what; capRows = zeros(0,3);
        btnOpen.Enable = 'off'; btnGrasp.Enable = 'off';
        if what == "open", calMsg(GREY, 'Recording OPEN... hands off'); else, calMsg(RED, 'Recording GRASP... keep squeezing'); end
    end

    function captureSample(v)
        capRows(end+1,:) = v;
        if size(capRows,1) >= CAP_N
            m = mean(capRows, 1);
            if capWhat == "open", calOpen = m; else, calGrasp = m; end
            capWhat = ""; btnOpen.Enable = 'on'; btnGrasp.Enable = 'on';
            recompute();
        end
    end

    function f = comb(v)                      % combined FSR value for the chosen rule
        switch find(strcmp(NEED_ITEMS, ddNeed.Value))
            case 2, f = min(v(:,2), v(:,3));
            case 3, f = v(:,2);
            case 4, f = v(:,3);
            otherwise, f = max(v(:,2), v(:,3));
        end
    end

    function recompute()
        T = tblCal.Data;
        T.Open_V  = [calOpen(1); comb(calOpen)];
        T.Grasp_V = [calGrasp(1); comb(calGrasp)];
        if all(~isnan([calOpen calGrasp]))
            dF = comb(calGrasp) - comb(calOpen); dX = calGrasp(1) - calOpen(1);
            T.ON_at(2) = comb(calOpen) + 0.40 * dF;  T.OFF_at(2) = comb(calOpen) + 0.15 * dF;
            T.ON_at(1) = calOpen(1) + 0.60 * dX;     T.OFF_at(1) = calOpen(1) + 0.30 * dX;
            warn = {};
            if dF < 0.5, warn{end+1} = sprintf('FSR only changed %.2f V - press on the round pad, or check its wiring.', dF); end
            if abs(dX) < 0.03
                warn{end+1} = sprintf('Flex only changed %.3f V - too small to tell open from closed; untick the flex box.', dX);
            end
            if isempty(warn)
                calMsg(GREEN, sprintf(['%s Calibrated. FSR %.2f -> %.2f V, flex %.3f -> %.3f V. ' ...
                    'Motor turns ON above the ON values.'], char(10003), comb(calOpen), comb(calGrasp), calOpen(1), calGrasp(1)));
            else
                calMsg(ORANGE, strjoin(warn, ' '));
            end
            tblCal.Data = T;
            onSend();
            sendCmd(sprintf('cal %.1f %.1f %.1f %.1f %.1f %.1f', [calOpen; calGrasp] * 1023 / 5));
        else
            tblCal.Data = T;
            if ~isnan(calOpen(1)), sendCmd(sprintf('fopen %.3f', calOpen(1))); end
            if isnan(calGrasp(1)), calMsg(GREY, [char(10003) ' Open saved. Compliance mode is ready. (Grasp is only needed for On/off mode.)']); end
        end
        drawThresholds();
    end

    function calMsg(c, t), lblCal.Text = t; lblCal.FontColor = c; end

% ================================================================== 2. motor
    function h = mkSpin(lim, val, stp, fmt, tip)
        h = uispinner(angG,'Limits',lim,'Value',val,'Step',stp,'ValueDisplayFormat',fmt,'Tooltip',tip, ...
            'ValueChangedFcn',@(~,~) onSend());
    end

    function onSend(~,~)
        drawThresholds();
        if isempty(sp) || sending, return; end
        T = tblCal.Data;
        needs = ["any","both","1","2"]; modes = ["off","stiff","onoff"];
        c = ["auto", "need " + needs(strcmp(NEED_ITEMS, ddNeed.Value)), ...
             sprintf("href %.1f", spHref.Value), sprintf("sref %.1f", spSref.Value), ...
             sprintf("hdeg %d", round(spHard.Value)), sprintf("sdeg %d", round(spSoft.Value)), ...
             sprintf("slew %d", round(spSlew.Value)), "base " + ddBase.Value, ...
             sprintf("angle %d", 90 + round(spSoft.Value))];
        if ~isnan(calOpen(1)), c(end+1) = sprintf("fopen %.3f", calOpen(1)); end
        if ~isnan(T.ON_at(2))
            c = [c, sprintf("von %.3f", T.ON_at(2)), sprintf("voff %.3f", min(T.OFF_at(2), T.ON_at(2) - 0.05))];
        end
        if ~isnan(T.ON_at(1)), c = [c, sprintf("fxon %.3f", T.ON_at(1)), sprintf("fxoff %.3f", T.OFF_at(1))]; end
        c = [c, sprintf("fgate %d", cbGate.Value), "mode " + modes(strcmp(MODE_ITEMS, ddMode.Value))];
        sending = true;
        try
            for q = c, sendCmd(q); end
            pause(0.15);
        catch ME
            sending = false; status(RED, "send failed: " + ME.message); return;
        end
        sending = false;
        status(GREEN, [char(10003) ' Settings sent (saved on the Arduino)']);
    end

    function setMode(m)                       % "off" or "stiff", without touching anything else
        items = ["off","stiff"];
        ddMode.Value = MODE_ITEMS{items == m};
        sending = true; sendCmd("auto"); sendCmd("mode " + m); pause(0.25); sending = false;
    end

    function onTestMotor(~,~)
        if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
        for a = [90 + round(spSoft.Value), 90]
            sendCmd(sprintf('t0p%03d', a)); pause(0.8);
        end
        sendCmd("auto");
    end

    function drawThresholds()
        delete(thrH); thrH = gobjects(0);
        T = tblCal.Data;
        yyaxis(axF,'left');
        if ~isnan(T.ON_at(2))
            thrH(end+1) = yline(axF, T.ON_at(2), '-', 'FSR ON', 'Color', RED, 'LineWidth', 1.1);
            thrH(end+1) = yline(axF, T.OFF_at(2), '--', 'FSR OFF', 'Color', RED);
        end
        yyaxis(axF,'right');
        if ~isnan(T.ON_at(1))
            if cbGate.Value, st = '-'; else, st = ':'; end
            thrH(end+1) = yline(axF, T.ON_at(1), st, 'flex closed', 'Color', CX, 'LineWidth', 1.1, ...
                'LabelHorizontalAlignment', 'left');
        end
        if all(~isnan([calOpen(1) calGrasp(1)]))
            lo = min(calOpen(1), calGrasp(1)); hi = max(calOpen(1), calGrasp(1)); pad = max(0.04, 0.5 * (hi - lo));
            ylim(axF, [lo - pad, hi + pad]);
        else
            ylim(axF, 'auto');
        end
    end

% ================================================================== live view
    function refreshLive()
        ok = ~isnan(buf(:,1));
        if ~any(ok), return; end
        t = (buf(ok,1) - buf(end,1)) / 1000;
        set(lnF1, 'XData', t, 'YData', buf(ok,9));
        set(lnF2, 'XData', t, 'YData', buf(ok,10));
        set(lnX,  'XData', t, 'YData', buf(ok,8));
        set(lnA,  'XData', t, 'YData', buf(ok,7));
        last = buf(end,:);
        lblF1.Text = sprintf('FSR 1\n%.2f V', last(9));
        lblF2.Text = sprintf('FSR 2\n%.2f V', last(10));
        lblFx.Text = sprintf('Flex\n%.2f V  %.1f%%', last(8), last(11));
        if abs(last(7) - 90) > 2, lblA.Text = sprintf('Servo\n%d%s  (%+d%s)', last(7), char(176), last(7) - 90, char(176));
        else, lblA.Text = sprintf('Servo\n%d%s  off', last(7), char(176)); end
        if recording, lblRec.Text = sprintf('Recording %s... %.1f s', ddMat.Value, size(rec,1) / 25); end
    end

% ================================================================== 3. material test
    function onRecord(~,~)
        if ~recording
            if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
            rec = zeros(0,11); recording = true;
            btnRec.Text = [char(9632) ' Stop']; ddMat.Enable = 'off';
            return;
        end
        recording = false; btnRec.Text = [char(9679) ' Record grasp']; ddMat.Enable = 'on';
        if size(rec,1) < 10, lblRec.Text = 'Too short - not saved.'; return; end
        addTrial(string(ddMat.Value), rec);
    end

    function addTrial(mat, d)
        trials(end+1) = struct('material', mat, 'data', d);
        n = numel(trials);
        g1 = graspTable(n);
        if isempty(g1)
            row = {n, mat, 0, round(max(comb(d(:,8:10))),2), NaN, NaN, 0};
            lblRec.Text = sprintf('Trial %d (%s): no grasp found - the FSR never read "touching".', n, mat);
        else
            row = {n, mat, height(g1), round(max(g1.peak_FSR_V),2), round(mean(g1.touch_pct),1), ...
                round(mean(g1.open_pct),1), max(abs(d(:,7) - 90))};
            lblRec.Text = sprintf('%s Trial %d (%s): %d grasps, flex change %.1f%% from touch, %.1f%% from open.', ...
                char(10003), n, mat, height(g1), mean(g1.touch_pct), mean(g1.open_pct));
        end
        res(end+1,:) = row;
        tblRes.Data = res;
    end

    function onSave(~,~)
        if isempty(trials), uialert(fig,'Record at least one grasp first.','No data'); return; end
        [f, p] = uiputfile('*.csv','Save results', ['materials_' char(datetime('now','Format','yyyyMMdd_HHmm')) '.csv']);
        figure(fig);
        if isequal(f, 0), return; end
        writetable(res, fullfile(p, f));
        raw = table();
        for k = 1:numel(trials)
            d = trials(k).data; n = size(d,1);
            raw = [raw; table(repmat(k,n,1), repmat(trials(k).material,n,1), (d(:,1) - d(1,1)) / 1000, ...
                d(:,8), d(:,9), d(:,10), d(:,7), d(:,6) > 0, 'VariableNames', ...
                {'trial','material','time_s','flex_V','fsr1_V','fsr2_V','servo_deg','motor_on'})]; %#ok<AGROW>
        end
        [~, base] = fileparts(f);
        writetable(raw, fullfile(p, [base '_raw.csv']));
        lblRec.Text = sprintf('%s Saved %s and %s_raw.csv', char(10003), f, base);
    end

% ================================================================== analysis
    function onLoadTrials(~,~)
        [f, p] = uigetfile('*_raw.csv','Load the _raw.csv saved by this app'); figure(fig);
        if isequal(f, 0), return; end
        loadTrialsFile(fullfile(p, f));
    end

    function loadTrialsFile(fp)
        [~, f] = fileparts(fp);
        T = readtable(fp, 'TextType', 'string');
        for k = unique(T.trial)'
            r = T(T.trial == k, :); n = height(r);
            d = zeros(n, 11);
            d(:,1) = r.time_s * 1000; d(:,6) = r.motor_on; d(:,7) = r.servo_deg;
            d(:,8) = r.flex_V; d(:,9) = r.fsr1_V; d(:,10) = r.fsr2_V;
            addTrial(r.material(1), d);
        end
        lblRec.Text = sprintf('%s Loaded %d trials from %s. Click Analyze.', char(10003), numel(unique(T.trial)), f);
    end

    function G = graspTable(which)
        % one row per grasp. Flex change = change in flex RESISTANCE (%), from first touch and from jaws open.
        if nargin < 1, which = 1:numel(trials); end
        relR = @(v) (5 - v) ./ v;                     % flex resistance / divider resistance
        G = table(strings(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), cell(0,1), ...
            'VariableNames', {'material','trial','open_flex_V','touch_pct','open_pct','peak_FSR_V','curve'});
        for k = which
            d = trials(k).data; f = comb(d(:,8:10)); x = min(max(d(:,8), 0.02), 4.98);
            touching = f >= touchV; e = diff([0; touching; 0]); st = find(e == 1); en = find(e == -1) - 1;
            free = x(~touching);
            if isempty(free), xo = x(1); else, xo = median(free); end    % jaws open, in this trial
            for j = 1:numel(st)
                if en(j) - st(j) < 5, continue; end
                seg = st(j):en(j); [pk, ip] = max(f(seg));
                pT = abs(relR(x(seg)) / relR(x(st(j))) - 1) * 100;
                pO = abs(relR(x(seg)) / relR(xo) - 1) * 100;
                G(end+1,:) = {trials(k).material, k, xo, max(pT), max(pO), pk, {[pT(1:ip), f(seg(1:ip))]}}; %#ok<AGROW>
            end
        end
    end

    function showAnalysis()
        if isempty(trials), uialert(fig,'Record or load trials first.','No data'); return; end
        G = graspTable();
        if isempty(G), uialert(fig,'No grasps found (the FSR never read "touching").','No grasps'); return; end
        mats = unique(G.material, 'stable')'; nm = numel(mats); cols = lines(nm);
        isH = mats == "Hard"; isS = mats == "Soft"; hasHS = any(isH) && any(isS);
        names = {'touch_pct','open_pct'}; lab = {'from first touch','from jaws open'};
        M = nan(2,nm); SD = nan(2,nm); N = zeros(1,nm); score = [-Inf -Inf]; clean = [false false];
        for q = 1:2
            for m = 1:nm
                y = G.(names{q})(G.material == mats(m)); M(q,m) = mean(y); SD(q,m) = std(y); N(m) = numel(y);
            end
            if hasHS
                ys = G.(names{q})(G.material == "Soft"); yh = G.(names{q})(G.material == "Hard");
                score(q) = (mean(ys) - mean(yh)) / max(std(ys) + std(yh), 0.1);
                clean(q) = min(ys) > max(yh);             % every soft grasp above every hard grasp
            end
        end
        [~, best] = max(score);

        af = uifigure('Name','Material analysis - hard vs soft','Position',[60 80 1300 640]);
        ag = uigridlayout(af,[2 3]); ag.RowHeight = {'1x',150}; ag.ColumnWidth = {'1.2x','1x','1x'};
        a1 = uiaxes(ag); hold(a1,'on'); grid(a1,'on'); title(a1,'Each line = one grasp');
        xlabel(a1,'flex resistance change since touch (%)'); ylabel(a1,'FSR (V)'); ylim(a1,[0 5.2]);
        hl = gobjects(1,nm);
        for m = 1:nm
            r = G(G.material == mats(m), :);
            for j = 1:height(r)
                hl(m) = plot(a1, r.curve{j}(:,1), r.curve{j}(:,2), '-', 'Color', cols(m,:), 'LineWidth', 1.3, ...
                    'DisplayName', mats(m));
            end
        end
        legend(a1, hl, 'Location','southeast');
        for q = 1:2
            a = uiaxes(ag); hold(a,'on'); grid(a,'on');
            title(a, ['Peak flex change ' lab{q}]); ylabel(a,'resistance change (%)');
            for m = 1:nm
                y = G.(names{q})(G.material == mats(m));
                bar(a, m, M(q,m), 0.6, 'FaceColor', cols(m,:), 'FaceAlpha', 0.35, 'EdgeColor', cols(m,:));
                scatter(a, m + linspace(-0.15,0.15,numel(y))', y, 36, cols(m,:), 'filled');
            end
            xticks(a,1:nm); xticklabels(a,mats); xlim(a,[0.4 nm+0.6]);
        end

        out = {}; opens = arrayfun(@(z) mean(G.open_flex_V(G.material == z)), mats);
        moved = max(opens) - min(opens) > 0.2; okUse = false;
        if ~hasHS
            out{1} = 'Record at least one Soft and one Hard trial to compare.';
        elseif moved
            out{1} = sprintf(['%s Cannot compare: with jaws open the flex sensor read %s V for %s. It moved or was rewired ' ...
                'between trials. Record all objects in one session.'], char(10007), ...
                strjoin(compose('%.2f', opens), ' / '), strjoin(mats, ' / '));
        elseif min(N(isH), N(isS)) < 3
            out{1} = 'Too few grasps: record at least 3 Soft and 3 Hard.';
        elseif any(clean)
            if ~clean(best), best = find(clean, 1); end
            okUse = true;
            out{1} = sprintf('%s Every soft grasp is above every hard grasp, measured %s. Range: hard %.1f%% -> soft %.1f%%.', ...
                char(10003), lab{best}, M(best,isH), M(best,isS));
        else
            out{1} = sprintf('%s Soft and hard grasps overlap, so the motors would mix them up. Best so far: measured %s.', ...
                char(10007), lab{best});
        end
        for m = 1:nm
            out{end+1} = sprintf('%s: %d grasps | from touch %.1f +/- %.1f%% | from open %.1f +/- %.1f%% | peak FSR %.2f V', ...
                mats(m), N(m), M(1,m), SD(1,m), M(2,m), SD(2,m), mean(G.peak_FSR_V(G.material == mats(m)))); %#ok<AGROW>
        end
        out{end+1} = '"From open" also depends on object size, so use objects of the same thickness.';
        txt = uitextarea(ag,'Value',out(:),'Editable','off','FontSize',13); txt.Layout.Row = 2; txt.Layout.Column = [1 2];
        b = uibutton(ag,'Text','Use this range for the motors','FontWeight','bold','FontSize',15,'Enable',okUse, ...
            'ButtonPushedFcn',@(~,~) useRefs(M(best,isH), M(best,isS), best));
        b.Layout.Row = 2; b.Layout.Column = 3;
    end

    function useRefs(h, s0, best)
        spHref.Value = h; spSref.Value = s0; ddBase.Value = ddBase.Items{best};
        ddMode.Value = MODE_ITEMS{2};
        onSend();
    end

% ================================================================== 4. blind test
    function H = showStudy()
        blank = table(strings(0,1), zeros(0,1), strings(0,1), zeros(0,1), strings(0,1), strings(0,1), zeros(0,1), zeros(0,1), ...
            zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), 'VariableNames', {'participant','block','haptics','trial','object', ...
            'answer','correct','confidence','time_s','peak_flex_pct','peak_FSR_V','max_stretch_deg'});
        D = blank; order = strings(0,1); conds = strings(0,1); blk = 0; tr = 0; t0 = []; waiting = false; tMs = 0;
        sf = uifigure('Name','Blind test - experimenter screen','Position',[160 80 900 640]);
        sf.CloseRequestFcn = @(~,~) closeStudy();
        sg = uigridlayout(sf,[9 4]); sg.RowHeight = {30,'fit',44,'fit',60,30,60,'1x','fit'};
        lab0 = uilabel(sg,'Text','Participant ID (not a name)'); at(lab0,1,1);
        efID = uieditfield(sg,'text','Value','P01'); at(efID,1,2);
        ddOrd = uidropdown(sg,'Items',{'Off first, then On','On first, then Off'}); at(ddOrd,1,3);
        spN = uispinner(sg,'Limits',[2 30],'Value',5,'ValueDisplayFormat','%d of each object'); at(spN,1,4);
        l2 = uilabel(sg,'WordWrap','on','FontColor',GREY,'Text',['Keep this screen hidden from the participant. Blindfold + headphones ' ...
            '(the motors can be heard). Same-size objects. Do not say if an answer was right.']); at(l2,2,[1 4]);
        bStart = uibutton(sg,'Text','Start','FontSize',16,'FontWeight','bold','ButtonPushedFcn',@(~,~) startStudy()); at(bStart,3,[1 4]);
        lProg = uilabel(sg,'Text','','FontSize',15); at(lProg,4,[1 4]);
        lObj = uilabel(sg,'Text','','FontSize',34,'FontWeight','bold','HorizontalAlignment','center'); at(lObj,5,[1 4]);
        lc = uilabel(sg,'Text','Confidence (1 guess - 5 sure)'); at(lc,6,[1 2]);
        spConf = uispinner(sg,'Limits',[1 5],'Value',3); at(spConf,6,3);
        bGo = uibutton(sg,'Text','Grasp starts now','FontSize',15,'Enable','off','ButtonPushedFcn',@(~,~) beginTrial()); at(bGo,7,[1 2]);
        bS = uibutton(sg,'Text','They said SOFT','FontSize',15,'Enable','off','ButtonPushedFcn',@(~,~) answer("Soft")); at(bS,7,3);
        bH = uibutton(sg,'Text','They said HARD','FontSize',15,'Enable','off','ButtonPushedFcn',@(~,~) answer("Hard")); at(bH,7,4);
        tD = uitable(sg,'Data',D); at(tD,8,[1 4]);
        lRes = uilabel(sg,'Text','','FontSize',15,'FontWeight','bold','WordWrap','on'); at(lRes,9,[1 3]);
        bSave = uibutton(sg,'Text','Save CSV','Enable','off','ButtonPushedFcn',@(~,~) saveStudy()); at(bSave,9,4);
        H = struct('start',@startStudy,'go',@beginTrial,'answer',@answer,'get',@getD,'obj',@getObj,'fig',sf,'res',@() lRes.Text);

        function d = getD(), d = D; end
        function o = getObj(), o = order(tr); end

        function startStudy()
            if isempty(sp), uialert(sf,'Connect to the Nano first.','Not connected'); return; end
            if ~(fwSref - fwHref >= 0.1)
                uialert(sf,'Set the motor range first: the soft flex change must be bigger than the hard one.','No range'); return;
            end
            if ~isempty(D) && ~strcmp(uiconfirm(sf,'Start over? Unsaved answers will be lost.','Restart','Options',{'Start over','Cancel'}),'Start over')
                return;
            end
            D = blank; tD.Data = D; lRes.Text = ''; blk = 0;
            if strcmp(ddOrd.Value, ddOrd.Items{1}), conds = ["off","stiff"]; else, conds = ["stiff","off"]; end
            efID.Enable = 'off'; ddOrd.Enable = 'off'; spN.Enable = 'off';
            nextBlock();
        end

        function nextBlock()
            blk = blk + 1; tr = 0;
            o = repelem(["Soft"; "Hard"], spN.Value); order = o(randperm(numel(o)));
            setMode(conds(blk));
            nextTrial();
        end

        function nextTrial()
            tr = tr + 1;
            if tr > numel(order)
                if blk == 2, finish(); else, nextBlock(); end
                return;
            end
            lProg.Text = sprintf('Block %d of 2: haptics %s.   Trial %d of %d. Put the object in the jaws, then click "Grasp starts now".', ...
                blk, onoff(conds(blk)), tr, numel(order));
            lObj.Text = upper(char(order(tr))); if order(tr) == "Soft", lObj.FontColor = GREEN; else, lObj.FontColor = RED; end
            spConf.Value = 3; waiting = false;
            bGo.Enable = 'on'; bS.Enable = 'off'; bH.Enable = 'off';
        end

        function beginTrial()
            want = 4 - (conds(blk) == "stiff");      % firmware: 4 off, 3 compliance
            if fwMode ~= want, setMode(conds(blk)); end
            if fwMode ~= want
                uialert(sf,'The Nano did not confirm the haptics setting. Check the connection.','Not ready'); return;
            end
            t0 = tic; tMs = buf(end,1); if isnan(tMs), tMs = -Inf; end
            waiting = true; bGo.Enable = 'off'; bS.Enable = 'on'; bH.Enable = 'on';
        end

        function answer(a)
            if ~waiting, return; end
            waiting = false; w = buf(buf(:,1) > tMs, :);
            if isempty(w), pk = [NaN NaN NaN]; else, pk = [max(w(:,11)), max(comb(w(:,8:10))), max(abs(w(:,7) - 90))]; end
            D(end+1,:) = {string(efID.Value), blk, string(onoff(conds(blk))), tr, order(tr), a, double(a == order(tr)), ...
                spConf.Value, round(toc(t0),2), round(pk(1),2), round(pk(2),2), pk(3)};
            tD.Data = D; scroll(tD,'bottom'); bSave.Enable = 'on';
            nextTrial();
        end

        function finish()
            bGo.Enable = 'off'; bS.Enable = 'off'; bH.Enable = 'off'; lObj.Text = 'DONE'; lObj.FontColor = [0 0 0];
            efID.Enable = 'on'; ddOrd.Enable = 'on'; spN.Enable = 'on';
            setMode("off"); lProg.Text = 'Finished. Motors are off. Save the CSV.';
            s = strings(1,2); c = ["OFF","ON"];
            for q = 1:2
                r = D(D.haptics == c(q), :);
                s(q) = sprintf('Haptics %s: %d/%d correct (%.0f%%), %.1f s, confidence %.1f', c(q), sum(r.correct), height(r), ...
                    100*mean(r.correct), mean(r.time_s), mean(r.confidence));
            end
            lRes.Text = strjoin(s, newline);
        end

        function saveStudy()
            [f, p] = uiputfile('*.csv','Save blind test', sprintf('blindtest_%s_%s.csv', efID.Value, char(datetime('now','Format','yyyyMMdd_HHmm'))));
            figure(sf); if isequal(f,0), return; end
            writetable(D, fullfile(p,f)); lProg.Text = ['Saved ' f];
        end

        function closeStudy()
            if ~isempty(D) && ~strcmp(uiconfirm(sf,'Close? Unsaved answers will be lost.','Close','Options',{'Close','Cancel'}),'Close'), return; end
            if ~isempty(sp), setMode("off"); end
            delete(sf);
        end
    end

    function t = onoff(c), if c == "stiff", t = 'ON'; else, t = 'OFF'; end, end

    function fakeNano(c)                      % self-test only: pretend to be the Nano
        if c == "mode off", fwMode = 4; elseif c == "mode stiff", fwMode = 3; end
    end

% ================================================================== helpers
    function status(c, txt), lblStatus.Text = txt; lblStatus.FontColor = c; end
    function at(h, r, c), h.Layout.Row = r; h.Layout.Column = c; end

    function h = bigLabel(parent, name, c)
        h = uilabel(parent,'Text',sprintf('%s\n--',name),'FontSize',20,'FontWeight','bold', ...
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
        rng(4); sp = "TEST"; calOpen = [1.00 0 0];
        mats = ["Soft","Hard"]; dx = [0.10 0.02];
        for k = 1:2
            d = zeros(0,11);
            for j = 1:4
                s01 = sin(linspace(0,pi,40))'.^2; q = zeros(60,11); q(:,8) = 1.00; q(11:50,9) = 4.5*s01;
                q(11:50,8) = 1.00 - dx(k)*(1 + 0.1*randn)*s01; d = [d; q]; %#ok<AGROW>
            end
            d(:,1) = (1:height(d))*40; d(:,7) = 90; addTrial(mats(k), d);
        end
        disp(res); showAnalysis(); drawnow; pause(1);
        af = findall(0,'Type','figure','Name','Material analysis - hard vs soft');
        exportapp(af, fullfile(outDir,'analysis_fake.png'));
        ta = findall(af,'Type','uitextarea'); disp(char(ta.Value));
        useRefs(2.5, 12, 1); assert(fwMode == 3 && spSref.Value == 12); fwHref = 2.5; fwSref = 12;
        % CFG replies must not overwrite boxes while sending
        sending = true; applyCfg([zeros(1,19) 3 0 100 5 30 100 30 120 0 930 960 20 80 5 30 120 15 0 1000]'); sending = false;
        assert(spSref.Value == 12); fwHref = 2.5; fwSref = 12;
        refreshLive(); drawnow; pause(0.5); exportapp(fig, fullfile(outDir,'haptic_grasper.png'));
        H = showStudy(); H.start(); n = 0;
        while height(H.get()) < 20
            H.go(); o = H.obj(); H.answer(o); n = n + 1; assert(n < 30);
        end
        D = H.get(); assert(all(D.correct == 1) && nnz(D.haptics == "OFF") == 10 && nnz(D.object == "Soft" & D.haptics == "ON") == 5);
        assert(fwMode == 4); drawnow; pause(0.5); exportapp(H.fig, fullfile(outDir,'study.png'));
        disp(H.res()); disp('SELFTEST OK'); delete(H.fig); delete(af); sp = []; onClose();
    end
end
