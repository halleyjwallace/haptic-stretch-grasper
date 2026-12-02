function HapticGrasper(mode, outDir)
%HAPTICGRASPER  One-screen app for the haptic grasper (Arduino sketch: ../arduino/haptic_range).
%
%   1. CALIBRATE   Open (hands off) -> Grasp (squeeze and hold). Sets every threshold.
%   2. MOTOR       On/off: servos move while BOTH the FSR is pressed and the flex sensor shows
%                  the grasper closed. (Or proportional stretch, QuadStretcher-style.)
%   3. MATERIAL    Pick Soft / Medium / Hard, record a grasp, get a summary row per trial.

if nargin < 1, mode = ""; end
if nargin < 2, outDir = tempdir; end

appDir = fileparts(mfilename('fullpath'));
SKETCH = fullfile(appDir, '..', 'arduino', 'haptic_range');
WIN = 375;                                   % 15 s at 25 Hz
CAP_N = 38;                                  % ~1.5 s of samples per calibration capture
NEED_ITEMS = {'Either FSR','Both FSRs','FSR 1 only','FSR 2 only'};
MODE_ITEMS = {'On/off: move while grasping','Proportional: stretch grows with force', ...
              'Stiffness: hard = more stretch, soft = less'};
MATERIALS  = {'Soft','Medium','Hard','Other'};
GREEN = [0.1 0.55 0.2]; RED = [0.8 0.1 0.1]; GREY = [0.4 0.4 0.4]; ORANGE = [0.85 0.5 0];
C1 = [0 0.45 0.74]; C2 = [0.47 0.67 0.19]; CX = [0.45 0.45 0.45]; CA = [0.85 0.33 0.1];

sp = []; tmr = []; rx = ""; gotData = false; cfgAsked = false;
buf = nan(WIN, 10);                          % ms,bend%,f1%,f2%,used%,band,angle,flexV,f1V,f2V
capWhat = ""; capRows = zeros(0,3);
calOpen = nan(1,3); calGrasp = nan(1,3);     % [flex fsr1 fsr2] volts
rec = zeros(0,10); recording = false;
trials = struct('material',{},'data',{});
res = table(zeros(0,1), strings(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), ...
    'VariableNames', {'trial','material','peak_FSR_V','flex_change_V','stiffness_index','motor_on_s'});
thrH = gobjects(0);

% ------------------------------------------------------------------ layout
fig = uifigure('Name','Haptic Grasper','Position',[40 40 1200 760]);
fig.CloseRequestFcn = @onClose;
g = uigridlayout(fig,[1 2]); g.ColumnWidth = {400,'1x'};

L = uigridlayout(g,[18 2]); L.ColumnWidth = {170,'1x'}; L.RowSpacing = 5;
L.RowHeight = {30,30,'fit', 10,'fit',40,'fit',100,28,'fit', 10,'fit',28,28,30, 10,'fit','1x'};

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
tblCal = uitable(L,'Data',calTable(),'ColumnEditable',[false false true true], ...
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
at(uilabel(L,'Text','Stretch angle  ON/hard | soft'),14,1);
angG = uigridlayout(L,[1 2]); angG.Padding = [0 0 0 0]; at(angG,14,2);
spAng = uispinner(angG,'Limits',[20 160],'Value',160,'Step',5,'ValueDisplayFormat',['%.0f' char(176)], ...
    'ValueChangedFcn',@(~,~) onSend(),'Tooltip','angle when ON (or for a HARD object)');
spSoft = uispinner(angG,'Limits',[20 160],'Value',110,'Step',5,'ValueDisplayFormat',['%.0f' char(176)], ...
    'ValueChangedFcn',@(~,~) onSend(),'Tooltip','angle for a SOFT object (stiffness mode)');
refHard = 0.02; refSoft = 0.10;          % stiffness mode: flex change (V) for hard / soft
at(uibutton(L,'Text','Test motor (sweep)','ButtonPushedFcn',@onTestMotor),15,1);
at(uibutton(L,'Text','Send settings','FontWeight','bold','ButtonPushedFcn',@(~,~) onSend()),15,2);

% 3. material test
at(uilabel(L,'Text',''),16,[1 2]);
at(uilabel(L,'Text','3. MATERIAL TEST','FontWeight','bold','FontSize',14),17,[1 2]);
mG = uigridlayout(L,[4 2]); mG.Padding = [0 0 0 0]; mG.RowHeight = {30,36,30,'fit'}; at(mG,18,[1 2]);
ddMat = uidropdown(mG,'Items',MATERIALS);
uibutton(mG,'Text','Save results (CSV)','ButtonPushedFcn',@onSave);
btnRec = uibutton(mG,'Text',[char(9679) ' Record grasp'],'FontSize',15,'FontWeight','bold','ButtonPushedFcn',@onRecord);
btnRec.Layout.Column = [1 2];
uibutton(mG,'Text','Analyze: hard vs soft','FontWeight','bold','ButtonPushedFcn',@(~,~) showAnalysis());
uibutton(mG,'Text','Load saved trials...','ButtonPushedFcn',@onLoadTrials);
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
        if ~isempty(sp), writeline(sp, c); pause(0.08); end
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
            if numel(v) == 10 && all(~isnan(v))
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
        if numel(v) ~= 33, return; end
        ddNeed.Value = NEED_ITEMS{v(1) + 1};
        mmap = [2 1 1 3];                        % firmware mode 0 prop,1 bands,2 onoff,3 stiff -> item
        ddMode.Value = MODE_ITEMS{mmap(v(20) + 1)};
        refHard = v(31) / 1000; refSoft = v(32) / 1000; spSoft.Value = v(33);
        spAng.Value = v(27);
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
            if isnan(calGrasp(1)), calMsg(GREY, [char(10003) ' Open saved. Now squeeze and HOLD, then click Grasp.']); end
        end
        drawThresholds();
    end

    function calMsg(c, t), lblCal.Text = t; lblCal.FontColor = c; end

% ================================================================== 2. motor
    function onSend(~,~)
        drawThresholds();
        if isempty(sp), return; end
        T = tblCal.Data;
        needs = ["any","both","1","2"];
        sendCmd("need " + needs(strcmp(NEED_ITEMS, ddNeed.Value)));
        modes = ["onoff","prop","stiff"];
        sendCmd("mode " + modes(strcmp(MODE_ITEMS, ddMode.Value)));
        sendCmd(sprintf("amin %d", round(spSoft.Value)));
        sendCmd(sprintf("href %.3f", refHard)); sendCmd(sprintf("sref %.3f", refSoft));
        sendCmd(sprintf("angle %d", round(spAng.Value)));
        sendCmd(sprintf("gain %.2f", (spAng.Value - 90) / 70));
        sendCmd("dead 5");
        if ~isnan(T.ON_at(2))
            sendCmd(sprintf("von %.3f", T.ON_at(2)));
            sendCmd(sprintf("voff %.3f", min(T.OFF_at(2), T.ON_at(2) - 0.05)));
        end
        if ~isnan(T.ON_at(1))
            sendCmd(sprintf("fxon %.3f", T.ON_at(1)));
            sendCmd(sprintf("fxoff %.3f", T.OFF_at(1)));
        end
        sendCmd(sprintf("fgate %d", cbGate.Value));
        status(GREEN, [char(10003) ' Settings sent (saved on the Arduino)']);
    end

    function onTestMotor(~,~)
        if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
        for a = [round(spAng.Value) 90]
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
        lblFx.Text = sprintf('Flex\n%.3f V', last(8));
        if abs(last(7) - 90) > 2, lblA.Text = sprintf('Servo\n%d%s  ON', last(7), char(176));
        else, lblA.Text = sprintf('Servo\n%d%s  off', last(7), char(176)); end
        if recording, lblRec.Text = sprintf('Recording %s... %.1f s', ddMat.Value, size(rec,1) / 25); end
    end

% ================================================================== 3. material test
    function onRecord(~,~)
        if ~recording
            if isempty(sp), uialert(fig,'Connect first.','Not connected'); return; end
            rec = zeros(0,10); recording = true;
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
        f = comb(d(:,8:10));
        flexRef = calOpen(1); if isnan(flexRef), flexRef = d(1,8); end
        dX = max(abs(d(:,8) - flexRef));
        dF = max(f) - min(f);
        si = dF / max(dX, 1e-3);
        onS = nnz(d(:,6) > 0) / 25;
        res(end+1,:) = {n, mat, round(max(f),2), round(dX,3), round(si,1), round(onS,2)};
        tblRes.Data = res;
        lblRec.Text = sprintf(['%s Trial %d (%s): peak FSR %.2f V, flex change %.3f V, stiffness index %.1f. ' ...
            'Hard objects: high FSR with little flex change = high index.'], char(10003), n, mat, max(f), dX, si);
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
            d = zeros(n, 10);
            d(:,1) = r.time_s * 1000; d(:,6) = r.motor_on; d(:,7) = r.servo_deg;
            d(:,8) = r.flex_V; d(:,9) = r.fsr1_V; d(:,10) = r.fsr2_V;
            addTrial(r.material(1), d);
        end
        lblRec.Text = sprintf('%s Loaded %d trials from %s. Click Analyze.', char(10003), numel(unique(T.trial)), f);
    end

    function G = graspTable()
        % split every trial into separate grasps and measure each one from its OWN start
        T = tblCal.Data;
        von = T.ON_at(2); if isnan(von), von = 2.0; end
        touch = T.OFF_at(2); if isnan(touch), touch = 0.3; end
        G = table(strings(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), zeros(0,1), cell(0,1), ...
            'VariableNames', {'material','trial','base_flex_V','dflex_at_ON_V','dflex_at_peak_V','dflex_max_V','peak_FSR_V','curve'});
        for k = 1:numel(trials)
            d = trials(k).data; f = comb(d(:,8:10)); x = d(:,8);
            on = f > touch; e = diff([0; on; 0]); st = find(e == 1); en = find(e == -1) - 1;
            for j = 1:numel(st)
                if en(j) - st(j) < 5, continue; end
                pre = x(max(1, st(j)-10):st(j)); base = median(pre);
                seg = st(j):en(j); [pk, ip] = max(f(seg));
                iOn = find(f(seg) >= von, 1); if isempty(iOn), iOn = ip; end
                load = seg(1:ip);
                G(end+1,:) = {trials(k).material, k, base, abs(x(seg(iOn)) - base), abs(x(seg(ip)) - base), ...
                    max(abs(x(seg) - base)), pk, ...
                    {[abs(x(load) - base), f(load)]}}; %#ok<AGROW>
            end
        end
    end

    function showAnalysis()
        if isempty(trials), uialert(fig,'Record or load trials first.','No data'); return; end
        G = graspTable();
        if isempty(G), uialert(fig,'No grasps found (the FSR never rose above the touch level).','No grasps'); return; end
        mats = unique(G.material, 'stable');
        af = uifigure('Name','Material analysis - hard vs soft','Position',[60 80 1400 640]);
        ag = uigridlayout(af,[2 3]); ag.RowHeight = {'1x',150}; ag.ColumnWidth = {'1.2x','1x','0.8x'};
        a1 = uiaxes(ag); hold(a1,'on'); grid(a1,'on');
        title(a1,'Force vs jaw closing (each line = one grasp)');
        xlabel(a1,'flex change since touch, |V|  (= how far the jaws closed)'); ylabel(a1,'FSR (V)  (= force)');
        a3 = uiaxes(ag); hold(a3,'on'); grid(a3,'on');
        title(a3,'Peak force vs peak flex  (slope = stiffness)');
        xlabel(a3,'peak |flex change| (V)'); ylabel(a3,'peak FSR (V)');
        a2 = uiaxes(ag); hold(a2,'on'); grid(a2,'on');
        title(a2,'Stiffness = peak force / peak flex'); ylabel(a2,'stiffness (FSR V per flex V)');
        cols = lines(numel(mats)); hl = gobjects(0); hk = gobjects(0);
        summ = {}; means = nan(1, numel(mats)); sds = nan(1, numel(mats));
        xmax = max(G.dflex_max_V) * 1.15;
        for m = 1:numel(mats)
            r = G(G.material == mats(m), :);
            for j = 1:height(r)
                c = r.curve{j}; h = plot(a1, c(:,1), c(:,2), '-', 'Color', cols(m,:), 'LineWidth', 1.3);
                if j == 1, hl(end+1) = h; h.DisplayName = mats(m); end %#ok<AGROW>
            end
            y = r.dflex_at_ON_V; means(m) = mean(y); sds(m) = std(y);
            % peak force vs peak flex, line through zero: slope k = stiffness (FSR V per flex V)
            px = r.dflex_max_V; py = r.peak_FSR_V;
            k = sum(px .* py) / max(sum(px .^ 2), eps);
            scatter(a3, px, py, 50, cols(m,:), 'filled', 'MarkerFaceAlpha', 0.8);
            hk(end+1) = plot(a3, [0 xmax], [0 k*xmax], '-', 'Color', cols(m,:), 'LineWidth', 1.6, ...
                'DisplayName', sprintf('%s: k = %.0f', mats(m), k)); %#ok<AGROW>
            % stiffness per grasp = peak force / peak flex (high = hard, low = soft)
            c = py ./ max(px, 1e-3);
            bar(a2, m, mean(c), 0.6, 'FaceColor', cols(m,:), 'FaceAlpha', 0.35, 'EdgeColor', cols(m,:));
            errorbar(a2, m, mean(c), std(c), 'k', 'LineWidth', 1.2, 'CapSize', 12);
            scatter(a2, m + 0.12*randn(size(c)), c, 36, cols(m,:), 'filled');
            summ{end+1} = sprintf(['%s: %d grasps | force/flex %.0f +/- %.0f (FSR V per flex V) | fitted slope k = %.0f | ' ...
                'peak flex %.3f V, peak FSR %.2f V | flex at ON %.3f +/- %.3f V | baseline flex %.2f V'], ...
                mats(m), height(r), mean(c), std(c), k, mean(px), mean(py), mean(y), std(y), mean(r.base_flex_V)); %#ok<AGROW>
        end
        legend(a1, hl, 'Location', 'southeast');
        legend(a3, hk, 'Location', 'southeast'); xlim(a3, [0 xmax]); ylim(a3, [0 5.2]);
        xticks(a2, 1:numel(mats)); xticklabels(a2, mats); xlim(a2, [0.4 numel(mats) + 0.6]);
        % sanity checks
        warn = {};
        bases = arrayfun(@(m) mean(G.base_flex_V(G.material == m)), mats);
        if max(bases) - min(bases) > 0.2
            warn{end+1} = sprintf(['%s Flex baseline differs between materials (%s V): the flex sensor moved or was re-connected ' ...
                'between trials, so these are NOT comparable. Re-record all materials in one session without touching the sensor.'], ...
                char(9888), strjoin(compose('%.2f', bases), ' vs '));
        end
        if mean(G.peak_FSR_V > 4.6) > 0.5
            warn{end+1} = sprintf(['%s Peak force reaches the FSR top (~4.8 V) on most grasps, so peak force is about the same ' ...
                'for every material and the compliance difference comes from the flex change. That is fine for ' ...
                'comparing materials - just squeeze to a similar firmness each time.'], char(9432));
        end
        hasHS = any(mats == "Hard") && any(mats == "Soft"); separable = false;
        if hasHS
            h = means(mats == "Hard"); s0 = means(mats == "Soft");
            gap = max(sds(mats == "Hard"), sds(mats == "Soft"));
            separable = (s0 - h) > gap;
            if separable
                verdict = sprintf('%s Soft closes clearly more than Hard (%.3f vs %.3f V, spread %.3f): the sensors CAN tell them apart.', ...
                    char(10003), s0, h, gap);
            elseif s0 > h
                verdict = sprintf(['%s Soft closes a little more than Hard (%.3f vs %.3f V) but the grasps overlap ' ...
                    '(spread %.3f V): NOT reliably separable yet.'], char(10007), s0, h, gap);
            else
                verdict = sprintf('%s Hard closed as much as or more than Soft (%.3f vs %.3f V): not separable yet.', char(10007), h, s0);
            end
        else
            verdict = 'Record at least one Soft and one Hard trial to compare.';
        end
        txt = uitextarea(ag, 'Value', [{verdict}; warn(:); summ(:)], 'Editable', 'off', 'FontSize', 13);
        txt.Layout.Row = 2; txt.Layout.Column = [1 2];
        bG = uigridlayout(ag,[2 1]); bG.Layout.Row = 2; bG.Layout.Column = 3;
        btnUse = uibutton(bG, 'Text', 'Use Soft / Hard as stiffness references', 'FontWeight', 'bold', ...
            'Enable', hasHS, 'ButtonPushedFcn', @(~,~) useRefs(means(mats == "Hard"), means(mats == "Soft")));
        uilabel(bG, 'Text', ['Sets stiffness mode: hard -> ' num2str(spAng.Value) char(176) ', soft -> ' ...
            num2str(spSoft.Value) char(176) '.'], 'WordWrap', 'on', 'FontColor', GREY);
        if hasHS && ~separable, btnUse.Enable = 'off'; btnUse.Tooltip = 'Hard and Soft overlap - fix the hardware and re-record first'; end
    end

    function useRefs(h, s0)
        refHard = h; refSoft = s0;
        ddMode.Value = MODE_ITEMS{3};
        onSend();
        status(GREEN, sprintf('%s Stiffness references set: hard %.3f V, soft %.3f V', char(10003), h, s0));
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
        % fake: open = flex 1.00 V, FSR 0; grasp = flex 0.88 V, FSR 4.2 V
        calOpen = [1.00 0.00 0.00]; calGrasp = [0.88 4.20 0.00]; recompute();
        on = false;
        for i = 1:WIN
            tt = i / 25; s01 = max(0, sin(tt/2.2))^2;
            fx = 1.00 - 0.12*s01 + 0.002*randn; f1 = 4.4*s01 + 0.02*randn;
            if ~on && f1 >= 1.68 && fx <= 0.928, on = true; elseif on && (f1 <= 0.63 || fx >= 0.964), on = false; end
            handleLine(sprintf('%d,0,0,0,0,%d,%d,%.3f,%.3f,%.3f', round(tt*1000), on, 90 + 70*on, fx, f1, 0));
        end
        mats = ["Soft","Medium","Hard"]; dxs = [0.12 0.07 0.03];
        for k = 1:3
            n = 60; s01 = sin(linspace(0, pi, n))'.^2;
            d = zeros(n,10); d(:,1) = (1:n)*40; d(:,8) = 1.00 - dxs(k)*s01; d(:,9) = 4.2*s01; d(:,6) = s01 > 0.4;
            addTrial(mats(k), d);
        end
        refreshLive(); drawnow; pause(0.5);
        exportapp(fig, fullfile(outDir, 'haptic_grasper.png'));
        disp(res);
        onClose();
    end
end
