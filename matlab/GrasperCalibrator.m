function GrasperCalibrator(mode, outDir)
%GRASPERCALIBRATOR  Simple 4-step calibration for the instrumented grasper.
%
%   1 Connect      2 Jaw gap (flex sensor -> mm, with calipers)
%   3 Force (each FSR -> newtons, with a kitchen scale or known weights)
%   4 Check & save (live jaw gap + force, save / load calibration)
%
%   Arduino: sensor_stream.ino   (ms, flex A1, FSR1 A0, FSR2 A2)
%   Wiring:  5V -> flex -> A1 -> R -> GND,   5V -> FSR -> A0/A2 -> R -> GND
%
%   The saved file (grasper_cal_*.mat, variable "cal") holds everything needed to turn raw
%   readings into mm and N later:  gap = polyval(cal.flex.p, flexKohm)
%                                  F   = cal.fsr(k).a * G_uS ^ cal.fsr(k).b
%
%   GrasperCalibrator('selftest', folder) fills in fake data and saves screenshots.

if nargin < 1, mode = ""; end
if nargin < 2, outDir = tempdir; end

% ---------------- settings ----------------
CAPTURE_S = 1.5;  BUF_N = 300;  NSTEPS = 4;
GREEN = [0.1 0.55 0.2]; RED = [0.8 0.1 0.1]; ORANGE = [0.85 0.5 0]; BLUE = [0.15 0.35 0.7];

% ---------------- state -------------------
sp = []; tmr = []; rxRemainder = ""; lastDataTic = []; oldSketch = false;
xBuf = nan(BUF_N,1); aBuf = nan(BUF_N,1); bBuf = nan(BUF_N,1);
capturing = false; capVals = zeros(0,3); capN = 0; capCallback = []; capTic = []; capLabel = [];
cal = newCal();
step = 1;

TITLES = {'1. Connect', '2. Jaw gap  (flex sensor)', '3. Force  (FSRs)', '4. Check & save'};
HELP = { ...
    ['Upload sensor_stream.ino, close the Arduino Serial Monitor, pick the port and click Connect. ' ...
     'Check the resistor values match your breadboard. (Or load an old calibration.)'], ...
    ['Set the jaws to a gap, measure it with calipers AT THE JAWS, type it, click Capture. ' ...
     'Repeat at 6 or more gaps (e.g. 0, 0.5, 1, 1.5 ... mm). Hold the handles steady during each capture, ' ...
     'and always move in the same direction (e.g. closed -> open).'], ...
    ['Easiest: kitchen scale. Tare the scale, press the FSR down onto it through a coin or eraser ' ...
     '(with the grasper: press the jaw with the FSR onto the scale). Hold steady, type the scale reading ' ...
     'in grams, click Capture. 5-8 presses from light to firm. Then switch to the other FSR.'], ...
    ['Move the jaws and press the FSRs: the big numbers should match your calipers and scale. ' ...
     'Save the calibration so you can load it next time.']};

% ---------------- UI ----------------------
fig = uifigure('Name','Grasper Calibrator','Position',[60 60 1160 700]);
fig.CloseRequestFcn = @onClose;
mainG = uigridlayout(fig,[1 2]); mainG.ColumnWidth = {460,'1x'};

% left column
leftG = uigridlayout(mainG,[4 1]); leftG.RowHeight = {'fit','fit','1x',46};
lblTitle = uilabel(leftG,'Text','','FontSize',24,'FontWeight','bold');
lblHelp  = uilabel(leftG,'Text','','FontSize',14,'WordWrap','on','VerticalAlignment','top');
hostG = uigridlayout(leftG,[1 1]); hostG.Padding = [0 0 0 0];
navG = uigridlayout(leftG,[1 3]); navG.Padding = [0 0 0 0]; navG.ColumnWidth = {110,'1x',140};
btnBack = uibutton(navG,'Text',[char(9664) ' Back'],'FontSize',14,'ButtonPushedFcn',@(~,~) goStep(step-1));
uilabel(navG,'Text','');
btnNext = uibutton(navG,'Text',['Next ' char(9654)],'FontSize',15,'FontWeight','bold','ButtonPushedFcn',@(~,~) goStep(step+1));
pnl = gobjects(1,NSTEPS);
for ip = 1:NSTEPS
    pnl(ip) = uipanel(hostG,'BorderType','none','Visible','off'); pnl(ip).Layout.Row = 1; pnl(ip).Layout.Column = 1;
end

% right column: big live numbers + one plot
rightG = uigridlayout(mainG,[2 1]); rightG.RowHeight = {90,'1x'};
liveG = uigridlayout(rightG,[1 3]); liveG.ColumnWidth = {'1x','1x','1x'};
lblGap = bigLabel(liveG,'Jaw gap'); lblF1 = bigLabel(liveG,'FSR 1'); lblF2 = bigLabel(liveG,'FSR 2');
ax = uiaxes(rightG); grid(ax,'on');

% ---- step 1: connect ----
g1 = uigridlayout(pnl(1),[8 2]); g1.RowHeight = {30,46,'fit',20,30,30,40,'1x'}; g1.ColumnWidth = {'1x','1x'};
ddPort = uidropdown(g1,'Items',portList()); place(ddPort,1,1);
place(uibutton(g1,'Text','Refresh ports','ButtonPushedFcn',@(~,~) set(ddPort,'Items',portList())),1,2);
btnConnect = uibutton(g1,'Text','Connect','FontSize',17,'FontWeight','bold','ButtonPushedFcn',@onConnect); place(btnConnect,2,[1 2]);
lblConn = uilabel(g1,'Text','Not connected','FontSize',15,'FontWeight','bold','WordWrap','on'); place(lblConn,3,[1 2]);
place(uilabel(g1,'Text','Resistor values on your breadboard:','FontColor',[0.4 0.4 0.4]),4,[1 2]);
place(uilabel(g1,'Text',['Flex resistor (k' char(937) ')']),5,1);
efRflex = uieditfield(g1,'numeric','Limits',[0.1 1000],'Value',cal.Rflex/1000,'ValueChangedFcn',@onResistors); place(efRflex,5,2);
place(uilabel(g1,'Text',['FSR resistors (k' char(937) ')']),6,1);
efRfsr = uieditfield(g1,'numeric','Limits',[0.1 1000],'Value',cal.Rfsr/1000,'ValueChangedFcn',@onResistors); place(efRfsr,6,2);
place(uibutton(g1,'Text','Load an old calibration...','ButtonPushedFcn',@onLoad),7,[1 2]);

% ---- step 2: flex -> jaw gap ----
g2 = uigridlayout(pnl(2),[7 2]); g2.RowHeight = {36,30,54,'fit','1x',32,'fit'}; g2.ColumnWidth = {'1x','1x'};
place(uilabel(g2,'Text','Jaw gap now (mm):','FontSize',17,'FontWeight','bold'),1,1);
efGap = uieditfield(g2,'numeric','Limits',[-1 500],'Value',0,'ValueDisplayFormat','%.2f','FontSize',20); place(efGap,1,2);
place(uilabel(g2,'Text','then change it by (mm):'),2,1);
efGapStep = uieditfield(g2,'numeric','Limits',[-50 50],'Value',0.5,'ValueDisplayFormat','%+.2f'); place(efGapStep,2,2);
btnCapGap = uibutton(g2,'Text','Capture','FontSize',19,'FontWeight','bold','ButtonPushedFcn',@onCapGap); place(btnCapGap,3,[1 2]);
lblGapMsg = uilabel(g2,'Text','','FontSize',14,'FontWeight','bold','WordWrap','on'); place(lblGapMsg,4,[1 2]);
tblGap = uitable(g2,'Data',table(),'SelectionType','row'); place(tblGap,5,[1 2]);
btnDelGap = uibutton(g2,'Text','Delete selected','ButtonPushedFcn',@onDelGap); place(btnDelGap,6,1);
place(uibutton(g2,'Text','Clear all','ButtonPushedFcn',@onClearGap),6,2);
lblGapFit = uilabel(g2,'Text','','FontSize',13,'WordWrap','on'); place(lblGapFit,7,[1 2]);

% ---- step 3: FSR -> force ----
g3 = uigridlayout(pnl(3),[7 2]); g3.RowHeight = {40,36,54,'fit','1x',32,'fit'}; g3.ColumnWidth = {'1x','1x'};
bg = uibuttongroup(g3,'BorderType','none','SelectionChangedFcn',@(~,~) refreshForce()); place(bg,1,[1 2]);
tbF1 = uitogglebutton(bg,'Text','FSR 1  (A0)','Position',[0 4 210 32],'FontSize',14,'Value',true);
uitogglebutton(bg,'Text','FSR 2  (A2)','Position',[220 4 210 32],'FontSize',14);
place(uilabel(g3,'Text','Scale reading (g):','FontSize',17,'FontWeight','bold'),2,1);
efGrams = uieditfield(g3,'numeric','Limits',[0 50000],'Value',50,'ValueDisplayFormat','%.1f','FontSize',20); place(efGrams,2,2);
btnCapF = uibutton(g3,'Text','Capture','FontSize',19,'FontWeight','bold','ButtonPushedFcn',@onCapForce); place(btnCapF,3,[1 2]);
lblFMsg = uilabel(g3,'Text','','FontSize',14,'FontWeight','bold','WordWrap','on'); place(lblFMsg,4,[1 2]);
tblF = uitable(g3,'Data',table(),'SelectionType','row'); place(tblF,5,[1 2]);
btnDelF = uibutton(g3,'Text','Delete selected','ButtonPushedFcn',@onDelForce); place(btnDelF,6,1);
place(uibutton(g3,'Text','Clear this FSR','ButtonPushedFcn',@onClearForce),6,2);
lblFFit = uilabel(g3,'Text','','FontSize',13,'WordWrap','on'); place(lblFFit,7,[1 2]);

% ---- step 4: check & save ----
g4 = uigridlayout(pnl(4),[5 1]); g4.RowHeight = {'fit',50,40,40,'1x'};
lblSummary = uilabel(g4,'Text','','FontSize',14,'WordWrap','on','VerticalAlignment','top');
uibutton(g4,'Text','Save calibration','FontSize',17,'FontWeight','bold','ButtonPushedFcn',@onSave);
uibutton(g4,'Text','Load a calibration','FontSize',14,'ButtonPushedFcn',@onLoad);
uibutton(g4,'Text','Export tables to CSV','FontSize',14,'ButtonPushedFcn',@onExport);
lblSaved = uilabel(g4,'Text','','FontSize',13,'WordWrap','on','VerticalAlignment','top');

goStep(1);
if mode == "selftest", selfTest(); end

% =============================== navigation ===============================
    function goStep(k)
        if capturing, return; end
        step = max(1, min(NSTEPS, k));
        for ii = 1:NSTEPS, pnl(ii).Visible = (ii == step); end
        lblTitle.Text = TITLES{step}; lblHelp.Text = HELP{step};
        btnBack.Enable = step > 1; btnNext.Visible = step < NSTEPS;
        switch step
            case 2, refreshGap();
            case 3, refreshForce();
            case 4, refreshSummary();
        end
        refreshPlot();
    end

% =============================== serial ===================================
    function onConnect(~,~)
        if ~isempty(sp), disconnect(); return; end
        port = string(ddPort.Value);
        if port == "(none found)", uialert(fig,'Plug in the Arduino and click Refresh ports.','No port'); return; end
        try
            sp = serialport(port, 115200); configureTerminator(sp,"LF"); flush(sp);
        catch ME
            sp = [];
            uialert(fig, sprintf('Could not open %s:\n%s\n\nClose the Arduino Serial Monitor (or another app using the port).', ...
                port, ME.message), 'Connection failed');
            return;
        end
        rxRemainder = ""; oldSketch = false; lastDataTic = [];
        tmr = timer('ExecutionMode','fixedSpacing','Period',0.05,'BusyMode','drop','TimerFcn',@poll);
        start(tmr);
        btnConnect.Text = 'Disconnect';
        setMsg(lblConn, ORANGE, 'Connected - waiting for data...');
    end

    function disconnect()
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        tmr = []; sp = []; capturing = false; setBusy(false);
        btnConnect.Text = 'Connect'; setMsg(lblConn, [0 0 0], 'Not connected');
    end

    function poll(~,~)
        try
            if isempty(sp) || ~isvalid(fig), return; end
            nb = sp.NumBytesAvailable;
            if nb > 0
                txt = rxRemainder + string(read(sp, nb, "char"));
                parts = split(txt, newline); rxRemainder = parts(end);
                for li = 1:numel(parts)-1
                    v = str2double(split(strtrim(parts(li)), ","));
                    if numel(v) == 3, v(4) = NaN; oldSketch = true; end
                    if numel(v) >= 4 && all(~isnan(v(1:3)))
                        lastDataTic = tic; addSample(v(2:4)');
                    end
                end
                updateLive();
            elseif isempty(lastDataTic) || toc(lastDataTic) > 3
                setMsg(lblConn, RED, 'No data. Is sensor_stream.ino uploaded and the Serial Monitor closed?');
            end
            if capturing && toc(capTic) > CAPTURE_S + 3
                capturing = false; setBusy(false); setMsg(capLabel, RED, 'Capture failed: no data from the Arduino.');
            end
        catch ME
            lblConn.Text = "error: " + ME.message;
        end
    end

    function addSample(v)
        xBuf = [xBuf(2:end); v(1)]; aBuf = [aBuf(2:end); v(2)]; bBuf = [bBuf(2:end); v(3)];
        if capturing
            capVals(end+1,:) = v; capN = capN + 1;
            if capN >= CAPTURE_S * 100
                capturing = false; setBusy(false);
                cb = capCallback; cb(capVals);
            end
        end
    end

    function startCapture(cb, lbl)
        if isempty(sp), uialert(fig,'Not connected - go to step 1.','Not connected'); return; end
        capVals = zeros(0,3); capN = 0; capCallback = cb; capTic = tic; capLabel = lbl;
        capturing = true; setBusy(true); setMsg(lbl, [0 0 0], 'Capturing... hold still');
    end

    function setBusy(b)
        e = ~b;
        btnCapGap.Enable = e; btnCapF.Enable = e; btnDelGap.Enable = e; btnDelF.Enable = e;
        btnNext.Enable = e; btnBack.Enable = e && step > 1;
    end

% =============================== conversions ==============================
    function r = flexK(adc)          % flex resistance, kOhm
        adc = min(max(adc, 0.5), 1022.5);
        r = cal.Rflex * (1023 - adc) ./ adc / 1000;
    end

    function g = fsrG(adc)           % FSR conductance, uS
        adc = min(max(adc, 0), 1022);
        g = 1e6 * adc ./ (cal.Rfsr * (1023 - adc));
    end

    function mm = gapOf(adc)
        mm = polyval(cal.flex.p, flexK(adc));
    end

    function n = forceOf(k, adc)
        n = cal.fsr(k).a * fsrG(adc) .^ cal.fsr(k).b;
    end

    function k = curFsr()
        if tbF1.Value, k = 1; else, k = 2; end
    end

% =============================== live ======================================
    function updateLive()
        nowV = mean([xBuf(end-9:end) aBuf(end-9:end) bBuf(end-9:end)], 1, 'omitnan');
        if step == 1
            if oldSketch
                setMsg(lblConn, ORANGE, [char(10007) ' Old sketch (3 columns): upload sensor_stream.ino to get FSR 2.']);
            else
                setMsg(lblConn, GREEN, sprintf('%s Receiving data   (flex %.2f V, FSR1 %.2f V, FSR2 %.2f V)', ...
                    char(10003), nowV*5/1023));
            end
        end
        if cal.flex.ok
            showBig(lblGap, 'Jaw gap', sprintf('%.2f mm', gapOf(nowV(1))));
        else
            showBig(lblGap, 'Flex', sprintf('%.2f k%s', flexK(nowV(1)), char(937)));
        end
        lbls = [lblF1 lblF2];
        for k = 1:2
            a = nowV(1+k);
            if isnan(a), showBig(lbls(k), sprintf('FSR %d',k), '--');
            elseif cal.fsr(k).ok, showBig(lbls(k), sprintf('FSR %d',k), sprintf('%.2f N  (%.0f g)', forceOf(k,a), forceOf(k,a)/9.80665e-3));
            else, showBig(lbls(k), sprintf('FSR %d',k), sprintf('%.1f %sS', fsrG(a), char(181)));
            end
        end
    end

% =============================== step 2: flex =============================
    function onCapGap(~,~), startCapture(@gapDone, lblGapMsg); end

    function gapDone(vals)
        x = vals(:,1); sd = std(x);
        if sd > 6
            setMsg(lblGapMsg, ORANGE, sprintf('Moved during capture (noise %.1f). Hold the handles still and try again.', sd));
            return;
        end
        g = efGap.Value; r = flexK(mean(x));
        cal.flex.gap(end+1,1) = g; cal.flex.adc(end+1,1) = mean(x);
        fitFlex();
        w = flexOrderWarning();
        if isempty(w)
            setMsg(lblGapMsg, GREEN, sprintf('%s %.2f mm  ->  %.3f k%s', char(10003), g, r, char(937)));
        else
            setMsg(lblGapMsg, ORANGE, sprintf('%.2f mm -> %.3f k%s.  %s', g, r, char(937), w));
        end
        efGap.Value = max(g + efGapStep.Value, -1);
        lblGapMsg.Text = sprintf('%s\nNext: set the jaws to %.2f mm.', lblGapMsg.Text, efGap.Value);
        refreshGap();
    end

    function w = flexOrderWarning()
        % the flex reading should change the SAME way for every step in gap
        w = '';
        if numel(cal.flex.gap) < 3, return; end
        [gs, ix] = sort(cal.flex.gap); d = diff(flexK(cal.flex.adc(ix)));
        d = d(diff(gs) > 0);
        if any(d > 0) && any(d < 0)
            w = ['Warning: the flex reading went the wrong way for one step (clip slipped back, or the ' ...
                 'step is too small to see). Check the table and delete the odd point.'];
        end
    end

    function fitFlex()
        f = cal.flex; f.ok = false; f.p = []; f.rmse = NaN; f.order = 0;
        r = flexK(f.adc);
        if numel(f.gap) >= 2 && max(r) - min(r) > 0
            ws = warning('off','MATLAB:polyfit:RepeatedPointsOrRescale');
            p1 = polyfit(r, f.gap, 1); e1 = sqrt(mean((polyval(p1, r) - f.gap).^2));
            f.p = p1; f.rmse = e1; f.order = 1;
            if numel(f.gap) >= 5             % use a curve only if it is clearly better
                p2 = polyfit(r, f.gap, 2); e2 = sqrt(mean((polyval(p2, r) - f.gap).^2));
                if e2 < 0.7 * e1, f.p = p2; f.rmse = e2; f.order = 2; end
            end
            warning(ws);
            f.ok = true;
        end
        cal.flex = f;
    end

    function refreshGap()
        f = cal.flex;
        if isempty(f.gap)
            tblGap.Data = table(); lblGapFit.Text = 'No points yet.';
        else
            r = flexK(f.adc);
            if f.ok, fitv = polyval(f.p, r); else, fitv = nan(size(r)); end
            tblGap.Data = table(f.gap, round(r,3), round(fitv,2), round(fitv - f.gap,2), ...
                'VariableNames', {'gap_mm','flex_kOhm','fit_mm','error_mm'});
            if f.ok
                if f.rmse <= 0.15, verdict = [char(10003) ' good']; else, verdict = 'add points or re-do odd ones'; end
                shape = {'straight line','curve'};
                lblGapFit.Text = sprintf('%d points, %s fit, average error %.2f mm  (%s)', ...
                    numel(f.gap), shape{f.order}, f.rmse, verdict);
            else
                lblGapFit.Text = 'Need at least 2 different gaps to fit.';
            end
        end
        if step == 2, refreshPlot(); end
    end

    function onDelGap(~,~)
        s = tblGap.Selection; if isempty(s), return; end
        cal.flex.gap(s(1)) = []; cal.flex.adc(s(1)) = []; fitFlex(); refreshGap();
    end

    function onClearGap(~,~)
        if strcmp(uiconfirm(fig,'Delete all jaw-gap points?','Clear','Options',{'Delete','Cancel'}),'Delete')
            cal.flex = newCal().flex; refreshGap();
        end
    end

% =============================== step 3: FSRs =============================
    function onCapForce(~,~), startCapture(@forceDone, lblFMsg); end

    function forceDone(vals)
        k = curFsr(); a = vals(:,1+k);
        if any(isnan(a)), setMsg(lblFMsg, RED, 'No data for this FSR (old sketch?).'); return; end
        g = fsrG(mean(a)); sdPct = std(fsrG(a)) / max(g, eps) * 100;
        if g < 0.5
            setMsg(lblFMsg, RED, sprintf(['%s FSR %d is not responding (%.2f %sS). Wrong FSR selected, ' ...
                'or the press is not on the round pad. Not saved.'], char(10007), k, g, char(181)));
            return;
        end
        cal.fsr(k).grams(end+1,1) = efGrams.Value; cal.fsr(k).adc(end+1,1) = mean(a);
        fitFsr(k);
        if sdPct > 10
            setMsg(lblFMsg, ORANGE, sprintf('Saved, but the press was unsteady (%.0f%% wobble). Re-do it if its error is big.', sdPct));
        else
            setMsg(lblFMsg, GREEN, sprintf('%s FSR %d: %.1f g  ->  %.1f %sS. Press a bit harder for the next one.', ...
                char(10003), k, efGrams.Value, g, char(181)));
        end
        refreshForce();
    end

    function fitFsr(k)
        f = cal.fsr(k); f.ok = false; f.a = NaN; f.b = NaN; f.errPct = NaN;
        g = fsrG(f.adc); N = f.grams * 9.80665e-3;
        use = g > 0.5 & N > 0;
        if nnz(use) == 1
            f.b = 1; f.a = N(use) / g(use); f.ok = true;
        elseif nnz(use) >= 2
            p = polyfit(log(g(use)), log(N(use)), 1); f.b = p(1); f.a = exp(p(2)); f.ok = true;
        end
        if f.ok, f.errPct = sqrt(mean(((f.a*g(use).^f.b - N(use)) ./ N(use) * 100).^2)); end
        cal.fsr(k) = f;
    end

    function refreshForce()
        k = curFsr(); f = cal.fsr(k);
        if isempty(f.grams)
            tblF.Data = table(); lblFFit.Text = sprintf('FSR %d: no points yet.', k);
        else
            g = fsrG(f.adc); N = f.grams * 9.80665e-3;
            if f.ok, fitN = f.a * g .^ f.b; else, fitN = nan(size(g)); end
            tblF.Data = table(f.grams, round(N,3), round(g,1), round(fitN,3), round((fitN - N)./N*100,1), ...
                'VariableNames', {'grams','N',[char(181) 'S'],'fit_N','error_pct'});
            if f.ok
                if f.errPct <= 15, verdict = [char(10003) ' good']; else, verdict = 're-do the odd presses'; end
                lblFFit.Text = sprintf('FSR %d: %d points, typical error %.1f%%  (%s)', k, numel(f.grams), f.errPct, verdict);
            end
        end
        if step == 3, refreshPlot(); end
    end

    function onDelForce(~,~)
        s = tblF.Selection; if isempty(s), return; end
        k = curFsr(); cal.fsr(k).grams(s(1)) = []; cal.fsr(k).adc(s(1)) = []; fitFsr(k); refreshForce();
    end

    function onClearForce(~,~)
        k = curFsr();
        if strcmp(uiconfirm(fig,sprintf('Delete all FSR %d points?',k),'Clear','Options',{'Delete','Cancel'}),'Delete')
            nc = newCal(); cal.fsr(k) = nc.fsr(k); refreshForce();
        end
    end

% =============================== plot =====================================
    function refreshPlot()
        cla(ax); hold(ax,'on'); legend(ax,'off');
        switch step
            case 2
                title(ax,'Jaw gap vs flex resistance'); xlabel(ax,['flex (k' char(937) ')']); ylabel(ax,'jaw gap (mm)');
                f = cal.flex;
                if ~isempty(f.gap)
                    r = flexK(f.adc);
                    plot(ax, r, f.gap, 'o', 'MarkerSize', 9, 'MarkerFaceColor', BLUE, 'Color', BLUE);
                    if f.ok
                        rr = linspace(min(r), max(r), 100); plot(ax, rr, polyval(f.p, rr), '-', 'LineWidth', 1.8, 'Color', ORANGE);
                    end
                end
            case 3
                title(ax,'Force vs FSR conductance'); xlabel(ax,[char(181) 'S']); ylabel(ax,'force (N)');
                cols = [BLUE; GREEN];
                for k = 1:2
                    f = cal.fsr(k); if isempty(f.grams), continue; end
                    g = fsrG(f.adc);
                    plot(ax, g, f.grams*9.80665e-3, 'o', 'MarkerSize', 9, 'MarkerFaceColor', cols(k,:), 'Color', cols(k,:), ...
                        'DisplayName', sprintf('FSR %d', k));
                    if f.ok
                        gg = linspace(0, max(g)*1.05, 100);
                        plot(ax, gg, f.a*gg.^f.b, '-', 'LineWidth', 1.6, 'Color', cols(k,:), 'DisplayName', sprintf('FSR %d fit', k));
                    end
                end
                if ~isempty(ax.Children), legend(ax,'Location','northwest'); end
            otherwise
                title(ax,''); xlabel(ax,''); ylabel(ax,''); axis(ax,'off');
                return;
        end
        axis(ax,'on');
    end

% =============================== step 4 ===================================
    function refreshSummary()
        s = {};
        if cal.flex.ok
            s{end+1} = sprintf('%s Jaw gap: %d points, %.2f mm average error', char(10003), numel(cal.flex.gap), cal.flex.rmse);
        else
            s{end+1} = [char(10007) ' Jaw gap not calibrated (step 2)'];
        end
        for k = 1:2
            if cal.fsr(k).ok
                s{end+1} = sprintf('%s FSR %d: %d points, %.1f%% typical error', char(10003), k, numel(cal.fsr(k).grams), cal.fsr(k).errPct); %#ok<AGROW>
            else
                s{end+1} = sprintf('%s FSR %d not calibrated (step 3)', char(10007), k); %#ok<AGROW>
            end
        end
        s{end+1} = ''; s{end+1} = 'Check now: set the jaws to a gap you did NOT capture and compare with the calipers; press an FSR on the scale and compare.';
        lblSummary.Text = strjoin(s, newline);
    end

    function onSave(~,~)
        [f, p] = uiputfile('*.mat','Save calibration', ['grasper_cal_' char(datetime('now','Format','yyyyMMdd_HHmm')) '.mat']);
        figure(fig); if isequal(f,0), return; end
        cal.saved = char(datetime('now')); %#ok<STRNU>
        save(fullfile(p,f), 'cal');
        lblSaved.Text = sprintf('%s Saved %s', char(10003), fullfile(p,f));
    end

    function onLoad(~,~)
        [f, p] = uigetfile('*.mat','Load calibration'); figure(fig);
        if isequal(f,0), return; end
        L = load(fullfile(p,f));
        if ~isfield(L,'cal') || ~isfield(L.cal,'flex'), uialert(fig,'Not a Grasper Calibrator file.','Wrong file'); return; end
        cal = L.cal;
        efRflex.Value = cal.Rflex/1000; efRfsr.Value = cal.Rfsr/1000;
        fitFlex(); fitFsr(1); fitFsr(2);
        lblSaved.Text = sprintf('%s Loaded %s', char(10003), f);
        goStep(step);
    end

    function onExport(~,~)
        d = uigetdir(pwd, 'Folder for the CSV files'); figure(fig);
        if isequal(d,0), return; end
        stamp = char(datetime('now','Format','yyyyMMdd_HHmm'));
        T = table(cal.flex.gap, flexK(cal.flex.adc), cal.flex.adc, 'VariableNames', {'gap_mm','flex_kOhm','flex_adc'});
        writetable(T, fullfile(d, ['flex_cal_' stamp '.csv']));
        T = table();
        for k = 1:2
            n = numel(cal.fsr(k).grams);
            T = [T; table(repmat(k,n,1), cal.fsr(k).grams, fsrG(cal.fsr(k).adc), cal.fsr(k).adc, ...
                'VariableNames', {'fsr','grams','uS','adc'})]; %#ok<AGROW>
        end
        writetable(T, fullfile(d, ['fsr_cal_' stamp '.csv']));
        lblSaved.Text = sprintf('%s Wrote flex_cal_%s.csv and fsr_cal_%s.csv to %s', char(10003), stamp, stamp, d);
    end

    function onResistors(~,~)
        cal.Rflex = efRflex.Value * 1000; cal.Rfsr = efRfsr.Value * 1000;
        fitFlex(); fitFsr(1); fitFsr(2);
    end

% =============================== helpers ==================================
    function c = newCal()
        fl = struct('gap',zeros(0,1),'adc',zeros(0,1),'p',[],'order',0,'rmse',NaN,'ok',false);
        fs = struct('grams',{zeros(0,1),zeros(0,1)},'adc',{zeros(0,1),zeros(0,1)}, ...
                    'a',{NaN,NaN},'b',{NaN,NaN},'errPct',{NaN,NaN},'ok',{false,false});
        c = struct('Rflex',22000,'Rfsr',22000,'flex',fl,'fsr',fs,'saved','');
    end

    function h = bigLabel(parent, name)
        h = uilabel(parent,'Text',sprintf('%s\n--',name),'FontSize',22,'FontWeight','bold', ...
            'HorizontalAlignment','center','WordWrap','on','FontColor',BLUE);
    end

    function showBig(h, name, val)
        h.Text = sprintf('%s\n%s', name, val);
    end

    function setMsg(h, col, txt)
        h.Text = txt; h.FontColor = col;
    end

    function onClose(~,~)
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        sp = []; delete(fig);
    end

    function items = portList()
        pl = serialportlist("available");
        pl = pl(~contains(pl,"Bluetooth") & ~startsWith(pl,"/dev/tty."));
        if isempty(pl), items = {'(none found)'}; else, items = cellstr(pl); end
        u = find(contains(items,"usbmodem") | contains(items,"usbserial") | contains(items,"wch"), 1);
        if ~isempty(u), items = items([u, setdiff(1:numel(items), u)]); end
    end

    function place(h, r, c)
        h.Layout.Row = r; h.Layout.Column = c;
    end

    function selfTest()
        rng(2);
        gaps = (0:0.5:4)';  rk = 25 + 0.42*gaps + 0.01*gaps.^2;           % fake flex kOhm
        cal.flex.gap = gaps; cal.flex.adc = 1023 * cal.Rflex ./ (cal.Rflex + rk*1000) + 0.3*randn(size(gaps)); fitFlex();
        for k = 1:2
            grams = [15 40 90 160 300 520 800]';
            G = (grams*9.80665e-3 / (0.012*(1+0.1*(k-1)))) .^ (1/1.1);
            cal.fsr(k).grams = grams; cal.fsr(k).adc = 1023*G*cal.Rfsr ./ (1e6 + G*cal.Rfsr) .* (1 + 0.03*randn(size(G)));
            fitFsr(k);
        end
        xBuf(:) = 1023*cal.Rflex/(cal.Rflex+26.1e3); aBuf(:) = 300; bBuf(:) = 280; updateLive();
        for kk = 1:NSTEPS
            goStep(kk); drawnow; pause(0.3);
            exportapp(fig, fullfile(outDir, sprintf('gc_step%d.png', kk)));
        end
        fprintf('%s\n%s\n%s\n', lblGapFit.Text, lblFFit.Text, lblSummary.Text);
        onClose();
    end
end
