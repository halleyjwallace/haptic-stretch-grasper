Bfunction HallCalibrator
%HALLCALIBRATOR  Step-by-step wizard: calibrate a 49E Hall sensor -> magnet distance (mm).
%
%   Arduino: upload hall_stream.ino and CLOSE the Arduino Serial Monitor.
%   MATLAB:  HallCalibrator
%
%   The wizard walks through 8 steps: connect + wiring check, mount on calipers,
%   baseline, zero calipers, capture distances, fit, verify, save.
%   (The older tabbed version is saved as HallCalibrator_tabs_backup.m)

% ======================= settings =======================
VREF      = 5.0;              % ADC reference (Uno/Nano 5 V)
SENS_mVmT = 14 * 3.3/5;       % 49E ~1.4 mV/G at 5 V, ratiometric -> ~9.2 mV/mT at 3.3 V (approx.)
CAPTURE_S = 1.5;              % seconds averaged per capture
TARGETS   = [0.5 1 1.5 2 3 4 5 6 8 10 12 15 20];   % calibration distances (mm)
ADC_LO    = 40;               % 49E on 3.3 V saturates near 0.2 V / 3.1 V
ADC_HI    = 640;
BUF_N     = 600;              % live buffer (~6 s at 100 Hz)
NSTEPS    = 8;

% ======================= state ==========================
sp = []; tmr = []; rxRemainder = ""; lastDataTic = [];
tBuf = nan(BUF_N,1); hBuf = nan(BUF_N,1);
capturing = false; capVals = []; capT0 = NaN; capCallback = []; capTic = []; capMsgLabel = [];
capDist = NaN; verDist = NaN;
cal = newCal(); verifyT = emptyVerify();
step = 1; targetIdx = 1; verTargets = []; verIdx = 1;
baselineOK = false;

STEP_TITLES = { ...
    'Connect and check the sensor', ...
    'Mount the sensor and magnet on the calipers', ...
    'Record the baseline (no magnet)', ...
    'Magnet touching the sensor (0 mm)', ...
    'Capture distances (you type them)', ...
    'Fit the calibration', ...
    'Verify with new distances', ...
    'Save'};

STEP_TEXT = { ...
    ['Make sure hall_stream.ino is uploaded and the Arduino Serial Monitor is CLOSED. ' ...
     'Choose the Arduino port and click Connect. Keep magnets away. The app checks that the sensor reads about 1.65 V.'], ...
    ['Tape the 49E to the FIXED caliper jaw with its flat printed face pointing at the other jaw. ' ...
     'Tape the disc magnet to the SLIDING jaw with its FLAT FACE pointing straight at the sensor (not its edge). ' ...
     'Either flat face works - just do not flip it later. Leave the 49E wires some slack.'], ...
    ['Open the calipers all the way, or take the magnet off, so the magnet is more than 30 cm from the sensor. ' ...
     'Keep everything still and click Record baseline.'], ...
    ['Put the magnet back on the sliding jaw if you removed it. Slowly close the calipers until the magnet''s flat face ' ...
     'TOUCHES the sensor face. Press ZERO on the calipers. Then click "Magnet is touching" below.'], ...
    ['Open the calipers to any gap, read the caliper, TYPE that number in the box and click Capture. ' ...
     'Repeat at as many gaps as you like (at least 4, ideally 8-12). Use small steps near the sensor (0.5, 1, 1.5, 2, 3 mm) ' ...
     'and bigger steps further away (4, 6, 8, 10, 15 mm).'], ...
    ['The app fits a curve through your points so it can turn any sensor reading into a distance. ' ...
     'Check the result below. If it says the fit is good, click Next.'], ...
    ['Now test the calibration at gaps you did NOT capture (e.g. 2.5, 7, 11 mm). Set the calipers, ' ...
     'TYPE the caliper reading and click Check. The app compares its own distance with the calipers.'], ...
    ['Save the calibration so you can reload it later. Distance is shown live at the bottom of the window; ' ...
     'move the magnet and watch it follow the calipers.']};

% ======================= UI =============================
fig = uifigure('Name','Hall Sensor Calibrator','Position',[60 60 1180 720]);
fig.CloseRequestFcn = @onClose;
mainG = uigridlayout(fig,[2 2]);
mainG.ColumnWidth = {480,'1x'}; mainG.RowHeight = {'1x',70};

leftG = uigridlayout(mainG,[5 1]); leftG.Layout.Row = 1; leftG.Layout.Column = 1;
leftG.RowHeight = {22,'fit','fit','1x',46};
lblStepNum = uilabel(leftG,'Text','','FontColor',[0.45 0.45 0.45],'FontSize',13);
lblTitle   = uilabel(leftG,'Text','','FontSize',21,'FontWeight','bold','WordWrap','on');
lblInstr   = uilabel(leftG,'Text','','FontSize',14,'WordWrap','on','VerticalAlignment','top');
hostG = uigridlayout(leftG,[1 1]); hostG.Padding = [0 0 0 0];
navG  = uigridlayout(leftG,[1 3]); navG.Padding = [0 0 0 0]; navG.ColumnWidth = {110,'1x',150};
btnBack = uibutton(navG,'Text',[char(9664) ' Back'],'FontSize',14,'ButtonPushedFcn',@(~,~) onNavPress(-1));
uilabel(navG,'Text','');
btnNext = uibutton(navG,'Text',['Next ' char(9654)],'FontSize',15,'FontWeight','bold', ...
    'ButtonPushedFcn',@(~,~) onNavPress(+1));

pnl = gobjects(1,NSTEPS);
for iPanel = 1:NSTEPS
    pnl(iPanel) = uipanel(hostG,'BorderType','none','Visible','off');
    pnl(iPanel).Layout.Row = 1; pnl(iPanel).Layout.Column = 1;
end

% ---- right side: plots ----
axG = uigridlayout(mainG,[2 1]); axG.Layout.Row = 1; axG.Layout.Column = 2;
axLive = uiaxes(axG);
title(axLive,'Live sensor signal'); xlabel(axLive,'time (s)'); ylabel(axLive,'raw ADC counts');
hold(axLive,'on'); grid(axLive,'on');
liveLine  = plot(axLive, nan, nan, 'LineWidth', 1.2);
baseLineH = yline(axLive, 338, '--', 'baseline', 'Visible', 'off');
axCal = uiaxes(axG);
title(axCal,'Calibration points'); xlabel(axCal,'gap (mm)'); ylabel(axCal,'signal (counts from baseline)');
hold(axCal,'on'); grid(axCal,'on');
ptsPlot = plot(axCal, nan, nan, 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.2 0.45 0.8], 'Color', [0.2 0.45 0.8]);
fitPlot = plot(axCal, nan, nan, '-', 'LineWidth', 1.6, 'Color', [0.85 0.35 0.1]);
verPlot = plot(axCal, nan, nan, 'x', 'MarkerSize', 12, 'LineWidth', 2, 'Color', [0.1 0.6 0.25]);
legend(axCal, {'captured','fit','verify checks'}, 'Location', 'northeast');

% ---- bottom status bar ----
statG = uigridlayout(mainG,[1 3]); statG.Layout.Row = 2; statG.Layout.Column = [1 2];
statG.ColumnWidth = {'1x','1x','1.4x'};
lblRaw   = uilabel(statG,'Text','sensor: --','FontSize',15);
lblField = uilabel(statG,'Text','field: --','FontSize',15);
lblDist  = uilabel(statG,'Text','gap: (after calibration)','FontSize',26,'FontWeight','bold');

% ---- Step 1: connect ----
g1 = uigridlayout(pnl(1),[5 2]); g1.RowHeight = {30,44,'fit','fit','1x'}; g1.ColumnWidth = {'1x',90};
ddPort = uidropdown(g1,'Items',portList()); place(ddPort,1,1);
place(uibutton(g1,'Text','Refresh','ButtonPushedFcn',@(~,~) set(ddPort,'Items',portList())),1,2);
btnConnect = uibutton(g1,'Text','Connect','FontSize',16,'FontWeight','bold','ButtonPushedFcn',@onConnect);
place(btnConnect,2,[1 2]);
lblSensor = uilabel(g1,'Text','Not connected','FontSize',18,'FontWeight','bold','WordWrap','on'); place(lblSensor,3,[1 2]);
lblSensorHelp = uilabel(g1,'Text','','FontSize',13,'WordWrap','on','VerticalAlignment','top'); place(lblSensorHelp,4,[1 2]);

% ---- Step 2: mount ----
g2 = uigridlayout(pnl(2),[4 1]); g2.RowHeight = {'fit',24,30,'1x'};
diagram = sprintf(['   fixed jaw                 sliding jaw\n' ...
                   '      |                          |\n' ...
                   '  [49E flat face] -> gap <- [magnet pole]\n' ...
                   '      |                          |\n' ...
                   '      +---- caliper reads the gap ----+']);
uilabel(g2,'Text',diagram,'FontName','Menlo','FontSize',12);
uilabel(g2,'Text','Describe the magnet (size, type, which pole faces the sensor):');
efNotes = uieditfield(g2,'text','Placeholder','e.g. 6x3 mm neodymium disc, N pole facing sensor');

% ---- Step 3: baseline ----
g3 = uigridlayout(pnl(3),[3 1]); g3.RowHeight = {50,'fit','1x'};
btnBase = uibutton(g3,'Text','Record baseline','FontSize',16,'FontWeight','bold','ButtonPushedFcn',@onBaseline);
lblBase = uilabel(g3,'Text','','FontSize',15,'WordWrap','on','VerticalAlignment','top');

% ---- Step 4: magnet touching (0 mm) ----
g4 = uigridlayout(pnl(4),[3 1]); g4.RowHeight = {56,'fit','1x'};
btnTouch = uibutton(g4,'Text','Magnet is touching - record 0 mm','FontSize',16,'FontWeight','bold', ...
    'ButtonPushedFcn',@onTouch);
lblTouch = uilabel(g4,'Text',sprintf(['Checklist:\n  1. Magnet flat face touching the sensor flat face\n' ...
    '  2. Calipers show 0.00 (pressed ZERO)\n  3. Hands off, then click the button\n\n' ...
    'Do not move the sensor or the magnet on the jaws after this.']), ...
    'FontSize',14,'WordWrap','on','VerticalAlignment','top');

% ---- Step 5: capture (manual distances) ----
g5 = uigridlayout(pnl(5),[7 2]); g5.RowHeight = {'fit',34,56,'fit','1x',30,'fit'}; g5.ColumnWidth = {'1x','1x'};
lblProgress = uilabel(g5,'Text','','FontSize',13,'FontColor',[0.4 0.4 0.4],'WordWrap','on'); place(lblProgress,1,[1 2]);
place(uilabel(g5,'Text','Caliper reading now (mm):','FontSize',16,'FontWeight','bold'),2,1);
efActual = uieditfield(g5,'numeric','Limits',[0 200],'ValueDisplayFormat','%.2f','FontSize',18,'Value',1); place(efActual,2,2);
btnCap  = uibutton(g5,'Text','Capture','FontSize',18,'FontWeight','bold','ButtonPushedFcn',@onCapture); place(btnCap,3,[1 2]);
lblCapMsg = uilabel(g5,'Text','','FontSize',14,'FontWeight','bold','WordWrap','on'); place(lblCapMsg,4,[1 2]);
tblPts = uitable(g5,'Data',table(),'SelectionType','row'); place(tblPts,5,[1 2]);
btnDelPt = uibutton(g5,'Text','Delete selected row','ButtonPushedFcn',@onDeletePoint); place(btnDelPt,6,1);
btnClear = uibutton(g5,'Text','Start over (clear all)','ButtonPushedFcn',@onClearPoints); place(btnClear,6,2);
lblTarget = uilabel(g5,'Text',''); place(lblTarget,7,[1 2]);   % (unused spacer)
btnSkip = btnClear;                                                % kept so setBusy() works

% ---- Step 6: fit ----
g6 = uigridlayout(pnl(6),[4 2]); g6.RowHeight = {'fit','fit',30,'1x'}; g6.ColumnWidth = {'1x','1x'};
lblVerdict = uilabel(g6,'Text','','FontSize',19,'FontWeight','bold','WordWrap','on'); place(lblVerdict,1,[1 2]);
lblFitDetails = uilabel(g6,'Text','','FontSize',13,'WordWrap','on','VerticalAlignment','top'); place(lblFitDetails,2,[1 2]);
ddMethod = uidropdown(g6,'Items',{'Dipole model','Interpolation (pchip)'},'ValueChangedFcn',@(~,~) runFit()); place(ddMethod,3,1);
place(uilabel(g6,'Text','(advanced: fitting method)','FontColor',[0.5 0.5 0.5]),3,2);

% ---- Step 7: verify ----
g7 = uigridlayout(pnl(7),[6 2]); g7.RowHeight = {'fit',56,30,50,'fit','1x'}; g7.ColumnWidth = {'1x','1x'};
lblVerProgress = uilabel(g7,'Text','','FontSize',13,'FontColor',[0.4 0.4 0.4]); place(lblVerProgress,1,[1 2]);
lblVerTarget = uilabel(g7,'Text','','FontSize',28,'FontWeight','bold'); place(lblVerTarget,2,[1 2]);
place(uilabel(g7,'Text','Real caliper reading (mm):','FontSize',14),3,1);
efVerActual = uieditfield(g7,'numeric','Limits',[0 200],'ValueDisplayFormat','%.2f','FontSize',14); place(efVerActual,3,2);
btnVer = uibutton(g7,'Text','Check','FontSize',17,'FontWeight','bold','ButtonPushedFcn',@onVerify); place(btnVer,4,1);
place(uibutton(g7,'Text','Skip this distance','FontSize',13,'ButtonPushedFcn',@(~,~) nextVerTarget()),4,2);
lblVerMsg = uilabel(g7,'Text','','FontSize',15,'FontWeight','bold','WordWrap','on'); place(lblVerMsg,5,[1 2]);
tblVer = uitable(g7,'Data',verifyT); place(tblVer,6,[1 2]);

% ---- Step 8: save ----
g8 = uigridlayout(pnl(8),[5 2]); g8.RowHeight = {50,'fit',36,'fit','1x'};
place(uibutton(g8,'Text','Save calibration','FontSize',16,'FontWeight','bold','ButtonPushedFcn',@onSave),1,1);
place(uibutton(g8,'Text','Load a saved calibration','FontSize',13,'ButtonPushedFcn',@onLoad),1,2);
lblSaved = uilabel(g8,'Text','','FontSize',14,'WordWrap','on'); place(lblSaved,2,[1 2]);
place(uibutton(g8,'Text','Make Arduino lookup table (optional)','ButtonPushedFcn',@onArduino),3,[1 2]);
place(uilabel(g8,'Text','Paste this into an Arduino sketch to measure distance without MATLAB:','FontColor',[0.4 0.4 0.4]),4,[1 2]);
taArd = uitextarea(g8,'Editable','off','FontName','Menlo'); place(taArd,5,[1 2]);

goStep(1);

% ======================= navigation =====================

    function onNavPress(dir)
        % reads the CURRENT step (an anonymous fn would freeze the value at creation)
        goStep(step + dir);
    end

    function goStep(kk)
        if capturing, return; end
        kk = max(1, min(NSTEPS, kk));
        step = kk;
        for ii = 1:NSTEPS, pnl(ii).Visible = (ii == step); end
        lblStepNum.Text = sprintf('Step %d of %d', step, NSTEPS);
        lblTitle.Text = STEP_TITLES{step};
        lblInstr.Text = STEP_TEXT{step};
        switch step
            case 5, showTarget();
            case 6, runFit();
            case 7, setupVerify();
        end
        updateNav();
    end

    function updateNav()
        % only the fit needs enough points; every other step can always move on
        switch step
            case 5, ok = height(cal.points) >= 4;
            case 6, ok = cal.fitted;
            otherwise, ok = true;
        end
        btnBack.Enable = (step > 1) && ~capturing;
        btnNext.Enable = ok && ~capturing;
        btnNext.Visible = step < NSTEPS;
    end

% ======================= serial =========================

    function onConnect(~,~)
        if ~isempty(sp), disconnect(); return; end
        port = string(ddPort.Value);
        if port == "(none found)"
            uialert(fig,'No serial port found. Plug in the Arduino and click Refresh.','No port'); return;
        end
        try
            sp = serialport(port, 115200);
            configureTerminator(sp, "LF");
            flush(sp);
        catch ME
            sp = [];
            uialert(fig, sprintf(['Could not open %s.\n\n%s\n\nClose the Arduino Serial Monitor/Plotter ' ...
                '(only one program can use the port) and try again.'], port, ME.message), 'Connection failed');
            return;
        end
        rxRemainder = "";
        tmr = timer('ExecutionMode','fixedSpacing','Period',0.05,'BusyMode','drop','TimerFcn',@poll);
        start(tmr);
        btnConnect.Text = 'Disconnect';
        lblSensor.Text = 'Connected - waiting for data...';
        lblSensorHelp.Text = 'The Arduino restarts when the port opens; data should appear within ~2 s.';
    end

    function disconnect()
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        tmr = []; sp = []; lastDataTic = [];
        capturing = false;
        btnConnect.Text = 'Connect';
        lblSensor.Text = 'Not connected'; lblSensorHelp.Text = '';
        updateNav();
    end

    function poll(~,~)
        try
            if isempty(sp) || ~isvalid(fig), return; end
            nb = sp.NumBytesAvailable;
            if nb > 0
                txt = rxRemainder + string(read(sp, nb, "char"));
                parts = split(txt, newline);
                rxRemainder = parts(end);
                for li = 1:numel(parts) - 1
                    vv = str2double(split(strtrim(parts(li)), ","));
                    if numel(vv) >= 2 && all(~isnan(vv(1:2)))
                        lastDataTic = tic;
                        addSample(vv(1)/1000, vv(2));
                    end
                end
                updateLive();
            elseif step == 1 && ~isempty(sp)
                if isempty(lastDataTic) || toc(lastDataTic) > 3
                    lblSensor.Text = 'No data from the Arduino';
                    lblSensorHelp.Text = ['Is hall_stream.ino uploaded? (Another sketch, e.g. hall_49e_test, sends a ' ...
                        'different format.) Is the Serial Monitor closed?'];
                    updateNav();
                end
            end
            if capturing && ~isempty(capTic) && toc(capTic) > CAPTURE_S + 3 && numel(capVals) < 5
                capturing = false; setBusy(false);
                capMsgLabel.Text = 'Capture failed: no data from the Arduino.';
            end
        catch ME
            lblField.Text = "error: " + ME.message;
        end
    end

    function addSample(ts, hv)
        tBuf = [tBuf(2:end); ts];
        hBuf = [hBuf(2:end); hv];
        if capturing
            if isnan(capT0), capT0 = ts; end
            capVals(end+1) = hv;
            if ts - capT0 >= CAPTURE_S
                capturing = false;
                setBusy(false);
                cb = capCallback;
                cb(capVals);
                updateNav();
            end
        end
    end

    function updateLive()
        ok = ~isnan(tBuf);
        if ~any(ok), return; end
        set(liveLine, 'XData', tBuf(ok) - tBuf(end), 'YData', hBuf(ok));
        xlim(axLive, [-BUF_N/100 0]);
        recent = hBuf(max(1,end-49):end);
        rawNow = mean(recent(max(1,end-9):end), 'omitnan');
        lblRaw.Text = sprintf('sensor: %.1f counts (%.3f V)', rawNow, rawNow*VREF/1023);
        if ~isnan(cal.baseline)
            dl = cal.sign * (rawNow - cal.baseline);
            lblField.Text = sprintf('signal: %.1f   field ~ %.1f mT', dl, toMilliTesla(dl));
            if cal.fitted
                dmm = predictFromDelta(dl);
                if isnan(dmm)
                    lblDist.Text = 'gap: out of range';
                elseif dl < cal.yrange(1) || dl > cal.yrange(2)
                    lblDist.Text = sprintf('gap: %.2f mm (outside calibrated range)', dmm);
                else
                    lblDist.Text = sprintf('gap: %.2f mm', dmm);
                end
            end
        end
        if step == 1, sensorCheck(rawNow, std(recent, 'omitnan')); end
    end

    function sensorCheck(rawNow, sd)
        v = rawNow * VREF / 1023;
        if sd > 3
            lblSensor.Text = sprintf('%s Signal is jumping around (%.2f V)', char(10007), v);
            lblSensor.FontColor = [0.8 0.1 0.1];
            lblSensorHelp.Text = 'A loose wire or a floating input. Push the 49E legs and the A1 jumper firmly into their rows.';
        elseif rawNow < 20
            lblSensor.Text = sprintf('%s Sensor reads 0 V', char(10007));
            lblSensor.FontColor = [0.8 0.1 0.1];
            lblSensorHelp.Text = sprintf(['The 49E has no power, or A1 is connected to ground.\n' ...
                'Flat face toward you, legs down: LEFT -> 3.3V, MIDDLE -> GND, RIGHT -> A1, each leg in its own breadboard row. ' ...
                'If the wiring is right and it still reads 0, the 49E may be damaged.']);
        elseif rawNow > ADC_HI
            lblSensor.Text = sprintf('%s Reads %.2f V (too high)', char(10007), v);
            lblSensor.FontColor = [0.8 0.1 0.1];
            lblSensorHelp.Text = 'A1 may be connected to 3.3V instead of the sensor''s OUT leg, or a magnet is touching the sensor.';
        elseif rawNow >= 250 && rawNow <= 430
            lblSensor.Text = sprintf('%s Sensor OK (%.2f V)', char(10003), v);
            lblSensor.FontColor = [0.1 0.55 0.2];
            lblSensorHelp.Text = 'Move a magnet near it: the number should change. Then click Next.';
        else
            lblSensor.Text = sprintf('? Reads %.2f V', v);
            lblSensor.FontColor = [0.85 0.5 0];
            lblSensorHelp.Text = 'With no magnet nearby it should be about 1.65 V. If a magnet is close, move it away.';
        end
        updateNav();
    end

    function startCapture(cb, msgLabel)
        if isempty(sp)
            uialert(fig,'Not connected. Go back to Step 1.','Not connected'); return;
        end
        capVals = []; capT0 = NaN; capCallback = cb; capTic = tic; capMsgLabel = msgLabel;
        capturing = true;
        setBusy(true);
        msgLabel.FontColor = [0 0 0];
        msgLabel.Text = 'Capturing... hold still.';
    end

    function setBusy(isBusy)
        st = ~isBusy;
        btnBase.Enable = st; btnCap.Enable = st; btnSkip.Enable = st; btnVer.Enable = st; btnClear.Enable = st; btnTouch.Enable = st; btnDelPt.Enable = st;
        btnBack.Enable = st && step > 1; btnNext.Enable = st;
        if isBusy, btnCap.Text = 'Capturing...'; else, btnCap.Text = 'Capture'; end
    end

% ======================= step 3: baseline ===============

    function onBaseline(~,~)
        startCapture(@baselineDone, lblBase);
    end

    function baselineDone(vals)
        mu = mean(vals); sd = std(vals);
        cal.baseline = mu; cal.noise = max(sd, 0.3);
        baseLineH.Value = mu; baseLineH.Visible = 'on';
        cal.fitted = false;
        if mu >= 250 && mu <= 430 && sd <= 3
            baselineOK = true;
            lblBase.FontColor = [0.1 0.55 0.2];
            lblBase.Text = sprintf('%s Baseline recorded: %.1f counts (%.3f V), noise %.2f counts.\n\nClick Next.', ...
                char(10003), mu, mu*VREF/1023, sd);
        else
            why = '';
            if mu < 250 || mu > 430, why = 'It should be about 338 counts (1.65 V). Is the magnet really far away? Is the wiring right?'; end
            if sd > 3, why = [why ' The signal is noisy: check for a loose wire.']; end
            lblBase.FontColor = [0.8 0.1 0.1];
            lblBase.Text = sprintf('%s Baseline looks wrong: %.1f counts (%.3f V), noise %.2f.\n%s', ...
                char(10007), mu, mu*VREF/1023, sd, why);
            sel = uiconfirm(fig, lblBase.Text, 'Baseline problem', 'Options', {'Record again','Use it anyway'}, ...
                'DefaultOption', 1, 'Icon', 'warning');
            baselineOK = strcmp(sel, 'Use it anyway');
        end
        refreshPoints();
        updateNav();
    end

% ======================= step 5: capture ================

    function showTarget()
        % (manual mode) show how many points so far and which gaps are still worth doing
        n = height(cal.points);
        todo = TARGETS(~ismember(TARGETS, cal.points.dist_mm));
        if n >= 4, need = 'enough to fit - add more or click Next'; else, need = sprintf('need %d more to fit', 4 - n); end
        lblProgress.Text = sprintf('%d points captured (%s).   Ideas for gaps not done yet: %s mm', ...
            n, need, strjoin(compose('%g', todo(1:min(end,8))), ', '));
        btnCap.Enable = ~capturing;
    end

    % ---- step 4: magnet touching = 0 mm ----
    function onTouch(~,~)
        if ~baselineOK
            uialert(fig,'Record the baseline first (Step 3).','No baseline'); return;
        end
        capDist = 0;
        startCapture(@touchDone, lblTouch);
    end

    function touchDone(vals)
        mu = mean(vals);
        if mu < ADC_LO || mu > ADC_HI
            lblTouch.FontColor = [0.85 0.5 0];
            lblTouch.Text = sprintf(['%s Recorded: the sensor is SATURATED when the magnet touches it (%.2f V).\n\n' ...
                'That is normal for strong magnets, so 0 mm is not used as a point. Very small gaps may also ' ...
                'saturate - the app will tell you. Click Next.'], char(9888), mu*VREF/1023);
            return;
        end
        pointDone(vals);            % store as the 0 mm point
        lblTouch.FontColor = [0.1 0.55 0.2];
        lblTouch.Text = sprintf('%s 0 mm recorded (signal %.1f counts). Click Next.', char(10003), abs(mu - cal.baseline));
    end

    % ---- step 5: manual capture ----
    function onCapture(~,~)
        if ~baselineOK
            uialert(fig,'Record the baseline first (Step 3).','No baseline'); return;
        end
        capDist = efActual.Value;
        startCapture(@pointDone, lblCapMsg);
    end

    function pointDone(vals)
        mu = mean(vals); sd = std(vals);
        sigAbs = abs(mu - cal.baseline);
        if mu < ADC_LO || mu > ADC_HI
            setCapMsg(sprintf(['%s Saturated at %.2f mm: the magnet is too close for this sensor. Not saved. ' ...
                'Open the calipers a bit more.'], char(9888), capDist), [0.85 0.5 0]);
            return;
        end
        if sd > max(2, 4*cal.noise)
            setCapMsg(sprintf('%s The reading changed during capture (something moved). Not saved - hold still and Capture again.', ...
                char(9888)), [0.85 0.5 0]);
            return;
        end
        if sigAbs < max(3*cal.noise, 1.5)
            setCapMsg(sprintf(['%s Signal too weak at %.2f mm (only %.1f counts) - beyond the useful range. Not saved. ' ...
                'Use smaller gaps.'], char(9888), capDist, sigAbs), [0.85 0.5 0]);
            return;
        end
        P = cal.points;
        replaced = any(abs(P.dist_mm - capDist) < 1e-6);
        P(abs(P.dist_mm - capDist) < 1e-6, :) = [];
        P = [P; table(capDist, mu, NaN, sd, NaN, 'VariableNames', P.Properties.VariableNames)];
        cal.points = sortrows(P, 'dist_mm');
        cal.fitted = false;
        refreshPoints();
        warn = patternWarning(capDist);
        extra = ''; if replaced, extra = ' (replaced the old point at this gap)'; end
        if isempty(warn)
            setCapMsg(sprintf('%s Saved %.2f mm (signal %.1f counts)%s. Move to another gap, type it, Capture.', ...
                char(10003), capDist, sigAbs, extra), [0.1 0.55 0.2]);
        else
            setCapMsg(sprintf('%s Saved %.2f mm, but %s', char(9888), capDist, warn), [0.85 0.5 0]);
        end
    end

    function setCapMsg(msg, col)
        lblCapMsg.Text = msg; lblCapMsg.FontColor = col;
        showTarget();
        updateNav();
    end

    function onDeletePoint(~,~)
        rows = tblPts.Selection;
        if isempty(rows), setCapMsg('Click a row in the table first, then Delete selected row.', [0 0 0]); return; end
        cal.points(unique(rows(:)), :) = [];
        cal.fitted = false;
        refreshPoints();
        setCapMsg('Deleted.', [0 0 0]);
    end

    function w = patternWarning(dNew)
        % a closer point must always give a bigger signal
        w = '';
        P = cal.points;
        i = find(abs(P.dist_mm - dNew) < 1e-6, 1);
        if isempty(i), return; end
        if (i > 1 && P.delta(i) >= P.delta(i-1)) || (i < height(P) && P.delta(i) <= P.delta(i+1))
            w = ['it does not fit the pattern (a closer gap should give a bigger signal). ' ...
                 'Check the number you typed and that the magnet has not shifted. Select it and Delete if it is wrong.'];
        end
    end

    function onClearPoints(~,~)
        sel = uiconfirm(fig, 'Delete all captured points?', 'Start over', ...
            'Options', {'Delete all','Cancel'}, 'DefaultOption', 2);
        if ~strcmp(sel, 'Delete all'), return; end
        cal.points = emptyPoints(); cal.fitted = false;
        targetIdx = 1; verTargets = []; verifyT = emptyVerify(); tblVer.Data = verifyT;
        set(verPlot, 'XData', nan, 'YData', nan);
        refreshPoints(); showTarget();
        lblCapMsg.Text = '';
        updateNav();
    end

    function refreshPoints()
        P = cal.points;
        if ~isnan(cal.baseline) && height(P) > 0
            raw = P.raw - cal.baseline;
            [~, imax] = max(abs(raw));
            cal.sign = sign(raw(imax)); if cal.sign == 0, cal.sign = 1; end
            P.delta = cal.sign * raw;
            P.B_mT  = toMilliTesla(P.delta);
        end
        cal.points = P;
        tblPts.Data = P(:, {'dist_mm','delta','B_mT'});
        set(ptsPlot, 'XData', P.dist_mm, 'YData', P.delta);
        if ~cal.fitted, set(fitPlot, 'XData', nan, 'YData', nan); end
    end

% ======================= step 6: fit ====================

    function runFit()
        P = cal.points;
        if height(P) < 4
            lblVerdict.Text = 'Need at least 4 points. Go Back and capture more.';
            lblVerdict.FontColor = [0.8 0.1 0.1]; lblFitDetails.Text = '';
            cal.fitted = false; updateNav(); return;
        end
        dd = P.dist_mm; yy = P.delta;
        cal.method = ddMethod.Value;
        if strcmp(cal.method, 'Dipole model')
            cal.p = fitDipole(dd, yy);
        else
            [ys, ix] = sort(yy); ds = dd(ix);
            if any(diff(ds) >= 0) || any(diff(ys) <= 0)
                lblVerdict.Text = sprintf('%s Interpolation needs every closer point to have a bigger signal. Use the Dipole model, or go Back and redo the odd point.', char(10007));
                lblVerdict.FontColor = [0.8 0.1 0.1]; lblFitDetails.Text = '';
                cal.fitted = false; updateNav(); return;
            end
            cal.ys = ys; cal.ds = ds;
        end
        cal.fitted = true;
        cal.yrange = [min(yy) max(yy)];
        cal.range  = [min(dd) max(dd)];
        err = predictFromDelta(yy) - dd;
        cal.rmse = sqrt(mean(err.^2)); cal.maxerr = max(abs(err));
        dgrid = linspace(cal.range(1), cal.range(2), 200);
        ygrid = modelDelta(dgrid);
        set(fitPlot, 'XData', dgrid, 'YData', ygrid);
        slope = abs(gradient(ygrid, dgrid));
        resNear = cal.noise / slope(1); resFar = cal.noise / slope(end);

        if cal.rmse <= 0.15 && cal.maxerr <= 0.4
            lblVerdict.Text = sprintf('%s Good calibration: typical error %.2f mm', char(10003), cal.rmse);
            lblVerdict.FontColor = [0.1 0.55 0.2];
            advice = 'Click Next to check it at new distances.';
        elseif cal.rmse <= 0.4
            lblVerdict.Text = sprintf('%s Usable: typical error %.2f mm', char(9888), cal.rmse);
            lblVerdict.FontColor = [0.85 0.5 0];
            advice = 'One point may be a bit off. You can continue, or go Back, click Start over and capture again more carefully.';
        else
            lblVerdict.Text = sprintf('%s Poor fit: typical error %.2f mm', char(10007), cal.rmse);
            lblVerdict.FontColor = [0.8 0.1 0.1];
            advice = 'Something moved or a caliper reading was mistyped. Go Back, click Start over and recapture.';
        end
        if strcmp(cal.method, 'Dipole model')
            eqTxt = sprintf('signal = %.4g / (gap + %.2f)^%.2f', cal.p(1), cal.p(2), cal.p(3));
        else
            eqTxt = sprintf('smooth curve through %d points', numel(cal.ys));
        end
        lblFitDetails.Text = sprintf(['%s\n\n' ...
            'Works from %.2f to %.2f mm\n' ...
            'Worst error on your points: %.2f mm\n' ...
            'Smallest change it can detect: ~%.3f mm near %.1f mm, ~%.3f mm near %.1f mm\n\n' ...
            'Formula: %s'], advice, cal.range(1), cal.range(2), cal.maxerr, ...
            resNear, cal.range(1), resFar, cal.range(2), eqTxt);
        updateNav();
    end

    function y = modelDelta(d)
        if strcmp(cal.method, 'Dipole model')
            y = cal.p(1) ./ (d + cal.p(2)).^cal.p(3);
        else
            y = interp1(cal.ds, cal.ys, d, 'pchip');
        end
    end

    function d = predictFromDelta(y)
        if ~cal.fitted, d = nan(size(y)); return; end
        if strcmp(cal.method, 'Dipole model')
            d = (cal.p(1) ./ y).^(1/cal.p(3)) - cal.p(2);
            d(y <= 0) = NaN;
        else
            d = interp1(cal.ys, cal.ds, y, 'pchip', NaN);
        end
    end

% ======================= step 7: verify =================

    function setupVerify()
        if ~cal.fitted
            lblVerTarget.Text = 'Fit first (Step 6)'; btnVer.Enable = false; return;
        end
        btnVer.Enable = ~capturing;
        if isempty(verTargets)
            d = sort(cal.points.dist_mm);
            mids = (d(1:end-1) + d(2:end)) / 2;
            pick = unique(round(linspace(1, numel(mids), min(3, numel(mids)))));
            verTargets = round(mids(pick) * 4) / 4;      % round to 0.25 mm
            verIdx = 1;
        end
        showVerTarget();
    end

    function showVerTarget()
        if verIdx <= numel(verTargets)
            lblVerTarget.Text = sprintf('Set calipers to  %.2f mm', verTargets(verIdx));
            efVerActual.Value = verTargets(verIdx);
            lblVerProgress.Text = sprintf('Check %d of %d', verIdx, numel(verTargets));
        else
            lblVerTarget.Text = 'Extra check: any distance';
            lblVerProgress.Text = sprintf(['Suggested checks done. You can check more (type the caliper reading), ' ...
                'or click Next.']);
        end
    end

    function nextVerTarget()
        verIdx = verIdx + 1;
        showVerTarget();
    end

    function onVerify(~,~)
        verDist = efVerActual.Value;
        startCapture(@verifyDone, lblVerMsg);
    end

    function verifyDone(vals)
        mu = mean(vals);
        yv = cal.sign * (mu - cal.baseline);
        dp = predictFromDelta(yv);
        verifyT = [verifyT; table(verDist, dp, dp - verDist, mu, 'VariableNames', verifyT.Properties.VariableNames)];
        tblVer.Data = verifyT;
        set(verPlot, 'XData', verifyT.caliper_mm, 'YData', cal.sign * (verifyT.hallRaw - cal.baseline));
        e = abs(dp - verDist);
        if isnan(dp)
            mark = char(10007); col = [0.8 0.1 0.1]; note = ' (out of range)';
        elseif e <= 0.2
            mark = char(10003); col = [0.1 0.55 0.2]; note = '';
        elseif e <= 0.5
            mark = char(9888); col = [0.85 0.5 0]; note = '';
        else
            mark = char(10007); col = [0.8 0.1 0.1]; note = ' (large: recheck the calipers, or recalibrate)';
        end
        if yv < cal.yrange(1) || yv > cal.yrange(2), note = [note ' (outside calibrated range)']; end
        allE = abs(verifyT.error_mm(~isnan(verifyT.error_mm)));
        lblVerMsg.Text = sprintf('%s App: %.2f mm   Calipers: %.2f mm   Error: %+.2f mm%s\nAverage error over %d checks: %.2f mm', ...
            mark, dp, verDist, dp - verDist, note, numel(allE), mean(allE));
        lblVerMsg.FontColor = col;
        nextVerTarget();
    end

% ======================= step 8: save ===================

    function onSave(~,~)
        if ~cal.fitted
            uialert(fig,'Nothing to save yet: finish the fit (Step 6) first.','Not fitted'); return;
        end
        cal.notes = string(efNotes.Value);
        cal.date = datetime('now');
        def = "hallcal_" + string(datetime('now','Format','yyyyMMdd_HHmm')) + ".mat";
        [f, pth] = uiputfile('*.mat', 'Save calibration', def);
        figure(fig);
        if isequal(f, 0), return; end
        calibration = cal; verification = verifyT; %#ok<NASGU>
        save(fullfile(pth, f), 'calibration', 'verification');
        [~, base] = fileparts(f);
        writetable(cal.points, fullfile(pth, base + "_points.csv"));
        if height(verifyT) > 0, writetable(verifyT, fullfile(pth, base + "_verify.csv")); end
        lblSaved.Text = sprintf('%s Saved %s\nin %s\n(plus CSV files of the points and checks)', char(10003), f, pth);
        lblSaved.FontColor = [0.1 0.55 0.2];
    end

    function onLoad(~,~)
        [f, pth] = uigetfile('*.mat', 'Load calibration');
        figure(fig);
        if isequal(f, 0), return; end
        S = load(fullfile(pth, f));
        if ~isfield(S, 'calibration')
            uialert(fig, 'That file has no calibration in it.', 'Load failed'); return;
        end
        cal = mergeCal(newCal(), S.calibration);
        if isfield(S, 'verification'), verifyT = S.verification; else, verifyT = emptyVerify(); end
        efNotes.Value = char(cal.notes);
        ddMethod.Value = cal.method;
        baselineOK = ~isnan(cal.baseline);
        baseLineH.Value = cal.baseline; baseLineH.Visible = 'on';
        refreshPoints(); tblVer.Data = verifyT;
        if cal.fitted
            dgrid = linspace(cal.range(1), cal.range(2), 200);
            set(fitPlot, 'XData', dgrid, 'YData', modelDelta(dgrid));
        end
        lblSaved.Text = sprintf(['Loaded %s. It is only valid if the magnet, sensor and mount have not changed. ' ...
            'Check it with a couple of distances in Step 7.'], f);
        lblSaved.FontColor = [0 0 0];
    end

    function onArduino(~,~)
        if ~cal.fitted
            uialert(fig,'Finish the fit (Step 6) first.','Not fitted'); return;
        end
        nPts = 12;
        dgrid = linspace(cal.range(1), cal.range(2), nPts);
        rawg = cal.baseline + cal.sign * modelDelta(dgrid);
        [rawg, ix] = sort(rawg); dgrid = dgrid(ix);
        txt = [
            "// Hall calibration " + string(datetime('now','Format','yyyy-MM-dd HH:mm')) + " - " + cal.method
            "// baseline " + sprintf('%.1f counts, range %.2f-%.2f mm, RMSE %.3f mm', cal.baseline, cal.range(1), cal.range(2), cal.rmse)
            "// " + string(efNotes.Value)
            "const int   HALL_N = " + nPts + ";"
            "const float HALL_RAW[HALL_N] = {" + strjoin(compose('%.1f', rawg), ', ') + "};   // ascending"
            "const float HALL_MM [HALL_N] = {" + strjoin(compose('%.3f', dgrid), ', ') + "};"
            "// gap = linear interpolation of HALL_MM over HALL_RAW (clamp outside the table)"
        ];
        taArd.Value = cellstr(txt);
    end

    function onClose(~,~)
        try, disconnect(); catch, end
        delete(fig);
    end

% ======================= helpers ========================

    function c = newCal()
        c = struct('baseline', NaN, 'noise', NaN, 'sign', 1, 'points', emptyPoints(), ...
            'method', 'Dipole model', 'p', [NaN NaN NaN], 'ys', [], 'ds', [], ...
            'fitted', false, 'rmse', NaN, 'maxerr', NaN, 'range', [NaN NaN], 'yrange', [NaN NaN], ...
            'notes', "", 'date', datetime('now'), 'vref', VREF, 'sens_mVmT', SENS_mVmT);
    end

    function c = mergeCal(c, loaded)
        fn = fieldnames(loaded);
        for fi = 1:numel(fn), c.(fn{fi}) = loaded.(fn{fi}); end
    end

    function T = emptyPoints()
        T = table('Size', [0 5], 'VariableTypes', repmat({'double'}, 1, 5), ...
            'VariableNames', {'dist_mm', 'raw', 'delta', 'std', 'B_mT'});
    end

    function T = emptyVerify()
        T = table('Size', [0 4], 'VariableTypes', repmat({'double'}, 1, 4), ...
            'VariableNames', {'caliper_mm', 'predicted_mm', 'error_mm', 'hallRaw'});
    end

    function b = toMilliTesla(deltaCounts)
        b = deltaCounts * VREF / 1023 * 1000 / SENS_mVmT;
    end

    function items = portList()
        pl = serialportlist("available");
        if isempty(pl), items = {'(none found)'}; return; end
        pref = contains(pl, "usbmodem") | contains(pl, "usbserial") | contains(pl, "wchusb") | startsWith(pl, "COM");
        items = cellstr([pl(pref), pl(~pref)]);
    end

    function place(h, row, col)
        h.Layout.Row = row; h.Layout.Column = col;
    end
end

% ======================= model fitting (local functions) ========================
function p = fitDipole(d, y)
% Fit y = A/(d+c)^n, minimising the error in DISTANCE (mm).
d = d(:); y = y(:);
best = Inf; p = [NaN NaN NaN];
opts = optimset('MaxFunEvals', 20000, 'MaxIter', 20000, 'TolX', 1e-10, 'TolFun', 1e-12, 'Display', 'off');
for n0 = [2 3 4]
    for c0 = [0.3 1 2 5]
        A0 = median(y .* (d + c0).^n0);
        [q, fv] = fminsearch(@(q) dipoleCost(q, d, y), [log(A0) c0 n0], opts);
        if fv < best, best = fv; p = [exp(q(1)) q(2) q(3)]; end
    end
end
end

function e = dipoleCost(q, d, y)
A = exp(q(1)); c = q(2); n = q(3);
if n < 0.8 || n > 6 || any(d + c <= 0) || any(y <= 0)
    e = 1e12; return;
end
dp = (A ./ y).^(1/n) - c;
e = sum((dp - d).^2);
end
