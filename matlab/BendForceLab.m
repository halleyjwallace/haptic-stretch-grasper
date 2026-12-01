function BendForceLab(mode, outDir)
%BENDFORCELAB  Step-by-step bench app: relate flex-sensor BEND to FSR FORCE and test repeatability.
%
%   Arduino: upload sensor_stream.ino (streams ms,flex(A1),fsr1(A0),fsr2(A2)) and
%            CLOSE the Arduino Serial Monitor.
%   MATLAB:  BendForceLab
%
%   Steps: 1 connect + sensor check   2 set up (mock grasper, resistor values)
%          3 zero                     4 FSR weight calibration (optional, -> newtons)
%          5 bend calibration (optional: degrees today, jaw gap in mm on the grasper later)
%          6 record repeated squeeze trials (automatic: squeeze & release = 1 trial)
%          7 results: force-vs-bend curve, repeatability (CV %), FSR1 vs FSR2 agreement
%          8 save / load / export CSV
%
%   Raw ADC counts are stored for every trial and calibration point, so saved sessions
%   can be re-analysed after changing the calibration or resistor values.
%
%   BendForceLab('selftest', folder) fills in synthetic data and saves screenshots.

if nargin < 1, mode = ""; end
if nargin < 2, outDir = tempdir; end

% ======================= settings =======================
VREF        = 5.0;     % ADC reference (Uno 5 V)
CAPTURE_S   = 1.5;     % seconds averaged per calibration capture
BUF_N       = 1000;    % live buffer (10 s at 100 Hz)
NSTEPS      = 8;
G_ON        = 5;       % uS  net FSR conductance that STARTS an auto trial
G_OFF       = 2.5;     % uS  ... and that ENDS it (after OFF_HOLD_S below it)
OFF_HOLD_S  = 0.35;
PRE_S       = 0.2;     % seconds kept from before the trigger
MIN_TRIAL_S = 0.4;
CV_GOOD     = 10;      % % median CV for "repeatable"
CV_OK       = 20;
NGRID       = 25;
CLR         = lines(7);

% ======================= state ==========================
sp = []; tmr = []; rxRemainder = ""; lastDataTic = []; oldSketch = false;
tBuf = nan(BUF_N,1); xBuf = nan(BUF_N,1); aBuf = nan(BUF_N,1); bBuf = nan(BUF_N,1);
capturing = false; capVals = zeros(0,3); capT0 = NaN; capCallback = []; capTic = []; capMsgLabel = [];
cfg  = struct('Rflex',22000,'Rfsr',10000,'use',[true true],'notes','');
zr   = struct('done',false,'flexADC',NaN,'fsrADC',[0 0],'sd',[NaN NaN NaN]);
fcal = struct('grams',{zeros(0,1),zeros(0,1)},'adc',{zeros(0,1),zeros(0,1)}, ...
              'a',{NaN,NaN},'b',{NaN,NaN},'ok',{false,false});
bcal = struct('ref',zeros(0,1),'adc',zeros(0,1),'unit','mm','order',1,'p',[],'ok',false,'handleRest',15.7);
trials = struct('t',{},'flex',{},'f1',{},'f2',{});
recMode = "idle"; cur = emptyCur(); belowSince = NaN; lastMsg = "";
fcalRowMap = zeros(0,2); res = [];
step = 1; seenMin = inf(1,3); seenMax = -inf(1,3);
curLine = gobjects(1);

STEP_TITLES = { ...
    'Connect and check the sensors', ...
    'Build the test setup', ...
    'Zero the sensors', ...
    'Calibrate force with known weights (optional)', ...
    'Calibrate jaw gap from flex bend', ...
    'Record repeated trials', ...
    'Results: is it repeatable?', ...
    'Save'};

STEP_TEXT = { ...
    ['Upload sensor_stream.ino and CLOSE the Arduino Serial Monitor. Pick the port and click Connect. ' ...
     'Then bend the flex sensor and press each FSR: every line below should turn green.'], ...
    ['No grasper needed. Make a MOCK GRASPER: two rulers or popsicle sticks taped together at one end ' ...
     '(a clothespin, binder clip or kitchen tongs also work). Tape the flex sensor across the hinge, printed ' ...
     'side on the OUTSIDE, so it bends when you squeeze. Tape the pin end of the flex sensor down flat so only ' ...
     'the strip bends. Tape the FSR(s) on the inside of the tips, facing each other (or put an object between ' ...
     'them: sponge, stress ball, Lego). Enter your resistor values below.'], ...
    ['Let the clip rest in its START position: JAWS CLOSED (0 mm), handles at their resting gap ' ...
     '(e.g. 15.7 mm), hands off. Keep still, then click Zero.'], ...
    ['Gives force in newtons. Lay the FSR flat, put a coin on the pad so the weight sits only on the round ' ...
     'active area, then stack known weights on it. Type the TOTAL grams (coin included) and click Capture. ' ...
     'Do 3-6 weights per FSR. Handy weights: penny 2.5 g, nickel 5.0 g, quarter 5.67 g, full 500 mL bottle ~520 g. ' ...
     'You can SKIP this step: force is then shown as FSR conductance (uS), which is fine for repeatability.'], ...
    ['Turns flex resistance into JAW GAP (mm). First capture 0 mm with the jaws closed. Then squeeze the handles ' ...
     'until the calipers read the next gap AT THE JAWS (0.5, 1, 1.5 ...), hold it steady and click Capture. The ' ...
     'gap box goes up by the step size automatically - change it if your real caliper reading differs. ' ...
     'Always open in the same direction (closed -> open). 6+ points.'], ...
    ['Click Auto-record, then squeeze and release the same way several times (aim for 5-10). Each squeeze ' ...
     'and full release is saved as one trial automatically. Squeeze at the same speed and to the same depth ' ...
     'each time. Manual start/stop is there if you need it.'], ...
    ['Each coloured line is one trial (loading part only). Black = average, grey band = +/- 1 standard deviation, ' ...
     'red dashed = fitted curve. Repeatability is the coefficient of variation (CV) of force at the same bend: ' ...
     'lower is better.'], ...
    'Save the session (.mat) to reload and re-analyse later, or export every sample to CSV for Excel/plots.'};

% ======================= UI =============================
fig = uifigure('Name','Bend-Force Lab','Position',[40 40 1240 760]);
fig.CloseRequestFcn = @onClose;
mainG = uigridlayout(fig,[2 2]);
mainG.ColumnWidth = {500,'1x'}; mainG.RowHeight = {'1x',64};

leftG = uigridlayout(mainG,[5 1]); leftG.Layout.Row = 1; leftG.Layout.Column = 1;
leftG.RowHeight = {22,'fit','fit','1x',46};
lblStepNum = uilabel(leftG,'Text','','FontColor',[0.45 0.45 0.45],'FontSize',13);
lblTitle   = uilabel(leftG,'Text','','FontSize',21,'FontWeight','bold','WordWrap','on');
lblInstr   = uilabel(leftG,'Text','','FontSize',13,'WordWrap','on','VerticalAlignment','top');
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
axLive = uiaxes(axG); hold(axLive,'on'); grid(axLive,'on');
title(axLive,'Live signals'); xlabel(axLive,'time (s)');
yyaxis(axLive,'left');
lnF1 = plot(axLive, nan, nan, '-', 'LineWidth', 1.3, 'Color', CLR(1,:));
lnF2 = plot(axLive, nan, nan, '-', 'LineWidth', 1.3, 'Color', CLR(5,:));
ylabel(axLive,'force');
yyaxis(axLive,'right');
lnB  = plot(axLive, nan, nan, '-', 'LineWidth', 1.6, 'Color', CLR(2,:));
ylabel(axLive,'bend');
legend(axLive, {'FSR 1','FSR 2','bend'}, 'Location','northwest');
axXY = uiaxes(axG); grid(axXY,'on');

% ---- bottom status bar ----
statG = uigridlayout(mainG,[1 4]); statG.Layout.Row = 2; statG.Layout.Column = [1 2];
statG.ColumnWidth = {'1x','1x','1x','1.3x'};
lblBend = uilabel(statG,'Text','bend: --','FontSize',16);
lblF1   = uilabel(statG,'Text','FSR 1: --','FontSize',16);
lblF2   = uilabel(statG,'Text','FSR 2: --','FontSize',16);
lblGrip = uilabel(statG,'Text','force: --','FontSize',22,'FontWeight','bold');

% ---- Step 1: connect ----
g1 = uigridlayout(pnl(1),[7 2]); g1.RowHeight = {30,44,'fit','fit','fit','fit','1x'}; g1.ColumnWidth = {'1x',90};
ddPort = uidropdown(g1,'Items',portList()); place(ddPort,1,1);
place(uibutton(g1,'Text','Refresh','ButtonPushedFcn',@(~,~) set(ddPort,'Items',portList())),1,2);
btnConnect = uibutton(g1,'Text','Connect','FontSize',16,'FontWeight','bold','ButtonPushedFcn',@onConnect);
place(btnConnect,2,[1 2]);
lblConn = uilabel(g1,'Text','Not connected','FontSize',15,'FontWeight','bold','WordWrap','on'); place(lblConn,3,[1 2]);
lblChk = gobjects(1,3);
for iChk = 1:3
    lblChk(iChk) = uilabel(g1,'Text','','FontSize',14,'WordWrap','on'); place(lblChk(iChk),3+iChk,[1 2]);
end
lblChkHelp = uilabel(g1,'Text','','FontSize',12,'WordWrap','on','VerticalAlignment','top','FontColor',[0.35 0.35 0.35]);
place(lblChkHelp,7,[1 2]);

% ---- Step 2: setup ----
g2 = uigridlayout(pnl(2),[7 2]); g2.RowHeight = {'fit',30,30,30,30,30,'1x'}; g2.ColumnWidth = {'1x','1x'};
diagram = sprintf(['        hinge (flex sensor taped across it)\n' ...
                   '          ____________________________\n' ...
                   '         /     stick / ruler          [FSR 1]\n' ...
                   '   flex (                                 object\n' ...
                   '         \\____________________________[FSR 2]\n' ...
                   '                stick / ruler']);
place(uilabel(g2,'Text',diagram,'FontName','Menlo','FontSize',11),1,[1 2]);
place(uilabel(g2,'Text','Flex sensor resistor, A1 to GND (k\Omega):','Interpreter','tex'),2,1);
efRflex = uieditfield(g2,'numeric','Limits',[0.1 1000],'Value',cfg.Rflex/1000,'ValueChangedFcn',@onCfg); place(efRflex,2,2);
place(uilabel(g2,'Text','FSR resistors, A0/A2 to GND (k\Omega):','Interpreter','tex'),3,1);
efRfsr = uieditfield(g2,'numeric','Limits',[0.1 1000],'Value',cfg.Rfsr/1000,'ValueChangedFcn',@onCfg); place(efRfsr,3,2);
cbF1 = uicheckbox(g2,'Text','Use FSR 1 (A0)','Value',true,'ValueChangedFcn',@onCfg); place(cbF1,4,1);
cbF2 = uicheckbox(g2,'Text','Use FSR 2 (A2)','Value',true,'ValueChangedFcn',@onCfg); place(cbF2,4,2);
place(uilabel(g2,'Text','Notes (setup, object, which FSR model):'),5,[1 2]);
efNotes = uieditfield(g2,'text','Placeholder','e.g. popsicle-stick tweezers, Interlink FSRs, sponge','ValueChangedFcn',@onCfg);
place(efNotes,6,[1 2]);

% ---- Step 3: zero ----
g3 = uigridlayout(pnl(3),[3 1]); g3.RowHeight = {50,'fit','1x'};
btnZero = uibutton(g3,'Text','Zero (hands off, start position)','FontSize',16,'FontWeight','bold','ButtonPushedFcn',@onZero);
lblZero = uilabel(g3,'Text','','FontSize',14,'WordWrap','on','VerticalAlignment','top');

% ---- Step 4: FSR weight calibration ----
g4 = uigridlayout(pnl(4),[6 2]); g4.RowHeight = {30,34,50,'fit','1x',30}; g4.ColumnWidth = {'1x','1x'};
ddFsr = uidropdown(g4,'Items',{'FSR 1','FSR 2'},'FontSize',14); place(ddFsr,1,1);
place(uilabel(g4,'Text','(one FSR at a time)','FontColor',[0.5 0.5 0.5]),1,2);
place(uilabel(g4,'Text','Total weight on the pad (g):','FontSize',15,'FontWeight','bold'),2,1);
efGrams = uieditfield(g4,'numeric','Limits',[0 20000],'Value',50,'FontSize',16); place(efGrams,2,2);
btnFcal = uibutton(g4,'Text','Capture','FontSize',17,'FontWeight','bold','ButtonPushedFcn',@onFcalCap); place(btnFcal,3,[1 2]);
lblFcal = uilabel(g4,'Text','','FontSize',13,'FontWeight','bold','WordWrap','on'); place(lblFcal,4,[1 2]);
tblFcal = uitable(g4,'Data',table(),'SelectionType','row'); place(tblFcal,5,[1 2]);
btnFcalDel = uibutton(g4,'Text','Delete selected row','ButtonPushedFcn',@onFcalDel); place(btnFcalDel,6,1);
place(uibutton(g4,'Text','Clear all weights','ButtonPushedFcn',@onFcalClear),6,2);

% ---- Step 5: bend calibration ----
g5 = uigridlayout(pnl(5),[9 2]); g5.RowHeight = {28,34,28,50,'fit',30,'1x',30,30}; g5.ColumnWidth = {'1x','1x'};
place(uilabel(g5,'Text','Handle gap at rest (mm):','FontSize',13),1,1);
efHandle = uieditfield(g5,'numeric','Limits',[0 500],'Value',bcal.handleRest,'ValueDisplayFormat','%.2f', ...
    'ValueChangedFcn',@(src,~) setfield_handle(src.Value)); place(efHandle,1,2);
lblRefPrompt = uilabel(g5,'Text','Jaw gap NOW (mm, calipers):','FontSize',15,'FontWeight','bold'); place(lblRefPrompt,2,1);
efRef = uieditfield(g5,'numeric','Limits',[0 500],'Value',0,'ValueDisplayFormat','%.2f','FontSize',18); place(efRef,2,2);
place(uilabel(g5,'Text','After each capture, add (mm):','FontSize',13),3,1);
efStepMM = uieditfield(g5,'numeric','Limits',[0 50],'Value',0.5,'ValueDisplayFormat','%.2f'); place(efStepMM,3,2);
btnBcal = uibutton(g5,'Text','Capture','FontSize',17,'FontWeight','bold','ButtonPushedFcn',@onBcalCap); place(btnBcal,4,[1 2]);
lblBcal = uilabel(g5,'Text','','FontSize',13,'FontWeight','bold','WordWrap','on'); place(lblBcal,5,[1 2]);
lblFlexLive = uilabel(g5,'Text','flex now: --','FontSize',16,'FontWeight','bold','FontColor',[0.15 0.35 0.7]); place(lblFlexLive,6,[1 2]);
tblBcal = uitable(g5,'Data',table(),'SelectionType','row'); place(tblBcal,7,[1 2]);
btnBcalDel = uibutton(g5,'Text','Delete selected row','ButtonPushedFcn',@onBcalDel); place(btnBcalDel,8,1);
place(uibutton(g5,'Text','Clear all points','ButtonPushedFcn',@onBcalClear),8,2);
ddBOrder = uidropdown(g5,'Items',{'Straight line','Curve (quadratic)','Curve (cubic)'},'ValueChangedFcn',@(~,~) onBOrder()); place(ddBOrder,9,1);
place(uibutton(g5,'Text','Export this table (CSV)','ButtonPushedFcn',@onBcalExport),9,2);

% ---- Step 6: record trials ----
g6 = uigridlayout(pnl(6),[5 2]); g6.RowHeight = {'fit',56,'1x',30,'fit'}; g6.ColumnWidth = {'1x','1x'};
lblRec = uilabel(g6,'Text','Not recording','FontSize',17,'FontWeight','bold','WordWrap','on'); place(lblRec,1,[1 2]);
btnAuto = uibutton(g6,'Text','Auto-record (squeeze & release)','FontSize',15,'FontWeight','bold','ButtonPushedFcn',@onAuto);
place(btnAuto,2,1);
btnManual = uibutton(g6,'Text','Manual start','FontSize',14,'ButtonPushedFcn',@onManual); place(btnManual,2,2);
tblTr = uitable(g6,'Data',table(),'SelectionType','row'); place(tblTr,3,[1 2]);
place(uibutton(g6,'Text','Delete selected trial','ButtonPushedFcn',@onTrialDel),4,1);
place(uibutton(g6,'Text','Delete ALL trials','ButtonPushedFcn',@onTrialClear),4,2);
place(uilabel(g6,'Text',['Tip: a trial that looks odd (slipped, half squeeze) can be deleted. ' ...
    'Release fully between squeezes so the app can tell trials apart.'],'WordWrap','on','FontColor',[0.4 0.4 0.4]),5,[1 2]);

% ---- Step 7: results ----
g7 = uigridlayout(pnl(7),[4 2]); g7.RowHeight = {'fit','fit',30,'1x'}; g7.ColumnWidth = {'1x','1x'};
lblVerdict = uilabel(g7,'Text','','FontSize',19,'FontWeight','bold','WordWrap','on'); place(lblVerdict,1,[1 2]);
lblDetails = uilabel(g7,'Text','','FontSize',12,'WordWrap','on','VerticalAlignment','top'); place(lblDetails,2,[1 2]);
ddOrder = uidropdown(g7,'Items',{'Straight line','Quadratic','Cubic'},'Value','Quadratic', ...
    'ValueChangedFcn',@(~,~) runAnalysis()); place(ddOrder,3,1);
place(uilabel(g7,'Text','(force-vs-bend fit shape)','FontColor',[0.5 0.5 0.5]),3,2);
tblRes = uitable(g7,'Data',table()); place(tblRes,4,[1 2]);

% ---- Step 8: save ----
g8 = uigridlayout(pnl(8),[4 2]); g8.RowHeight = {50,40,'fit','1x'};
place(uibutton(g8,'Text','Save session (.mat)','FontSize',16,'FontWeight','bold','ButtonPushedFcn',@onSave),1,1);
place(uibutton(g8,'Text','Load a saved session','FontSize',13,'ButtonPushedFcn',@onLoad),1,2);
place(uibutton(g8,'Text','Export all samples to CSV','FontSize',13,'ButtonPushedFcn',@onExport),2,[1 2]);
lblSaved = uilabel(g8,'Text','','FontSize',13,'WordWrap','on'); place(lblSaved,3,[1 2]);

goStep(1);
if mode == "selftest", selfTest(); end

% ======================= navigation =====================

    function onNavPress(dir)
        goStep(step + dir);
    end

    function goStep(kk)
        if capturing, return; end
        kk = max(1, min(NSTEPS, kk));
        if step == 6 && kk ~= 6 && recMode ~= "idle", stopRecording(); end
        step = kk;
        for ii = 1:NSTEPS, pnl(ii).Visible = (ii == step); end
        lblStepNum.Text = sprintf('Step %d of %d', step, NSTEPS);
        lblTitle.Text = STEP_TITLES{step};
        lblInstr.Text = STEP_TEXT{step};
        switch step
            case 4, refreshFcal();
            case 5, refreshBcal();
            case 6, refreshTrials();
            case 7, runAnalysis();
        end
        refreshXY();
        updateNav();
    end

    function updateNav()
        switch step
            case 3, ok = zr.done;
            case 6, ok = numel(trials) >= 2;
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
        rxRemainder = ""; seenMin = inf(1,3); seenMax = -inf(1,3); oldSketch = false;
        tmr = timer('ExecutionMode','fixedSpacing','Period',0.05,'BusyMode','drop','TimerFcn',@poll);
        start(tmr);
        btnConnect.Text = 'Disconnect';
        lblConn.Text = 'Connected - waiting for data (the Arduino restarts, ~2 s)...';
    end

    function disconnect()
        if recMode ~= "idle", stopRecording(); end
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        tmr = []; sp = []; lastDataTic = [];
        capturing = false;
        btnConnect.Text = 'Connect';
        lblConn.Text = 'Not connected';
        for ii = 1:3, lblChk(ii).Text = ''; end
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
                    if numel(vv) == 3, vv(4) = NaN; oldSketch = true; end
                    if numel(vv) >= 4 && all(~isnan(vv(1:3)))
                        lastDataTic = tic;
                        addSample(vv(1)/1000, vv(2), vv(3), vv(4));
                    end
                end
                updateLive();
            elseif isempty(lastDataTic) || toc(lastDataTic) > 3
                lblConn.Text = ['No data from the Arduino. Is sensor_stream.ino uploaded and the Serial ' ...
                    'Monitor closed?'];
                lblConn.FontColor = [0.8 0.1 0.1];
            end
            if capturing && ~isempty(capTic) && toc(capTic) > CAPTURE_S + 3 && size(capVals,1) < 5
                capturing = false; setBusy(false);
                capMsgLabel.Text = 'Capture failed: no data from the Arduino.';
            end
        catch ME
            lblConn.Text = "error: " + ME.message;
        end
    end

    function addSample(ts, x, a, b)
        tBuf = [tBuf(2:end); ts]; xBuf = [xBuf(2:end); x];
        aBuf = [aBuf(2:end); a];  bBuf = [bBuf(2:end); b];
        v = [x a b];
        seenMin = min(seenMin, v); seenMax = max(seenMax, v);
        if capturing
            if isnan(capT0), capT0 = ts; end
            capVals(end+1,:) = v;
            if ts - capT0 >= CAPTURE_S
                capturing = false;
                setBusy(false);
                cb = capCallback;
                cb(capVals);
                updateNav();
            end
        end
        handleTrial(ts, x, a, b);
    end

% ======================= conversions =====================

    function g = gOf(adc)
        % FSR conductance (uS):  D7(5V) -> FSR -> A -> R -> GND
        adc = min(max(adc, 0), 1022);
        g = 1e6 * adc ./ (cfg.Rfsr * (1023 - adc));
    end

    function g = gNet(k, adc)
        adc(isnan(adc)) = 0;
        g = gOf(adc);
        if zr.done, g = max(g - gOf(zr.fsrADC(k)), 0); end
    end

    function r = flexR(adc)
        % 5V -> flex -> A1 -> R -> GND
        r = cfg.Rflex * (1023 - adc) ./ max(adc, 0.5);
    end

    function p = bendPct(adc)
        if ~zr.done, p = nan(size(adc)); return; end
        r0 = flexR(zr.flexADC);
        p = (flexR(adc) - r0) / r0 * 100;
    end

    function v = bendVal(adc)
        v = bendPct(adc);
        if bcal.ok, v = polyval(bcal.p, v); end
    end

    function u = bendUnit()
        if bcal.ok, u = bcal.unit; else, u = '% dR'; end
    end

    function tf = useN()
        tf = any(cfg.use) && all([fcal(cfg.use).ok]);
    end

    function f = forceK(k, adc)
        g = gNet(k, adc);
        if useN(), f = fcal(k).a * g .^ fcal(k).b; else, f = g; end
    end

    function u = forceUnit()
        if useN(), u = 'N'; else, u = [char(181) 'S']; end
    end

    function f = gripF(a, b)
        % average force of the FSRs in use
        parts = {};
        if cfg.use(1), parts{end+1} = forceK(1, a); end
        if cfg.use(2), parts{end+1} = forceK(2, b); end
        if isempty(parts), f = zeros(size(a)); return; end
        f = mean(cat(3, parts{:}), 3);
    end

    function g = gripG(a, b)
        g = 0; n = 0;
        if cfg.use(1), g = g + gNet(1, a); n = n + 1; end
        if cfg.use(2), g = g + gNet(2, b); n = n + 1; end
        if n > 0, g = g / n; end
    end

% ======================= live display ====================

    function updateLive()
        ok = ~isnan(tBuf);
        if ~any(ok), return; end
        tt = tBuf(ok) - tBuf(end);
        set(lnF1, 'XData', tt, 'YData', forceK(1, aBuf(ok)), 'Visible', cfg.use(1));
        set(lnF2, 'XData', tt, 'YData', forceK(2, bBuf(ok)), 'Visible', cfg.use(2));
        if zr.done
            set(lnB, 'XData', tt, 'YData', bendVal(xBuf(ok)));
            yyaxis(axLive,'right'); ylabel(axLive, ['bend (' bendUnit() ')']);
        else
            set(lnB, 'XData', tt, 'YData', xBuf(ok));
            yyaxis(axLive,'right'); ylabel(axLive, 'flex (raw counts)');
        end
        yyaxis(axLive,'left'); ylabel(axLive, ['force (' forceUnit() ')']);
        xlim(axLive, [-BUF_N/100 0]);

        nowV = mean([xBuf(end-9:end) aBuf(end-9:end) bBuf(end-9:end)], 1, 'omitnan');
        if bcal.ok
            lblBend.Text = sprintf('jaw gap: %.2f mm', bendVal(nowV(1)));
        elseif zr.done
            lblBend.Text = sprintf('bend: %.1f %s', bendVal(nowV(1)), bendUnit());
        else
            lblBend.Text = sprintf('flex: %.0f counts (%.2f V)', nowV(1), nowV(1)*VREF/1023);
        end
        if step == 5
            s = sprintf('flex now: %.3f k%s', flexR(nowV(1))/1000, char(937));
            if zr.done, s = sprintf('%s   (bend %+.1f %%)', s, bendPct(nowV(1))); end
            if bcal.ok, s = sprintf('%s   -> jaw gap %.2f mm', s, bendVal(nowV(1))); end
            lblFlexLive.Text = s;
        end
        lblF1.Text = sprintf('FSR 1: %.2f %s', forceK(1, nowV(2)), forceUnit());
        if isnan(nowV(3)), lblF2.Text = 'FSR 2: no data';
        else, lblF2.Text = sprintf('FSR 2: %.2f %s', forceK(2, nowV(3)), forceUnit()); end
        lblGrip.Text = sprintf('force: %.2f %s', gripF(nowV(2), nowV(3)), forceUnit());

        if step == 1, sensorChecks(nowV); end
        if step == 6
            refreshRecLabel();
            if isgraphics(curLine) && ~isempty(cur.t)
                set(curLine, 'XData', bendVal(cur.flex), 'YData', gripF(cur.f1, cur.f2));
            elseif isgraphics(curLine)
                set(curLine, 'XData', nan, 'YData', nan);
            end
        end
    end

    function sensorChecks(nowV)
        lblConn.Text = sprintf('%s Receiving data', char(10003)); lblConn.FontColor = [0.1 0.55 0.2];
        if oldSketch
            lblConn.Text = [char(10007) ' Old sketch detected (3 columns). Upload sensor_stream.ino for FSR 2.'];
            lblConn.FontColor = [0.85 0.5 0];
        end
        rec = [xBuf(end-49:end) aBuf(end-49:end) bBuf(end-49:end)];
        sd = std(rec, 0, 1, 'omitnan');
        rng = seenMax - seenMin;
        good = [0.1 0.55 0.2]; bad = [0.8 0.1 0.1]; meh = [0.85 0.5 0]; grey = [0.5 0.5 0.5];
        help = {};

        % flex
        x = nowV(1);
        if x < 15
            setChk(1, bad, sprintf('%s Flex (A1) reads 0 V', char(10007)));
            help{end+1} = 'Flex 0 V: check 5V -> flex leg 1, flex leg 2 -> A1, each leg in its own row.';
        elseif x > 1008
            setChk(1, bad, sprintf('%s Flex (A1) reads 5 V', char(10007)));
            help{end+1} = 'Flex 5 V: the resistor from A1 to GND is missing or not in the A1 row.';
        elseif sd(1) > 8
            setChk(1, bad, sprintf('%s Flex (A1) jumping around (%.2f V)', char(10007), x*VREF/1023));
            help{end+1} = 'Flex noisy: a loose wire. Push the legs and jumpers fully in.';
        elseif rng(1) > 25
            setChk(1, good, sprintf('%s Flex OK (%.2f V) and responds to bending', char(10003), x*VREF/1023));
        else
            setChk(1, meh, sprintf('%s Flex reads %.2f V - now BEND it', char(9679), x*VREF/1023));
        end

        % FSRs
        names = {'FSR 1 (A0)','FSR 2 (A2)'};
        for k = 1:2
            a = nowV(1+k); row = 1 + k;
            if ~cfg.use(k)
                setChk(row, grey, sprintf('%s: not used (tick it in Step 2)', names{k}));
            elseif isnan(a)
                setChk(row, bad, sprintf('%s %s: no data (old sketch)', char(10007), names{k}));
            elseif a > 1008
                setChk(row, bad, sprintf('%s %s reads 5 V', char(10007), names{k}));
                help{end+1} = sprintf('%s 5 V: the 10k resistor to GND is missing.', names{k}); %#ok<AGROW>
            elseif sd(1+k) > 15 && a > 60
                setChk(row, bad, sprintf('%s %s jumping around', char(10007), names{k}));
                help{end+1} = sprintf('%s noisy: pin is floating - check the FSR leg and the 10k to GND.', names{k}); %#ok<AGROW>
            elseif rng(1+k) > 150
                setChk(row, good, sprintf('%s %s OK and responds to pressing', char(10003), names{k}));
            elseif a < 60
                setChk(row, meh, sprintf('%s %s at rest - now PRESS it', char(9679), names{k}));
            else
                setChk(row, meh, sprintf('? %s reads %.2f V with no press?', names{k}, a*VREF/1023));
            end
        end
        if any(cfg.use) && all(rng([1 1+find(cfg.use)]) > [25 150*ones(1,nnz(cfg.use))])
            help{end+1} = 'All sensors respond. Click Next.';
        else
            help{end+1} = ['If an FSR never responds: D7 -> FSR leg 1, FSR leg 2 -> A0 (or A2), ' ...
                '10k from that same row -> GND.'];
        end
        lblChkHelp.Text = strjoin(help, newline);
    end

    function setChk(i, col, txt)
        lblChk(i).Text = txt; lblChk(i).FontColor = col;
    end

% ======================= capture helper ===================

    function startCapture(cb, msgLabel)
        if isempty(sp)
            uialert(fig,'Not connected. Go back to Step 1.','Not connected'); return;
        end
        capVals = zeros(0,3); capT0 = NaN; capCallback = cb; capTic = tic; capMsgLabel = msgLabel;
        capturing = true;
        setBusy(true);
        msgLabel.FontColor = [0 0 0];
        msgLabel.Text = 'Capturing... hold still.';
    end

    function setBusy(isBusy)
        st = ~isBusy;
        btnZero.Enable = st; btnFcal.Enable = st; btnBcal.Enable = st;
        btnFcalDel.Enable = st; btnBcalDel.Enable = st;
        btnBack.Enable = st && step > 1; btnNext.Enable = st;
    end

% ======================= step 2 / 3 =======================

    function onCfg(~,~)
        cfg.Rflex = efRflex.Value * 1000;
        cfg.Rfsr  = efRfsr.Value * 1000;
        cfg.use   = [cbF1.Value cbF2.Value];
        cfg.notes = efNotes.Value;
        fitFcal(1); fitFcal(2); fitBcal();
    end

    function onZero(~,~)
        startCapture(@zeroDone, lblZero);
    end

    function zeroDone(vals)
        m = mean(vals, 1, 'omitnan'); s = std(vals, 0, 1, 'omitnan');
        m(isnan(m)) = 0;
        warn = {};
        if m(1) < 15 || m(1) > 1008
            warn{end+1} = sprintf('Flex reads %.2f V - check its wiring (Step 1).', m(1)*VREF/1023);
        end
        for k = 1:2
            if cfg.use(k) && m(1+k) > 60
                warn{end+1} = sprintf('FSR %d is not at rest (%.2f V). Hands off it?', k, m(1+k)*VREF/1023); %#ok<AGROW>
            end
        end
        if ~isempty(warn)
            sel = uiconfirm(fig, strjoin(warn, newline), 'Zero looks wrong', ...
                'Options', {'Zero again','Use it anyway'}, 'DefaultOption', 1, 'Icon', 'warning');
            if strcmp(sel, 'Zero again'), lblZero.Text = 'Not zeroed - try again.'; updateNav(); return; end
        end
        zr.done = true; zr.flexADC = m(1); zr.fsrADC = m(2:3); zr.sd = s;
        lblZero.FontColor = [0.1 0.55 0.2];
        lblZero.Text = sprintf(['%s Zeroed.\n\nFlex: %.0f counts = %.1f k%s at the start position (noise %.2f counts)\n' ...
            'FSR 1: %.1f counts   FSR 2: %.1f counts\n\nBend now reads 0 %% here and goes up as you squeeze. ' ...
            'If it goes NEGATIVE when you squeeze, the flex sensor is bending the wrong way - flip it ' ...
            '(printed side outside).\n\nClick Next.'], char(10003), m(1), flexR(m(1))/1000, char(937), s(1), m(2), m(3));
        fitFcal(1); fitFcal(2); fitBcal();
        updateNav();
    end

% ======================= step 4: FSR weights ===============

    function onFcalCap(~,~)
        if ~zr.done, uialert(fig,'Zero the sensors first (Step 3).','Not zeroed'); return; end
        startCapture(@fcalDone, lblFcal);
    end

    function fcalDone(vals)
        k = find(strcmp(ddFsr.Items, ddFsr.Value));
        adc = mean(vals(:,1+k), 'omitnan'); sd = std(vals(:,1+k), 'omitnan');
        g = gNet(k, adc);
        if g < 1
            lblFcal.FontColor = [0.8 0.1 0.1];
            lblFcal.Text = sprintf(['%s FSR %d barely responds (%.1f %sS). Weight too light, not on the active ' ...
                'area, or wrong FSR selected? Not saved.'], char(10007), k, g, char(181));
            return;
        end
        fcal(k).grams(end+1,1) = efGrams.Value;
        fcal(k).adc(end+1,1) = adc;
        fitFcal(k);
        lblFcal.FontColor = [0.1 0.55 0.2];
        lblFcal.Text = sprintf('%s FSR %d: %g g -> %.1f %sS (noise %.1f counts). Add another weight.', ...
            char(10003), k, efGrams.Value, g, char(181), sd);
        refreshFcal();
    end

    function fitFcal(k)
        fcal(k).ok = false; fcal(k).a = NaN; fcal(k).b = NaN;
        if isempty(fcal(k).grams) || ~zr.done, return; end
        g = gNet(k, fcal(k).adc); N = fcal(k).grams * 9.80665 / 1000;
        ok = g > 0.5 & N > 0;
        if nnz(ok) == 1
            fcal(k).b = 1; fcal(k).a = N(ok) / g(ok);
        elseif nnz(ok) >= 2
            p = polyfit(log(g(ok)), log(N(ok)), 1);
            fcal(k).b = p(1); fcal(k).a = exp(p(2));
        else
            return;
        end
        fcal(k).ok = true;
    end

    function refreshFcal()
        rows = {}; fcalRowMap = zeros(0,2);
        for k = 1:2
            for j = 1:numel(fcal(k).grams)
                g = gNet(k, fcal(k).adc(j)); N = fcal(k).grams(j) * 9.80665e-3;
                if fcal(k).ok, Nfit = fcal(k).a * g ^ fcal(k).b; else, Nfit = NaN; end
                rows(end+1,:) = {k, fcal(k).grams(j), round(g,1), round(N,3), round(Nfit,3), ...
                    round((Nfit-N)/N*100,1)}; %#ok<AGROW>
                fcalRowMap(end+1,:) = [k j]; %#ok<AGROW>
            end
        end
        if isempty(rows)
            tblFcal.Data = table();
        else
            tblFcal.Data = cell2table(rows, 'VariableNames', {'FSR','grams',[char(181) 'S'],'N','fit_N','err_pct'});
        end
        msg = {};
        for k = 1:2
            if fcal(k).ok
                msg{end+1} = sprintf('FSR %d: F = %.4g * G^%.2f  (%d pts)', k, fcal(k).a, fcal(k).b, numel(fcal(k).grams)); %#ok<AGROW>
            elseif cfg.use(k)
                msg{end+1} = sprintf('FSR %d: not calibrated', k); %#ok<AGROW>
            end
        end
        if ~isempty(msg) && isempty(lblFcal.Text), lblFcal.Text = strjoin(msg, '   |   '); end
        if useN(), unitMsg = 'Force will be shown in newtons.';
        else, unitMsg = sprintf('Force stays in %sS until every FSR in use is calibrated.', char(181)); end
        tblFcal.Tooltip = [strjoin(msg, newline) newline unitMsg];
        if step == 4, refreshXY(); end
    end

    function onFcalDel(~,~)
        r = tblFcal.Selection;
        if isempty(r), uialert(fig,'Click a row in the table first.','Nothing selected'); return; end
        rr = fcalRowMap(r(1),:);
        fcal(rr(1)).grams(rr(2)) = []; fcal(rr(1)).adc(rr(2)) = [];
        fitFcal(rr(1)); lblFcal.Text = ''; refreshFcal();
    end

    function onFcalClear(~,~)
        if strcmp(uiconfirm(fig,'Delete all weight points for both FSRs?','Clear','Options',{'Delete','Cancel'}),'Delete')
            for k = 1:2, fcal(k).grams = zeros(0,1); fcal(k).adc = zeros(0,1); fitFcal(k); end
            lblFcal.Text = ''; refreshFcal();
        end
    end

% ======================= step 5: bend calibration ==========

    function setfield_handle(v)
        bcal.handleRest = v;
    end

    function onBOrder()
        fitBcal(); refreshBcal();
    end

    function onBcalCap(~,~)
        if ~zr.done, uialert(fig,'Zero the sensors first (Step 3), with the jaws closed.','Not zeroed'); return; end
        startCapture(@bcalDone, lblBcal);
    end

    function bcalDone(vals)
        adc = mean(vals(:,1)); sd = std(vals(:,1));
        if sd > 6
            lblBcal.FontColor = [0.85 0.5 0];
            lblBcal.Text = sprintf('Moved during capture (noise %.1f counts). Hold still and capture again. Not saved.', sd);
            return;
        end
        gap = efRef.Value;
        if any(abs(bcal.ref - gap) < 1e-9)
            sel = uiconfirm(fig, sprintf('You already captured %.2f mm. Keep both points (averaged by the fit)?', gap), ...
                'Repeat gap', 'Options', {'Keep both','Discard new'}, 'DefaultOption', 1);
            if strcmp(sel, 'Discard new'), lblBcal.Text = 'Discarded.'; return; end
        end
        bcal.ref(end+1,1) = gap; bcal.adc(end+1,1) = adc;
        fitBcal();
        warnTxt = bendOrderWarning();
        if isempty(warnTxt)
            lblBcal.FontColor = [0.1 0.55 0.2];
            lblBcal.Text = sprintf('%s %.2f mm -> flex %.2f k%s (bend %+.1f %%).', char(10003), ...
                gap, flexR(adc)/1000, char(937), bendPct(adc));
        else
            lblBcal.FontColor = [0.85 0.5 0];
            lblBcal.Text = sprintf('%.2f mm -> flex %.2f k%s.  %s', gap, flexR(adc)/1000, char(937), warnTxt);
        end
        efRef.Value = gap + efStepMM.Value;
        lblBcal.Text = sprintf('%s\nNext: squeeze until the jaws are at %.2f mm.', lblBcal.Text, efRef.Value);
        refreshBcal();
    end

    function w = bendOrderWarning()
        % a wider jaw gap should always mean more bend (higher flex resistance)
        w = '';
        if numel(bcal.ref) < 2, return; end
        [g, ix] = sort(bcal.ref); r = flexR(bcal.adc(ix));
        bad = find(diff(g) > 0 & diff(r) <= 0, 1);
        if ~isempty(bad)
            w = sprintf(['Warning: %.2f mm reads no more bend than %.2f mm. The clip may have moved back, ' ...
                'or the gap is below what the flex sensor can resolve. Re-do or delete one of them.'], g(bad+1), g(bad));
        end
    end

    function fitBcal()
        bcal.ok = false; bcal.p = [];
        n = numel(bcal.ref);
        if n < 2 || ~zr.done, return; end
        order = min(find(strcmp(ddBOrder.Items, ddBOrder.Value)), n - 1);
        bcal.order = order;
        pct = bendPct(bcal.adc);
        if numel(unique(round(pct,2))) < 2, return; end
        ws = warning('off', 'MATLAB:polyfit:RepeatedPointsOrRescale');
        bcal.p = polyfit(pct, bcal.ref, order);
        warning(ws);
        bcal.ok = true;
    end

    function refreshBcal()
        n = numel(bcal.ref);
        if n == 0
            tblBcal.Data = table();
        else
            pct = bendPct(bcal.adc);
            if bcal.ok, fitv = polyval(bcal.p, pct); else, fitv = nan(n,1); end
            tblBcal.Data = table(bcal.ref, round(flexR(bcal.adc)/1000,3), round(pct,2), round(fitv,2), ...
                round(fitv - bcal.ref,2), 'VariableNames', {'jaw_mm','flex_kOhm','bend_pct','fit_mm','error_mm'});
            if bcal.ok && n >= 3
                e = fitv - bcal.ref;
                lblFlexLive.Tooltip = sprintf('fit RMS error %.2f mm, worst %.2f mm', sqrt(mean(e.^2)), max(abs(e)));
            end
        end
        if step == 5, refreshXY(); end
    end

    function onBcalExport(~,~)
        if isempty(bcal.ref), uialert(fig,'No points yet.','Nothing to export'); return; end
        [f, p] = uiputfile('*.csv','Export flex calibration', ['flex_cal_' char(datetime('now','Format','yyyyMMdd_HHmm')) '.csv']);
        figure(fig);
        if isequal(f,0), return; end
        T = tblBcal.Data;
        T.flex_adc = bcal.adc;
        T.handle_rest_mm = repmat(bcal.handleRest, height(T), 1);
        writetable(T, fullfile(p,f));
        lblBcal.Text = sprintf('%s Saved %s', char(10003), fullfile(p,f));
    end

    function onBcalDel(~,~)
        r = tblBcal.Selection;
        if isempty(r), uialert(fig,'Click a row in the table first.','Nothing selected'); return; end
        bcal.ref(r(1)) = []; bcal.adc(r(1)) = [];
        fitBcal(); refreshBcal();
    end

    function onBcalClear(~,~)
        if strcmp(uiconfirm(fig,'Delete all bend calibration points?','Clear','Options',{'Delete','Cancel'}),'Delete')
            bcal.ref = zeros(0,1); bcal.adc = zeros(0,1); fitBcal(); refreshBcal();
        end
    end

% ======================= step 6: trials ====================

    function c = emptyCur()
        c = struct('t',zeros(0,1),'flex',zeros(0,1),'f1',zeros(0,1),'f2',zeros(0,1));
    end

    function handleTrial(ts, x, a, b)
        if recMode == "idle", return; end
        switch recMode
            case "armed"
                if gripG(a, b) > G_ON
                    k = find(~isnan(tBuf) & tBuf >= ts - PRE_S);
                    cur = struct('t',tBuf(k),'flex',xBuf(k),'f1',aBuf(k),'f2',bBuf(k));
                    recMode = "auto"; belowSince = NaN;
                end
            case "auto"
                appendCur(ts, x, a, b);
                if gripG(a, b) < G_OFF
                    if isnan(belowSince), belowSince = ts;
                    elseif ts - belowSince >= OFF_HOLD_S
                        finishTrial(); recMode = "armed";
                    end
                else
                    belowSince = NaN;
                end
            case "manual"
                appendCur(ts, x, a, b);
        end
    end

    function appendCur(ts, x, a, b)
        cur.t(end+1,1) = ts; cur.flex(end+1,1) = x; cur.f1(end+1,1) = a; cur.f2(end+1,1) = b;
    end

    function finishTrial()
        if numel(cur.t) < 5 || cur.t(end) - cur.t(1) < MIN_TRIAL_S
            lastMsg = "Last squeeze was too short - ignored.";
        else
            cur.f2(isnan(cur.f2)) = 0;
            trials(end+1) = cur;
            st = trialStats(numel(trials));
            lastMsg = sprintf("Trial %d saved: peak %.2f %s at bend %.1f %s.", numel(trials), ...
                st(1), forceUnit(), st(2), bendUnit());
            refreshTrials();
        end
        cur = emptyCur();
        updateNav();
    end

    function onAuto(~,~)
        if recMode == "armed" || recMode == "auto"
            stopRecording(); return;
        end
        if ~canRecord(), return; end
        recMode = "armed"; lastMsg = "";
        btnAuto.Text = 'Stop auto-record'; btnManual.Enable = 'off';
        refreshRecLabel();
    end

    function onManual(~,~)
        if recMode == "manual", stopRecording(); return; end
        if ~canRecord(), return; end
        cur = emptyCur(); recMode = "manual"; lastMsg = "";
        btnManual.Text = 'Stop'; btnAuto.Enable = 'off';
        refreshRecLabel();
    end

    function ok = canRecord()
        ok = false;
        if isempty(sp), uialert(fig,'Not connected (Step 1).','Not connected'); return; end
        if ~zr.done, uialert(fig,'Zero the sensors first (Step 3).','Not zeroed'); return; end
        if ~any(cfg.use), uialert(fig,'Tick at least one FSR in Step 2.','No FSR'); return; end
        ok = true;
    end

    function stopRecording()
        if recMode == "auto" || recMode == "manual", finishTrial(); end
        recMode = "idle"; cur = emptyCur();
        btnAuto.Text = 'Auto-record (squeeze & release)'; btnAuto.Enable = 'on';
        btnManual.Text = 'Manual start'; btnManual.Enable = 'on';
        refreshRecLabel();
    end

    function refreshRecLabel()
        n = numel(trials);
        switch recMode
            case "armed",  s = sprintf('%s Armed - SQUEEZE to start trial %d', char(9679), n+1); col = [0.85 0.5 0];
            case "auto",   s = sprintf('%s Recording trial %d... RELEASE fully to finish', char(9679), n+1); col = [0.8 0.1 0.1];
            case "manual", s = sprintf('%s Recording (manual) - click Stop when done', char(9679)); col = [0.8 0.1 0.1];
            otherwise,     s = sprintf('Not recording   (%d trials saved)', n); col = [0.2 0.2 0.2];
        end
        if strlength(lastMsg) > 0, s = s + newline + lastMsg; end
        lblRec.Text = s; lblRec.FontColor = col;
    end

    function st = trialStats(i)
        tr = trials(i);
        f = movmean(gripF(tr.f1, tr.f2), 5); b = movmean(bendVal(tr.flex), 5);
        [pk, ip] = max(f);
        st = [pk, b(ip), max(b), tr.t(end) - tr.t(1)];
    end

    function refreshTrials()
        n = numel(trials);
        if n == 0
            tblTr.Data = table();
        else
            S = zeros(n,4);
            for i = 1:n, S(i,:) = trialStats(i); end
            tblTr.Data = table((1:n)', round(S(:,4),2), round(S(:,1),2), round(S(:,2),1), round(S(:,3),1), ...
                'VariableNames', {'trial','dur_s',['peak_' forceUnit()],['bend_at_peak_' bendUnit()],'max_bend'});
        end
        refreshRecLabel();
        if step == 6, refreshXY(); end
        updateNav();
    end

    function onTrialDel(~,~)
        r = tblTr.Selection;
        if isempty(r), uialert(fig,'Click a trial row first.','Nothing selected'); return; end
        trials(r(1)) = []; lastMsg = sprintf("Trial %d deleted.", r(1));
        refreshTrials();
    end

    function onTrialClear(~,~)
        if strcmp(uiconfirm(fig,'Delete ALL trials?','Clear','Options',{'Delete','Cancel'}),'Delete')
            trials(:) = []; lastMsg = ""; refreshTrials();
        end
    end

    function [B, F] = loadingCurves()
        n = numel(trials); B = cell(1,n); F = cell(1,n);
        for i = 1:n
            tr = trials(i);
            f = movmean(gripF(tr.f1, tr.f2), 5); b = movmean(bendVal(tr.flex), 5);
            [~, ip] = max(f);
            B{i} = b(1:ip); F{i} = f(1:ip);
        end
    end

% ======================= step 7: analysis ==================

    function runAnalysis()
        res = [];
        if numel(trials) < 2
            lblVerdict.Text = 'Record at least 2 trials (Step 6).'; lblVerdict.FontColor = [0.3 0.3 0.3];
            lblDetails.Text = ''; tblRes.Data = table(); return;
        end
        order = find(strcmp(ddOrder.Items, ddOrder.Value));
        [B, F] = loadingCurves();
        res = analyzeCurves(B, F, order, NGRID);
        fu = forceUnit(); bu = bendUnit();

        if isnan(res.medCV)
            lblVerdict.Text = 'Not enough overlap between trials to compare.';
            lblVerdict.FontColor = [0.85 0.5 0];
        elseif res.medCV <= CV_GOOD
            lblVerdict.Text = sprintf('%s Repeatable: force at the same bend varies %.1f%% (median CV)', char(10003), res.medCV);
            lblVerdict.FontColor = [0.1 0.55 0.2];
        elseif res.medCV <= CV_OK
            lblVerdict.Text = sprintf('~ Fairly repeatable: %.1f%% (median CV)', res.medCV);
            lblVerdict.FontColor = [0.85 0.5 0];
        else
            lblVerdict.Text = sprintf('%s Not repeatable yet: %.1f%% (median CV)', char(10007), res.medCV);
            lblVerdict.FontColor = [0.8 0.1 0.1];
        end

        eqTxt = polyString(res.p, 'b');
        d = {sprintf('%d trials.  Compared over bend %.1f to %.1f %s%s.', numel(trials), res.grid(1), res.grid(end), bu, ...
                ternary(res.common, '', ' (trials do not all cover this range)')), ...
             sprintf('Peak force: %.3g +/- %.2g %s  (CV %.1f%%)', res.peakMean, res.peakSD, fu, res.peakCV), ...
             sprintf('Bend at peak: %.3g +/- %.2g %s', res.bpMean, res.bpSD, bu), ...
             sprintf('Fit: F = %s   (b = bend in %s, F in %s)', eqTxt, bu, fu), ...
             sprintf('Fit quality: R^2 = %.3f,  RMSE = %.3g %s', res.R2, res.rmse, fu)};
        if all(cfg.use)
            [dPct, r] = fsrAgreement();
            d{end+1} = sprintf('FSR 1 vs FSR 2: differ by %.1f%% on average, correlation r = %.3f %s', dPct, r, ...
                ternary(dPct <= 15, '(agree)', '(check placement / calibration)'));
        end
        if ~isnan(res.medCV) && res.medCV > CV_GOOD
            d{end+1} = ['To improve: tape sensors so they cannot shift, press the same spot every time, squeeze at ' ...
                'the same speed, re-zero, and delete obvious bad trials in Step 6.'];
        end
        lblDetails.Text = strjoin(d, newline);

        n = numel(trials);
        tblRes.Data = table((1:n)', round(res.peaks(:),3), round(res.bendAtPeak(:),2), round(res.trialRmse(:),3), ...
            round((res.peaks(:) - res.peakMean) / res.peakMean * 100, 1), ...
            'VariableNames', {'trial',['peak_' fu],['bend_at_peak_' bu],['rmse_vs_fit_' fu],'peak_vs_mean_pct'});
        refreshXY();
    end

    function [dPct, r] = fsrAgreement()
        f1 = []; f2 = [];
        for i = 1:numel(trials)
            tr = trials(i);
            m = gripG(tr.f1, tr.f2) > G_ON;
            f1 = [f1; forceK(1, tr.f1(m))]; f2 = [f2; forceK(2, tr.f2(m))]; %#ok<AGROW>
        end
        if numel(f1) < 3, dPct = NaN; r = NaN; return; end
        dPct = mean(abs(f1 - f2)) / mean((f1 + f2) / 2) * 100;
        c = corrcoef(f1, f2); r = c(1,2);
    end

% ======================= XY plot (per step) =================

    function refreshXY()
        cla(axXY); hold(axXY,'on'); legend(axXY,'off');
        curLine = gobjects(1);
        switch step
            case 4
                title(axXY,'FSR weight calibration'); xlabel(axXY,[char(181) 'S (FSR conductance)']); ylabel(axXY,'force (N)');
                for k = 1:2
                    if isempty(fcal(k).grams), continue; end
                    g = gNet(k, fcal(k).adc); N = fcal(k).grams * 9.80665e-3;
                    plot(axXY, g, N, 'o', 'MarkerSize', 8, 'MarkerFaceColor', CLR(k*4-3,:), 'Color', CLR(k*4-3,:), ...
                        'DisplayName', sprintf('FSR %d', k));
                    if fcal(k).ok
                        gg = linspace(0, max(g)*1.1, 100);
                        plot(axXY, gg, fcal(k).a * gg .^ fcal(k).b, '-', 'Color', CLR(k*4-3,:), 'DisplayName', sprintf('FSR %d fit', k));
                    end
                end
                if ~isempty(axXY.Children), legend(axXY,'Location','northwest'); end
            case 5
                title(axXY,'Flex calibration: jaw gap vs flex resistance');
                xlabel(axXY,['flex resistance (k' char(937) ')']); ylabel(axXY,'jaw gap (mm)');
                if ~isempty(bcal.ref) && zr.done
                    pct = bendPct(bcal.adc); r0 = flexR(zr.flexADC) / 1000;
                    plot(axXY, r0*(1+pct/100), bcal.ref, 'o', 'MarkerSize', 8, 'MarkerFaceColor', CLR(2,:), 'Color', CLR(2,:));
                    if bcal.ok
                        pp = linspace(min(pct), max(pct), 100);
                        plot(axXY, r0*(1+pp/100), polyval(bcal.p, pp), '-', 'LineWidth', 1.5, 'Color', CLR(1,:));
                    end
                end
            case {6, 7}
                title(axXY,'Force vs bend (loading part of each trial)');
                xlabel(axXY, ['bend (' bendUnit() ')']); ylabel(axXY, ['force (' forceUnit() ')']);
                [B, F] = loadingCurves();
                if step == 7 && ~isempty(res)
                    ok = ~isnan(res.mu) & ~isnan(res.sd);
                    if nnz(ok) >= 2
                        xg = res.grid(ok); lo = res.mu(ok) - res.sd(ok); hi = res.mu(ok) + res.sd(ok);
                        fill(axXY, [xg; flipud(xg)], [lo; flipud(hi)], [0.6 0.6 0.6], ...
                            'FaceAlpha', 0.3, 'EdgeColor', 'none', 'DisplayName', '+/- 1 SD');
                    end
                end
                for i = 1:numel(B)
                    plot(axXY, B{i}, F{i}, '-', 'LineWidth', 1, 'Color', CLR(mod(i-1,7)+1,:), 'DisplayName', sprintf('trial %d', i));
                end
                if step == 7 && ~isempty(res)
                    plot(axXY, res.grid, res.mu, 'k-', 'LineWidth', 2.2, 'DisplayName', 'mean');
                    xx = linspace(min(vertcat(B{:})), max(vertcat(B{:})), 100);
                    plot(axXY, xx, polyval(res.p, xx), 'r--', 'LineWidth', 1.6, 'DisplayName', 'fit');
                    if numel(B) <= 10, legend(axXY,'Location','northwest'); end
                end
                if step == 6
                    curLine = plot(axXY, nan, nan, 'k-', 'LineWidth', 2.5);
                end
            otherwise
                title(axXY,''); xlabel(axXY,''); ylabel(axXY,'');
        end
    end

% ======================= step 8: save / load / export ======

    function S = sessionStruct()
        S = struct('version',1,'saved',char(datetime('now')),'cfg',cfg,'zero',zr,'fsrCal',fcal, ...
            'bendCal',bcal,'trials',trials,'results',res, 'units', struct('force',forceUnit(),'bend',bendUnit()));
    end

    function onSave(~,~)
        [f, p] = uiputfile('*.mat','Save session', ['bendforce_' char(datetime('now','Format','yyyyMMdd_HHmm')) '.mat']);
        figure(fig);
        if isequal(f,0), return; end
        session = sessionStruct(); %#ok<NASGU>
        save(fullfile(p,f), 'session');
        lblSaved.Text = sprintf('%s Saved %s (%d trials).', char(10003), fullfile(p,f), numel(trials));
    end

    function onLoad(~,~)
        [f, p] = uigetfile('*.mat','Load session');
        figure(fig);
        if isequal(f,0), return; end
        L = load(fullfile(p,f));
        if ~isfield(L,'session'), uialert(fig,'That file is not a Bend-Force Lab session.','Wrong file'); return; end
        S = L.session;
        cfg = S.cfg; zr = S.zero; fcal = S.fsrCal; bcal = S.bendCal; trials = S.trials;
        efRflex.Value = cfg.Rflex/1000; efRfsr.Value = cfg.Rfsr/1000;
        cbF1.Value = cfg.use(1); cbF2.Value = cfg.use(2); efNotes.Value = cfg.notes;
        if ~isfield(bcal,'handleRest'), bcal.handleRest = NaN; end
        efHandle.Value = max(bcal.handleRest, 0);
        fitFcal(1); fitFcal(2); fitBcal();
        lblSaved.Text = sprintf('%s Loaded %s (%d trials). Go Back to Step 7 to see the results.', ...
            char(10003), f, numel(trials));
        updateNav();
    end

    function onExport(~,~)
        if isempty(trials), uialert(fig,'No trials to export.','Nothing to export'); return; end
        [f, p] = uiputfile('*.csv','Export samples', ['bendforce_' char(datetime('now','Format','yyyyMMdd_HHmm')) '.csv']);
        figure(fig);
        if isequal(f,0), return; end
        T = table();
        for i = 1:numel(trials)
            tr = trials(i); n = numel(tr.t);
            Ti = table(repmat(i,n,1), tr.t - tr.t(1), tr.flex, tr.f1, tr.f2, bendVal(tr.flex), ...
                forceK(1, tr.f1), forceK(2, tr.f2), gripF(tr.f1, tr.f2), ...
                'VariableNames', {'trial','t_s','flex_adc','fsr1_adc','fsr2_adc','bend','force1','force2','force_mean'});
            T = [T; Ti]; %#ok<AGROW>
        end
        writetable(T, fullfile(p,f));
        lblSaved.Text = sprintf('%s Exported %d samples to %s\nUnits: bend = %s, force = %s', ...
            char(10003), height(T), fullfile(p,f), bendUnit(), forceUnit());
    end

% ======================= close =============================

    function onClose(~,~)
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        sp = [];
        delete(fig);
    end

    function items = portList()
        pl = serialportlist("available");
        pl = pl(~contains(pl, "Bluetooth") & ~startsWith(pl, "/dev/tty."));
        if isempty(pl), items = {'(none found)'}; else, items = cellstr(pl); end
        usb = find(contains(items, "usbmodem") | contains(items, "usbserial") | contains(items, "wch"), 1);
        if ~isempty(usb), items = items([usb, setdiff(1:numel(items), usb)]); end
    end

    function place(h, row, col)
        h.Layout.Row = row; h.Layout.Column = col;
    end

% ======================= self test ==========================

    function selfTest()
        rng(1);
        zr = struct('done',true,'flexADC',478.8,'fsrADC',[0.4 0.6],'sd',[0.4 0.3 0.3]);
        r0 = flexR(zr.flexADC);
        toFlexADC = @(pct) 1023 * cfg.Rflex ./ (cfg.Rflex + r0 * (1 + pct/100));
        toFsrADC  = @(G) 1023 * G * cfg.Rfsr ./ (1e6 + G * cfg.Rfsr);
        % FSR calibration points: F = 0.02 * G
        for k = 1:2
            grams = [20 50 100 200 500]';
            G = (grams * 9.80665e-3 / 0.02) .^ (1/1.05) * (1 + 0.08*(k-1));
            fcal(k).grams = grams; fcal(k).adc = toFsrADC(G) + 0.5*randn(5,1);
            fitFcal(k);
        end
        bcal.ref = (0:0.5:3)'; bcal.adc = toFlexADC([0 1.4 2.9 4.2 5.8 7.1 8.6]'); bcal.unit = 'mm'; fitBcal();
        for i = 1:6
            t = (0:0.01:2)';
            pct = 45 * sin(pi*t/2) * (1 + 0.04*randn);
            N = max(0.04*pct + 0.0012*pct.^2, 0) * (1 + 0.05*randn);
            G1 = (N / fcal(1).a) .^ (1/fcal(1).b); G2 = (N * 1.05 / fcal(2).a) .^ (1/fcal(2).b);
            trials(i) = struct('t', t, 'flex', toFlexADC(pct) + 0.5*randn(size(t)), ...
                'f1', toFsrADC(G1) + randn(size(t)), 'f2', toFsrADC(G2) + randn(size(t))); %#ok<SETNU>
        end
        for kk = 1:NSTEPS
            goStep(kk); drawnow; pause(0.3);
            exportapp(fig, fullfile(outDir, sprintf('bfl_step%d.png', kk)));
        end
        fprintf('verdict: %s\n', lblVerdict.Text);
        fprintf('%s\n', lblDetails.Text);
        disp(tblRes.Data);
        onClose();
    end
end

% ======================= local functions =======================

function R = analyzeCurves(B, F, order, ng)
%ANALYZECURVES  Repeatability of force-vs-bend loading curves across trials.
n = numel(B);
mins = cellfun(@min, B); maxs = cellfun(@max, B);
lo = max(mins); hi = min(maxs); R.common = hi > lo;
if ~R.common, lo = min(mins); hi = max(maxs); end
if hi - lo < 1e-6, hi = lo + 1; end
grid = linspace(lo, hi, ng)'; dg = grid(2) - grid(1);
edges = [grid - dg/2; grid(end) + dg/2];
M = nan(ng, n);
for i = 1:n
    b = B{i}(:); f = F{i}(:);
    bin = discretize(b, edges);
    ok = ~isnan(bin);
    if nnz(ok) < 2, continue; end
    fm = accumarray(bin(ok), f(ok), [ng 1], @mean, NaN);
    has = ~isnan(fm);
    if nnz(has) >= 2, M(:,i) = interp1(grid(has), fm(has), grid, 'linear', NaN); end
end
R.grid = grid; R.M = M;
R.mu = mean(M, 2, 'omitnan'); R.sd = std(M, 0, 2, 'omitnan');
cnt = sum(~isnan(M), 2);
R.valid = cnt >= 2 & R.mu > 0.1 * max(R.mu);
R.cv = nan(ng,1); R.cv(R.valid) = R.sd(R.valid) ./ R.mu(R.valid) * 100;
if any(R.valid), R.medCV = median(R.cv(R.valid)); else, R.medCV = NaN; end

R.peaks = cellfun(@max, F);
R.bendAtPeak = cellfun(@(b,f) b(find(f == max(f), 1)), B, F);
R.peakMean = mean(R.peaks); R.peakSD = std(R.peaks); R.peakCV = R.peakSD / R.peakMean * 100;
R.bpMean = mean(R.bendAtPeak); R.bpSD = std(R.bendAtPeak);

allB = vertcat(B{:}); allF = vertcat(F{:});
ws = warning('off', 'MATLAB:polyfit:RepeatedPointsOrRescale');
R.p = polyfit(allB, allF, order);
warning(ws);
yhat = polyval(R.p, allB);
R.R2 = 1 - sum((allF - yhat).^2) / sum((allF - mean(allF)).^2);
R.rmse = sqrt(mean((allF - yhat).^2));
R.trialRmse = cellfun(@(b,f) sqrt(mean((f - polyval(R.p, b)).^2)), B, F);
end

function s = polyString(p, var)
n = numel(p) - 1; s = '';
for i = 1:numel(p)
    pw = n - i + 1; c = p(i);
    if i == 1, sgn = ''; if c < 0, sgn = '-'; end
    else, sgn = ' + '; if c < 0, sgn = ' - '; end
    end
    switch pw
        case 0, term = sprintf('%.4g', abs(c));
        case 1, term = sprintf('%.4g*%s', abs(c), var);
        otherwise, term = sprintf('%.4g*%s^%d', abs(c), var, pw);
    end
    s = [s sgn term]; %#ok<AGROW>
end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
