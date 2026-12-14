function GraspApp(mode, outDir)
%GRASPAPP  Simple app for the haptic grasper (Arduino sketch: ../arduino/haptic_range).
%   Teach soft, teach hard, turn haptics on. While grasping: hard = LIGHT stretch, soft = HEAVY stretch.

if nargin < 1, mode = ""; end
if nargin < 2, outDir = tempdir; end
SKETCH = fullfile(fileparts(mfilename('fullpath')), '..', 'arduino', 'haptic_range');
NTEACH = 5;                                  % grasps per object
TOUCH = 0.15; WIN = 250;                     % FSR volts that count as touching; 10 s of data
GREEN = [0.1 0.55 0.2]; RED = [0.8 0.1 0.1]; GREY = [0.45 0.45 0.45];
ORANGE = [0.8 0.5 0]; CS = [0.1 0.6 0.35]; CH = [0.8 0.25 0.2];

sp = []; tmr = []; rx = ""; buf = nan(WIN,11); rawB = nan(WIN,3); lastRx = tic; live = false; sending = false;
fwMode = NaN; href = NaN; sref = NaN; base = "touch";
rec = zeros(0,11); recording = false; what = ""; mid = NaN;  trials = struct('material',{},'data',{}); saved = true;
teachOpen = NaN; fakeLog = strings(0,1);

% ---------------------------------------------------------------- window
fig = uifigure('Name','Grasp Haptics','Position',[60 40 1150 780],'Color','w'); fig.CloseRequestFcn = @onClose;
m = uimenu(fig,'Text','Tools');
uimenu(m,'Text','Save trials...','MenuSelectedFcn',@(~,~) onSave());
uimenu(m,'Text','Load trials...','MenuSelectedFcn',@(~,~) onLoad());
uimenu(m,'Text','Clear trials','MenuSelectedFcn',@(~,~) onClear());
uimenu(m,'Text','Save screenshot...','MenuSelectedFcn',@(~,~) onShot());
uimenu(m,'Text','Test motors','Separator','on','MenuSelectedFcn',@(~,~) onTest());
uimenu(m,'Text','Upload code to Nano','MenuSelectedFcn',@(~,~) onUpload());

G = uigridlayout(fig,[1 2]); G.ColumnWidth = {270,'1x'}; G.BackgroundColor = 'w';
L = uigridlayout(G,[10 1]); L.RowHeight = {46,22,60,60,64,50,50,50,'1x',34}; L.BackgroundColor = 'w'; L.Padding = [0 0 0 0];
btnConn = uibutton(L,'Text','Connect','FontSize',17,'FontWeight','bold','ButtonPushedFcn',@(~,~) onConnect());
lblStat = uilabel(L,'Text','Not connected','FontColor',GREY);
btnT(1) = uibutton(L,'FontSize',17,'ButtonPushedFcn',@(~,~) teach("Soft"));
btnT(2) = uibutton(L,'FontSize',17,'ButtonPushedFcn',@(~,~) teach("Hard"));
btnHap = uibutton(L,'state','Text','Haptics OFF','FontSize',20,'FontWeight','bold','ValueChangedFcn',@(~,~) onHaptics());
gl = uigridlayout(L,[1 2]); gl.ColumnWidth = {110,'1x'}; gl.Padding = [0 0 0 0]; gl.BackgroundColor = 'w';
uilabel(gl,'Text','Light stretch','FontSize',15); slL = uispinner(gl,'Limits',[0 70],'Value',8,'Step',2,'FontSize',16,'ValueDisplayFormat',['%.0f' char(176)],'ValueChangedFcn',@(~,~) sendFeel());
gh = uigridlayout(L,[1 2]); gh.ColumnWidth = {110,'1x'}; gh.Padding = [0 0 0 0]; gh.BackgroundColor = 'w';
uilabel(gh,'Text','Heavy stretch','FontSize',15); slH = uispinner(gh,'Limits',[0 70],'Value',40,'Step',5,'FontSize',16,'ValueDisplayFormat',['%.0f' char(176)],'ValueChangedFcn',@(~,~) sendFeel());
gf = uigridlayout(L,[1 2]); gf.ColumnWidth = {110,'1x'}; gf.Padding = [0 0 0 0]; gf.BackgroundColor = 'w';
uilabel(gf,'Text','Signal filter','FontSize',15);
ddF = uidropdown(gf,'Items',{'Off','Light','Medium','Strong'},'ItemsData',[1 0.6 0.3 0.15],'Value',0.3,'FontSize',15,'ValueChangedFcn',@(~,~) onFilter());
lblMsg = uilabel(L,'Text','','WordWrap','on','FontSize',15,'VerticalAlignment','bottom');
uibutton(L,'Text','Blind test','ButtonPushedFcn',@(~,~) showStudy());

R = uigridlayout(G,[5 1]); R.RowHeight = {80,70,'1.3x','1x','1x'}; R.RowSpacing = 4; R.BackgroundColor = 'w';
lblBig = uilabel(R,'Text','OPEN','FontSize',52,'FontWeight','bold','HorizontalAlignment','center','FontColor',GREY);
gt = uigridlayout(R,[1 5]); gt.Padding = [0 0 0 0]; gt.BackgroundColor = 'w';
nmT = {'FSR 1','FSR 2','Flex','Motor 1','Motor 2'}; colT = [0.16 0.47 0.84; 0.55 0.3 0.75; 0.1 0.6 0.35; 0.85 0.4 0.1; 0.45 0.3 0.15];
for iT = 1:5, tile(iT) = uilabel(gt,'Text',nmT{iT},'FontSize',19,'FontWeight','bold','FontColor',colT(iT,:),'HorizontalAlignment','center'); end %#ok<AGROW>
axS = uiaxes(R); hold(axS,'on'); grid(axS,'on'); ylabel(axS,'Sensors (%)'); ylim(axS,[0 100]); xlim(axS,[-10 0]);
for iT = 1:3, lnR(iT) = plot(axS,nan,nan,'-','LineWidth',0.8,'Color',0.5+0.5*colT(iT,:),'DisplayName',[nmT{iT} ' raw']); end %#ok<AGROW>
for iT = 1:3, lnF(iT) = plot(axS,nan,nan,'-','LineWidth',2.2,'Color',colT(iT,:),'DisplayName',nmT{iT}); end %#ok<AGROW>
legend(axS,[lnF lnR],'Location','eastoutside');
axM = uiaxes(R); hold(axM,'on'); grid(axM,'on'); ylabel(axM,['Motor turn (' char(176) ')']); ylim(axM,[-75 75]); xlim(axM,[-10 0]);
for iT = 1:2, lnS(iT) = plot(axM,nan,nan,'-','LineWidth',2.2,'Color',colT(iT+3,:),'DisplayName',nmT{iT+3}); end %#ok<AGROW>
legend(axM,lnS,'Location','eastoutside');
ax = uiaxes(R); hold(ax,'on'); grid(ax,'on'); ax.FontSize = 13;
lnD = plot(ax, nan, nan, '-', 'LineWidth', 2.5, 'Color', [0 0.4 0.75]);
lnM = yline(ax, 0, '--', 'HEAVY above this line', 'Color', CS, 'LineWidth', 1.8, 'FontSize', 13, 'Visible', 'off');
xlim(ax,[-10 0]); xlabel(ax,'seconds'); ylabel(ax,'Flex change (%)'); ylim(ax,[0 20]);
refreshTrials();
if mode == "selftest", selfTest(); end

% ---------------------------------------------------------------- connection
    function onConnect()
        if ~isempty(sp), disconnect(); return; end
        pl = serialportlist("available"); pl = pl(contains(pl,"cu.usb") | startsWith(pl,"COM"));
        if isempty(pl), uialert(fig,'Plug in the Nano. Close any other app that is using it.','Nano not found'); return; end
        try
            sp = serialport(pl(1),115200); configureTerminator(sp,"LF"); flush(sp);
        catch
            sp = []; uialert(fig,'Another app is using the Nano. Close it and try again.','Nano busy'); return;
        end
        rx = ""; buf(:) = NaN; rawB(:) = NaN; live = false; fwMode = NaN; lastRx = tic;
        tmr = timer('ExecutionMode','fixedSpacing','Period',0.04,'BusyMode','drop','TimerFcn',@(~,~) poll()); start(tmr);
        btnConn.Text = 'Disconnect'; stat(GREY,'Connecting...');
    end

    function disconnect()
        if recording, stopRec(); end
        if ~isempty(sp) && ~isstring(sp), try writeline(sp,"mode off"); writeline(sp,"raw 0"); pause(0.1); catch, end, end
        if ~isempty(tmr) && isvalid(tmr), stop(tmr); delete(tmr); end
        tmr = []; sp = []; live = false; showHap(false); btnConn.Text = 'Connect'; stat(GREY,'Not connected');
    end

    function poll()
        try
            n = sp.NumBytesAvailable;
            if n == 0
                if toc(lastRx) > 4, stat(RED,'No data. Unplug and replug the Nano.'); end
                return;
            end
            lastRx = tic; p = split(rx + string(read(sp,n,"char")), newline); rx = p(end);
            for k = 1:numel(p)-1, handleLine(strtrim(p(k))); end
            refresh();
        catch ME
            stat(RED, "Error: " + ME.message);
        end
    end

    function handleLine(s)
        if startsWith(s,"CFG,")
            v = str2double(split(extractAfter(s,"CFG,"),","));
            if numel(v) ~= 38, stat(RED,'Old code on Nano: Tools > Upload code'); return; end
            fwMode = v(20);
            if sending, return; end
            href = v(31)/10; sref = v(32)/10; its = ["touch","open"]; base = its(v(37)+1);
            if sref - href < 0.5 && sref - href >= 0.1, mid = (href + sref)/2; end   % a saved light/heavy line
            [~,q] = min(abs(ddF.ItemsData - v(24)/100)); ddF.Value = ddF.ItemsData(q);
            slL.Value = v(33); slH.Value = v(34); showHap(fwMode == 3); drawLine();
        elseif ~startsWith(s,"#")
            v = str2double(split(s,","));
            if any(numel(v) == [11 14]) && all(~isnan(v))
                r = nan(1,3); if numel(v) == 14, r = v(12:14)'; v = v(1:11); end
                buf = [buf(2:end,:); v']; rawB = [rawB(2:end,:); r];
                if recording, rec(end+1,:) = v'; end
                if ~live, live = true; stat(GREEN,'Connected'); cmd("raw 1"); cmd("cfg"); end
            end
        end
    end

    function cmd(c)
        if isstring(sp)
            fakeLog(end+1) = c;
            if c == "mode off", fwMode = 4; elseif c == "mode stiff", fwMode = 3; end
        elseif ~isempty(sp), writeline(sp, c); 
        end
    end

    function sendAll(list)
        sending = true;
        try
            for c = list, cmd(c); pause(0.08); end
            pause(0.15);
        catch
            stat(RED,'Lost connection');
        end
        sending = false;
    end

    function ok = ready()
        ok = ~isempty(sp) && live;
        if ~ok, uialert(fig,'Click Connect first.','Not connected'); end
    end

% ---------------------------------------------------------------- record
    function teach(w)
        if recording, if w == what, stopRec(); end, return; end
        if ~ready(), return; end
        showHap(false); sendAll("mode off");
        if fwMode ~= 4, say(RED,'The motors did not turn off. Try again.'); return; end
        what = w; rec = zeros(0,11); recording = true; say(GREY,'Grasp and let go 5 times');
        refreshButtons();
    end

    function stopRec()
        recording = false;
        if height(grasps(struct('material',"x",'data',rec))) < 3
            say(RED,'Need at least 3 grasps. Try again.'); refreshButtons(); return;
        end
        if ~isempty(trials), trials([trials.material] == what) = []; end   % new teaching replaces the old
        trials(end+1) = struct('material',what,'data',rec); saved = false; refreshTrials();
    end

    function checkTeach()                     % stops by itself after NTEACH complete grasps
        n = height(grasps(struct('material',"x",'data',rec)));
        btnT(1 + (what == "Hard")).Text = sprintf('%s: %d of %d', what, min(n,NTEACH), NTEACH);
        if n >= NTEACH && max(rec(end,9:10)) < TOUCH, stopRec(); end
    end

    function refreshButtons()
        nm = ["Soft","Hard"];
        for k = 1:2
            if recording && what == nm(k), btnT(k).BackgroundColor = [1 0.85 0.6]; continue; end
            if any(arrayfun(@(t) t.material == nm(k), trials))
                btnT(k).Text = [char(10003) ' ' char(nm(k)) ' learned']; btnT(k).BackgroundColor = [0.82 0.94 0.85];
            else
                btnT(k).Text = ['Teach ' char(lower(nm(k)))]; btnT(k).BackgroundColor = [0.96 0.96 0.96];
            end
        end
    end

    function T = grasps(tr)                   % one row per grasp: flex resistance change in %
        T = table(strings(0,1),zeros(0,1),zeros(0,1),zeros(0,1),'VariableNames',{'material','open_V','touch','open'});
        rel = @(v) (5-v)./v;
        for k = 1:numel(tr)
            d = tr(k).data; f = max(d(:,9),d(:,10)); x = min(max(d(:,8),0.02),4.98);
            e = diff([0; f >= TOUCH; 0]); a = find(e == 1); b = find(e == -1) - 1;
            fr = x(f < TOUCH); if isempty(fr), xo = x(1); else, xo = median(fr); end
            for j = 1:numel(a)
                if b(j) - a(j) < 5, continue; end
                s = rel(x(a(j):b(j)));
                T(end+1,:) = {tr(k).material, xo, max(abs(s/rel(x(a(j)))-1))*100, max(abs(s/rel(xo)-1))*100}; %#ok<AGROW>
            end
        end
    end

    function P = judge()                      % which measure separates soft from hard best
        T = grasps(trials); S = T(T.material == "Soft",:); H = T(T.material == "Hard",:);
        P = struct('nS',height(S),'nH',height(H),'ok',false,'clean',false,'moved',false,'mid',NaN,'wrong',0,'m',"touch",'h',NaN,'s',NaN,'open',NaN);
        if P.nS < 3 || P.nH < 3, return; end
        best = -Inf;
        for c = ["touch","open"]
            z = (mean(S.(c)) - mean(H.(c))) / max(std(S.(c)) + std(H.(c)), 0.1) + 100*(min(S.(c)) > max(H.(c)));
            if z > best, best = z; P.m = c; P.h = mean(H.(c)); P.s = mean(S.(c)); P.clean = min(S.(c)) > max(H.(c)); end
        end
        P.ok = P.s - P.h >= 0.5; P.mid = (P.s + P.h)/2; P.wrong = nnz(S.(P.m) < P.mid) + nnz(H.(P.m) >= P.mid); P.moved = abs(mean(S.open_V) - mean(H.open_V)) > 0.2; P.open = mean(T.open_V);
    end

    function refreshTrials()
        P = judge(); refreshButtons();
        if P.nS < 3 && P.nH < 3
            if isnan(mid), say(GREY,'Teach soft and hard'); end
        elseif P.nS < 3, say(GREY,'Now teach soft');
        elseif P.nH < 3, say(GREY,'Now teach hard');
        elseif P.moved, say(RED,'The flex sensor moved. Teach both again.'); mid = NaN;
        elseif ~P.ok, say(RED,'Soft did not move more than hard. Teach both again.'); mid = NaN;
        else
            mid = P.mid; base = P.m; teachOpen = P.open;
            if P.clean, say(GREEN,'Ready. Turn haptics on.'); else, say(ORANGE,sprintf('Ready, but %d of %d grasps may be mixed up.',P.wrong,P.nS+P.nH)); end
        end
        drawLine();
    end

    function c = feel(), c = [sprintf("hdeg %d",round(slL.Value)), sprintf("sdeg %d",round(slH.Value))]; end
    function sendFeel(), if ready(), sendAll(feel()); end, end

    function onFilter()
        if ~ready(), return; end
        sendAll(sprintf("smooth %.2f",ddF.Value));
        if ~isempty(trials) || ~isnan(mid), say(ORANGE,'Filter changed. Teach soft and hard again.'); end
    end

    function onHaptics()
        if ~ready(), showHap(false); return; end
        if recording, showHap(false); say(RED,'Finish teaching first.'); return; end
        if ~btnHap.Value, sendAll("mode off"); showHap(fwMode == 3); return; end
        if ~setOn(), showHap(false); end
    end

    function showHap(on)
        btnHap.Value = on;
        if on, btnHap.Text = 'Haptics ON'; btnHap.BackgroundColor = [0.6 0.88 0.68]; else, btnHap.Text = 'Haptics OFF'; btnHap.BackgroundColor = [0.96 0.96 0.96]; end
    end

    function ok = setOn()
        ok = false;
        if isnan(mid), say(RED,'Teach soft and hard first.'); return; end
        w = buf(end-11:end,:); w = w(~isnan(w(:,1)),:);
        if isempty(w) || any(max(w(:,9),w(:,10)) >= TOUCH), say(RED,'Open the jaws and let go first.'); return; end
        xo = median(w(:,8));
        % the Nano ramps hard->soft between href and sref: a narrow ramp at mid = two levels
        sendAll(["auto","need any",sprintf("touch %.2f",TOUCH),sprintf("fopen %.3f",xo),sprintf("href %.1f",max(0,mid-0.15)), ...
            sprintf("sref %.1f",max(0,mid-0.15)+0.3),"base " + base,"slew 250",feel(),"mode stiff"]);
        if fwMode ~= 3, say(RED,'The motors did not turn on. Try again.'); return; end
        ok = true; showHap(true); say(GREEN,''); drawLine();
        if ~isnan(teachOpen) && abs(xo - teachOpen) > 0.2, say(ORANGE,'The flex sensor moved since teaching. Teach again.'); end
    end

    function onTest()
        if ~ready() || recording, return; end
        for d = [slL.Value slH.Value], sendAll(sprintf("t0p%03d",90+round(d))); pause(0.8); sendAll("t0p090"); pause(0.8); end
        sendAll("auto");
    end

% ---------------------------------------------------------------- screen
    function drawLine()
        lnM.Visible = ~isnan(mid); if ~isnan(mid), lnM.Value = mid; ylim(ax,[0 max(10,3*mid)]); end
    end

    function refresh()
        v = buf(end,:); if isnan(v(1)), return; end
        k = ~isnan(buf(:,1)); set(lnD,'XData',(buf(k,1)-v(1))/1000,'YData',buf(k,11));
        t = (buf(k,1)-v(1))/1000; col = [9 10 8]; rc = [2 3 1]; pr = NaN(1,3);   % FSR 1, FSR 2, flex
        for q = 1:3
            set(lnF(q),'XData',t,'YData',buf(k,col(q))*20); set(lnR(q),'XData',t,'YData',rawB(k,rc(q))*20);
            pr(q) = rawB(end,rc(q))*20; tx = sprintf('%s\n%.0f%%',nmT{q},v(col(q))*20);
            if ~isnan(pr(q)), tx = sprintf('%s  (raw %.0f%%)',tx,pr(q)); end
            tile(q).Text = tx;
        end
        for q = 1:2
            g = (3-2*q)*(buf(k,7)-90); set(lnS(q),'XData',t,'YData',g); tile(q+3).Text = sprintf('%s\n%+.0f%s',nmT{q+3},g(end),char(176));
        end
        d = abs(v(7)-90);
        if max(v(9),v(10)) < TOUCH, t = 'OPEN'; c = GREY;
        elseif fwMode ~= 3, t = 'TOUCHING'; c = [0 0 0];
        elseif v(11) >= mid, t = 'HEAVY'; c = CS;
        else, t = 'LIGHT'; c = CH;
        end
        lblBig.Text = sprintf('%s   %d%s', t, d, char(176)); lblBig.FontColor = c;
        if recording, checkTeach(); end
    end

    function stat(c,t), lblStat.Text = t; lblStat.FontColor = c; end
    function say(c,t), lblMsg.Text = t; lblMsg.FontColor = c; end

% ---------------------------------------------------------------- files
    function onSave()
        if isempty(trials), uialert(fig,'Nothing recorded yet.','No trials'); return; end
        [f,p] = uiputfile('*_raw.csv','Save trials',['trials_' char(datetime('now','Format','MMdd_HHmm')) '_raw.csv']); figure(fig);
        if isequal(f,0), return; end
        T = table();
        for k = 1:numel(trials)
            d = trials(k).data; n = size(d,1);
            T = [T; table(repmat(k,n,1),repmat(trials(k).material,n,1),(d(:,1)-d(1,1))/1000,d(:,8),d(:,9),d(:,10),d(:,7),d(:,6)>0, ...
                'VariableNames',{'trial','material','time_s','flex_V','fsr1_V','fsr2_V','servo_deg','motor_on'})]; %#ok<AGROW>
        end
        writetable(T,fullfile(p,f)); saved = true; say(GREEN,['Saved ' f]);
    end

    function onShot()
        [f,p] = uiputfile('*.png','Save screenshot','virtual_environment.png'); figure(fig);
        if ~isequal(f,0), exportapp(fig,fullfile(p,f)); say(GREEN,['Saved ' f]); end
    end

    function onLoad()
        [f,p] = uigetfile('*_raw.csv','Load trials'); figure(fig); if ~isequal(f,0), loadFile(fullfile(p,f)); end
    end

    function loadFile(fp)
        T = readtable(fp,'TextType','string');
        if ~all(ismember({'trial','material','time_s','flex_V','fsr1_V','fsr2_V'},T.Properties.VariableNames))
            uialert(fig,'Choose the file that ends in _raw.csv.','Wrong file'); return;
        end
        trials = struct('material',{},'data',{});
        for k = unique(T.trial)'
            r = T(T.trial == k,:); d = zeros(height(r),11); d(:,[1 8 9 10]) = [r.time_s*1000, r.flex_V, r.fsr1_V, r.fsr2_V]; d(:,7) = r.servo_deg;
            trials(end+1) = struct('material',r.material(1),'data',d); %#ok<AGROW>
        end
        saved = true; refreshTrials();
    end

    function onClear()
        if strcmp(uiconfirm(fig,'Delete all recorded trials?','Clear','Options',{'Delete','Cancel'},'CancelOption',2),'Delete')
            trials = struct('material',{},'data',{}); saved = true; mid = NaN; refreshTrials();
        end
    end

    function onUpload()
        c = fullfile(getenv('HOME'),'.local','bin','arduino-cli');
        pl = serialportlist("all"); pl = pl(contains(pl,"cu.usb"));
        if ~isfile(c) || isempty(pl), uialert(fig,'Plug in the Nano first.','Cannot upload'); return; end
        if ~isempty(sp), disconnect(); pause(0.5); end
        stat(GREY,'Uploading, about 20 s...'); drawnow;
        [e,o] = system(sprintf('"%s" compile --upload -b arduino:megaavr:nona4809 -p %s "%s" 2>&1',c,pl(1),SKETCH));
        if e == 0, stat(GREEN,'Uploaded'); pause(1); onConnect(); else, stat(RED,'Upload failed'); uialert(fig,o,'Upload failed'); end
    end

    function onClose(~,~)
        if ~saved && ~strcmp(uiconfirm(fig,'Close without saving your trials?','Not saved','Options',{'Close','Cancel'},'CancelOption',2),'Close'), return; end
        disconnect(); delete(fig);
    end

% ---------------------------------------------------------------- blind test
    function K = showStudy()
        K = [];
        if ~ready(), return; end
        if recording || isnan(mid), say(RED,'Teach soft and hard first.'); return; end
        D = table(strings(0,1),zeros(0,1),strings(0,1),zeros(0,1),strings(0,1),strings(0,1),zeros(0,1),zeros(0,1),zeros(0,1),zeros(0,1), ...
            'VariableNames',{'participant','block','haptics','trial','object','answer','correct','time_s','peak_flex_pct','max_stretch_deg'});
        ord = strings(0,1); cond = strings(0,1); blk = 0; tr = 0; t0 = []; t0ms = 0; going = false; kept = true;
        sf = uifigure('Name','Blind test','Position',[200 140 560 460],'Color','w'); sf.CloseRequestFcn = @(~,~) closeIt();
        s = uigridlayout(sf,[6 3]); s.RowHeight = {34,50,30,'1x',60,60}; s.BackgroundColor = 'w';
        eID = uieditfield(s,'Value','P01','FontSize',15); dO = uidropdown(s,'Items',{'Off first','On first'},'FontSize',15);
        dN = uidropdown(s,'Items',{'5 of each','10 of each'},'FontSize',15);
        bStart = uibutton(s,'Text','Start','FontSize',17,'FontWeight','bold','ButtonPushedFcn',@(~,~) go1()); bStart.Layout.Column = [1 3];
        lP = uilabel(s,'Text','Keep this screen hidden','FontSize',15,'HorizontalAlignment','center'); lP.Layout.Column = [1 3];
        lO = uilabel(s,'Text','','FontSize',44,'FontWeight','bold','HorizontalAlignment','center'); lO.Layout.Column = [1 3];
        bG = uibutton(s,'Text','Begin grasp','FontSize',16,'Enable','off','ButtonPushedFcn',@(~,~) begin()); bG.Layout.Row = 5;
        bG.Layout.Column = 1;
        bS = uibutton(s,'Text','Said soft','FontSize',16,'Enable','off','ButtonPushedFcn',@(~,~) ans1("Soft"));
        bH = uibutton(s,'Text','Said hard','FontSize',16,'Enable','off','ButtonPushedFcn',@(~,~) ans1("Hard"));
        lR = uilabel(s,'Text','','FontSize',16,'FontWeight','bold'); lR.Layout.Row = 6; lR.Layout.Column = [1 2];
        bV = uibutton(s,'Text','Save','FontSize',16,'Enable','off','ButtonPushedFcn',@(~,~) keep()); bV.Layout.Row = 6; bV.Layout.Column = 3;
        K = struct('start',@go1,'begin',@begin,'ans',@ans1,'data',@getD,'obj',@getO,'fig',sf);

        function d = getD(), d = D; end
        function o = getO(), o = ord(tr); end
        function go1()
            if ~kept && ~strcmp(uiconfirm(sf,'Start over? Answers are not saved.','Restart','Options',{'Start over','Cancel'},'CancelOption',2),'Start over'), return; end
            D(:,:) = []; kept = true; lR.Text = ''; blk = 0; cond = ["off","on"]; if strcmp(dO.Value,'On first'), cond = flip(cond); end
            eID.Enable = 'off'; dO.Enable = 'off'; dN.Enable = 'off'; block();
        end
        function block()
            blk = blk + 1; tr = 0; n = sscanf(dN.Value,'%d'); o = repelem(["Soft";"Hard"],n); ord = o(randperm(2*n)); next();
        end
        function next()
            tr = tr + 1;
            if tr > numel(ord), if blk == 2, done(); else, block(); end, return; end
            lP.Text = sprintf('Haptics %s   %d of %d', cond(blk), tr, numel(ord)); lO.Text = upper(ord(tr));
            if ord(tr) == "Soft", lO.FontColor = CS; else, lO.FontColor = CH; end
            going = false; bG.Enable = 'on'; bS.Enable = 'off'; bH.Enable = 'off';
        end
        function begin()
            if cond(blk) == "on"
                if fwMode ~= 3 && ~setOn(), uialert(sf,lblMsg.Text,'Not ready'); return; end
            else
                if fwMode ~= 4, sendAll("mode off"); showHap(false); end
                if fwMode ~= 4, uialert(sf,'The motors did not turn off.','Not ready'); return; end
            end
            t0 = tic; t0ms = buf(end,1); if isnan(t0ms), t0ms = -Inf; end
            going = true; bG.Enable = 'off'; bS.Enable = 'on'; bH.Enable = 'on';
        end
        function ans1(a)
            if ~going, return; end
            going = false; w = buf(buf(:,1) > t0ms,:); pk = [NaN NaN]; if ~isempty(w), pk = [max(w(:,11)) max(abs(w(:,7)-90))]; end
            D(end+1,:) = {string(eID.Value),blk,cond(blk),tr,ord(tr),a,double(a == ord(tr)),round(toc(t0),2),pk(1),pk(2)}; kept = false; bV.Enable = 'on'; next();
        end
        function done()
            bG.Enable = 'off'; bS.Enable = 'off'; bH.Enable = 'off'; lO.Text = 'Done'; lO.FontColor = [0 0 0]; lP.Text = '';
            eID.Enable = 'on'; dO.Enable = 'on'; dN.Enable = 'on'; sendAll("mode off"); showHap(false);
            p = @(c) 100*mean(D.correct(D.haptics == c)); lR.Text = sprintf('Off: %.0f%% right     On: %.0f%% right', p("off"), p("on"));
        end
        function keep()
            [f,p] = uiputfile('*.csv','Save',sprintf('blindtest_%s.csv',eID.Value)); figure(sf);
            if ~isequal(f,0), writetable(D,fullfile(p,f)); kept = true; lP.Text = 'Saved'; end
        end
        function closeIt()
            if ~kept && ~strcmp(uiconfirm(sf,'Close without saving answers?','Not saved','Options',{'Close','Cancel'},'CancelOption',2),'Close'), return; end
            if ~isempty(sp), sendAll("mode off"); showHap(false); end
            delete(sf);
        end
    end

% ---------------------------------------------------------------- self test (no hardware)
    function selfTest()
        rng(4); sp = "TEST"; live = true; ms = 0; nm = ["Hard","Soft"]; dx = [0.02 0.10];
        for k = 1:2
            fwMode = 4; teach(nm(k)); assert(recording);
            for j = 1:7
                for z = [zeros(1,15) sin(linspace(0,pi,40)).^2 zeros(1,10)]
                    ms = ms + 40; handleLine(sprintf('%d,0,0,0,0,0,90,%.3f,%.3f,0,0',ms,1-dx(k)*(1+0.1*randn*(z>0.9))*z,4.5*z));
                    if recording, checkTeach(); end
                end
            end
            assert(~recording,'teaching should stop by itself');
        end
        assert(numel(trials) == 2 && ~isnan(mid)); disp([btnT(1).Text ' / ' btnT(2).Text ' / ' lblMsg.Text]); fprintf('line at %.1f%%\n',mid);
        for i = 1:15, ms = ms + 40; handleLine(sprintf('%d,0,0,0,0,0,90,1.000,0,0,0',ms)); end
        btnHap.Value = true; onHaptics(); assert(fwMode == 3 && btnHap.Value); disp(strjoin(fakeLog(end-11:end),' | '));
        lev = strings(0,1); h = round(max(0,mid-0.15),1); s0 = round(max(0,mid-0.15)+0.3,1);
        for pk = [2.3 15]
            for z = [sin(linspace(0,pi/2,40)) zeros(1,20) sin(linspace(0,pi/2,30))]
                r = pk*z; st = 0; if z > 0.05, st = 8 + min(max((r-h)/(s0-h),0),1)*32; end
                ms = ms + 40; handleLine(sprintf('%d,0,0,0,0,0,%d,2,%.3f,0,%.2f,%.3f,%.3f,0',ms,round(90+st),4.5*z,r,2+0.1*randn,max(0,4.5*z+0.2*randn)));
            end
            refresh(); lev(end+1) = lblBig.Text; %#ok<AGROW>
        end
        disp(lev); assert(startsWith(lev(1),'LIGHT') && startsWith(lev(2),'HEAVY'));
        assert(contains(tile(4).Text,'+40') && contains(tile(5).Text,'-40') && contains(tile(1).Text,'raw')); assert(numel(get(lnR(1),'YData')) > 100);
        drawnow; pause(1); exportapp(fig,fullfile(outDir,'app4.png'));
        assert(~setOn(),'must refuse while touching');
        for i = 1:40, ms = ms + 40; handleLine(sprintf('%d,0,0,0,0,0,90,1.000,0,0,0',ms)); end
        K = showStudy(); K.start(); n = 0;
        while height(K.data()) < 20
            K.begin(); d = K.data(); assert(fwMode == 4 - (height(d) >= 10)); K.ans(K.obj()); n = n+1; assert(n < 25);
        end
        assert(fwMode == 4 && ~btnHap.Value); delete(K.fig);
        loadFile(fullfile(fileparts(mfilename('fullpath')),'trial1_hardvsoft_raw.csv')); disp(lblMsg.Text); assert(isnan(mid));
        disp('SELFTEST OK'); sp = []; delete(fig);
    end
end
