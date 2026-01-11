function pvdf_logger(port, baud)
% PVDF_LOGGER
% Arduino CSV (each line):
%   t_us,raw,angle,state,hp,power
%
% Keys:
%   0 : label none
%   1 : label normal
%   2 : label shear
%   o : send "O" (open)
%   c : send "C" (close)
%   h : send "H" (hold)
%   r : send "R" (reset baseline)
%   ↑ / ↓ : speed +/- 20 (send "S###")
%   q or ESC : quit & save
%
% Usage:
%   serialportlist
%   pvdf_logger("COM5", 230400)

arguments
    port (1,1) string = "COM5"
    baud (1,1) double = 230400
end

% ---------- Display/Stats settings ----------
WIN_SEC = 10;                 % "최근 10초" 기준
STATS_UPDATE_HZ = 5;          % 통계 갱신 빈도(Hz)
SPIKE_RAW_THR = 900;          % raw 스파이크로 간주할 임계값(필요시 조정)

% 색 구분(원하면 여기만 바꾸면 됨)
COLOR_RAW   = [1.00 0.80 0.20];  % 노랑 계열
COLOR_POWER = [0.30 0.80 1.00];  % 하늘색 계열

meta = struct();
meta.datetime = datetime("now");
meta.port = port;
meta.baud = baud;
meta.object_id = input("object_id (e.g., block01): ", "s");
meta.note      = input("note: ", "s");

rootDir = fullfile(pwd, "pvdf_logs");
if ~exist(rootDir, "dir"); mkdir(rootDir); end
sessionId = datestr(now, "yyyymmdd_HHMMSS");
outDir = fullfile(rootDir, sessionId);
mkdir(outDir);

% ---- serial open ----
s = serialport(port, baud, "Timeout", 1);
configureTerminator(s, "CR/LF");
flush(s);

% discard banner lines briefly
t0 = tic;
while toc(t0) < 1.0 && s.NumBytesAvailable > 0
    try
        readline(s);
    catch
        break;
    end
end
flush(s);

% ---- UI ----
fig = figure("Name","PVDF Logger","NumberTitle","off");

% 그래프
ax = axes(fig);
grid(ax, "on");
xlabel(ax, "Time (s)");
title(ax, sprintf("PVDF (최근 %d초)", WIN_SEC));

yyaxis(ax, "left");
hRaw = animatedline(ax, "LineWidth", 1.2);
hRaw.Color = COLOR_RAW;
ylabel(ax, "raw (ADC)");

yyaxis(ax, "right");
hPow = animatedline(ax, "LineWidth", 1.2);
hPow.Color = COLOR_POWER;
ylabel(ax, "power (EMA)");

xlim(ax, [0 WIN_SEC]);

% legend (yyaxis에서도 핸들 전달하면 뜸)
legend(ax, [hRaw hPow], {"raw", "power"}, "Location", "northwest");

% 상태/통계 텍스트
statusText = uicontrol(fig, "Style","text", "Units","normalized", ...
    "Position",[0 0.00 1 0.05], "HorizontalAlignment","left");

statsText = uicontrol(fig, "Style","text", "Units","normalized", ...
    "Position",[0 0.05 1 0.11], "HorizontalAlignment","left");

app.label = uint8(0);
app.stop  = false;
app.speed = 120;
app.lastCmd = "none";
app.startTic = tic;
app.lastStatsUpdate = 0;
setappdata(fig, "app", app);
fig.WindowKeyPressFcn = @onKey;

% ---- buffers ----
% 10min@500Hz 기준(필요시 자동 확장)
cap = 500 * 60 * 10;
t_us  = zeros(cap,1,"uint32");
raw   = zeros(cap,1,"uint16");
angle = zeros(cap,1,"uint16");
state = zeros(cap,1,"uint8");
hp    = zeros(cap,1,"single");
power = zeros(cap,1,"single");
label = zeros(cap,1,"uint8");
k = 0;

% plot decimation
plotDecim = 10; % 500Hz -> 50Hz로만 표시 업데이트(부하 감소)

% 상태 이름
stateNames = ["OPEN","CLOSING","HOLD","REGRIP","OPENING","FAULT"];

while isvalid(fig)
    app = getappdata(fig, "app");
    if app.stop, break; end

    while s.NumBytesAvailable > 0
        line = readline(s);
        [ok, rec] = parseLine(line);
        if ~ok, continue; end

        k = k + 1;
        if k > cap
            newCap = cap + 500 * 60 * 5;
            t_us(end+1:newCap)  = 0;
            raw(end+1:newCap)   = 0;
            angle(end+1:newCap) = 0;
            state(end+1:newCap) = 0;
            hp(end+1:newCap)    = 0;
            power(end+1:newCap) = 0;
            label(end+1:newCap) = 0;
            cap = newCap;
        end

        t_us(k)  = rec.t_us;
        raw(k)   = rec.raw;
        angle(k) = rec.angle;
        state(k) = rec.state;
        hp(k)    = single(rec.hp);
        power(k) = single(rec.power);

        app = getappdata(fig, "app");
        label(k) = app.label;

        if mod(k, plotDecim) == 0
            tsec = double(rec.t_us) / 1e6;

            yyaxis(ax, "left");
            addpoints(hRaw, tsec, double(rec.raw));

            yyaxis(ax, "right");
            addpoints(hPow, tsec, double(rec.power));

            if tsec > WIN_SEC
                xlim(ax, [tsec-WIN_SEC, tsec]);
            end
        end
    end

    % 상태 표시(항상)
    app = getappdata(fig, "app");
    statusText.String = sprintf( ...
        "Label=%d(0 none,1 normal,2 shear) | Speed=%d | LastCmd=%s | Samples=%d | Time=%.1fs", ...
        app.label, app.speed, app.lastCmd, k, toc(app.startTic));

    % 통계 표시(초당 STATS_UPDATE_HZ번만 갱신)
    nowT = toc(app.startTic);
    if nowT - app.lastStatsUpdate >= (1/STATS_UPDATE_HZ) && k > 10
        app.lastStatsUpdate = nowT;
        setappdata(fig, "app", app);

        tNow = double(t_us(k)) / 1e6;
        tAll = double(t_us(1:k)) / 1e6;

        idx0 = find(tAll >= (tNow - WIN_SEC), 1, "first");
        if isempty(idx0), idx0 = 1; end

        w_raw   = double(raw(idx0:k));
        w_hp    = double(hp(idx0:k));
        w_power = double(power(idx0:k));
        w_state = double(state(idx0:k));
        w_label = double(label(idx0:k));

        % 기본 통계
        raw_mean = mean(w_raw);
        raw_std  = std(w_raw);
        raw_min  = min(w_raw);
        raw_max  = max(w_raw);
        raw_p2p  = raw_max - raw_min;

        pow_mean = mean(w_power);
        pow_std  = std(w_power);
        pow_max  = max(w_power);

        hp_rms   = sqrt(mean(w_hp.^2));

        % 스파이크 레이트(최근 WIN_SEC 내에서 raw>thr 카운트)
        spikeCount = sum(w_raw >= SPIKE_RAW_THR);
        spikeRate  = spikeCount / WIN_SEC;

        % 라벨 카운트(최근 WIN_SEC)
        cnt_none  = sum(w_label == 0);
        cnt_norm  = sum(w_label == 1);
        cnt_shear = sum(w_label == 2);

        % 상태 비율(최근 WIN_SEC)
        stFrac = zeros(1,6);
        for si = 0:5
            stFrac(si+1) = sum(w_state == si) / numel(w_state);
        end
        [~, stMaxIdx] = max(stFrac);
        dominantState = stateNames(stMaxIdx);

        dominantStateChar = char(dominantState);

fmt = [ ...
    'Recent %ds Stats | raw: mean=%.1f std=%.1f min=%.0f max=%.0f p2p=%.0f | hp_rms=%.2f | power: mean=%.2f std=%.2f max=%.2f\n' ...
    'Spike(raw>=%.0f): %d (%.2f /s) | Labels(none/normal/shear): %d/%d/%d | State dominant: %s (OPEN %.0f%%, CLOSING %.0f%%, HOLD %.0f%%, REGRIP %.0f%%, OPENING %.0f%%, FAULT %.0f%%)' ...
];

statsText.String = sprintf(fmt, ...
    WIN_SEC, raw_mean, raw_std, raw_min, raw_max, raw_p2p, hp_rms, pow_mean, pow_std, pow_max, ...
    SPIKE_RAW_THR, spikeCount, spikeRate, cnt_none, cnt_norm, cnt_shear, dominantStateChar, ...
    100*stFrac(1), 100*stFrac(2), 100*stFrac(3), 100*stFrac(4), 100*stFrac(5), 100*stFrac(6));

    end

    drawnow limitrate;
end

% ---- save (ROBUST) ----

% 각 벡터 길이 확인 후, 공통 최소 길이로 맞춤
lens = [ ...
    numel(t_us), numel(raw), numel(angle), numel(state), ...
    numel(hp), numel(power), numel(label) ...
];
n = min([k, lens]);  % k와 실제 벡터 길이 중 최소값

if n < 1
    % 빈 테이블도 저장되도록(헤더만)
    meta.fs_est = NaN;

    data = table('Size',[0 8], ...
        'VariableTypes', {'double','double','double','double','double','double','double','double'}, ...
        'VariableNames', {'t_s','t_us','raw','angle','state','hp','power','label'});

else
    % 모두 같은 길이로 자르고 컬럼 벡터로 강제
    t_us  = t_us(1:n);   t_us  = t_us(:);
    raw   = raw(1:n);    raw   = raw(:);
    angle = angle(1:n);  angle = angle(:);
    state = state(1:n);  state = state(:);
    hp    = hp(1:n);     hp    = hp(:);
    power = power(1:n);  power = power(:);
    label = label(1:n);  label = label(:);

    t_s = double(t_us) / 1e6;
    t_s = t_s(:);

    if n > 2
        meta.fs_est = 1 / median(diff(t_s));
    else
        meta.fs_est = NaN;
    end

    % table VariableNames는 구버전 호환 위해 'VariableNames' 사용
    data = table( ...
        t_s, double(t_us), double(raw), double(angle), double(state), ...
        double(hp), double(power), double(label), ...
        'VariableNames', {'t_s','t_us','raw','angle','state','hp','power','label'} ...
    );
end

save(fullfile(outDir,"session.mat"), "data", "meta");
writetable(data, fullfile(outDir,"session.csv"));

disp("Saved:");
disp(outDir);




clear s;

% ---------- nested ----------
    function onKey(~, event)
        app = getappdata(fig, "app");
        key = event.Key;

        switch key
            case {"0","n"}
                app.label = uint8(0);
            case "1"
                app.label = uint8(1);
            case "2"
                app.label = uint8(2);

            case "o"
                writeline(s,"O"); app.lastCmd="O";
            case "c"
                writeline(s,"C"); app.lastCmd="C";
            case "h"
                writeline(s,"H"); app.lastCmd="H";
            case "r"
                writeline(s,"R"); app.lastCmd="R";

            case "uparrow"
                app.speed = min(app.speed + 20, 360);
                writeline(s, "S" + string(app.speed));
                app.lastCmd = "S" + string(app.speed);

            case "downarrow"
                app.speed = max(app.speed - 20, 10);
                writeline(s, "S" + string(app.speed));
                app.lastCmd = "S" + string(app.speed);

            case {"q","escape"}
                app.stop = true;
        end

        setappdata(fig, "app", app);
    end

    function [ok, rec] = parseLine(line)
        ok = false;
        rec = struct("t_us",uint32(0), "raw",uint16(0), "angle",uint16(0), ...
                     "state",uint8(0), "hp",0.0, "power",0.0);

        line = strtrim(string(line));
        if line == "" || startsWith(line,"READY") || startsWith(line,"FORMAT") || startsWith(line,"CMD")
            return;
        end

        parts = split(line, ",");
        if numel(parts) < 6
            return;
        end

        vals = str2double(parts(1:6));
        if any(isnan(vals))
            return;
        end

        rec.t_us  = uint32(vals(1));
        rec.raw   = uint16(vals(2));
        rec.angle = uint16(vals(3));
        rec.state = uint8(vals(4));
        rec.hp    = vals(5);
        rec.power = vals(6);
        ok = true;
    end
end
