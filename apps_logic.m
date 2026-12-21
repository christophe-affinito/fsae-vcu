function [pedal_out, fault, dbg_pedal, dbg_status] = apps_logic(v1, v2)
%#codegen
% APPS plausibility logic (FSAE 2027 T.4.2), called once per model step.
% Inputs : v1, v2 = volts on the two APPS channels (single)
% Outputs: pedal_out  = pedal travel 0..100 %, forced to 0 while fault is set
%          fault      = true when motor power must be stopped
%          dbg_pedal  = pedal_out / 10   (CAN factor 0.1 -> 1 count = 1 %)
%          dbg_status = status bits * 0.1 (CAN factor 0.1 -> byte = bit mask)
%                       bit0 ch1 out of window, bit1 ch2 out of window,
%                       bit2 mismatch > MISMATCH_PCT, bit3 implausible now,
%                       bit4 fault latched

% ===================== CALIBRATION: PLACEHOLDERS, EDIT HERE ================
V1_0    = single(1.00);  % ch1 volts at   0 % pedal
V1_100  = single(3.00);  % ch1 volts at 100 % pedal
V2_0    = single(1.50);  % ch2 volts at   0 % pedal
V2_100  = single(3.50);  % ch2 volts at 100 % pedal
V_LO    = single(0.50);  % valid window low  (T.4.2.10 example: below 0.5 V = failed)
V_HI    = single(4.50);  % valid window high (T.4.2.10 example: above 4.5 V = failed)
MISMATCH_PCT    = single(10.0); % T.4.2.4: deviation of more than 10 % pedal travel
T_FAULT_MS      = 50;    % PLACEHOLDER, must be well under 100 ms (T.4.2.5), chosen in Task 4
T_CLEAR_MS      = 100;   % implausibility must be absent this long before reset
PEDAL_RESET_PCT = single(5.0);  % pedal must be at or below this to reset
TS_MS           = __TS_MS__;    % model step in ms, filled in by add_apps_logic.m
% ===========================================================================

persistent fault_cnt clear_cnt latched
if isempty(fault_cnt)
    fault_cnt = uint16(0);
    clear_cnt = uint16(0);
    latched   = true;   % start in fault: zero torque until a plausible reading is seen
end

N_FAULT = uint16(ceil(T_FAULT_MS / TS_MS));
N_CLEAR = uint16(ceil(T_CLEAR_MS / TS_MS));

% range / wiring check (open input reads about 0 V, short to 5 V reads above V_HI)
range1 = (v1 < V_LO) || (v1 > V_HI);
range2 = (v2 < V_LO) || (v2 > V_HI);

% 0..100 % conversion per channel (not clamped, so errors stay visible)
pct1 = (v1 - V1_0) * (single(100) / (V1_100 - V1_0));
pct2 = (v2 - V2_0) * (single(100) / (V2_100 - V2_0));

mismatch = abs(pct1 - pct2) > MISMATCH_PCT;
implaus  = range1 || range2 || mismatch;

% pedal value used for torque: clamp each channel, take the lower one
c1 = min(max(pct1, single(0)), single(100));
c2 = min(max(pct2, single(0)), single(100));
pedal = min(c1, c2);

% 100 ms style timer: counts consecutive implausible steps, resets when it clears
if implaus
    if fault_cnt < N_FAULT
        fault_cnt = fault_cnt + uint16(1);
    end
    clear_cnt = uint16(0);
else
    fault_cnt = uint16(0);
    if clear_cnt < N_CLEAR
        clear_cnt = clear_cnt + uint16(1);
    end
end

if fault_cnt >= N_FAULT
    latched = true;
elseif latched && ~implaus && clear_cnt >= N_CLEAR && pedal <= PEDAL_RESET_PCT
    latched = false;
end

fault = latched;
if fault
    pedal_out = single(0);
else
    pedal_out = pedal;
end

status = uint8(0);
if range1,   status = bitor(status, uint8(1));  end
if range2,   status = bitor(status, uint8(2));  end
if mismatch, status = bitor(status, uint8(4));  end
if implaus,  status = bitor(status, uint8(8));  end
if latched,  status = bitor(status, uint8(16)); end

dbg_pedal  = double(pedal_out) / 10;
dbg_status = double(status) * 0.1;
end
