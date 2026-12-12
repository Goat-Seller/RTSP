%% KOMPLETNA IDENTYFIKACJA URZĄDZENIA: GOLARKA TONDEO ECO-M 
% Tor pomiarowy: ADXL345 (3200 Hz, FULL_RES 3.9 mg/LSB) + STM32L476RG (RFFT 512 pkt, okno Hanna)
clear; clc; close all;


% 1. Dane urządzeń
% Golarka elektryczna Tondeo E-com, zakres prędkości 5000-6600 RPM
% (80-110 Hz)
% RTSP
% kwantyzacja = 0.0382 m/s^2 (3.9 mg/LSB)
% fs = 3200Hz
% N FFT = 512
% rozdzielczość = 6,25 Hz

% 2. Właściwości pomiaru
% Cały pomiar ma ok 15s.
% Sygnał zawiera rozruch oraz zatrzymanie dlatego trzeba odciąć piersze 5
% oraz ostatnie 2-3 sekundy sygnału.

%% ========================================================================
%  KONFIGURACJA, SYNCHRONIZACJA STRUMIENI I IZOLACJA STANU USTALONEGO
%  ========================================================================
cfg.filename    = 'meas1.mat';
cfg.fs          = 3200;                 % Częstotliwość próbkowania ADXL345 [Hz]
cfg.N_fft       = 512;                  % Rozmiar bufora FFT na STM32 [próbki]
cfg.n_bins      = cfg.N_fft/2 + 1;      % Liczba prążków widma jednostronnego (257)
cfg.df          = cfg.fs / cfg.N_fft;   % Rozdzielczość widmowa STM32 = 6.25 Hz
cfg.dt_frame    = cfg.N_fft / cfg.fs;   % Czas trwania jednej ramki = 0.16 s
cfg.G_TO_MS2    = 9.80665;              % Przelicznik [g] -> [m/s^2]
cfg.HANN_CG     = 0.5;                  % Wzmocnienie koherentne okna Hanna na STM32
cfg.HANN_ENBW   = 0.375;                % Średni kwadrat okna Hanna: mean(w.^2) = 3/8

cfg.cut_start_s = 5.0;                  % Odrzucenie rozruchu z początku nagrania [s]
cfg.cut_end_s   = 3.0;                  % Odrzucenie wybiegu z końca nagrania [s]
cfg.f_min       = 30.0;                 % Dolna granica całkowania do prędkości [Hz]
cfg.rpm_band_hz = [60, 150];            % Fizyczne pasmo obrotowe silnika: 3600–9000 RPM
cfg.n_harmonics = 10;                   % Liczba analizowanych harmonicznych (1X..10X)

% Wczytanie surowych strumieni z pliku .mat
raw = load(cfg.filename);
if ~isfield(raw, 'time_data') || ~isfield(raw, 'freq_data')
    error('Plik %s musi zawierać zmienne "time_data" oraz "freq_data".', cfg.filename);
end

time_vec_g = double(raw.time_data(:));
freq_vec_g = double(raw.freq_data(:));

if mod(numel(time_vec_g), cfg.N_fft) ~= 0 || mod(numel(freq_vec_g), cfg.n_bins) ~= 0
    error('Niezgodny rozmiar wektorów time_data lub freq_data z rozmiarem ramki.');
end

n_frames_time   = numel(time_vec_g) / cfg.N_fft;   % 91 ramek (14.56 s)
n_frames_fft    = numel(freq_vec_g) / cfg.n_bins;  % 92 ramki (14.72 s)
n_frames_common = min(n_frames_time, n_frames_fft);
T_common        = n_frames_common * cfg.dt_frame;

time_mat_g = reshape(time_vec_g, cfg.N_fft, n_frames_time);
freq_mat_g = reshape(freq_vec_g, cfg.n_bins, n_frames_fft);

t_frame_start = (0:n_frames_common-1) * cfg.dt_frame;
t_frame_end   = t_frame_start + cfg.dt_frame;

% Wspólna maska stanu ustalonego po odrzuceniu 5 s z początku i 3 s z końca
frames_sel = (t_frame_start >= cfg.cut_start_s) & (t_frame_end <= (T_common - cfg.cut_end_s));
if ~any(frames_sel)
    error('Brak ramek w zadanym przedziale czasowym po przycięciu.');
end

idx_kept         = find(frames_sel);
sig.frames_idx   = idx_kept;
sig.n_frames     = numel(idx_kept);
sig.t_frames     = t_frame_start(frames_sel);
sig.t_frames_end = t_frame_end(frames_sel);
sig.f            = (0:cfg.n_bins-1)' * cfg.df;

sig.a_frames_raw_ms2 = time_mat_g(:, idx_kept) * cfg.G_TO_MS2;
sig.a_raw_ms2        = sig.a_frames_raw_ms2(:);
sig.t                = sig.t_frames(1) + (0:numel(sig.a_raw_ms2)-1)' / cfg.fs;
sig.A_stm32_g        = freq_mat_g(:, idx_kept);

% Separacja składowej stałej (grawitacja / orientacja dłoni) od składowej drgań AC
sig.dc_per_frame_ms2 = mean(sig.a_frames_raw_ms2, 1);
sig.dc_global_ms2    = mean(sig.a_raw_ms2);
sig.a_ac_ms2         = sig.a_raw_ms2 - sig.dc_global_ms2;

%% ========================================================================
%  WYZNACZENIE PRĘDKOŚCI DRGAŃ DWOMA METODAMI
%  ========================================================================
% --- Całkowanie widmowe bezpośrednio z freq_data (STM32) ---
A_amp_ms2  = (sig.A_stm32_g / cfg.HANN_CG) * cfg.G_TO_MS2;
A_mean_ms2 = mean(A_amp_ms2, 2);

valid_f = (sig.f >= cfg.f_min);
V_amp_A1_mms = zeros(size(A_amp_ms2));
V_amp_A1_mms(valid_f, :) = (A_amp_A1_mms_helper(A_amp_ms2, sig.f, valid_f));

A_raw_ms2 = sig.A_stm32_g * cfg.G_TO_MS2;
V_raw_mms = zeros(size(A_raw_ms2));
V_raw_mms(valid_f, :) = (A_raw_ms2(valid_f, :) ./ (2 * pi * sig.f(valid_f))) * 1000;

vel.A1.V_frames_mms = V_amp_A1_mms;
vel.A1.V_mean_mms   = mean(V_amp_A1_mms, 2);
vel.A1.v_rms_frames = sqrt((0.5 * sum(V_raw_mms(2:end-1, :).^2, 1) + V_raw_mms(end, :).^2) / cfg.HANN_ENBW);
vel.A1.v_rms_mean   = mean(vel.A1.v_rms_frames);
vel.A1.v_rms_energy = sqrt(mean(vel.A1.v_rms_frames.^2));

% --- Całkowanie liniowego przyspieszenia time_data po czasie ---
a_hp_ms2  = hp_butter4_zerophase(sig.a_ac_ms2, cfg.f_min, cfg.fs);
v_int_mms = cumtrapz(sig.t, a_hp_ms2) * 1000;
v_t_mms   = hp_butter4_zerophase(v_int_mms - mean(v_int_mms), cfg.f_min, cfg.fs);

v_frames_B_mms = reshape(v_t_mms, cfg.N_fft, sig.n_frames);
v_rms_B_frames = sqrt(mean(v_frames_B_mms.^2, 1));

n_vec        = (0:cfg.N_fft-1)';
win_hann     = 0.5 * (1 - cos(2 * pi * n_vec / (cfg.N_fft - 1)));
v_frames_win = (v_frames_B_mms - mean(v_frames_B_mms, 1)) .* win_hann;
V_fft_B      = abs(fft(v_frames_win, [], 1)) / (cfg.N_fft * cfg.HANN_CG);
V_amp_B_mms  = V_fft_B(1:cfg.n_bins, :);
V_amp_B_mms(2:end-1, :) = 2 * V_amp_B_mms(2:end-1, :);

vel.B.v_t_mms      = v_t_mms;
vel.B.v_frames_mms = v_frames_B_mms;
vel.B.V_frames_mms = V_amp_B_mms;
vel.B.V_mean_mms   = mean(V_amp_B_mms, 2);
vel.B.v_rms_frames = v_rms_B_frames;
vel.B.v_rms_global = sqrt(mean(v_t_mms.^2));
vel.B.v_rms_mean   = mean(v_rms_B_frames);
vel.B.v_peak       = max(abs(v_t_mms));
vel.B.v_p2p        = max(v_t_mms) - min(v_t_mms);
vel.B.crest_factor = vel.B.v_peak / vel.B.v_rms_global;
vel.B.kurtosis     = mean((v_t_mms - mean(v_t_mms)).^4) / (std(v_t_mms, 1)^4);

%% ========================================================================
%  ESTYMACJA RPM, ANALIZA HARMONICZNYCH (1X–10X) I METRYKI
%  ========================================================================
rpm_mask     = (sig.f >= cfg.rpm_band_hz(1)) & (sig.f <= cfg.rpm_band_hz(2));
band_indices = find(rpm_mask);
[~, idx_loc] = max(A_mean_ms2(rpm_mask));
k0           = band_indices(idx_loc);

f0_stm32_bin = sig.f(k0);
alpha_log    = log(A_mean_ms2(k0 - 1) + eps);
beta_log     = log(A_mean_ms2(k0)     + eps);
gamma_log    = log(A_mean_ms2(k0 + 1) + eps);
delta_bin    = 0.5 * (alpha_log - gamma_log) / (alpha_log - 2*beta_log + gamma_log);
f0_stm32_parab = sig.f(k0) + delta_bin * cfg.df;

% Śledzenie RPM ramka po ramce
rpm_per_frame = zeros(1, sig.n_frames);
for fr = 1:sig.n_frames
    col = A_amp_ms2(:, fr);
    [~, idx_fr] = max(col(rpm_mask));
    k_fr = band_indices(idx_fr);
    al = log(col(k_fr - 1) + eps);
    be = log(col(k_fr)     + eps);
    ga = log(col(k_fr + 1) + eps);
    d_fr = 0.5 * (al - ga) / (al - 2*be + ga);
    rpm_per_frame(fr) = (sig.f(k_fr) + d_fr * cfg.df) * 60;
end

% Widmo wysokiej rozdzielczości (cały ciągły odcinek time_data = 20480 próbek)
N_hi      = numel(sig.a_ac_ms2);
w_hi      = 0.5 * (1 - cos(2 * pi * (0:N_hi-1)' / (N_hi - 1)));
A_hi_raw  = abs(fft(sig.a_ac_ms2 .* w_hi)) / (N_hi * cfg.HANN_CG);
n_bins_hi = floor(N_hi / 2) + 1;
A_hi_ms2  = A_hi_raw(1:n_bins_hi);
A_hi_ms2(2:end-1) = 2 * A_hi_ms2(2:end-1);
f_hi      = (0:n_bins_hi-1)' * (cfg.fs / N_hi);

hi_mask      = (f_hi >= cfg.rpm_band_hz(1)) & (f_hi <= cfg.rpm_band_hz(2));
hi_indices   = find(hi_mask);
[~, idx_hi]  = max(A_hi_ms2(hi_mask));
f0_highres   = f_hi(hi_indices(idx_hi));

% Struktura harmoniczna 1X .. 10X
harm_order  = (1:cfg.n_harmonics)';
harm_f_teor = harm_order * f0_stm32_parab;
harm_f_meas = zeros(cfg.n_harmonics, 1);
harm_A_ms2  = zeros(cfg.n_harmonics, 1);
harm_V_A1   = zeros(cfg.n_harmonics, 1);
harm_V_B    = zeros(cfg.n_harmonics, 1);

for h = 1:cfg.n_harmonics
    k_nom = round(harm_f_teor(h) / cfg.df) + 1;
    lo = max(2, k_nom - 1);
    hi = min(cfg.n_bins, k_nom + 1);
    [~, rel_idx] = max(A_mean_ms2(lo:hi));
    k_pk = lo + rel_idx - 1;

    harm_f_meas(h) = sig.f(k_pk);
    harm_A_ms2(h)  = A_mean_ms2(k_pk);
    harm_V_A1(h)   = vel.A1.V_mean_mms(k_pk);
    harm_V_B(h)    = vel.B.V_mean_mms(k_pk);
end

% Udział energii składowej obrotowej 1X
total_a_pow = mean(sum(0.5 * A_raw_ms2(2:end-1, :).^2, 1) / cfg.HANN_ENBW);
fund_a_pow  = mean(sum(0.5 * A_raw_ms2(k0-1:k0+1, :).^2, 1) / cfg.HANN_ENBW);
total_v_pow = mean(sum(0.5 * V_raw_mms(2:end-1, :).^2, 1) / cfg.HANN_ENBW);
fund_v_pow  = mean(sum(0.5 * V_raw_mms(k0-1:k0+1, :).^2, 1) / cfg.HANN_ENBW);

% Zestawienie metryk przyspieszenia i prędkości
id_res.acc.rms          = sqrt(mean(sig.a_ac_ms2.^2));
id_res.acc.peak         = max(abs(sig.a_ac_ms2));
id_res.acc.p2p          = max(sig.a_ac_ms2) - min(sig.a_ac_ms2);
id_res.acc.crest_factor = id_res.acc.peak / id_res.acc.rms;
id_res.acc.kurtosis     = mean((sig.a_ac_ms2 - mean(sig.a_ac_ms2)).^4) / (std(sig.a_ac_ms2, 1)^4);
[id_res.acc.spec_max, idx_a_all] = max(A_mean_ms2(2:end));
id_res.acc.f_dom_global = sig.f(idx_a_all + 1);
id_res.acc.energy_1X_pct = (fund_a_pow / total_a_pow) * 100;

f_valid_vec = sig.f(valid_f);
[id_res.vel.spec_max_A1, idx_v_A1] = max(vel.A1.V_mean_mms(valid_f));
id_res.vel.f_dom_A1 = f_valid_vec(idx_v_A1);

[id_res.vel.spec_max_B, idx_v_B]   = max(vel.B.V_mean_mms(valid_f));
id_res.vel.f_dom_B  = f_valid_vec(idx_v_B);
id_res.vel.energy_1X_pct = (fund_v_pow / total_v_pow) * 100;

%% ========================================================================
%  PORÓWNANIE METOD (A1 vs B), RAPORT KOŃCOWY I PANEL DIAGNOSTYCZNY
%  ========================================================================
fprintf('=========================================================================\n');
fprintf('  RAPORT IDENTYFIKACJI URZĄDZENIA: GOLARKA TONDEO ECO-M (%s)\n', cfg.filename);
fprintf('  Zakres analizy: %.2f - %.2f s (%d ramek x %d próbek @ %d Hz, f_min = %.0f Hz)\n', ...
    sig.t(1), sig.t_frames_end(end), sig.n_frames, cfg.N_fft, cfg.fs, cfg.f_min);
fprintf('=========================================================================\n');
fprintf('Prędkość obrotowa silnika (pasmo %d–%d Hz):\n', cfg.rpm_band_hz(1), cfg.rpm_band_hz(2));
fprintf('  * Prążek surowy STM32 (df = 6.25 Hz) : %.2f Hz  ->  %.0f RPM\n', f0_stm32_bin, f0_stm32_bin*60);
fprintf('  * Interpolacja paraboliczna STM32    : %.2f Hz  ->  %.0f RPM\n', f0_stm32_parab, f0_stm32_parab*60);
fprintf('  * Widmo High-Res (time_data, 6.40 s) : %.2f Hz  ->  %.0f RPM (odch. std = %.1f RPM)\n', ...
    f0_highres, f0_highres*60, std(rpm_per_frame));
fprintf('Udział energii składowej obrotowej 1X: %.1f%% (przyspieszenie) | %.1f%% (prędkość)\n\n', ...
    id_res.acc.energy_1X_pct, id_res.vel.energy_1X_pct);

% --- TABELA 4A: Porównanie całkowanie widmowego i całkowanie w czasie ---
Param_Porownanie = { ...
    'Energetyczne v_RMS (cały odcinek 6.40 s) [mm/s]'; ...
    'Średnie v_RMS z 40 ramek [mm/s]'; ...
    'Maksymalne v_RMS pojedynczej ramki [mm/s]'; ...
    'Częstotliwość dominująca widma prędkości f_dom_v [Hz]'; ...
    'Amplituda widmowa |V(f_dom_v)| [mm/s]'; ...
    'Wartość szczytowa |v(t)| (Peak) [mm/s]'; ...
    'Wartość międzyszczytowa v_p2p [mm/s]'; ...
    'Współczynnik szczytu (Crest Factor) [-]' ...
};

Metoda_A1 = [ ...
    vel.A1.v_rms_energy; ...
    vel.A1.v_rms_mean; ...
    max(vel.A1.v_rms_frames); ...
    id_res.vel.f_dom_A1; ...
    id_res.vel.spec_max_A1; ...
    NaN; ...
    NaN; ...
    NaN ...
];

Metoda_B = [ ...
    vel.B.v_rms_global; ...
    vel.B.v_rms_mean; ...
    max(vel.B.v_rms_frames); ...
    id_res.vel.f_dom_B; ...
    id_res.vel.spec_max_B; ...
    vel.B.v_peak; ...
    vel.B.v_p2p; ...
    vel.B.crest_factor ...
];

Blad_Wzgledny_pct = ((Metoda_B - Metoda_A1) ./ Metoda_A1) * 100;

fprintf('--- TABELA 4A: PORÓWNANIE METOD WYZNACZANIA PRĘDKOŚCI ---\n');
disp(table(Param_Porownanie, Metoda_A1, Metoda_B, Blad_Wzgledny_pct));

% --- TABELA 4B: Komplet najważniejszych parametrów przyspieszenia i prędkości ---
Param_Ogolne = { ...
    'Wartość skuteczna RMS'; ...
    'Wartość szczytowa (Peak)'; ...
    'Wartość międzyszczytowa (Peak-to-Peak)'; ...
    'Współczynnik szczytu (Crest Factor)'; ...
    'Kurtoza (Kurtosis)'; ...
    'Amplituda składowej obrotowej 1X (~107 Hz)'; ...
    'Częstotliwość dominująca całego widma [Hz]'; ...
    'Amplituda główna przy f_dom_global' ...
};

Przyspieszenie_ms2 = [ ...
    id_res.acc.rms; ...
    id_res.acc.peak; ...
    id_res.acc.p2p; ...
    id_res.acc.crest_factor; ...
    id_res.acc.kurtosis; ...
    harm_A_ms2(1); ...
    id_res.acc.f_dom_global; ...
    id_res.acc.spec_max ...
];

Predkosc_mms = [ ...
    vel.B.v_rms_global; ...
    vel.B.v_peak; ...
    vel.B.v_p2p; ...
    vel.B.crest_factor; ...
    vel.B.kurtosis; ...
    harm_V_B(1); ...
    id_res.vel.f_dom_B; ...
    id_res.vel.spec_max_B ...
];

fprintf('--- TABELA 4B: ZBIORCZE PARAMETRY PRZYSPIESZENIA I PRĘDKOŚCI URZĄDZENIA ---\n');
disp(table(Param_Ogolne, Przyspieszenie_ms2, Predkosc_mms));

% --- TABELA 4C: Struktura harmoniczna 1X..10X ---
fprintf('--- TABELA 4C: ROZKŁAD HARMONICZNYCH OBROTOWYCH (1X–10X) ---\n');
disp(table(harm_order, harm_f_teor, harm_f_meas, harm_A_ms2, harm_V_A1, harm_V_B, ...
    'VariableNames', {'Harmoniczna', 'f_teor_Hz', 'f_zmierz_Hz', 'A_ms2', 'V_A1_mms', 'V_B_mms'}));

%% ========================================================================
%  PANEL DIAGNOSTYCZNY
%  ========================================================================
figure('Name', 'Panel diagnostyczny Tondeo Eco-M', ...
    'Color', 'w', 'Position', [60 50 1380 860]);

% 1. Przebieg czasowy prędkości v(t) z Metody B
subplot(3, 2, 1);
plot(sig.t, vel.B.v_t_mms, 'Color', [0.85 0.33 0.10]);
grid on; xlim([sig.t(1) sig.t_frames_end(end)]);
xlabel('Czas [s]'); ylabel('Prędkość v(t) [mm/s]');
title(sprintf('Przebieg czasowy v(t) | v_{RMS} = %.2f mm/s, v_{peak} = %.2f mm/s', ...
    vel.B.v_rms_global, vel.B.v_peak));

% 2. Zbliżenie przebiegu czasowego v(t) na okno 0.10 s
subplot(3, 2, 2);
zoom_mask = (sig.t >= 8.00) & (sig.t <= 8.10);
plot(sig.t(zoom_mask), vel.B.v_t_mms(zoom_mask), 'Color', [0.85 0.33 0.10], 'LineWidth', 1.3);
grid on; xlim([8.00 8.10]);
xlabel('Czas [s]'); ylabel('Prędkość v(t) [mm/s]');
title('Zbliżenie przebiegu v(t) (okno 8.00–8.10 s: ruch ostrza ~107 Hz)');

% 3. Nałożone widma prędkości |V(f)| z Metody A1 i Metody B (0–500 Hz)
subplot(3, 2, 3);
plot(sig.f, vel.A1.V_mean_mms, '-o', 'Color', [0.15 0.45 0.75], 'MarkerSize', 3.5, 'LineWidth', 1.2, ...
    'DisplayName', 'Calkowanie widmowe'); hold on;
plot(sig.f, vel.B.V_mean_mms, '--s', 'Color', [0.85 0.33 0.10], 'MarkerSize', 3.5, 'LineWidth', 1.2, ...
    'DisplayName', '(FFT z v(t)');
grid on; xlim([0 500]);
xlabel('Częstotliwość [Hz]'); ylabel('Amplituda |V(f)| [mm/s]');
title('Porównanie uśrednionych widm prędkości |V(f)| (0–500 Hz)');
legend('Location', 'northeast');

% 4. Zbliżenie na pasmo obrotowe 50–250 Hz z zaznaczonymi harmonicznymi 1X i 2X
subplot(3, 2, 4);
band_zoom = (sig.f >= 50) & (sig.f <= 250);
plot(sig.f(band_zoom), vel.A1.V_mean_mms(band_zoom), '-o', 'Color', [0.15 0.45 0.75], ...
    'MarkerSize', 4.5, 'LineWidth', 1.3, 'DisplayName', 'Całkowanie widmowe'); hold on;
plot(sig.f(band_zoom), vel.B.V_mean_mms(band_zoom), '--s', 'Color', [0.85 0.33 0.10], ...
    'MarkerSize', 4.5, 'LineWidth', 1.3, 'DisplayName', 'Całkowanie po czasie');
xline(f0_stm32_parab, ':k', sprintf('1X: %.1f Hz (%.0f RPM)', f0_stm32_parab, f0_stm32_parab*60), ...
    'LabelVerticalAlignment', 'top', 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(2*f0_stm32_parab, ':k', sprintf('2X: %.1f Hz', 2*f0_stm32_parab), ...
    'LabelVerticalAlignment', 'top', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on; xlim([50 250]);
xlabel('Częstotliwość [Hz]'); ylabel('Amplituda |V(f)| [mm/s]');
title('Zbliżenie na pasmo obrotowe 50–250 Hz (1X oraz 2X)');
legend('Location', 'northeast');

% 5. Porównanie v_RMS w kolejnych ramkach pomiarowych
subplot(3, 2, 5);
plot(sig.t_frames, vel.A1.v_rms_frames, '-o', 'Color', [0.15 0.45 0.75], 'MarkerSize', 4, 'LineWidth', 1.2, ...
    'DisplayName', sprintf('Całkowanie widmowe (średnia = %.2f mm/s)', vel.A1.v_rms_mean)); hold on;
plot(sig.t_frames, vel.B.v_rms_frames, '-s', 'Color', [0.85 0.33 0.10], 'MarkerSize', 4, 'LineWidth', 1.2, ...
    'DisplayName', sprintf('Całkowanie po czasie (średnia = %.2f mm/s)', vel.B.v_rms_mean));
grid on; xlim([sig.t_frames(1) sig.t_frames(end)]);
xlabel('Czas [s]'); ylabel('v_{RMS} [mm/s]');
title('Porównanie wartości skutecznej v_{RMS} w kolejnych ramkach');
legend('Location', 'best');

% 6. Rozkład harmonicznych 1X–10X (przyspieszenie vs prędkość)
subplot(3, 2, 6);
yyaxis left;
bar(harm_order - 0.15, harm_A_ms2, 0.3, 'FaceColor', [0.15 0.45 0.75]);
ylabel('Przyspieszenie |A| [m/s^2]');
yyaxis right;
bar(harm_order + 0.15, harm_V_B, 0.3, 'FaceColor', [0.85 0.33 0.10]);
ylabel('Prędkość |V_B| [mm/s]');
grid on; xticks(1:cfg.n_harmonics);
xticklabels(arrayfun(@(h) sprintf('%dX', h), harm_order, 'UniformOutput', false));
xlabel('Kolejna harmoniczna obrotowa');
title('Harmoniczne 1X–10X: przyspieszenie vs prędkość');

%% ========================================================================
%  FUNKCJE LOKALNE
%  ========================================================================
function V_sub = A_amp_A1_mms_helper(A_mat, f_vec, mask)
    V_sub = (A_mat(mask, :) ./ (2 * pi * f_vec(mask))) * 1000;
end

function y = hp_butter4_zerophase(x, fc, fs)
    Qs = [1 / (2 * cos(pi / 8)), 1 / (2 * cos(3 * pi / 8))];
    w0 = 2 * pi * fc / fs;
    cos_w0 = cos(w0);
    sin_w0 = sin(w0);

    padlen = min(numel(x) - 1, round(3 * fs / fc));
    x_pad = [2*x(1) - flipud(x(2:padlen+1)); x; 2*x(end) - flipud(x(end-padlen:end-1))];

    y_pad = x_pad;
    for k = 1:2
        alpha = sin_w0 / (2 * Qs(k));
        b = [(1 + cos_w0)/2, -(1 + cos_w0), (1 + cos_w0)/2] / (1 + alpha);
        a = [1, -2 * cos_w0 / (1 + alpha), (1 - alpha) / (1 + alpha)];
        y_pad = filter(b, a, y_pad);
        y_pad = flipud(filter(b, a, flipud(y_pad)));
    end

    y = y_pad(padlen + 1 : padlen + numel(x));
end