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

%% 1.1. KONFIGURACJA TORU POMIAROWEGO (ADXL345 + STM32L476RG) I PRZYCINANIA
cfg.filename    = 'meas1.mat';
cfg.fs          = 3200;                 % Częstotliwość próbkowania ADXL345 (ODR_3200HZ) [Hz]
cfg.N_fft       = 512;                  % Rozmiar bufora FFT na STM32 [próbki]
cfg.n_bins      = cfg.N_fft/2 + 1;      % Liczba prążków widma jednostronnego (257)
cfg.df          = cfg.fs / cfg.N_fft;   % Rozdzielczość widmowa STM32 = 6.25 Hz
cfg.dt_frame    = cfg.N_fft / cfg.fs;   % Czas trwania jednej ramki = 0.16 s
cfg.G_TO_MS2    = 9.80665;              % Przelicznik jednostek [g] -> [m/s^2]
cfg.lsb_to_g    = 0.0039;               % Rozdzielczość ADXL345 w trybie FULL_RES [g/LSB]

% Parametry wycinania stanu ustalonego
cfg.cut_start_s = 5.0;                  % Odrzucenie rozruchu z początku nagrania [s]
cfg.cut_end_s   = 3.0;                  % Odrzucenie wybiegu z końca nagrania [s]

%% 1.2. WCZYTANIE SUROWYCH STRUMIENI Z PLIKU .MAT
raw = load(cfg.filename);
if ~isfield(raw, 'time_data') || ~isfield(raw, 'freq_data')
    error('Plik %s musi zawierać zmienne "time_data" oraz "freq_data".', cfg.filename);
end

time_vec_g = double(raw.time_data(:));  % Surowy przebieg czasowy osi Z w [g]
freq_vec_g = double(raw.freq_data(:));  % Moduł FFT policzony na STM32 w [g]

n_frames_time = numel(time_vec_g) / cfg.N_fft;   % 91 ramek (14.56 s)
n_frames_fft  = numel(freq_vec_g) / cfg.n_bins;  % 92 ramki (14.72 s)

% Podział na macierze ramkowe: [512 x 91] oraz [257 x 92]
time_mat_g = reshape(time_vec_g, cfg.N_fft, n_frames_time);
freq_mat_g = reshape(freq_vec_g, cfg.n_bins, n_frames_fft);

%% 1.3. WYRÓWNANIE CZASOWE STRUMIENI I IZOLACJA STANU USTALONEGO
% Wspólna liczba pełnych ramek obecnych w obu strumieniach (91 ramek = 14.56 s)
n_frames_common = min(n_frames_time, n_frames_fft);
T_common        = n_frames_common * cfg.dt_frame;

t_frame_start = (0:n_frames_common-1) * cfg.dt_frame;
t_frame_end   = t_frame_start + cfg.dt_frame;

% Maska ramek mieszczących się w przedziale [cut_start_s, T_common - cut_end_s]
frames_sel = (t_frame_start >= cfg.cut_start_s) & (t_frame_end <= (T_common - cfg.cut_end_s));

idx_kept = find(frames_sel);

% Wycięcie zsynchronizowanego fragmentu obu strumieni
sig.frames_idx   = idx_kept;                             % Indeksy zachowanych ramek (33..72)
sig.n_frames     = numel(idx_kept);                      % Liczba zachowanych ramek (40)
sig.t_frames     = t_frame_start(frames_sel);            % Czas początku każdej ramki [s]
sig.t_frames_end = t_frame_end(frames_sel);              % Czas końca każdej ramki [s]
sig.f            = (0:cfg.n_bins-1)' * cfg.df;           % Wektor częstotliwości 0..1600 Hz

% Macierzowe i ciągłe przebiegi czasowe po przycięciu [m/s^2]
sig.a_frames_raw_ms2 = time_mat_g(:, frames_sel) * cfg.G_TO_MS2;   % [512 x 40]
sig.a_raw_ms2        = sig.a_frames_raw_ms2(:);                    % [20480 x 1]
sig.t                = sig.t_frames(1) + (0:numel(sig.a_raw_ms2)-1)' / cfg.fs;

% Macierz widm STM32 po przycięciu [g]
sig.A_stm32_g        = freq_mat_g(:, frames_sel);                  % [257 x 40]

%% 1.4. SEPARACJA SKŁADOWEJ STAŁEJ (GRAWITACJI) I DRGAŃ ZMIENNYCH (AC)
% Składowa stała w każdej ramce (odzwierciedla powolne zmiany kąta trzymania golarki)
sig.dc_per_frame_ms2 = mean(sig.a_frames_raw_ms2, 1);
sig.dc_global_ms2    = mean(sig.a_raw_ms2);

% Sygnał drgań bez składowej stałej (gotowy do całkowania w Kroku 2)
sig.a_ac_ms2         = sig.a_raw_ms2 - sig.dc_global_ms2;
sig.a_frames_ac_ms2  = sig.a_frames_raw_ms2 - sig.dc_per_frame_ms2;

%% 1.5. RAPORT DIAGNOSTYCZNY KROKU 1
fprintf('=== KROK 1: PODSUMOWANIE PRZYGOTOWANIA DANYCH (%s) ===\n', cfg.filename);
fprintf('Pełne nagranie (wspólne)  : %d ramek | 0.00 - %.2f s (%d próbek @ %d Hz)\n', ...
    n_frames_common, T_common, n_frames_common * cfg.N_fft, cfg.fs);
fprintf('Wycięty stan ustalony     : %d ramek (nr %d..%d) | %.2f - %.2f s (czas = %.2f s, %d próbek)\n', ...
    sig.n_frames, idx_kept(1), idx_kept(end), sig.t(1), sig.t_frames_end(end), ...
    sig.n_frames * cfg.dt_frame, numel(sig.a_raw_ms2));
fprintf('Składowa stała DC (śred.) : %.4f m/s^2 (%.4f g) | zakres zmian w ramkach: [%.3f, %.3f] m/s^2\n', ...
    sig.dc_global_ms2, sig.dc_global_ms2 / cfg.G_TO_MS2, ...
    min(sig.dc_per_frame_ms2), max(sig.dc_per_frame_ms2));
fprintf('Przyspieszenie AC (surowe): a_RMS = %.2f m/s^2 | a_peak = %.2f m/s^2 (%.2f g) | a_p2p = %.2f m/s^2\n', ...
    sqrt(mean(sig.a_ac_ms2.^2)), max(abs(sig.a_ac_ms2)), ...
    max(abs(sig.a_ac_ms2)) / cfg.G_TO_MS2, peak2peak(sig.a_ac_ms2));

%% 1.6. WIZUALIZACJA WERYFIKACYJNA KROKU 1
t_full_all = (0:numel(time_vec_g)-1)' / cfg.fs;
a_full_ms2 = time_vec_g * cfg.G_TO_MS2;

figure('Name', 'Krok 1: Izolacja stanu ustalonego i separacja DC/AC', 'Color', 'w', 'Position', [100 100 1200 620]);

% Górny wykres: pełne nagranie z zaznaczonym wyciętym fragmentem
subplot(2, 1, 1);
plot(t_full_all, a_full_ms2, 'Color', [0.65 0.65 0.65], 'DisplayName', 'Odrzucone (rozruch / wybieg)'); hold on;
plot(sig.t, sig.a_raw_ms2, 'Color', [0.15 0.45 0.75], 'DisplayName', 'Zachowany stan ustalony');
xline(sig.t(1), '--r', sprintf('Start = %.2f s', sig.t(1)), 'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(sig.t_frames_end(end), '--r', sprintf('Koniec = %.2f s', sig.t_frames_end(end)), 'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on; xlim([0 T_common]);
xlabel('Czas [s]'); ylabel('a_Z [m/s^2]');
title('Pełny przebieg przyspieszenia (time\_data) z zaznaczeniem wyciętego fragmentu');
legend('Location', 'northeast');

% Dolny wykres: wycięty sygnał AC oraz powolny dryft składowej stałej DC
subplot(2, 1, 2);
plot(sig.t, sig.a_ac_ms2, 'Color', [0.15 0.45 0.75], 'DisplayName', 'Składowa zmienna drgań a_{AC}(t)'); hold on;
plot(sig.t_frames + cfg.dt_frame/2, sig.dc_per_frame_ms2, '-o', 'Color', [0.85 0.33 0.10], ...
    'LineWidth', 1.5, 'MarkerSize', 4, 'DisplayName', 'Średnia ramkowa DC (grawitacja / ruch ręki)');
grid on; xlim([sig.t(1) sig.t_frames_end(end)]);
xlabel('Czas [s]'); ylabel('Przyspieszenie [m/s^2]');
title(sprintf('Wycięty stan ustalony (%.2f - %.2f s) | a_{RMS} = %.2f m/s^2', ...
    sig.t(1), sig.t_frames_end(end), sqrt(mean(sig.a_ac_ms2.^2))));
legend('Location', 'northeast');

%% IDENTYFIKACJA URZĄDZENIA (TONDEO ECO-M) — KROK 2: WYZNACZENIE PRĘDKOŚCI
% całkowaniem widmowym oraz całkowaniem liniowego przyspieszenia

%% 2.1. KONFIGURACJA PARAMETRÓW CAŁKOWANIA
cfg.f_min      = 30.0;      % Dolna częstotliwość odcięcia [Hz] (usuwa dryft i szum 1/f)
cfg.HANN_CG    = 0.5;       % Wzmocnienie koherentne okna Hanna (STM32)
cfg.HANN_ENBW  = 0.375;     % Średni kwadrat okna Hanna: mean(w.^2) = 3/8

%% 2.2.  CAŁKOWANIE WIDMOWE 
% 1. Widmo amplitudowe przyspieszenia [m/s^2] z korekcją okna Hanna
A_amp_ms2 = (sig.A_stm32_g / cfg.HANN_CG) * cfg.G_TO_MS2;

% 2. Całkowanie w dziedzinie częstotliwości: V(f) = A(f) / (2*pi*f) * 1000 [mm/s]
valid_f = (sig.f >= cfg.f_min);
V_amp_A1_mms = zeros(size(A_amp_ms2));
V_amp_A1_mms(valid_f, :) = (A_amp_ms2(valid_f, :) ./ (2 * pi * sig.f(valid_f))) * 1000;

% 3. Wartość skuteczna v_RMS dla każdej ramki z twierdzenia Parsevala
% (na surowych amplitudach STM32 przed kompensacją CG, z korekcją mocy ENBW = 0.375)
A_raw_ms2 = sig.A_stm32_g * cfg.G_TO_MS2;
V_raw_mms = zeros(size(A_raw_ms2));
V_raw_mms(valid_f, :) = (A_raw_ms2(valid_f, :) ./ (2 * pi * sig.f(valid_f))) * 1000;

v_rms_A1_frames = sqrt((0.5 * sum(V_raw_mms(2:end-1, :).^2, 1) + V_raw_mms(end, :).^2) / cfg.HANN_ENBW);

% Zapis wyników Metody A1 do struktury vel.A1
vel.A1.V_frames_mms = V_amp_A1_mms;                         % [257 x 40] widmo każdej ramki [mm/s]
vel.A1.V_mean_mms   = mean(V_amp_A1_mms, 2);                % [257 x 1] uśrednione widmo prędkości [mm/s]
vel.A1.v_rms_frames = v_rms_A1_frames;                      % [1 x 40] v_RMS w kolejnych ramkach [mm/s]
vel.A1.v_rms_mean   = mean(v_rms_A1_frames);                % Średnia arytmetyczna v_RMS ramek [mm/s]
vel.A1.v_rms_energy = sqrt(mean(v_rms_A1_frames.^2));       % Całkowite energetyczne v_RMS [mm/s]

%% 2.3. METODA B: CAŁKOWANIE PRZYSPIESZENIA LINIOWEGO PO CZASIE (time_data)
% 1. Bezfazowa filtracja górnoprzepustowa przyspieszenia (Butterworth 4. rzędu, fc = 30 Hz)
a_hp_ms2 = hp_butter4_zerophase(sig.a_ac_ms2, cfg.f_min, cfg.fs);

% 2. Całkowanie numeryczne metodą trapezów: v(t) = int a(t) dt * 1000 [mm/s]
v_int_mms = cumtrapz(sig.t, a_hp_ms2) * 1000;

% 3. Usunięcie stałej całkowania (zależnej od fazy początkowej w t_0) przez filtrację HPF
v_t_mms = hp_butter4_zerophase(v_int_mms - mean(v_int_mms), cfg.f_min, cfg.fs);

% 4. Podział ciągłego przebiegu v(t) na ramki 512-próbkowe i widmo porównawcze FFT
v_frames_B_mms  = reshape(v_t_mms, cfg.N_fft, sig.n_frames);
v_rms_B_frames  = sqrt(mean(v_frames_B_mms.^2, 1));

n_vec = (0:cfg.N_fft-1)';
win_hann = 0.5 * (1 - cos(2 * pi * n_vec / (cfg.N_fft - 1)));   % Zgodne z main.c STM32
v_frames_win = (v_frames_B_mms - mean(v_frames_B_mms, 1)) .* win_hann;
V_fft_B = abs(fft(v_frames_win, [], 1)) / (cfg.N_fft * cfg.HANN_CG);
V_amp_B_mms = V_fft_B(1:cfg.n_bins, :);
V_amp_B_mms(2:end-1, :) = 2 * V_amp_B_mms(2:end-1, :);

% Zapis wyników Metody B do struktury vel.B
vel.B.v_t_mms      = v_t_mms;                               % [20480 x 1] przebieg czasowy v(t) [mm/s]
vel.B.v_frames_mms = v_frames_B_mms;                        % [512 x 40] ramki czasowe prędkości [mm/s]
vel.B.V_frames_mms = V_amp_B_mms;                           % [257 x 40] widmo ramkowe z v(t) [mm/s]
vel.B.V_mean_mms   = mean(V_amp_B_mms, 2);                  % [257 x 1] uśrednione widmo prędkości [mm/s]
vel.B.v_rms_frames = v_rms_B_frames;                        % [1 x 40] v_RMS w kolejnych ramkach [mm/s]
vel.B.v_rms_global = sqrt(mean(v_t_mms.^2));                % Globalne v_RMS ciągłego sygnału [mm/s]
vel.B.v_rms_mean   = mean(v_rms_B_frames);                  % Średnia arytmetyczna v_RMS ramek [mm/s]
vel.B.v_peak       = max(abs(v_t_mms));                     % Wartość szczytowa |v(t)| [mm/s]
vel.B.v_p2p        = max(v_t_mms) - min(v_t_mms);           % Wartość międzyszczytowa [mm/s]
vel.B.crest_factor = vel.B.v_peak / vel.B.v_rms_global;     % Współczynnik szczytu [-]

%% 2.4. PORÓWNANIE METODY A1 I METODY B W COMMAND WINDOW
diff_energy_pct = ((vel.B.v_rms_global - vel.A1.v_rms_energy) / vel.A1.v_rms_energy) * 100;
diff_mean_pct   = ((vel.B.v_rms_mean   - vel.A1.v_rms_mean)   / vel.A1.v_rms_mean)   * 100;

Parametr_K2 = { ...
    'Energetyczne v_RMS (cały wycinek 6.40 s) [mm/s]'; ...
    'Średnie v_RMS z 40 ramek [mm/s]'; ...
    'Maksymalne v_RMS pojedynczej ramki [mm/s]'; ...
    'Amplituda widmowa |V(106.25 Hz / 6375 RPM)| [mm/s]'; ...
    'Wartość szczytowa |v(t)| [mm/s]'; ...
    'Wartość międzyszczytowa v_p2p [mm/s]'; ...
    'Współczynnik szczytu (Crest Factor) [-]' ...
};

idx_106 = round(106.25 / cfg.df) + 1;  % Prążek 106.25 Hz (bin 18 w indeksowaniu 1-based)

Metoda_A1_Widmowa = [ ...
    vel.A1.v_rms_energy; ...
    vel.A1.v_rms_mean; ...
    max(vel.A1.v_rms_frames); ...
    vel.A1.V_mean_mms(idx_106); ...
    NaN; ...
    NaN; ...
    NaN ...
];

Metoda_B_Czasowa = [ ...
    vel.B.v_rms_global; ...
    vel.B.v_rms_mean; ...
    max(vel.B.v_rms_frames); ...
    vel.B.V_mean_mms(idx_106); ...
    vel.B.v_peak; ...
    vel.B.v_p2p; ...
    vel.B.crest_factor ...
];

fprintf('\n=== KROK 2: PORÓWNANIE METOD WYZNACZANIA PRĘDKOŚCI (f_min = %.0f Hz) ===\n', cfg.f_min);
disp(table(Parametr_K2, Metoda_A1_Widmowa, Metoda_B_Czasowa));
fprintf('Różnica względna (Metoda B vs A1): energetyczne v_RMS = %+.2f%% | średnie ramkowe = %+.2f%%\n', ...
    diff_energy_pct, diff_mean_pct);

%% 2.5. WIZUALIZACJA WERYFIKACYJNA KROKU 2
figure('Name', 'Krok 2: Porównanie prędkości drgań (Metoda A1 vs Metoda B)', 'Color', 'w', 'Position', [90 90 1280 760]);

% 1. Odtworzony przebieg czasowy prędkości v(t) z Metody B
subplot(2, 2, 1);
plot(sig.t, vel.B.v_t_mms, 'Color', [0.85 0.33 0.10]);
grid on; xlim([sig.t(1) sig.t_frames_end(end)]);
xlabel('Czas [s]'); ylabel('Prędkość v(t) [mm/s]');
title(sprintf('Metoda B: Przebieg czasowy v(t) | v_{RMS} = %.2f mm/s, v_{peak} = %.2f mm/s', ...
    vel.B.v_rms_global, vel.B.v_peak));

% 2. Zbliżenie na krótki wycinek 0.15 s (widoczne oscylacje ostrza ~106 Hz i wyższe harmoniczne)
subplot(2, 2, 2);
zoom_mask = (sig.t >= 8.00) & (sig.t <= 8.15);
plot(sig.t(zoom_mask), vel.B.v_t_mms(zoom_mask), 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
grid on; xlim([8.00 8.15]);
xlabel('Czas [s]'); ylabel('Prędkość v(t) [mm/s]');
title('Zbliżenie przebiegu v(t) w oknie 8.00 - 8.15 s');

% 3. Porównanie v_RMS w kolejnych 40 ramkach dla obu metod
subplot(2, 2, 3);
plot(sig.t_frames, vel.A1.v_rms_frames, '-o', 'Color', [0.15 0.45 0.75], 'MarkerSize', 4, 'LineWidth', 1.2, ...
    'DisplayName', 'Metoda A1 (widmowa z freq\_data)'); hold on;
plot(sig.t_frames, vel.B.v_rms_frames, '-s', 'Color', [0.85 0.33 0.10], 'MarkerSize', 4, 'LineWidth', 1.2, ...
    'DisplayName', 'Metoda B (całkowanie time\_data)');
grid on; xlim([sig.t_frames(1) sig.t_frames(end)]);
xlabel('Czas [s]'); ylabel('v_{RMS} [mm/s]');
title('Zgodność v_{RMS} w kolejnych ramkach pomiarowych');
legend('Location', 'northeast');

% 4. Porównanie uśrednionych widm prędkości |V(f)| w paśmie 0–500 Hz
subplot(2, 2, 4);
plot(sig.f, vel.A1.V_mean_mms, '-o', 'Color', [0.15 0.45 0.75], 'MarkerSize', 3.5, 'LineWidth', 1.2, ...
    'DisplayName', 'Metoda A1 (widmo z STM32)'); hold on;
plot(sig.f, vel.B.V_mean_mms, '--s', 'Color', [0.85 0.33 0.10], 'MarkerSize', 3.5, 'LineWidth', 1.2, ...
    'DisplayName', 'Metoda B (FFT z v(t))');
grid on; xlim([0 500]);
xlabel('Częstotliwość [Hz]'); ylabel('Amplituda |V(f)| [mm/s]');
title('Porównanie widm prędkości (pasmo 0–500 Hz)');
legend('Location', 'northeast');

%% IDENTYFIKACJA URZĄDZENIA - ESTYMACJA RPM, HARMONICZNE I METRYKI

%% 3.1. KONFIGURACJA PASMA SILNIKA I ANALIZY HARMONICZNEJ
cfg.rpm_band_hz = [60, 150];   % Fizyczne pasmo pracy silnika: 3600 - 9000 RPM
cfg.n_harmonics = 10;          % Liczba analizowanych harmonicznych (1X .. 10X)

% Uśrednione widmo przyspieszenia [m/s^2] z ramek STM32 (z korekcją okna Hanna)
A_amp_ms2  = (sig.A_stm32_g / cfg.HANN_CG) * cfg.G_TO_MS2;
A_mean_ms2 = mean(A_amp_ms2, 2);

%% 3.2. ESTYMACJA PRĘDKOŚCI OBROTOWEJ SILNIKA (RPM)
% --- A. Z widma STM32 (prążek maksymalny + interpolacja log-paraboliczna okna Hanna) ---
rpm_mask     = (sig.f >= cfg.rpm_band_hz(1)) & (sig.f <= cfg.rpm_band_hz(2));
band_indices = find(rpm_mask);
[~, idx_loc] = max(A_mean_ms2(rpm_mask));
k0           = band_indices(idx_loc);

f0_stm32_bin = sig.f(k0);      % 106.25 Hz (6375 RPM)

% Interpolacja paraboliczna na logarytmie amplitudy (dokładna dla głównego listka okna Hanna)
alpha_log = log(A_mean_ms2(k0 - 1) + eps);
beta_log  = log(A_mean_ms2(k0)     + eps);
gamma_log = log(A_mean_ms2(k0 + 1) + eps);
delta_bin = 0.5 * (alpha_log - gamma_log) / (alpha_log - 2*beta_log + gamma_log);

f0_stm32_parab = sig.f(k0) + delta_bin * cfg.df;   % ~107.32 Hz (~6439 RPM)

% Śledzenie stabilności obrotów w kolejnych 40 ramkach (5.12 - 11.52 s)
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

% --- B. Z widma wysokiej rozdzielczości (ciągły odcinek time_data: N = 20480, df = 0.156 Hz) ---
N_hi      = numel(sig.a_ac_ms2);
n_hi      = (0:N_hi-1)';
w_hi      = 0.5 * (1 - cos(2 * pi * n_hi / (N_hi - 1)));
A_hi_raw  = abs(fft(sig.a_ac_ms2 .* w_hi)) / (N_hi * cfg.HANN_CG);
n_bins_hi = floor(N_hi / 2) + 1;
A_hi_ms2  = A_hi_raw(1:n_bins_hi);
A_hi_ms2(2:end-1) = 2 * A_hi_ms2(2:end-1);
f_hi      = (0:n_bins_hi-1)' * (cfg.fs / N_hi);

hi_mask      = (f_hi >= cfg.rpm_band_hz(1)) & (f_hi <= cfg.rpm_band_hz(2));
hi_indices   = find(hi_mask);
[a_hi_1X, idx_hi_loc] = max(A_hi_ms2(hi_mask));
f0_highres   = f_hi(hi_indices(idx_hi_loc));          % ~107.03 Hz (~6422 RPM)

%% 3.3. ANALIZA STRUKTURY HARMONICZNEJ (1X .. 10X) I BILANS ENERGII
harm_order  = (1:cfg.n_harmonics)';
harm_f_teor = harm_order * f0_stm32_parab;
harm_f_meas = zeros(cfg.n_harmonics, 1);
harm_A_ms2  = zeros(cfg.n_harmonics, 1);
harm_V_mms  = zeros(cfg.n_harmonics, 1);

for h = 1:cfg.n_harmonics
    k_nom = round(harm_f_teor(h) / cfg.df) + 1;   % Indeks 1-based w widmie STM32
    lo = max(2, k_nom - 1);
    hi = min(cfg.n_bins, k_nom + 1);
    [~, rel_idx] = max(A_mean_ms2(lo:hi));
    k_pk = lo + rel_idx - 1;

    harm_f_meas(h) = sig.f(k_pk);
    harm_A_ms2(h)  = A_mean_ms2(k_pk);
    harm_V_mms(h)  = vel.A1.V_mean_mms(k_pk);
end

% Udział energii pasma podstawowego 1X (k0-1 : k0+1) w całkowitej energii drgań AC
A_raw_ms2   = sig.A_stm32_g * cfg.G_TO_MS2;
total_a_pow = mean(sum(0.5 * A_raw_ms2(2:end-1, :).^2, 1) / cfg.HANN_ENBW);
fund_a_pow  = mean(sum(0.5 * A_raw_ms2(k0-1:k0+1, :).^2, 1) / cfg.HANN_ENBW);

valid_f     = (sig.f >= cfg.f_min);
V_raw_mms   = zeros(size(A_raw_ms2));
V_raw_mms(valid_f, :) = (A_raw_ms2(valid_f, :) ./ (2 * pi * sig.f(valid_f))) * 1000;
total_v_pow = mean(sum(0.5 * V_raw_mms(2:end-1, :).^2, 1) / cfg.HANN_ENBW);
fund_v_pow  = mean(sum(0.5 * V_raw_mms(k0-1:k0+1, :).^2, 1) / cfg.HANN_ENBW);

%% 3.4. KOMPLET METRYK DIAGNOSTYCZNYCH URZĄDZENIA (id_res)
% --- Domena przyspieszenia [m/s^2] ---
id_res.acc.rms          = sqrt(mean(sig.a_ac_ms2.^2));
id_res.acc.peak         = max(abs(sig.a_ac_ms2));
id_res.acc.p2p          = max(sig.a_ac_ms2) - min(sig.a_ac_ms2);
id_res.acc.crest_factor = id_res.acc.peak / id_res.acc.rms;
id_res.acc.kurtosis     = mean((sig.a_ac_ms2 - mean(sig.a_ac_ms2)).^4) / (std(sig.a_ac_ms2, 1)^4);
[id_res.acc.spec_max, idx_a_all] = max(A_mean_ms2(2:end));
id_res.acc.f_dom_global = sig.f(idx_a_all + 1);
id_res.acc.A_1X         = harm_A_ms2(1);
id_res.acc.energy_1X_pct = (fund_a_pow / total_a_pow) * 100;

% --- Domena prędkości drgań [mm/s] ---
id_res.vel.rms_B        = vel.B.v_rms_global;
id_res.vel.rms_A1       = vel.A1.v_rms_energy;
id_res.vel.peak_B       = vel.B.v_peak;
id_res.vel.p2p_B        = vel.B.v_p2p;
id_res.vel.crest_factor = vel.B.crest_factor;
id_res.vel.kurtosis_B   = mean((vel.B.v_t_mms - mean(vel.B.v_t_mms)).^4) / (std(vel.B.v_t_mms, 1)^4);
f_valid_vec             = sig.f(valid_f);
[id_res.vel.spec_max, idx_v_all] = max(vel.A1.V_mean_mms(valid_f));
id_res.vel.f_dom_global = f_valid_vec(idx_v_all);
id_res.vel.V_1X         = harm_V_mms(1);
id_res.vel.energy_1X_pct = (fund_v_pow / total_v_pow) * 100;

% --- Parametry obrotowe ---
id_res.rpm.f0_bin       = f0_stm32_bin;
id_res.rpm.rpm_bin      = f0_stm32_bin * 60;
id_res.rpm.f0_parab     = f0_stm32_parab;
id_res.rpm.rpm_parab    = f0_stm32_parab * 60;
id_res.rpm.f0_highres   = f0_highres;
id_res.rpm.rpm_highres  = f0_highres * 60;
id_res.rpm.frames       = rpm_per_frame;
id_res.rpm.std_rpm      = std(rpm_per_frame);

%% 3.5. RAPORT IDENTYFIKACYJNY I TABELE W COMMAND WINDOW
fprintf('\n====================================================================\n');
fprintf('   RAPORT IDENTYFIKACJI URZĄDZENIA: GOLARKA TONDEO ECO-M (stan ustalony)\n');
fprintf('====================================================================\n');
fprintf('1. Częstotliwość podstawowa wału (1X):\n');
fprintf('   - Prążek surowy STM32 (df = 6.25 Hz)   : %.2f Hz  ->  %.0f RPM\n', id_res.rpm.f0_bin, id_res.rpm.rpm_bin);
fprintf('   - Interpolacja paraboliczna (STM32)    : %.2f Hz  ->  %.0f RPM\n', id_res.rpm.f0_parab, id_res.rpm.rpm_parab);
fprintf('   - Widmo wysokiej rozdz. (time_data)    : %.2f Hz  ->  %.0f RPM (odch. std = %.1f RPM)\n', ...
    id_res.rpm.f0_highres, id_res.rpm.rpm_highres, id_res.rpm.std_rpm);
fprintf('2. Udział energii składowej obrotowej 1X:\n');
fprintf('   - W całkowitej energii przyspieszenia  : %.1f%% (dominują wyższe harmoniczne ostrza)\n', id_res.acc.energy_1X_pct);
fprintf('   - W całkowitej energii prędkości drgań : %.1f%% (dominuje ruch podstawowy napędu)\n\n', id_res.vel.energy_1X_pct);

% Tabela 1: Struktura harmoniczna 1X .. 10X
T_harm = table(harm_order, harm_f_teor, harm_f_meas, harm_A_ms2, harm_V_mms, ...
    'VariableNames', {'Harmoniczna', 'f_teoretyczna_Hz', 'f_zmierzona_Hz', 'Amplituda_A_ms2', 'Amplituda_V_mms'});
fprintf('--- TABELA 3A: STRUKTURA HARMONICZNA (1X - 10X) ---\n');
disp(T_harm);

% Tabela 2: Najważniejsze parametry przyspieszenia i prędkości
Parametr_Diag = { ...
    'Wartość skuteczna RMS (czas / Parseval)'; ...
    'Wartość szczytowa (Peak z przebiegu czasowego)'; ...
    'Wartość międzyszczytowa (Peak-to-Peak)'; ...
    'Współczynnik szczytu (Crest Factor)'; ...
    'Kurtoza sygnału (Kurtosis)'; ...
    'Amplituda składowej obrotowej 1X (~107 Hz)'; ...
    'Udział energii składowej 1X w widmie [%]'; ...
    'Częstotliwość dominująca całego widma [Hz]'; ...
    'Amplituda główna przy f_dom_global' ...
};

Przyspieszenie_ms2 = [ ...
    id_res.acc.rms; ...
    id_res.acc.peak; ...
    id_res.acc.p2p; ...
    id_res.acc.crest_factor; ...
    id_res.acc.kurtosis; ...
    id_res.acc.A_1X; ...
    id_res.acc.energy_1X_pct; ...
    id_res.acc.f_dom_global; ...
    id_res.acc.spec_max ...
];

Predkosc_mms = [ ...
    id_res.vel.rms_B; ...
    id_res.vel.peak_B; ...
    id_res.vel.p2p_B; ...
    id_res.vel.crest_factor; ...
    id_res.vel.kurtosis_B; ...
    id_res.vel.V_1X; ...
    id_res.vel.energy_1X_pct; ...
    id_res.vel.f_dom_global; ...
    id_res.vel.spec_max ...
];

fprintf('--- TABELA 3B: ZBIORCZE PARAMETRY DIAGNOSTYCZNE URZĄDZENIA ---\n');
disp(table(Parametr_Diag, Przyspieszenie_ms2, Predkosc_mms));

%% 3.6. WIZUALIZACJA IDENTYFIKACYJNA
figure('Name', 'Krok 3: Identyfikacja Tondeo Eco-M (RPM i harmoniczne)', 'Color', 'w', 'Position', [100 100 1300 760]);

% 1. Zbliżenie pasma obrotowego silnika (60-150 Hz): STM32 vs High-Res FFT
subplot(2, 2, 1);
plot(f_hi, A_hi_ms2, 'Color', [0.15 0.45 0.75], 'LineWidth', 1.3, 'DisplayName', 'High-Res FFT (time\_data, \Deltaf = 0.16 Hz)'); hold on;
stem(sig.f(rpm_mask), A_mean_ms2(rpm_mask), 'r', 'LineWidth', 1.3, 'MarkerFaceColor', 'r', 'DisplayName', 'Prążki STM32 (\Deltaf = 6.25 Hz)');
xline(id_res.rpm.f0_parab, '--k', sprintf('f_0 = %.2f Hz (%.0f RPM)', id_res.rpm.f0_parab, id_res.rpm.rpm_parab), ...
    'LabelVerticalAlignment', 'top', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on; xlim(cfg.rpm_band_hz);
xlabel('Częstotliwość [Hz]'); ylabel('Amplituda |A(f)| [m/s^2]');
title('Identyfikacja częstotliwości podstawowej silnika (pasmo 60–150 Hz)');
legend('Location', 'northeast');

% 2. Stabilność prędkości obrotowej w stanie ustalonym (5.12 - 11.52 s)
subplot(2, 2, 2);
plot(sig.t_frames, id_res.rpm.frames, '-o', 'Color', [0.20 0.60 0.35], 'MarkerSize', 4, 'LineWidth', 1.2); hold on;
yline(id_res.rpm.rpm_parab, '--k', sprintf('Średnia = %.0f RPM (\\sigma = %.1f RPM)', ...
    id_res.rpm.rpm_parab, id_res.rpm.std_rpm), 'LineWidth', 1.2);
grid on; xlim([sig.t_frames(1) sig.t_frames(end)]); ylim([6100 6800]);
xlabel('Czas [s]'); ylabel('Prędkość obrotowa [RPM]');
title('Stabilność obrotów golarki w stanie ustalonym');

% 3. Widmo harmoniczne 1X - 10X (porównanie przyspieszenia i prędkości)
subplot(2, 1, 2);
yyaxis left;
bar(harm_order - 0.15, harm_A_ms2, 0.3, 'FaceColor', [0.15 0.45 0.75]);
ylabel('Amplituda przyspieszenia |A| [m/s^2]');
yyaxis right;
bar(harm_order + 0.15, harm_V_mms, 0.3, 'FaceColor', [0.85 0.33 0.10]);
ylabel('Amplituda prędkości |V| [mm/s]');
grid on; xticks(1:cfg.n_harmonics);
xticklabels(arrayfun(@(h) sprintf('%dX (%.0f Hz)', h, harm_f_meas(h)), harm_order, 'UniformOutput', false));
xlabel('Kolejna harmoniczna obrotowa');
title('Rozkład energii na harmoniczne 1X–10X: wysoka częstotliwość w przyspieszeniu vs 1X w prędkości');



%% CUSTOM Bezfazowy filtr górnoprzepustowy Butterwortha 4. rzędu
function y = hp_butter4_zerophase(x, fc, fs)
    % Dwie sekcje 2. rzędu o dobrociach Q1 i Q2 dające charakterystykę Butterwortha 4. rzędu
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

