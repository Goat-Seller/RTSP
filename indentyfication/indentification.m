%% Analiza widma przyspieszenia i prędkości drgań z danych STM32 (meas1.mat -> freq_data)
clear; clc; close all;

%% 1. PARAMETRY ZGODNE Z FIRMWARE STM32 (adxl345.h / adxl345.c / main.c)
filename   = 'meas1.mat';
fs         = 3200;          % ODR_3200HZ w ADXL345 [Hz]
N_fft      = 512;           % FFT_BUFFER_SIZE
n_bins     = N_fft/2 + 1;   % FFT_NBINS = 257
df         = fs / N_fft;    % Rozdzielczość widmowa = 6.25 Hz
G_TO_MS2   = 9.80665;       % Przelicznik [g] -> [m/s^2]
HANN_CG    = 0.5;           % Wzmocnienie koherentne okna Hanna (niekompensowane w main.c)
HANN_ENBW  = 0.375;         % Średni kwadrat okna Hanna: mean(w.^2) = 3/8 (do Parsevala)

% Dolna częstotliwość odcięcia przy całkowaniu do prędkości [Hz]
% (pomija DC = 0 Hz oraz prążek 6.25 Hz, aby uniknąć wzmocnienia szumu 1/f)
f_min      = 10;            

%% 2. WCZYTANIE I PODZIAŁ freq_data NA RAMKI FFT
S = load(filename, 'freq_data');
raw_fft = double(S.freq_data(:));

if mod(numel(raw_fft), n_bins) ~= 0
    error('Długość freq_data (%d) nie jest wielokrotnością FFT_NBINS (%d).', numel(raw_fft), n_bins);
end

n_frames = numel(raw_fft) / n_bins;   % Dla meas1.mat: 23644 / 257 = 92 ramki
dt_frame = N_fft / fs;                % Czas trwania jednej ramki = 0.16 s

% Macierz [257 prążków x 92 ramki] w [g] (dokładnie tak, jak wysyła STM32)
A_stm32_g = reshape(raw_fft, n_bins, n_frames);
f = (0:n_bins-1)' * df;               % Wektor częstotliwości 0 : 6.25 : 1600 Hz
t_frames = (0:n_frames-1) * dt_frame; % Oś czasu ramek [s]

% Zakres ramek do uśrednienia (domyślnie wszystkie; zmień np. na 15:85, jeśli pomijasz rozruch)
frames_sel = 1:n_frames;

%% 3. PRZELICZENIE NA WIDMO PRZYSPIESZENIA [m/s^2] I PRĘDKOŚCI DRGAŃ [mm/s]
% Amplituda sinusoidalna skorygowana o tłumienie okna Hanna (CG = 0.5)
A_amp_ms2 = (A_stm32_g / HANN_CG) * G_TO_MS2;   % [m/s^2]

% Widmo amplitudowe prędkości drgań: V(f) = A(f) / (2*pi*f) * 1000 [mm/s]
valid_f = (f >= f_min);
V_amp_mms = zeros(size(A_amp_ms2));
V_amp_mms(valid_f, :) = (A_amp_ms2(valid_f, :) ./ (2 * pi * f(valid_f))) * 1000;

% Widma uśrednione z wybranych ramek
A_mean_ms2 = mean(A_amp_ms2(:, frames_sel), 2);
V_mean_mms = mean(V_amp_mms(:, frames_sel), 2);

%% 4. OBLICZENIE PARAMETRÓW DLA KAŻDEJ RAMKI I UŚREDNIONYCH WIDM
% --- Wartości skuteczne RMS z twierdzenia Parsevala (z korekcją mocy okna Hanna) ---
% W main.c dla k = 1..255 zapisano 2*|X[k]|/N, a dla k = 0 i 256: |X[k]|/N.
A_raw_ms2 = A_stm32_g * G_TO_MS2;
a_rms_per_frame = sqrt((0.5 * sum(A_raw_ms2(2:end-1, :).^2, 1) + A_raw_ms2(end, :).^2) / HANN_ENBW);

V_raw_mms = zeros(size(A_raw_ms2));
V_raw_mms(valid_f, :) = (A_raw_ms2(valid_f, :) ./ (2 * pi * f(valid_f))) * 1000;
v_rms_per_frame = sqrt((0.5 * sum(V_raw_mms(2:end-1, :).^2, 1) + V_raw_mms(end, :).^2) / HANN_ENBW);

% --- Częstotliwości dominujące i amplitudy prążków w widmie uśrednionym ---
[a_peak_spec, idx_a] = max(A_mean_ms2(2:end));   % pomijamy DC (k=1 -> 0 Hz)
f_dom_a = f(idx_a + 1);

[v_peak_spec, idx_v] = max(V_mean_mms(valid_f));
f_valid_vec = f(valid_f);
f_dom_v = f_valid_vec(idx_v);

% --- Środek ciężkości widma (Spectral Centroid) ---
centroid_a = sum(f(2:end) .* A_mean_ms2(2:end)) / sum(A_mean_ms2(2:end));
centroid_v = sum(f_valid_vec .* V_mean_mms(valid_f)) / sum(V_mean_mms(valid_f));

% --- Kurtoza widmowa i płaskość widma (Spectral Flatness) ---
spec_kurt_a = mean((A_mean_ms2(2:end) - mean(A_mean_ms2(2:end))).^4) / (std(A_mean_ms2(2:end), 1)^4);
spec_kurt_v = mean((V_mean_mms(valid_f) - mean(V_mean_mms(valid_f))).^4) / (std(V_mean_mms(valid_f), 1)^4);

flatness_a = exp(mean(log(A_mean_ms2(2:end) + eps))) / mean(A_mean_ms2(2:end));
flatness_v = exp(mean(log(V_mean_mms(valid_f) + eps))) / mean(V_mean_mms(valid_f));

%% 5. WYŚWIETLENIE WYNIKÓW W COMMAND WINDOW
Parametr = { ...
    'Liczba przeanalizowanych ramek FFT'; ...
    'Wartość skuteczna RMS (średnia z ramek, Parseval)'; ...
    'Maksymalne RMS w pojedynczej ramce'; ...
    'Częstotliwość dominująca f_dom [Hz]'; ...
    'Prędkość obrotowa / cykl pracy przy f_dom [RPM]'; ...
    'Amplituda główna w widmie przy f_dom'; ...
    'Środek ciężkości widma (Centroid) [Hz]'; ...
    'Kurtoza widmowa [-]'; ...
    'Płaskość widma (Spectral Flatness) [-]' ...
};

Przyspieszenie_ms2 = [ ...
    numel(frames_sel); ...
    mean(a_rms_per_frame(frames_sel)); ...
    max(a_rms_per_frame(frames_sel)); ...
    f_dom_a; ...
    f_dom_a * 60; ...
    a_peak_spec; ...
    centroid_a; ...
    spec_kurt_a; ...
    flatness_a ...
];

Predkosc_mms = [ ...
    numel(frames_sel); ...
    mean(v_rms_per_frame(frames_sel)); ...
    max(v_rms_per_frame(frames_sel)); ...
    f_dom_v; ...
    f_dom_v * 60; ...
    v_peak_spec; ...
    centroid_v; ...
    spec_kurt_v; ...
    flatness_v ...
];

fprintf('=== ANALIZA WIDMOWA Z freq_data (%d ramek x %d prążków, df = %.2f Hz) ===\n', ...
    n_frames, n_bins, df);
disp(table(Parametr, Przyspieszenie_ms2, Predkosc_mms));

%% 6. WYKRESY: WIDMA UŚREDNIONE, SPEKTROGRAMY I PRZEBIEG RMS W CZASIE
figure('Name', 'Analiza FFT z STM32 (meas1.mat)', 'Color', 'w', 'Position', [80 80 1300 800]);

% 1. Uśrednione widmo przyspieszenia [m/s^2]
subplot(2, 3, 1);
plot(f, A_mean_ms2, 'Color', [0.15 0.45 0.75], 'LineWidth', 1.2); hold on;
plot(f_dom_a, a_peak_spec, 'ro', 'MarkerFaceColor', 'r');
grid on; xlim([0 fs/2]);
xlabel('Częstotliwość [Hz]'); ylabel('Amplituda |A(f)| [m/s^2]');
title(sprintf('Widmo przyspieszenia | f_{dom} = %.2f Hz', f_dom_a));

% 2. Uśrednione widmo prędkości drgań [mm/s]
subplot(2, 3, 2);
plot(f, V_mean_mms, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2); hold on;
plot(f_dom_v, v_peak_spec, 'ko', 'MarkerFaceColor', 'k');
grid on; xlim([0 fs/2]);
xlabel('Częstotliwość [Hz]'); ylabel('Amplituda |V(f)| [mm/s]');
title(sprintf('Widmo prędkości (f >= %d Hz) | f_{dom} = %.2f Hz (%.0f RPM)', ...
    f_min, f_dom_v, f_dom_v * 60));

% 3. Zmiana a_RMS i v_RMS w kolejnych ramkach (widać rozruch / pracę ustaloną)
subplot(2, 3, 3);
yyaxis left;
plot(t_frames, a_rms_per_frame, '-o', 'MarkerSize', 3, 'LineWidth', 1);
ylabel('a_{RMS} [m/s^2]');
yyaxis right;
plot(t_frames, v_rms_per_frame, '-s', 'MarkerSize', 3, 'LineWidth', 1);
ylabel('v_{RMS} [mm/s]');
grid on; xlabel('Czas pomiaru [s]');
title('Ewolucja energii drgań w kolejnych ramkach');

% 4. Spektrogram przyspieszenia
subplot(2, 3, 4);
imagesc(t_frames, f, A_amp_ms2); axis xy; colorbar;
xlabel('Czas [s]'); ylabel('Częstotliwość [Hz]');
title('Spektrogram przyspieszenia [m/s^2]');

% 5. Spektrogram prędkości
subplot(2, 3, 5);
imagesc(t_frames, f, V_amp_mms); axis xy; colorbar;
xlabel('Czas [s]'); ylabel('Częstotliwość [Hz]');
title('Spektrogram prędkości [mm/s]');

% 6. Zbliżenie widma prędkości na pasmo robocze 10–300 Hz
subplot(2, 3, 6);
plot(f, V_mean_mms, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.3);
grid on; xlim([10 300]);
xlabel('Częstotliwość [Hz]'); ylabel('Amplituda |V(f)| [mm/s]');
title('Widmo prędkości — pasmo podstawowe (10–300 Hz)');