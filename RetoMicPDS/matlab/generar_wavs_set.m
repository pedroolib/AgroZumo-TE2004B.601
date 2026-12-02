% WAVs de 30 s (1000 Hz y 1600 Hz) con AWGN + 2 ruidos NOISEX-92 distintos
% y un WAV de 2 min de puro ruido

clear
clc
rng(1)

fs = 16000;
fa = 1000;
fb = 1600;
A = 1;
% SNR total (dB)
SNR_dB = 0;
% duracion del ruido que se lee de cada archivo (s)
dur = 120;

archivos = {'factory1', 'destroyerengine'; 'factory2', 'volvo'; 'buccaneer2', 'f16'};
nombres = {};
senales = {};
Pn = (A^2/2)/10^(SNR_dB/10);

for p = 1:3
    r = zeros(dur*fs, 2);
    for q = 1:2
        [x, fs1] = audioread([archivos{p, q} '.wav']);
        x = x(1:dur*fs1, 1);
        L1 = length(x);
        M1 = round(L1*fs/fs1);
        % remuestreo por FFT -- RECOMENDACION DE AI --
        X = fft(x);
        Y = zeros(M1, 1);
        h = floor(min(L1, M1)/2);
        Y(1:h) = X(1:h);
        Y(M1-h+2:M1) = X(L1-h+2:L1);
        y = real(ifft(Y))*M1/L1;
        y = y - mean(y);
        r(:, q) = y/sqrt(mean(y.^2));
    end

    % ---------------- Tonos de 30 s ----------------
    L = 30*fs;
    t = (0:L-1)'/fs;
    sa = A*sin(2*pi*fa*t);
    sb = A*sin(2*pi*fb*t);
    % sin tono en los primeros 3 s
    sa(1:3*fs) = 0;
    sb(1:3*fs) = 0;

    ruido = randn(L, 1) + r(1:L, 1) + r(1:L, 2);
    ruido = ruido - mean(ruido);
    ruido = sqrt(Pn)*ruido/sqrt(mean(ruido.^2));

    nombres{end+1} = sprintf('tono_1000Hz_%s_%s.wav', archivos{p, 1}, archivos{p, 2});
    senales{end+1} = sa + ruido;
    nombres{end+1} = sprintf('tono_1600Hz_%s_%s.wav', archivos{p, 1}, archivos{p, 2});
    senales{end+1} = sb + ruido;

    % ---------------- 2 min de puro ruido (primera combinacion) ----------------
    if p == 1
        L = 120*fs;
        puro = randn(L, 1) + r(1:L, 1) + r(1:L, 2);
        puro = puro - mean(puro);
        puro = sqrt(Pn)*puro/sqrt(mean(puro.^2));
        nombres{end+1} = 'puro_ruido_2min.wav';
        senales{end+1} = puro;
    end
end

% misma escala en todos los archivos
maximo = 0;
for i = 1:length(senales)
    maximo = max(maximo, max(abs(senales{i})));
end
escala = 0.95/maximo;

if ~exist('wavs_set', 'dir')
    mkdir('wavs_set')
end
for i = 1:length(senales)
    audiowrite(['wavs_set/' nombres{i}], escala*senales{i}, fs)
    fprintf('creado %s\n', nombres{i})
end
fprintf('amplitud del tono = %.4f de escala completa\n', escala*A)
