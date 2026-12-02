% Prueba de ruido - Reto TE2004B, modulo PDS (REQ-AUD-03)
% AWGN + 2 ruidos de NOISEX-92 sobre los tonos de comando. Sin filtros FIR/IIR.
% Los archivos factory1.wav y destroyerengine.wav van en la misma carpeta.

clear
clc
close all
rng(1)

% ---------------- Parametros (iguales a config.h) ----------------
fs = 16000;
N = 1600;
fa = 1000;
fb = 1600;
% amplitud del tono en cuentas ADC -- RECOMENDACION DE AI --
A = 200;
dominancia = 4;
% SNR total para las graficas (dB)
SNR_dB = 0;

archivo1 = 'factory1.wav';
archivo2 = 'destroyerengine.wav';
% segundos de ruido que se usan de cada archivo
dur_ruido = 60;

% ---------------- Ruido 1: leer y remuestrear a 16 kHz ----------------
[x1, fs1] = audioread(archivo1);
x1 = x1(1:dur_ruido*fs1, 1);
L1 = length(x1);
M1 = round(L1*fs/fs1);
% remuestreo por FFT: se copian solo las frecuencias menores a la nueva Nyquist
% -- RECOMENDACION DE AI --
X1 = fft(x1);
Y1 = zeros(M1, 1);
h1 = floor(min(L1, M1)/2);
Y1(1:h1) = X1(1:h1);
Y1(M1-h1+2:M1) = X1(L1-h1+2:L1);
r1 = real(ifft(Y1))*M1/L1;

% ---------------- Ruido 2: leer y remuestrear a 16 kHz ----------------
[x2, fs2] = audioread(archivo2);
x2 = x2(1:dur_ruido*fs2, 1);
L2 = length(x2);
M2 = round(L2*fs/fs2);
X2 = fft(x2);
Y2 = zeros(M2, 1);
h2 = floor(min(L2, M2)/2);
Y2(1:h2) = X2(1:h2);
Y2(M2-h2+2:M2) = X2(L2-h2+2:L2);
r2 = real(ifft(Y2))*M2/L2;

fprintf('%s: Fs original = %d Hz, %d muestras -> %d Hz, %d muestras\n', archivo1, fs1, L1, fs, M1)
fprintf('%s: Fs original = %d Hz, %d muestras -> %d Hz, %d muestras\n', archivo2, fs2, L2, fs, M2)

% se quita la media y se deja cada ruido con potencia 1
r1 = r1 - mean(r1);
r1 = r1/sqrt(mean(r1.^2));
r2 = r2 - mean(r2);
r2 = r2/sqrt(mean(r2.^2));

% ---------------- Comprobacion del remuestreo ----------------
f_orig = (0:L1/2-1)*fs1/L1;
P_orig = 20*log10(abs(X1(1:L1/2))*2/L1 + 1e-12);
f_res = (0:M1/2-1)*fs/M1;
P_res = 20*log10(abs(Y1(1:M1/2))*2/L1 + 1e-12);

figure
subplot(2,1,1)
plot(f_orig, P_orig)
grid on
xlim([0 10000])
ylim([-140 -40])
xlabel('Frecuencia (Hz)')
ylabel('Magnitud (dB)')
title('Ruido 1 original')

subplot(2,1,2)
plot(f_res, P_res)
grid on
xlim([0 10000])
ylim([-140 -40])
xlabel('Frecuencia (Hz)')
ylabel('Magnitud (dB)')
title('Ruido 1 remuestreado a 16 kHz')

% ---------------- Senal de prueba: tono A de 1 s ----------------
L = fs;
t = (0:L-1)'/fs;
s = A*sin(2*pi*fa*t);

% tres componentes de ruido con la misma potencia
n_awgn = randn(L, 1);
n_1 = r1(1:L);
n_2 = r2(1:L);
ruido = n_awgn + n_1 + n_2;

% escalar el ruido total para obtener la SNR pedida
Ps = mean(s.^2);
Pn = mean(ruido.^2);
g = sqrt(Ps/(Pn*10^(SNR_dB/10)));
ruido = g*ruido;
y = s + ruido;

fprintf('SNR medida = %.2f dB\n', 10*log10(Ps/mean(ruido.^2)))

% ---------------- Tiempo ----------------
figure
subplot(2,1,1)
plot(t, s)
grid on
xlim([0 0.02])
xlabel('Tiempo (s)')
ylabel('Cuentas ADC')
title('Tono limpio de 1000 Hz')

subplot(2,1,2)
plot(t, y)
grid on
xlim([0 0.02])
xlabel('Tiempo (s)')
ylabel('Cuentas ADC')
title('Tono con AWGN y NOISEX-92')

% ---------------- FFT de una ventana de 100 ms con Hann ----------------
Nfft = 2048;
n = (0:N-1)';
w = 0.5 - 0.5*cos(2*pi*n/(N-1));
S = fft(s(1:N).*w, Nfft);
Yf = fft(y(1:N).*w, Nfft);
f = (0:Nfft/2-1)*fs/Nfft;
S_dB = 20*log10(abs(S(1:Nfft/2))*2/sum(w) + 1e-6);
Y_dB = 20*log10(abs(Yf(1:Nfft/2))*2/sum(w) + 1e-6);

figure
subplot(2,1,1)
plot(f, S_dB)
grid on
xlim([0 8000])
ylim([-60 60])
xlabel('Frecuencia (Hz)')
ylabel('Magnitud (dB)')
title('FFT del tono limpio')

subplot(2,1,2)
plot(f, Y_dB)
grid on
xlim([0 8000])
ylim([-60 60])
xlabel('Frecuencia (Hz)')
ylabel('Magnitud (dB)')
title('FFT de la senal contaminada')

% ---------------- Curva de estres: deteccion contra SNR, sin filtro ----------------
SNR_lista = 10:-5:-30;
ensayos = 200;
% ventanas seguidas necesarias (DET_MIN_BLOCKS)
ventanas = 3;
tasa = zeros(size(SNR_lista));
falsos = zeros(size(SNR_lista));

% coeficientes de Goertzel
ca = 2*cos(2*pi*fa/fs);
cb = 2*cos(2*pi*fb/fs);

for i = 1:length(SNR_lista)
    % potencia de ruido necesaria para esta SNR
    Pn_obj = (A^2/2)/10^(SNR_lista(i)/10);

    % calibracion del umbral con 1 s de puro ruido (como el comando c)
    % -- RECOMENDACION DE AI --
    ini1 = randi(length(r1) - fs);
    ini2 = randi(length(r2) - fs);
    cal = randn(fs, 1) + r1(ini1:ini1+fs-1) + r2(ini2:ini2+fs-1);
    cal = cal*sqrt(Pn_obj/mean(cal.^2));
    maximo = 0;
    for k = 1:fs/N
        bloque = cal((k-1)*N+1:k*N);
        bloque = bloque - mean(bloque);
        for c = [ca cb]
            v1 = 0;
            v2 = 0;
            for m = 1:N
                v0 = bloque(m) + c*v1 - v2;
                v2 = v1;
                v1 = v0;
            end
            amp = 2*sqrt(v1^2 + v2^2 - c*v1*v2)/N;
            maximo = max(maximo, amp);
        end
    end
    umbral = max(3*maximo, 2);

    aciertos = 0;
    errores = 0;
    for e = 1:ensayos
        % se alterna tono A y tono B
        if mod(e, 2) == 1
            real_tono = 1;
            f0 = fa;
        else
            real_tono = 2;
            f0 = fb;
        end

        largo = ventanas*N;
        tt = (0:largo-1)'/fs;
        tono = A*sin(2*pi*f0*tt + 2*pi*rand);
        ini1 = randi(length(r1) - largo);
        ini2 = randi(length(r2) - largo);
        rr = randn(largo, 1) + r1(ini1:ini1+largo-1) + r2(ini2:ini2+largo-1);
        rr = rr*sqrt(Pn_obj/mean(rr.^2));
        z = tono + rr;

        gana = zeros(1, ventanas);
        for k = 1:ventanas
            bloque = z((k-1)*N+1:k*N);
            bloque = bloque - mean(bloque);

            % Goertzel tono A
            v1 = 0;
            v2 = 0;
            for m = 1:N
                v0 = bloque(m) + ca*v1 - v2;
                v2 = v1;
                v1 = v0;
            end
            ampA = 2*sqrt(v1^2 + v2^2 - ca*v1*v2)/N;

            % Goertzel tono B
            v1 = 0;
            v2 = 0;
            for m = 1:N
                v0 = bloque(m) + cb*v1 - v2;
                v2 = v1;
                v1 = v0;
            end
            ampB = 2*sqrt(v1^2 + v2^2 - cb*v1*v2)/N;

            % decision: umbral + dominancia
            if ampA >= umbral && ampA >= dominancia*ampB
                gana(k) = 1;
            elseif ampB >= umbral && ampB >= dominancia*ampA
                gana(k) = 2;
            end
        end

        if all(gana == real_tono)
            aciertos = aciertos + 1;
        elseif all(gana == 3 - real_tono)
            errores = errores + 1;
        end
    end
    tasa(i) = 100*aciertos/ensayos;
    falsos(i) = 100*errores/ensayos;
    fprintf('SNR = %4d dB | umbral = %7.2f | aciertos = %6.1f %% | comando equivocado = %.1f %%\n', SNR_lista(i), umbral, tasa(i), falsos(i))
end

figure
plot(SNR_lista, tasa, '-o')
grid on
ylim([0 105])
xlabel('SNR (dB)')
ylabel('Deteccion correcta (%)')
title('Goertzel sin filtro: AWGN + factory1 + destroyerengine')
