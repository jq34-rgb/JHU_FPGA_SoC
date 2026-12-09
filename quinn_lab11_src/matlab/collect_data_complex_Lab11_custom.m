% collect_data_complex.m — Optimized Lab 11 Real-Time SDR Monitor
import java.net.*
import java.io.*
import java.nio.*

disp('Lab 11 Real-time SDR data monitor');
disp('Close the figure window (or press Ctrl+C) to stop cleanly.');

complex_samples_per_packet = 256;
samples_per_packet         = complex_samples_per_packet * 2;
port                       = 25344;
fftsize_packets            = 16;
fs                         = 125e6 / (40 * 64); % 48,828.125 Hz
bytes_per_packet           = 2 * samples_per_packet + 4; % 1028 bytes

N     = fftsize_packets * complex_samples_per_packet; % 4096 complex samples
freqs = (0:N-1) * (fs / N);

% Toolbox-free Hann window (row vector matching datafloat)
win = 0.5 - 0.5 * cos(2 * pi * (0:N-1) / (N - 1));

% Close any stale socket left in the workspace
try
    socket.close();
catch
end

socket = DatagramSocket(port);
cleanupSocket = onCleanup(@() socket.close()); % Always release port 25344 on exit
socket.setReuseAddress(true);

% Request a large OS receive buffer without shrinking to 1 byte first
try
    socket.setReceiveBufferSize(1000000);
catch
    socket.setReceiveBufferSize(262144);
end

packet = DatagramPacket(zeros(1, bytes_per_packet, 'int8'), bytes_per_packet);

% Drain stale queued packets quickly (1 ms timeout stops as soon as buffer clears)
socket.setSoTimeout(1);
for k = 1:500
    try
        packet.setLength(bytes_per_packet);
        socket.receive(packet);
    catch
        break;
    end
end
socket.setSoTimeout(1000);

% Preallocate sample buffer
fftdata     = zeros(1, fftsize_packets * samples_per_packet, 'int16');
oldpacketct = uint32(0);
firstPacket = true;
missedTotal = 0;

% Build figure and plot handles ONCE for fast real-time updates
fig = figure('Name', 'Lab 11 Real-Time SDR Monitor', 'NumberTitle', 'off');

ax1 = subplot(2, 1, 1);
hSpec = plot(ax1, freqs, zeros(1, N), 'b', 'LineWidth', 1.0);
axis(ax1, [0 fs -40 150]);
grid(ax1, 'on');
xlabel(ax1, 'Frequency (Hz)');
ylabel(ax1, 'Magnitude (dB)');
hTitle = title(ax1, 'Waiting for UDP packets on port 25344...');

ax2 = subplot(2, 1, 2);
hI = plot(ax2, 1:N, zeros(1, N), 'b');
hold(ax2, 'on');
hQ = plot(ax2, 1:N, zeros(1, N), 'r');
hold(ax2, 'off');
grid(ax2, 'on');
xlim(ax2, [1 512]); % Zoom to first 512 samples so I/Q sine waves are clear
xlabel(ax2, 'Sample Index');
ylabel(ax2, 'Amplitude (int16)');
legend(ax2, 'I (Real)', 'Q (Imag)');

while ishandle(fig)
    gotFrame = true;
    for i1 = 1:fftsize_packets
        try
            packet.setLength(bytes_per_packet);
            socket.receive(packet);
            rawData = packet.getData();

            packetct = typecast(rawData(1:4), 'uint32');
            if firstPacket
                firstPacket = false;
            elseif packetct ~= (oldpacketct + uint32(1))
                delta = int64(packetct) - int64(oldpacketct);
                missedTotal = missedTotal + 1;
                fprintf('Missed packet: prev=%u, got=%u (delta=%d)\n', ...
                        oldpacketct, packetct, delta);
            end
            oldpacketct = packetct;

            idxStart = (i1 - 1) * samples_per_packet + 1;
            idxEnd   = i1 * samples_per_packet;
            fftdata(idxStart:idxEnd) = typecast(rawData(5:bytes_per_packet), 'int16');
        catch ME
            fprintf('Receive timed out (%s)\n', ME.message);
            gotFrame = false;
            break;
        end
    end

    if ~gotFrame
        continue;
    end

    datafloat = double(fftdata(1:2:end)) + 1i * double(fftdata(2:2:end));
    spec_dB   = 20 * log10(abs(fft((datafloat + randn(1, N)) .* win)));

    % Update existing plot data in place
    set(hSpec, 'YData', spec_dB);
    set(hI,    'YData', real(datafloat));
    set(hQ,    'YData', imag(datafloat));

    [~, pkIdx] = max(spec_dB);
    set(hTitle, 'String', sprintf('Peak: %.1f Hz | Last Seq: %u | Missed Events: %d', ...
                                  freqs(pkIdx), oldpacketct, missedTotal));
    drawnow limitrate;
end
