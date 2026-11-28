classdef RaceReplayFFmpegWriter < handle
    %RACEREPLAYFFMPEGWRITER Stream RGB frames to an available H.264 hardware encoder.
    properties (Access = private)
        Process
        ErrorTask
        Stream
        Closed (1, 1) logical = false
        EncoderName (1, 1) string = ""
    end
    methods
        function writer = RaceReplayFFmpegWriter(file, encoder, rate, resolution)
            arguments
                file (1, 1) string
                encoder (1, 1) struct
                rate (1, 1) double
                resolution (1, 2) double
            end
            settings = raceReplayEncoderSettings(encoder.Name);
            writer.EncoderName = encoder.Name;
            args = ["-hide_banner", "-loglevel", "error", "-nostats", "-y", settings.DeviceArgs, ...
                "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", ...
                string(sprintf('%dx%d', resolution)), "-framerate", string(rate), ...
                "-i", "pipe:0", "-an", settings.CodecArgs, "-movflags", "+faststart", file];
            [writer.Process, writer.ErrorTask] = startRaceReplayProcess( ...
                encoder.FFmpegPath, args, RedirectInput = true);
            writer.Stream = writer.Process.StandardInput.BaseStream;
        end

        function writeVideo(writer, rgb)
            % MATLAB is column-major; FFmpeg expects interleaved, row-major RGB.
            bytes = reshape(permute(rgb, [3, 2, 1]), [], 1);
            try
                writer.Stream.Write(bytes, 0, numel(bytes));
            catch exception
                if writer.Process.HasExited
                    error("FSAE:Replay:GPUEncode", "%s stopped: %s", ...
                        writer.EncoderName, char(writer.ErrorTask.Result));
                end
                rethrow(exception)
            end
        end

        function close(writer)
            if writer.Closed, return; end
            writer.Stream.Close();
            if ~writer.Process.WaitForExit(30000)
                writer.Process.Kill();
                writer.Process.WaitForExit();
                error("FSAE:Replay:GPUEncodeTimeout", "%s did not finish within 30 seconds.", writer.EncoderName);
            end
            assert(writer.Process.ExitCode == 0, "FSAE:Replay:GPUEncode", ...
                "%s failed: %s", writer.EncoderName, char(writer.ErrorTask.Result));
            writer.Closed = true;
        end

        function delete(writer)
            if ~isempty(writer.Stream)
                try writer.Stream.Close(); catch, end
                writer.Stream = [];
            end
            if ~isempty(writer.Process)
                try
                    if ~writer.Process.HasExited
                        writer.Process.Kill();
                        writer.Process.WaitForExit(5000);
                    end
                catch
                end
                try writer.Process.Dispose(); catch, end
                writer.Process = [];
            end
        end
    end
end
