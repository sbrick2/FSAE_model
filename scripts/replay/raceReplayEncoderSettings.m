function settings = raceReplayEncoderSettings(name)
%RACEREPLAYENCODERSETTINGS Shared hardware setup for probing and RGB encoding.
arguments
    name (1, 1) string {mustBeMember(name, ["h264_nvenc", "h264_qsv", "h264_amf"])}
end
settings = struct("DeviceArgs", strings(1, 0), "CodecArgs", strings(1, 0));
switch name
    case "h264_nvenc"
        settings.CodecArgs = ["-c:v", name, "-preset", "p4", "-tune", "hq", ...
            "-rc", "vbr", "-cq", "18", "-b:v", "0", "-pix_fmt", "yuv420p"];
    case "h264_qsv"
        % Select an Intel adapter explicitly on systems with several vendors.
        settings.DeviceArgs = ["-init_hw_device", ...
            "d3d11va=replayintel:,vendor_id=0x8086", "-init_hw_device", ...
            "qsv=replayqsv@replayintel", "-filter_hw_device", "replayqsv"];
        settings.CodecArgs = ["-c:v", name, "-preset", "medium", ...
            "-global_quality", "18", "-pix_fmt", "nv12"];
    case "h264_amf"
        settings.DeviceArgs = ["-init_hw_device", ...
            "d3d11va=replayamd:,vendor_id=0x1002", "-filter_hw_device", "replayamd"];
        settings.CodecArgs = ["-c:v", name, "-quality", "balanced", "-rc", "cqp", ...
            "-qp_i", "18", "-qp_p", "18", "-qp_b", "18", "-pix_fmt", "nv12"];
end
end
