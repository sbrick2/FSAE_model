function writeRaceReplayJobMessage(folder, name, payload)
%WRITERACEREPLAYJOBMESSAGE Publish a complete message to the UI process.
temporary = string(tempname(folder)) + ".mat";
cleanup = onCleanup(@() removeTemporary(temporary));
save(temporary, "payload", "-v7");
destination = fullfile(folder, name + ".mat");
if ispc
    % movefile(..., 'f') can remove the destination before renaming the source.
    % Replace on the same volume instead, keeping a complete snapshot visible.
    % MATLAB load may briefly hold the old file without delete sharing.
    for attempt = 1:21
        try
            if isfile(destination)
                System.IO.File.Replace(char(temporary), char(destination), []);
            else
                System.IO.File.Move(char(temporary), char(destination));
            end
            break
        catch exception
            if attempt == 21
                error("FSAE:Replay:JobMessage", "%s", exception.message);
            end
            pause(0.025);
        end
    end
else
    [success, message] = movefile(temporary, destination, "f");
    assert(success, "FSAE:Replay:JobMessage", "%s", message);
end
clear cleanup
end

function removeTemporary(file)
if isfile(file), delete(file); end
end
