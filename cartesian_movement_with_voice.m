clear;
clc;
Simulink.importExternalCTypes(which('kortex_wrapper_data.h'));
robotIp = '192.168.0.10';
cruisingAltitude = 0.45;
speeds = [0, 0];
duration = 0;
fs = 16000;

client = speechClient("whisper", ModelSize="small", ...
                      Language="german", Segmentation="none");
rec = audiorecorder(fs, 16, 1);
gen3Kinova = createRobot(robotIp);
startPose = savePosition(gen3Kinova);
A = [];
B = [];

while true
    reply = input('ENTER to speak, q to quit: ', 's');
    if strcmp(reply, 'q'), break; end
    disp('Listening (4 s)...');
    recordblocking(rec, 4);
    txt = string(speech2text(getaudiodata(rec), fs, Client=client));
    disp("Heard: " + txt);

    words = cleanText(txt);
    has = @(list) any(ismember(words, list));
    if has("nicht"), continue; end

    target = [];
    if has("a") && ~has("b"), target = A; end
    if has("b") && ~has("a"), target = B; end

    try
        if has(["speichere", "speichern"])
            if has("a") && ~has("b")
                A = savePosition(gen3Kinova);
            elseif has("b") && ~has("a")
                B = savePosition(gen3Kinova);
            else
                disp('Say A or B.');
            end
        elseif has(["gehe", "geh", "fahre"])
            if has(["ausgangsposition"])
                moveAbove(gen3Kinova, startPose, cruisingAltitude, speeds, duration);
                moveCartesian(gen3Kinova, startPose, speeds, duration);
            elseif isempty(target)
                disp('Unknown or unsaved point.');
            elseif has("über")
                moveAbove(gen3Kinova, target, cruisingAltitude, speeds, duration);
            else
                moveDown(gen3Kinova, target, speeds, duration);
            end
        elseif has(["öffne", "öffnen"])
            openGrip(gen3Kinova);
            pause(8);
        elseif has(["greife", "greif", "schließe", "schließen"])
            closeGrip(gen3Kinova);
            pause(8);
        else
            disp('Command not understood.');
        end
    catch err
        disp(['Error: ' err.message]);
        try
            gen3Kinova.StopAction();
        catch
            disp('StopAction failed. Use the E-Stop if the robot is still moving.');
        end
    end
end
destroyRobot(gen3Kinova);

function words = cleanText(txt)
    s = regexprep(lower(txt), '[.,!?]', '');
    words = split(strtrim(s));
end

function moveAbove(robot, target, altitude, speeds, duration)
    now = savePosition(robot);
    now(3) = altitude;
    above = target;
    above(3) = altitude;
    moveCartesian(robot, now, speeds, duration);     % straight up
    moveCartesian(robot, above, speeds, duration);   % horizontal
end

function moveDown(robot, target, speeds, duration)
    now = savePosition(robot);
    if norm(now(1:2) - target(1:2)) > 0.02
        disp('Not above this point yet. Say "gehe ueber ..." first.');
        return;
    end
    moveCartesian(robot, target, speeds, duration);
end

function robot = createRobot(ip)
    robot = kortex();
    robot.ip_address = ip;
    robot.user = 'admin';
    robot.password = 'admin';
    isOk = robot.CreateRobotApisWrapper();
    if ~isOk
        error('Could not connect to Kinova Gen3');
    end
    disp('Successfully connected to robot.');
end

function destroyRobot(robot)
    robot.DestroyRobotApisWrapper();
    disp('Robot connection closed.');
end

function point = savePosition(robot)
    [isOk, baseFb, ~, ~] = robot.SendRefreshFeedback();
    if ~isOk
        error('Could not read robot feedback.');
    end
    point = double(baseFb.tool_pose(:))';
    disp('Position saved:');
    disp(point);
end

function moveCartesian(robot, target, speeds, duration)
    constraintType = int32(0);
    isOk = robot.SendCartesianPose(target, constraintType, speeds, duration);
    if ~isOk
        error('Cartesian movement command failed.');
    end
    disp('Cartesian target command sent.');
    waitUntilReached(robot, target);
end

function openGrip(robot)
    isOk = robot.SendToolCommand(int32(2), 0, 1);
    if ~isOk
        error('Gripper command failed.');
    end
    disp('Opening gripper.');
end

function closeGrip(robot)
    isOk = robot.SendToolCommand(int32(2), 0, -1);
    if ~isOk
        error('Gripper command failed.');
    end
    disp('Closing gripper.');
end

function waitUntilReached(robot, target)
    t = tic;
    while true
        [isOk, baseFb] = robot.SendRefreshFeedback();
        if ~isOk
            error('Could not read robot feedback.');
        end
        current = double(baseFb.tool_pose(:))';
        positionErr = norm(current(1:3) - target(1:3));
        angleErr = mod(current(4:6) - target(4:6) + 180, 360) - 180;
        if positionErr < 0.005 && all(abs(angleErr) < 2)
            break;
        end
        if toc(t) > 20
            error('Target not reached after 20 s.');
        end
        pause(0.1);
    end
end