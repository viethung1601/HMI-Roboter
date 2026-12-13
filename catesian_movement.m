clear;
clc;

Simulink.importExternalCTypes(which('kortex_wrapper_data.h'));
robotIp = '192.168.0.10';

cruisingAltitude = 0.45;
constraintType = int32(0);
speeds = [0, 0];
duration = 0;

gen3Kinova = createRobot(robotIp);
startPose = savePosition(gen3Kinova); 

input('Move robot manually to position B and press ENTER.');
B = savePosition(gen3Kinova);

input('Move robot manually to position A and press ENTER.');
A = savePosition(gen3Kinova);

P1 = A;
P1(3) = cruisingAltitude;
P2 = B;
P2(3) = cruisingAltitude;

input('Press ENTER to start Cartesian movement.');
moveCartesian(gen3Kinova, P1, speeds, duration);
openGrip(gen3Kinova);
pause(5);
moveCartesian(gen3Kinova, A, speeds, duration);
closeGrip(gen3Kinova);
pause(8)
moveCartesian(gen3Kinova, P1, speeds, duration);
moveCartesian(gen3Kinova, P2, speeds, duration);
moveCartesian(gen3Kinova, B, speeds, duration);
openGrip(gen3Kinova);
pause(8);
moveCartesian(gen3Kinova, P2, speeds, duration);
moveCartesian(gen3Kinova, startPose, speeds, duration);
disp('Movement completed.');

input('Press ENTER to terminate program.');
destroyRobot(gen3Kinova);

function robot = createRobot(ip)
    robot = kortex();
    robot.ip_address = ip;
    robot.user = 'admin';
    robot.password = 'admin';

    isOk = gen3Kinova.CreateRobotApisWrapper();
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
    point = [baseFb.tool_pose(1),baseFb.tool_pose(2),baseFb.tool_pose(3),baseFb.tool_pose(4),baseFb.tool_pose(5),baseFb.tool_pose(6)]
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
    toolCmd = 1;
    toolDuration = 0;
    toolCommand = int32(2);

    isOk = robot.SendToolCommand(toolCommand, toolDuration, toolCmd);
   
    if isOk
        disp('Command sent to the gripper. Wait for the gripper to close.')
    else
        error('Command Error.');
    end
end

function closeGrip(robot)
    toolCmd = -1;
    toolDuration = 0;
    toolCommand = int32(2);

    isOk = robot.SendToolCommand(toolCommand, toolDuration, toolCmd);

    if isOk
        disp('Command sent to the gripper. Wait for the gripper to close.')
    else
        error('Command Error.');
    end
end

function waitUntilReached(robot, target)
    t = tic;
    while true
        [isOk, baseFb] = robot.SendRefreshFeedback();
        if ~isOk
            error('Command error'); 
        end

        current = double(baseFb.tool_pose(:))';
        positionErr = norm(current(1:3) - target(1:3));
        angleErr = mod(current(4:6) - target(4:6) + 180, 360) - 180;

        if positionErr < 0.005 && all(abs(angleErr) < 2)  
            break;
        end
        if toc(t) > 20
            error('after 20s still not reached'); 
        end

        pause(0.1);
    end
end