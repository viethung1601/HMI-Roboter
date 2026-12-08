clear;
clc;
robotIP = '192.168.0.10';
cruisingAltitude = 0.45;
constraintType = int32(0);
speeds = [0, 0];
duration = 0;
Simulink.importExternalCTypes(which('kortex_wrapper_data.h'));
gen3Kinova = kortex();
gen3Kinova.ip_address = robotIP;
gen3Kinova.user = 'admin';
gen3Kinova.password = 'admin';
isOk = gen3Kinova.CreateRobotApisWrapper();
if ~isOk
    error('Could not connect to Kinova Gen3');
end
disp('Successfully connected to robot.');
input('Move robot manually to position B and press ENTER.');
[isOk, baseFb, actuatorFb, interconnectFb]=gen3Kinova.SendRefreshFeedback();
if ~isOk
    error('Could not read robot feedback.');
end
B=[baseFb.tool_pose(1),baseFb.tool_pose(2),baseFb.tool_pose(3),baseFb.tool_pose(4),baseFb.tool_pose(5),baseFb.tool_pose(6)]
disp('Position B saved:');
disp(B);
input('Move robot manually to position A and press ENTER.');
[isOk, baseFb, actuatorFb, interconnectFb]=gen3Kinova.SendRefreshFeedback();
if ~isOk
    error('Could not read robot feedback.');
end
A=[baseFb.tool_pose(1),baseFb.tool_pose(2),baseFb.tool_pose(3),baseFb.tool_pose(4),baseFb.tool_pose(5),baseFb.tool_pose(6)]
disp('Position A saved:');
disp(A);
P1 = A;
P1(3) = cruisingAltitude;
P2 = B;
P2(3) = cruisingAltitude;
P3 = B;
disp(P1);
disp(P2);
disp(P3);
input('Press ENTER to start Cartesian movement.');
gen3Kinova.SendToolCommand(int32(2),0,-1);
moveCartesian(gen3Kinova, P1,0);
pause(10);
moveCartesian(gen3Kinova, P2,0);
pause(10);
moveCartesian(gen3Kinova, P3,0);
disp('Movement completed.');
input('Press ENTER to terminate program.');
gen3Kinova.DestroyRobotApisWrapper();
disp('Robot connection closed.');
gen3Kinova.SendToolCommand(int32(2),0,1);
function moveCartesian(robot, target,duration)
constraintType = int32(0);
speeds = [0, 0];
isOk = robot.SendCartesianPose(target, constraintType, speeds, duration);
if ~isOk
    error('Cartesian movement command failed.');
end
disp('Cartesian target command sent.');
end
