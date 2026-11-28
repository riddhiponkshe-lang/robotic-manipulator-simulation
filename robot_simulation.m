
clc;
clear;
close all;

%% 3-DOF ROBOTIC MANIPULATOR - FIXED PROJECT
% Elbow-up configuration
% Forward and Inverse Kinematics
% Cubic Trajectory Planning
% Autonomous Pick and Place
% Ground Clearance Verification

%% 1. ROBOT DIMENSIONS

H  = 0.15;       % Shoulder height (m)
L2 = 0.25;       % Link 2 length (m)
L3 = 0.15;       % Link 3 length (m)

cubeSize = 0.05;

%% 2. TARGET POSITIONS

homeTarget  = [0.32,  0.00, 0.25];

pickTarget  = [0.28,  0.10, 0.07];
placeTarget = [0.20, -0.22, 0.07];

% Positions above the cube
pickAbove  = pickTarget  + [0 0 0.10];
placeAbove = placeTarget + [0 0 0.10];

% Complete autonomous sequence
targets = [
    homeTarget;
    pickAbove;
    pickTarget;
    pickAbove;
    placeAbove;
    placeTarget;
    placeAbove;
    homeTarget
];

fprintf('\n====================================\n');
fprintf('  3-DOF ROBOTIC MANIPULATOR PROJECT\n');
fprintf('====================================\n');

%% 3. INVERSE KINEMATICS

jointTargets = zeros(size(targets,1),3);

fprintf('\n--- INVERSE KINEMATICS ---\n');

for k = 1:size(targets,1)

    jointTargets(k,:) = solveIK( ...
        targets(k,:),H,L2,L3);

    calculatedPosition = forwardKinematics( ...
        jointTargets(k,:),H,L2,L3);

    errorMM = norm(calculatedPosition-targets(k,:))*1000;

    fprintf('\nTarget %d\n',k);
    fprintf('Desired:    %.4f %.4f %.4f m\n',targets(k,:));
    fprintf('Calculated: %.4f %.4f %.4f m\n',calculatedPosition);
    fprintf('Position error: %.6f mm\n',errorMM);

    if errorMM > 1
        error('Position accuracy requirement not satisfied.');
    end
end

fprintf('\nAll target positions are within 1 mm tolerance.\n');

%% 4. FORWARD KINEMATICS

fprintf('\n--- FORWARD KINEMATICS ---\n');

for k = 1:size(jointTargets,1)

    position = forwardKinematics( ...
        jointTargets(k,:),H,L2,L3);

    fprintf('Target %d: X=%.3f Y=%.3f Z=%.3f m\n', ...
        k,position(1),position(2),position(3));
end

%% 5. TRANSFORMATION MATRIX

T = transformationMatrix(jointTargets(1,:),H,L2,L3);

fprintf('\nTransformation matrix at home position:\n');
disp(T);

%% 6. CREATE 3D ENVIRONMENT

figure('Name','3-DOF Robotic Manipulator', ...
    'Color','w','Position',[100 80 1100 750]);

ax = axes;
hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('Autonomous 3-DOF Robotic Manipulator - Pick and Place');

xlim([-0.55 0.55]);
ylim([-0.55 0.55]);
zlim([0 0.70]);

view(45,25);

% Ground plane
[Xg,Yg] = meshgrid(-0.55:0.1:0.55);

surf(Xg,Yg,zeros(size(Xg)), ...
    'FaceColor',[0.85 0.85 0.85], ...
    'EdgeColor',[0.7 0.7 0.7]);

% Robot base
[bx,by,bz] = cylinder(0.10,40);
bz = bz*0.06;

surf(bx,by,bz, ...
    'FaceColor',[0.08 0.08 0.08], ...
    'EdgeColor','none');

% Vertical column ending at shoulder height H
[bx2,by2,bz2] = cylinder(0.045,35);
bz2 = bz2*H;

surf(bx2,by2,bz2, ...
    'FaceColor',[0.15 0.15 0.15], ...
    'EdgeColor','none');

% Target markers
plot3(pickTarget(1),pickTarget(2),0.01, ...
    'go','MarkerSize',10,'MarkerFaceColor','g');

plot3(placeTarget(1),placeTarget(2),0.01, ...
    'mo','MarkerSize',10,'MarkerFaceColor','m');

text(pickTarget(1),pickTarget(2),0.035,' PICK');
text(placeTarget(1),placeTarget(2),0.035,' PLACE');

%% 7. CREATE CUBE

initialCubePosition = [
    pickTarget(1), ...
    pickTarget(2), ...
    cubeSize/2
];

cubeHandle = drawCube(initialCubePosition,cubeSize);

%% 8. INITIAL ROBOT MODEL

q = jointTargets(1,:);

[P0,P1,P2,P3] = jointPositions(q,H,L2,L3);

% Link 1
link1 = plot3([P0(1) P1(1)], ...
    [P0(2) P1(2)], ...
    [P0(3) P1(3)], ...
    'Color',[1.0 0.45 0.05], ...
    'LineWidth',10);

% Link 2
link2 = plot3([P1(1) P2(1)], ...
    [P1(2) P2(2)], ...
    [P1(3) P2(3)], ...
    'Color',[0.1 0.7 0.2], ...
    'LineWidth',9);

% Link 3
link3 = plot3([P2(1) P3(1)], ...
    [P2(2) P3(2)], ...
    [P2(3) P3(3)], ...
    'Color',[0.1 0.35 1.0], ...
    'LineWidth',8);

% Red spherical joints
joints = scatter3( ...
    [P0(1) P1(1) P2(1) P3(1)], ...
    [P0(2) P1(2) P2(2) P3(2)], ...
    [P0(3) P1(3) P2(3) P3(3)], ...
    120,'r','filled');

% Gripper
[finger1,finger2] = drawGripper(P3,q,0.045);

%% 9. AUTONOMOUS PICK AND PLACE

segmentDuration = 2;
samplesPerSegment = 60;

totalTime = [];
allAngles = [];
allVelocity = [];
allAcceleration = [];

timeOffset = 0;

fprintf('\n--- AUTONOMOUS SIMULATION STARTED ---\n');

for segment = 1:size(jointTargets,1)-1

    qStart = jointTargets(segment,:);
    qEnd = jointTargets(segment+1,:);

    t = linspace(0,segmentDuration,samplesPerSegment);
    s = t/segmentDuration;

    % Cubic trajectory interpolation
    blend = 3*s.^2 - 2*s.^3;

    qTrajectory = zeros(samplesPerSegment,3);
    velocity = zeros(samplesPerSegment,3);
    acceleration = zeros(samplesPerSegment,3);

    for j = 1:3

        delta = qEnd(j)-qStart(j);

        qTrajectory(:,j) = ...
            qStart(j)+delta*blend';

        velocity(:,j) = ...
            delta*(6*s.*(1-s)/segmentDuration)';

        acceleration(:,j) = ...
            delta*(6-12*s)'/(segmentDuration^2);
    end

    % Save trajectory data without duplicate segment points
    if segment == 1
        firstSample = 1;
    else
        firstSample = 2;
    end

    totalTime = [totalTime; ...
        (timeOffset+t(firstSample:end))'];

    allAngles = [allAngles; ...
        qTrajectory(firstSample:end,:)];

    allVelocity = [allVelocity; ...
        velocity(firstSample:end,:)];

    allAcceleration = [allAcceleration; ...
        acceleration(firstSample:end,:)];

    %% Animate each trajectory segment

    for n = 1:samplesPerSegment

        q = qTrajectory(n,:);

        [A,B,C,D] = jointPositions(q,H,L2,L3);

        % Ground clearance verification
        if min([A(3),B(3),C(3),D(3)]) < -1e-8
            error('Robot joint moved below the ground plane.');
        end

        % Update robot links
        set(link1,'XData',[A(1) B(1)], ...
            'YData',[A(2) B(2)], ...
            'ZData',[A(3) B(3)]);

        set(link2,'XData',[B(1) C(1)], ...
            'YData',[B(2) C(2)], ...
            'ZData',[B(3) C(3)]);

        set(link3,'XData',[C(1) D(1)], ...
            'YData',[C(2) D(2)], ...
            'ZData',[C(3) D(3)]);

        % Update spherical joints
        set(joints, ...
            'XData',[A(1) B(1) C(1) D(1)], ...
            'YData',[A(2) B(2) C(2) D(2)], ...
            'ZData',[A(3) B(3) C(3) D(3)]);

        %% Gripper operation

        if segment <= 2
            opening = 0.045;   % Open
        elseif segment <= 5
            opening = 0.015;   % Closed
        else
            opening = 0.045;   % Open
        end

        updateGripper(finger1,finger2,D,q,opening);

        %% Cube carrying

        % Segment 3: lift cube after gripping
        % Segment 4: transport cube
        % Segment 5: lower cube at place position

        if segment >= 3 && segment <= 5

            cubeCenter = D-[0 0 0.045];

            updateCube(cubeHandle,cubeCenter,cubeSize);

        elseif segment == 6

            % Cube remains at its place position after release
            updateCube(cubeHandle, ...
                [placeTarget(1),placeTarget(2),cubeSize/2], ...
                cubeSize);
        end

        drawnow;
        pause(0.01);
    end

    timeOffset = timeOffset+segmentDuration;

    fprintf('Movement segment %d completed.\n',segment);
end

%% 10. FINAL CUBE POSITION

finalCubePosition = [
    placeTarget(1), ...
    placeTarget(2), ...
    cubeSize/2
];

updateCube(cubeHandle,finalCubePosition,cubeSize);

fprintf('\nPICK AND PLACE COMPLETED!\n');
fprintf('CUBE PLACED SUCCESSFULLY!\n');
fprintf('ROBOT RETURNED TO HOME!\n');

fprintf('\nFinal cube position:\n');
fprintf('X = %.3f m\n',finalCubePosition(1));
fprintf('Y = %.3f m\n',finalCubePosition(2));
fprintf('Z = %.3f m\n',finalCubePosition(3));

%% 11. JOINT POSITION GRAPH

figure('Name','Joint Position', ...
    'Color','w');

plot(totalTime,rad2deg(allAngles),'LineWidth',1.6);

grid on;
xlabel('Time (s)');
ylabel('Joint Angle (degrees)');
title('Joint Position Trajectories');

legend('Joint 1','Joint 2','Joint 3','Location','best');

%% 12. JOINT VELOCITY GRAPH

figure('Name','Joint Velocity', ...
    'Color','w');

plot(totalTime,rad2deg(allVelocity),'LineWidth',1.6);

grid on;
xlabel('Time (s)');
ylabel('Joint Velocity (degrees/s)');
title('Joint Velocity Profiles');

legend('Joint 1','Joint 2','Joint 3','Location','best');

%% 13. JOINT ACCELERATION GRAPH

figure('Name','Joint Acceleration', ...
    'Color','w');

plot(totalTime,rad2deg(allAcceleration),'LineWidth',1.6);

grid on;
xlabel('Time (s)');
ylabel('Joint Acceleration (degrees/s^2)');
title('Joint Acceleration Profiles');

legend('Joint 1','Joint 2','Joint 3','Location','best');

%% 14. PROJECT SUMMARY

fprintf('\n====================================\n');
fprintf('          PROJECT SUMMARY\n');
fprintf('====================================\n');

fprintf('Degrees of freedom: 3\n');
fprintf('Forward kinematics: Completed\n');
fprintf('Inverse kinematics: Completed\n');
fprintf('Trajectory planning: Cubic\n');
fprintf('Pick and place: Completed\n');
fprintf('Ground clearance: Verified\n');
fprintf('Position tolerance: 1 mm\n');
fprintf('Simulation: Completed\n');

%% LOCAL FUNCTIONS

function T = transformationMatrix(q,H,L2,L3)

    q1=q(1);
    q2=q(2);
    q3=q(3);

    Tz = [
        1 0 0 0;
        0 1 0 0;
        0 0 1 H;
        0 0 0 1
    ];

    Rz = [
        cos(q1) -sin(q1) 0 0;
        sin(q1)  cos(q1) 0 0;
        0 0 1 0;
        0 0 0 1
    ];

    Ry2 = [
        cos(q2) 0 -sin(q2) 0;
        0 1 0 0;
        sin(q2) 0 cos(q2) 0;
        0 0 0 1
    ];

    Tx2 = [
        1 0 0 L2;
        0 1 0 0;
        0 0 1 0;
        0 0 0 1
    ];

    Ry3 = [
        cos(q3) 0 -sin(q3) 0;
        0 1 0 0;
        sin(q3) 0 cos(q3) 0;
        0 0 0 1
    ];

    Tx3 = [
        1 0 0 L3;
        0 1 0 0;
        0 0 1 0;
        0 0 0 1
    ];

    T = Tz*Rz*Ry2*Tx2*Ry3*Tx3;
end

function position = forwardKinematics(q,H,L2,L3)

    T = transformationMatrix(q,H,L2,L3);

    position = T(1:3,4)';
end

function q = solveIK(target,H,L2,L3)

    x=target(1);
    y=target(2);
    z=target(3);

    r=sqrt(x^2+y^2);
    dz=z-H;

    c3=(r^2+dz^2-L2^2-L3^2)/(2*L2*L3);

    if abs(c3)>1
        error('Target is outside the robot workspace.');
    end

    % IMPORTANT: Elbow-up solution
    q3=-acos(c3);

    q2=atan2(dz,r)- ...
        atan2(L3*sin(q3),L2+L3*cos(q3));

    q1=atan2(y,x);

    q=[q1 q2 q3];
end

function [P0,P1,P2,P3] = jointPositions(q,H,L2,L3)

    q1=q(1);
    q2=q(2);
    q3=q(3);

    P0=[0 0 0];

    P1=[0 0 H];

    r2=L2*cos(q2);
    z2=H+L2*sin(q2);

    P2=[
        r2*cos(q1), ...
        r2*sin(q1), ...
        z2
    ];

    r3=L2*cos(q2)+L3*cos(q2+q3);
    z3=H+L2*sin(q2)+L3*sin(q2+q3);

    P3=[
        r3*cos(q1), ...
        r3*sin(q1), ...
        z3
    ];
end

function h=drawCube(center,side)

    [V,F]=cubeGeometry(center,side);

    h=patch( ...
        'Vertices',V, ...
        'Faces',F, ...
        'FaceColor',[0.9 0.1 0.1], ...
        'EdgeColor','k', ...
        'LineWidth',1.2);
end

function updateCube(h,center,side)

    [V,~]=cubeGeometry(center,side);

    set(h,'Vertices',V);
end

function [V,F]=cubeGeometry(center,side)

    a=side/2;

    V=[
        -a -a -a;
         a -a -a;
         a  a -a;
        -a  a -a;
        -a -a  a;
         a -a  a;
         a  a  a;
        -a  a  a
    ];

    V=V+center;

    F=[
        1 2 3 4;
        5 6 7 8;
        1 2 6 5;
        2 3 7 6;
        3 4 8 7;
        4 1 5 8
    ];
end

function [f1,f2]=drawGripper(P,q,opening)

    [p1,p2]=gripperPoints(P,q,opening);

    f1=plot3( ...
        [P(1) p1(1)], ...
        [P(2) p1(2)], ...
        [P(3) p1(3)], ...
        'k','LineWidth',5);

    f2=plot3( ...
        [P(1) p2(1)], ...
        [P(2) p2(2)], ...
        [P(3) p2(3)], ...
        'k','LineWidth',5);
end

function updateGripper(f1,f2,P,q,opening)

    [p1,p2]=gripperPoints(P,q,opening);

    set(f1, ...
        'XData',[P(1) p1(1)], ...
        'YData',[P(2) p1(2)], ...
        'ZData',[P(3) p1(3)]);

    set(f2, ...
        'XData',[P(1) p2(1)], ...
        'YData',[P(2) p2(2)], ...
        'ZData',[P(3) p2(3)]);
end

function [p1,p2]=gripperPoints(P,q,opening)

    q1=q(1);

    sideVector=[-sin(q1),cos(q1),0];

    p1=P+opening*sideVector+[0 0 -0.05];

    p2=P-opening*sideVector+[0 0 -0.05];
end
