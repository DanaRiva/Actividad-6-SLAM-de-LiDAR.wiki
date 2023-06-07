# Actividad 6 SLAM de LiDAR
Dana Marian Rivera Oropeza - A00830027

Definimos los valores iniciales del radio y la base de las llantas, el vector de tiempo y el valor del muestreo, al igual que la posición inicial del robot.

``` matlab
R = 0.1;                        
L = 0.5;                       
dd = DifferentialDrive(R,L);

sampleTime = 0.1;             
tVec = 0:sampleTime:130;      

initPose = [1;2;90];           
pose = zeros(3,numel(tVec));   
pose(:,1) = initPose;
```

Cargamos el mapa donde se va a realizar la simulación e iniciamos el visualizador que nos va a mostrar la gráfica de la trayectoria a realizar.

``` matlab
close all
load exampleMap

lidar = LidarSensor;
lidar.sensorOffset = [0,0];
lidar.scanAngles = linspace(-pi,pi,250);
lidar.maxRange = 1.8;

viz = Visualizer2D;
viz.hasWaypoints = true;
viz.mapName = 'map';
attachLidarSensor(viz,lidar);
```

Definimos los puntos por los que debe de pasar en la simulación correspondiente y los valores del controlador para la visión, velocidad linear y angular, además de eso definimos los parámetros para el controlador que evita las colisiones con los obstáculos que puedan existir en el camino.

``` matlab
waypoints = [initPose(1:2)'; 2 10; 11 8; 8 2; 8 8; 1 2];

controller = controllerPurePursuit;
controller.Waypoints = waypoints;
controller.LookaheadDistance = 0.60;
controller.DesiredLinearVelocity = 0.35;
controller.MaxAngularVelocity = 50;

vfh = controllerVFH;
vfh.DistanceLimits = [0.05 3];
vfh.NumAngularSectors = 36;
vfh.HistogramThresholds = [5 10];
vfh.RobotRadius = L;
vfh.SafetyDistance = L;
vfh.MinTurningRadius = 0.25;
```

Iniciamos el loop de la simulación.
``` matlab
r = rateControl(1/sampleTime);
for idx = 2:numel(tVec) 
    
    % Get the sensor readings
    curPose = pose(:,idx-1);
    ranges = lidar(curPose);
        
    % Run the path following and obstacle avoidance algorithms
    [vRef,wRef,lookAheadPt] = controller(curPose);
    targetDir = atan2(lookAheadPt(2)-curPose(2),lookAheadPt(1)-curPose(1)) - curPose(3);
    steerDir = vfh(ranges,lidar.scanAngles,targetDir);    
    if ~isnan(steerDir) && abs(steerDir-targetDir) > 0.1
        wRef = 0.5*steerDir;
    end
    
    % Control the robot
    velB = [vRef;0;wRef];                   % Body velocities [vx;vy;w]
    vel = bodyToWorld(velB,curPose);  % Convert from body to world
    
    % Perform forward discrete integration step
    pose(:,idx) = curPose + vel*sampleTime; 
    
    % Update visualization
    viz(pose(:,idx),waypoints,ranges)
    waitfor(r);
end
```

## Resultados
### Trayectoria 1
![image](https://github.com/DanaRiva/Actividad-6-SLAM-de-LiDAR/assets/100874942/7b1c79ca-7bd5-49b1-909c-67e88a32e6f6)

### Trayectoria 2
![image](https://github.com/DanaRiva/Actividad-6-SLAM-de-LiDAR/assets/100874942/76fc0d11-3a84-4aa2-a971-ea65af3790e3)

### Trayectoria 3
![image](https://github.com/DanaRiva/Actividad-6-SLAM-de-LiDAR/assets/100874942/3f002ba8-a7d4-47f1-9a64-d2458b0d3cd8)

### Trayectoria 4
![image](https://github.com/DanaRiva/Actividad-6-SLAM-de-LiDAR/assets/100874942/5b0a2922-ed6a-4ae3-a4d7-32b573cbde41)
