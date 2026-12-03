%% Celda de soldadura del UR8 Long en RoboDK
clear; clc; close all;

%Recuerden que todo hasta el momento usa el sistema de unidades mks,
% por lo tanto d[m] angulos [rad] tiempo [s]

%% Datos de la celda
P_ini = [0.90; -0.20; 0.30];
P_fin = [0.90;  0.10; 0.30];
H_ped = 0.60;
N_seg = 15;

%% Conexion a RoboDK
RDK = Robolink; %Hacemos la conexión Matlab-RoboDK
path = RDK.getParam('PATH_LIBRARY'); %Configuración de librería
RDK.ItemList(); %Para visualizar todos los elementos disponibles en RoboDK
robot=RDK.Item('UR8 Long', RDK.ITEM_TYPE_ROBOT); %Creamos el objeto robot en matlab de la clase UR8 Long (conectamos el robot a matlab)
if robot.Valid() == 0
    robot=RDK.Item('', RDK.ITEM_TYPE_ROBOT);
end
if robot.Valid() == 0
    error('No hay ningun robot en la estacion de RoboDK')
end
fprintf('Robot configurado:\t %s \n', robot.Name()) %imprimimos para asegurarnos que configuramos adecuadamente

carpeta = fullfile(fileparts(mfilename('fullpath')), 'objetos_estacion');
if exist(fullfile(carpeta,'pedestal.stl'),'file') ~= 2 || exist(fullfile(carpeta,'soportes_laterales.stl'),'file') ~= 2
    error('No se encontraron los STL en %s', carpeta)
end

%% Vectores del cordon
L = norm(P_fin - P_ini);
u = (P_fin - P_ini)/L;
n_piso = [0; 0; 1];
n_pared = cross(n_piso, u);
RDK.Render(0);

%% Borrar objetos anteriores
nombres = {'Pedestal','Mesa de soldadura','Pieza en T','Celda de seguridad', ...
           'pedestal','mesa_soldadura','pieza_T','celda_seguridad','cordon_segmento', ...
           'Soportes laterales','Puntos de soldadura', ...
           'soportes_laterales','puntos_soldadura', ...
           'Escuadras 90','Sujetadores','escuadras_90','sujetadores_palanca'};
for k=1:50
    nombres{end+1} = sprintf('Cordon %02d',k);
end
for k=1:numel(nombres)
    obj = RDK.Item(nombres{k}, RDK.ITEM_TYPE_OBJECT);
    while obj.Valid() && strcmp(obj.Name(), nombres{k})
        obj.Delete();
        obj = RDK.Item(nombres{k}, RDK.ITEM_TYPE_OBJECT);
    end
end

%% Pedestal
base = robot.Parent();
base.setPose([eye(3), [0; 0; H_ped*1000]; 0 0 0 1]);
ped = RDK.AddFile(fullfile(carpeta,'pedestal.stl'));
ped.setName('Pedestal');
ped.setVisible(1,0);
ped.setPose(eye(4));
ped.Scale([1, 1, (H_ped - 0.001)/0.60]);
ped.Recolor([0.25 0.25 0.28]);

%% Pieza en T
R_p = [u, n_pared, n_piso];
O_p = P_ini - 0.05*u + [0; 0; H_ped];
H_pieza = [R_p, O_p*1000; 0 0 0 1];
pieza = RDK.AddFile(fullfile(carpeta,'pieza_T.stl'));
pieza.setName('Pieza en T');
pieza.setVisible(1,0);
pieza.setPose(H_pieza);
pieza.Scale([(L + 0.10)/0.40, 1, 1]);
pieza.Recolor([0.62 0.64 0.68]);

%% Fijacion de la pieza (soportes laterales y puntos de soldadura)
fij = {'soportes_laterales.stl','Soportes laterales',[0.15 0.35 0.75];
       'puntos_soldadura.stl','Puntos de soldadura',[0.55 0.35 0.20]};
for k=1:2
    obj = RDK.AddFile(fullfile(carpeta,fij{k,1}));
    obj.setName(fij{k,2});
    obj.setVisible(1,0);
    obj.setPose(H_pieza);
    obj.Recolor(fij{k,3});
end

%% Mesa de soldadura
h_mesa = O_p(3) - 0.00635;
C_m = O_p + (L + 0.10)/2*u - 0.15*n_pared - [0; 0; 0.00635];
mesa = RDK.AddFile(fullfile(carpeta,'mesa_soldadura.stl'));
mesa.setName('Mesa de soldadura');
mesa.setVisible(1,0);
mesa.setPose([R_p, C_m*1000; 0 0 0 1]);
mesa.Scale([1, 1, h_mesa/0.89]);
mesa.Recolor([0.30 0.30 0.33]);

%% Celda de seguridad
celda = RDK.AddFile(fullfile(carpeta,'celda_seguridad.stl'));
celda.setName('Celda de seguridad');
celda.setVisible(1,0);
celda.setPose(eye(4));
celda.Recolor([1.00 0.78 0.00]);

%% Cordon (segmentos)
Ls = L/N_seg;
for k=1:N_seg
    seg = RDK.AddFile(fullfile(carpeta,'cordon_segmento.stl'));
    seg.setName(sprintf('Cordon %02d',k));
    seg.setPose(H_pieza*[eye(3), [(0.05 + (k-1)*Ls)*1000; 0; 0]; 0 0 0 1]);
    seg.Scale([Ls/0.010, 1, 1]);
    seg.Recolor([0.55 0.35 0.20]);
    seg.setVisible(0,0);
end
RDK.Render(1);

%% Targets del cordon
nombres = {'Inicio cordon','Fin cordon'};
P = [P_ini, P_fin];
for k=1:2
    tgt = RDK.Item(nombres{k}, RDK.ITEM_TYPE_TARGET);
    while tgt.Valid() && strcmp(tgt.Name(), nombres{k})
        tgt.Delete();
        tgt = RDK.Item(nombres{k}, RDK.ITEM_TYPE_TARGET);
    end
    tgt = RDK.AddTarget(nombres{k}, base, robot);
    tgt.setPose([eye(3), P(:,k)*1000; 0 0 0 1]);
end

fprintf('Celda lista. Guardar la estacion como celda_soldadura_UR8L.rdk\n')
