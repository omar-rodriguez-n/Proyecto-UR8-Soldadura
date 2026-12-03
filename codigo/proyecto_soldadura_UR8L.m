%% Control Cinemático de un robot UR8 Long - Soldadura de filete
clear; clc; close all;

%Recuerden que todo hasta el momento usa el sistema de unidades mks,
% por lo tanto d[m] angulos [rad] tiempo [s]

%condiciones iniciales del robot
q1i=deg2rad(0); q2i=deg2rad(-90);  q3i=deg2rad(-90); q4i=deg2rad(0); q5i=deg2rad(90); q6i=deg2rad(0);
qi=[q1i,q2i, q3i, q4i, q5i, q6i];

%% Parametros de la soldadura (Miller #263870: acero al carbono 1/4 in, GMAW spray)
v_sold = 16*0.0254/60;        %16 in/min [m/s]
d_contacto = 0.75*0.0254;     %CTWD 3/4 in [m]
ang_trabajo = 45;             %[°]
ang_avance = 10;              %[°] empujando

d_ret = 0.10;                 %aproximacion y retiro [m]
h_seg = 0.25;                 %altura del punto seguro [m]

%vector de tiempo de simulacion
h=0.1;
opciones = odeset('RelTol',1e-8,'AbsTol',1e-10);

%% Conexion a RoboDK
RDK = Robolink; %Hacemos la conexión Matlab-RoboDK
path = RDK.getParam('PATH_LIBRARY'); %Configuración de librería
RDK.ItemList(); %Para visualizar todos los elementos disponibles en RoboDK
RDK.setRunMode(1);
robot=RDK.Item('UR8 Long', RDK.ITEM_TYPE_ROBOT); %Creamos el objeto robot en matlab de la clase UR8 Long (conectamos el robot a matlab)
if robot.Valid() == 0
    robot=RDK.Item('', RDK.ITEM_TYPE_ROBOT);
end
fprintf('Robot configurado:\t %s \n', robot.Name()) %imprimimos para asegurarnos que configuramos adecuadamente
antorcha=RDK.Item('', RDK.ITEM_TYPE_TOOL);
fprintf('Antorcha:\t %s \n', antorcha.Name())

%% Cordon a soldar (targets de la estacion)
tgt_ini = RDK.Item('Inicio cordon', RDK.ITEM_TYPE_TARGET);
tgt_fin = RDK.Item('Fin cordon', RDK.ITEM_TYPE_TARGET);
if tgt_ini.Valid() == 0 || tgt_fin.Valid() == 0
    error('No se encontraron los targets "Inicio cordon" y "Fin cordon"')
end
H_ini = tgt_ini.Pose();  P_ini = H_ini(1:3,4)/1000;
H_fin = tgt_fin.Pose();  P_fin = H_fin(1:3,4)/1000;
fprintf('Cordon [mm]: [%.1f, %.1f, %.1f] -> [%.1f, %.1f, %.1f]\n', P_ini*1000, P_fin*1000);

% Genera el efecto visual de que va apareciendo el cordon
cordon = {};
seg = RDK.Item('Cordon 01', RDK.ITEM_TYPE_OBJECT);
while seg.Valid() && strcmp(seg.Name(), sprintf('Cordon %02d',numel(cordon)+1))
    seg.setVisible(0,0);
    cordon{end+1} = seg;
    seg = RDK.Item(sprintf('Cordon %02d',numel(cordon)+1), RDK.ITEM_TYPE_OBJECT);
end
N_seg = numel(cordon);


%% Efector final (TCP en la punta del alambre)
H_tcp = antorcha.PoseTool();
T_tool = H_tcp; T_tool(1:3,4) = H_tcp(1:3,4)/1000;
T_tool = T_tool*[eye(3), [0; 0; d_contacto]; 0 0 0 1];
fprintf('TCP de soldadura [mm]: [%.1f, %.1f, %.1f]\n', T_tool(1:3,4)*1000);

%% Orientacion de la antorcha
L = norm(P_fin - P_ini);
u = (P_fin - P_ini)/L;
n_piso = [0; 0; 1];
n_pared = cross(n_piso, u);

a_t = -(sind(ang_trabajo)*n_piso + cosd(ang_trabajo)*n_pared);
a   = cosd(ang_avance)*a_t + sind(ang_avance)*u;

%% Puntos de la trayectoria
P_aprox = P_ini - d_ret*a;
P_seg   = P_aprox + [0; 0; h_seg];
P_ret   = P_fin - d_ret*a;
P_ret2  = P_ret + [0; 0; h_seg];

%% Cinematica inversa del punto seguro (Levenberg-Marquardt)
T_home = CD_UR8L(qi, T_tool);
n0 = T_home(1:3,1) - (T_home(1:3,1)'*a)*a;  n0 = n0/norm(n0);
s0 = cross(a, n0);

fprintf('--- Iniciando Optimización IK ---\n');
fprintf('Giro [°] | Iteraciones | Error final  | Vector Rot. [°]              | q [°]\n');
tic;
holgura = -inf;
for giro = 0:15:345
    Rk = [n0, s0, a]*[cosd(giro) -sind(giro) 0; sind(giro) cosd(giro) 0; 0 0 1];
    rvk_deg = rad2deg(rotationToURVector(Rk));
    [qk, errk, itk] = CI_LM_UR8L(qi, P_seg, rvk_deg, T_tool);
    qk = qi(:) + atan2(sin(qk - qi(:)), cos(qk - qi(:)));
    [~, Jk] = CD_UR8L(qk, T_tool);
    if errk < 1e-8 && min(svd(Jk)) > 0.05
        hk = inf; qq = qk;
        for P = [P_aprox, P_ini, P_fin]
            qq = CI_LM_UR8L(qq, P, rvk_deg, T_tool);
            [~, ~, O] = CD_UR8L(qq, T_tool);
            hk = min([hk, O(3,:) - P_ini(3), n_pared'*(O - P_ini)]);
        end
        fprintf('%7d  | %11d | %.4e | [%7.2f, %7.2f, %7.2f] | [%7.2f, %7.2f, %7.2f, %7.2f, %7.2f, %7.2f]\n', giro, itk, errk, rvk_deg, rad2deg(qk));
        if hk > holgura
            holgura = hk; q_seg = qk; Rd = Rk; rvd_deg = rvk_deg; giro_sel = giro; it_sel = itk; err_sel = errk;
        end
    end
end
tiempo_computo = toc;
if holgura == -inf
    error('El LM no encontro solucion para el punto seguro')
end

fprintf('\n--- RESULTADOS IK ---\n');
fprintf('Giro de la antorcha: %d ° (holgura de la muñeca: %.0f mm)\n', giro_sel, holgura*1000);
fprintf('Iteraciones: %d\n', it_sel);
fprintf('Tiempo computacional (24 giros): %.4f segundos\n', tiempo_computo);
fprintf('Error final (norma): %.6e\n', err_sel);
fprintf('Posición Deseada: [%.4f, %.4f, %.4f]\n', P_seg);
fprintf('Vector Rot. Deseado: [%.3f, %.3f, %.3f]\n', rvd_deg);
fprintf('Config. Ang. Solucion: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]\n', rad2deg(q_seg));

%% Fase 1: HOME -> punto seguro (polinomio quintico por articulacion)
to=0; tf=10;
%Matriz de tiempos
A=[   to^5      to^4        to^3        to^2        to      1;...
    5*to^4      4*to^3      3*to^2      2*to        1       0;...
    20*to^3     12*to^2     6*to        2           0       0;...
    tf^5        tf^4        tf^3        tf^2        tf      1;...
    5*tf^4      4*tf^3      3*tf^2      2*tf        1       0;...
    20*tf^3     12*tf^2     6*tf        2           0       0];
t1=[to:h:tf]';
q1=zeros(length(t1),6);
for k=1:6
    %Vector de condiciones
    B=[qi(k);0;0;q_seg(k);0;0];
    X=inv(A)*B;
    a5=X(1); a4=X(2); a3=X(3); a2=X(4); a1=X(5); a0=X(6);
    q1(:,k)=a5*t1.^5 + a4*t1.^4 + a3*t1.^3 + a2*t1.^2 + a1.*t1 + a0;
end

%% Fases 2 a 6: control cinematico sobre rectas (polinomio quintico)
s_r = v_sold*1/2;
t_c = (L - 2*s_r)/v_sold;

%        s_o      v_o      s_f                    v_f      duracion
cond = [ 0        0        norm(P_aprox-P_seg)    0        5;     %Fase 2: bajar
         0        0        norm(P_ini-P_aprox)    0        4;     %Fase 3: acercar
         0        0        s_r                    v_sold   1;     %Fase 4: acelera
         s_r      v_sold   L-s_r                  v_sold   t_c;   %Fase 4: velocidad constante
         L-s_r    v_sold   L                      0        1;     %Fase 4: frena
         0        0        d_ret                  0        4;     %Fase 5: retiro
         0        0        h_seg                  0        5];    %Fase 6: subir

P_a = [P_seg, P_aprox, P_ini, P_ini, P_ini, P_fin, P_ret];
P_b = [P_aprox, P_ini, P_fin, P_fin, P_fin, P_ret, P_ret2];

tr = [0, cumsum(cond(:,5))'];
C = zeros(6,7); d_r = zeros(3,7);
for k=1:7
    to=0; tf=cond(k,5);
    %Matriz de tiempos
    A=[   to^5      to^4        to^3        to^2        to      1;...
        5*to^4      4*to^3      3*to^2      2*to        1       0;...
        20*to^3     12*to^2     6*to        2           0       0;...
        tf^5        tf^4        tf^3        tf^2        tf      1;...
        5*tf^4      4*tf^3      3*tf^2      2*tf        1       0;...
        20*tf^3     12*tf^2     6*tf        2           0       0];
    %Vector de condiciones
    B=[cond(k,1);cond(k,2);0;cond(k,3);cond(k,4);0];
    C(:,k)=inv(A)*B;
    d_r(:,k)=(P_b(:,k)-P_a(:,k))/norm(P_b(:,k)-P_a(:,k));
end

ti=0; tf=tr(end);
ts=[ti:h:tf];
%Solucion utilizando Runge-Kutta 4-5 orden
[t,q]=ode45(@(t,q) cc_UR8L(t,q,tr,C,P_a,d_r,Rd,T_tool),ts,q1(end,:),opciones);

%% Fase 7: punto seguro de salida -> HOME (polinomio quintico por articulacion)
to=0; tf=10;
%Matriz de tiempos
A=[   to^5      to^4        to^3        to^2        to      1;...
    5*to^4      4*to^3      3*to^2      2*to        1       0;...
    20*to^3     12*to^2     6*to        2           0       0;...
    tf^5        tf^4        tf^3        tf^2        tf      1;...
    5*tf^4      4*tf^3      3*tf^2      2*tf        1       0;...
    20*tf^3     12*tf^2     6*tf        2           0       0];
t7=[to:h:tf]';
q7=zeros(length(t7),6);
for k=1:6
    %Vector de condiciones
    B=[q(end,k);0;0;qi(k);0;0];
    X=inv(A)*B;
    a5=X(1); a4=X(2); a3=X(3); a2=X(4); a1=X(5); a0=X(6);
    q7(:,k)=a5*t7.^5 + a4*t7.^4 + a3*t7.^3 + a2*t7.^2 + a1.*t7 + a0;
end

t_tot = [t1; t1(end) + t(2:end); t1(end) + t(end) + t7(2:end)];
q_tot = [q1; q(2:end,:); q7(2:end,:)];

%% Resultados de la soldadura
P = zeros(3,length(t)); e_pos = zeros(length(t),1); e_ori = e_pos; ang_t = e_pos; ang_a = e_pos;
for i=1:length(t)
    T = CD_UR8L(q(i,:), T_tool);
    P(:,i) = T(1:3,4);
    R = T(1:3,1:3);
    e_ori(i) = rad2deg(acos(max(-1,min(1,(trace(Rd'*R)-1)/2))));
    a_r = R(:,3) - (R(:,3)'*u)*u;
    ang_t(i) = atan2d(-a_r'*n_piso, -a_r'*n_pared);
    ang_a(i) = asind(R(:,3)'*u);
    s = (P(:,i) - P_ini)'*u;
    e_pos(i) = norm(P(:,i) - (P_ini + u*s));
end
v = sqrt(sum(diff(P,1,2).^2,1))/h;
tv = t(1:end-1) + h/2;
sold = (t >= tr(3)) & (t <= tr(6));
cte = (tv > tr(4)) & (tv < tr(5));

fprintf('\n--- RESULTADOS SOLDADURA ---\n');
fprintf('Longitud del cordon: %.1f mm en %.1f s\n', L*1e3, tr(6)-tr(3));
fprintf('Velocidad en tramo constante: %.4f a %.4f mm/s (deseada %.2f)\n', min(v(cte))*1e3, max(v(cte))*1e3, v_sold*1e3);
fprintf('Angulo de trabajo real: %.3f a %.3f ° (deseado %.1f)\n', min(ang_t(sold)), max(ang_t(sold)), ang_trabajo);
fprintf('Angulo de avance real: %.3f a %.3f ° (deseado %.1f)\n', min(ang_a(sold)), max(ang_a(sold)), ang_avance);
fprintf('Error max de posicion (fuera de la linea del cordon): %.6f mm\n', max(e_pos(sold))*1e3);
fprintf('Error max de orientacion: %.6f °\n', max(e_ori));

figure;
plot(t_tot, rad2deg(q_tot)); grid on
title('Posiciones articulares'); xlabel('t [s]'); ylabel('[°]')
legend('q1','q2','q3','q4','q5','q6')

figure;
subplot(3,1,1); plot(tv, v*1e3); grid on; title('Velocidad del TCP (fases 2 a 6)'); ylabel('[mm/s]')
subplot(3,1,2); plot(t(sold), ang_t(sold), t(sold), ang_a(sold)); grid on; title('Angulos de la antorcha (soldadura)'); ylabel('[°]'); ylim([0 50]); legend('trabajo','avance')
subplot(3,1,3); plot(t, e_ori); grid on; title('Error de orientacion'); ylabel('[°]'); xlabel('t [s]')

%% Revision de colisiones
RDK.setSimulationSpeed(1);
fprintf('\nRevisando colisiones ...\n');
for i=1:size(q_tot,1)-1
    if robot.MoveJ_Test(rad2deg(q_tot(i,:)), rad2deg(q_tot(i+1,:)), 1) ~= 0
        robot.setJoints(rad2deg(q_tot(i,:)));
        error('Colision en t = %.1f s', t_tot(i));
    end
end
fprintf('Sin colisiones\n');

%% Mover robot
s_tot = zeros(size(t_tot));
for j=1:length(t)
    if t(j) >= tr(3)
        s_tot(length(t1)-1+j) = (P(:,j) - P_ini)'*u;
    end
end
s_tot(length(t1)+length(t)-1:end) = s_tot(length(t1)+length(t)-1);
s_tot = cummax(s_tot);

try
    RDK.setCollisionActive(0);
end
fprintf('Moviendo el robot ... \n')
k_vis = 0;
t_now = 0;
tic;
while t_now < t_tot(end)
    t_now = min(toc, t_tot(end));
    q_now = interp1(t_tot, q_tot, t_now);
    s_now = interp1(t_tot, s_tot, t_now);
    robot.setJoints(rad2deg(q_now));
    while k_vis < min(N_seg, floor(s_now/(L/N_seg) + 1e-6))
        k_vis = k_vis + 1;
        cordon{k_vis}.setVisible(1,0);
    end
end
estado_final=robot.Joints() %mapeamos el estado actual del robot

%% Funciones para solucion
function dq = cc_UR8L(t,q,tr,C,P_a,d_r,Rd,T_tool)

% Cinemática Directa y Jacobiano
[T, J] = CD_UR8L(q, T_tool);
x = T(1,4); y = T(2,4); z = T(3,4);
X = [x;
     y;
     z];
R = T(1:3,1:3);

Ji = pinv(J); % Calculo inversa/pseudoinversa

% Combinación de métodos: Metodo 2 (curva parametrica: recta) + Metodo 3 (polinomio quintico)
if t < tr(2)
    k = 1;
elseif t < tr(3)
    k = 2;
elseif t < tr(4)
    k = 3;
elseif t < tr(5)
    k = 4;
elseif t < tr(6)
    k = 5;
elseif t < tr(7)
    k = 6;
else
    k = 7;
end
tl = min(t, tr(8)) - tr(k);
a5=C(1,k); a4=C(2,k); a3=C(3,k); a2=C(4,k); a1=C(5,k); a0=C(6,k);
% Metodo 3: polinomio quintico
s  = a5*tl^5 + a4*tl^4 + a3*tl^3 + a2*tl^2 + a1*tl + a0;
ds = 5*a5*tl^4 + 4*a4*tl^3 + 3*a3*tl^2 + 2*a2*tl + a1;

% Metodo 2: curva parametrica (recta) X = Xo + d*s
xd = P_a(1,k) + d_r(1,k)*s;
yd = P_a(2,k) + d_r(2,k)*s;
zd = P_a(3,k) + d_r(3,k)*s;
Xd = [xd;
      yd
      zd]; % Vector de coordenadas cartesianas deseadas

% dXd = derivada de xd,yd,zd con respecto al tiempo (la antorcha no gira)
dxd = d_r(1,k)*ds; dyd = d_r(2,k)*ds; dzd = d_r(3,k)*ds;
dXd = [dxd;
       dyd;
       dzd;
       0;
       0;
       0];

% Error de Orientación
eo = 0.5*(cross(R(:,1),Rd(:,1)) + cross(R(:,2),Rd(:,2)) + cross(R(:,3),Rd(:,3)));

% Matriz de ganancias
kx = 1; ky = 1; kz = 1; ko = 1;
K = [kx 0  0  0  0  0;
     0  ky 0  0  0  0;
     0  0  kz 0  0  0;
     0  0  0  ko 0  0;
     0  0  0  0  ko 0;
     0  0  0  0  0  ko]; %Matriz diagonal de ganancias de control

%Definir la ecuación de control cinemático
dq = Ji*(dXd - K*[X-Xd; -eo]);
end

function [T, J, O] = CD_UR8L(q, T_tool)

% Defino constantes del robot (a,d,alpha) UR8 Long
a1 = 0;         d1 = 0.2186;         alpha1 = pi/2; %eslabón 1
a2 = -0.8989;   d2 = 0;              alpha2 = 0;    %eslabón 2
a3 = -0.7149;   d3 = 0;              alpha3 = 0;    %eslabón 3
a4 = 0;         d4 = 0.1824;         alpha4 = pi/2; %eslabón 4
a5 = 0;         d5 = 0.1361;         alpha5 =-pi/2; %eslabón 5
a6 = 0;         d6 = 0.1434;         alpha6 = 0;    %eslabón 6

theta1=q(1); theta2=q(2); theta3=q(3); theta4=q(4); theta5=q(5); theta6=q(6);

T01= [cos(theta1), -sin(theta1)*cos(alpha1),  sin(theta1)*sin(alpha1), a1*cos(theta1);
      sin(theta1),  cos(theta1)*cos(alpha1), -cos(theta1)*sin(alpha1), a1*sin(theta1);
            0,                sin(alpha1),              cos(alpha1),        d1;
            0,                    0,                        0,               1        ];

T12= [cos(theta2), -sin(theta2)*cos(alpha2),  sin(theta2)*sin(alpha2), a2*cos(theta2);
      sin(theta2),  cos(theta2)*cos(alpha2), -cos(theta2)*sin(alpha2), a2*sin(theta2);
            0,                sin(alpha2),              cos(alpha2),        d2;
            0,                    0,                        0,               1        ];

T23= [cos(theta3), -sin(theta3)*cos(alpha3),  sin(theta3)*sin(alpha3), a3*cos(theta3);
      sin(theta3),  cos(theta3)*cos(alpha3), -cos(theta3)*sin(alpha3), a3*sin(theta3);
            0,                sin(alpha3),              cos(alpha3),        d3;
            0,                    0,                        0,               1        ];

T34 = [cos(theta4), -sin(theta4)*cos(alpha4),  sin(theta4)*sin(alpha4), a4*cos(theta4);
      sin(theta4),  cos(theta4)*cos(alpha4), -cos(theta4)*sin(alpha4), a4*sin(theta4);
            0,                sin(alpha4),              cos(alpha4),        d4;
            0,                    0,                        0,               1        ];

T45 = [cos(theta5), -sin(theta5)*cos(alpha5),  sin(theta5)*sin(alpha5), a5*cos(theta5);
      sin(theta5),  cos(theta5)*cos(alpha5), -cos(theta5)*sin(alpha5), a5*sin(theta5);
            0,                sin(alpha5),              cos(alpha5),        d5;
            0,                    0,                        0,               1        ];

T56 = [cos(theta6), -sin(theta6)*cos(alpha6),  sin(theta6)*sin(alpha6), a6*cos(theta6);
      sin(theta6),  cos(theta6)*cos(alpha6), -cos(theta6)*sin(alpha6), a6*sin(theta6);
            0,                sin(alpha6),              cos(alpha6),        d6;
            0,                    0,                        0,               1        ];

T02 = T01*T12; T03 = T02*T23; T04 = T03*T34; T05 = T04*T45; T06 = T05*T56;
T = T06*T_tool;

% Jacobiano Geométrico
o = T(1:3,4);
z0 = [0;0;1];      o0 = [0;0;0];
z1 = T01(1:3,3);   o1 = T01(1:3,4);
z2 = T02(1:3,3);   o2 = T02(1:3,4);
z3 = T03(1:3,3);   o3 = T03(1:3,4);
z4 = T04(1:3,3);   o4 = T04(1:3,4);
z5 = T05(1:3,3);   o5 = T05(1:3,4);
J = [cross(z0,o-o0), cross(z1,o-o1), cross(z2,o-o2), cross(z3,o-o3), cross(z4,o-o4), cross(z5,o-o5);
     z0,             z1,             z2,             z3,             z4,             z5];

O = [o3, o4, o5, T06(1:3,4)];
end

function [q, error_actual, i] = CI_LM_UR8L(q_start, Pd, rvd_deg, T_tool)
max_iter = 1000;
tol = 1e-8;
mu = 1e-3;
q = q_start(:);
xd = Pd(1); yd = Pd(2); zd = Pd(3);
for i = 1:max_iter
    [error_actual, ep, ew_vec, J] = funcionCD_UR8L_IK_Engine(q, xd, yd, zd, rvd_deg, T_tool);
    if error_actual < tol
        break;
    end
    % Vector de error completo (6x1)
    e_vector = [ep; ew_vec];
    % Cálculo de Levenberg-Marquardt
    A = J' * J + mu * eye(6);
    g = J' * e_vector;
    dq = A \ g;
    q_new = q + dq;
    % Evaluar mejora
    error_nuevo = funcionCD_UR8L_IK_Engine(q_new, xd, yd, zd, rvd_deg, T_tool);
    if error_nuevo < error_actual
        q = q_new;
        mu = mu / 10; % Aceptar paso
    else
        mu = mu * 10; % Rechazar paso
    end
    if mu > 1e12
        break;
    end
end
end

function [error_f, ep, ew_vec, J, xrobot, yrobot, zrobot, R] = funcionCD_UR8L_IK_Engine(var, xd, yd, zd, rvd_deg, T_tool)
[T, J] = CD_UR8L(var, T_tool);
xrobot=T(1,4); yrobot=T(2,4); zrobot=T(3,4); R=T(1:3,1:3);

% Error de Posición
ep = [xd-xrobot; yd-yrobot; zd-zrobot];

% Error de Orientación
Rd = urVectorToRotation(deg2rad(rvd_deg));
ew_vec = 0.5 * (cross(R(:,1), Rd(:,1)) + cross(R(:,2), Rd(:,2)) + cross(R(:,3), Rd(:,3)));

% Error escalar
error_f = norm(ep) + norm(ew_vec);
if min(svd(J)) < 1e-4
    error_f = error_f + 1000;
end
end

function R = urVectorToRotation(rv)
theta = norm(rv);
if theta < eps, R = eye(3); return; end
u = rv / theta;
Ux = [0 -u(3) u(2); u(3) 0 -u(1); -u(2) u(1) 0];
R = eye(3) + sin(theta) * Ux + (1 - cos(theta)) * (Ux * Ux);
end

function ur_rotation_vector = rotationToURVector(R)
theta = acos(max(-1, min(1, (trace(R) - 1)/2)));
if theta < 1e-9
    ur_rotation_vector = [0; 0; 0];
elseif pi - theta < 1e-6
    B = (R + eye(3))/2;
    [~, k] = max(diag(B));
    ur_rotation_vector = B(:,k)/sqrt(B(k,k))*theta;
else
    ur_rotation_vector = 1/(2*sin(theta))*[R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)]*theta;
end
end
