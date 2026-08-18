function accelerations = dinamica(l_1, l_2, theta, m1, m2, theta_vel, torque)
    theta1 = theta(1);
    theta2 = theta(2);
    theta12 = theta1 + theta2;
    theta1_dot = theta_vel(1);
    theta2_dot = theta_vel(2);
    
    F = [1, -1;
         0,  1];
         
    M = [m1,  0, m2,  0;
          0, m1,  0, m2;
          0,  0, m2,  0;
          0,  0,  0, m2];
          
    I1 = (1/12) * m1 * l_1^2;
    I2 = (1/12) * m2 * l_2^2;
    I = [I1,  0;
         I2, I2];
         
    A = [-0.5 * l_1 * sin(theta1),  0.5 * l_1 * cos(theta1), -0.5 * l_1 * sin(theta1),  0.5 * l_1 * cos(theta1);
          0,                        0,                       -0.5 * l_2 * sin(theta12), 0.5 * l_2 * cos(theta12)];
          
  
    D_11 = (0.5 * l_1) * [-sin(theta1);
                           cos(theta1)];
    D_12 = [0;
            0];
    D_21 = [-l_1 * sin(theta1) - 0.5 * l_2 * sin(theta12);
             l_1 * cos(theta1) + 0.5 * l_2 * cos(theta12)];
    D_22 = (0.5 * l_2 ) * [-sin(theta12);
                            cos(theta12)];
    D = [D_11, D_12;
         D_21, D_22];
         
   
    E_11 = -0.5 * l_1 * theta1_dot * [cos(theta1); sin(theta1)];
    E_12 = [0; 0];
    E_21 = -l_1 * theta1_dot * [cos(theta1); sin(theta1)] - 0.5 * l_2 * (theta1_dot + theta2_dot) * [cos(theta12); sin(theta12)];
    E_22 = -0.5 * l_2 * (theta1_dot + theta2_dot) * [cos(theta12); sin(theta12)];
    E = [E_11, E_12;
         E_21, E_22];
         
    
    B = (F \ A) * M * D + (F \ I);
    C = (F \ A) * M * E;
    
    g = 9.81;
    G1 = (m1 * 0.5 * l_1 + m2 * l_1) * g * cos(theta1)  + m2 * 0.5 * l_2 * g * cos(theta12);
    G2 = m2 * 0.5 * l_2 * g * cos(theta12);
    G = [G1;
         G2];
         
    % Calcolo delle accelerazioni finali
    accelerations = B \ (torque - C * theta_vel - G);
end