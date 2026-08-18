function [theta1, theta2] = cinematica_inversa(x, y, l_1, l_2)
    % Questa funzione prende in ingresso la coordinata target (x,y)
    % e restituisce gli angoli necessari ai giunti.
    
    % 1. Calcolo del coseno dell'angolo 2 tramite il teorema di Carnot
    c2 = (x^2 + y^2 - l_1^2 - l_2^2) / (2 * l_1 * l_2);
    
    
    if c2 > 1
        c2 = 1;
    elseif c2 < -1
        c2 = -1;
    end
    
    s2 = sqrt(1 - c2^2);
    
    theta2 = atan2(s2, c2);
    theta1 = atan2(y, x) - atan2(l_2 * s2, l_1 + l_2 * c2);
end