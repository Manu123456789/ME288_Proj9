function [R_eci, V_eci] = ecef2eci(R_ecef, V_ecef, t, omegaE)
%ECEF2ECI Convert Earth-Fixed position [m] and velocity [m/s] to ECI.
    if nargin < 4, omegaE = [0; 0; 7.292115e-5]; end
    th = omegaE(3) * t;
    C = [cos(th), -sin(th), 0;
         sin(th),  cos(th), 0;
         0,        0,       1];
    R_eci = C * R_ecef(:);
    V_eci = C * V_ecef(:) + cross(omegaE, R_eci); % Includes transport velocity
end
