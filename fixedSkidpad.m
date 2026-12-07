R = 9.125; % radius in meters
%inner diameter is 15.25m and lane width is 3m
p = params();

function laptime = skidpad_time(p, R, mu, ClA)
    if (p.m/R - 0.5*mu*p.rho*ClA) > 0
        v = sqrt(mu*p.m*p.g ./ (p.m/R - 0.5*mu*p.rho*ClA)); % m/s
        laptime = 2*pi*R./v;                                % s
    else %too simple of a model to handle this case alone
        laptime = NaN;
        warning("No valid solution: ClA is too high so no speed limit")
    end
end

close all

mu = 1:0.01:2;
figure; plot(mu, skidpad_time(p, R, mu, p.ClA));
xlabel('mu'); ylabel('Laptime [s]');
title('mu vs. laptime');
grid on

ClA = 0:0.01:8;
figure; plot(ClA, skidpad_time(p, R, p.mu_tire, ClA));
xlabel('C1A [m^2]'); ylabel('Laptime [s]');
title('ClA vs. laptime');
grid on