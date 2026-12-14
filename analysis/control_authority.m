function A = control_authority(twrs)
% Symmetric hover control authority of a hexarotor X after the loss of rotor 1 (linear programs).
% Geometry of the paper: azimuth 30 + 60 (i - 1) deg, spin s_i = (-1)^(i+1), the opposite of rotor 1 is rotor 4.
% Units: thrust in T_max, roll and pitch moments in l T_max, yaw moment in kappa T_max.
% The authority on axis a is the largest m such that +m and -m are both attainable at hover (F = W) while the
% other controlled moments stay at zero:  m_a = min over sigma = +-1 of max sigma tau_a(T).
% Writes results/control_authority.txt; A(k, :, t) = [roll pitch yaw] of strategy k at twrs(t) (NaN: axis dropped).

if nargin < 1, twrs = [2.0 2.5]; end
root = fileparts(fileparts(mfilename('fullpath')));
txt = fopen(fullfile(root, 'results', 'control_authority.txt'), 'w');
cleanup = onCleanup(@() fclose(txt));

psi = deg2rad(30 + 60 * (0:5));
s = (-1) .^ (0:5);
B = [-sin(psi); cos(psi); -s; ones(1, 6)];      % rows: roll, pitch, yaw moment, collective thrust
rho = 0.4;                                      % reverse-thrust fraction (CA_REV_THR_FRAC)

% name, lower and upper thrust bounds, controlled moment axes (1 roll, 2 pitch, 3 yaw)
strategies = {
    'nominal (6 rotors)',                     zeros(1, 6),         ones(1, 6),          [1 2 3]
    'rotor 1 removed, yaw held, forward only', zeros(1, 6),        [0 1 1 1 1 1],       [1 2 3]
    'PX4 mode 1 (opposite rotor off)',        zeros(1, 6),         [0 1 1 0 1 1],       [1 2]
    'PX4 mode 2 (opposite reversible)',       [0 0 0 -rho 0 0],    [0 1 1 1 1 1],       [1 2 3]};

opts = optimoptions('linprog', 'Display', 'off');
A = nan(size(strategies, 1), 3, numel(twrs));
emit(txt, 'Symmetric hover authority after the loss of rotor 1 (roll, pitch in l*Tmax; yaw in kappa*Tmax)\n');
for t = 1:numel(twrs)
    W = 6 / twrs(t);
    emit(txt, '  TWR = %.1f\n', twrs(t));
    for k = 1:size(strategies, 1)
        [lb, ub, axes] = strategies{k, 2:4};
        for a = axes
            others = setdiff(axes, a);
            Aeq = [B(others, :); B(4, :)];
            beq = [zeros(numel(others), 1); W];
            best = inf;
            for sigma = [1 -1]
                [~, f, flag] = linprog(-sigma * B(a, :)', [], [], Aeq, beq, lb', ub', opts);
                if flag ~= 1, best = 0; break; end
                best = min(best, max(-f, 0));
            end
            A(k, a, t) = best;
        end
        emit(txt, '    %-42s roll %5.2f  pitch %5.2f  yaw %s\n', strategies{k, 1}, A(k, 1, t), A(k, 2, t), ...
             yaw_text(A(k, 3, t)));
    end
end
end

function s = yaw_text(m)
if isnan(m), s = 'dropped'; else, s = sprintf('+-%.2f', m); end
end

function emit(txt, varargin)
fprintf(varargin{:});
fprintf(txt, varargin{:});
end
