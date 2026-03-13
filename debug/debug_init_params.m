%% debug_init_params.m - Headless debug script for init_params
% Exercises init_params.m and validates parameter consistency.

%% Load parameters
run(fullfile(fileparts(fileparts(mfilename('fullpath'))), "scripts", "init_params.m"));

%% Validate geometry consistency
expectedAR = params.b^2 / params.S;
assert(abs(params.AR - expectedAR) < 1e-10, "AR mismatch");
fprintf("AR = %.2f (consistent with b=%.2f, S=%.2f)\n", params.AR, params.b, params.S);

%% Validate inertia tensor symmetry
assert(issymmetric(params.I), "Inertia tensor not symmetric");
eigenvalues = eig(params.I);
assert(all(eigenvalues > 0), "Inertia tensor not positive definite");
fprintf("Inertia tensor: symmetric, positive definite\n");
fprintf("  Principal moments: [%.3f, %.3f, %.3f] kg*m^2\n", eigenvalues);

%% Validate stability derivative signs
assert(params.CLa > 0, "CLa should be positive");
assert(params.Cma < 0, "Cma should be negative for static stability");
assert(params.Cmq < 0, "Cmq should be negative for pitch damping");
assert(params.Cnb > 0, "Cnb should be positive for directional stability");
assert(params.Clb < 0, "Clb should be negative for dihedral stability");
assert(params.Clp < 0, "Clp should be negative for roll damping");
assert(params.Cnr < 0, "Cnr should be negative for yaw damping");
fprintf("Stability derivative signs: all correct\n");

%% Validate quaternion normalization
quatNorm = norm(params.q0_quat);
assert(abs(quatNorm - 1.0) < 1e-10, "Initial quaternion not normalized");
fprintf("Initial quaternion norm: %.10f (OK)\n", quatNorm);

%% Validate trim condition sanity
CL_trim = params.m * params.g / (params.q_bar0 * params.S);
fprintf("Required CL_trim = %.4f\n", CL_trim);
fprintf("CL0 = %.4f, CLa = %.4f\n", params.CL0, params.CLa);
alpha_trim_est = (CL_trim - params.CL0) / params.CLa;
fprintf("Estimated trim alpha = %.2f deg\n", rad2deg(alpha_trim_est));

fprintf("\n--- All init_params checks passed ---\n");
