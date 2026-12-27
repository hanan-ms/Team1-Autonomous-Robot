function N = make_noise(seed, n)
% MAKE_NOISE Repeatable unit-normal noise, one row per step.
rng(seed);
N = randn(n, 5);
end
