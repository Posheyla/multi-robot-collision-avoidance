% VERIFY_ORCA  Sanity-check Nominal vs ORCA on key scenarios (headless).
setup_paths();
params = config();
rng(params.seed);

scenarios = {"crossing", "narrow_passage", "exchange"};
methods   = {"Nominal", "ORCA"};

for s = 1:numel(scenarios)
    scn_name = scenarios{s};
    if scn_name == "exchange"
        scn = get_scenario(scn_name, params, 4);
    else
        scn = get_scenario(scn_name, params);
    end

    for m = 1:numel(methods)
        method = methods{m};
        fprintf('\n--- %s / %s ---\n', method, scn_name);
        history = run_simulation(scn, method, params, []);
        metrics = compute_metrics(history);
        print_metrics(metrics);
    end
end

fprintf('\nVerification finished.\n');
