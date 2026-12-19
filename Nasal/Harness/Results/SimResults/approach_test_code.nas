var approach_ref = "/ai/models/ship[0]";

var approach_opts = {
    ref: approach_ref, 
    course_deg: 180,
    course_rel: 1, # relative to the reference heading
    glide_deg: 3.0,
    gate_m: 1000,
    gate_dh_ft: 500,
    speed_mps: 200,
    then: "climb",
    then_opts: {alt_ft: 2000, schedule: "max_rate"},
    on_abort: "goaround",
    ga_margin_ft: 1000,
    # gate_xt_m: 10,
    # gate_dh_tol_ft: 20,
    # gate_hdg_deg: 5,
};

fSim.start_approach(fSim.fS.state, approach_opts);