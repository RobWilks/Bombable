###########################################################
# fSim.nas - 4-Force Vector FDM Integrated
###########################################################
# Change log (newest first):
#   0.10.0 deleted code from 0.7.1 for aiming dives and calculating motion of ballistic projectiles.  Later edits 0.7.2 onwards remain
#   0.2.0  cleanup of items 1-7 agreed in discussion: start_loop defaults now match its guard; speed floors scale with stall speed;
#          monitor no longer reads a nil climb_cache; unknown model name stops with a clear message; unused variable removed;
#          optional perf keys read with perf["key"] so a profile can omit them; stale comments tagged; version number added
#   0.1.0  baseline as uploaded (fSim_1.nas)
# 
# 
# 
#  1. Lift acts perpendicular to the VELOCITY (rotated from body-up about the right wing),
#     with an explicit induced drag K_IND*CL^2. Thrust and drag act along the aircraft
#     axis. 
#  2. Thrust falls with air density: T = T0 * (rho/rho0)^THRUST_LAPSE. Before, level speed
#     rose with altitude (353 kt at 15,000 ft against max_speed_mps of 300 kt).
#     Adopt 1 and 2 together: lapse alone makes the Immelmann stall at altitude.
#  3. Timing: each tick advances the state by the MEASURED elapsed sim time (your tNode), not the
#     nominal 0.1 s. The timer fires on frame boundaries, so a nominal 0.1 s arrives after 0.1167 s
#     at 60 fps (7 frames) and 0.100 s at 120 fps: with a nominal dt the dynamics ran 15 percent
#     slow and lat/lon (integrated by the animation loop in real time) outran the state.
#     Compute is unchanged: one step per tick. Optional sub-stepping is set by MAX_SUBSTEP.
#  4. Energy-consistent velocity update (see update_force_physics): removes the explicit-Euler
#     energy error without sub-stepping.
#  5. Optional profiling: run prof.start(), run a manoeuvre, then prof.stop() and prof.report().
#  6. Keep physics_update_interval at 0.1 s or less: a 175 deg/s roll moves 17 degrees per tick.


#CLAUDE+ Change log (newest first):
#CLAUDE+   0.32.3 firefighting: the drop run, ff_drop_run: the fSim aircraft flies a 2 km final along the aimed track at the drop height over the
#CLAUDE+          terrain, the doors open as it passes the release point, the water's weight leaves, and it flies on and climbs away. The still-air
#CLAUDE+          drop of the comparison moved onto the windy drop's centre, so the comparison is the wind's spreading alone; the drift and the
#CLAUDE+          spreading reported in plain lines; the canopy's interception in litres; a note when the plume lay over in the wind. Courses:
#CLAUDE+          course_load from opts.raw, points in memory; the terrain follower's clearance set for each leg, tf.clear_leg; on_finish for a course
#CLAUDE+   0.32.2 firefighting: the slope's push on the spread is the FBP's slope-equivalent wind, ln(slope factor) / 0.05039 km/h, the slope
#CLAUDE+          factor capped at 10 from 70 %, in place of the estimate 10 km/h x (slope factor - 1) (FF_SLOPE_KMH gone); the survey's lines split
#CLAUDE+          and worded more plainly; the flame zone's width, not its depth (depth is kept for heights); ff_drop_test aims offset_m outward of
#CLAUDE+          the edge, or with offset "best" finds the offset that holds the most line. Rob's patches: modelName "/CL415", and his Mosquito
#CLAUDE+          model shown for the CL-415 until a CL-415 model is chosen
#CLAUDE+   0.32.1 firefighting: the fire's vegetation tagged veg= (fire_fuel= and fuel= still read), so it is not taken for the aircraft's fuel;
#CLAUDE+          FF_FUELS renamed FF_VEG. canopy= the trees' height, m, a default for each vegetation type: the water falls to the treetops and
#CLAUDE+          the drop height is taken above them. The time on the water 21 s, from the TSB's CL-415 report, was 17. The CL-415 profile:
#CLAUDE+          max_mass_kg 21,364, the maximum lift-off weight after scooping, was 19,890; touchdown_max_kg 16,783, the most it may weigh
#CLAUDE+          touching down to scoop; land_takeoff_max_kg 19,890; modelPath suggested for FGAddon's Bombardier-415. The harness prints
#CLAUDE+          each test file's count, and run_all the CL-415's
#CLAUDE+   0.32.0 aerial firefighting, first part: the scenario from a GPX file, a fire's edge and its water bodies (ff_load); the survey: the slope,
#CLAUDE+          the spread with wind and slope, the head, flanks and heel and the intensity, depth needed and flame size along the edge, each water
#CLAUDE+          body's scoop runs with their approach, climb-out and waves (ff_survey); the drop: door flow, drops of five fall speeds, wind drift,
#CLAUDE+          turbulence and the fire's plume, laid on the sloping ground (ff_drop); its score against the edge by NRCan's breach rule, with the
#CLAUDE+          wind's dispersion and the judge's practice flags (ff_score, ff_aim, ff_drop_test, ff_drop_now); the venue kind "fire" and
#CLAUDE+          okanagan_fire. The mass changing in flight: set_payload, with the angle of attack of the old weight dying away (MASS_TRIM_TAU_S).
#CLAUDE+          The Canadair CL-415 profile, /CL415
#CLAUDE+   0.31.0 steering round high ground: the terrain follower looks 2 km either side within 15 km ahead and chooses its track by dynamic
#CLAUDE+          programming, on the line at the waypoints (tf_steer_new, tf_steer_update, tf_steer_plan, tf_offset); tf: { steer: 0 } turns it off. The cost
#CLAUDE+          counts the climb and descent a ridge needs down each offset's line; the planned offset is smoothed over 600 m either side; an unknown station
#CLAUDE+          is probed with one call first; in a push-over the bank is held to 45 deg (TF_BANK_MAX_DEG)
#CLAUDE+   0.30.1 the roll held at a low load, not swung by the lift's direction near 0 g (Rob's Mosquito rolling past 45 deg beyond a ridge), and
#CLAUDE+          the terrain follower's push-over to 0.3 g; a date beyond FlightGear's 68-year clock moved forward by leap cycles (the Oslo raid in 1958)
#CLAUDE+   0.30.0 terrain following: fly_course(name, { tf: { ... } }) takes the height from the ground ahead, sampled along the path as it comes
#CLAUDE+          (tf_new, tf_update, tf_heights); course_load's ele "ignore", from and to; the score: time, mean and least height, exposure, collision
#CLAUDE+   0.29.3 the tiles reloaded only when a tile with terrain arrived during the wait; the gates' odd-ground warning only on a course over water;
#CLAUDE+          a warning at the finish when the race's time and the wall clock's differ, with the reasons it can measure
#CLAUDE+   0.29.2 the tiles reloaded with reinit scenery, FlightGear's name since 2017, not tile-manager, which Rob's log showed not found, so the
#CLAUDE+          plain sea built before Cannes's tile arrived stayed; tile-cache-reload if that fails; the wait goes on until /sim/sceneryloaded
#CLAUDE+   0.29.1 venue_go waits until the tiles round the venue are in TerraSync's folder (or are open sea), and reloads if one arrived: Rob's
#CLAUDE+          Cannes race over an empty tile, from an empty TerraSync folder; the Edge's ghost in Rob's Red Bull livery, ZivkoEdge2.xml (ghostModelPath)
#CLAUDE+   0.29.0 the race on screen as well as in the console: a line per gate, the laps, the result and the judge's sheet (race_say, RACE_SCREEN);
#CLAUDE+          the ghost: each run recorded, the best kept in a file, and flown against in the next run of that race (RACE_GHOST, ghost_info)
#CLAUDE+   0.28.8 a VTM's pull-out ends at the height blended along the leg, and the height after it runs from there to the next gate, not over
#CLAUDE+          the VTM too: Rob's three DQs at Monument Valley's G7; its G7 and G9 moved 100 m further from their VTMs, for room; fly_race typed
#CLAUDE+          straight after venue_go waits for it
#CLAUDE+   0.28.7 the London course on Blackwall Reach, laid from Rob's London scan; Budapest's G9 moved onto the river from his south scan
#CLAUDE+   0.28.6 venue_go and survey wait on view 0, FlightGear's aircraft's, as the scenery loads round the view (Rob's finding); the view goes back
#CLAUDE+          once the fSim aircraft is at the venue, or at the end of a survey; water_scan leaves out the samples not loaded, not the row;
#CLAUDE+          the courses of Cannes, Interlaken, Barcelona, San Francisco and Monument Valley, laid from Rob's survey
#CLAUDE+   0.28.5 venue_go looks for the ground round the venue and under FlightGear's aircraft when geodinfo gives nothing at the venue, and
#CLAUDE+          reports what each source gives; Rob's Mosquito FB.VI model path
#CLAUDE+   0.28.4 venue_go waits for TerraSync VENUE_TS_MAX_S at most once the ground is in, and reports the wait every VENUE_REPORT_S; then;
#CLAUDE+          ground_grid and survey for laying the next six courses (SURVEY_RECT)
#CLAUDE+   0.28.3 type=bridge, a gate under a bridge's deck, the 15 m and pull-up rules off from the gate before it to the gate after; venue_go
#CLAUDE+          waits for TerraSync to go quiet and reloads the tiles if it downloaded (VENUE_TS_BUSY gone); VENUE_COURSE_DIR "Courses/";
#CLAUDE+          budapest.gpx laid on FlightGear's river from Rob's water_scan, with the Chain Bridge flown under both ways
#CLAUDE+   0.28.2 venue_go: the clock set to 14:00 local solar time on the venue's race date (VENUES date), the ground's material printed, reload and
#CLAUDE+          VENUE_TS_BUSY for the ocean-tile placeholder, fly to start the course once placed; St Petersburg dropped, not a venue. The race's
#CLAUDE+          safety rules judge the height above the ground blended along the leg; race_load warns of a gate whose ground is off the course's;
#CLAUDE+          a DNF or DQ gives the race time from the start gate; water_scan for laying courses on water from the scenery; a taildragger
#CLAUDE+          held on the ground after a landing takes its ground attitude, not the deck's pitch alone
#CLAUDE+   0.28.1 stage 3 begins: VENUES, the Red Bull Air Race venues but Ascot; fSim.venues() lists them, fSim.venue_go(id, opts) moves the UFO
#CLAUDE+          there, waits for the scenery and places the fSim aircraft to fly in, and loads the venue's course; budapest.gpx the first course;
#CLAUDE+          race_load's leg check takes no room for the turn back at a VTM or hammerhead gate
#CLAUDE+   0.28.0 pylon racing stage 2, the rule judge: rule sets RACE_RULES 2018 (default) and 2009, chosen with rules= on the start gate,
#CLAUDE+          opts.rules in race_load or in fly_race; incorrect level flying within 10 deg (was RACE_LEVEL_TOL_DEG 15), climbing or sinking in
#CLAUDE+          the gate, the start gate's 1 s and DQ bands, over-g a 2 s penalty in 2018, the third pylon hit a DQ; the safety rules as DQs:
#CLAUDE+          below 15 m between the gates, a close-to-ground pull-up from a descent, a negative-g turn round a pylon, the start gate entered
#CLAUDE+          more than 45 deg off, the safety line (opts.safety in race_load); the judge's sheet printed at the end, last_race.rules and h_min_m
#CLAUDE+   0.27.4 runway height profile: the scenery sampled every RUNWAY_PROFILE_M along a runway once, when its record is made; runway_ground_ft
#CLAUDE+          interpolates between the samples and runway_slope(rec, along) gives the local slope (LFML 31R is up to 20 ft off a straight line,
#CLAUDE+          and the Edge came to rest 17 ft above the runway). Profile key ground_pitch_deg: a taildragger's three-point attitude on the ground,
#CLAUDE+          the tail coming up in the take-off roll; Edge 540 12 deg, an estimate
#CLAUDE+   0.27.3 Rob's start configuration of 0.27.1 kept (init_back_m, init_agl_ft, init_runway, init_approach_kt, the Heading monitor column);
#CLAUDE+          m_per_deg_lat and _lon set at the start runway's latitude before the start position is worked out
#CLAUDE+   0.27.2 the start position on the approach to init_runway (superseded by Rob's version in 0.27.3)
#CLAUDE+   0.27.1 the side force where it helps: a hammerhead's lines correct across the wings by rudder, rolling only beyond it; the last of the
#CLAUDE+          line-up at an air gate by rudder, wings level, within RACE_GATE_BETA_DEG; crosswind landings decrab in the flare, the nose yawed
#CLAUDE+          onto the runway and the upwind wing down, and take-offs keep the nose on the runway after lift-off, yawing into the crab at
#CLAUDE+          TAKEOFF_DECRAB_DPS: yaw_off in fSim's own mode, steered on the path's heading, the side force's bank added at once
#CLAUDE+   0.27.0 the rudder's side force: wind_att.beta yaws the nose off the velocity and the physics makes the side force and its drag (SIDE_);
#CLAUDE+          knife gates flown at knife-edge, the height held by the side force; the quadro in the Red Bull format, two knife-edge passes at
#CLAUDE+          right angles with a 270 deg turn between, keys turn=, knife=, knife2=
#CLAUDE+   0.26.5 the hammerhead's pivot about the body's own top; near the vertical the model is not extrapolated between ticks from Euler rates,
#CLAUDE+          anim_rates, so a jump of heading and roll together, the same attitude, no longer spins the model; the head camera takes its heading
#CLAUDE+          from the aircraft's top near the vertical, smoothed, and turns no faster than CAMERA_MAX_DPS
#CLAUDE+   0.26.4 a hammerhead's vertical lines flown in the air with the roll held, corrected by pull or push in the plane of the wings; an error
#CLAUDE+          across the wings taken out by one slow roll, RACE_LINE_ROLL_DPS, then pull; the rest of the hammerhead re-planned at the pivot for the
#CLAUDE+          wind's drift, race_hh_replan
#CLAUDE+   0.26.3 hammerhead in wind: the pivot hands over when the air velocity is down the nose; a roll before an arc that follows a 3D line;
#CLAUDE+          the pull-out sized for its bottom; after the pivot the nose turns from straight down to the air velocity as the speed grows;
#CLAUDE+          the angle of attack on a 3D line held within RACE_LINE_ALPHA_DEG
#CLAUDE+   0.26.2 3D lift signed: small corrections by pull or push, never a roll of more than 90 deg; the hammerhead holds its nose down after
#CLAUDE+          the pivot until it is falling vertically, and pivots at idle
#CLAUDE+   0.26.1 the VTM in a tilted plane, RACE_VTM_TILT_DEG or tilt=, lower; the hammerhead, man=hammerhead, with a pivot at the top: pivot=;
#CLAUDE+          wind_att.euler, an attitude set directly
#CLAUDE+   0.26.0 pylon racing stage 4a, vertical manoeuvres: man=vtm on a gate flies a vertical turning manoeuvre after it; race paths in three
#CLAUDE+          dimensions, line3 and arc3, flown by curvature and a 3D spring; wind-axes mode takes a lift direction, ldir, which works vertically
#CLAUDE+   0.25.3 race path: each turn its own radius, the bank costed, so a small correction before a gate is a gentle turn, not a reversal at 8 g;
#CLAUDE+          pre_bank_deg in the gate log
#CLAUDE+   0.25.2 chase camera mode "head": part of the pitch and roll, smoothed, as a pilot's head; fly_race opts.camera
#CLAUDE+   0.25.1 pylon racing, stage 2: fly_race flies a race circuit, gate to gate on a Dubins path, timed, with the gates judged and penalised;
#CLAUDE+          a faster physics tick while racing; the Edge 540's model path
#CLAUDE+   0.25.0 pylon racing, stage 1: race_load builds a race circuit from a course, gates with their keys, checks, and places the pylons as
#CLAUDE+          FlightGear models; race_clear, race_info; the pylon models in fSim_pylons
#CLAUDE+   0.24.0 propeller idle drag: the throttle sets shaft power from rated down to minus the engine's friction power, and below zero the
#CLAUDE+          windmilling propeller works as a turbine and makes drag, P / (eta_t V); thrust_net, throttle_for_thrust; profile keys
#CLAUDE+          idle_power_frac and prop_turbine_eta
#CLAUDE+   0.23.0 new profiles: /mosquitoFBVI, de Havilland Mosquito FB Mk VI, and /edge540, Zivko Edge 540 in Red Bull Air Race trim
#CLAUDE+   0.22.3 controls/manoeuvres/abort calls abort_manoeuvre(); modelPath may be relative to fSim.nas's folder with ./ or ../, and the
#CLAUDE+          profiles' Bombable paths are written so; the F-15's relative to FG_ROOT
#CLAUDE+   0.22.2 abort_manoeuvre() and course_abort(); course comments: heights and speeds as lists, most specific first, name tags, the
#CLAUDE+          course's name, loading again; the return speed now below opts.legs and spd=
#CLAUDE+   0.22.1 courses: heights above sea level or above the ground (alt_ref, asl=, agl=); a leg between points set above ground follows the
#CLAUDE+          ground profile from the file; the log gives each course point as it is passed, with the next leg and the distance to the end of
#CLAUDE+          the lap, and each lap time
#CLAUDE+   0.22.0 flying a course: fly_course(name, opts), L1 guidance along the legs with fly-by corners, heights and speeds per leg, laps,
#CLAUDE+          in wind-axes mode; results in last_course
#CLAUDE+   0.21.1 courses: problems as errors that stop the load, quietly, and warnings kept with the course: no_file, unreadable, too_few_points;
#CLAUDE+          turn, path, climb, fast, slow, ground, no_elevation; course_info's table shows alt ft and the ground in ft and m
#CLAUDE+   0.21.0 courses: read_gpx reads GPX route or track points with parsexml, course_load simplifies, sets heights and speeds, checks the turns;
#CLAUDE+          course_info prints a course. Flying a course comes next
#CLAUDE+   0.20.0 new barrel roll: a helix about the entry heading at positive load, flown as a path; lift_for_accel turns a wanted acceleration
#CLAUDE+          into the load and the roll, for this and later three-dimensional paths
#CLAUDE+   0.19.1 switch_aircraft refuses a name with no aircraft profile, read from the file, before shutting anything down
#CLAUDE+   0.19.0 new chandelle manoeuvre: a climbing turn through 180 deg of heading, bank first, the path angle raised over the first 90 deg,
#CLAUDE+          held over the second while the bank comes off, ending wings level just above the stall, then a level-out. predict_chandelle
#CLAUDE+          integrates the turn ahead and the path angle is chosen to end at CHANDELLE_END_VS x the stall speed; replanned at 90 deg
#CLAUDE+   0.18.4 the rpm node follows the throttle again, from RPM_IDLE_FRAC of max_rpm at idle to max_rpm at full throttle, smoothed over RPM_TAU_S
#CLAUDE+          3 s, so the propeller shows what the controls are doing without the speed hold's small throttle swings; Rob's choice over 0.18.3's governor.
#CLAUDE+   0.18.3 the engine rpm node is a constant-speed propeller's: the governor holds the rpm, about RPM_CRUISE_FRAC of max_rpm in flight and
#CLAUDE+          max_rpm at full throttle, whatever the throttle does in between; idle on the ground; fixed_pitch_prop aircraft keep throttle times
#CLAUDE+          max_rpm. The Seafire III's own 3D model.
#CLAUDE+   0.18.2 on a deck the model's height between ticks follows the deck's rise and fall, so it no longer jitters against the ship in a sea;
#CLAUDE+          the engine rpm node follows the throttle through RPM_TAU_S; Illustrious's catapult ends at the bow end of the level deck.
#CLAUDE+   0.18.1 turbulence in FlightGear's JSBSim way: magnitude to the MIL-F-8785C exceedance curve by JSBSim's table, 1/9 light, 4/9 moderate,
#CLAUDE+          1 the 1e-6 curve, and below 1000 ft the intensity from the wind 20 ft up. Gusts no longer jolt the controls: the path angle the
#CLAUDE+          controllers see passes its gust part through PITCH_GUST_TAU_S, the speed hold's inputs through THROTTLE_TAU_S, and the roll gust
#CLAUDE+          is averaged over the tick. Illustrious: the catapult from Rob's Blender measurements.
#CLAUDE+   0.18.0 carrier take-off: takeoff with opts.carrier spots the aircraft on the flight deck spot_m aft of the bow and makes a free deck run,
#CLAUDE+          or with opts.catapult a launch by the ship's catapult; phase 0 works out the wind over the deck and warns when it is too little,
#CLAUDE+          and the take-off is flown anyway. Off the bow below flying speed the aircraft holds its lift-off attitude and sinks, or ditches.
#CLAUDE+          Carrier profiles: catapult keys cat_fwd_m, cat_right_m, cat_stroke_m, cat_speed_kt, cat_max_kg. Test: fSim.test_carrier_takeoff(opts).
#CLAUDE+   0.17.4 Illustrious: the landing area is the whole flight deck, 201.07 m from the stern end, and 18 m wide, Rob's choice.
#CLAUDE+   0.17.3 the curve's join: an aircraft ahead of the ship flying roughly the reverse course joins the downwind leg directly, instead of
#CLAUDE+          flying astern and back over the ship on the run-in. Rob's start: 16 km south of Illustrious, heading 0, init values from his 0.17.2.
#CLAUDE+   0.17.2 the curve's join: from astern the aircraft flies a run-in along the landing course over the ship, clean at 1.4 times the approach
#CLAUDE+          speed, and breaks left onto the downwind leg; it follows the path only where it is flying along it, never against it, and holds the
#CLAUDE+          downwind height until it does. Illustrious: the aim point on the middle wire, x 31.7481, and the wires from Rob's figures.
#CLAUDE+   0.17.1 the carrier profiles' coordinates spelt out: a table of the axes before the entries and the model axis in each key's comment.
#CLAUDE+   0.17.0 aircraft switch by reload, fSim.switch_aircraft(name), in cruise, in the air or on the ground. fSim_shutdown stops every fSim timer,
#CLAUDE+          removes its listeners, its aircraft model and its property tree; fSim.nas is then loaded again into the same namespace with the new
#CLAUDE+          modelName from /fsim/switch, and the new aircraft starts where the old one was, in cruise. fsim_timer and fsim_listen keep the lists
#CLAUDE+          that make the shutdown complete; fSim.reload() reloads with the same aircraft. Illustrious measured by Rob in Blender.
#CLAUDE+   0.16.0 carrier profiles chosen like the aircraft profiles: carrierName picks one entry of an if/elsif chain after the aircraft profiles,
#CLAUDE+          carrier_profile, which is entered in CARRIERS under that name; landings default to it. FlightGear loads the carrier model from its
#CLAUDE+          scenario, so the profile only describes it. New entry illustrious: HMS Illustrious, an axial deck with five wires and no barrier, so
#CLAUDE+          angle_deg 0 and a missed wire is a bolter; her published dimensions; the deck positions are estimates until read off the model.
#CLAUDE+   0.15.0 the curved carrier approach, manoeuvre "curve", as Royal Navy pilots flew the Seafire and the Corsair, whose long noses hid the deck
#CLAUDE+          on a straight final: a downwind leg along the port side of the ship, a continuous descending left turn onto the landing course, and
#CLAUDE+          a short straight final, CURVE_FINAL_M, where the land manoeuvre takes over for the touchdown and the wires. The path is fixed to the
#CLAUDE+          moving deck and flown by pursuit of a point CURVE_LOOK_S ahead on it, with the wind and the deck's motion through the air cancelled as
#CLAUDE+          in the line-up. The straight line-up stays for the landing manoeuvre. fSim.test_curved_carrier_landing(opts) places the aircraft on
#CLAUDE+          the downwind leg and flies it.
#CLAUDE+   0.14.1 an aircraft on the deck moves with it. Rob saw a landed aircraft stay still while the deck heaved under it: the deck was followed
#CLAUDE+          only while the land manoeuvre ran. Cruise on the ground now follows a deck it stands on, carrier_follow_deck, every tick. The whole
#CLAUDE+          flight deck counts, from new CARRIERS keys deck_aft_m and deck_fwd_m, the ends of the deck from the model origin, with
#CLAUDE+          deck_half_width_m and deck_right_m, not only the landing area; the touchdown check still needs the landing area. On the deck the
#CLAUDE+          aircraft takes the deck's pitch and roll along and across its heading, deck_attitude. CARRIERS entries one key to a line.
#CLAUDE+   0.14.0 the sea. A fully developed Pierson-Moskowitz sea from fSim's mean wind at 19.5 m over the sea, Rob's choice, as a fixed set of
#CLAUDE+          wave components with seeded phases, spread about the wind direction. Each carrier's heave, pitch and roll follow from the waves
#CLAUDE+          averaged over its waterline length and beam, roll through a resonance at its roll period, at the encounter frequency of its speed and
#CLAUDE+          heading. fSim writes them to the scenario carrier's orientation/model/roll-deg, pitch-deg and sea/heave, roll with the model's sign,
#CLAUDE+          the opposite of the aviation sign (Rob's check); and the landing uses the same motion: the deck height under the wheels and its
#CLAUDE+          vertical speed for the touchdown sink. The glide path stays on the mean deck, as the optical landing aid is stabilised.
#CLAUDE+          fSim.set_sea(kt, from_deg) sets the sea's wind, nil follows fSim's wind; fSim.sea_info() prints the sea and the ship motion.
#CLAUDE+   0.13.1 the turbulence levels follow FlightGear's weather dialog, which writes none 0, light 0.1, moderate 0.2 and severe 0.5 for
#CLAUDE+          each layer (Rob's check): TURB_LEVELS now maps 0.1 light, 0.2 moderate, 0.5 severe, linear between, severe above 0.5. Was 0.25,
#CLAUDE+          0.5 and 1.0. The line-up and final funnels widen with the turbulence, turb_funnel_extra: by W20 of its level in ft of height
#CLAUDE+          and a third of that in m across, 30 ft and 10 m in moderate turbulence, as stabilised-approach limits allow more in turbulence.
#CLAUDE+   0.13.0 turbulence. Dryden turbulence as MIL-F-8785C gives it and JSBSim's Milspec model applies it: gusts along, across and up through
#CLAUDE+          the flight path and a roll gust, added to the steady wind in the physics only; the line-up and landing laws plan with the steady
#CLAUDE+          wind. Strength from FlightGear's turbulence magnitude, 0 to 1: its presets override, else its weather layers; fSim.set_turbulence(m)
#CLAUDE+          sets it, nil to follow FlightGear again. 0.25 is light, 0.5 moderate, 1.0 severe. A fixed seed, TURB_SEED, restarted with each
#CLAUDE+          manoeuvre start from series_reset_state, makes the gusts the same run to run. fSim.gust(opts) adds one 1-cosine gust.
#CLAUDE+   0.12.7 Rob's test of the 0.12.5 listeners: a runtime 2 listener on /environment/config/presets fired when the weather dialog added
#CLAUDE+          entries, but not when the override value itself was turned off. Value changes below a listener do not reach it in this
#CLAUDE+          FlightGear. Listeners now sit on the three preset values themselves, wind-override, wind-from-north-fps and wind-from-east-fps; the
#CLAUDE+          check of all the settings, the layer tables included, runs every WIND_FG_POLL_S = 5 s; each read of FlightGear's wind resets
#CLAUDE+          the check's reference. The harness no longer passes value changes up to runtime 2 listeners, to match.
#CLAUDE+   0.12.6 a check every WIND_FG_POLL_S of FlightGear's wind settings, beside the listeners: in Rob's FlightGear run turning the --wind
#CLAUDE+          override off in the property tree did not reach the 0.12.5 listener. wind_fg_signature lists the override, its components and the
#CLAUDE+          layer tables; when it changes, fSim reads FlightGear's wind again, as after a listener. fSim.wind_watch() prints the signature and
#CLAUDE+          whether the listener has fired, to find out why it did not.
#CLAUDE+   0.12.5 fSim follows changes to FlightGear's wind settings. Rob turned the --wind override off in the property tree and fSim kept the
#CLAUDE+          override wind. Listeners on /environment/config/presets, boundary and aloft now read FlightGear's wind again WIND_FG_SETTLE_S after the
#CLAUDE+          last change, so a dialog that writes many values reads once. Only while the wind comes from FlightGear: not after set_wind.
#CLAUDE+   0.12.4 fSim takes FlightGear's wind profile as its own. Rob's checks: with --wind the wind is the same at every height, down to the ground;
#CLAUDE+          without it FlightGear follows the boundary and aloft layers of its weather configuration, as set in the manual basic weather dialog.
#CLAUDE+          fSim now reads those layers once and works out the wind at the fSim aircraft as FlightGear's LayerInterpolateController does at
#CLAUDE+          the FG main aircraft: boundary layers by height above the ground, aloft layers by altitude, a blend over boundary-transition-ft
#CLAUDE+          between them, heading and speed interpolated separately. fSim's own MIL-F-8785C log profile is no longer used for FlightGear's wind;
#CLAUDE+          set_wind with ref_ft still gives it. set_wind without ref_ft gives one wind at every height, as --wind does. Order of sources:
#CLAUDE+          --wind override, FlightGear's layers, fSim's /fsim/wind, calm. fSim.wind_from_fg() reads FlightGear's weather again after a change.
#CLAUDE+   0.12.3 the wind matches FlightGear's above the shear layer. Rob's check with --wind=90@15: FlightGear's wind at the FG main aircraft was
#CLAUDE+          15 kt at 5929 ft, where fSim's profile, anchored at 20 ft, gave 27 kt. FlightGear's wind is now taken as the wind at WIND_REF_FT,
#CLAUDE+          the top of the profile, and the MIL-F-8785C log profile shapes it only below that height. set_wind(from_deg, kt, src, ref_ft) gives
#CLAUDE+          kt at ref_ft, WIND_REF_FT unless given. fSim's wind as used is written to /fsim/wind/active, apart from the start-up input
#CLAUDE+          /fsim/wind/from-deg and speed-kt: in 0.12.2 set_wind wrote to the input, so the second read took it back as fSim's own wind.
#CLAUDE+          Terms in the wind comments: fSim aircraft, the aircraft fSim flies; FG main aircraft, the user's FlightGear aircraft; FG AI aircraft.
#CLAUDE+   0.12.2 FlightGear's --wind option writes /environment/config/presets/wind-from-north-fps and wind-from-east-fps, with wind-override true,
#CLAUDE+          not a heading and a speed, so 0.12.1 found nothing there. wind_from_fg now reads those two components; each is the part of the wind
#CLAUDE+          blowing from that direction. New fSim.wind_compare() prints fSim's wind at the aircraft's height next to FlightGear's /environment
#CLAUDE+          wind, to check the two agree.
#CLAUDE+   0.12.1 the wind at start-up. FlightGear's --wind option did not reach fSim: the boundary-layer entry 0 was there with 0 kt, so 0.12.0
#CLAUDE+          took it as calm. wind_from_fg now takes the first source that has a wind: fSim's own /fsim/wind/from-deg and speed-kt, set with
#CLAUDE+          --prop:, then FlightGear's /environment/config/presets, where --wind writes, then the boundary-layer entry 0, then the wind at the
#CLAUDE+          aircraft. It lists what it found, and reads again WIND_FG_RETRY_S after load, as FlightGear may not have set up its weather yet;
#CLAUDE+          the second read does nothing once set_wind has been called. set_wind writes the wind to /fsim/wind.
#CLAUDE+   0.12.0 steady wind. fSim keeps its own wind, WIND: direction and W20, the speed at 20 ft, read once at load from FlightGear's weather
#CLAUDE+          properties or set with fSim.set_wind(from_deg, kt), so every run sees the same wind. Shear: the MIL-F-8785C logarithmic profile with
#CLAUDE+          WIND_Z0_FT up to WIND_TOP_FT, constant above. The physics works out airspeed, angle of attack, path angle and the lift direction from
#CLAUDE+          the velocity relative to the air; position and ground contact keep the velocity over the earth. state.speed is the airspeed; new
#CLAUDE+          state.gs_mps and track_deg. In flight the heading follows the velocity through the air, so the aircraft crabs; after lift-off and
#CLAUDE+          touchdown it turns to the new heading at HDG_SLEW_DPS. The line-up takes the reference's velocity relative to the air, so its crab and
#CLAUDE+          closing speed include the wind; the take-off climb-out and the go-around hold the runway track; the carrier phase 0 closing speed
#CLAUDE+          includes the headwind. The path-angle laws, the turn's bank and update_pitch_target use the horizontal airspeed, air_vh, since gamma_deg
#CLAUDE+          is now the path through the air. On the wheels the velocity step is over the ground, so a crosswind does not push the aircraft sideways;
#CLAUDE+          the roll-out and rejected take-off count as stopped by the speed over the ground. A start placed in the air is given the airspeed asked
#CLAUDE+          for, plus the wind. The land manoeuvre's time limit grows in a headwind, land_timeout_s, and land phase 0 compares the heading with
#CLAUDE+          the crabbed heading, not the runway heading.
#CLAUDE+   0.11.4 on the ground the heading follows the velocity relative to the surface and is held once stopped: an aircraft stopped on a deck
#CLAUDE+          moves with the ship and had turned to the ship's heading, 8 deg off the landing course.
#CLAUDE+   0.11.3 Ju 87 model_ground_offset_ft 2.0 m. Clemenceau deck height and aim point from the scenario file: deck 14.27 m, aim on the wires position,
#CLAUDE+          59.91 m aft and 3.13 m to port.
#CLAUDE+   0.11.2 optional profile keys aspect_ratio and oswald_e: K_IND = 1 / (pi x AR x e) when both are set, otherwise 0.09 as before; the profile line
#CLAUDE+          prints K. Seafire F Mk III: 331 mph at sea level and 1,520 hp at +18 lb, the figures of Rob's power balance, AR 5.61, e 0.84: C_D0 0.0220.
#CLAUDE+   0.11.1 landing phase 0 refuses an approach started faster than LAND_MAX_ENTRY_VREF x Vref, 1.6, and prints that maximum; the aircraft stays in
#CLAUDE+          cruise. test_landing, test_carrier_landing and the landing abort series start at that circuit speed instead of cruise speed. Line-up gate:
#CLAUDE+          the expected path angle is from the closing speed on the reference, so a moving deck no longer reads as off the path. New optional profile
#CLAUDE+          key ejector_thrust_N, exhaust thrust added to the propeller thrust derived from engine_power_kW. Seafire F Mk III profile from Rob's
#CLAUDE+          A&AEE figures.
#CLAUDE+   0.11.0 retractable gear: optional profile keys gear_cd0, the zero-lift drag added with the gear down, and gear_max_speed_mps; state gear and
#CLAUDE+          gear_cmd. The gear moves over GEAR_TIME_S, only below the gear limit speed, and is locked down on the ground. Down: placed on a runway
#CLAUDE+          and from the start of a landing line-up, extending once below the limit speed; up: after lift-off above TAKEOFF_GEAR_UP_AGL_FT, when a
#CLAUDE+          go-around raises its flaps, and at a hand-back to normal flight. With gear_cd0 set, flap_cd0_mult covers the flaps only.
#CLAUDE+          Spitfire XVI: gear_cd0 0.019 below 160 mph, flap_cd0_mult 2.5 to 3.8. New Seafire F Mk III profile, /seafireIII, for carrier landing.
#CLAUDE+          Loop and Immelmann: the pull load is ramped up at onset g/s, default LOAD_ONSET_GPS, 6 as in the split-S; the F-15 Immelmann pulled
#CLAUDE+          6.82 g for one tick against 5.4 g commanded, because the rate lead added about 1 deg of alpha before the path turned.
#CLAUDE+   0.10.1 update_pitch_target: the climb and descent rate limits on the smoothed path angle now limit the part of a step beyond level; they were
#CLAUDE+          skipped when gamma_cmd_f rested a fraction below 0, which gave 1.82 g at every climb start on the Spitfire. Found by the Nasal test harness.
#CLAUDE+   0.9.0  carrier landing, first version: straight-in approach to a moving angled deck, no flare, arrester wires, bolter. New: CARRIERS, the deck
#CLAUDE+          geometry of each carrier; carrier_deck, a runway record for the landing area refreshed each tick from the ship; start_landing takes
#CLAUDE+          opts.carrier; start_land takes opts.flare, default 0 on a deck; references take an offset from the ship origin, off { fwd_m, right_m,
#CLAUDE+          up_ft }; ground friction and the stop act on the velocity relative to the surface, state.surface_vE and surface_vN, which a deck sets;
#CLAUDE+          state.arrest_mps2, the wire deceleration. Test code: fSim.test_carrier_landing(opts) with a dead-reckoned ship, no scenario needed.
#CLAUDE+          The Clemenceau deck figures are estimates from the scenario model offsets, to be checked in Blender.
#CLAUDE+   0.8.3.5 Ju 87B-2: max_speed_mps 95.6, 344 km/h at sea level, the middle of the 338-350 km/h in the Kennblatt and Rechlin summaries;
#CLAUDE+          engine_power_kW 883, the Jumo 211Da's 1,200 PS for take-off; prop_eta 0.75. Gives C_D0 0.034 and, at full throttle and 225 km/h IAS,
#CLAUDE+          3,000 m in about 8.3 min against the Kennblatt's 8.8 min, the model having one power rating where the real climb used 1.25 ata.
#CLAUDE+   0.8.3.4 A6M5: max_speed_mps 131.2, about 293.5 mph at sea level from the Eglin Field TAIC Report No. 38 curve at 2,750 rpm and +300 mmHg,
#CLAUDE+          and engine_power_kW 843, the Sakae 21's 1,130 hp take-off rating; max_thrust_N is now derived from power.
#CLAUDE+   0.8.3.3 Bf 109G-14: max_speed_mps 157.8, 568 km/h at sea level with MW-50 at 1.7 ata, and engine_power_kW 1324, the DB 605AM's
#CLAUDE+          1,800 PS for take-off; max_thrust_N is now derived from power.
#CLAUDE+   0.8.3.2 Spitfire XVI engine_power_kW 1490, about 2,000 hp at +25 lb, so max_thrust_N is derived from power; the Boscombe Down JL.165
#CLAUDE+          Mk IX trial is taken as valid for the XVI. The /spitfire Mk IX profile is deleted: the XVI profile covers it.
#CLAUDE+   0.8.3.1 Spitfire IX and XVI profiles: max_speed_mps 162.7, 364 mph, with max_speed_alt_ft 2800, from the A&AEE Boscombe Down trial of
#CLAUDE+          Spitfire IX JL.165, Merlin 66 at +25 lb and 3000 rpm in MS gear, 1 Feb 1944. max_thrust_N is unchanged until a power is chosen.
#CLAUDE+   0.8.3  thrust and top speed from published figures. New optional profile keys: engine_power_kW (take-off power, first choice),
#CLAUDE+          static_thrust_N (used when no power is given), prop_eta (propeller efficiency at top speed for the power, default 0.8) and
#CLAUDE+          max_speed_alt_ft (the height the published max_speed_mps belongs to, default 0). derive_profile, run at load before eq. 4,
#CLAUDE+          solves the sea-level max_speed_mps at which the model flies the published speed at that height and the max_thrust_N from
#CLAUDE+          power or static thrust, and writes both into perf_profile; a profile with max_thrust_N and no new keys loads as before.
#CLAUDE+          The load prints the derived values: sea-level speed, max_thrust_N and its source, static thrust, T/W, C_D0 with a plausibility
#CLAUDE+          flag, and best climb against the published climb_rate; perf_check prints the same line. K_IND and THRUST_LAPSE moved up in the
#CLAUDE+          aerodynamics block so derive_profile can use them. Profile notes: max_thrust_N is the thrust at top speed, not static thrust;
#CLAUDE+          researched low-altitude speeds and powers added as comments with blank new keys, for Rob to choose. The monitor shows Roll again.
#CLAUDE+   0.8.2.9 on the ground test from the take-off log on LFML 31R: 0.8.2.8 counted the aircraft on the ground only while its vertical speed less the
#CLAUDE+          ground rate was below 0.01 m/s. A rolling aircraft has v_up 0 while a downhill runway falls away under it at about 0.8 m/s, so the test
#CLAUDE+          flickered off from about 10 m/s, the wheel load dropped out of the load factor, and a flagged-off tick just after rotation began was taken
#CLAUDE+          as the lift-off, at pitch 0. The test is now v_up <= max(ground_rate_mps, 0) + 0.01: a deck rising into the wheels still counts as contact.
#CLAUDE+          The touchdown sink is unchanged. test_lineup_mc takes mopts.only, a vector of case numbers to fly, with the same random draws as the full
#CLAUDE+          run, and mopts.monitor_rows, default 1
#CLAUDE+   0.8.2.8 touchdown sink rate relative to the ground: state.ground_rate_mps, the rate the ground under the aircraft rises, set by
#CLAUDE+          runway_follow_ground from the runway slope and later by a moving deck; the touchdown record and the hard landing test use the closure
#CLAUDE+          rate, and keep the sink through the air as sink_air_mps. On LFML 31R the log showed 1.23 m/s through the air, about 0.4 m/s onto the runway
#CLAUDE+   0.8.2.7 from the abort tests: the float check counts the flare still to fly, land_float_m, so it goes around when the runway left after the
#CLAUDE+          touchdown would be short; case 8 landed with 61 m left, having passed the old check by 3 m. start_landing refuses an aim point with less
#CLAUDE+          than LAND_STOP_FACTOR times the stop distance at the approach speed beyond it. Phase 0 prints FORCED, not REFUSED, when force carries on.
#CLAUDE+          Test case 8 is now aim_beyond_runway, refused at phase 0; new case 10 float flies the same aim point with force = 1
#CLAUDE+   0.8.2.6 landing abort tests, test_landing_aborts. The series runner takes an optional manoeuvre name per case and records the last runway
#CLAUDE+          landing and the flap position in each row. start_land takes opts.timeout_s
#CLAUDE+   0.8.2.5 chase camera: the root is set CAMERA_ROOT_FRAMES frames after view 101 is selected, was 0.1 s, which showed the UFO briefly, and is
#CLAUDE+          checked for CAMERA_ROOT_CHECK_FRAMES frames in case the view initialises later. The on_frame hook is also called by the physics tick
#CLAUDE+          when it writes the model's orientation: in a hard bank the camera kept the extrapolated values for that frame while the model showed
#CLAUDE+          the physics values, a jitter at 6 Hz that grew with the turn rate
#CLAUDE+   0.8.2.4 chase camera: FlightGear re-initialises view 101 whenever it is selected, and the re-initialised root no longer finds the proxy, so
#CLAUDE+          after cycling views the AI view showed the UFO. A listener on the current view sets config/root again, after the same 0.1 s delay, each
#CLAUDE+          time view 101 is selected. The proxy is filled by the animation manager, through a new optional per-object hook on_frame, in step with
#CLAUDE+          the model and without a timer of its own
#CLAUDE+   0.8.2.3 chase camera, second attempt: 0.8.2.2 left the camera on the UFO, because selecting the view again reset its config/root. The view
#CLAUDE+          root is now a proxy node, as in gui_ai_views.nas, which a frame timer fills from the model: position and heading always, pitch and roll
#CLAUDE+          only with fSim.camera_track("full"). The eye pitch and roll paths are no longer touched and the view is not selected again
#CLAUDE+   0.8.2.2 chase camera follows the heading only, not pitch and roll: setup_fSim_chase_view points the view's eye pitch and roll paths at a
#CLAUDE+          property held at 0; console helper fSim.camera_track("heading" or "full") switches between that and the original tracking
#CLAUDE+   0.8.2.1 from the first landing log. The touchdown is recorded whenever the wheels make contact, also when a step ends inside the
#CLAUDE+          GROUND_CONTACT_FT band above the ground: the second landing had no touchdown record and reported a sink of 0. The line-up gate starts
#CLAUDE+          its successor without the cruise tick, which flew one tick at full throttle towards the old speed target, a 0.90 g dip. The
#CLAUDE+          flare commands its sink rate relative to the sloping runway, smoothly, sqrt((h/tau)^2 + td^2), and land_flare_shift_m allows for
#CLAUDE+          the slope; on LFML 31R, falling 2 percent, the flare floated 330 m. update_pitch_target restarts its smoothed path angle from the path
#CLAUDE+          flown and limits a steepening descent like a steepening climb, the 0.33 g push at the start of the line-up. Spitfire XVI
#CLAUDE+          thrust_speed_exp 0.82; the monitor shows the flap position
#CLAUDE+   0.8.2  landing on a runway: start_landing chooses the runway, sets landing flap and flies a line-up to the gate at RUNWAY_GATE_AGL_FT on the
#CLAUDE+          RUNWAY_GLIDE_DEG glide path, then the new land manoeuvre: final approach with stabilised-approach checks, exponential flare to
#CLAUDE+          LAND_TD_SINK_MPS, the glide path aimed land_flare_shift_m short of the aim point so the touchdown is at it, touchdown, braked roll-out, stop held on the runway; go-around from final, from a float, or on timeout. Result in
#CLAUDE+          last_landing. start_lineup takes opts.flaps. nav_goaround sets go-around flap and raises it at the end. Take-off: the climb law's
#CLAUDE+          smoothed path angle starts from the actual path at lift-off, the 1.58 g after lift-off; clean-up starts before the flap limit speed.
#CLAUDE+          Shared helpers climb_out_steer and airborne_handback. Console fSim.landing(opts) and test code test_landing(opts)
#CLAUDE+   0.8.1.3 takeoff_handback resets the climb law's smoothed path angle to the actual path angle, which removes the 1.31 g pull at the hand-over.
#CLAUDE+          New console helper perf_check(opts) prints static thrust, T/W, C_D0, the model's best climb and Vy against the published climb_rate,
#CLAUDE+          for the profile as loaded, for a static thrust or engine power given in opts, and for the max_thrust_N that matches the climb_rate
#CLAUDE+   0.8.1.2 runway terrain heights: each end records its source, terrain or airport elevation, runway_info shows it, runway_refresh retries
#CLAUDE+          geodinfo each second from runway_follow_ground, and a take-off waits up to TAKEOFF_TERRAIN_WAIT_S, brakes on, for the heights before
#CLAUDE+          the roll. Climb-out and clean-up pitch rise no faster than TAKEOFF_ROTATE_DPS. update_pitch_target: a steepening climb is limited to
#CLAUDE+          CLIMB_DN_RISE 0.2 g, which removes the 1.37 g pitch-up when the climb mode reaches its climb speed. Steep runways stay out of scope
#CLAUDE+   0.8.1.1 take-off from the first flight log: rotation 5 deg/s, was 3; climb-out holds max of V2 and the lift-off speed, was V2, which made a
#CLAUDE+          20 deg zoom at 1.46 g and pitch 30 deg; pitch capped at TAKEOFF_PITCH_MAX_DEG 15 in climb-out and clean-up; flaps up at 1.3 x the clean
#CLAUDE+          stall speed, was 1.2, accelerating towards 1.4 x; n_load includes the wheel load
#CLAUDE+   0.8.1  take-off: start_takeoff with phases roll, rotate, climb_out, accelerate and a hand-back to start_climb with the speed hold on;
#CLAUDE+          phase 0 accelerate-stop check, rejected take-off below Vr when the runway runs short or the wheels stay down; result in last_takeoff;
#CLAUDE+          listener, dispatcher and console helper fSim.takeoff. Sloping runways: runway_record samples the far end too, runway_ground_ft
#CLAUDE+          interpolates, runway_follow_ground keeps ground_ft and a rolling aircraft on the slope; place_on_runway uses it. roll_estimate is the
#CLAUDE+          ground roll integration, moved from test_roll_expected; runway_along
#CLAUDE+   0.8.0.1 runway_record reads rwy.threshold and rwy.width by member access: FGRunway is a ghost, and rwy["threshold"] threw
#CLAUDE+          extract from non-container in runway_info. Spitfire XVI flap values and model offset as set by Rob
#CLAUDE+   0.8.0  physics layer for take-off and landing, no new manoeuvres yet. Flaps: deployment fraction moving towards flaps_cmd over FLAP_TIME_S,
#CLAUDE+          driven up above the flap limit speed, multiplying the lift coefficient and the zero-lift drag; stall speed, alpha_for_load and
#CLAUDE+          command_load allow for them. Ground contact when state.ground_ft is set: normal force, rolling and braking friction, wings level and
#CLAUDE+          pitch not below 0 on the ground, touchdown record with a hard-landing report. Cruise holds an aircraft on the ground; climb and the
#CLAUDE+          other manoeuvres refuse to start there. Runway helpers from airportinfo and geodinfo: runway_record, runway_best_aligned,
#CLAUDE+          runway_best_for_landing, landing_distance_m, place_on_runway, flight_speeds, runway_info. Optional profile keys flap_cl_mult,
#CLAUDE+          flap_cd0_mult, flap_max_speed_mps, model_ground_offset_ft. Test code test_accel_stop and test_touchdown. Ignored: propwash, ground effect,
#CLAUDE+          tail-dragger pitch, wind. Nothing changes in flight while ground_ft is nil and the flaps are up
#CLAUDE+   0.7.4.4 predict_dive takes adaptive steps: 0.05 s while the path, the brakes or the pull-out are changing, up to 0.5 s in the steady dive
#CLAUDE+          with at most a 2 % speed change per step, and the step that reaches the pull-out height lands on it; DIVE_PRED_ADAPTIVE = 0 restores the
#CLAUDE+          fixed steps; result gains steps. Test code fSim.test_predict_dive compares both. Reposition: a heading change over NAV_REPO_TURN_DEG
#CLAUDE+          in reposition_out is turned towards the offset line, no longer the shorter way
#CLAUDE+   0.7.4.3 test code only: test_lineup_mc, a Monte Carlo bench of the line-up errors at the gate from randomly dispersed starts, run through the series
#CLAUDE+          runner with a seeded generator, so a seed repeats its cases; prints one MC line per case and the statistics. No change to the flight model
#CLAUDE+   0.7.4.2.2 reposition: the aircraft now reaches the start point outbound along the offset line before turning back; it flew direct to the point
#CLAUDE+          before, so it could arrive from the side and end the turn far off the line. New NAV_REPO_ON_LINE_R and NAV_REPO_OUT_DEG.
#CLAUDE+          Test case 6 now uses a negative gate heading tolerance, which can never be met
#CLAUDE+   0.7.4.2.1 test code only: test_reposition runs nine line-up cases with synthetic references through the series runner and prints PASS or FAIL
#CLAUDE+          for each; the series runner takes an on_done function, called with series.results when a series ends. No change to the flight model
#CLAUDE+   0.7.4.2 lineup: reposition, only with on_abort "reposition" and only once: after an abort that the geometry can cure, or at a bad start
#CLAUDE+          because the aircraft is past the gate or cannot reach the line in time, the aircraft flies to a start point on the extended line, turns onto
#CLAUDE+          the course and, if a fresh phase 0 check passes, flies attempt 2 from the intercept phase; otherwise it goes around. New: nav_crab, the crab
#CLAUDE+          formula from nav_geometry now shared; nav_wants_reposition, nav_can_reposition, nav_start_reposition, nav_reposition, NAV_REPO_* constants;
#CLAUDE+          nav_check returns fix; nav_abort takes can_repo; last_lineup gains repos and first_reason; series rows show a reposition.
#CLAUDE+          The perf key approach_speed_mps is now cruise_speed_mps, added blank to the profiles. Comments updated for the lineup name
#CLAUDE+   0.7.4.1 the 0.7.3 approach manoeuvre is renamed lineup, because the dive already has an approach phase: start_lineup, update_lineup_reference,
#CLAUDE+          manoeuvre and listener name lineup, state.last_lineup, field m.v_lineup, log lines begin Lineup, series rows say lineup.
#CLAUDE+          The dive's approach phase, dive_approach and DIVE_APPROACH_MAX keep their names; so does the perf key approach_speed_mps. No change in behaviour
#CLAUDE+   0.7.3.4 approach: leaving the funnel is no longer an abort while the closed form check says the gate can still be reached, the aircraft drops back to the intercept phase;
#CLAUDE+          the heading of a turning reference is smoothed before it turns the line; the climb rate of the reference is fed forward into the height command
#CLAUDE+   0.7.3.3 approach: an error far outside the funnel aborts at once, and the go-around holds the present heading 
#          unless the aircraft is already close to the course
#CLAUDE+   0.7.3.2 approach: the refusal for an aircraft already past the gate says when reversing the course would fit; 
#          the course_deg and course_rel comment states the directions explicitly
#CLAUDE+   0.7.3.1 phase 0 takes the closing speed from the speed flown now when that is below the approach speed; the approach local variable geo (a FlightGear namespace) is now nl; an on_abort function is called with no manoeuvre running so that it can start one (it was refused before)
#CLAUDE+   0.7.3  approach: a guidance layer above cruise() that flies the aircraft onto a line (reference point or moving object, course, glide angle,
#CLAUDE+          gate), phase 0 feasibility check, phase 1 intercept, phase 2 tracking inside a funnel, the gate check against the entry conditions of
#CLAUDE+          an optional successor manoeuvre (then), abort with a reason and a default go-around, result in state.last_approach. Geometry (turn
#CLAUDE+          radius, intercept and settle times) comes from the aircraft profile. New optional perf keys max_turn_rate_dps (also read by
#CLAUDE+          update_roll_target, default 3), approach_speed_mps, goaround_margin_ft.
#CLAUDE+          Series runner: start accepts lat and lon, rows show the approach result.
#CLAUDE+          No change to the other manoeuvres
#CLAUDE+   0.7.2.1 series runner returns the aircraft to its starting position, altitude, heading and speed when the series ends (option home, default 1;
#CLAUDE+          run_series_stop(1) does the same); profiler also keeps osum so the report shows omean, the mean cost of the samples over 1 ms
#CLAUDE+   0.7.2  profiler keeps the maximum over ALL samples and a separate outlier maximum (omax); the dive pull-out starts when the altitude is
#CLAUDE+          expected to cross the pull-out height within half a tick (was: the first tick below it, so on average half a tick late);
#CLAUDE+          series runner (run_series, series_cases, hook series_step in run_flight_physics) for repeatable batches of any manoeuvre:
#CLAUDE+          test code, idle unless started. Target and release code is unchanged and is not being extended
#CLAUDE+   0.7.1  deleted
#CLAUDE+   0.7.0  reference record and tracker (hash or AI property path, dead reckoning, validity check), local east/north helpers,
#CLAUDE+          start_dive n_push default -1. No change to the control laws
#CLAUDE+   0.6.1  monitorValues runs on a maketimer (created next to the physics timer) instead of a chain of settimer calls: one sample
#CLAUDE+          per interval, no duplicate rows, restarting it cannot create a second chain
#CLAUDE+   0.6.0  new dive manoeuvre (start_dive) for profiles with terminal_speed_mps (Ju87 only so far): air brakes raise CD0 (value from the terminal
#CLAUDE+          speed, 1 s ramp each way), straight dive at dive_angle_deg, pull-out started at pullout_agl_ft at the load limit, zoom to an
#CLAUDE+          altitude set by the excess speed at the base, then cruise. predict_dive refuses unsafe dives.
#CLAUDE+   0.5.0  set_targets starts a climb (start_climb) when the new altitude needs one, optional fifth argument sched
#CLAUDE+          (max_rate default, max_angle, economy); start_climb stays quiet for descents
#CLAUDE+   0.4.0  new climb mode: start_climb(opts) with schedule max_rate (Vy), max_angle (Vx) or economy (max (T-D)/T); it reverts
#CLAUDE+          to cruise when cruise can handle the altitude change; best_climb_speed(self, mode) with a per-mode cache;
#CLAUDE+          update_pitch_target is altitude capture plus protection (reference speed 1.2 x stall unless the caller passes one);
#CLAUDE+          v_climb perf key and its override deleted
#CLAUDE+   0.3.0  loop guard also refuses when the predicted top speed is below LOOP_MIN_TOP_RATIO x the stall speed; per-aircraft loop defaults
#CLAUDE+          (perf loop_entry_speed_mps, loop_n_bottom, loop_min_top_ratio); new cruise() base mode (heading, altitude and, with
#CLAUDE+          auto_throttle, speed hold) runs after every manoeuvre and restores the pre-manoeuvre throttle mode; set_targets gains spd
#CLAUDE+   0.2.0  cleanup of start_loop defaults, speed floors, monitor nil guard, unknown-model message, optional perf keys, version number
#CLAUDE+   0.1.0  baseline as uploaded
#CLAUDE- var FSIM_VERSION = "0.30.1";
#CLAUDE- var FSIM_VERSION = "0.31.0";   #CLAUDE~ 0.31.0
#CLAUDE- var FSIM_VERSION = "0.32.0";   #CLAUDE~ 0.32.0
#CLAUDE- var FSIM_VERSION = "0.32.1";   #CLAUDE~ 0.32.1
#CLAUDE- var FSIM_VERSION = "0.32.2";   #CLAUDE~ 0.32.2
var FSIM_VERSION = "0.32.3";   #CLAUDE~ 0.32.3
#CLAUDE+ 0.17.0: the file this was loaded from and its namespace, for fSim.reload and switch_aircraft
var FSIM_FILE = caller(0)[2];
var FSIM_NAMESPACE = "fSim";
#CLAUDE+ 0.17.0: every timer and listener fSim makes, so fSim_shutdown can stop them all before a reload
var FSIM_TIMERS = [];
var FSIM_LISTENERS = [];
var fsim_timer = func(interval, fn) { var t = maketimer(interval, fn);  append(FSIM_TIMERS, t);  return t; };
var fsim_listen = func(node, fn, init = 0, type = 1) { var id = setlistener(node, fn, init, type);  append(FSIM_LISTENERS, id);  return id; };
# Explicitly define fS
var fS = {
    version: FSIM_VERSION,
    state: nil,

    # note roll and pitch targets are not set here.  They are outputs, calculated by functions to update altitude and heading
    # The rule is that manoeuvres don’t touch the user targets below until their documented hand-back.
    set_targets: func(hdg = nil, alt = nil, thr = nil, spd = nil, sched = nil) {   #CLAUDE~ 0.5.0: sched = climb schedule   #CLAUDE~ 0.3.0: spd added (target speed, kts)
        if (me.state == nil) {
            print("Error: fS.state is not initialized.");
            return;
        }
        if (hdg != nil)   me.state.tgt_heading = hdg;
        if (alt != nil)   me.state.tgt_altitude_ft = alt;
        if (thr != nil) {   #CLAUDE~ 0.3.0: a throttle set by hand turns the cruise auto throttle off
            me.state.throttle = thr;
            me.state.auto_throttle = 0;
        }
        if (spd != nil) {   #CLAUDE~ 0.3.0: a target speed turns it on: cruise then holds tgt_speed with the throttle (if both are given, spd wins)
            me.state.tgt_speed = spd;
            me.state.auto_throttle = 1;
        }
        #CLAUDE+ 0.5.0: a new altitude is handed to start_climb, which decides whether cruise can fly it. Not while a manoeuvre is
        #CLAUDE+ running: the target is stored and the manoeuvre hands back to cruise (or the running climb flies to it).
        if (alt != nil and me.state.manoeuvre == nil) {
            if (start_climb(me.state, { schedule: sched or "max_rate" }) != nil)
                me.state.pre_manoeuvre = { auto: me.state.auto_throttle, thr: me.state.throttle };
        }
        
        print(sprintf("fSim: Target Update -> Hdg: %.1f° | Alt: %.1f ft | Thr: %.2f", 
            me.state.tgt_heading, me.state.tgt_altitude_ft, me.state.throttle));
    },
    
    get_state: func() {
        if (me.state == nil) return;
        print(sprintf("fSim: Current State -> Hdg: %.1f (Tgt: %.1f) | Spd: %.1f kts | Alt: %.1f ft (Tgt: %.1f) | Thr: %.2f", 
            me.state.hdg, me.state.tgt_heading, me.state.speed, me.state.alt_ft, me.state.tgt_altitude_ft, me.state.throttle));
    },

    ########################## profiling ###########################
    # Set prof.enable = 1, run for a while, then call prof.report() from the Nasal console.
    # systime() is wall-clock seconds with sub-microsecond fraction; max >> mean means GC or
    # a frame hitch landed inside the timed section.
    # What the profile terms measure:
    # All timings come from run_flight_physics and the animation manager:
    # anim is the animation manager's per-frame update. It runs about five times per physics tick, reads the model's position and attitude nodes, advances them by the last rates, and writes them back.
    # control is the controller part of a physics tick: the manoeuvre's update (or cruise()) plus update_orientation. 
    # All of the approach re-prediction lands here.
    # force is update_force_physics, the four-force physics: lift, drag, thrust and weight, the velocity update, and the position state.
    # push is everything after the physics step: copying the rates and attitude into the animation manager and writing the model's nodes.
    # tick is the whole run_flight_physics call. It also includes the series hook, which is why it is slightly more than the sum of the other three.

    prof: {
        enable: 0,
        stats: {},
        timestamps_1: [],
        timestamps_5: [],
        add: func(name, sec) {
            var st = me.stats[name];
            if (st == nil) {
                st = { n: 0, sum: 0.0, max: 0.0, omax: 0.0, osum: 0.0, over1: 0, over5: 0 };   #CLAUDE~ 0.7.2: omax = largest outlier (over 1 ms); 0.7.2.1: osum = their total
                me.stats[name] = st;
            }
            if (sec > st.max) st.max = sec;                         #CLAUDE+ 0.7.2: max over ALL samples, outliers included
            if (sec > 0.001 and sec > st.omax) st.omax = sec;       #CLAUDE+ 0.7.2: largest outlier
            if (sec > 0.001) st.osum += sec;                        #CLAUDE+ 0.7.2.1: total time of the outliers
            if (sec > 0.005) {
                st.over5 += 1;
                append(me.timestamps_5, systime());
            }
            elsif (sec > 0.001) {
                st.over1 += 1;
                append(me.timestamps_1, systime());
            }
            else
            {
                st.n += 1;
                st.sum += sec;
            }
            # st.n += 1;
            # st.sum += sec;
            # if (sec > st.max) st.max = sec;
            # if (sec > 0.001) st.over1 += 1;
            # if (sec > 0.005) st.over5 += 1;
        },
        start: func() {
            me.stats = {};
            me.timestamps_1 = [];
            me.timestamps_5 = [];
            me.t0 = systime();
            me.enable = 1;
        },
        stop: func() {
            me.enable = 0;
            me.report();
        },        
        report: func() {
            foreach (var k; keys(me.stats)) {
                var st = me.stats[k];
                print(sprintf("%-9s n=%6d  mean=%7.1f us  max=%8.1f us  omax=%8.1f us  omean=%8.1f us  >1ms: %d  >5ms: %d",
                            k, st.n, 1.0e6 * st.sum / math.max(st.n, 1), 1.0e6 * st.max, 1.0e6 * st.omax,
                            1.0e6 * st.osum / math.max(st.over1 + st.over5, 1), st.over1, st.over5));   #CLAUDE~ 0.7.2: n and mean cover the samples under 1 ms only; max covers all; omax is the largest sample over 1 ms
            }
            print("--- Timestamps of outliers (>5ms) ---");
            foreach (var val; me.timestamps_5) print(sprintf("%.5f", val));
            print("--- Timestamps of outliers (>1ms) ---");
            foreach (var val; me.timestamps_1) print(sprintf("%.5f", val));
        },
        reset: func() { 
            me.stats = {}; 
            me.timestamps_1 = [];
            me.timestamps_5 = [];
        },
    },
};


# Physical & Conversion Constants
var g = 9.80665;             # Acceleration due to gravity (m/s^2)
var rho0 = 1.225;            # Sea level air density (kg/m^3)
var lbf_to_N = 4.44822;
var kts_to_mps = 0.514444;
var PI = 3.14159265358979;


var m_per_deg_lat = 111699.7;
var m_per_deg_lon = 111321.5;

var update_m_per_deg_latlon = func() {
    var alat_deg = getprop("/position/latitude-deg") or 37.61899;
    var aLat_rad = alat_deg * D2R;
    m_per_deg_lat = 111699.7 - 1132.978 * math.cos(aLat_rad);
    m_per_deg_lon = 111321.5 * math.cos(aLat_rad);
};
update_m_per_deg_latlon();

#CLAUDE+ 0.22.0: the same at a given latitude, deg; nil leaves them as they are.
var update_m_per_deg_at = func(lat_deg) {
    if (lat_deg == nil) return;
    var r = lat_deg * D2R;
    m_per_deg_lat = 111699.7 - 1132.978 * math.cos(r);
    m_per_deg_lon = 111321.5 * math.cos(r);
};

########################## helpers ###########################

var wrap180 = func(x) {
    x = math.fmod(x + 180.0, 360.0);
    if (x < 0.0) x += 360.0;
    return x - 180.0;
};

var wrap360 = func(x) {
    x = math.fmod(x, 360.0);
    if (x < 0.0) x += 360.0;
    return x;
};

########################## air_density ###########################
# ISA troposphere density (kg/m^3); a loop changes altitude by thousands of feet
var air_density = func(alt_m) {
    var h = math.max(alt_m, 0.0);
    return rho0 * math.pow(1.0 - 2.25577e-5 * h, 4.25588);
};

########################## lift_curve ###########################
# Lift coefficient vs angle of attack (rad, wrapped to +/- pi): linear, then stall
var lift_curve = func(a) {
    var cl = C_L_vmax + CL_ALPHA * a;
    if (a > A_STALL_POS)
        cl = CL_MAX * math.max(0.3, 1.0 - 1.5 * (a - A_STALL_POS));
    else if (a < A_STALL_NEG)
        cl = -CL_MAX * math.max(0.3, 1.0 - 1.5 * (A_STALL_NEG - a));
    return cl;
};


########################## thrust_at ###########################
# Thrust at full throttle for air density rho and speed v (m/s).
# perf.max_thrust_N is the thrust at max_speed_mps (where thrust = drag), so it is the LOW end of
# what a propeller gives. A propeller's thrust falls with speed, roughly T ~ 1/V^p with p between
# 0 (constant thrust, a jet-like model) and 1 (constant power). perf.thrust_speed_exp sets p
# (default 0 = unchanged behaviour; 0.53 reproduces the published 5.7 m/s sea-level climb of the
# fkdr1). Below 0.4 x max speed the thrust is held at its 0.4 x max speed value (static thrust).
var thrust_at = func(self, v, rho) {
    var T = self.perf.max_thrust_N * math.pow(rho / rho0, THRUST_LAPSE);
    var p = self.perf["thrust_speed_exp"] or 0.0;
    if (p > 0.0) {
        var vmax = self.perf.max_speed_mps;
        T *= math.pow(vmax / math.max(v, 0.4 * vmax), p);
    }
    return T;
};




########################## thrust_available ###########################
# Thrust available at full throttle at the current speed and altitude (N)
var thrust_available = func(self) {
    return thrust_at(self, self.speed * kts_to_mps, air_density(self.alt_ft * 0.3048));
};

#CLAUDE+ 0.24.0 ########################## propeller idle drag ###########################
#CLAUDE+ Up to 0.23 thrust was throttle x full thrust: at idle zero, never negative. A propeller in fine pitch with the throttle closed is turned
#CLAUDE+ by the air: it must drive the engine against its friction, pumping and supercharger, and works as a turbine, so it makes drag. The
#CLAUDE+ throttle now sets the shaft power, which runs from the rated power down to minus the friction power P_f:
#CLAUDE+     P = throttle (P_max + P_f) - P_f,  P_f = idle_power_frac x P_max
#CLAUDE+ P > 0, the engine drives:   T = full thrust x P / P_max   (thrust_at already holds eta: T x V = eta P)
#CLAUDE+ P < 0, the air drives:      T = P / (eta_t V)            negative, a drag; eta_t, the propeller's efficiency as a turbine, < 1
#CLAUDE+ Thrust passes through zero at throttle f / (1 + f), about 0.07 for f 0.08. The drag falls with speed as P_f / V while the governor holds
#CLAUDE+ the rpm; below PROP_GOV_SPEED_FRAC x max_speed_mps the propeller is at its fine stop and the rpm and the drag fall away, here as
#CLAUDE+ (V / V_gov)^2, so a stationary or slow aircraft on the ground has none.
#CLAUDE+ Profile keys: idle_power_frac (blank PROP_IDLE_POWER_FRAC for a profile with engine_power_kW, 0 without: the jets and the Fokker's
#CLAUDE+ rotary with its blip switch), prop_turbine_eta (blank PROP_TURBINE_ETA). Friction and pumping of a large aero engine at its rated rpm is
#CLAUDE+ about 8-10% of its rated power; a windmilling propeller's turbine efficiency about 0.6-0.8. Rough size for the Spitfire XVI at 70 m/s:
#CLAUDE+ 0.08 x 1490 kW / (0.7 x 70 m/s) = 2.4 kN, about half its drag there.
var PROP_IDLE_POWER_FRAC = 0.08;   #      friction and pumping power at the governed rpm, of the rated power
var PROP_TURBINE_ETA     = 0.7;    #      efficiency of a windmilling propeller as a turbine
var PROP_GOV_SPEED_FRAC  = 0.35;   #      of max_speed_mps: below this the propeller is on its fine stop and the windmilling drag falls away

var prop_idle_frac = func(self) {
    var f = self.perf["idle_power_frac"];
    if (f != nil) return f;
    return (self.perf["engine_power_kW"] != nil) ? PROP_IDLE_POWER_FRAC : 0.0;
};

#CLAUDE+ The windmilling drag at speed v with the throttle closed, N, positive.
var prop_idle_drag = func(self, v) {
    var f = prop_idle_frac(self);
    if (f <= 0.0) return 0.0;
    var pf = f * self.perf.engine_power_kW * 1000.0;
    var vg = PROP_GOV_SPEED_FRAC * self.perf.max_speed_mps;
    var et = self.perf["prop_turbine_eta"] or PROP_TURBINE_ETA;
    var d = pf / (et * math.max(v, vg));
    if (v < vg) d *= (v / vg) * (v / vg);
    return d;
};

#CLAUDE+ The thrust at throttle thr, speed v and density rho, N; negative at low throttle: the drag of the windmilling propeller.
var thrust_net = func(self, thr, v, rho) {
    var f = prop_idle_frac(self);
    var full = thrust_at(self, v, rho);
    if (f <= 0.0) return thr * full;
    var pr = thr * (1.0 + f) - f;                 # shaft power / P_max
    if (pr >= 0.0) return pr * full;
    return (pr / f) * prop_idle_drag(self, v);   # pr / f runs from 0 to -1 as the throttle closes
};

var thrust_now = func(self) { return thrust_net(self, self.throttle, self.speed * kts_to_mps, air_density(self.alt_ft * 0.3048)); };

#CLAUDE+ The throttle for a thrust T_req, N, the inverse of thrust_net, clamped to 0..1.
var throttle_for_thrust = func(self, T_req, v, rho) {
    var f = prop_idle_frac(self);
    var full = math.max(thrust_at(self, v, rho), 1.0);
    if (f <= 0.0) return math.clamp(T_req / full, 0.0, 1.0);
    if (T_req >= 0.0) return math.clamp((T_req / full + f) / (1.0 + f), 0.0, 1.0);
    var di = prop_idle_drag(self, v);
    if (di <= 0.0) return 0.0;
    var pr = math.max(T_req / di, -1.0) * f;
    return math.clamp((pr + f) / (1.0 + f), 0.0, 1.0);
};

########################## hold_speed ###########################
# Throttle to hold a true airspeed (m/s): feed-forward for drag and gravity along the path,
# plus proportional correction.
var hold_speed = func(self, v_tgt) {
#CLAUDE-    var v   = self.speed * kts_to_mps;
#CLAUDE-    var gam = (self.gamma_deg or 0.0) * D2R;
#CLAUDE-    var req = ((self.drag_N or 0.0) + weight_N * math.sin(gam)
#CLAUDE-               + self.perf.mass_kg * 0.5 * (v_tgt - v)) / thrust_available(self);
    #CLAUDE+ 0.18.1: in turbulence the airspeed, drag and path angle pass a first-order filter of THROTTLE_TAU_S, for the airspeed indicator, the pilot and the engine
    #CLAUDE+ with its governor, which do not follow a gust in a tick: in 0.33 turbulence the throttle had swung between 0 and 0.9 within a second.
    #CLAUDE+ The path angle is gamma_ctl_deg, its gust part already filtered.
    var now = self.time or 0.0;
    var v0  = self.speed * kts_to_mps;
    var d0  = self.drag_N or 0.0;
    var gm0 = (self["gamma_ctl_deg"] or self.gamma_deg or 0.0) * D2R;
    #CLAUDE+ Without turbulence the filter is bypassed, so the speed hold is exactly as before 0.18.1: its lag made the speed overshoot by 0.4 m/s
    var calm = ((self["turb_m"] or 0.0) <= 0.0 and TURB.gust == nil);
    if (calm or self["hold_f"] == nil or now - self.hold_f.t > 1.0) self.hold_f = { t: now, v: v0, d: d0, gm: gm0 };
    elsif (now > self.hold_f.t) {
        var k = 1.0 - math.exp(-(now - self.hold_f.t) / THROTTLE_TAU_S);
        self.hold_f.v += k * (v0 - self.hold_f.v);  self.hold_f.d += k * (d0 - self.hold_f.d);  self.hold_f.gm += k * (gm0 - self.hold_f.gm);
        self.hold_f.t = now;
    }
    var v = self.hold_f.v;
#CLAUDE-    var req = (self.hold_f.d + weight_N * math.sin(self.hold_f.gm)
#CLAUDE-               + self.perf.mass_kg * 0.5 * (v_tgt - v)) / thrust_available(self);
#CLAUDE-    self.throttle = math.clamp(req, 0.0, 1.0);
    var T_req = self.hold_f.d + weight_N * math.sin(self.hold_f.gm) + self.perf.mass_kg * 0.5 * (v_tgt - v);
    self.throttle = throttle_for_thrust(self, T_req, self.speed * kts_to_mps, air_density(self.alt_ft * 0.3048));   #CLAUDE~ 0.24.0: through the idle-drag map
};

########################## update_roll_target ###########################
# Heading error -> desired turn rate -> bank angle.
# With lift trimmed to W/cos(phi) (see update_pitch_target), turn rate = g*tan(phi)/V,
# so phi = atan(V * turn_rate / g).

var update_roll_target = func(self, dt) {
#CLAUDE-    var diff = self.tgt_heading - self.hdg;
    var diff = self.tgt_heading - (self.hdg - (self["yaw_off"] or 0.0));   #CLAUDE~ 0.27.1: the heading of the path, without the nose's yaw off it
    while (diff >  180.0) diff -= 360.0;
    while (diff < -180.0) diff += 360.0;

    var K_HDG         = 0.3;   # 1/s, heading-error gain
    var MAX_TURN_RATE = self.perf["max_turn_rate_dps"] or 3.0;   # deg/s (standard rate)   #CLAUDE~ 0.7.3: optional perf key, default unchanged
    if (self["turn_rate_max_dps"] != nil) MAX_TURN_RATE = self.turn_rate_max_dps;   #CLAUDE+ 0.15.0: set by a manoeuvre that turns harder, the curved approach

    var rate_cmd = diff * K_HDG;
    if (rate_cmd >  MAX_TURN_RATE) rate_cmd =  MAX_TURN_RATE;
    if (rate_cmd < -MAX_TURN_RATE) rate_cmd = -MAX_TURN_RATE;

#CLAUDE-    var v_h = math.sqrt(self.v_east*self.v_east + self.v_north*self.v_north);
    var v_h = air_vh(self);   #CLAUDE~ 0.12.0: horizontal airspeed for the bank for the turn rate; gamma_deg is now through the air
    var phi = math.atan2(v_h * rate_cmd * D2R, g) * R2D;
    #CLAUDE+ 0.27.1: with the nose yawed off the path, the side force pushes the aircraft sideways; the bank that cancels it, the wing down against it,
    #CLAUDE+ is added at once rather than waiting for the drift to show in the heading. side_N is along the right wing, so a push right banks left
    if (self["side_on"] and self["wind_att"] == nil) phi += -math.atan2((self["side_N"] or 0.0) / self.perf.mass_kg, g) * R2D;

    self.tgt_roll = math.clamp(phi, -self.perf.max_bank_angle, self.perf.max_bank_angle);
};


########################## steady_drag ###########################
# Drag in steady flight at speed v and 1 g (lift = weight * cos(path angle)). The climb limit
# must use this, not the measured drag: measured drag includes the induced drag of the load being
# flown RIGHT NOW (about 16 kN at 4 g against 11.8 kN of thrust for the Spitfire), so a high
# load collapses the allowed climb angle on the next tick, which lowers the load, which reopens
# the limit: a two-tick limit cycle in pitch.
var steady_drag = func(self, v) {
    var rho = air_density(self.alt_ft * 0.3048);
    var qS  = 0.5 * rho * v * v * self.perf.wing_area_m2;
    var CL  = weight_N * math.cos((self.gamma_deg or 0.0) * D2R) / math.max(qS, 1.0);
    return qS * (cd0_now(self) + K_IND * CL * CL);   #CLAUDE~ 0.6.0: was C_D0
};

########################## best_climb_speed ###########################
# Speed that maximises the climb power (T - D) * v for level-ish flight at the current altitude,
# searched on a 24-step grid with a parabolic refinement of the best point.
#CLAUDE+ 0.4.0: mode selects the score maximised over speed:
#CLAUDE+   "rate"    (T - D) * v   best rate of climb, Vy
#CLAUDE+   "angle"   (T - D)       best angle of climb, Vx (the rate score without its final * v)
#CLAUDE+   "economy" (T - D) / T   least mechanical work per unit height (work = W * T / (T - D))
var best_climb_speed = func(self, mode = "rate") {
    var vs1  = v_stall_1g(self);
    var rho  = air_density(self.alt_ft * 0.3048);
    var S    = self.perf.wing_area_m2;
    var v_lo = 1.15 * vs1;
    var v_hi = 1.1 * self.perf.max_speed_mps;
    var n    = 24;
    var h    = (v_hi - v_lo) / n;
    var r    = [];
    var best = 0;
    for (var i = 0; i <= n; i += 1) {
        var v    = v_lo + h * i;
        var qS   = 0.5 * rho * v * v * S;
        var CL   = weight_N / qS;
        var rate = -1.0e9;
        if (CL <= 0.9 * CL_MAX) {
            var T  = thrust_at(self, v, rho);
            var ex = T - qS * (C_D0 + K_IND * CL * CL);
            if (mode == "angle")        rate = ex;
            else if (mode == "economy") rate = ex / math.max(T, 1.0);
            else                        rate = ex * v;
        }
        append(r, rate);
        if (rate > r[best]) best = i;
    }
    var v_best = v_lo + h * best;
    if (best > 0 and best < n and r[best - 1] > -1.0e8) {
        var den = r[best - 1] - 2.0 * r[best] + r[best + 1];
        if (den < 0.0) v_best += 0.5 * h * (r[best - 1] - r[best + 1]) / den;
    }
    return v_best;
};

########################## climb_speed ###########################
# Reference climb speed in metres per sec, recomputed only when the altitude has changed by 500 ft, never below
# 1.2 x the 1 g stall speed.
#CLAUDE~ 0.4.0: mode argument; one cache entry per mode (c[mode] = {alt_ft, v}); c["v"] is the last speed returned (read by monitorValues)
var climb_speed = func(self, mode = "rate") {
    var vs1 = v_stall_1g(self);
    var c = self.climb_cache;
    if (c == nil) c = {};
    var e = c[mode];
    if (e == nil or math.abs(self.alt_ft - e.alt_ft) > 500.0) {
        e = { alt_ft: self.alt_ft, v: best_climb_speed(self, mode) };
        c[mode] = e;
    }
    c["v"] = math.max(e.v, 1.2 * vs1);
    self.climb_cache = c;
    return c["v"];
};

#CLAUDE+ 0.8.1.3 ########################## perf_check ###########################
#CLAUDE+ Console check of a profile's thrust: fSim.perf_check() or fSim.perf_check({ static_N: 12000, p: 0.82, power_kW: 1280, eta: 0.8 }).
#CLAUDE+ The model takes max_thrust_N as the thrust at max_speed_mps, where thrust = drag, and derives C_D0 from it; thrust_at raises it by
#CLAUDE+ (vmax / v)^p down to 0.4 x vmax, so the model's static thrust is max_thrust_N x 2.5^p. Each line is worked at sea level, clean, 1 g:
#CLAUDE+   as loaded   the profile's max_thrust_N and thrust_speed_exp
#CLAUDE+   static      max_thrust_N = static_N / 2.5^p, for a published static thrust; p from opts, else the profile, else 0.82
#CLAUDE+   power       max_thrust_N = eta x power_kW x 1000 / max_speed_mps, a propeller of efficiency eta at top speed; eta default 0.8
#CLAUDE+   matched     the max_thrust_N that gives the published climb_rate, with p from opts, else the profile's
#CLAUDE+ C_D0 outside PERF_CD0_LO to PERF_CD0_HI is flagged: it usually means max_speed_mps is not a sea-level speed or the thrust is wrong.
#CLAUDE+ Prints only; the profile is not changed. Returns a hash of the lines.
var PERF_CD0_LO    = 0.018;   #      lowest plausible zero-lift drag coefficient for a WW2 piston aircraft
var PERF_CD0_HI    = 0.040;   #      highest, fixed gear included
var PERF_P_DEFAULT = 0.82;    #      thrust_speed_exp used for a static thrust when neither opts nor the profile give one
var PERF_ETA       = 0.8;     #      propeller efficiency at top speed for an engine power
var perf_eval = func(mt, p) {
    var pp   = perf_profile;
    var S    = pp.wing_area_m2;
    var vmax = pp.max_speed_mps;
    var CLv  = 2.0 * weight_N / (rho0 * vmax * vmax * S);
    var cd0  = 2.0 * mt / (rho0 * vmax * vmax * S) - K_IND * CLv * CLv;
    var Tv   = func(v) { return (p > 0.0) ? mt * math.pow(vmax / math.max(v, 0.4 * vmax), p) : mt; };
    var vs   = math.sqrt(2.0 * weight_N / (rho0 * S * CL_MAX));
    var rc   = -1.0e9;  var vy = 0.0;
    for (var v = 1.15 * vs; v < 1.1 * vmax; v += 0.5) {
        var qS = 0.5 * rho0 * v * v * S;
        var CL = weight_N / qS;
        if (CL > 0.9 * CL_MAX) continue;
        var r = (Tv(v) - qS * (cd0 + K_IND * CL * CL)) * v / weight_N;
        if (r > rc) { rc = r;  vy = v; }
    }
    var st = Tv(0.0);
    return { max_thrust_N: mt, p: p, static_N: st, tw: st / weight_N, cd0: cd0, climb_fpm: rc * 196.85, vy: vy };
};
var perf_line = func(label, r) {
    var flag = (r.cd0 < PERF_CD0_LO or r.cd0 > PERF_CD0_HI) ? "   <- C_D0 implausible" : "";
    print(sprintf("  %-10s max_thrust_N %6.0f  p %.2f  static %5.1f kN  T/W %.2f  C_D0 %.4f  best climb %5.0f ft/min at Vy %5.1f m/s%s",
                  label, r.max_thrust_N, r.p, r.static_N / 1000.0, r.tw, r.cd0, r.climb_fpm, r.vy, flag));
};
var perf_check = func(opts = nil) {
    if (opts == nil) opts = {};
    var pp  = perf_profile;
    var p0  = pp["thrust_speed_exp"] or 0.0;
    var pub = pp["climb_rate"];
    var out = {};
    print(sprintf("perf_check %s: mass %.0f kg, wing %.2f m2, max_speed_mps %.1f, published climb %s ft/min",
                  modelName, pp.mass_kg, pp.wing_area_m2, pp.max_speed_mps, (pub == nil) ? "-" : sprintf("%.0f", pub)));
    perf_derived_line();   #CLAUDE+ 0.8.3: where max_speed_mps and max_thrust_N came from
    out["loaded"] = perf_eval(pp.max_thrust_N, p0);
    perf_line("as loaded", out["loaded"]);
    var p  = opts["p"];                                          # static and power lines: opts, else the profile, else PERF_P_DEFAULT
    var pm = (p != nil) ? p : p0;                                # matched line: opts, else the profile as loaded
    if (p == nil) p = (p0 > 0.0) ? p0 : PERF_P_DEFAULT;
    if (opts["static_N"] != nil) {
        out["static"] = perf_eval(opts["static_N"] / math.pow(1.0 / 0.4, p), p);
        perf_line("static", out["static"]);
    }
    if (opts["power_kW"] != nil) {
        var eta = opts["eta"] or PERF_ETA;
        out["power"] = perf_eval(eta * opts["power_kW"] * 1000.0 / pp.max_speed_mps, p);
        perf_line("power", out["power"]);
    }
    if (pub != nil) {
        var lo = 100.0;  var hi = 4.0 * pp.max_thrust_N;
        for (var i = 0; i < 50; i += 1) {
            var mid = 0.5 * (lo + hi);
            if (perf_eval(mid, pm).climb_fpm < pub) lo = mid; else hi = mid;
        }
        out["matched"] = perf_eval(0.5 * (lo + hi), pm);
        perf_line("matched", out["matched"]);
    }
    return out;
};

########################## climb control parameters ###########################

var CLIMB_K_SPEED = 0.5;     # 1/s   speed error -> desired acceleration
var CLIMB_A_MAX   = 1.5;     # m/s^2 limit on that acceleration
var CLIMB_K_GAMMA = 0.8;     # 1/s   path-angle error -> path curvature rate
var CLIMB_TAU     = 0.3;     # s     time constant of the low-pass filter on the commanded path angle
var PITCH_GUST_TAU_S = 0.5;  # s     #CLAUDE+ 0.18.1: the gust part of the path angle the controllers see passes a filter of this time constant
#CLAUDE- var RPM_TAU_S        = 1.0;  # s     #CLAUDE+ 0.18.2: lag of the engine rpm node behind its target
var RPM_TAU_S        = 3.0;  # s     #CLAUDE~ 0.18.4: 3 s, was 1: smooths the speed hold's throttle swings, about 0.2 to 0.4 over 3 s in cruise
#CLAUDE+ 0.18.3: the rpm node of a constant-speed propeller. The governor changes the blade pitch to hold the rpm the pilot sets with the pitch lever, so
#CLAUDE+ in flight the rpm hardly moves with the throttle, which sets the boost: a Merlin cruised at about 2,650 of its 3,000 rpm and took off at 3,000.
#CLAUDE+ Till 0.18.2 the node was throttle times max_rpm, so it followed every movement of the speed hold, 960 rpm at a cruise throttle of 0.32.
#CLAUDE+ On the ground at idle the governor cannot hold the rpm: it falls to RPM_IDLE_FRAC, and rises with the throttle to the governed rpm.
#CLAUDE- var RPM_CRUISE_FRAC  = 0.88;         # of max_rpm in flight below RPM_FULL_THR: 2,640 of a Merlin's 3,000
#CLAUDE- var RPM_FULL_THR     = 0.9;          # throttle from which the pilot has the pitch lever fully forward: max_rpm, as for take-off and full power
var RPM_IDLE_FRAC    = 0.2;          # of max_rpm at idle
#CLAUDE~ 0.18.4: Rob's choice: the governor of 0.18.3 is realistic, but in the sim the propeller is one of the few cues to what the controls are doing.
#CLAUDE+ The rpm now runs from RPM_IDLE_FRAC of max_rpm at idle to max_rpm at full throttle, in flight and on the ground, and RPM_TAU_S smooths it.
var engine_rpm_target = func(self, max_rpm) {
    if (max_rpm <= 0.0) return 0.0;
    var thr = math.clamp(self.throttle or 0.0, 0.0, 1.0);
    if (self.perf["fixed_pitch_prop"]) return thr * max_rpm;
#CLAUDE-    var gov = max_rpm * ((thr >= RPM_FULL_THR) ? 1.0 : RPM_CRUISE_FRAC);
#CLAUDE-    if (self["on_ground"]) return max_rpm * RPM_IDLE_FRAC + (gov - max_rpm * RPM_IDLE_FRAC) * math.clamp(thr / 0.3, 0.0, 1.0);
#CLAUDE-    return gov;
    return max_rpm * (RPM_IDLE_FRAC + (1.0 - RPM_IDLE_FRAC) * thr);
};
var THROTTLE_TAU_S   = 0.5;  # s     #CLAUDE+ 0.18.1: the speed hold's airspeed, drag and path angle pass a filter of this time constant
var CLIMB_DN_RISE = 0.2;     # g     a climb steepens at most at the rate that adds this load: d(gamma)/dt <= CLIMB_DN_RISE x g / v   #CLAUDE+ 0.8.1.2

# Filter state. This is anything a function remembers between ticks. 
# In update_pitch_target, for example, gamma_cmd_f holds the smoothed climb angle. 
# Any filter state remembered carries a timestamp or is reset when its mode starts.

########################## update_pitch_target ###########################
# Needs:
#   command_path, v_stall_1g, thrust_available, thrust_at, air_density, K_IND, C_D0, CL_MAX, weight_N, g, D2R
#
# The method for setting pitch has three steps; pitch itself is not capped (acrobatics need +/-180), the angle
# of attack is:
#   1. altitude error -> wanted path angle (as before)
#   2. a climb is limited to the path angle the excess thrust can sustain while the speed is held
#      near the best-climb speed:  sin(gamma_max) = (T - D)/W - a_des/g,  a_des = K (v_ref - v)
#      (when slow, a_des > 0 and the climb flattens; when fast, speed may be traded for height)
#   3. fly the path angle: path curvature -> load factor -> angle of attack -> pitch target
#      (command_path), which clamps alpha to 0.9 x the stall angle and the load factor to the
#      structural and stall limits, using the MEASURED path angle.
#
#CLAUDE+ 0.4.0: v_ref (m/s) is the speed the climb limit in step 2 tries to hold. Default 1.2 x the 1 g stall speed, which makes this
#CLAUDE+ function altitude capture plus protection. update_climb_target passes the schedule speed instead.
# vs is vertical speed in m/s, v_h is horizontal speed in m/s, speed is total speed in m/s.

var update_pitch_target = func(self, dt, v_ref = nil) {
#CLAUDE-    var v_h   = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
    var v_h = air_vh(self);   #CLAUDE~ 0.12.0: horizontal airspeed for the path angle and speed; gamma_deg is now through the air
    var speed = math.sqrt(v_h * v_h + self.v_up * self.v_up);
    var vs1   = v_stall_1g(self);
    var v     = math.max(speed, 0.5 * vs1);       # floor scales with the aircraft, not a fixed 20 m/s
    if (v_ref == nil) v_ref = 1.2 * vs1;              #CLAUDE+ 0.4.0

    # 1. path angle wanted for the altitude error
    var alt_err_m = (self.tgt_altitude_ft - self.alt_ft) / 3.28084;
    var vs_cmd = math.clamp(alt_err_m * 0.1,
                            -self.perf.descent_rate * 0.00508,
                             self.perf.climb_rate   * 0.00508);
    var gamma_cmd = math.atan2(vs_cmd, math.max(v_h, 1.0));

    # 2. climb (or level) no steeper than the thrust can sustain at the speed we want to hold
    if (gamma_cmd >= 0.0) {
        #CLAUDE- var v_ref  = climb_speed(self);
        var excess = (thrust_available(self) - steady_drag(self, v)) / weight_N; # excess force - dimensionless
        var a_des  = math.clamp(CLIMB_K_SPEED * (v_ref - v), -CLIMB_A_MAX, CLIMB_A_MAX); # calculate the desired acceleration from the speed error
        var s      = math.clamp(excess - a_des / g, -0.95, 0.95);
        gamma_cmd  = math.min(gamma_cmd, math.atan2(s, math.sqrt(1.0 - s * s)));
    }

    # Low-pass the COMMANDED path angle (outside the feedback loop, so it adds no lag to the
    # control itself). The coefficient follows the time step, so the smoothing is the same
    # whether the physics ticks at 6 Hz or 20 Hz. Restart the filter after a gap, e.g. when a
    # manoeuvre has been running instead of this law.
    var now = self.time or 0.0;
    if (self.gamma_cmd_f == nil or now - (self.gamma_cmd_t or 0.0) > 1.0) {
#CLAUDE-        self.gamma_cmd_f = gamma_cmd;
        #CLAUDE~ 0.8.2.1: restart from the path flown, not from the command: at the start of the landing line-up the command jumped to a 4.8 deg descent
        #CLAUDE+ and the push was 0.33 g. The filter and the rate limits below then take it to the command.
        self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;
    } else {
        var kf = 1.0 - math.exp(-dt / CLIMB_TAU);
        #CLAUDE~ 0.8.1.2: was self.gamma_cmd_f += kf * (gamma_cmd - self.gamma_cmd_f). While the speed is below v_ref the climb limit of step 2
        #CLAUDE+ holds the climb back; when the speed arrives it opens within a few seconds and the climb steepened from 3.5 to 9.6 deg at 1.37 g.
        #CLAUDE+ A steepening climb is now limited to the rate that adds CLIMB_DN_RISE g at the present speed, about 1.2 deg/s at 94 m/s.
        #CLAUDE+ Only above level: a recovery from a descent towards level is not slowed, so an altitude capture from below is not delayed.
        var step = kf * (gamma_cmd - self.gamma_cmd_f);
#CLAUDE-        if (step > 0.0 and self.gamma_cmd_f >= 0.0) step = math.min(step, CLIMB_DN_RISE * g / math.max(v, 1.0) * dt);
        #CLAUDE+ 0.8.2.1: a steepening descent is limited the same way, a push of CLIMB_DN_RISE g; a recovery from a climb towards level is not
#CLAUDE-        if (step < 0.0 and self.gamma_cmd_f <= 0.0) step = math.max(step, -CLIMB_DN_RISE * g / math.max(v, 1.0) * dt);
        #CLAUDE~ 0.10.1: the limits tested the sign of gamma_cmd_f before the step. In level flight it rests a fraction below 0, about -1e-6 rad, so the first
        #CLAUDE+ tick of a climb skipped the limit and the filter jumped from 0 to 6 deg: 1.82 g for the Spitfire, 4.26 g for the F-15, at every climb start;
        #CLAUDE+ a go-around from a descent jumped the same way. Now the part of the step that passes level is limited: the recovery to level stays free,
        #CLAUDE+ and the climb or descent beyond it grows at the CLIMB_DN_RISE rate. Found by the test harness.
        var rise = CLIMB_DN_RISE * g / math.max(v, 1.0) * dt;
        if (step > 0.0 and self.gamma_cmd_f + step > 0.0) step = math.min(step, math.max(-self.gamma_cmd_f, 0.0) + rise);
        if (step < 0.0 and self.gamma_cmd_f + step < 0.0) step = math.max(step, math.min(-self.gamma_cmd_f, 0.0) - rise);
        self.gamma_cmd_f += step;
    }
    self.gamma_cmd_t = now;
    gamma_cmd = self.gamma_cmd_f;


    # 3. fly the path angle with the angle of attack limited (command_path sets tgt_pitch)

    # No pitch-rate lead term here: it is meant for a steadily rotating path (loops), and at a
    # step in the altitude demand it adds a spurious +1 g kick.
    var gdot = math.clamp(CLIMB_K_GAMMA * (gamma_cmd - (self["gamma_ctl_deg"] or self.gamma_deg or 0.0) * D2R), -0.5, 0.5); # gdot is change in gamma per second, limited to 0.5 rad/s   #CLAUDE~ 0.18.1: gamma_ctl_deg
    command_path(self, v, gdot, 0, dt, 0);
};


#CLAUDE+ 0.27.0: the rudder's side force, for wind-axes manoeuvres that set wind_att.beta; perf keys side_cy_rad, beta_max_deg and max_yaw_rate_aero
#CLAUDE+ override these defaults. CY per radian of sideslip is referred to the wing area, as CL is
var SIDE_CY_RAD       = 0.5;    #       side force coefficient per radian of sideslip, an estimate for a conventional fuselage and fin
var SIDE_BETA_MAX_DEG = 10.0;   # deg   the most sideslip a manoeuvre may ask for
var SIDE_YAW_RATE_DPS = 30.0;   # deg/s the rate the nose is yawed to it
var SIDE_K_IND        = 0.4;    #       drag of the side force, SIDE_K_IND x CY^2: a body of aspect ratio about 1

#CLAUDE+ 0.20.0 ########################## wind-axes attitude ###########################
#CLAUDE+ The Euler attitude, with the heading slaved to the track through the air, makes the angle of attack from pitch alone: alpha is about
#CLAUDE+ (pitch - path angle) x cos(roll). At knife edge cos(roll) is 0 and no pitch gives any lift; command_load floors |cos| at 0.25 and its offset
#CLAUDE+ changes sign through 90 deg, so a barrel roll lost its load there (the Spitfire fell from 2 g to -0.3 g at 90 deg of roll and pulled 6 g after).
#CLAUDE+ In a real aircraft the nose is then yawed off the track towards the lift. Wind-axes mode builds the attitude the way a point-mass model is
#CLAUDE+ usually flown: the manoeuvre sets self.wind_att = { mu, alpha } (deg), the lift's roll about the velocity and the angle of attack; mu and alpha
#CLAUDE+ follow them at the aerobatic roll and pitch rates, as wa_mu and wa_alpha, and the nose is put alpha above the velocity towards the lift:
#CLAUDE+   f = cos(alpha) v + sin(alpha) l,  body-up = -sin(alpha) v + cos(alpha) l,  l = cos(mu) up + sin(mu) right  (up and right across v)
#CLAUDE+ from which the heading, pitch and roll. The physics then finds this alpha and lift direction itself. The heading is not slaved to the track
#CLAUDE+ while the mode is on. Clearing wind_att returns to the Euler mode with the attitude where it is.
var wind_axes_attitude = func(self, dt) {
    var wa = self.wind_att;
    var va = [self.v_east - (self["wind_e"] or 0.0), self.v_north - (self["wind_n"] or 0.0), self.v_up];
    var vl = math.sqrt(va[0] * va[0] + va[1] * va[1] + va[2] * va[2]);
    if (vl < 1.0) return;
    var v = [va[0] / vl, va[1] / vl, va[2] / vl];
    var pr = self.perf["max_pitch_rate_aero"] or 30.0;
    var rr = self.perf["max_roll_rate_aero"] or 90.0;
    if (self["wa_mu"] == nil) { self.wa_mu = self.roll;  self.wa_alpha = self.alpha_deg or 0.0; }
#CLAUDE-    self.wa_alpha += math.clamp(wa.alpha - self.wa_alpha, -pr * dt, pr * dt);
    #CLAUDE+ 0.32.0: plus the angle of attack the old weight needed, after a change of mass in flight, dying away over MASS_TRIM_TAU_S (set_payload)
    var a_want = wa.alpha;
    if ((self["mass_dalpha_deg"] or 0.0) != 0.0) {
        a_want += self.mass_dalpha_deg;
        self.mass_dalpha_deg *= math.exp(-dt / MASS_TRIM_TAU_S);
        if (math.abs(self.mass_dalpha_deg) < 0.01) self.mass_dalpha_deg = 0.0;
    }
    self.wa_alpha += math.clamp(a_want - self.wa_alpha, -pr * dt, pr * dt);   #CLAUDE~ 0.32.0: a_want, was wa.alpha
    var al = self.wa_alpha * D2R;
    #CLAUDE+ up and right across the velocity; near the vertical, right from the heading
    var up = [-v[2] * v[0], -v[2] * v[1], 1.0 - v[2] * v[2]];
    var ul = math.sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    var l = nil;
    #CLAUDE+ 0.26.0: wa.ldir, a lift direction in [e, n, u], instead of mu: the lift is turned about the velocity towards it at the roll rate, from
    #CLAUDE+ where it is, wa_l, with no reference to the vertical, so the mode works climbing or diving vertically, where mu is not defined. wa_mu is
    #CLAUDE+ kept up to date while it can be, so a manoeuvre can go back to mu.
    if (wa["ldir"] != nil) {
        var cur = self["wa_l"];
        if (cur == nil and ul >= 0.05) {
            var u1 = v3scale(up, 1.0 / ul);  var r1 = v3cross(v, u1);
            cur = v3add(v3scale(u1, math.cos(self.wa_mu * D2R)), v3scale(r1, math.sin(self.wa_mu * D2R)));
        }
        if (cur == nil) cur = wa.ldir;
        cur = v3unit(v3sub(cur, v3scale(v, v3dot(cur, v))));
        var want = v3unit(v3sub(wa.ldir, v3scale(v, v3dot(wa.ldir, v))));
        if (v3len(cur) < 0.5) cur = want;
        if (v3len(want) > 0.5) {
            var ang = math.atan2(v3dot(v3cross(cur, want), v), v3dot(cur, want));   # about the velocity, from cur to want
            var da = math.clamp(ang, -rr * D2R * dt, rr * D2R * dt);
            var side = v3cross(v, cur);
            cur = v3unit(v3add(v3scale(cur, math.cos(da)), v3scale(side, math.sin(da))));
        }
        self.wa_l = cur;
        l = cur;
        if (ul >= 0.05) {
            var u2 = v3scale(up, 1.0 / ul);  var r2 = v3cross(v, u2);
            self.wa_mu = math.atan2(v3dot(l, r2), v3dot(l, u2)) * R2D;
        }
    } else {
        self.wa_l = nil;
        var dmu = math.clamp(wrap180(wa.mu - self.wa_mu), -rr * dt, rr * dt);
        self.wa_mu = wrap180(self.wa_mu + dmu);
        var mu = self.wa_mu * D2R;
        if (ul < 0.05) return;
        up = [up[0] / ul, up[1] / ul, up[2] / ul];
        var rt = [v[1] * up[2] - v[2] * up[1], v[2] * up[0] - v[0] * up[2], v[0] * up[1] - v[1] * up[0]];
        l = [math.cos(mu) * up[0] + math.sin(mu) * rt[0], math.cos(mu) * up[1] + math.sin(mu) * rt[1], math.cos(mu) * up[2] + math.sin(mu) * rt[2]];
    }
    var f = [math.cos(al) * v[0] + math.sin(al) * l[0], math.cos(al) * v[1] + math.sin(al) * l[1], math.cos(al) * v[2] + math.sin(al) * l[2]];
    var b = [-math.sin(al) * v[0] + math.cos(al) * l[0], -math.sin(al) * v[1] + math.cos(al) * l[1], -math.sin(al) * v[2] + math.cos(al) * l[2]];
    #CLAUDE+ 0.27.0: sideslip by rudder, wind_att.beta (deg): the nose is yawed about the body's top by wa_sigma towards the right wing, f x b, which
    #CLAUDE+ follows wind_att.beta at max_yaw_rate_aero; the physics then finds the sideslip and makes the side force (SIDE_ in update_force_physics).
    #CLAUDE+ With no beta wanted the nose comes back onto the velocity at the same rate. Positive is nose right, which pushes the aircraft right
    var sgt = (wa["beta"] != nil) ? wa.beta : 0.0;
    var yrr = self.perf["max_yaw_rate_aero"] or SIDE_YAW_RATE_DPS;
    self.wa_sigma = (self["wa_sigma"] or 0.0) + math.clamp(sgt - (self["wa_sigma"] or 0.0), -yrr * dt, yrr * dt);
    self.side_on = (math.abs(self.wa_sigma) > 0.01 or wa["beta"] != nil);
    if (math.abs(self.wa_sigma) > 1e-4) {
        var sg_ = self.wa_sigma * D2R;
        var rw = v3cross(f, b);
        f = v3add(v3scale(f, math.cos(sg_)), v3scale(rw, math.sin(sg_)));
    }
    var th = math.asin(math.clamp(f[2], -1.0, 1.0));
    var ps = math.atan2(f[0], f[1]);
    var u0 = [-math.sin(th) * math.sin(ps), -math.sin(th) * math.cos(ps), math.cos(th)];
    var r0 = [math.cos(ps), -math.sin(ps), 0.0];
    var ph = math.atan2(b[0] * r0[0] + b[1] * r0[1] + b[2] * r0[2], b[0] * u0[0] + b[1] * u0[1] + b[2] * u0[2]);
    var p_old = self.pitch;  var r_old = self.roll;  var h_old = self.hdg;
    self.pitch = th * R2D;  self.roll = ph * R2D;  self.hdg = wrap360(ps * R2D);
    self.tgt_pitch = self.pitch;  self.tgt_roll = self.roll;
    if (dt > 0.0) {
        self.dPitch = wrap180(self.pitch - p_old) / dt;  self.dRoll = wrap180(self.roll - r_old) / dt;  self.dHdg = wrap180(self.hdg - h_old) / dt;
    }
};

########################## update_orientation ###########################
# Wrap-aware, rate-limited approach to tgt_pitch / tgt_roll over the full +/-180 range.

var update_orientation = func(self, dt) {
    #CLAUDE+ 0.20.0: in wind-axes mode the manoeuvre sets the lift's roll about the velocity, mu, and the angle of attack; the Euler attitude is built
    #CLAUDE+ from them and the velocity through the air, so the nose can be off the track, as at knife edge in a barrel roll (wind_axes_attitude).
    if (self["wind_att"] != nil and !self["on_ground"]) {
        if (self.wind_att["euler"] != nil) {                           #CLAUDE+ 0.26.1: an attitude set directly, the hammerhead's pivot
            var ea = self.wind_att.euler;
            self.side_on = 0;  self.wa_sigma = 0.0;                    #CLAUDE+ 0.27.0
            var p_o = self.pitch;  var r_o = self.roll;  var h_o = self.hdg;
            self.pitch = ea[0];  self.roll = ea[1];  self.hdg = ea[2];
            self.tgt_pitch = self.pitch;  self.tgt_roll = self.roll;
            if (dt > 0.0) { self.dPitch = wrap180(self.pitch - p_o) / dt;  self.dRoll = wrap180(self.roll - r_o) / dt;  self.dHdg = wrap180(self.hdg - h_o) / dt; }
            return;
        }
        wind_axes_attitude(self, dt);
        return;
    }
#CLAUDE-    self.side_on = 0;  self.wa_sigma = 0.0;                            #CLAUDE+ 0.27.0: side force only in wind-axes mode
    self.wa_sigma = 0.0;                                              #CLAUDE~ 0.27.1: in fSim's own mode the side force while the nose is yawed
    self.side_on = (!self["on_ground"] and math.abs(self["yaw_off"] or 0.0) > 0.01);
    if (self["on_ground"]) {                          #CLAUDE+ 0.8.0: on the ground the wings stay level and the nose does not go below the ground attitude, pitch 0
#CLAUDE-        self.tgt_roll  = 0.0;
#CLAUDE-        self.tgt_pitch = math.max(self.tgt_pitch, 0.0);
        #CLAUDE~ 0.14.1: the ground attitude is the deck's on a moving carrier deck, 0 on land
        self.tgt_roll  = self["deck_roll"] or 0.0;
#CLAUDE-        self.tgt_pitch = math.max(self.tgt_pitch, self["deck_pitch"] or 0.0);
#CLAUDE-        self.tgt_pitch = math.max(self.tgt_pitch, (self["deck_pitch"] or 0.0) + ground_pitch_now(self));   #CLAUDE~ 0.27.4: plus a tailwheel aircraft's resting attitude
        #CLAUDE~ 0.28.2: the ground attitude is the target on the ground, not only the least, except in a take-off, whose rotation pitches up from
        #CLAUDE~ it; as a least, a taildragger dropped onto a deck at 15 deg stayed there, 3.6 deg above its 12 deg
        var gpa = (self["deck_pitch"] or 0.0) + ground_pitch_now(self);
        var mto = self["manoeuvre"];
        if (mto != nil and mto["name"] == "takeoff") self.tgt_pitch = math.max(self.tgt_pitch, gpa);
        else self.tgt_pitch = gpa;
    }
    if (self.aerobatic) {
        var pr = (!contains(self.perf, "max_pitch_rate_aero")) ? 30.0 : self.perf.max_pitch_rate_aero;
        var rr = (!contains(self.perf, "max_roll_rate_aero")) ? 90.0 : self.perf.max_roll_rate_aero;

    }
    else {
        var pr = self.perf.max_pitch_rate;
        var rr = self.perf.max_roll_rate;
    }

    var dp = math.clamp(wrap180(self.tgt_pitch - self.pitch), -pr * dt, pr * dt);
    self.pitch = wrap180(self.pitch + dp);
    self.dPitch = (dt > 0.0) ? dp / dt : 0.0;

    var dr = math.clamp(wrap180(self.tgt_roll - self.roll), -rr * dt, rr * dt);
    self.roll = wrap180(self.roll + dr);
    self.dRoll = (dt > 0.0) ? dr / dt : 0.0;
};




########################### update_force_physics ###########################
#
#CLAUDE+ 0.12.0 ########################## steady wind ###########################
#CLAUDE+ fSim's own wind field. Rob's choice: fSim sets a consistent environment and computes its own wind from it, the same run to run, rather than
#CLAUDE+ following FlightGear's wind at each moment and place.
#CLAUDE~ 0.12.4: the mean wind is FlightGear's own profile, read once by wind_from_fg, so the fSim aircraft, the FG main aircraft and the FG AI aircraft
#CLAUDE+ fly in the same wind. fSim adds its own detail on top: turbulence, the carrier's air wake and the sea come in later versions. WIND.mode says
#CLAUDE+ what the wind is:
#CLAUDE+   "uniform"  one wind at every height: FlightGear's --wind override, fSim's /fsim/wind, or set_wind(from_deg, kt)
#CLAUDE+   "layers"   FlightGear's boundary and aloft layers, /environment/config/boundary and aloft, interpolated as FlightGear does
#CLAUDE+   "log"      the MIL-F-8785C log profile for terminal flight, from set_wind(from_deg, kt, src, ref_ft): kt at ref_ft, weaker below as
#CLAUDE+              ln(h / z0) / ln(ref / z0), constant above WIND_TOP_FT. fSim's own, for tests; FlightGear has no such profile.
#CLAUDE+ Before 0.12.4 the log profile was used for FlightGear's wind too, so near the ground fSim's wind and FlightGear's differed.
var WIND_Z0_FT       = 0.15;     # ft   surface roughness length of the profile, MIL-F-8785C terminal flight
var WIND_TOP_FT      = 1000.0;   # ft   top of the shear profile; the wind is constant above
var WIND_MIN_H_FT    = 3.0;      # ft   lowest height the profile is evaluated at, about wing height on the ground
var WIND_TERRAIN_S   = 2.0;      # s    interval between terrain samples for the profile height when no runway or deck is under the aircraft
#CLAUDE~ 0.12.4: HDG_SLEW_DPS 20, was 10: in a 15 kt crosswind the Fokker needs about 18 deg of crab after lift-off and drifted 5.6 deg off the runway
#CLAUDE+ track while turning to it at 10 deg/s
var HDG_SLEW_DPS     = 20.0;     # deg/s  heading change rate after lift-off and touchdown, between the crabbed heading and the ground track
var TAKEOFF_DECRAB_DPS = 3.0;     #CLAUDE+ 0.27.1: deg/s  after lift-off the nose yaws from the runway into the crab at this
var HDG_SLEW_S       = 3.0;      # s    time after lift-off or touchdown during which that rate applies
var WIND_FG_TRANSITION_FT = 500.0;   # ft   FlightGear's default boundary-transition-ft, used when /environment/config/boundary-transition-ft is unset
var WIND = { mode: "uniform", from_deg: 0.0, wref_mps: 0.0, ref_ft: WIND_TOP_FT, boundary: [], aloft: [], transition_ft: WIND_FG_TRANSITION_FT,
             src: "calm", auto: 0 };   #CLAUDE~ 0.12.4: mode, boundary, aloft and transition_ft added; ref_ft now only for the log profile

#CLAUDE+ Writes the wind as used to /fsim/wind/active and prints it with the wind at a few heights above sea level.
var wind_report = func {
    setprop("/fsim/wind/active/mode", WIND.mode);  setprop("/fsim/wind/active/source", WIND.src);
    setprop("/fsim/wind/active/from-deg", WIND.from_deg);  setprop("/fsim/wind/active/speed-kt", WIND.wref_mps / kts_to_mps);
    var t = "";
    foreach (var h; [20.0, 500.0, 1000.0, 3000.0, 6000.0]) {
        var w = wind_at_height(h);
        var kt = math.sqrt(w.e * w.e + w.n * w.n) / kts_to_mps;
        t ~= sprintf("%s%.0f ft %03.0f/%.1f", (t == "") ? "" : ", ", h, (kt > 0.0) ? wrap360(math.atan2(-w.e, -w.n) * R2D) : 0.0, kt);
    }
    print(sprintf("fSim wind: %s, %s; over the sea: %s kt", WIND.mode, WIND.src, t));
    var tt = "";   #CLAUDE+ 0.13.0: the turbulence magnitude at the same heights
    foreach (var h; [20.0, 500.0, 1000.0, 3000.0, 6000.0]) tt ~= sprintf("%s%.0f ft %.2f", (tt == "") ? "" : ", ", h, turb_magnitude(h, h));
    print("fSim turbulence magnitude over the sea: " ~ tt);
};

#CLAUDE+ Sets the wind: from_deg, the direction it blows from, true; kt, its speed. Returns the WIND hash.
#CLAUDE~ 0.12.4: without ref_ft the wind is the same at every height, as FlightGear's --wind gives it; with ref_ft, kt is the wind at ref_ft above the
#CLAUDE+ ground and the log profile shapes it, fSim's own profile for tests
var set_wind = func(from_deg, kt, src = "set_wind", ref_ft = nil) {
    WIND.from_deg = wrap360(from_deg);  WIND.wref_mps = math.max(kt, 0.0) * kts_to_mps;  WIND.src = src;  WIND.auto = 0;
    WIND.mode = (ref_ft == nil) ? "uniform" : "log";
    WIND.ref_ft = math.clamp(ref_ft or WIND_TOP_FT, 20.0, WIND_TOP_FT);
    wind_report();
    return WIND;
};

#CLAUDE+ 0.12.4: reads one of FlightGear's layer tables, as LayerTable::read does: an entry counts if it has elevation-ft and it is above 0.1 ft or the
#CLAUDE+ first; a value an entry leaves out is the one from the entry before, or from first_from for the first entry; sorted by height, and of two
#CLAUDE+ entries less than 1 ft apart the second is dropped. Returns a vector of [elevation_ft, from_deg, kt].
var wind_read_layers = func(path, first_from = nil) {
    var out = [];
    var node = props.globals.getNode(path);
    if (node == nil) return out;
    var prev = first_from;
    var i = 0;
    foreach (var e; node.getChildren("entry")) {
        var el = e.getValue("elevation-ft");
        if (el != nil and (el > 0.1 or i == 0)) {
            var d = e.getValue("wind-from-heading-deg");  var k = e.getValue("wind-speed-kt");
            var tb = e.getValue("turbulence/magnitude-norm");   #CLAUDE+ 0.13.0: the layer's turbulence magnitude, the 4th value
            if (d == nil) d = (prev == nil) ? 0.0 : prev[1];
            if (k == nil) k = (prev == nil) ? 0.0 : prev[2];
            if (tb == nil) tb = (prev == nil or size(prev) < 4) ? 0.0 : prev[3];
            prev = [el, d, k, tb];
            append(out, prev);
        }
        i += 1;
    }
    out = sort(out, func(a, b) { return a[0] - b[0]; });
    var clean = [];
    foreach (var r; out) if (size(clean) == 0 or math.abs(r[0] - clean[-1][0]) >= 1.0) append(clean, r);
    return clean;
};

#CLAUDE~ 0.12.4: FlightGear's wind as FlightGear uses it. The first source that applies is taken:
#CLAUDE+ 1 FlightGear's --wind=DIR@SPEED override: /environment/config/presets, wind-override true; one wind at every height
#CLAUDE+ 2 FlightGear's layers, /environment/config/boundary and aloft: the manual basic weather dialog, or what FlightGear sets from a METAR
#CLAUDE+ 3 fSim's own /fsim/wind/from-deg and speed-kt, a fallback set with --prop: when FlightGear gives no wind; one wind at every height
#CLAUDE+ 4 calm
#CLAUDE+ Before 0.12.4: 0.12.1 to 0.12.3 took the first non-zero of fSim's /fsim/wind, the presets, boundary entry 0 and /environment, as one value.
var WIND_FG_RETRY_S = 10.0;   # s    second read of FlightGear's wind after load, as its weather may not be set up when fSim loads
var wind_from_fg = func {
    #CLAUDE+ 0.12.7: the settings read here become the check's reference, so the check reports only changes made after this read
    wind_fg_sig = wind_fg_signature();
    var pre = "/environment/config/presets/";
    #CLAUDE+ 0.13.0: the layers are read for the turbulence before the --wind override can return: FlightGear overrides wind and turbulence separately
    TURB.boundary = wind_read_layers("/environment/config/boundary");
    TURB.aloft    = wind_read_layers("/environment/config/aloft", (size(TURB.boundary) > 0) ? TURB.boundary[-1] : nil);
    var tr0 = getprop("/environment/config/boundary-transition-ft");
    TURB.transition_ft = (tr0 != nil and tr0 > 0.0) ? tr0 : WIND_FG_TRANSITION_FT;
    var n = getprop(pre ~ "wind-from-north-fps");  var e = getprop(pre ~ "wind-from-east-fps");
    if (getprop(pre ~ "wind-override") and n != nil and e != nil) {
        #CLAUDE+ the components are the wind blowing from the north and from the east, ft/s; Rob checked with --wind=60@30
        set_wind(math.atan2(e, n) * R2D, math.sqrt(n * n + e * e) * 0.3048 / kts_to_mps, "FlightGear --wind override");
        WIND.auto = 1;
        return WIND;
    }
    var bl = wind_read_layers("/environment/config/boundary");
    var al = wind_read_layers("/environment/config/aloft", (size(bl) > 0) ? bl[-1] : nil);
    if (size(bl) > 0 or size(al) > 0) {
        WIND.mode = "layers";  WIND.boundary = bl;  WIND.aloft = al;  WIND.src = "FlightGear weather layers";  WIND.auto = 1;
        var tr = getprop("/environment/config/boundary-transition-ft");
        WIND.transition_ft = (tr != nil and tr > 0.0) ? tr : WIND_FG_TRANSITION_FT;
        var w0 = (size(bl) > 0) ? bl[0] : al[0];
        WIND.from_deg = w0[1];  WIND.wref_mps = w0[2] * kts_to_mps;
        var t = "";
        foreach (var r; bl) t ~= sprintf(" %.0f ft agl %03.0f/%.0f;", r[0], r[1], r[2]);
        foreach (var r; al) t ~= sprintf(" %.0f ft %03.0f/%.0f;", r[0], r[1], r[2]);
        print(sprintf("fSim wind: FlightGear's layers, transition %.0f ft:%s", WIND.transition_ft, t));
        wind_report();
        return WIND;
    }
    var k = getprop("/fsim/wind/speed-kt");
    if (k != nil and k > 0.0) { set_wind(getprop("/fsim/wind/from-deg") or 0.0, k, "fSim /fsim/wind");  return WIND; }
    set_wind(0.0, 0.0, "calm: no FlightGear wind found");  WIND.auto = 1;
    return WIND;
};

#CLAUDE+ 0.12.4: interpolates a layer table at alt_ft, as LayerTable::interpolate: the end entry outside the table, else linear between the two
#CLAUDE+ entries either side. Returns [from_deg, kt].
var wind_interp_layers = func(t, alt_ft) {
    var n = size(t);
    #CLAUDE~ 0.13.0: returns [from_deg, kt, turbulence magnitude]
    if (n == 0) return [0.0, 0.0, 0.0];
    if (n == 1 or t[0][0] >= alt_ft) return [t[0][1], t[0][2], t[0][3]];
    if (t[n - 1][0] <= alt_ft) return [t[n - 1][1], t[n - 1][2], t[n - 1][3]];
    var i = 1;
    while (i < n and t[i][0] <= alt_ft) i += 1;
    var f = (alt_ft - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
    return wind_blend([t[i - 1][1], t[i - 1][2], t[i - 1][3]], [t[i][1], t[i][2], t[i][3]], f);
};

#CLAUDE+ 0.12.4: FGEnvironment::interpolate for the wind: heading the short way round, as do_interp_deg, and speed, each linear in f
var wind_blend = func(a, b, f) {
    var ha = math.mod(a[0], 360.0);  var hb = math.mod(b[0], 360.0);
    if (math.abs(hb - ha) > 180.0) { if (ha < hb) ha += 360.0; else hb += 360.0; }
    #CLAUDE~ 0.13.0: a 3rd value, the turbulence magnitude, is blended like the speed
    return [math.mod(ha + (hb - ha) * f, 360.0), a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
};

#CLAUDE+ 0.12.4: the wind from FlightGear's layers at agl_ft above the ground and alt_ft above sea level, as LayerInterpolateController::update.
#CLAUDE+ Returns [from_deg, kt].
var wind_from_layers = func(agl_ft, alt_ft) {
    var nb = size(WIND.boundary);
    #CLAUDE+ 0.12.5: with no aloft layers the boundary layers carry on upwards; FlightGear would keep its last value, and always has aloft layers
    if (size(WIND.aloft) == 0) return wind_interp_layers(WIND.boundary, agl_ft);
    if (nb > 0) {
        var top = WIND.boundary[nb - 1][0];
        if (top >= agl_ft) return wind_interp_layers(WIND.boundary, agl_ft);
        if (top + WIND.transition_ft >= agl_ft)
            return wind_blend(wind_interp_layers(WIND.boundary, agl_ft), wind_interp_layers(WIND.aloft, alt_ft), (agl_ft - top) / WIND.transition_ft);
    }
    return wind_interp_layers(WIND.aloft, alt_ft);
};

#CLAUDE+ 0.12.0: wind speed in m/s at h_ft above the ground.
#CLAUDE~ 0.12.4: the log profile only in "log" mode; else the speed of wind_at_height over the sea
var wind_speed_at = func(h_ft, alt_ft = nil) {
    if (WIND.mode == "log") {
        if (WIND.wref_mps <= 0.0) return 0.0;
        var h = math.clamp(h_ft, WIND_MIN_H_FT, WIND_TOP_FT);
        return WIND.wref_mps * math.ln(h / WIND_Z0_FT) / math.ln(WIND.ref_ft / WIND_Z0_FT);
    }
    if (WIND.mode == "layers") return wind_from_layers(h_ft, (alt_ft == nil) ? h_ft : alt_ft)[1] * kts_to_mps;
    return WIND.wref_mps;
};

#CLAUDE+ 0.12.0: wind velocity { e, n } in m/s, the direction the air moves, at h_ft above the ground.
#CLAUDE~ 0.12.4: alt_ft, the altitude above sea level, for FlightGear's aloft layers; h_ft above sea level if not given, as over the sea
var wind_at_height = func(h_ft, alt_ft = nil) {
    var from = WIND.from_deg;  var w = 0.0;
    if (WIND.mode == "layers") {
        var r = wind_from_layers(h_ft, (alt_ft == nil) ? h_ft : alt_ft);
        from = r[0];  w = r[1] * kts_to_mps;
    }
    else w = wind_speed_at(h_ft);
    var to = (from + 180.0) * D2R;
    return { e: w * math.sin(to), n: w * math.cos(to) };
};

#CLAUDE+ 0.12.2: prints fSim's wind at the fSim aircraft next to the wind FlightGear has in /environment, which is at the FG main aircraft: the two
#CLAUDE+ agree only when the aircraft are at about the same height above the ground.
var wind_compare = func {
    var st = fS.state;
    var h = wind_height_ft(st);
    var w = wind_at_height(h, st.alt_ft - (st.perf["model_ground_offset_ft"] or 0.0));   #CLAUDE~ 0.12.4: with the altitude, for the aloft layers
    var kt = math.sqrt(w.e * w.e + w.n * w.n) / kts_to_mps;
    var from = (kt > 0.0) ? wrap360(math.atan2(-w.e, -w.n) * R2D) : WIND.from_deg;
    print(sprintf("fSim wind at %.0f ft above the ground: from %03.0f at %.1f kt (%s). FlightGear /environment: from %03.0f at %.1f kt at the FG main aircraft, %.0f ft above the ground",
                  h, from, kt, WIND.src, getprop("/environment/wind-from-heading-deg") or 0.0, getprop("/environment/wind-speed-kt") or 0.0,
                  getprop("/position/altitude-agl-ft") or 0.0));
};

#CLAUDE+ 0.12.5: reads FlightGear's wind again after its settings change, WIND_FG_SETTLE_S after the last change: the weather dialog writes many values
#CLAUDE+ at once. Only while the wind comes from FlightGear or none was found, not once set_wind has been called.
var WIND_FG_SETTLE_S = 1.0;   # s    wait after the last change to FlightGear's wind settings before reading them
var wind_fg_timer = fsim_timer(WIND_FG_SETTLE_S, func {   #CLAUDE~ 0.17.0: fsim_timer, was maketimer
    if (!WIND["auto"]) return;
    print("fSim wind: FlightGear's wind settings changed; reading them again");
    wind_from_fg();
});
wind_fg_timer.singleShot = 1;
#CLAUDE~ 0.12.6: counts its calls, for fSim.wind_watch()
var wind_fg_events = 0;
var wind_fg_changed = func(n = nil) { wind_fg_events += 1;  if (WIND["auto"]) wind_fg_timer.restart(WIND_FG_SETTLE_S); };
#CLAUDE~ 0.12.7: listeners on the preset values themselves; in FlightGear a value changed below a runtime 2 listener did not reach it. The layer
#CLAUDE+ tables keep runtime 2 listeners, which hear entries being added; changes to their values are found by the check below.
foreach (var p; ["/environment/config/presets/wind-override", "/environment/config/presets/wind-from-north-fps",
                 "/environment/config/presets/wind-from-east-fps",
                 "/environment/config/presets/turbulence-magnitude-norm-override", "/environment/config/presets/turbulence-magnitude-norm"])   #CLAUDE~ 0.13.0: and turbulence
    fsim_listen(p, wind_fg_changed, 0, 0);   #CLAUDE~ 0.17.0: fsim_listen, was setlistener
foreach (var p; ["/environment/config/boundary", "/environment/config/aloft"])
    fsim_listen(p, wind_fg_changed, 0, 2);   #CLAUDE~ 0.17.0: fsim_listen, was setlistener

#CLAUDE+ 0.12.6: FlightGear's wind settings as one string: the --wind override and its components, then each boundary and aloft entry. The poll below
#CLAUDE+ reads it every WIND_FG_POLL_S and reads FlightGear's wind again when it changes, so a change is followed even if no listener fires.
var WIND_FG_POLL_S = 5.0;   # s    interval of the check of FlightGear's wind settings   #CLAUDE~ 0.12.7: was 2
var wind_fg_signature = func {
    var pre = "/environment/config/presets/";
    var sg = sprintf("o%d n%.2f e%.2f", getprop(pre ~ "wind-override") ? 1 : 0, getprop(pre ~ "wind-from-north-fps") or 0.0,
                     getprop(pre ~ "wind-from-east-fps") or 0.0);
    foreach (var t; ["boundary", "aloft"]) {
        var node = props.globals.getNode("/environment/config/" ~ t);
        if (node == nil) continue;
        foreach (var e; node.getChildren("entry"))
            sg ~= sprintf(" %s%.0f/%.1f/%.1f/%.2f", substr(t, 0, 1), e.getValue("elevation-ft") or -1.0,   #CLAUDE~ 0.13.0: and turbulence
                          e.getValue("wind-from-heading-deg") or 0.0, e.getValue("wind-speed-kt") or 0.0, e.getValue("turbulence/magnitude-norm") or 0.0);
    }
    var tr = getprop("/environment/config/boundary-transition-ft");
    if (tr != nil) sg ~= sprintf(" t%.0f", tr);
    sg ~= sprintf(" T%d/%.2f", getprop(pre ~ "turbulence-magnitude-norm-override") ? 1 : 0, getprop(pre ~ "turbulence-magnitude-norm") or 0.0);   #CLAUDE+ 0.13.0
    return sg;
};
var wind_fg_sig = "";
var wind_fg_poll = fsim_timer(WIND_FG_POLL_S, func {   #CLAUDE~ 0.17.0: fsim_timer, was maketimer
    var sg = wind_fg_signature();
    if (sg == wind_fg_sig) return;
    var first = (wind_fg_sig == "");
    wind_fg_sig = sg;
    if (!first and WIND["auto"] and !wind_fg_timer.isRunning) {
        print("fSim wind: FlightGear's wind settings changed (found by the check); reading them again");
        wind_from_fg();
    }
});
wind_fg_poll.start();

#CLAUDE+ 0.12.6: prints what fSim sees of FlightGear's wind settings: the signature, the listener's call count and whether fSim follows FlightGear
var wind_watch = func {
    print(sprintf("fSim wind watch: listener calls %d; following FlightGear %s; source %s; settings: %s", wind_fg_events,
                  WIND["auto"] ? "yes" : "no, set_wind was called", WIND.src, wind_fg_signature()));
};

#CLAUDE+ 0.12.1: the second read, only if the wind came from FlightGear's weather or none was found: not once set_wind has been called, and not
#CLAUDE+ if the wind came from fSim's own /fsim/wind properties
var wind_from_fg_retry = func {
    if (!WIND["auto"]) return;
    var before = [WIND.mode, WIND.from_deg, WIND.wref_mps, size(WIND.boundary), size(WIND.aloft)];
    var src = WIND.src;
    wind_from_fg();
    var after = [WIND.mode, WIND.from_deg, WIND.wref_mps, size(WIND.boundary), size(WIND.aloft)];
    var same = 1;
    forindex (var i; before) if (before[i] != after[i]) same = 0;
    if (!same) print(sprintf("fSim wind: the second read, %.0f s after load, found a different wind; it replaces the one from %s", WIND_FG_RETRY_S, src));
};

#CLAUDE+ Height of the aircraft above the ground for the wind profile, ft: from the runway or terrain under it, from the sea over a deck. Away from a
#CLAUDE+ runway the terrain is sampled every WIND_TERRAIN_S.
var wind_height_ft = func(self) {
    var g_ft = self["ground_ft"];
    var rw = self["runway"];
    if (rw != nil and rw["deck"]) g_ft = 0.0;
    if (g_ft == nil) {
        self.wind_t = (self["wind_t"] or 0.0) - (self["dTime"] or 0.16);
        if (self["wind_gnd_ft"] == nil or (self["wind_t"] or 0.0) <= 0.0) {
            var pos = own_position(self);
            var gi = geodinfo(pos.lat, pos.lon);
            if (gi != nil) self.wind_gnd_ft = math.max(gi[0], 0.0) * 3.28084;
            else if (self["wind_gnd_ft"] == nil) self.wind_gnd_ft = 0.0;
            self.wind_t = WIND_TERRAIN_S;
        }
        g_ft = self.wind_gnd_ft;
    }
    return self.alt_ft - g_ft - (self.perf["model_ground_offset_ft"] or 0.0);
};

#CLAUDE+ Wind velocity at the aircraft, { e, n } in m/s.
#CLAUDE~ 0.12.4: with the altitude above sea level, for FlightGear's aloft layers
var wind_here = func(self) { return wind_at_height(wind_height_ft(self), self.alt_ft - (self.perf["model_ground_offset_ft"] or 0.0)); };

#CLAUDE+ 0.13.0 ########################## turbulence ###########################
#CLAUDE+ Dryden turbulence, MIL-F-8785C, in the discrete form of Yeager (NASA CR-1998-206937) that JSBSim's Milspec model uses. Four gusts are
#CLAUDE+ driven by Gaussian noise through first-order filters whose time constants are length scales divided by the airspeed, so the gusts have
#CLAUDE+ the spatial scales of the standard: u along the flight path, v across it to the right, w downwards, and p, a roll rate. Their intensity
#CLAUDE+ and scale depend on the height above the ground:
#CLAUDE+   below 1000 ft   L_w = h, L_u = L_v = h / (0.177 + 0.000823 h)^1.2, sigma_w = 0.1 W20, sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
#CLAUDE+   above 2000 ft   L = 1750 ft, sigma from the MIL-F-8785C probability-of-exceedance curves against altitude, TURB_POE
#CLAUDE+   between         linear between the two
#CLAUDE+   roll            sigma_p = 1.9 sigma_w / sqrt(L_w b), time constant 4 b / (pi V), b the wingspan
#CLAUDE+ W20 is the turbulence's reference wind 20 ft above the ground: 15 kt light, 30 kt moderate, 45 kt severe, MIL-F-8785C. FlightGear's
#CLAUDE+ magnitude m, 0 to 1, maps to these by TURB_LEVELS: 0.1 light, 0.2 moderate, 0.5 severe, the values FlightGear's weather dialog writes,
#CLAUDE+ linear between and severe above 0.5. #CLAUDE~ 0.13.1: was 0.25, 0.5 and 1.0. The gusts add to the steady
#CLAUDE+ wind in the physics only; on the ground they are held at 0.
var TURB_SEED   = 20261130;   # first value of the random sequence; restarted with each manoeuvre start so runs repeat
#CLAUDE- var TURB_LEVELS = [[0.0, 0.0, 0], [0.1, 15.0, 0], [0.2, 30.0, 1], [0.5, 45.0, 2]];   # [magnitude, W20 kt, row of TURB_POE]   #CLAUDE~ 0.13.1
#CLAUDE- var TURB_POE_ALT_FT = [500.0, 1750.0, 3750.0, 7500.0, 15000.0, 25000.0, 35000.0, 45000.0];
#CLAUDE- var TURB_POE = [   # sigma in ft/s at TURB_POE_ALT_FT; light 1e-2, moderate 1e-3, severe 1e-5 exceedance; MIL-F-8785C Fig. 7 as tabled by JSBSim
#CLAUDE-     [6.6, 6.9, 7.4, 6.7, 4.6, 2.7, 0.4, 0.0],
#CLAUDE-     [8.6, 9.6, 10.6, 10.1, 8.0, 6.6, 5.0, 4.2],
#CLAUDE-     [15.6, 17.6, 23.0, 23.6, 22.1, 20.0, 16.0, 15.1],
#CLAUDE- ];
#CLAUDE+ 0.18.1: FlightGear's own mapping, as its JSBSim interface FGJSBsim::copy_to_JSBsim does it for the milspec and Tustin models: the magnitude m
#CLAUDE+ goes through TURB_SEVERITY to the index of a MIL-F-8785C exceedance curve, 3 light 1e-2, 4 moderate 1e-3, 6 severe 1e-5, 7 1e-6. The table's
#CLAUDE+ magnitudes are (1/3)^2, (2/3)^2 and 1. JSBSim rounds the index; fSim interpolates the curves, so the intensity grows smoothly with m. Below
#CLAUDE+ 1000 ft the intensity is 0.1 W20, W20 the wind 20 ft above the ground, as JSBSim and MIL-F-8785C have it: in a calm there is no turbulence
#CLAUDE+ near the ground. fSim's one difference: below index 3, light, that intensity is scaled by index / 3, where JSBSim gives it in full from index 1.
#CLAUDE+ In 0.13.1 to 0.18.0 the magnitude mapped 0.1 light, 0.2 moderate, 0.5 severe, and W20 was 15, 30 or 45 kt by level whatever the wind; Rob's
#CLAUDE+ Seafire in 0.33 felt about 2.9 m/s rms of vertical gust at 1500 ft, where FlightGear's JSBSim aircraft feel about 1.8.
var TURB_SEVERITY = [[0.0, 0.0], [1.0 / 9.0, 3.0], [4.0 / 9.0, 4.0], [1.0, 7.0]];   # [magnitude, exceedance curve index]
var TURB_POE_ALT_FT = [500.0, 1750.0, 3750.0, 7500.0, 15000.0, 25000.0, 35000.0, 45000.0, 55000.0, 65000.0, 75000.0, 80000.0];
var TURB_POE = [   # sigma in ft/s at TURB_POE_ALT_FT for curve index 1 to 7: 2e-1, 1e-1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6; MIL-F-8785C Fig. 7, JSBSim's table
    [3.2, 2.2, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [4.2, 3.6, 3.3, 1.6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [6.6, 6.9, 7.4, 6.7, 4.6, 2.7, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0],
    [8.6, 9.6, 10.6, 10.1, 8.0, 6.6, 5.0, 4.2, 2.7, 0.0, 0.0, 0.0],
    [11.8, 13.0, 16.0, 15.1, 11.6, 9.7, 8.1, 8.2, 7.9, 4.9, 3.2, 2.1],
    [15.6, 17.6, 23.0, 23.6, 22.1, 20.0, 16.0, 15.1, 12.1, 7.9, 6.2, 5.1],
    [18.7, 21.5, 28.4, 30.2, 30.7, 31.0, 25.2, 23.1, 17.5, 10.7, 8.4, 7.2],
];
#CLAUDE+ The exceedance curve index of magnitude m, 0 to 7, interpolated in TURB_SEVERITY
var turb_index = func(m) {
    if (m <= 0.0) return 0.0;
    var k = 1;
    while (k < size(TURB_SEVERITY) - 1 and TURB_SEVERITY[k][0] < m) k += 1;
    var a = TURB_SEVERITY[k - 1];  var b = TURB_SEVERITY[k];
    return a[1] + (b[1] - a[1]) * math.clamp((m - a[0]) / (b[0] - a[0]), 0.0, 1.0);
};
#CLAUDE+ sigma in ft/s above 2000 ft for a fractional curve index, linear between the curves, 0 below curve 1
var turb_poe_sigma = func(idx, alt_ft) {
    if (idx <= 0.0) return 0.0;
    var i = math.floor(idx);  var f = idx - i;
    var lo = (i >= 1) ? turb_table(TURB_POE_ALT_FT, TURB_POE[math.min(i, 7) - 1], alt_ft) : 0.0;
    var hi = (i < 7) ? turb_table(TURB_POE_ALT_FT, TURB_POE[i], alt_ft) : lo;
    return lo + (hi - lo) * f;
};
var TURB_SPAN_DEFAULT_M = 11.0;   # m  wingspan when the profile has no aspect_ratio
var TURB = { manual: nil, s: TURB_SEED, u: 0.0, v: 0.0, w: 0.0, p: 0.0, boundary: [], aloft: [], transition_ft: WIND_FG_TRANSITION_FT,
             gust: nil, last: { e: 0.0, n: 0.0, u: 0.0 } };

#CLAUDE+ The random sequence: Park-Miller, exact in Nasal's doubles; turb_gauss gives a standard normal value by Box-Muller.
var turb_rand  = func { TURB.s = math.mod(TURB.s * 16807.0, 2147483647.0);  return TURB.s / 2147483647.0; };
var turb_gauss = func { var a = math.max(turb_rand(), 1.0e-12);  var b = turb_rand();  return math.sqrt(-2.0 * math.ln(a)) * math.cos(2.0 * math.pi * b); };
#CLAUDE+ Restarts the sequence and the filters, so the gusts from here on are the same each run.
var turb_reset = func { TURB.s = TURB_SEED;  TURB.u = 0.0;  TURB.v = 0.0;  TURB.w = 0.0;  TURB.p = 0.0;  TURB.gust = nil; };

#CLAUDE+ Sets the turbulence magnitude, 0 to 1; nil follows FlightGear again.
var set_turbulence = func(m = nil) {
    TURB.manual = (m == nil) ? nil : math.clamp(m, 0.0, 1.0);
    print(sprintf("fSim turbulence: %s", (m == nil) ? "following FlightGear" : sprintf("magnitude %.2f set with set_turbulence", TURB.manual)));
};

#CLAUDE+ The turbulence magnitude at agl_ft above the ground and alt_ft altitude: set_turbulence, else FlightGear's presets override, else its layers.
var turb_magnitude = func(agl_ft, alt_ft) {
    if (TURB.manual != nil) return TURB.manual;
    var pre = "/environment/config/presets/";
    if (getprop(pre ~ "turbulence-magnitude-norm-override")) return math.clamp(getprop(pre ~ "turbulence-magnitude-norm") or 0.0, 0.0, 1.0);
    var nb = size(TURB.boundary);
    if (nb == 0 and size(TURB.aloft) == 0) return 0.0;
    if (size(TURB.aloft) == 0) return wind_interp_layers(TURB.boundary, agl_ft)[2];
    if (nb > 0) {
        var top = TURB.boundary[nb - 1][0];
        if (top >= agl_ft) return wind_interp_layers(TURB.boundary, agl_ft)[2];
        if (top + TURB.transition_ft >= agl_ft)
            return wind_blend(wind_interp_layers(TURB.boundary, agl_ft), wind_interp_layers(TURB.aloft, alt_ft), (agl_ft - top) / TURB.transition_ft)[2];
    }
    return wind_interp_layers(TURB.aloft, alt_ft)[2];
};

#CLAUDE+ Linear in x over the table xs, ys, held at the ends.
var turb_table = func(xs, ys, x) {
    var n = size(xs);
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    var i = 1;
    while (xs[i] < x) i += 1;
    return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
};

#CLAUDE+ Intensity and scales for magnitude m at h_ft above the ground and alt_ft altitude: { su, sw, lu, lw } in ft/s and ft.
#CLAUDE~ 0.18.1: w20_kt, the wind 20 ft above the ground, sets the intensity below 1000 ft; the magnitude sets the curve above 2000 ft
var turb_params = func(m, h_ft, alt_ft, w20_kt = 0.0) {
    if (m <= 0.0) return { su: 0.0, sw: 0.0, lu: 1750.0, lw: 1750.0 };
#CLAUDE-    var k = 1;
#CLAUDE-    while (k < size(TURB_LEVELS) - 1 and TURB_LEVELS[k][0] < m) k += 1;
#CLAUDE-    var a = TURB_LEVELS[k - 1];  var b = TURB_LEVELS[k];
#CLAUDE-    var f = math.clamp((m - a[0]) / (b[0] - a[0]), 0.0, 1.0);
#CLAUDE-    var w20 = (a[1] + (b[1] - a[1]) * f) * kts_to_mps / 0.3048;   # ft/s
#CLAUDE-    var hi_a = (a[1] > 0.0) ? turb_table(TURB_POE_ALT_FT, TURB_POE[a[2]], alt_ft) : 0.0;
#CLAUDE-    var hi_b = turb_table(TURB_POE_ALT_FT, TURB_POE[b[2]], alt_ft);
#CLAUDE-    var s_hi = hi_a + (hi_b - hi_a) * f;
    var idx  = turb_index(m);
    var w20  = math.min(idx / 3.0, 1.0) * w20_kt * kts_to_mps / 0.3048;   # ft/s
    var s_hi = turb_poe_sigma(idx, alt_ft);
    var h = math.max(h_ft, 10.0);
    var lo_k = 0.177 + 0.000823 * math.min(h, 1000.0);
    var sw_lo = 0.1 * w20;
    var su_lo = sw_lo / math.pow(lo_k, 0.4);
    var lu_lo = math.min(h, 1000.0) / math.pow(lo_k, 1.2);
    var lw_lo = math.min(h, 1000.0);
    if (h <= 1000.0) return { su: su_lo, sw: sw_lo, lu: lu_lo, lw: lw_lo };
    if (h >= 2000.0) return { su: s_hi, sw: s_hi, lu: 1750.0, lw: 1750.0 };
    var g = (h - 1000.0) / 1000.0;
    return { su: su_lo + (s_hi - su_lo) * g, sw: sw_lo + (s_hi - sw_lo) * g, lu: 1000.0 + 750.0 * g, lw: 1000.0 + 750.0 * g };
};

#CLAUDE~ 0.18.1: the W20 in kt that MIL-F-8785C names for the level of magnitude m, by its curve index: 15 light, 3; 30 moderate, 4; 45 severe, 6
#CLAUDE+ and above; linear between, and from 0 below light. Only the funnels use it now; the gusts take the actual wind.
var turb_w20_kt = func(m) {
    var i = turb_index(m);
    if (i <= 3.0) return 15.0 * i / 3.0;
    if (i <= 4.0) return 15.0 + 15.0 * (i - 3.0);
    return math.min(30.0 + 7.5 * (i - 4.0), 45.0);
};

#CLAUDE+ 0.13.1: how much the line-up and final funnels widen in the turbulence at the aircraft: { xt_m, dh_ft }. W20 of the level in ft of height and
#CLAUDE+ a third of it in m across: 15 ft and 5 m light, 30 ft and 10 m moderate, 45 ft and 15 m severe. In turbulence a pilot accepts larger
#CLAUDE+ excursions from the glide path before calling the approach unstable.
var turb_funnel_extra = func(self) {
    var w = turb_w20_kt(self["turb_m"] or 0.0);
    return { xt_m: w / 3.0, dh_ft: w };
};

#CLAUDE+ Starts a 1-cosine gust: opts.kt, the peak in kt; opts.axis "up", "head" or "right", the direction the air moves relative to the flight
#CLAUDE+ path; opts.length_m, the distance to the peak. The gust rises and falls over twice that distance flown.
var gust = func(opts = nil) {
    if (opts == nil) opts = {};
    TURB.gust = { mps: (opts["kt"] or 10.0) * kts_to_mps, axis: opts["axis"] or "up", d: math.max(opts["length_m"] or 50.0, 1.0), x: 0.0 };
    print(sprintf("fSim gust: 1-cosine, %.1f kt %s over %.0f m to the peak", opts["kt"] or 10.0, TURB.gust.axis, TURB.gust.d));
};

#CLAUDE+ Advances the turbulence one tick and returns the gust velocity { e, n, u } in m/s, the direction the air moves. hdg_deg is the direction of
#CLAUDE+ the flight path through the air, v the airspeed in m/s. Also writes a roll gust in deg/s to self.turb_p_dps.
var turb_step = func(self, dt, hdg_deg, v) {
    self.turb_p_dps = 0.0;
    if (self.on_ground or v < 5.0) { TURB.u = 0.0;  TURB.v = 0.0;  TURB.w = 0.0;  TURB.p = 0.0;  TURB.last = { e: 0.0, n: 0.0, u: 0.0 };  return TURB.last; }
    var h = wind_height_ft(self);
    var alt = self.alt_ft - (self.perf["model_ground_offset_ft"] or 0.0);
    var m = turb_magnitude(h, alt);
    self.turb_m = m;
    var gu = 0.0;  var gv = 0.0;  var gw = 0.0;
    if (m <= 0.0) { TURB.u = 0.0;  TURB.v = 0.0;  TURB.w = 0.0;  TURB.p = 0.0; }
    else {
        #CLAUDE~ 0.18.1: the wind 20 ft above the ground under the aircraft, for the intensity below 1000 ft
        var w20 = wind_at_height(20.0, alt - h + 20.0);
        var tp = turb_params(m, h, alt, math.sqrt(w20.e * w20.e + w20.n * w20.n) / kts_to_mps);
        var vf = v / 0.3048;   # ft/s
        var tv = dt * vf;      # ft flown this tick
        var b = (self.perf["aspect_ratio"] != nil) ? math.sqrt(self.perf.aspect_ratio * self.perf.wing_area_m2) : TURB_SPAN_DEFAULT_M;
        var bf = b / 0.3048;
        var sp = 1.9 / math.sqrt(tp.lw * bf) * tp.sw;   # rad/s
        var ku = math.min(tv / tp.lu, 0.5);  var kw = math.min(tv / tp.lw, 0.25);  var kp = math.min(tv * math.pi / (4.0 * bf), 0.5);
        TURB.u = (1.0 - ku) * TURB.u + tp.su * math.sqrt(2.0 * ku) * turb_gauss();
        TURB.v = (1.0 - 2.0 * ku) * TURB.v + tp.su * math.sqrt(4.0 * ku) * turb_gauss();
        TURB.w = (1.0 - 2.0 * kw) * TURB.w + tp.sw * math.sqrt(4.0 * kw) * turb_gauss();
#CLAUDE-        TURB.p = (1.0 - kp) * TURB.p + sp * math.sqrt(2.0 * kp) * turb_gauss();
        #CLAUDE+ 0.18.1: the roll gust's time constant 4 b / (pi V), 0.1 s for the Seafire at 140 m/s, is shorter than the tick, so the clamped filter
        #CLAUDE+ gave a fresh roll gust of the full sigma every tick. Now the filter is exact for the tick, and what reaches the roll is the gust
        #CLAUDE+ averaged over the tick: its variance is sigma^2 2 (tau/dt) (1 - (tau/dt)(1 - e^(-dt/tau))), the mean of the process over dt.
        var tau_p = 4.0 * bf / (math.pi * math.max(vf, 1.0));
        var ap = math.exp(-dt / tau_p);
        TURB.p = ap * TURB.p + sp * math.sqrt(1.0 - ap * ap) * turb_gauss();
        var rt = tau_p / math.max(dt, 1.0e-3);
        var avg = math.sqrt(math.clamp(2.0 * rt * (1.0 - rt * (1.0 - ap)), 0.0, 1.0));
        gu = TURB.u * 0.3048;  gv = TURB.v * 0.3048;  gw = TURB.w * 0.3048;
        self.turb_p_dps = TURB.p * avg * R2D;   #CLAUDE~ 0.18.1: times avg
    }
    if (TURB.gust != nil) {
        var g = TURB.gust;
        g.x += v * dt;
        var a = (g.x < 2.0 * g.d) ? 0.5 * g.mps * (1.0 - math.cos(math.pi * g.x / g.d)) : 0.0;
        if (g.axis == "up") gw -= a;
        else if (g.axis == "head") gu -= a;
        else gv += a;
        if (g.x >= 2.0 * g.d) TURB.gust = nil;
    }
    #CLAUDE+ u along the path, v to the right, w down, to east, north, up; a headwind gust is negative u, the air moving against the path
    var c = math.cos(hdg_deg * D2R);  var sn = math.sin(hdg_deg * D2R);
    TURB.last = { e: gu * sn + gv * c, n: gu * c - gv * sn, u: -gw };
    return TURB.last;
};

var update_force_physics = func(self, dt) {
    if (dt <= 0.0) return;

    #CLAUDE+ 0.6.0: air brakes move towards brake_cmd (0 or 1) at 1/DIVE_BRAKE_TIME per second
    var db = dt / DIVE_BRAKE_TIME;
    self.brake = math.clamp(self.brake_cmd, self.brake - db, self.brake + db);
    #CLAUDE+ 0.8.0: flaps move towards flaps_cmd at 1/FLAP_TIME_S per second; above the flap limit speed they are driven up
    var fcmd = (self.speed * kts_to_mps > flap_max_speed(self)) ? 0.0 : (self.flaps_cmd or 0.0);
    var dfl  = dt / FLAP_TIME_S;
    self.flaps = math.clamp(fcmd, self.flaps - dfl, self.flaps + dfl);
    #CLAUDE+ 0.11.0: the gear moves towards gear_cmd at 1/GEAR_TIME_S per second, only below the gear limit speed; it is locked down on the ground
    if (self.on_ground) self.gear = 1.0;
    else if (self.speed * kts_to_mps <= gear_max_speed(self)) {
        var dg = dt / GEAR_TIME_S;
        self.gear = math.clamp(self.gear_cmd or 0.0, (self.gear or 0.0) - dg, (self.gear or 0.0) + dg);
    }

    var ve = self.v_east;  var vn = self.v_north;  var vu = self.v_up;
#CLAUDE-    var v_h   = math.sqrt(ve*ve + vn*vn);
#CLAUDE-    var speed = math.sqrt(v_h*v_h + vu*vu);
    #CLAUDE~ 0.12.0: the velocity relative to the air, ae, an, au, sets the airspeed, alpha, the path angle and the lift direction; ve, vn, vu over the
    #CLAUDE+ earth carry the position and the ground contact. Thrust and drag still act along the aircraft axis.
    var w  = wind_here(self);
    self.wind_e = w.e;  self.wind_n = w.n;
    #CLAUDE+ 0.13.0: turbulence and any 1-cosine gust on top of the steady wind, w.u the vertical air velocity; the steady wind_e, wind_n stay for the
    #CLAUDE+ navigation, which plans with the steady wind
    var ae0 = ve - w.e;  var an0 = vn - w.n;
    var tg = turb_step(self, dt, (ae0 * ae0 + an0 * an0 > 1.0) ? math.atan2(ae0, an0) * R2D : self.hdg, math.sqrt(ae0 * ae0 + an0 * an0 + vu * vu));
    w = { e: w.e + tg.e, n: w.n + tg.n, u: tg.u };
    var ae = ve - w.e;  var an = vn - w.n;  var au = vu - w.u;
    var v_h   = math.sqrt(ae*ae + an*an);
    var speed = math.sqrt(v_h*v_h + au*au);

    var rho = air_density(self.alt_ft * 0.3048);
    var qS  = 0.5 * rho * speed * speed * self.perf.wing_area_m2;

    # Attitude trig
    var psi = self.hdg   * D2R;
    var th  = self.pitch * D2R;
    var phi = self.roll  * D2R;
    var sps = math.sin(psi);  var cps = math.cos(psi);
    var sth = math.sin(th);   var cth = math.cos(th);
    var sph = math.sin(phi);  var cph = math.cos(phi);

    # Axis, wings-level body-up, right wing
    var f_e = cth * sps;   var f_n = cth * cps;   var f_u = sth;
    var r_e = cps;         var r_n = -sps;
    var u_e = -sth * sps;  var u_n = -sth * cps;  var u_u = cth;

    # Body-up direction after bank
    var l_e = cph * u_e + sph * r_e;
    var l_n = cph * u_n + sph * r_n;
    var l_u = cph * u_u;

    # Path angle in the plane of flight (signed, valid over the top) and aircraft-frame alpha
#CLAUDE-    var v_pl  = ve * sps + vn * cps;
#CLAUDE-    var gamma = math.atan2(vu, v_pl);                      # (-pi, pi]
#CLAUDE-    var v_dot_l = ve * l_e + vn * l_n + vu * l_u;
#CLAUDE-    var alpha = math.atan2(-v_dot_l, ve * f_e + vn * f_n + vu * f_u);
    var v_pl  = ae * sps + an * cps;                       #CLAUDE~ 0.12.0: relative to the air
    var gamma = math.atan2(au, v_pl);                      # (-pi, pi]
    var v_dot_l = ae * l_e + an * l_n + au * l_u;
    var alpha = math.atan2(-v_dot_l, ae * f_e + an * f_n + au * f_u);

    # Lift direction: body-up with its component along the velocity removed, so lift is
    # perpendicular to the velocity (standard wind-axes lift).
    var lp_e = l_e;  var lp_n = l_n;  var lp_u = l_u;
    if (speed > 1.0) {
        var d = v_dot_l / speed;
        var a_e = l_e - d * ae / speed;   #CLAUDE~ 0.12.0: perpendicular to the velocity through the air; was ve, vn, vu
        var a_n = l_n - d * an / speed;
        var a_u = l_u - d * au / speed;
        var nrm = math.sqrt(a_e*a_e + a_n*a_n + a_u*a_u);
        if (nrm > 0.01) {
            lp_e = a_e / nrm;  lp_n = a_n / nrm;  lp_u = a_u / nrm;
        }
    }


    var CL = lift_curve(alpha) * cl_mult_now(self);   #CLAUDE~ 0.8.0: times the flap lift multiplier
    var CD = cd0_now(self) + K_IND * CL * CL;   #CLAUDE~ 0.6.0: was C_D0

    var lift_mag   = qS * CL;
    #CLAUDE+ 0.27.0: the side force of the fuselage and fin in sideslip, only while a manoeuvre flies the rudder (side_on, wind-axes mode with beta): the
    #CLAUDE+ sideslip beta is the angle of the air velocity off the nose towards the right wing; the force is -perf.side_cy_rad x beta x qS along the
    #CLAUDE+ right wing, made square to the velocity, and costs SIDE_K_IND x CY^2 of drag, as lift does. Elsewhere beta is about 0, the nose being put
    #CLAUDE+ on the velocity, and the force is left out so the other manoeuvres fly as before
    var side_mag = 0.0;  var sp_e = 0.0;  var sp_n = 0.0;  var sp_u = 0.0;
    self.beta_deg = 0.0;
    if (self["side_on"] and speed > 1.0) {
        var rb_e = cph * r_e - sph * u_e;  var rb_n = cph * r_n - sph * u_n;  var rb_u = -sph * u_u;   # the right wing after bank
        var bet = math.atan2(ae * rb_e + an * rb_n + au * rb_u, ae * f_e + an * f_n + au * f_u);
        var bmx = ((self.perf["beta_max_deg"] or SIDE_BETA_MAX_DEG) + 5.0) * D2R;
        var CY = -(self.perf["side_cy_rad"] or SIDE_CY_RAD) * math.clamp(bet, -bmx, bmx);
        var dr = (ae * rb_e + an * rb_n + au * rb_u) / speed;
        sp_e = rb_e - dr * ae / speed;  sp_n = rb_n - dr * an / speed;  sp_u = rb_u - dr * au / speed;
        var spl = math.sqrt(sp_e * sp_e + sp_n * sp_n + sp_u * sp_u);
        if (spl > 0.01) { sp_e /= spl;  sp_n /= spl;  sp_u /= spl;  side_mag = qS * CY; }
        CD += SIDE_K_IND * CY * CY;
        self.beta_deg = bet * R2D;
    }
    self.side_N = side_mag;
    var drag_mag   = qS * CD;
#CLAUDE-    var thrust_mag = self.throttle * thrust_available(self);
    var thrust_mag = thrust_now(self);   #CLAUDE~ 0.24.0: negative at low throttle, the windmilling propeller's drag
    var axial      = thrust_mag - drag_mag;           # thrust and drag act along the axis

    # Diagnostics for the manoeuvre controllers and monitors
    self.gamma_deg = gamma * R2D;
    #CLAUDE+ 0.18.1: the path angle the controllers fly by. Its gust part, the difference the turbulence makes to the path through the air, passes
    #CLAUDE+ a first-order filter of PITCH_GUST_TAU_S, about the time a real aircraft takes to weathercock back into a gust. Before, command_load set
    #CLAUDE+ the pitch from the air path angle each tick, so a gust changed the angle of attack for one tick before the pitch cancelled it, and the
    #CLAUDE+ pitch and the load jumped from tick to tick. Without turbulence gamma_ctl_deg is gamma_deg.
    var gam0 = math.atan2(vu, ae0 * sps + an0 * cps);
    var dg = gamma - gam0;
    var tnow = self.time or 0.0;
    if (self["gamma_gust_f"] == nil or tnow - (self["gamma_gust_t"] or 0.0) > 1.0) self.gamma_gust_f = dg;
    else self.gamma_gust_f += (1.0 - math.exp(-dt / PITCH_GUST_TAU_S)) * (dg - self.gamma_gust_f);
    self.gamma_gust_t = tnow;
    self.gamma_ctl_deg = (gam0 + self.gamma_gust_f) * R2D;
    self.alpha_deg = alpha * R2D;
    self.drag_N    = drag_mag;
    self.n_load    = (lift_mag + axial * math.sin(alpha)) / weight_N;   # load normal to the path
    self.stalled   = (alpha > A_STALL_POS or alpha < A_STALL_NEG);

    var m  = self.perf.mass_kg;
#CLAUDE-    var ax = (axial * f_e + lift_mag * lp_e) / m;
#CLAUDE-    var ay = (axial * f_n + lift_mag * lp_n) / m;
#CLAUDE-    var az = (axial * f_u + lift_mag * lp_u - weight_N) / m;
    var ax = (axial * f_e + lift_mag * lp_e + side_mag * sp_e) / m;          #CLAUDE~ 0.27.0: and the side force
    var ay = (axial * f_n + lift_mag * lp_n + side_mag * sp_n) / m;
    var az = (axial * f_u + lift_mag * lp_u + side_mag * sp_u - weight_N) / m;

    #CLAUDE+ 0.8.0: ground contact. A downward net force on the wheels becomes the normal force, which sets the friction against the horizontal velocity.
    var floor_ft = ground_floor_ft(self);
    var gnd = (floor_ft != nil and self.alt_ft <= floor_ft + GROUND_CONTACT_FT);
    var sve = self["surface_vE"] or 0.0;  var svn = self["surface_vN"] or 0.0;   #CLAUDE+ 0.9.0: velocity of the surface, a carrier deck; 0 on land
    self.wheel_load_N = 0.0;
    if (gnd and az <= 0.0) {
        var Nf = -az * m;
        az = 0.0;
        self.wheel_load_N = Nf;
        self.n_load += Nf / weight_N;   #CLAUDE+ 0.8.1.1: the load includes the weight on the wheels, as an accelerometer reads it: 1 at rest, not 0
        #CLAUDE+ 0.18.0: the catapult's pull, along the aircraft's heading, while it is on its wheels
        var la = self["launch_mps2"] or 0.0;
        if (la > 0.0) {
            #CLAUDE+ the stroke ends here, in the physics step, as launch_left_m runs out: a step is about 0.2 s, 8 m at the end of the stroke.
            #CLAUDE+ The step moves the aircraft about (v + a dt) dt, so the last step's pull is cut to end the stroke where it should.
            var rl = math.sqrt((ve - sve) * (ve - sve) + (vn - svn) * (vn - svn));
            var left = self["launch_left_m"] or 0.0;
            if ((rl + la * dt) * dt >= left) { la = math.max((left / dt - rl) / dt, 0.0);  self.launch_mps2 = 0.0;  self.launch_left_m = 0.0; }
            else self.launch_left_m = left - (rl + la * dt) * dt;
            ax += la * math.sin(self.hdg * D2R);  ay += la * math.cos(self.hdg * D2R);
        }
        var mu = GROUND_MU_ROLL + (self.wheel_brake or 0.0) * (GROUND_MU_BRAKE - GROUND_MU_ROLL);
#CLAUDE-        var fr = mu * Nf / m;                                     # friction deceleration, m/s^2
        #CLAUDE~ 0.9.0: friction and the arrester wire act against the velocity relative to the surface, rve and rvn, which is the velocity on land
        var rve = ve - sve;  var rvn = vn - svn;
        var rvh = math.sqrt(rve * rve + rvn * rvn);
        var fr = mu * Nf / m + ((rvh > GROUND_STOP_MPS) ? (self["arrest_mps2"] or 0.0) : 0.0);   # friction deceleration, m/s^2
        var ah = math.sqrt(ax * ax + ay * ay);
#CLAUDE-        if (v_h > GROUND_STOP_MPS) {
#CLAUDE-            ax -= fr * ve / v_h;  ay -= fr * vn / v_h;
        if (rvh > GROUND_STOP_MPS) {   #CLAUDE~ 0.9.0: relative to the surface
            ax -= fr * rve / rvh;  ay -= fr * rvn / rvh;
        } else if (ah <= fr or self["launch_hold"]) {   #CLAUDE~ 0.18.0: or held back on the catapult at full power
            ax = 0.0;  ay = 0.0;                                  # stopped, and friction holds it
        } else {
            ax -= fr * ax / ah;  ay -= fr * ay / ah;              # breaking away from rest
        }
        if (vu < 0.0) vu = 0.0;
    }

    # Velocity update. A plain Euler step adds speed whenever the force has a component
    # perpendicular to the velocity (a = 4 g of lift: +5 kt at 0.1 s, +16 kt at 0.25 s at the top
    # of an Immelmann). Keep the direction from the Euler step but take the speed from the
    # along-track acceleration alone; error at a 0.117 s step drops to about 1 kt, at no extra cost.
#CLAUDE-    var ve1 = ve + ax * dt;
#CLAUDE-    var vn1 = vn + ay * dt;
#CLAUDE-    var vu1 = vu + az * dt;
#CLAUDE-    if (speed > 1.0) {
#CLAUDE-        var a_track = (ax * ve + ay * vn + az * vu) / speed;
#CLAUDE-        var sp1 = math.sqrt(ve1*ve1 + vn1*vn1 + vu1*vu1);
#CLAUDE-        var kc  = math.max(speed + a_track * dt, 0.0) / math.max(sp1, 0.001);   #CLAUDE~ 0.8.0: max(..., 0): friction may not reverse the motion
#CLAUDE-        ve1 *= kc;  vn1 *= kc;  vu1 *= kc;
#CLAUDE-    }
    #CLAUDE~ 0.12.0: the same step on the velocity through the air, then back to the earth with this tick's wind. A change of wind with height then
    #CLAUDE+ changes the airspeed on the next tick, as shear does; with no wind the step is the one above.
    #CLAUDE+ On the ground the wheels hold the aircraft to its path over the ground, so the step is on the velocity over the ground, wind 0 here;
    #CLAUDE+ scaling the velocity through the air there would push the aircraft sideways in a crosswind as it accelerates.
    var wse = gnd ? 0.0 : w.e;  var wsn = gnd ? 0.0 : w.n;
    var wsu = gnd ? 0.0 : w.u;   #CLAUDE+ 0.13.0: the vertical gust
    var ase = ve - wse;  var asn = vn - wsn;  var asu = vu - wsu;   #CLAUDE~ 0.13.0: asu was vu
    var sps0 = math.sqrt(ase * ase + asn * asn + asu * asu);
    var ae1 = ase + ax * dt;
    var an1 = asn + ay * dt;
    var au1 = asu + az * dt;
    if (sps0 > 1.0) {
        var a_track = (ax * ase + ay * asn + az * asu) / sps0;
        var sp1 = math.sqrt(ae1*ae1 + an1*an1 + au1*au1);
        var kc  = math.max(sps0 + a_track * dt, 0.0) / math.max(sp1, 0.001);   #CLAUDE~ 0.8.0: max(..., 0): friction may not reverse the motion
        ae1 *= kc;  an1 *= kc;  au1 *= kc;
    }
    var ve1 = ae1 + wse;
    var vn1 = an1 + wsn;
    var vu1 = au1 + wsu;   #CLAUDE~ 0.13.0: plus the vertical gust
#CLAUDE-    if (gnd and ve1 * ve + vn1 * vn < 0.0) { ve1 = 0.0;  vn1 = 0.0; }   #CLAUDE+ 0.8.0: friction stops the aircraft, it does not reverse it
    if (gnd and (ve1 - sve) * (ve - sve) + (vn1 - svn) * (vn - svn) < 0.0) { ve1 = sve;  vn1 = svn; }   #CLAUDE~ 0.9.0: stops it relative to the surface
    self.v_east  = ve1;
    self.v_north = vn1;
    self.v_up    = vu1;

#CLAUDE-    var spd2 = math.sqrt(self.v_east*self.v_east + self.v_north*self.v_north + self.v_up*self.v_up);
#CLAUDE-    var vh2  = math.sqrt(self.v_east*self.v_east + self.v_north*self.v_north);
    #CLAUDE~ 0.12.0: airspeed, through the air; the ground speed and track are kept as gs_mps and track_deg
    var ea2 = self.v_east - w.e;  var na2 = self.v_north - w.n;
    var ua2 = self.v_up - (gnd ? 0.0 : w.u);   #CLAUDE+ 0.13.0
    var spd2 = math.sqrt(ea2*ea2 + na2*na2 + ua2*ua2);   #CLAUDE~ 0.13.0: ua2 was self.v_up
    var vh2  = math.sqrt(ea2*ea2 + na2*na2);
    self.speed = spd2 / kts_to_mps;
    self.gs_mps = math.sqrt(self.v_east*self.v_east + self.v_north*self.v_north);
    if (self.gs_mps > 0.5) self.track_deg = wrap360(math.atan2(self.v_east, self.v_north) * R2D);

    # Plane heading follows the horizontal velocity, kept continuous through the vertical
#CLAUDE-    if (spd2 > 1.0 and vh2 > 0.05 * spd2) {
#CLAUDE-        var dh = wrap180(math.atan2(self.v_east, self.v_north) * R2D - self.hdg);
    #CLAUDE~ 0.11.4: on the ground, the velocity relative to the surface, held below GROUND_STOP_MPS. Stopped on a deck the aircraft moves with the
    #CLAUDE+ ship, and its velocity over the earth had turned it to the ship's heading at the end of the arrest. On land the surface velocity is 0.
#CLAUDE-    var hve = self.v_east - (gnd ? sve : 0.0);  var hvn = self.v_north - (gnd ? svn : 0.0);
    #CLAUDE~ 0.12.0: in flight, the velocity through the air, so the aircraft crabs into a crosswind; on the ground, relative to the surface as in 0.11.4
    var hve = gnd ? self.v_east - sve : ea2;  var hvn = gnd ? self.v_north - svn : na2;
    var hvh = math.sqrt(hve * hve + hvn * hvn);
    #CLAUDE+ 0.12.0: at lift-off and touchdown the heading changes between the crabbed heading and the ground track; for HDG_SLEW_S it turns at HDG_SLEW_DPS
    if (!gnd and (self["turb_p_dps"] or 0.0) != 0.0) self.roll = wrap180(self.roll + self.turb_p_dps * dt);   #CLAUDE+ 0.13.0: the roll gust; the roll law takes it out
    if (gnd != (self["gnd_prev"] or 0)) self.hdg_slew_t = HDG_SLEW_S;
    #CLAUDE+ 0.27.1: the nose's yaw off the path through the air in fSim's own mode, yaw_off (deg, positive nose right), flown with the rudder's side
    #CLAUDE+ force (side_on). It moves to yaw_off_tgt at yaw_rate_dps. At lift-off the nose stays on the runway, as far as beta_max_deg allows, and
    #CLAUDE+ yaws into the crab at TAKEOFF_DECRAB_DPS as the aircraft climbs away, the wing into wind; the landing's flare sets the decrab (land)
    var bmy = self.perf["beta_max_deg"] or SIDE_BETA_MAX_DEG;
    if (gnd) { self.yaw_off = 0.0;  self.yaw_off_tgt = 0.0; }
    elsif ((self["gnd_prev"] or 0) and self["wind_att"] == nil and hvh > 1.0 and floor_ft != nil and self.alt_ft < floor_ft + 50.0) {   # a lift-off, not a reset into the air
        self.yaw_off = math.clamp(wrap180(self.hdg - math.atan2(hve, hvn) * R2D), -bmy, bmy);
        self.yaw_off_tgt = 0.0;  self.yaw_rate_dps = TAKEOFF_DECRAB_DPS;
    } else {
        var yr0 = self["yaw_rate_dps"] or (self.perf["max_yaw_rate_aero"] or SIDE_YAW_RATE_DPS);
        var yo0 = self["yaw_off"] or 0.0;
        self.yaw_off = yo0 + math.clamp(math.clamp(self["yaw_off_tgt"] or 0.0, -bmy, bmy) - yo0, -yr0 * dt, yr0 * dt);
    }
    if (self["wind_att"] != nil) self.yaw_off = 0.0;
    self.gnd_prev = gnd;
#CLAUDE-    if (gnd ? (hvh > GROUND_STOP_MPS) : (spd2 > 1.0 and vh2 > 0.05 * spd2)) {
    if (gnd ? (hvh > GROUND_STOP_MPS) : (spd2 > 1.0 and vh2 > 0.05 * spd2 and self["wind_att"] == nil)) {   #CLAUDE~ 0.20.0: not in wind-axes mode, which sets the heading itself
#CLAUDE-        var dh = wrap180(math.atan2(hve, hvn) * R2D - self.hdg);
        var dh = wrap180(math.atan2(hve, hvn) * R2D + (gnd ? 0.0 : (self["yaw_off"] or 0.0)) - self.hdg);   #CLAUDE~ 0.27.1: plus the yaw in flight
        if (dh > 90.0) dh -= 180.0;
        else if (dh < -90.0) dh += 180.0;
        if ((self["hdg_slew_t"] or 0.0) > 0.0) {   #CLAUDE+ 0.12.0
            self.hdg_slew_t -= dt;
            dh = math.clamp(dh, -HDG_SLEW_DPS * dt, HDG_SLEW_DPS * dt);
        }
        self.hdg  = wrap360(self.hdg + dh);
        self.dHdg = dh / dt;
    } else {
        self.dHdg = 0.0;
    }

    var v_up_fps = self.v_up * 3.28084;
    #CLAUDE+ 0.22.0: the metres per degree at the fSim aircraft's own latitude, not only at FlightGear's main aircraft when fSim loaded. A course
    #CLAUDE+ in Norway flown after a start elsewhere had the longitude scale of the start: the track over the ground and the velocity disagreed and
    #CLAUDE+ the guidance held a steady 140 m off the line. The local frames of runways and carriers use the same globals, near the aircraft.
    update_m_per_deg_at(latNode.getValue() or self["lat"]);
    self.dLat = self.v_north / m_per_deg_lat;
    self.dLon = self.v_east / m_per_deg_lon;
    self.dAlt = v_up_fps;
    self.alt_ft += v_up_fps * dt;

    #CLAUDE+ 0.8.0: the ground stops a descent; the first contact after flight is recorded as a touchdown in self.touchdown
    if (floor_ft != nil) {
        var vu_td = self.v_up;                                            #CLAUDE+ 0.8.2.1: the sink rate before the ground stops it
        if (self.alt_ft < floor_ft) {
#CLAUDE-            if (!self.on_ground) {
#CLAUDE-                var sink = -self.v_up;
#CLAUDE-                self.touchdown = { sink_mps: sink, speed_mps: spd2, pitch: self.pitch, roll: self.roll, t: self.time or 0.0,
#CLAUDE-                                   hard: (sink > TOUCHDOWN_HARD_MPS) };
#CLAUDE-                print(sprintf("fSim: touchdown at %.1f m/s, sinking %.2f m/s, pitch %.1f, roll %.1f%s",
#CLAUDE-                              spd2, sink, self.pitch, self.roll, (sink > TOUCHDOWN_HARD_MPS) ? ": HARD LANDING" : ""));
#CLAUDE-            }
            self.alt_ft = floor_ft;
            if (self.v_up < 0.0) self.v_up = 0.0;
            self.dAlt = 0.0;
#CLAUDE-            self.speed = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north + self.v_up * self.v_up) / kts_to_mps;
            self.speed = math.sqrt(ea2 * ea2 + na2 * na2) / kts_to_mps;   #CLAUDE~ 0.12.0: airspeed
        }
#CLAUDE-        self.on_ground = (self.alt_ft <= floor_ft + GROUND_CONTACT_FT and self.v_up <= 0.01) ? 1 : 0;
        #CLAUDE+ 0.18.2: on a deck the height the model is drawn at between ticks rises and falls with the deck: its heave and pitch under the aircraft,
        #CLAUDE+ ground_rate_mps from carrier_follow_deck, and the slope of the pitching deck along the aircraft's run. With dAlt 0 the model stood still
        #CLAUDE+ between ticks and jumped to the deck's new height at each, 6 times a second, while FlightGear draws the ship moving smoothly.
        if (self.alt_ft <= floor_ft + GROUND_CONTACT_FT and (self["ground_rate_mps"] or 0.0) != 0.0)
            self.dAlt = (self.ground_rate_mps + carrier_rel_speed(self) * math.tan((self["deck_pitch"] or 0.0) * D2R)) * 3.28084;
        #CLAUDE~ 0.8.2.1: the touchdown is recorded when on_ground goes from 0 to 1. It was recorded only when a step ended below the ground, so a step
        #CLAUDE+ ending inside the GROUND_CONTACT_FT band set on_ground with no record, and the ground block then zeroed the sink rate.
#CLAUDE-        var og = (self.alt_ft <= floor_ft + GROUND_CONTACT_FT and self.v_up <= 0.01) ? 1 : 0;
        #CLAUDE~ 0.8.2.8: vertical speed and sink relative to the ground, which rises at ground_rate_mps; was self.v_up and -vu_td
        var g_rate = self["ground_rate_mps"] or 0.0;
#CLAUDE-        var og = (self.alt_ft <= floor_ft + GROUND_CONTACT_FT and self.v_up - g_rate <= 0.01) ? 1 : 0;
        #CLAUDE~ 0.8.2.9: on a downhill runway g_rate is negative while a rolling aircraft keeps v_up 0, so v_up - g_rate was positive and the test failed;
        #CLAUDE+ only a rising ground, a heaving deck, needs its rate here
        var og = (self.alt_ft <= floor_ft + GROUND_CONTACT_FT and self.v_up <= math.max(g_rate, 0.0) + 0.01) ? 1 : 0;
        if (og and !self.on_ground) {
#CLAUDE-            var sink = math.max(-vu_td, 0.0);
            var sink = math.max(g_rate - vu_td, 0.0);
            self.touchdown = { sink_mps: sink, sink_air_mps: math.max(-vu_td, 0.0), speed_mps: spd2, pitch: self.pitch, roll: self.roll, t: self.time or 0.0,
                               hard: (sink > TOUCHDOWN_HARD_MPS) };   #CLAUDE~ 0.8.2.8: sink_air_mps added
#CLAUDE-            print(sprintf("fSim: touchdown at %.1f m/s, sinking %.2f m/s, pitch %.1f, roll %.1f%s",
#CLAUDE-                          spd2, sink, self.pitch, self.roll, (sink > TOUCHDOWN_HARD_MPS) ? ": HARD LANDING" : ""));
            print(sprintf("fSim: touchdown at %.1f m/s, sinking %.2f m/s onto the ground (%.2f m/s through the air), pitch %.1f, roll %.1f%s",
                          spd2, sink, math.max(-vu_td, 0.0), self.pitch, self.roll, (sink > TOUCHDOWN_HARD_MPS) ? ": HARD LANDING" : ""));   #CLAUDE~ 0.8.2.8
        }
        self.on_ground = og;
    } else {
        self.on_ground = 0;
    }
};

########################## acrobatic manoeuvres ###########################



# Immelmann turn, 360 degree aileron roll and split-S, each a complete state machine in its own
# update function (self.manoeuvre.update), in the same style as update_loop_target.
# Only small primitives are shared (load-factor -> attitude target, roll stepper, entry and
# recovery helpers); no manoeuvre is built by chaining another.
#
#

########################## shared primitives ###########################

# Put the attitude in canonical form (|pitch| <= 90) and make the normal holds continue from it.
# The property-tree output (canonical_euler) is identical before and after.
var normalise_attitude = func(self) {
    if (math.abs(self.pitch) > 90.0) {
        self.pitch = wrap180(180.0 - self.pitch);
        self.hdg   = wrap360(self.hdg + 180.0);
        self.roll  = wrap180(self.roll + 180.0);
    }
    self.tgt_pitch = self.pitch;
    self.tgt_roll  = self.roll;
};

# For manoeuvres that reverse heading: normalise, then steer to the exact reversed heading
# (entry heading + 180; the roll leaves the path 1-4 degrees off) and hold the new altitude.
var finish_reversal = func(self, hdg_target) {
    normalise_attitude(self);
    self.tgt_heading     = hdg_target;
    self.tgt_altitude_ft = self.alt_ft;
};

########################## v_stall_1g ###########################
var v_stall_1g = func(self) {
    var rho = air_density(self.alt_ft * 0.3048);
    return math.sqrt(2.0 * weight_N / (rho * self.perf.wing_area_m2 * CL_MAX * cl_mult_now(self))); # in mps   #CLAUDE~ 0.8.0: times the flap lift multiplier
};

# Angle of attack (rad) giving load factor n_cmd along body-up, allowing for the thrust and
# drag component normal to the flight path (using last tick's alpha).
var alpha_for_load = func(self, n_cmd, qS) {
    var a_prev = (self.alpha_deg or 0.0) * D2R;
    var axial  = thrust_now(self) - (self.drag_N or 0.0);   #CLAUDE~ 0.24.0: was throttle x thrust_available
    var CL_req = (n_cmd * weight_N - axial * math.sin(a_prev)) / math.max(qS, 1.0);
    return math.clamp((CL_req / cl_mult_now(self) - C_L_vmax) / CL_ALPHA, 0.9 * A_STALL_NEG, 0.9 * A_STALL_POS);   #CLAUDE~ 0.8.0: CL_req divided by the flap lift multiplier
};

# The aircraft-frame alpha is about (pitch - path angle)*cos(roll). Invert that for the
# pitch offset to command: tan(delta) = tan(alpha) / cos(roll), with |cos| floored near knife edge.
var delta_for_alpha = func(a, phi) {
    var c  = math.cos(phi);
    var sg = (c < 0.0) ? -1.0 : 1.0;
    return math.atan2(sg * math.sin(a), math.cos(a) * math.max(math.abs(c), 0.25));
};

# Command a body-axis load factor: sets tgt_pitch = path angle + offset + rate feed-forward.
var command_load = func(self, v, n_cmd, lead_deg) {
    var rho = air_density(self.alt_ft * 0.3048);
    var qS  = 0.5 * rho * v * v * self.perf.wing_area_m2;
    var n_stall = 0.85 * qS * CL_MAX * cl_mult_now(self) / weight_N;   #CLAUDE~ 0.8.0: times the flap lift multiplier
    var n_pos = math.min(0.9 * (self.perf["n_max_pos"] or 6.0), n_stall);
    var n_neg = math.min(0.9 * math.abs(self.perf["n_max_neg"] or 3.0), n_stall);
    n_cmd = math.clamp(n_cmd, -n_neg, n_pos);

    var a_req = alpha_for_load(self, n_cmd, qS);
    var delta = delta_for_alpha(a_req, self.roll * D2R);
    self.tgt_pitch = wrap180((self["gamma_ctl_deg"] or self.gamma_deg or 0.0) + delta * R2D + lead_deg);   #CLAUDE~ 0.18.1: gamma_ctl_deg
    return n_cmd;
};

# Command a path curvature rate gdot (rad/s, + = path rotating upward, in the vertical plane).
# Required lift along the path normal is W*cos(gamma) + m*V*gdot.
#   steady (roll 0 or 180): n = X / cos(roll)
#   rolling:                n = 2 cos(roll) X   (barrel schedule: net vertical impulse over the
#                                                roll equals that of 1 g steady flight)
var command_path = func(self, v, gdot, rolling, dt, use_lead = 1) {
    var c = math.cos(self.roll * D2R);
    var X = v * gdot / g + math.cos((self["gamma_ctl_deg"] or self.gamma_deg or 0.0) * D2R);   #CLAUDE~ 0.18.1: gamma_ctl_deg
    var n = 0.0;
    if (rolling) {
        n = 2.0 * c * X;
    } else {
        if (math.abs(c) < 0.3) c = (c < 0.0) ? -0.3 : 0.3;
        n = X / c;
    }
    return command_load(self, v, n, use_lead ? gdot * dt * R2D : 0.0);
};

# Normal flight until the entry conditions are met. Returns 1 ready, 0 waiting, -1 timed out.
var run_entry = func(self, m, dt) {
    update_roll_target(self, dt);
    update_pitch_target(self, dt);
    hold_speed(self, m.entry_speed);
    var v = self.speed * kts_to_mps;
    if (math.abs(v - m.entry_speed) < 5.0
        and math.abs(self.gamma_deg or 0.0) < 3.0
        and math.abs(self.roll) < 3.0) return 1;
    if (m.t > 120.0) {
        print(sprintf("%s cancelled: entry conditions not met in 120 s (speed %.0f m/s, entry_speed %.0f m/s)",
                      m.name, v, m.entry_speed));
        return -1;
    }
    return 0;
};

# Flight-path recovery to level. Unlike the altitude-hold pitch law (which commands an attitude
# and so deepens a stall as the path falls away) this commands path curvature with the angle of
# attack capped, so a slow aircraft trades height for speed.
var recover_level = func(self, dt, v_hold) {
    update_roll_target(self, dt);
    hold_speed(self, v_hold);
    var v   = math.max(self.speed * kts_to_mps, 0.5 * v_stall_1g(self));
#CLAUDE-    var v_h = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
    var v_h = air_vh(self);   #CLAUDE~ 0.12.0: horizontal airspeed for the path angle; gamma_deg is now through the air
    var vs  = (self.tgt_altitude_ft - self.alt_ft) / 3.28084 * 0.1;
    vs = math.clamp(vs, -self.perf.descent_rate * 0.00508, self.perf.climb_rate * 0.00508);
    var gcmd = math.atan2(vs, math.max(v_h, 1.0));
    if (v < 1.25 * v_stall_1g(self)) gcmd = math.min(gcmd, -8.0 * D2R);   # slow: unload and dive
    var gdot = math.clamp(0.8 * (gcmd - (self.gamma_deg or 0.0) * D2R), -0.5, 0.5);
    return command_path(self, v, gdot, 0, dt);
};

var recovered = func(self, m) {
    var ok = math.abs(self.gamma_deg or 0.0) < 3.0
         and math.abs(wrap180(self.pitch)) < 10.0
         and self.speed * kts_to_mps > math.max(1.25 * v_stall_1g(self), 0.8 * m.entry_speed);
    return (m.t > 3.0 and ok) or m.t > 45.0;
};

# Roll stepper A: roll through `total` degrees from where it started (any amount up to 360).
# Returns degrees remaining.
var step_roll = func(self, m, dt, total) {
    m.roll_swept += m.dir * wrap180(self.roll - m.roll_prev);
    m.roll_prev = self.roll;
    var remaining = total - m.roll_swept;
    var rr   = self.aerobatic ? (self.perf["max_roll_rate_aero"] or 90.0) : self.perf.max_roll_rate;
    var step = math.min(math.min(m.roll_rate, rr) * dt, math.max(remaining, 0.0));
    self.tgt_roll = wrap180(self.roll + m.dir * step);
    return remaining;
};

# Roll stepper B: roll in direction m.dir to an absolute roll angle (e.g. 180 = inverted),
# whatever the starting bank. Returns degrees remaining.
var step_roll_to = func(self, m, dt, target) {
    var remaining = wrap360(m.dir * (target - self.roll));
    if (remaining > 350.0) remaining = 0.0;
    var rr   = self.aerobatic ? (self.perf["max_roll_rate_aero"] or 90.0) : self.perf.max_roll_rate;
    var step = math.min(math.min(m.roll_rate, rr) * dt, remaining);
    self.tgt_roll = wrap180(self.roll + m.dir * step);
    return remaining;
};

####################### 2. aileron roll ###########################
# From steady flight: roll 360 degrees about the aircraft axis at the commanded rate, holding
# the path roughly straight with the barrel load schedule n = 2 cos(roll) cos(gamma) (positive
# load while upright, pushing while inverted). Heading and altitude holds then resume.
# Phases: entry -> roll -> recover.
#
# opts: direction ("right"/"left", default right), roll_rate (deg/s, default max_roll_rate_aero),
#       entry_speed (m/s, default current speed), immediate (1 = skip the entry phase)

var start_aileron_roll = func(self, opts = nil) {
    opts = opts or {};
    var v   = self.speed * kts_to_mps;
    var imm = opts["immediate"] or 0;
    self.manoeuvre = {
        name: "aileron_roll", phase: imm ? "roll" : "entry", t: 0.0,
        entry_speed: opts["entry_speed"] or v,
        dir: (opts["direction"] == "left") ? -1.0 : 1.0,
        roll_rate: opts["roll_rate"] or (self.perf["max_roll_rate_aero"] or 90.0),
        roll_swept: 0.0, roll_prev: self.roll, stall_t: 0.0,
        update: update_aileron_roll_target
    };
    if (imm) self.aerobatic = 1;
    return self.manoeuvre;
};

####################### update_aileron_roll_target ###########################
var update_aileron_roll_target = func(self, dt) {
    var m = self.manoeuvre;
    var v = self.speed * kts_to_mps;
    m.t += dt;

    if (m.phase == "entry") {
        var r = run_entry(self, m, dt);
        if (r == 1) {
            m.phase = "roll";  m.t = 0.0;
            m.roll_swept = 0.0;  m.roll_prev = self.roll;  m.stall_t = 0.0;
            self.aerobatic = 1;
        } else if (r < 0) {
            self.manoeuvre = nil;
        }
        return;
    }

    if (m.phase == "roll") {
        hold_speed(self, m.entry_speed);
        command_path(self, v, 0.0, 1, dt);
        var remaining = step_roll(self, m, dt, 360.0);
        if (self.stalled) m.stall_t += dt; else m.stall_t = 0.0;
        if (remaining <= 1.0 or m.stall_t > 1.0 or m.t > 30.0) {
            m.phase = "recover";
            m.t = 0.0;
        }
        return;
    }

    if (m.phase == "recover") {
        update_roll_target(self, dt);
        update_pitch_target(self, dt);
        hold_speed(self, m.entry_speed);
        if (m.t > 2.0 and math.abs(wrap180(self.roll)) < 3.0
            and math.abs(self.gamma_deg or 0.0) < 3.0) {
            self.manoeuvre = nil;
            self.aerobatic = 0;
        }
        return;
    }
};

########################### 1. Immelmann ###########################
# Half loop up (constant pitch rate, as the loop), then a 180 degree roll to upright started
# roll_lead_deg before the path reaches inverted, ending level and upright with the heading
# reversed and the height gained. Phases: entry -> pull -> roll -> recover.
#
# The roll is made at the top, near stall speed, so energy decides feasibility. start_immelmann
# predicts the top speed (within about 5 kt against the logs) and refuses if it would be below
# 1.1 x the 1 g stall speed there (opts.force = 1 overrides).
#
# opts: entry_speed (m/s, default 0.97*max_speed), n_bottom (default min(5, 0.9*n_max_pos):
#       a tighter loop reaches the top with more speed), roll_lead_deg (default 20),
#       direction ("right"/"left"), roll_rate, force

########################### predict_loop_top ###########################
# Predicts the top-of-loop state of the constant-pitch-rate half loop (same law and force model
# as the manoeuvre). Returns { v, h, ok }: speed (m/s) and height gain (m) where the path angle
# reaches gm_end (default 160 degrees, the Immelmann roll point; pass PI for the top of a full
# loop), and ok = 1 only if it got there. If the speed falls below half the 1 g stall speed
# on the way, the aircraft stalls out of the manoeuvre: ok = 0 and the values are not a top state.

var predict_loop_top = func(self, v0, n_bottom, gm_end = nil) {
    var S = self.perf.wing_area_m2;
    var n_cap = 0.9 * (self.perf["n_max_pos"] or 6.0);
    var q = g * (n_bottom - 1.0) / v0;
    var goal = gm_end or (PI - 0.35);
    var v_floor = 0.5 * v_stall_1g(self);
    var dt = 0.05;
    var v = v0;  var gm = 0.0;  var h = 0.0;  var t = 0.0;  var ok = 0;
    while (t < 90.0) {
        var rho = air_density(self.alt_ft * 0.3048 + h);
        var qS  = 0.5 * rho * v * v * S;
        var n   = math.min(v * q / g + math.cos(gm),
                           math.min(n_cap, 0.85 * qS * CL_MAX / weight_N));
        var CL  = n * weight_N / math.max(qS, 1.0);
        var al  = (CL - C_L_vmax) / CL_ALPHA;
        var D   = qS * (C_D0 + K_IND * CL * CL);
        var Ta  = thrust_at(self, v, rho);
        # lift is perpendicular to the velocity (physics v2): only drag and thrust act along it
        v += ((Ta - D) * math.cos(al) / self.perf.mass_kg - g * math.sin(gm)) * dt;
        if (v < v_floor) {
            v = v_floor;
            break;
        }
        h += v * math.sin(gm) * dt;
        gm += g * (n - math.cos(gm)) / math.max(v, v_floor) * dt;
        t += dt;
        if (gm >= goal) {
            ok = 1;
            break;
        }
    }
    return { v: v, h: h, ok: ok };
};


########################### start_immelmann ###########################
#CLAUDE+ 0.11.0: the loop and the Immelmann ramp the pull load up from 1 g at onset g/s, opts onset; the split-S already did. A step to the full
#CLAUDE+ load overshot: the F-15 Immelmann pulled 6.82 g for one tick against 5.4 g commanded, the loop about 10 percent.
var LOAD_ONSET_GPS = 6.0;   # g/s  default load onset rate for the loop and Immelmann pulls

var start_immelmann = func(self, opts = nil) {
    opts = opts or {};
    var v_e = opts["entry_speed"] or (0.97 * self.perf.max_speed_mps);
    var n_b = opts["n_bottom"] or math.min(5.0, 0.9 * (self.perf["n_max_pos"] or 6.0));

    if (!opts["force"]) {
        var pr    = predict_loop_top(self, v_e, n_b, PI - 0.35);
        var probe = { alt_ft: self.alt_ft + pr.h / 0.3048, perf: self.perf };
        var vs    = v_stall_1g(probe);
        if (!pr.ok) {
            print(sprintf("Immelmann refused: the predicted half loop stalls before the top (speed falls to %.0f kt)",
                          pr.v / kts_to_mps));
            return nil;
        }
        if (pr.v < 1.1 * vs) {
            print(sprintf("Immelmann refused: predicted top speed %.0f kt is below 1.1 x the %.0f kt stall speed there",
                          pr.v / kts_to_mps, vs / kts_to_mps));
            return nil;
        }
    }

    self.manoeuvre = {
        name: "immelmann", phase: "entry", t: 0.0,
        entry_speed: v_e, n_bottom: n_b,
        onset: opts["onset"] or LOAD_ONSET_GPS,   #CLAUDE+ 0.11.0
        roll_lead_deg: opts["roll_lead_deg"] or 20.0,
        dir: (opts["direction"] == "left") ? -1.0 : 1.0,
        roll_rate: opts["roll_rate"] or (self.perf["max_roll_rate_aero"] or 90.0),
        swept: 0.0, gamma_prev: 0.0, q_loop: 0.0, hdg0: self.hdg,
        roll_swept: 0.0, roll_prev: 0.0, stall_t: 0.0,
        update: update_immelmann_target
    };
    return self.manoeuvre;
};

var update_immelmann_target = func(self, dt) {
    var m = self.manoeuvre;
    var v = self.speed * kts_to_mps;
    m.t += dt;

    if (m.phase == "entry") {
        var r = run_entry(self, m, dt);
        if (r == 1) {
            m.phase = "pull";  m.t = 0.0;
            m.hdg0 = self.hdg;
            m.swept = 0.0;  m.gamma_prev = self.gamma_deg;
            m.q_loop = g * (m.n_bottom - 1.0) / v;                 # rad/s, held constant
            self.aerobatic = 1;
        } else if (r < 0) {
            self.manoeuvre = nil;
        }
        return;
    }

    if (m.phase == "pull") {
        self.tgt_roll = 0.0;
        hold_speed(self, m.entry_speed);
#CLAUDE-        command_path(self, v, m.q_loop, 0, dt);
        var ramp = math.min(1.0, m.onset * m.t / math.max(m.n_bottom - 1.0, 0.1));   #CLAUDE~ 0.11.0: the path rate rises with the load, from 1 g at onset g/s
        command_path(self, v, m.q_loop * ramp, 0, dt);
        m.swept += wrap180(self.gamma_deg - m.gamma_prev);
        m.gamma_prev = self.gamma_deg;
        if (m.swept >= 180.0 - m.roll_lead_deg or m.t > 60.0) {
            m.phase = "roll";  m.t = 0.0;
            m.roll_swept = 0.0;  m.roll_prev = self.roll;
        }
        return;
    }

    if (m.phase == "roll") {
        hold_speed(self, m.entry_speed);
        # keep curving toward inverted level (gamma = 180) while rolling
        var err  = wrap180(180.0 - self.gamma_deg) * D2R;
        var gdot = math.clamp(0.8 * err, -m.q_loop, m.q_loop);
        command_path(self, v, gdot, 1, dt);
        var remaining = step_roll_to(self, m, dt, 180.0);
        if (remaining <= 1.0 or m.t > 30.0) {
            finish_reversal(self, wrap360(m.hdg0 + 180.0));
            m.phase = "recover";
            m.t = 0.0;
        }
        return;
    }

    if (m.phase == "recover") {
        recover_level(self, dt, m.entry_speed);
        if (recovered(self, m)) {
            self.manoeuvre = nil;
            self.aerobatic = 0;
        }
        return;
    }
};

########################## 3. split-S ###########################
# Half roll to inverted, then a half loop downward (constant load factor, with the onset
# ramped and the path angle captured smoothly at the end), ending level and upright with the
# heading reversed and the height lost. Phases: entry -> roll -> pull -> recover.
#
# The height loss is large, so start_split_s predicts it with a planar integration of the pull
# and refuses if the aircraft is too low (checked against the Spitfire log: predicted 3640 ft
# raw, 4370 ft with the 1.2 margin, against 3440 ft flown). opts.force = 1 overrides. The pull law pulls at maximum load once below floor_ft.
#
# opts: n_pull (g, default 4), entry_speed (m/s, default current speed), direction
#       ("right"/"left", default = the shorter way to inverted), immediate (1 = start the
#       roll at once from any attitude, e.g. a banked turn), ground_ft (default 0),
#       clearance_ft (default 1000), onset (g/s, default 6), roll_rate, force

########################## predict_split_s_loss ###########################
var predict_split_s_loss = func(self, v0, n_pull) {
    var S = self.perf.wing_area_m2;
    var m = self.perf.mass_kg;
    var n_cap = 0.9 * (self.perf["n_max_pos"] or 6.0);
    var dt = 0.05;
    var v_floor = 0.5 * v_stall_1g(self);
    var v = v0;  var gp = 0.0;  var loss = 0.0;  var t = 0.0;
    while (gp < PI - 0.05 and t < 90.0) {
        var rho = air_density(self.alt_ft * 0.3048 - loss);
        var qS  = 0.5 * rho * v * v * S;
        var n   = math.min(n_pull, math.min(n_cap, 0.85 * qS * CL_MAX / weight_N));
        var CL  = n * weight_N / math.max(qS, 1.0);
        var al  = (CL - C_L_vmax) / CL_ALPHA;
        var D   = qS * (C_D0 + K_IND * CL * CL);
        gp   += g * (n + math.cos(gp)) / math.max(v, v_floor) * dt;
        v    += (-D * math.cos(al) / m + g * math.sin(gp)) * dt;       # idle thrust in the dive
        loss += v * math.sin(gp) * dt;
        t += dt;
    }
    var rr = self.perf["max_roll_rate_aero"] or 90.0;
    return 1.2 * loss + 0.25 * g * (180.0 / rr) * (180.0 / rr);     # margin + half-roll sink
};

########################## start_split_s ###########################
var start_split_s = func(self, opts = nil) {
    opts = opts or {};
    var v0     = self.speed * kts_to_mps;
    var n_pull = opts["n_pull"] or 4.0;
    var ground_ft    = opts["ground_ft"] or 0.0;
    var clearance_ft = opts["clearance_ft"] or 1000.0;

    if (!opts["force"]) {
        var loss  = predict_split_s_loss(self, v0, n_pull);
        var avail = (self.alt_ft - ground_ft - clearance_ft) * 0.3048;
        if (loss > avail) {
            print(sprintf("Split-S refused: needs about %.0f ft, only %.0f ft available",
                          loss / 0.3048, avail / 0.3048));
            return nil;
        }
    }

    var d = opts["direction"];
    var dir = (d == "left") ? -1.0 : ((d == "right") ? 1.0 : ((self.roll < 0.0) ? -1.0 : 1.0));
    var imm = opts["immediate"] or 0;

    self.manoeuvre = {
        name: "split_s", phase: imm ? "roll" : "entry", t: 0.0,
        entry_speed: opts["entry_speed"] or v0,
        n_pull: n_pull, onset: opts["onset"] or 6.0,
        exit_deg: 3.0, k_capture: 1.2,
        floor_ft: ground_ft + clearance_ft,
        dir: dir,
        roll_rate: opts["roll_rate"] or (self.perf["max_roll_rate_aero"] or 90.0),
        roll_swept: 0.0, roll_prev: self.roll,
        swept: 0.0, gamma_prev: 0.0, stall_t: 0.0, hdg0: self.hdg,
        update: update_split_s_target
    };
    if (imm) self.aerobatic = 1;
    return self.manoeuvre;
};

########################## update_split_s_target ###########################
var update_split_s_target = func(self, dt) {
    var m   = self.manoeuvre;
    var v   = self.speed * kts_to_mps;
    var gam = (self.gamma_deg or 0.0) * D2R;
    m.t += dt;

    if (m.phase == "entry") {
        var r = run_entry(self, m, dt);
        if (r == 1) {
            m.phase = "roll";  m.t = 0.0;
            m.hdg0 = self.hdg;
            m.roll_swept = 0.0;  m.roll_prev = self.roll;
            self.aerobatic = 1;
        } else if (r < 0) {
            self.manoeuvre = nil;
        }
        return;
    }

    if (m.phase == "roll") {
        hold_speed(self, m.entry_speed);
        command_path(self, v, 0.0, 1, dt);
        var remaining = step_roll_to(self, m, dt, 180.0);
        if (remaining <= 1.0 or m.t > 30.0) {
            m.phase = "pull";  m.t = 0.0;
            m.swept = 0.0;  m.gamma_prev = self.gamma_deg;
        }
        return;
    }

    if (m.phase == "pull") {
        self.tgt_roll = (self.roll < 0.0) ? -180.0 : 180.0;      # hold inverted
        hold_speed(self, m.entry_speed);

        # Target load factor, ramped up from the -1 g needed to hold inverted level flight.
        var c    = math.cos(self.roll * D2R);                    # about -1
        var rem  = (180.0 - m.swept) * D2R;                      # path rotation still to go
        var n_t  = math.min(m.n_pull, -1.0 + m.onset * m.t);
        if (self.alt_ft < m.floor_ft) n_t = 99.0;                # low: pull as hard as allowed
        # path rotation rate that gives n_t (negative: path rotating downward), captured smoothly
        var gdot = g * (n_t * c - math.cos(gam)) / math.max(v, 0.5 * v_stall_1g(self));
        gdot = math.max(gdot, -m.k_capture * rem);
        command_path(self, v, gdot, 0, dt);

        m.swept += wrap180(m.gamma_prev - self.gamma_deg);       # path angle decreasing
        m.gamma_prev = self.gamma_deg;
        if (180.0 - m.swept <= m.exit_deg or m.t > 60.0) {
            finish_reversal(self, wrap360(m.hdg0 + 180.0));
            m.phase = "recover";
            m.t = 0.0;
        }
        return;
    }

    if (m.phase == "recover") {
        recover_level(self, dt, m.entry_speed);
        if (recovered(self, m)) {
            self.manoeuvre = nil;
            self.aerobatic = 0;
        }
        return;
    }
};


########################## start_loop ###########################
# Phases: entry (normal flight to entry speed) -> pull (loop) -> recover (normal hold) -> done.
#
# Pull law: choose a constant pitch rate q so that the radius stays roughly constant.
# In the vertical plane  V * dgamma/dt = g * (n - cos(gamma)),  so for dgamma/dt = q:
#     n_cmd = V*q/g + cos(gamma)         (high at the bottom, lower at the top)
# The lift needed for n_cmd gives the angle of attack, and the attitude target is
#     pitch_target = gamma + alpha_required
# so attitude follows the flight path rather than running ahead of it.

#CLAUDE~ 0.3.0: new. Loop entry speed (m/s) and design load factor at the bottom: the aircraft profile if it sets
#CLAUDE+ loop_entry_speed_mps / loop_n_bottom, otherwise 0.97 x max speed and min(5, 0.9 x n_max_pos).
var loop_defaults = func(self) {
    return {
        v: self.perf["loop_entry_speed_mps"] or (0.97 * self.perf.max_speed_mps),
        n: self.perf["loop_n_bottom"] or math.min(5.0, 0.9 * (self.perf["n_max_pos"] or 6.0))
    };
};

#CLAUDE~ 0.3.0: new. A loop passes the top at low g, so its top speed may be below the 1 g stall speed (Spitfire loop: 0.86 x, fine);
#CLAUDE+ well below that the aircraft stalls out (fkdr1 loop: 0.19 x, tail slide). A profile can override with loop_min_top_ratio.
var LOOP_MIN_TOP_RATIO = 0.7;

var start_loop = func(self, opts = nil) {
    opts = opts or {};
    var d   = loop_defaults(self);   #CLAUDE~ 0.3.0: profile defaults, see loop_defaults
    var v_e = opts["entry_speed"] or d.v;
    var n_b = opts["n_bottom"] or d.n;

    if (!opts["force"]) {
        var pr    = predict_loop_top(self, v_e, n_b, PI);
        var probe = { alt_ft: self.alt_ft + pr.h / 0.3048, perf: self.perf };
        var vs    = v_stall_1g(probe);
        if (!pr.ok) {
            print(sprintf("Loop refused: predicted top speed %.0f kt is below the %.0f kt stall speed there",
                          pr.v / kts_to_mps, vs / kts_to_mps));
            return nil;
        }
        var min_ratio = self.perf["loop_min_top_ratio"] or LOOP_MIN_TOP_RATIO;   #CLAUDE~ 0.3.0: a profile can override the default
        if (pr.v < min_ratio * vs) {   #CLAUDE~ 0.3.0: new rule
            print(sprintf("Loop refused: predicted top speed %.0f kt is below %.2f x the %.0f kt stall speed there",
                          pr.v / kts_to_mps, min_ratio, vs / kts_to_mps));
            return nil;
        }
    }

    self.manoeuvre = {
        name: "loop", phase: "entry", t: 0.0,
        entry_speed: v_e,                                    # m/s
        n_bottom:    n_b,                                    # design load factor at the bottom
        exit_deg:    opts["exit_deg"] or 3.0,             # hand back to normal control this far from 360
        onset:       opts["onset"] or LOAD_ONSET_GPS,       #CLAUDE+ 0.11.0: g/s, load onset rate of the pull
        floor_ft:    opts["floor_ft"] or (self.alt_ft - 1000.0),
        swept: 0.0, gamma_prev: 0.0, stall_t: 0.0, q_loop: 0.0,
        update: update_loop_target
    };
    return self.manoeuvre;
};

########################## update_loop_target ###########################
var update_loop_target = func(self, dt) {
    var m   = self.manoeuvre;
    var v   = self.speed * kts_to_mps;
    var gam = (self.gamma_deg or 0.0) * D2R;
    m.t += dt;

    if (m.phase == "entry") {
        update_roll_target(self, dt);
        update_pitch_target(self, dt);
        hold_speed(self, m.entry_speed);
        var ready = math.abs(v - m.entry_speed) < 5.0
                and math.abs(self.gamma_deg or 0.0) < 2.0
                and math.abs(self.roll) < 3.0;
        if (ready) {
            m.phase = "pull";
            m.t = 0.0;
            m.swept = 0.0;
            m.gamma_prev = self.gamma_deg;
            m.q_loop = g * (m.n_bottom - 1.0) / v;           # rad/s
            self.aerobatic = 1;
        } else if (m.t > 120.0) {
            self.manoeuvre = nil;                              # could not reach entry conditions
        }
        return;
    }

    if (m.phase == "pull") {
        self.tgt_roll = 0.0;                                   # wings level in the loop plane
        hold_speed(self, m.entry_speed);

        var rho = air_density(self.alt_ft * 0.3048);
        var qS  = 0.5 * rho * v * v * self.perf.wing_area_m2;
        var n_stall = 0.85 * qS * CL_MAX / weight_N;
        var n_allow = math.min(0.9 * (self.perf["n_max_pos"] or 6.0), n_stall);

        var n_cmd = v * m.q_loop / g + math.cos(gam);
        n_cmd = math.min(n_cmd, 1.0 + m.onset * m.t);   #CLAUDE+ 0.11.0: ramped onset
        n_cmd = math.min(n_cmd, n_allow);
        if (self.alt_ft < m.floor_ft and m.swept > 180.0) n_cmd = n_allow;   # low on the way down

        # lift needed, allowing for the thrust and drag component normal to the path
        var a_prev = (self.alpha_deg or 0.0) * D2R;
        var axial  = thrust_now(self) - (self.drag_N or 0.0);   #CLAUDE~ 0.24.0
        var CL_req = (n_cmd * weight_N - axial * math.sin(a_prev)) / math.max(qS, 1.0);
        var a_req  = math.clamp((CL_req - C_L_vmax) / CL_ALPHA, -0.1, 0.9 * A_STALL_POS);

        self.tgt_pitch = wrap180(self.gamma_deg + a_req * R2D);

        m.swept += wrap180(self.gamma_deg - m.gamma_prev);
        m.gamma_prev = self.gamma_deg;
        if (self.stalled) m.stall_t += dt; else m.stall_t = 0.0;

        if (m.swept >= 360.0 - m.exit_deg or m.stall_t > 1.0) {
            m.phase = "recover";
            m.t = 0.0;
        }
        return;
    }

    if (m.phase == "recover") {
        update_roll_target(self, dt);
        update_pitch_target(self, dt);
        hold_speed(self, m.entry_speed);
        if (m.t > 3.0
            and math.abs(wrap180(self.gamma_deg or 0.0)) < 3.0
            and math.abs(wrap180(self.pitch)) < 10.0) {
            self.manoeuvre = nil;
            self.aerobatic = 0;
        }
        return;
    }
};

########################## canonical_euler ###########################
# Equivalent canonical Euler angles with |pitch| <= 90 (pitch > 90 equals pitch 180-p with
# heading+180 and roll+180). Use for the property tree if the model misbehaves beyond 90.

#CLAUDE+ 0.26.5: the rates the animation manager extrapolates the model's heading, pitch and roll by between ticks, deg/s: within ANIM_VERT_DEG of
#CLAUDE+ the vertical none. There heading and roll turn about nearly the same axis, so either can jump by up to 180 deg in a tick while the aircraft
#CLAUDE+ hardly moves; extrapolated from those rates, the model spun in the frames between ticks, seen from a fixed camera at a hammerhead's pivot
var anim_rates = func(s, o) {
    if (math.abs(o.pitch) > 90.0 - ANIM_VERT_DEG) return [0.0, 0.0, 0.0];
    return [s.dHdg, o.sgn * s.dPitch, s.dRoll];
};

var ANIM_VERT_DEG = 15.0;   #CLAUDE+ 0.26.5: deg  within this of the vertical the model is not extrapolated between ticks; the head camera's heading comes from its top
var canonical_euler = func(s) {
    var p = s.pitch;  var h = s.hdg;  var r = s.roll;  var sgn = 1.0;
    if (math.abs(p) > 90.0) {
        p = wrap180(180.0 - p);
        h = wrap360(h + 180.0);
        r = wrap180(r + 180.0);
        sgn = -1.0;
    }
    return { hdg: h, pitch: p, roll: r, sgn: sgn };
};



########################## run_flight_physics ###########################
# One step per tick of the measured elapsed sim time. Late ticks are capped at MAX_DT (after a
# hitch or pause the state does not try to catch up). MAX_SUBSTEP splits a tick into equal
# sub-steps of at most that size, running the whole control + orientation + force loop each
# time; 0.25 means never (one step). With the energy-consistent velocity update this is not
# needed for accuracy; lower it (0.05) only if profiling shows spare time and you want the
# controller discretisation error smaller too.

var MAX_SUBSTEP = 0.25;
var MAX_DT      = 0.25;

########################## reference tracking (0.7.0) ###########################
#CLAUDE+ Target: a hash { lat, lon, alt_ft, hdg, spd_kt } (a snapshot, moved at constant velocity by dead reckoning) or the property path of an
#CLAUDE+ AI object, e.g. "/ai/models/ship[0]" (read each call). make_reference turns either into a record; reference_state(t) gives the present state.
#CLAUDE+ All distances below are metres east (e) / north (n) in a flat local frame, using m_per_deg_lat / m_per_deg_lon.
var REFERENCE_MAX_KT        = 40.0;     # references faster than this are refused by check_reference (option target_max_kt)
var REFERENCE_STATIONARY_KT = 2.0;      # at or below this the target counts as stationary (option stationary_kt)

var sim_time = func { return getprop("/sim/time/elapsed-sec") or 0.0; };

var local_en = func(ref_lat, ref_lon, lat, lon) {
    return { e: (lon - ref_lon) * m_per_deg_lon, n: (lat - ref_lat) * m_per_deg_lat };
};
var lat_lon_at = func(ref_lat, ref_lon, e, n) {
    return { lat: ref_lat + n / m_per_deg_lat, lon: ref_lon + e / m_per_deg_lon };
};

# Own position: the model's position nodes (integrated by the animation manager), altitude from the state.
var own_position = func(self) {
    return { lat: latNode.getValue() or self.lat, lon: lonNode.getValue() or self.lon, alt_ft: self.alt_ft };
};

var make_reference = func(spec) {
    if (spec == nil) return nil;
    if (typeof(spec) == "hash" and spec["t0"] != nil) return spec;   #CLAUDE+ 0.9.0: already a reference, kept with its start time and offset
    if (typeof(spec) == "hash" and spec["path"] != nil) return { path: spec.path, off: spec["off"], t0: sim_time() };   #CLAUDE+ 0.9.0: AI path with an offset
    if (typeof(spec) == "hash") {
        if (spec["lat"] == nil or spec["lon"] == nil) {
            print("Target needs lat and lon");
            return nil;
        }
#CLAUDE-        return { path: nil, lat: spec["lat"], lon: spec["lon"], alt_ft: spec["alt_ft"] or 0.0,
#CLAUDE-                 hdg: spec["hdg"] or 0.0, spd_kt: spec["spd_kt"] or 0.0, t0: sim_time() };
        return { path: nil, lat: spec["lat"], lon: spec["lon"], alt_ft: spec["alt_ft"] or 0.0,
                 hdg: spec["hdg"] or 0.0, spd_kt: spec["spd_kt"] or 0.0, t0: sim_time(), off: spec["off"] };   #CLAUDE~ 0.9.0: off
    }
    return { path: spec, t0: sim_time() };
};

# Present reference state { lat, lon, alt_ft, hdg, spd_kt }, or nil when an AI object is missing or not valid.
var reference_state = func(t, now = nil) {
    if (t == nil) return nil;
    if (t.path != nil) {
        var p = t.path;
        var valid = getprop(p ~ "/valid");
        var lat = getprop(p ~ "/position/latitude-deg");
        var lon = getprop(p ~ "/position/longitude-deg");
        if (lat == nil or lon == nil or (valid != nil and !valid)) return nil;
        var spd = getprop(p ~ "/velocities/true-airspeed-kt");
        if (spd == nil) spd = getprop(p ~ "/velocities/speed-kts");
#CLAUDE-        return { lat: lat, lon: lon, alt_ft: getprop(p ~ "/position/altitude-ft") or 0.0,
#CLAUDE-                 hdg: getprop(p ~ "/orientation/true-heading-deg") or 0.0, spd_kt: spd or 0.0 };
        return reference_offset(t, { lat: lat, lon: lon, alt_ft: getprop(p ~ "/position/altitude-ft") or 0.0,
                 hdg: getprop(p ~ "/orientation/true-heading-deg") or 0.0, spd_kt: spd or 0.0 });   #CLAUDE~ 0.9.0: reference_offset
    }
    if (now == nil) now = sim_time();
    var d  = (now - t.t0) * t.spd_kt * kts_to_mps;
    var h  = t.hdg * D2R;
    var ll = lat_lon_at(t.lat, t.lon, d * math.sin(h), d * math.cos(h));
#CLAUDE-    return { lat: ll.lat, lon: ll.lon, alt_ft: t.alt_ft, hdg: t.hdg, spd_kt: t.spd_kt };
    return reference_offset(t, { lat: ll.lat, lon: ll.lon, alt_ft: t.alt_ft, hdg: t.hdg, spd_kt: t.spd_kt });   #CLAUDE~ 0.9.0: reference_offset
};

#CLAUDE+ 0.9.0: a point fixed to a moving reference: t.off = { fwd_m, right_m, up_ft } from its origin, forward along its heading and to its right.
#CLAUDE+ The point moves with the reference; its heading and speed are the reference's. Used for the aim point on a carrier deck.
var reference_offset = func(t, s) {
    var o = t["off"];
    if (o == nil) return s;
    var h  = s.hdg * D2R;
    var fw = o["fwd_m"] or 0.0;  var rt = o["right_m"] or 0.0;
    var ll = lat_lon_at(s.lat, s.lon, fw * math.sin(h) + rt * math.cos(h), fw * math.cos(h) - rt * math.sin(h));
    return { lat: ll.lat, lon: ll.lon, alt_ft: s.alt_ft + (o["up_ft"] or 0.0), hdg: s.hdg, spd_kt: s.spd_kt };
};

# Target in the local frame centred on (ref_lat, ref_lon): position, velocity (m/s), altitude.
var reference_local = func(t, now, ref_lat, ref_lon) {
    var s = reference_state(t, now);
    if (s == nil) return nil;
    var en = local_en(ref_lat, ref_lon, s.lat, s.lon);
    var v  = s.spd_kt * kts_to_mps;
    return { e: en.e, n: en.n, vE: v * math.sin(s.hdg * D2R), vN: v * math.cos(s.hdg * D2R),
             alt_ft: s.alt_ft, hdg: s.hdg, spd_kt: s.spd_kt };
};

# Phase 0 check: { ok, why, stationary, state }. opts: reference_max_kt, stationary_kt.
var check_reference = func(t, opts = nil) {
    opts = opts or {};
    var s = reference_state(t);
    if (s == nil) return { ok: 0, why: "reference missing or not valid", stationary: 0, state: nil };
    var vmax  = (opts["reference_max_kt"] != nil) ? opts["reference_max_kt"] : REFERENCE_MAX_KT;
    var vstat = (opts["stationary_kt"] != nil) ? opts["stationary_kt"] : REFERENCE_STATIONARY_KT;
    if (s.spd_kt > vmax)
        return { ok: 0, why: sprintf("reference speed %.0f kt is above the %.0f kt limit", s.spd_kt, vmax), stationary: 0, state: s };
    return { ok: 1, why: "", stationary: (s.spd_kt <= vstat), state: s };
};


########################## dive mode (0.6.0) ###########################
#CLAUDE+ start_dive(self, opts): straight dive for aircraft whose profile has terminal_speed_mps.
#CLAUDE+   opts: pullout_agl_ft (height above ground where the pull-out starts, default 2000)
#CLAUDE+         dive_angle_deg (default 70), ground_ft (ground height, default 0), clearance_ft (least predicted base height AGL, default 300)
#CLAUDE+         n_push (load factor while pushing over, default -1), n_pull (default: the limit, 0.9 x n_max_pos), eta (zoom energy efficiency, 0.7),
#CLAUDE+         force (1 = skip the predictor)
#CLAUDE+ Phases: pushover (brakes out, idle, path rotates down) -> dive (hold the angle) -> pullout (brakes in, full throttle, load limit, level off)
#CLAUDE+         -> zoom (spend the excess speed on height; the cruise target altitude is set from it) -> cruise.

var DIVE_ZOOM_A_MAX = 5.0;      # m/s^2 deceleration the zoom may use to trade speed for height

#CLAUDE+ 0.7.4.4: adaptive steps. The dive approach repeats this prediction every DIVE_AIM_DT, and with fixed 0.05 s steps a long dive took
#CLAUDE+ thousands of steps in one tick, the source of the control-time outliers in the profiler. Steps stay at DIVE_PRED_DT_MIN while the path
#CLAUDE+ angle or the brakes are moving and in the pull-out; in this version that is the fixed step, so it can be raised separately. In the steady dive a step may grow to DIVE_PRED_DT_MAX, limited so the speed changes by
#CLAUDE+ at most DIVE_PRED_DV_FRAC, and the step that reaches the pull-out height is cut to land on it. DIVE_PRED_ADAPTIVE = 0, or the
#CLAUDE+ argument adaptive = 0, restores the fixed steps for comparison; fSim.test_predict_dive() prints both.
var DIVE_PRED_DT_FIXED = 0.05;    # s   the fixed step of 0.7.3 and earlier, used when adaptive = 0
var DIVE_PRED_DT_MIN   = 0.05;    # s   adaptive: step while anything is changing quickly; 0.1 halves the steps again for about 7 m on x_trig
var DIVE_PRED_DT_MAX   = 0.5;     # s   longest step in the steady dive
var DIVE_PRED_DV_FRAC  = 0.02;    #     a long step changes the speed by at most this fraction
var DIVE_PRED_GDOT_MAX = 0.002;   # rad/s  the path counts as steady below this rotation rate
var DIVE_PRED_ADAPTIVE = 1;       #     0 = fixed DIVE_PRED_DT_FIXED steps everywhere

# Point-mass prediction of the whole dive from the present state: pushover, dive to the pull-out height, pull-out.
# Returns { ok, why, v_trig, g_trig_deg, loss (m), base_agl (m), v_base, t }.
var predict_dive = func(self, m, adaptive = nil) {   #CLAUDE~ 0.7.4.4: argument adaptive, default DIVE_PRED_ADAPTIVE
    if (adaptive == nil) adaptive = DIVE_PRED_ADAPTIVE;
    var S = self.perf.wing_area_m2;
    var mass = self.perf.mass_kg;
    var n_cap = math.min(m.n_pull, 0.9 * (self.perf["n_max_pos"] or 6.0));
    var rate  = (self.perf["max_pitch_rate_aero"] or 30.0) * D2R;
    var floor_v = 0.5 * v_stall_1g(self);
    var dt = DIVE_PRED_DT_FIXED;   #CLAUDE~ 0.7.4.4: was 0.05; now varies, see below
    var steps = 0;               #CLAUDE+ 0.7.4.4
    var h_tol = adaptive ? 0.5 : 0.0;   #CLAUDE+ 0.7.4.4: m; the step cut to the pull-out height can land a fraction of a metre short of it
    var v  = math.max(self.speed * kts_to_mps, floor_v);
    var gm = (self.gamma_deg or 0.0) * D2R;
    var z  = self.alt_ft * 0.3048;
    var h  = (self.alt_ft - m.ground_ft) * 0.3048;
    var h_pull = m.h_pull_ft * 0.3048;
    var brake = 0.0;  var pulling = 0;  var t = 0.0;  var done = 0;
    var v_trig = v;  var g_trig = gm;  var h_trig = h;
    var x = 0.0;  ;   #CLAUDE+ 0.7.1: ground distance flown
    while (t < 240.0 and !done) {
        var rho = air_density(z);
        var qS  = 0.5 * rho * v * v * S;
        if (!pulling and h <= h_pull + h_tol) { pulling = 1; v_trig = v; g_trig = gm; h_trig = h; x_trig = x; t_trig = t; z_trig = z; }   #CLAUDE~ 0.7.1: also x_trig, t_trig, z_trig
        var bt = pulling ? 0.0 : 1.0;   #CLAUDE+ 0.7.4.4: brake target, so that a steady brake can be recognised before the step is chosen
        var T = 0.0;  var gdot = 0.0;   #CLAUDE~ 0.7.4.4: the brake update moved below the choice of step
        if (pulling) {
            var n_t = math.min(n_cap, 0.85 * qS * CL_MAX / weight_N);
            gdot = math.min(g * (n_t - math.cos(gm)) / v, rate);
            gdot = math.min(gdot, 1.2 * (-gm));                       # level-off capture
            T = thrust_at(self, v, rho);
        } else {
            gdot = math.clamp(0.8 * (-m.theta - gm), -0.35, 0.35);
            gdot = math.max(gdot, g * (m.n_push - math.cos(gm)) / v);
        }
        #CLAUDE+ 0.7.4.4: the step. Long only in the steady dive: path not rotating, brakes at their target, pull-out not started.
        dt = adaptive ? DIVE_PRED_DT_MIN : DIVE_PRED_DT_FIXED;
        if (adaptive and !pulling and math.abs(gdot) < DIVE_PRED_GDOT_MAX and math.abs(brake - bt) < 1.0e-6) {
            var n0  = math.cos(gm);
            var CL0 = n0 * weight_N / math.max(qS, 1.0);
            var D0  = qS * (C_D0 + brake * (C_D0_BRAKE - C_D0) + K_IND * CL0 * CL0);
            var acc = (T - D0) / mass - g * math.sin(gm);
            dt = DIVE_PRED_DT_MAX;
            if (math.abs(acc) > 1.0e-6) dt = math.min(dt, DIVE_PRED_DV_FRAC * v / math.abs(acc));
            dt = math.max(dt, DIVE_PRED_DT_MIN);
            var vz = v * math.sin(gm);
            if (vz < -0.1) dt = math.min(dt, math.max((h - h_pull) / -vz, 0.001));   # land on the pull-out height
        }
        brake = math.clamp(bt, brake - dt / DIVE_BRAKE_TIME, brake + dt / DIVE_BRAKE_TIME);
        steps += 1;
        var n  = v * gdot / g + math.cos(gm);
        var CL = n * weight_N / math.max(qS, 1.0);
        var D  = qS * (C_D0 + brake * (C_D0_BRAKE - C_D0) + K_IND * CL * CL);
        gm += gdot * dt;
        v   = math.max(v + ((T - D) / mass - g * math.sin(gm)) * dt, floor_v);
        z  += v * math.sin(gm) * dt;
        h  += v * math.sin(gm) * dt;
        x  += v * math.cos(gm) * dt;   #CLAUDE+ 0.7.1
        t  += dt;
        if (pulling and gm > -0.035) done = 1;
    }
    var r = { ok: 1, why: "", v_trig: v_trig, g_trig_deg: g_trig * R2D, loss: h_trig - h, base_agl: h, v_base: v, t: t,
              trig: pulling, x_trig: x_trig, t_trig: t_trig, z_trig: z_trig, steps: steps };   #CLAUDE~ 0.7.4.4: steps added; 0.7.1: trig = 1 if the pull-out point was reached; x_trig (m) and t_trig (s) from now to it, z_trig its height MSL (m)
    if (!pulling) {
        r.ok = 0;  r.why = "never reaches the pull-out height";
    } else if (math.abs(g_trig + m.theta) > 5.0 * D2R) {
        r.ok = 0;  r.why = sprintf("dive angle not reached before the pull-out height (path %.0f deg of %.0f)", -g_trig * R2D, m.theta * R2D);
    } else if (h_trig - 1.2 * (h_trig - h) < m.clearance_ft * 0.3048) {
        r.ok = 0;  r.why = sprintf("base only %.0f ft AGL with a 20%% margin (need %.0f ft)", (h_trig - 1.2 * (h_trig - h)) / 0.3048, m.clearance_ft);
    }
    return r;
};

#CLAUDE+   X = (ground distance to the pull-out point)


var start_dive = func(self, opts = nil) {
    opts = opts or {};
    if (C_D0_BRAKE == nil) {
        print("Dive refused: this aircraft's profile has no terminal_speed_mps");
        return nil;
    }
    var m = {
        name: "dive", phase: "pushover", t: 0.0,
        theta: (opts["dive_angle_deg"] or 70.0) * D2R,
        ground_ft: opts["ground_ft"] or 0.0,
        h_pull_ft: opts["pullout_agl_ft"] or 2000.0,
        clearance_ft: opts["clearance_ft"] or 300.0,
        n_push: (opts["n_push"] != nil) ? opts["n_push"] : -1.0,   #CLAUDE~ 0.7.0: default -1 g (was 0)
        n_pull: opts["n_pull"] or 99.0,
        eta: opts["eta"] or 0.7,
        entry_speed: self.speed * kts_to_mps,
        zoom_alt_ft: self.alt_ft, v_end: 0.0,
        update: update_dive_target
    };

    var p = predict_dive(self, m);
    print(sprintf("Dive prediction: pull-out at %.0f m/s on a %.0f deg path, loses %.0f m, base %.0f m AGL at %.0f m/s (%.1f s) %s",
                  p.v_trig, -p.g_trig_deg, p.loss, p.base_agl, p.v_base, p.t, p.ok ? "OK" : "REFUSED: " ~ p.why));
    if (!p.ok and !opts["force"]) return nil;

    if (opts["preview"]) return nil;   #CLAUDE+ 0.7.1: preview = 1 prints the predictions above and starts nothing

    self.aerobatic = 1;
    self.manoeuvre = m;
    return m;
};

var update_dive_target = func(self, dt) {
    var m   = self.manoeuvre;
    var vs1 = v_stall_1g(self);
    var v   = math.max(self.speed * kts_to_mps, 0.5 * vs1);
#CLAUDE-    var v_h = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
    var v_h = air_vh(self);   #CLAUDE~ 0.12.0: horizontal airspeed for the path angle; gamma_deg is now through the air
    var gam = (self.gamma_deg or 0.0) * D2R;
    m.t += dt;
    update_roll_target(self, dt);


    if (m.phase == "pushover" or m.phase == "dive") {
        self.brake_cmd = 1;
        self.throttle  = 0.0;
        if (self.alt_ft - m.ground_ft + 0.5 * (self.v_up or 0.0) * 3.28084 * dt <= m.h_pull_ft) {
    #CLAUDE~ 0.7.2: was alt <= h_pull, which is up to a tick late. With half a tick of lead (v_up is m/s and negative in a dive, 
    # altitude is in ft) the pull-out starts within half a tick either side of the crossing
            m.phase = "pullout";  m.t = 0.0;
        } else {
            var gdot = math.clamp(0.8 * (-m.theta - gam), -0.35, 0.35);
            gdot = math.max(gdot, g * (m.n_push - math.cos(gam)) / v);        # no more than n_push g while pushing over
            command_path(self, v, gdot, 0, dt, 1);   #CLAUDE~ 0.7.1: was use_lead 0. tgt_pitch is built from last tick's path angle, so without the lead the pitch lags by gdot*dt
            if (m.phase == "pushover" and math.abs(gam + m.theta) < 3.0 * D2R) m.phase = "dive";
            return;
        }
    }

    if (m.phase == "pullout") {
        self.brake_cmd = 0;                                    # brakes in: the pull-out starts here
        self.throttle  = 1.0;
        var n_t  = math.min(m.n_pull, 0.9 * (self.perf["n_max_pos"] or 6.0));
        var gdot = math.min(g * (n_t - math.cos(gam)) / v, 1.2 * (-gam));      # at the load limit, captured smoothly at level
        command_path(self, v, gdot, 0, dt, 1);                 # with the rate lead: the path is rotating steadily
        if (gam > -2.0 * D2R or m.t > 20.0) {
            # level at the base: the excess speed over the pre-dive speed buys height
            var dE = math.max(0.0, m.eta * (v * v - m.entry_speed * m.entry_speed) / (2.0 * g));
            m.zoom_alt_ft = self.alt_ft + dE / 0.3048;
            m.v_end = math.max(1.15 * m.entry_speed, 1.3 * vs1);
            m.phase = "zoom";  m.t = 0.0;
        }
        return;
    }

    if (m.phase == "zoom") {
        self.throttle = 1.0;
        # climb no steeper than the speed can be spent: sin(gamma) = (T-D)/W - a_des/g, a_des < 0 while fast
        var excess = (thrust_available(self) - steady_drag(self, v)) / weight_N;
        var a_des  = math.clamp(CLIMB_K_SPEED * (m.v_end - v), -DIVE_ZOOM_A_MAX, DIVE_ZOOM_A_MAX);
        var s      = math.clamp(excess - a_des / g, -0.95, 0.95);
        var gcmd   = math.atan2(s, math.sqrt(1.0 - s * s));
        var err_m  = (m.zoom_alt_ft - self.alt_ft) / 3.28084;
        gcmd = math.min(gcmd, math.atan2(0.25 * err_m, math.max(v_h, 1.0)));   # flatten as the height is reached
        var gdot = math.clamp(CLIMB_K_GAMMA * (gcmd - gam), -0.15, 0.5);
        command_path(self, v, gdot, 0, dt, 0);
        if (err_m < 30.0 or v < m.v_end + 2.0 or m.t > 40.0) {
            self.tgt_altitude_ft = m.zoom_alt_ft;              # documented hand-back: cruise target set from the base energy
            self.manoeuvre = nil;
            self.aerobatic = 0;
            cruise(self, dt);
        }
        return;
    }
};

########################## climb mode (0.4.0) ###########################
#CLAUDE+ start_climb(self, opts): opts = { schedule: "max_rate" | "max_angle" | "economy" (default max_rate),
#CLAUDE+                                   alt_ft: target altitude (default tgt_altitude_ft) }
#CLAUDE+ Sets tgt_altitude_ft. If cruise can handle the altitude change (the path angle it needs is at most CLIMB_CRUISE_FRACTION of
#CLAUDE+ the angle the excess thrust can sustain at the current speed) nothing is started and cruise does the climb. Otherwise the
#CLAUDE+ climb runs at full throttle on the schedule speed until the altitude error is small, then hands over to cruise, which
#CLAUDE+ captures the altitude and restores the pre-manoeuvre throttle mode.
var CLIMB_SCHEDULES       = { max_rate: "rate", max_angle: "angle", economy: "economy" };
var CLIMB_CRUISE_FRACTION = 0.5;
var CLIMB_CAPTURE_MIN_M   = 20.0;

var cruise_can_climb = func(self, dh_m) {
    var vs1 = v_stall_1g(self);
    var v   = math.max(self.speed * kts_to_mps, 0.5 * vs1);
#CLAUDE-    var v_h = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
    var v_h = air_vh(self);   #CLAUDE~ 0.12.0: horizontal airspeed for the path angle; gamma_deg is now through the air
    var vs  = math.clamp(dh_m * 0.1, 0.0, self.perf.climb_rate * 0.00508);
    var g_req = math.atan2(vs, math.max(v_h, 1.0));
    var s = math.clamp((thrust_available(self) - steady_drag(self, v)) / weight_N, -0.95, 0.95);
    var g_av = math.atan2(s, math.sqrt(1.0 - s * s));
    return (v >= 1.2 * vs1 and g_av > 0.0 and g_req <= CLIMB_CRUISE_FRACTION * g_av);
};

var start_climb = func(self, opts = nil) {
    opts = opts or {};
    if (self["on_ground"]) {   #CLAUDE+ 0.8.0
        print("climb refused: the aircraft is on the ground; take off first");
        return nil;
    }
    var sched = opts["schedule"] or "max_rate";
    var mode  = CLIMB_SCHEDULES[sched];
    if (mode == nil) {
        print("Unknown climb schedule: " ~ sched ~ " (use max_rate, max_angle or economy), using max_rate");   #CLAUDE~ 0.5.0: was: refuse
        sched = "max_rate";  mode = "rate";
    }
    if (opts["alt_ft"] != nil) self.tgt_altitude_ft = opts["alt_ft"];
    var dh = (self.tgt_altitude_ft - self.alt_ft) / 3.28084;
    if (dh <= CLIMB_CAPTURE_MIN_M or cruise_can_climb(self, dh)) {
        if (dh > CLIMB_CAPTURE_MIN_M) print(sprintf("climb: %.0f m to go, cruise handles it", dh));   #CLAUDE~ 0.5.0: quiet for descents and small changes
        return nil;
    }
    self.manoeuvre = { name: "climb", phase: "climb", t: 0.0, schedule: sched, mode: mode, update: update_climb_target };
    return self.manoeuvre;
};

var update_climb_target = func(self, dt) {
    var m = self.manoeuvre;
    m.t += dt;
    var alt_err_m = (self.tgt_altitude_ft - self.alt_ft) / 3.28084;
    if (alt_err_m < math.max(CLIMB_CAPTURE_MIN_M, 10.0 * self.v_up) or m.t > 3600.0) {
        self.manoeuvre = nil;
        cruise(self, dt);          # hand over now: altitude capture, throttle restored
        return;
    }
    update_roll_target(self, dt);
    self.throttle = 1.0;
    update_pitch_target(self, dt, climb_speed(self, m.mode));
};

########################## chandelle (0.19.0) ###########################
#CLAUDE+ A maximum-performance climbing turn through 180 deg of heading, from straight and level flight at speed, ending wings level, nose high,
#CLAUDE+ just above the stall, facing the other way; then a level-out at the height reached. The standard form:
#CLAUDE+   rollin  roll to bank_deg, the path held level;
#CLAUDE+   climb1  first 90 deg of turn: bank held, the path angle raised steadily with the heading, to gamma_1 at 90 deg;
#CLAUDE+   climb2  second 90 deg: the path angle held at gamma_2 while the bank comes off, as the square root of the turn still to go, so the heading
#CLAUDE+           arrives at 180 deg in a finite time rather than creeping up on it;
#CLAUDE+   recover a level-out at the height reached, as after the other manoeuvres, then cruise.
#CLAUDE+ The path angle sets how much speed is traded for height. predict_chandelle integrates the turn ahead with the point-mass equations and
#CLAUDE+ start_chandelle picks gamma_1 = gamma_2 by bisection so the speed at 180 deg is end_vs x the stall speed there. The plan is made again at the end
#CLAUDE+ of the entry phase, and gamma_2 again at 90 deg, from the state then. Phase 0 refuses when even a nearly level turn would end below that
#CLAUDE+ speed; when the path angle cap still leaves speed over, as for a jet at full throttle, it flies at the cap and says so.
#CLAUDE+ The default bank is the standard 30 deg, but at 30 deg a Spitfire at 250 kt needs over a minute for 180 deg; it is raised, up to
#CLAUDE+ CHANDELLE_BANK_MAX_DEG, so the turn rate at the mean of the entry and end speeds is CHANDELLE_TURN_RATE_DPS.
#CLAUDE+ The plan aims the LEAST speed in the turn at the target, not the speed at 180 deg: a path too steep to hold lets the speed fall in the middle
#CLAUDE+ of the turn and pick up again as the nose drops, which is not a chandelle, and it makes the end speed rise again with the path angle.
#CLAUDE+ The least speed falls steadily as the path angle rises, so the bisection is sound. The plan is made again every CHANDELLE_REPLAN_S.
#CLAUDE+ opts: direction ("left"/"right", default right), bank_deg (default from CHANDELLE_TURN_RATE_DPS), entry_speed (m/s, default the current speed),
#CLAUDE+       end_vs (default CHANDELLE_END_VS), max_gamma_deg (default CHANDELLE_MAX_GAMMA_DEG), throttle (default 1), force
#CLAUDE+ A jet near full throttle can climb at the cap and still not slow down; the plan then cuts the throttle, by bisection, so the least speed
#CLAUDE+ is the speed wanted at the cap, and plans the path angle at that throttle. opts.throttle is the most it may use.
#CLAUDE+ Result in last_chandelle: { outcome, v_end_kt, v_target_kt, dh_ft, gamma_end_deg, bank_end_deg, turned_deg, t, gamma_1_deg, gamma_2_deg, throttle }.
var CHANDELLE_BANK_MIN_DEG  = 30.0;  # deg   the default bank, the standard 30 deg, raised for fast aircraft to give CHANDELLE_TURN_RATE_DPS
var CHANDELLE_BANK_MAX_DEG  = 60.0;  # deg   the largest default bank
var CHANDELLE_TURN_RATE_DPS = 6.0;   # deg/s the turn rate the default bank gives at the mean of the entry and end speeds
var CHANDELLE_MIN_ENTRY_VS  = 1.6;   #       phase 0 refuses an entry speed below this multiple of the 1 g stall speed
var CHANDELLE_REPLAN_S      = 2.0;   # s     the plan is made again this often in the climbing turn
var CHANDELLE_END_VS        = 1.2;   #       speed at 180 deg as a multiple of the 1 g stall speed there
var CHANDELLE_MAX_GAMMA_DEG = 45.0;  # deg   the largest path angle planned; with speed still over at this angle the throttle is reduced
var CHANDELLE_MIN_GAMMA_DEG = 2.0;   # deg   the smallest path angle planned; below the target speed even with this, phase 0 refuses
var CHANDELLE_GAIN          = 1.0;   # 1/s   path angle error gain
var CHANDELLE_PLAN_DT       = 0.2;   # s     prediction step
var CHANDELLE_GDOT_G        = 1.0;   # g     the most load the path angle law may add or take away: a replan that moves the path angle wanted
                                     #       must not jerk the load; at 340 kt an F-15 pulled 5.7 g without it
var CHANDELLE_ROLL_LEAD_S   = 0.7;   # s     the roll-out looks this far ahead in the turn, for the lag of the roll

#CLAUDE+ The schedule: the path angle (rad) and bank (deg, magnitude) wanted after `turned` deg of turn, and the path angle's rate per deg of turn.
var chandelle_schedule = func(p, turned) {
    if (p.rollin) return { gm: 0.0, bank: p.bank, dgm: 0.0 };
    if (turned < 90.0) {
        var span = math.max(90.0 - p.psi1, 10.0);
        var f = math.clamp((turned - p.psi1) / span, 0.0, 1.0);
        return { gm: p.g1 * f, bank: p.bank, dgm: (f > 0.0 and f < 1.0) ? p.g1 / span : 0.0 };
    }
    var rem = math.max(180.0 - turned, 0.0);
    return { gm: p.g2, bank: math.max(p.bank * math.sqrt(rem / 90.0), 1.0), dgm: 0.0 };
};

#CLAUDE+ Integrates the rest of the chandelle from s = { v (m/s), gm (rad), turned (deg), roll (deg, magnitude), alt_m, rollin, psi1 } with path angles
#CLAUDE+ g1, g2 (rad). The same laws as in flight: the path rate commanded, the load from it clamped to the limit and the stall, full lift and drag.
#CLAUDE+ Returns { v, v_min, dh, t, ok }: v_min the least speed in the turn; ok = 0 if the speed fell to half the stall speed or 120 s passed before 180 deg.
var predict_chandelle = func(self, s, g1, g2, bank, thr) {
    var S = self.perf.wing_area_m2;
    var mass = self.perf.mass_kg;
    var n_cap = 0.9 * (self.perf["n_max_pos"] or 6.0);
    var clm = CL_MAX * cl_mult_now(self);
    var rr = self.perf.max_roll_rate;
    var p = { g1: g1, g2: g2, bank: bank, rollin: s.rollin, psi1: s.psi1 };
    var v = s.v;  var gm = s.gm;  var turned = s.turned;  var roll = s.roll;
    var dh = 0.0;  var t = 0.0;  var psidot = 0.0;  var dt = CHANDELLE_PLAN_DT;
    var v_floor = 0.5 * v_stall_1g(self);
    var v_min = v;
    while (turned < 179.0) {
        if (v < v_floor) return { v: v, v_min: v_min, dh: dh, t: t, ok: 0, why: "slow" };
        if (t > 120.0)   return { v: v, v_min: v_min, dh: dh, t: t, ok: 0, why: "time" };
        var sch = chandelle_schedule(p, turned + psidot * CHANDELLE_ROLL_LEAD_S);
        roll += math.clamp(sch.bank - roll, -rr * dt, rr * dt);
        if (p.rollin and roll >= bank - 1.0) { p.rollin = 0;  p.psi1 = turned; }
        var rho = air_density(s.alt_m + dh);
        var qS  = 0.5 * rho * v * v * S;
        var gl = CHANDELLE_GDOT_G * g / math.max(v, 1.0);
        var gdot = math.clamp(sch.dgm * psidot + CHANDELLE_GAIN * (sch.gm - gm), -gl, gl);
        var c = math.max(math.cos(roll * D2R), 0.3);
        var n = math.clamp((v * gdot / g + math.cos(gm)) / c, 0.0, math.min(n_cap, 0.85 * qS * clm / weight_N));
        var CL = n * weight_N / math.max(qS, 1.0);
        var D  = qS * (C_D0 + K_IND * CL * CL);
        var T  = thrust_net(self, thr, v, rho);   #CLAUDE~ 0.24.0
        var vv = math.max(v, v_floor);
        gm += g * (n * math.cos(roll * D2R) - math.cos(gm)) / vv * dt;
        psidot = g * n * math.sin(roll * D2R) / (vv * math.max(math.cos(gm), 0.2)) * R2D;
        turned += psidot * dt;
        v  += ((T - D) / mass - g * math.sin(gm)) * dt;
        dh += v * math.sin(gm) * dt;
        t  += dt;
        if (v < v_min) v_min = v;
    }
    return { v: v, v_min: v_min, dh: dh, t: t, ok: 1, why: "" };
};

#CLAUDE+ The path angle (rad) whose least speed in the turn is the speed wanted, by bisection: a steeper path is slower. The speed wanted is
#CLAUDE+ end_vs x the stall speed at the height that run ends at, so it is worked out for each run. which = "both" sets gamma_1 and gamma_2,
#CLAUDE+ "second" gamma_2 only, gamma_1 being m.g1. Returns { gm, v, v_min, v_target, dh, t, ok, low, high }: low = 1 when even the smallest
#CLAUDE+ angle is too slow, high = 1 when the largest is still too fast.
var chandelle_solve = func(self, m, s, which) {
    var lo = CHANDELLE_MIN_GAMMA_DEG * D2R;  var hi = m.gmax;
    var run = func(x) {
        var r = predict_chandelle(self, s, (which == "both") ? x : m.g1, x, m.bank, m.thr);
        r.v_target = chandelle_v_target(self, m, r.dh);
        return r;
    };
    var out = func(x, r, low, high) { return { gm: x, v: r.v, v_min: r.v_min, v_target: r.v_target, dh: r.dh, t: r.t, ok: r.ok, low: low, high: high }; };
    var r_lo = run(lo);
    if (!chandelle_fast(r_lo)) return out(lo, r_lo, 1, 0);
    var r_hi = run(hi);
    if (chandelle_fast(r_hi)) return out(hi, r_hi, 0, 1);
    var best = r_lo;  var bx = lo;
    for (var i = 0; i < 12; i += 1) {
        var x = 0.5 * (lo + hi);
        var r = run(x);
        if (chandelle_fast(r)) { lo = x;  bx = x;  best = r; } else hi = x;
    }
    return out(bx, best, 0, 0);
};

#CLAUDE+ Fast enough: the least speed is at or above the speed wanted. A turn that has not reached 180 deg in 120 s is also too fast, and needs a
#CLAUDE+ steeper path or less throttle, not a shallower path.
var chandelle_fast = func(r) { return (r.ok and r.v_min >= r.v_target) or (!r.ok and r.why == "time"); };

#CLAUDE+ The plan from state s, in m: the path angles and, when even the cap is too fast, the throttle. which = "both" or "second".
#CLAUDE+ Returns the solution; m.g1, m.g2 and m.thr are set unless it is low, too slow even at the smallest path angle.
var chandelle_plan = func(self, m, s, which) {
    var sol = chandelle_solve(self, m, s, which);
    if (sol.high and m.thr > 0.05) {
        #CLAUDE+ too fast at the cap: the throttle by bisection, at the cap, so the least speed is the speed wanted
        var lo = 0.0;  var hi = m.thr;
        for (var i = 0; i < 10; i += 1) {
            var x = 0.5 * (lo + hi);
            var r = predict_chandelle(self, s, (which == "both") ? m.gmax : m.g1, m.gmax, m.bank, x);
            r.v_target = chandelle_v_target(self, m, r.dh);
            if (chandelle_fast(r)) hi = x; else lo = x;
        }
        m.thr = hi;
        sol = chandelle_solve(self, m, s, which);
        sol.thr_cut = 1;
    }
    if (!sol.low or m.force) {
        if (which == "both") m.g1 = sol.gm;
        m.g2 = sol.gm;
    }
    return sol;
};

var chandelle_now = func(self, m) {
    return { v: self.speed * kts_to_mps, gm: (self.gamma_deg or 0.0) * D2R, turned: m.turned, roll: math.abs(self.roll),
             alt_m: self.alt_ft * 0.3048, rollin: m.phase != "climb1" and m.phase != "climb2", psi1: m.psi1 };
};

var chandelle_v_target = func(self, m, dh_m) {
    var probe = { alt_ft: self.alt_ft + dh_m / 0.3048, perf: self.perf, flaps: self["flaps"] };
    return m.end_vs * v_stall_1g(probe);
};

var start_chandelle = func(self, opts = nil) {
    opts = opts or {};
    var v_e  = opts["entry_speed"] or (self.speed * kts_to_mps);
    var vs0  = v_stall_1g(self);
    if (v_e < CHANDELLE_MIN_ENTRY_VS * vs0 and !opts["force"]) {
        print(sprintf("chandelle refused: entry speed %.0f kt is below %.1f x the %.0f kt stall speed", v_e / kts_to_mps, CHANDELLE_MIN_ENTRY_VS, vs0 / kts_to_mps));
        self.last_chandelle = { outcome: "refused" };
        return nil;
    }
    var v_mean = 0.5 * (v_e + (opts["end_vs"] or CHANDELLE_END_VS) * vs0);
    var bank = opts["bank_deg"] or math.clamp(math.atan(CHANDELLE_TURN_RATE_DPS * D2R * v_mean / g) * R2D, CHANDELLE_BANK_MIN_DEG, CHANDELLE_BANK_MAX_DEG);
    bank = math.min(bank, self.perf.max_bank_angle);
    var m = {
        name: "chandelle", phase: "entry", t: 0.0, entry_speed: v_e, bank: bank,
        dir: (opts["direction"] == "left") ? -1.0 : 1.0,
        end_vs: opts["end_vs"] or CHANDELLE_END_VS,
        gmax: (opts["max_gamma_deg"] or CHANDELLE_MAX_GAMMA_DEG) * D2R,
        thr: (opts["throttle"] != nil) ? opts["throttle"] : 1.0,
        roll_rate: self.perf.max_roll_rate,
        turned: 0.0, psi1: 0.0, psidot: 0.0, hdg0: self.hdg, hdg_prev: self.hdg, alt0: self.alt_ft,
        g1: 0.0, g2: 0.0, t_plan: 0.0, force: opts["force"], update: update_chandelle
    };
    #CLAUDE+ phase 0: plan from the entry conditions, level at entry_speed at this height
    var s = { v: v_e, gm: 0.0, turned: 0.0, roll: 0.0, alt_m: self.alt_ft * 0.3048, rollin: 1, psi1: 0.0 };
    var r = chandelle_plan(self, m, s, "both");
    var vt = r.v_target;
    if (r.low and !opts["force"]) {
        print(sprintf("chandelle refused: from %.0f kt even a %.0f deg path ends the turn at %.0f kt, below the %.0f kt wanted (%.2f x stall)",
                      v_e / kts_to_mps, CHANDELLE_MIN_GAMMA_DEG, r.v / kts_to_mps, vt / kts_to_mps, m.end_vs));
        self.last_chandelle = { outcome: "refused" };
        return nil;
    }
    print(sprintf("chandelle phase 0: entry %.0f kt, bank %.0f deg, throttle %.2f%s; path angle %.1f deg; predicted %.0f ft gained in %.0f s, least speed %.0f kt against %.0f kt wanted, %.0f kt at 180 deg%s",
                  v_e / kts_to_mps, bank, m.thr, r["thr_cut"] ? ", cut back as the path angle cap leaves speed over" : "", r.gm * R2D, r.dh / 0.3048, r.t,
                  r.v_min / kts_to_mps, vt / kts_to_mps, r.v / kts_to_mps, (r.high and !r["thr_cut"]) ? "; speed still over at the cap" : ""));
    self.last_chandelle = nil;
    self.manoeuvre = m;
    return m;
};

var chandelle_track_turn = func(self, m, dt) {
    var d = m.dir * wrap180(self.hdg - m.hdg_prev);
    m.hdg_prev = self.hdg;
    m.turned += d;
    m.psidot = (dt > 0.0) ? d / dt : 0.0;
};

var update_chandelle = func(self, dt) {
    var m = self.manoeuvre;
    var v = self.speed * kts_to_mps;
    m.t += dt;

    if (m.phase == "entry") {
        var r = run_entry(self, m, dt);
        if (r < 0) { self.manoeuvre = nil;  self.last_chandelle = { outcome: "cancelled" };  return; }
        if (r == 0) return;
        #CLAUDE+ plan again from the state the entry left
        chandelle_plan(self, m, chandelle_now(self, m), "both");
        m.phase = "rollin";  m.t = 0.0;
        m.hdg0 = self.hdg;  m.hdg_prev = self.hdg;  m.alt0 = self.alt_ft;  m.turned = 0.0;
        return;
    }

    self.throttle = m.thr;
    chandelle_track_turn(self, m, dt);

    if (m.phase == "rollin") {
        var remaining = step_roll_to(self, m, dt, m.dir * m.bank);
        command_path(self, v, CHANDELLE_GAIN * (0.0 - (self.gamma_deg or 0.0) * D2R), 0, dt);
        if (remaining <= 1.0 or m.t > 20.0) {
            m.psi1 = m.turned;
            m.phase = "climb1";  m.t = 0.0;
        }
        return;
    }

    if (m.phase == "climb1" or m.phase == "climb2") {
        m.t_plan += dt;
        if (m.t_plan >= CHANDELLE_REPLAN_S and m.turned < 170.0) {
            #CLAUDE+ plan again from here: gamma_1 and gamma_2 in the first half, gamma_2 in the second
            m.t_plan = 0.0;
            chandelle_plan(self, m, chandelle_now(self, m), (m.phase == "climb1") ? "both" : "second");
        }
        var sch = chandelle_schedule({ rollin: 0, psi1: m.psi1, g1: m.g1, g2: m.g2, bank: m.bank }, m.turned + m.psidot * CHANDELLE_ROLL_LEAD_S);
        self.tgt_roll = m.dir * sch.bank;
        var gl = CHANDELLE_GDOT_G * g / math.max(v, 1.0);
        var gdot = math.clamp(sch.dgm * m.psidot + CHANDELLE_GAIN * (sch.gm - (self.gamma_deg or 0.0) * D2R), -gl, gl);
        command_path(self, v, gdot, 0, dt);
        if (m.phase == "climb1" and m.turned >= 90.0) {
            #CLAUDE+ plan the second half again from here: gamma_2 only
            var dh_done = (self.alt_ft - m.alt0) * 0.3048;
            var sol = chandelle_plan(self, m, chandelle_now(self, m), "second");
            print(sprintf("chandelle at 90 deg: %.0f ft gained, %.0f kt, path %.1f deg; second half at %.1f deg, throttle %.2f, predicted to end at %.0f kt",
                          dh_done / 0.3048, v / kts_to_mps, self.gamma_deg or 0.0, m.g2 * R2D, m.thr, sol.v / kts_to_mps));
            m.phase = "climb2";  m.t = 0.0;  m.t_plan = 0.0;
        }
        if (m.phase == "climb2" and (m.turned >= 179.0 or m.t > 90.0)) {
            var vt = chandelle_v_target(self, m, 0.0);
            self.last_chandelle = {
                outcome: (m.turned >= 179.0) ? "completed" : "timed out",
                v_end_kt: v / kts_to_mps, v_target_kt: vt / kts_to_mps, dh_ft: self.alt_ft - m.alt0,
                gamma_end_deg: self.gamma_deg or 0.0, bank_end_deg: self.roll, turned_deg: m.turned, t: m.t,
                gamma_1_deg: m.g1 * R2D, gamma_2_deg: m.g2 * R2D, throttle: m.thr
            };
            var lc = self.last_chandelle;
            print(sprintf("chandelle %s: turned %.0f deg, %.0f ft gained, ending at %.0f kt against %.0f kt wanted, path %.1f deg, bank %.1f deg",
                          lc.outcome, lc.turned_deg, lc.dh_ft, lc.v_end_kt, lc.v_target_kt, lc.gamma_end_deg, lc.bank_end_deg));
            self.tgt_heading = wrap360(m.hdg0 + m.dir * 180.0);
            self.tgt_altitude_ft = self.alt_ft;
            m.phase = "recover";  m.t = 0.0;
        }
        return;
    }

    if (m.phase == "recover") {
        recover_level(self, dt, m.entry_speed);
        var ok = math.abs(self.gamma_deg or 0.0) < 3.0 and math.abs(wrap180(self.pitch)) < 10.0
             and v > 1.3 * v_stall_1g(self);
        if ((m.t > 3.0 and ok) or m.t > 60.0) self.manoeuvre = nil;
        return;
    }
};

########################## barrel roll (0.20.0) ###########################
#CLAUDE+ A helix about an axis along the entry heading, at positive load all the way round. Seen from behind, a right barrel roll goes from the bottom
#CLAUDE+ of the circle up its left side, over the top inverted, down the right side and back to the bottom, rolling right all the time; the lift points
#CLAUDE+ at the axis. Phases:
#CLAUDE+   entry  steady level flight at entry_speed, as for the loop;
#CLAUDE+   offset a level turn the other way, to helix_deg off the entry heading: at the bottom of the circle the aircraft must already be moving across
#CLAUDE+          the axis at v sin(helix_deg), the classic "45 deg off the reference line" start;
#CLAUDE+   helix  the axis is set radius_m above the aircraft along the entry heading, and the helix is flown for 360 deg;
#CLAUDE+   recover a level-out back to the entry heading and height, then cruise.
#CLAUDE+ The helix is flown as a path, not as a roll schedule. Each step barrel_accel asks for the acceleration that keeps the aircraft on it: the pull
#CLAUDE+ towards the axis for the speed across it, v_t^2/r, a spring and damper on the distance from the axis, and a turn of the velocity to keep the helix
#CLAUDE+ angle. Lift can only act across the velocity, so the part along it is dropped and gravity's part across it taken away. What is left is the lift
#CLAUDE+ wanted: its size is the load, command_load, and its direction about the velocity is the roll target. The roll comes out of the geometry.
#CLAUDE+ Radius: the load at the bottom is v_t^2/(g R) + 1, so R = v_t^2 / (g (n_bottom - 1)), and no smaller than the radius the aerobatic roll rate
#CLAUDE+ allows, v_t / (BARREL_ROLL_RATE_FRAC x max_roll_rate_aero). Phase 0 predicts the top of the circle by energy alone, 2 R higher with no thrust or
#CLAUDE+ drag, and refuses if the load there, v_t^2/(g R) - 1, is below BARREL_MIN_TOP_G or the speed below 1.2 x the stall speed.
#CLAUDE+ The helix is drawn in the air mass, the frame the path angle and the heading are flown in, so in a wind it drifts with the wind.
#CLAUDE+ opts: direction ("left"/"right", default right), entry_speed (m/s, default the current speed), helix_deg (default BARREL_HELIX_DEG),
#CLAUDE+       n_bottom (g, default BARREL_N_BOTTOM), radius_m (overrides n_bottom), force
#CLAUDE+ Result in last_barrel: { outcome, radius_m, n_bottom_plan, n_top_plan, n_max, n_min, r_err_max_m, dh_ft, dhdg_deg, t }.
var BARREL_HELIX_DEG     = 30.0;  # deg   angle of the path to the axis
var BARREL_N_BOTTOM      = 4.0;   # g     load at the bottom of the circle, which sets the radius
var BARREL_MIN_TOP_G     = 0.5;   # g     phase 0 refuses a roll whose predicted load at the top is less
var BARREL_ROLL_RATE_FRAC = 0.8;  #       the most of max_roll_rate_aero the helix may need
var BARREL_RAD_W         = 0.8;   # rad/s natural frequency of the radius spring
var BARREL_RAD_ZETA      = 0.8;   #       its damping ratio
var BARREL_HELIX_GAIN    = 1.0;   # 1/s   helix angle error gain
var BARREL_MIN_HELIX_DEG = 15.0;  # deg   the smallest helix angle phase 0 reduces to

#CLAUDE+ Unit vectors and helpers for 3-vectors [e, n, u].
var v3dot   = func(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
var v3scale = func(a, k) { return [a[0] * k, a[1] * k, a[2] * k]; };
var v3add   = func(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; };
var v3sub   = func(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; };
var v3cross = func(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; };
var v3len   = func(a) { return math.sqrt(v3dot(a, a)); };
var v3unit  = func(a) { var l = v3len(a);  return (l > 1e-9) ? v3scale(a, 1.0 / l) : [0.0, 0.0, 0.0]; };

#CLAUDE+ The lift that gives acceleration a_des (m/s^2, [e, n, u]) across the air velocity va: { n, roll_deg }. The roll is the lift's angle about the
#CLAUDE+ velocity from the up direction, positive to the right, as the physics tilts the lift. For any manoeuvre that wants a path in three dimensions.
var lift_for_accel = func(va, a_des) {
    var vh = v3unit(va);
    var gv = [0.0, 0.0, -g];
    var a_perp = v3sub(a_des, v3scale(vh, v3dot(a_des, vh)));
    var g_perp = v3sub(gv, v3scale(vh, v3dot(gv, vh)));
    var L = v3sub(a_perp, g_perp);
    var up = v3unit(v3sub([0.0, 0.0, 1.0], v3scale(vh, vh[2])));
    var rt = v3unit(v3cross(vh, [0.0, 0.0, 1.0]));
    return { n: v3len(L) / g, roll_deg: math.atan2(v3dot(L, rt), v3dot(L, up)) * R2D, dir: v3unit(L) };   #CLAUDE~ 0.26.0: dir, the lift's direction
};

#CLAUDE+ Where the aircraft is on the helix of m: { r, theta (deg, 0 at the bottom, increasing the way the roll goes), a (m along the axis) }, and the
#CLAUDE+ acceleration to stay on it. Lateral coordinates are mirrored by m.dir, so the left roll is the right roll's mirror image.
var barrel_accel = func(self, m) {
    var va = [self.v_east - (self["wind_e"] or 0.0), self.v_north - (self["wind_n"] or 0.0), self.v_up];
    var d = v3sub(m.p, m.c);                                   # from the axis point, ENU
    var ax = m.ax;  var rt = m.rt;
    var y = m.dir * v3dot(d, rt);  var z = d[2];               # across the axis, mirrored: y right, z up
    var vy = m.dir * v3dot(va, rt);  var vz = va[2];  var vax = v3dot(va, ax);
    var r = math.max(math.sqrt(y * y + z * z), 1.0);
    var ur = [y / r, z / r];                                   # outward
    var ut = [z / r, -y / r];                                  # the way round: at the bottom, to the left
    var v_r = vy * ur[0] + vz * ur[1];
    var v_t = vy * ut[0] + vz * ut[1];
    var w = BARREL_RAD_W;
    var a_rad = -(v_t * v_t / r) - w * w * (r - m.R) - 2.0 * BARREL_RAD_ZETA * w * v_r;
    var beta = math.atan2(v_t, vax);
    var vp = math.sqrt(v_t * v_t + vax * vax);
    var a_b = BARREL_HELIX_GAIN * (m.beta - beta) * vp;         # turns the velocity in the axis-tangent plane
    #CLAUDE+ back to ENU: radial and tangential across the axis, mirrored back, and the axial part of the helix-angle turn
    var cy = a_rad * ur[0] + a_b * math.cos(beta) * ut[0];
    var cz = a_rad * ur[1] + a_b * math.cos(beta) * ut[1];
    var a_ax = -a_b * math.sin(beta);
    var a = v3add(v3add(v3scale(rt, m.dir * cy), [0.0, 0.0, cz]), v3scale(ax, a_ax));
    return { a: a, va: va, r: r, theta: math.atan2(-y, -z) * R2D, v_t: v_t };
};

#CLAUDE+ The radius for entry speed v and the load at the top predicted by energy alone: { R, v_t, n_bottom, n_top, v_top, beta }.
#CLAUDE+ By energy alone, with R from n_bottom, the load at the top is n_bottom - 2 - 4 sin^2(helix angle), whatever the speed: 30 deg needs
#CLAUDE+ n_bottom 3.5 for 0.5 g at the top. n_bottom is capped by the limit load and by the stall, 0.9 x 0.85 (v / v_stall)^2; when that is too little for
#CLAUDE+ the helix angle asked for, the angle is reduced to what the load allows, down to BARREL_MIN_HELIX_DEG.
var barrel_plan = func(self, v, beta, n_b, R_opt) {
    var vs = v_stall_1g(self);
    n_b = math.min(n_b, 0.9 * 0.85 * (v / vs) * (v / vs));
    if (R_opt == nil) {
        var s2 = (n_b - 2.0 - BARREL_MIN_TOP_G) / 4.0;
        var b_max = (s2 > 0.0) ? math.asin(math.min(math.sqrt(s2), 1.0)) : 0.0;
        beta = math.max(math.min(beta, b_max), BARREL_MIN_HELIX_DEG * D2R);
    }
    var v_t = v * math.sin(beta);
    var rr = (self.perf["max_roll_rate_aero"] or 90.0) * D2R * BARREL_ROLL_RATE_FRAC;
    var R = R_opt or math.max(v_t * v_t / (g * math.max(n_b - 1.0, 0.5)), v_t / rr);
    var v2 = v * v - 4.0 * g * R;
    var v_top = (v2 > 0.0) ? math.sqrt(v2) : 0.0;
    var vt_top = v_top * math.sin(beta);
    return { R: R, v_t: v_t, n_bottom: v_t * v_t / (g * R) + 1.0, n_top: vt_top * vt_top / (g * R) - 1.0, v_top: v_top, beta: beta };
};

var start_barrel_roll = func(self, opts = nil) {
    opts = opts or {};
    var v_e  = opts["entry_speed"] or (self.speed * kts_to_mps);
    var beta = (opts["helix_deg"] or BARREL_HELIX_DEG) * D2R;
    var n_cap = 0.9 * (self.perf["n_max_pos"] or 6.0);
    var n_b  = math.min(opts["n_bottom"] or BARREL_N_BOTTOM, n_cap);
    var pl = barrel_plan(self, v_e, beta, n_b, opts["radius_m"]);
    if (pl.beta < beta - 0.01) print(sprintf("barrel roll: helix angle reduced to %.0f deg, as the load available at %.0f kt is %.1f g", pl.beta * R2D, v_e / kts_to_mps, pl.n_bottom));
    beta = pl.beta;
    var vs = v_stall_1g(self);
    if (!opts["force"]) {
        var why = nil;
        if (pl.n_bottom > n_cap + 0.05) why = sprintf("the load at the bottom would be %.1f g, over the %.1f g limit", pl.n_bottom, n_cap);
        else if (pl.n_top < BARREL_MIN_TOP_G) why = sprintf("the predicted load at the top is %.1f g, below %.1f g; fly faster or a tighter helix", pl.n_top, BARREL_MIN_TOP_G);
        else if (pl.v_top < 1.2 * vs) why = sprintf("the predicted speed at the top, %.0f kt, is below 1.2 x the %.0f kt stall speed", pl.v_top / kts_to_mps, vs / kts_to_mps);
        if (why != nil) {
            print("barrel roll refused: " ~ why);
            self.last_barrel = { outcome: "refused" };
            return nil;
        }
    }
    var dir = (opts["direction"] == "left") ? -1.0 : 1.0;
    var m = {
        name: "barrel_roll", phase: "entry", t: 0.0, entry_speed: v_e, beta: beta, R: pl.R, dir: dir, plan: pl,
        hdg0: self.hdg, alt0: self.alt_ft, p: [0.0, 0.0, 0.0], c: nil, ax: nil, rt: nil,
        swept: 0.0, theta_prev: 0.0, n_max: 0.0, n_min: 99.0, r_err: 0.0, onset: LOAD_ONSET_GPS,
        update: update_barrel_roll
    };
    print(sprintf("barrel roll phase 0: entry %.0f kt, helix %.0f deg, radius %.0f m; predicted %.1f g at the bottom, %.1f g and %.0f kt at the top, %.0f deg/s roll at the bottom",
                  v_e / kts_to_mps, beta * R2D, pl.R, pl.n_bottom, pl.n_top, pl.v_top / kts_to_mps, pl.v_t / pl.R * R2D));
    self.last_barrel = nil;
    self.manoeuvre = m;
    return m;
};

var update_barrel_roll = func(self, dt) {
    var m = self.manoeuvre;
    var v = self.speed * kts_to_mps;
    m.t += dt;
    #CLAUDE+ the aircraft's position in the air mass, from where the manoeuvre started
    m.p = v3add(m.p, v3scale([self.v_east - (self["wind_e"] or 0.0), self.v_north - (self["wind_n"] or 0.0), self.v_up], dt));

    if (m.phase == "entry") {
        var r = run_entry(self, m, dt);
        if (r < 0) { self.manoeuvre = nil;  self.last_barrel = { outcome: "cancelled" };  return; }
        if (r == 1) {
            m.hdg0 = self.hdg;  m.alt0 = self.alt_ft;
            self.tgt_heading = wrap360(m.hdg0 - m.dir * m.beta * R2D);
            m.phase = "offset";  m.t = 0.0;
        }
        return;
    }

    if (m.phase == "offset") {
        update_roll_target(self, dt);
        update_pitch_target(self, dt);
        hold_speed(self, m.entry_speed);
        if ((math.abs(wrap180(self.hdg - self.tgt_heading)) < 1.0 and math.abs(self.roll) < 3.0 and math.abs(self.gamma_deg or 0.0) < 2.0) or m.t > 60.0) {
            var h = m.hdg0 * D2R;
            m.ax = [math.sin(h), math.cos(h), 0.0];
            m.rt = [math.cos(h), -math.sin(h), 0.0];
            m.c  = v3add(m.p, [0.0, 0.0, m.R]);
            m.phase = "helix";  m.t = 0.0;  m.swept = 0.0;  m.theta_prev = 0.0;
            self.aerobatic = 1;
            self.wa_mu = nil;  self.wa_l = nil;   #CLAUDE+ 0.26.0
        }
        return;
    }

    if (m.phase == "helix") {
        hold_speed(self, m.entry_speed);
        var b = barrel_accel(self, m);
        var lf = lift_for_accel(b.va, b.a);
        var n_cmd = math.min(lf.n, 1.0 + m.onset * m.t);            # the load builds at the onset rate from 1 g
        #CLAUDE+ wind-axes mode: the lift's roll about the velocity and the angle of attack for the load, clamped as command_load clamps it
        var qS = 0.5 * air_density(self.alt_ft * 0.3048) * v * v * self.perf.wing_area_m2;
        var n_lim = math.min(0.9 * (self.perf["n_max_pos"] or 6.0), 0.85 * qS * CL_MAX * cl_mult_now(self) / weight_N);
        n_cmd = math.clamp(n_cmd, 0.0, n_lim);
        self.wind_att = { mu: wrap180(lf.roll_deg), alpha: alpha_for_load(self, n_cmd, qS) * R2D };
        m.swept += wrap180(b.theta - m.theta_prev);
        m.theta_prev = b.theta;
        if (m.t > 1.0) {
            var n = self.n_load or 0.0;
            if (n > m.n_max) m.n_max = n;
            if (n < m.n_min) m.n_min = n;
            if (math.abs(b.r - m.R) > m.r_err) m.r_err = math.abs(b.r - m.R);
        }
        if (m.swept >= 355.0 or m.t > 120.0) {
            self.last_barrel = {
                outcome: (m.swept >= 355.0) ? "completed" : "timed out",
                radius_m: m.R, n_bottom_plan: m.plan.n_bottom, n_top_plan: m.plan.n_top, n_max: m.n_max, n_min: m.n_min,
                r_err_max_m: m.r_err, dh_ft: self.alt_ft - m.alt0, dhdg_deg: wrap180(self.hdg - m.hdg0), t: m.t
            };
            var lb = self.last_barrel;
            print(sprintf("barrel roll %s in %.1f s: radius %.0f m held within %.0f m, load %.2f to %.2f g, %.0f ft from the entry height, heading %+.0f deg from the entry",
                          lb.outcome, lb.t, lb.radius_m, lb.r_err_max_m, lb.n_min, lb.n_max, lb.dh_ft, lb.dhdg_deg));
            self.wind_att = nil;  self.wa_mu = nil;  self.wa_l = nil;   #CLAUDE+ 0.26.0
            normalise_attitude(self);
            self.tgt_heading = m.hdg0;
            self.tgt_altitude_ft = m.alt0;
            m.phase = "recover";  m.t = 0.0;
        }
        return;
    }

    if (m.phase == "recover") {
        if (math.abs(self.roll) < 60.0) self.aerobatic = 0;
        recover_level(self, dt, m.entry_speed);
        if (recovered(self, m)) self.manoeuvre = nil;
        return;
    }
};

########################## courses: GPX import (0.21.0) ###########################
#CLAUDE+ A course is a list of points to fly through, read from a GPX file made with an online map tool such as gpx.studio or MapKmlTools.
#CLAUDE+ read_gpx reads the file with FlightGear's parsexml, expat in C, through callbacks: nothing goes into the property tree. It keeps <rtept>
#CLAUDE+ if the file has any, otherwise <trkpt>, with lat and lon from the attributes and the text of <ele> and <name>. Everything else, metadata,
#CLAUDE+ <extensions>, gpx.studio's interpolated gpxx:rpt points and other namespaced tags, is passed over without special code.
#CLAUDE+ course_load turns the points into a course:
#CLAUDE+   simplify  a track is simplified, Douglas-Peucker in local metres to COURSE_SIMPLIFY_M: gpx.studio's track of the Sognefjord has a point
#CLAUDE+             every 50 m, 1289 points, on straight lines between the 4 that were clicked, and the 4 come back. Route points are the points
#CLAUDE+             clicked and are kept; opts.simplify_m sets the tolerance for either, 0 for none. Points with tags are always kept;
#CLAUDE~ 0.22.2: heights and speeds rewritten as lists, most specific first
#CLAUDE+   heights   the height wanted over each point, ft. Each point takes the first of these that is given, the most specific first:
#CLAUDE+               1. a tag in the text of the point's <name>: asl=1500 or agl=500, or alt=1200 measured as opts.alt_ref says (see name tags);
#CLAUDE+               2. opts.points[n], n the point's number, in the opts of the course_load call: { alt_ft: 1500, alt_ref: "agl" }, either key alone;
#CLAUDE+               3. opts.alt_ft, the default for every point, measured as opts.alt_ref says, "asl" above sea level (the default) or "agl" above
#CLAUDE+                  the ground;
#CLAUDE+               4. COURSE_ALT_FT, 1500 ft above sea level.
#CLAUDE+             So heights may be given for some points only, and the rest take the default. The GPX file gives only the ground, <ele>; the
#CLAUDE+             height wanted is never read from it except as a name tag. Above ground needs the ground at the point: the file's <ele>, else
#CLAUDE+             FlightGear's terrain if loaded there, else the error agl_no_ground. A leg between two points set above ground, with a ground
#CLAUDE+             profile from the file, follows the ground (course_leg_h);
#CLAUDE+   speeds    the speed on each leg, kt, the first of these that is given:
#CLAUDE+               1. spd= in the <name> of the point the leg starts from;
#CLAUDE+               2. opts.legs[n].speed_kt, n the leg's number;
#CLAUDE+               3. for the leg back to point 1 of a looped course, opts.return_speed_kt;
#CLAUDE+               4. opts.speed_kt, the default for every leg;
#CLAUDE+               5. the aircraft's speed when the course is loaded;
#CLAUDE+   loop      opts.loop adds a leg from the last point back to the first;
#CLAUDE+   ground    the highest <ele> of the file's points along each leg, before simplifying, so a dense track with elevation gives the terrain
#CLAUDE+             profile and the flight needs no geo.elev for it. nil when the file has no <ele>.
#CLAUDE+ Points and legs are numbered from 1, in the order of the file; leg n runs from point n to point n + 1.
#CLAUDE~ 0.22.2: name tags explained
#CLAUDE+ Point names and name tags: <name> is optional for each point in GPX; a point without one is called by its number. The text of <name> is
#CLAUDE+ split into words: a word with = in it is a tag, the other words are the point's name. <rtept ...><name>P4 alt=1200 spd=220</name></rtept>
#CLAUDE+ is the point "P4", 1200 ft, 220 kt on the leg from it; MapKmlTools' "Point 4" is the point "Point 4" with no tags. Tags: alt, asl, agl (ft),
#CLAUDE+ spd (kt); other key=value words are kept in the point's tags. They are typed into the point's name in the map tool, if it lets you edit
#CLAUDE+ the name, or into the file with a text editor.
#CLAUDE+ The course's name, the key in COURSES: opts.name if given, else the <name> of the GPX route or track, else the file's <metadata><name>,
#CLAUDE+ else the file name.
#CLAUDE+ Loading again: course_load may be called at any time, e.g. after editing the file. A course loaded under a name already in COURSES replaces
#CLAUDE+ it. A course being flown keeps the course it started with; the next fly_course takes the new one.
#CLAUDE+ 0.21.1: problems are collected in course_problems as { level, code, text, leg }, printed one line each, and kept in the course as
#CLAUDE+ c.problems. Errors stop the load and course_load returns nil, quietly:
#CLAUDE+   no_file        the file is not there, or FlightGear will not let Nasal read it; io.stat is asked first, so parsexml is not called on a
#CLAUDE+                  missing file, and the .gpx files in that folder are listed;
#CLAUDE+   unreadable     parsexml failed on the file;
#CLAUDE+   too_few_points fewer than 2 route or track points, or a course of no length.
#CLAUDE+ Warnings are kept with the course, for the flight's phase 0 to weigh; the speeds and climb rates are for the aircraft loaded now:
#CLAUDE+   turn           the turn at a point needs a lead of R tan(turn / 2) on each side, R = v^2 / (g tan COURSE_BANK_DEG) at the slower leg's
#CLAUDE+                  speed, and it should fit in half of each leg;
#CLAUDE+   path           a climb or descent steeper than COURSE_MAX_PATH_DEG;
#CLAUDE+   climb          a leg asks for more than COURSE_CLIMB_FRAC of the climb rate available at its speed and height, from thrust and drag;
#CLAUDE+   fast           a leg's speed cannot be held level at its height: drag exceeds the thrust;
#CLAUDE+   slow           a leg's speed is below COURSE_SLOW_VS x the stall speed;
#CLAUDE+   ground         a leg's end heights are less than COURSE_CLEAR_FT over the highest ground along it;
#CLAUDE+   no_elevation   ele is 0 at every point: the file was probably saved without elevation data.
#CLAUDE+ The file path may be absolute, or relative to the folder fSim.nas is in, e.g. "courses/sognefjord.gpx". FlightGear lets Nasal read only
#CLAUDE+ some folders: that one is allowed, ~/Downloads is not unless FlightGear is started with --allow-nasal-read.
#CLAUDE+ The course is kept in COURSES[name]; name is opts.name, else the GPX route or track name, else the file name.
var COURSE_SIMPLIFY_M   = 10.0;  # m     Douglas-Peucker tolerance for a track
var COURSE_DUP_M        = 1.0;   # m     points closer than this to the one before are dropped
var COURSE_BANK_DEG     = 60.0;  # deg   bank for the turn check
var COURSE_MAX_PATH_DEG = 15.0;  # deg   climb or descent steeper than this is warned
var COURSE_ALT_FT       = 1500.0;  # ft  height when none is given
var COURSE_CLEAR_FT     = 300.0;   # ft  height over the highest ground along a leg below which a warning is given
var COURSE_CLIMB_FRAC   = 0.8;     #     the most of the climb rate available at the leg's speed a leg may ask for
var COURSE_SLOW_VS      = 1.3;     #     a leg slower than this multiple of the stall speed is warned
var COURSES = {};
var course_problems = [];          #     the problems of the last course_load: [{ level, code, text, leg }], also when it returns nil

#CLAUDE+ The file's points: { points: [{ lat, lon, ele, name }], kind: "rtept" or "trkpt", name, count_rte, count_trk }; nil if it cannot be read,
#CLAUDE+ with the reason in course_problems.
var read_gpx = func(path) {
    var rte = [];  var trk = [];  var cur = nil;  var text = "";  var depth_name = nil;
    var names = { rte: nil, trk: nil, meta: nil };
    var stack = [];
    var on_start = func(name, attrs) {
        append(stack, name);
        text = "";
        if (name == "rtept" or name == "trkpt") {
            cur = { lat: num(attrs["lat"] or ""), lon: num(attrs["lon"] or ""), ele: nil, name: "" };
            if (cur.lat == nil or cur.lon == nil) cur = nil;
        }
    };
    var on_data = func(t) { text ~= t; };
    var on_end = func(name) {
        var parent = (size(stack) >= 2) ? stack[size(stack) - 2] : "";
        if (cur != nil and name == "ele" and (parent == "rtept" or parent == "trkpt")) cur.ele = num(fsim_trim(text));
        elsif (cur != nil and name == "name" and (parent == "rtept" or parent == "trkpt")) cur.name = fsim_trim(text);
        elsif (name == "name" and contains(names, parent == "metadata" ? "meta" : parent) and names[parent == "metadata" ? "meta" : parent] == nil)
            names[parent == "metadata" ? "meta" : parent] = fsim_trim(text);
        elsif (cur != nil and (name == "rtept" or name == "trkpt")) { append(name == "rtept" ? rte : trk, cur);  cur = nil; }
        if (size(stack)) pop(stack);
        text = "";
    };
    #CLAUDE+ 0.21.1: a missing file is found with io.stat before parsexml, which logs an alert for it
    if (io.stat(path) == nil) {
        var s = -1;  for (var i = 0; i < size(path); i += 1) if (path[i] == `/`) s = i;
        var dir = substr(path, 0, s + 1);
        var found = [];
        var ls = call(func { return directory(dir); }, [], nil, nil, var lerr = []);
        if (!size(lerr) and ls != nil) foreach (var f; ls) if (size(f) > 4 and substr(f, size(f) - 4) == ".gpx") append(found, f);
        course_problem("error", "no_file", sprintf("no file %s in %s%s", substr(path, s + 1), dir,
                       size(lerr) ? "" : (size(found) ? "; .gpx files there: " ~ string.join(", ", sort(found, cmp)) : "; no .gpx files there")));
        return nil;
    }
    var err = [];
    call(parsexml, [path, on_start, on_end, on_data, nil], nil, nil, err);
    if (size(err)) { course_problem("error", "unreadable", "cannot read " ~ path ~ ": " ~ err[0]);  return nil; }
    var use_rte = size(rte) > 0;
    return { points: use_rte ? rte : trk, kind: use_rte ? "rtept" : "trkpt", name: use_rte ? (names.rte or names.meta) : (names.trk or names.meta),
             count_rte: size(rte), count_trk: size(trk) };
};

#CLAUDE+ 0.21.1: records a problem of the course being loaded and prints it on one line.
var course_problem = func(level, code, text, leg = nil) {
    append(course_problems, { level: level, code: code, text: text, leg: leg });
    print("course: " ~ level ~ ": " ~ text);
};

var fsim_trim = func(t) {
    var a = 0;  var b = size(t);
    while (a < b and (t[a] == 32 or t[a] == 9 or t[a] == 10 or t[a] == 13)) a += 1;
    while (b > a and (t[b - 1] == 32 or t[b - 1] == 9 or t[b - 1] == 10 or t[b - 1] == 13)) b -= 1;
    return substr(t, a, b - a);
};

#CLAUDE+ A point's name split into its words and its key=value tags: { name, tags }.
var course_name_tags = func(name) {
    var words = [];  var tags = {};
    foreach (var w; split(" ", name)) {
        if (w == "") continue;
        var k = find("=", w);
        if (k > 0) tags[substr(w, 0, k)] = substr(w, k + 1);
        else append(words, w);
    }
    return { name: string.join(" ", words), tags: tags };
};

#CLAUDE+ East and north metres of (lat, lon) from (lat0, lon0), flat earth at their mean latitude.
var course_en = func(lat0, lon0, lat, lon) {
    var c = math.cos(0.5 * (lat0 + lat) * D2R);
    return [(lon - lon0) * 111320.0 * c, (lat - lat0) * 110574.0 + (lat - lat0) * 1000.0 * math.sin(lat0 * D2R) * math.sin(lat0 * D2R)];
};

#CLAUDE+ Douglas-Peucker on xy, [[x, y], ...], keeping the indices in keep: the indices of the points that stay, in order. Iterative, as a track
#CLAUDE+ of a thousand points would go too deep for recursion.
var course_simplify = func(xy, tol, keep) {
    var n = size(xy);
    if (n < 3 or tol <= 0.0) { var all = [];  for (var i = 0; i < n; i += 1) append(all, i);  return all; }
    var mark = setsize([], n);
    forindex (var i; mark) mark[i] = 0;
    mark[0] = 1;  mark[n - 1] = 1;
    foreach (var k; keep) mark[k] = 1;
    #CLAUDE+ the kept points split the line into spans, each simplified on its own
    var spans = [];  var a = 0;
    for (var i = 1; i < n; i += 1) if (mark[i]) { append(spans, [a, i]);  a = i; }
    while (size(spans)) {
        var sp = pop(spans);
        var i0 = sp[0];  var i1 = sp[1];
        if (i1 - i0 < 2) continue;
        var ax = xy[i0][0];  var ay = xy[i0][1];
        var dx = xy[i1][0] - ax;  var dy = xy[i1][1] - ay;
        var L = math.sqrt(dx * dx + dy * dy);
        var dmax = -1.0;  var imax = -1;
        for (var i = i0 + 1; i < i1; i += 1) {
            var px = xy[i][0] - ax;  var py = xy[i][1] - ay;
            var d = (L > 1e-6) ? math.abs(dy * px - dx * py) / L : math.sqrt(px * px + py * py);
            if (d > dmax) { dmax = d;  imax = i; }
        }
        if (dmax > tol) { mark[imax] = 1;  append(spans, [i0, imax]);  append(spans, [imax, i1]); }
    }
    var out = [];
    forindex (var i; mark) if (mark[i]) append(out, i);
    return out;
};

#CLAUDE+ 0.22.1: the ground under leg l at s m along it, ft, from its profile; nil without one.
var course_ground = func(l, s) {
    var pr = l.profile;
    var n = size(pr);
    if (n < 2) return nil;
    if (s <= pr[0][0]) return pr[0][1];
    if (s >= pr[n - 1][0]) return pr[n - 1][1];
    var lo = 0;  var hi = n - 1;
    while (hi - lo > 1) { var mid = int((lo + hi) / 2);  if (pr[mid][0] <= s) lo = mid; else hi = mid; }
    var ds = pr[hi][0] - pr[lo][0];
    return (ds > 0.01) ? pr[lo][1] + (pr[hi][1] - pr[lo][1]) * (s - pr[lo][0]) / ds : pr[lo][1];
};

#CLAUDE+ 0.22.1: the height wanted over leg l at s m along it, ft above sea level. Between two points set above ground, with a ground profile from
#CLAUDE+ the file, it follows the ground: the ground there plus the height above ground, run straight from one point's to the next. Otherwise
#CLAUDE+ it runs straight from one point's height above sea level to the next, a point set above ground taken at its own ground. Never below
#CLAUDE+ the ground there plus COURSE_MIN_AGL_FT, with a profile, or the leg's highest ground plus that, without one.
var course_leg_h = func(l, s) {
    var f = math.clamp(s / math.max(l.length_m, 0.1), 0.0, 1.0);
    var gr = course_ground(l, s);
    var h = (l["agl"] and gr != nil) ? gr + l.agl_a + (l.agl_b - l.agl_a) * f : l.alt_a + (l.alt_b - l.alt_a) * f;
    var fl = (gr != nil) ? gr + COURSE_MIN_AGL_FT : ((l["ground_max_m"] != nil) ? l.ground_max_m / 0.3048 + COURSE_MIN_AGL_FT : -1e9);
    return math.max(h, fl);
};

var course_load = func(path, opts = nil) {
    opts = opts or {};
    course_problems = [];
    var full = path;
    if (size(path) and path[0] != `/` and !(size(path) > 1 and path[1] == `:`)) {
        var s = -1;
        for (var i = 0; i < size(FSIM_FILE); i += 1) if (FSIM_FILE[i] == `/` or FSIM_FILE[i] == `\\`) s = i;
        full = substr(FSIM_FILE, 0, s + 1) ~ path;
    }
#CLAUDE-    var gp = read_gpx(full);   # not g, which is gravity
    #CLAUDE~ 0.32.3: opts.raw, the points in memory, [{ lat, lon, name }], for a course made in fSim, the drop run's
    var gp = (opts["raw"] != nil) ? { points: opts.raw, kind: "rtept", count_rte: size(opts.raw), count_trk: 0, name: opts["name"] } : read_gpx(full);   # not g, which is gravity
    if (gp == nil) return nil;
    var raw = gp.points;
    #CLAUDE+ 0.30.0: opts.ele "ignore": the file's <ele> left out, for a file whose <ele> is a planned altitude, not the ground, as the Oslo raid's;
    #CLAUDE+ opts.from and opts.to: only the points from the one so named to the one so named, a name matching its whole or its first word, so
    #CLAUDE+ "WP3" is "WP3 - Skudesnes Landfall (Karmoy)" and not "WP30"
    if (opts["ele"] == "ignore") foreach (var p; raw) p.ele = nil;
    if (opts["from"] != nil or opts["to"] != nil) {
        var nm_is = func(p, w) { var nm = p.name or "";  return nm == w or (size(nm) > size(w) and substr(nm, 0, size(w) + 1) == w ~ " "); };
        var i0 = 0;  var i1 = size(raw) - 1;
        if (opts["from"] != nil) { i0 = -1;  forindex (var i; raw) if (nm_is(raw[i], opts.from)) { i0 = i;  break; } }
        if (opts["to"] != nil and i0 >= 0) { i1 = -1;  for (var i = i0 + 1; i < size(raw); i += 1) if (nm_is(raw[i], opts.to)) { i1 = i;  break; } }
        if (i0 < 0 or i1 < 0) { course_problem("error", "from_to", sprintf("%s: no point named %s", full, (i0 < 0) ? opts.from : opts.to));  return nil; }
        raw = subvec(raw, i0, i1 - i0 + 1);
    }
    if (size(raw) < 2) { course_problem("error", "too_few_points", sprintf("%s has %d route and %d track points; a course needs 2", full, gp.count_rte, gp.count_trk));  return nil; }

    #CLAUDE+ drop duplicates, split the names into words and tags, local metres from the first point
    var pts = [];  var xy = [];  var keep = [];
    var lat0 = raw[0].lat;  var lon0 = raw[0].lon;
    foreach (var p; raw) {
        var e = course_en(lat0, lon0, p.lat, p.lon);
        if (size(xy)) {
            var q = xy[size(xy) - 1];
            if (math.sqrt((e[0] - q[0]) * (e[0] - q[0]) + (e[1] - q[1]) * (e[1] - q[1])) < COURSE_DUP_M) continue;
        }
        var nt = course_name_tags(p.name or "");
        if (size(keys(nt.tags))) append(keep, size(pts));
        append(pts, { lat: p.lat, lon: p.lon, ele: p.ele, name: nt.name, tags: nt.tags });
        append(xy, e);
    }
    var tol = (opts["simplify_m"] != nil) ? opts.simplify_m : ((gp.kind == "trkpt") ? COURSE_SIMPLIFY_M : 0.0);
    var idx = course_simplify(xy, tol, keep);

    #CLAUDE+ the course's points, with heights; the ground along each leg from the points before simplifying
    var has_ele = 0;  var all_zero = 1;
    foreach (var p; pts) if (p.ele != nil) { has_ele = 1;  if (p.ele != 0) all_zero = 0; }
    var cp = [];
    forindex (var k; idx) {
        var p = pts[idx[k]];
        var n = k + 1;
        #CLAUDE+ 0.22.1: the height wanted and what it is measured from, "asl" or "agl". Each step overrides the one before, so the most specific
        #CLAUDE+ given wins: the default opts.alt_ft and opts.alt_ref, then opts.points[n], then the name tags alt= (in alt_ref), asl= or agl=
        var ref = opts["alt_ref"] or "asl";
        var alt = opts["alt_ft"] or COURSE_ALT_FT;
        var po = (opts["points"] != nil) ? opts.points[n] : nil;
        if (po != nil and po["alt_ft"] != nil) alt = po.alt_ft;
        if (po != nil and po["alt_ref"] != nil) ref = po.alt_ref;
        if (p.tags["alt"] != nil and num(p.tags.alt) != nil) alt = num(p.tags.alt);
        if (p.tags["asl"] != nil and num(p.tags.asl) != nil) { alt = num(p.tags.asl);  ref = "asl"; }
        if (p.tags["agl"] != nil and num(p.tags.agl) != nil) { alt = num(p.tags.agl);  ref = "agl"; }
        #CLAUDE+ the ground at the point: the file's <ele>, else FlightGear's terrain if it is loaded there, else unknown
        var gnd = (p.ele != nil and !all_zero) ? p.ele / 0.3048 : nil;
        if (gnd == nil and ref == "agl") {
            var gi = call(func { return geodinfo(p.lat, p.lon); }, [], nil, nil, var gerr = []);
            if (!size(gerr) and gi != nil and gi[0] != nil) gnd = gi[0] / 0.3048;
        }
        append(cp, { n: n, lat: p.lat, lon: p.lon, alt_set: alt, alt_ref: ref, ground_ft: gnd,
                     alt_ft: (ref == "agl") ? ((gnd != nil) ? gnd + alt : nil) : alt,
                     name: (p.name != "") ? p.name : sprintf("%d", n), ele_m: p.ele, tags: p.tags, raw: idx[k] });
    }
    foreach (var q; cp) if (q.alt_ft == nil) {
        course_problem("error", "agl_no_ground", sprintf("point %d %s: %.0f ft above ground was asked for, but the ground there is not known: the file has no elevation and FlightGear has no terrain loaded there", q.n, q.name, q.alt_set));
        return nil;
    }
    var loop = opts["loop"] ? 1 : 0;
    var legs = [];  var total = 0.0;
    var nlegs = size(cp) - 1 + loop;
    for (var i = 0; i < nlegs; i += 1) {
        var a = cp[i];  var b = cp[math.mod(i + 1, size(cp))];
        var n = i + 1;
        var spd = opts["speed_kt"] or (fS.state.speed or 200.0);
        if (loop and i == nlegs - 1 and opts["return_speed_kt"] != nil) spd = opts.return_speed_kt;   #CLAUDE~ 0.22.2: below opts.legs and spd=, was above them
        if (opts["legs"] != nil and opts.legs[n] != nil and opts.legs[n]["speed_kt"] != nil) spd = opts.legs[n].speed_kt;
        if (a.tags["spd"] != nil and num(a.tags.spd) != nil) spd = num(a.tags.spd);
        var e = course_en(a.lat, a.lon, b.lat, b.lon);
        var len = math.sqrt(e[0] * e[0] + e[1] * e[1]);
        var gmax = nil;
        if (has_ele) {
            var r0 = a.raw;  var r1 = (i + 1 < size(cp)) ? b.raw : size(pts) - 1;
            for (var r = r0; r <= r1; r += 1) if (pts[r].ele != nil and (gmax == nil or pts[r].ele > gmax)) gmax = pts[r].ele;
            if (i + 1 >= size(cp) and pts[0].ele != nil and (gmax == nil or pts[0].ele > gmax)) gmax = pts[0].ele;
        }
        #CLAUDE+ 0.22.1: the ground profile along the leg, [s m, ground ft] from the file's points before simplifying, in order along the leg
        var prof = [];
        if (has_ele and !all_zero) {
            var ua = xy[a.raw];  var ub = (i + 1 < size(cp)) ? xy[b.raw] : xy[0];
            var dx = ub[0] - ua[0];  var dy = ub[1] - ua[1];  var dl = math.max(math.sqrt(dx * dx + dy * dy), 0.1);
            var rr = [];
            var r1 = (i + 1 < size(cp)) ? b.raw : size(pts) - 1;
            for (var r = a.raw; r <= r1; r += 1) append(rr, r);
            if (i + 1 >= size(cp)) append(rr, 0);
            foreach (var r; rr) if (pts[r].ele != nil) {
                var sr = ((xy[r][0] - ua[0]) * dx + (xy[r][1] - ua[1]) * dy) / dl * len / dl;
                append(prof, [math.clamp(sr, 0.0, len), pts[r].ele / 0.3048]);
            }
            if (size(prof) < 2) prof = [];
        }
        var lg = { n: n, from: a.n, to: b.n, length_m: len, course_deg: wrap360(math.atan2(e[0], e[1]) * R2D), speed_kt: spd,
                   ground_max_m: gmax, turn_deg: 0.0, lead_m: 0.0, alt_a: a.alt_ft, alt_b: b.alt_ft, profile: prof,
                   agl: (a.alt_ref == "agl" and b.alt_ref == "agl" and size(prof) >= 2), agl_a: a.alt_set, agl_b: b.alt_set };
        lg.path_deg = math.atan2((b.alt_ft - a.alt_ft) * 0.3048, math.max(len, 1.0)) * R2D;
        append(legs, lg);
        total += len;
    }

    if (size(cp) < 2 or total < 1.0) { course_problem("error", "too_few_points", sprintf("%s has fewer than 2 points more than %.0f m apart", full, COURSE_DUP_M));  return nil; }

    #CLAUDE+ the turn at the end of each leg, and the checks
    var warnings = [];
    var tb = math.tan(math.min(COURSE_BANK_DEG, fS.state.perf.max_bank_angle) * D2R);
    var race = (opts["race"] != nil) ? opts.race : 0;   #CLAUDE+ 0.25.0: a race circuit has its own turn check, race_leg, and flies 15-25 m up, so no turn or ground warnings
    forindex (var i; legs) {
        var l = legs[i];
        var nx = (i + 1 < size(legs)) ? legs[i + 1] : (loop ? legs[0] : nil);
        if (nx != nil) {
            l.turn_deg = wrap180(nx.course_deg - l.course_deg);
            var v = math.min(l.speed_kt, nx.speed_kt) * kts_to_mps;
            var R = v * v / (g * tb);
            l.lead_m = R * math.tan(math.min(math.abs(l.turn_deg), 179.0) * 0.5 * D2R);
            if (!race and l.lead_m > 0.5 * math.min(l.length_m, nx.length_m))   #CLAUDE~ 0.25.0: not for a race
                course_problem("warning", "turn", sprintf("turn of %.0f deg at point %d needs %.0f m each side at %.0f kt, %.0f deg bank; the legs are %.0f and %.0f m",
                                         l.turn_deg, l.to, l.lead_m, math.min(l.speed_kt, nx.speed_kt), COURSE_BANK_DEG, l.length_m, nx.length_m), l.n);
        }
        if (math.abs(l.path_deg) > COURSE_MAX_PATH_DEG)
            course_problem("warning", "path", sprintf("leg %d %s at %.0f deg", l.n, l.path_deg > 0 ? "climbs" : "descends", math.abs(l.path_deg)), l.n);
        #CLAUDE+ 0.21.1: speed and climb for the aircraft loaded now, at the leg's mean height
        var a = cp[l.from - 1];  var b = cp[math.mod(l.to - 1, size(cp))];
        var h_ft = 0.5 * (a.alt_ft + b.alt_ft);
        var rho = air_density(h_ft * 0.3048);
        var v = l.speed_kt * kts_to_mps;
        var qS = 0.5 * rho * v * v * fS.state.perf.wing_area_m2;
        var CL = weight_N / math.max(qS, 1.0);
        var excess = thrust_at(fS.state, v, rho) - qS * (C_D0 + K_IND * CL * CL);
        var vs = v_stall_1g({ alt_ft: h_ft, perf: fS.state.perf, flaps: 0.0 });
        var rate_av = excess * v / weight_N;                                   # m/s
        var rate_need = (b.alt_ft - a.alt_ft) * 0.3048 * v / math.max(l.length_m, 1.0);
        #CLAUDE+ 0.22.1: following the ground, the steepest climb along the profile, over 200 m or more, and the least height over it
        var clear_min = nil;
        if (size(l.profile) >= 2) {
            var pr = l.profile;  var j0 = 0;
            for (var j = 0; j < size(pr); j += 1) {
                var hj = course_leg_h(l, pr[j][0]);
                var cj = hj - pr[j][1];
                if (clear_min == nil or cj < clear_min) clear_min = cj;
                while (j0 < j and pr[j][0] - pr[j0][0] > 200.0) {
                    var r = (hj - course_leg_h(l, pr[j0][0])) * 0.3048 * v / (pr[j][0] - pr[j0][0]);
                    if (r > rate_need) rate_need = r;
                    j0 += 1;
                }
            }
        }
        if (v < COURSE_SLOW_VS * vs)
            course_problem("warning", "slow", sprintf("leg %d at %.0f kt is below %.1f x the %.0f kt stall speed at %.0f ft", l.n, l.speed_kt, COURSE_SLOW_VS, vs / kts_to_mps, h_ft), l.n);
        elsif (excess < 0.0)
            course_problem("warning", "fast", sprintf("leg %d: %.0f kt cannot be held level at %.0f ft, drag is %.0f N over the thrust", l.n, l.speed_kt, h_ft, -excess), l.n);
        if (rate_need > 0.0 and excess >= 0.0 and rate_need > COURSE_CLIMB_FRAC * rate_av)   # not again for a leg already too fast
            course_problem("warning", "climb", sprintf("leg %d climbs at %.0f ft/min; at %.0f kt and %.0f ft the aircraft manages %.0f ft/min", l.n,
                           rate_need * 196.85, l.speed_kt, h_ft, math.max(rate_av, 0.0) * 196.85), l.n);
        if (race) {}                                                          #CLAUDE+ 0.25.0: not for a race
        elsif (clear_min != nil) {                                            #CLAUDE~ 0.25.0: was if
            if (clear_min < COURSE_CLEAR_FT)
                course_problem("warning", "ground", sprintf("leg %d comes within %.0f ft of the ground; less than %.0f ft", l.n, clear_min, COURSE_CLEAR_FT), l.n);
        }
        elsif (l.ground_max_m != nil and math.min(a.alt_ft, b.alt_ft) - l.ground_max_m / 0.3048 < COURSE_CLEAR_FT)
            course_problem("warning", "ground", sprintf("leg %d is %.0f ft over the highest ground along it, %.0f ft; less than %.0f ft", l.n,
                           math.min(a.alt_ft, b.alt_ft) - l.ground_max_m / 0.3048, l.ground_max_m / 0.3048, COURSE_CLEAR_FT), l.n);
    }
    if (has_ele and all_zero) course_problem("warning", "no_elevation", "ele is 0 at every point: the file was probably saved without elevation data, so the ground is not known");
    foreach (var pr; course_problems) if (pr.level == "warning") append(warnings, pr.text);

    var name = opts["name"] or gp.name;
    if (name == nil or name == "") {
        var s = -1;  for (var i = 0; i < size(full); i += 1) if (full[i] == `/`) s = i;
        name = substr(full, s + 1);
    }
    var c = { name: name, file: full, kind: gp.kind, raw_count: size(raw), points: cp, legs: legs, loop: loop, length_m: total,
              has_ele: has_ele and !all_zero, warnings: warnings, problems: course_problems };
    COURSES[name] = c;
    course_info(c, 1);   # the warnings were printed as they were found
    return c;
};

#CLAUDE+ Prints a course: by name, or the course hash itself.
var course_info = func(c, quiet_warnings = 0) {
    if (typeof(c) == "scalar") c = COURSES[c];
    if (c == nil) { print("course_info: no such course; loaded: " ~ string.join(", ", keys(COURSES)));  return; }
    print(sprintf("course \"%s\": %d points from %d %s, %d legs%s, %.1f km; from %s", c.name, size(c.points), c.raw_count, c.kind, size(c.legs),
                  c.loop ? " looped" : "", c.length_m / 1000.0, c.file));
    print("  leg  from -> to            km  course  turn after  kt    alt ft  ground max ft (m)");   #CLAUDE~ 0.21.1: alt ft, the height over the end point; ground in ft and m
    var nrows = size(c.legs);
    if (nrows > 40) nrows = 30;   # a track loaded without simplifying has a leg every 50 m
    for (var li = 0; li < nrows; li += 1) {
        var l = c.legs[li];
        var b = c.points[math.mod(l.to - 1, size(c.points))];
        print(sprintf("  %3d  %-8s -> %-8s %6.2f   %5.1f      %+6.1f  %4.0f  %6.0f%s  %s", l.n, substr(c.points[l.from - 1].name, 0, 8), substr(b.name, 0, 8),
                      l.length_m / 1000.0, l.course_deg, l.turn_deg, l.speed_kt, b.alt_ft,   #CLAUDE+ 0.22.1: above sea level; a point set above ground at its ground
                      (b.alt_ref == "agl") ? sprintf(" (%.0f agl%s)", b.alt_set, l.agl ? ", follows the ground" : "") : "",
                      (l.ground_max_m == nil) ? "-" : sprintf("%.0f (%.0f)", l.ground_max_m / 0.3048, l.ground_max_m)));
    }
    if (nrows < size(c.legs)) print(sprintf("  ... and %d more legs", size(c.legs) - nrows));
    if (!quiet_warnings) foreach (var w; c.warnings) print("  warning: " ~ w);
};

########################## pylon racing: the circuit (0.25.0) ###########################
#CLAUDE+ A race circuit is a course with gates. race_load(path, opts) loads the GPX file with course_load, always closed (loop) and with heights above
#CLAUDE+ the ground, then makes a gate of every point, checks what a race needs, and places the pylons as FlightGear models. race_clear() takes them
#CLAUDE+ down; so do loading another race and reloading fSim. An abort of a race run keeps them, so it can be flown again.
#CLAUDE+ Gate types:
#CLAUDE+   air     two pylons, flown through between them wings level, within RACE_LEVEL_TOL_DEG; the course point is between the pylons
#CLAUDE+   start   an air gate that starts and finishes the lap, with the start speed cap; point 1 is the start gate unless tagged otherwise
#CLAUDE+   knife   two pylons, flown through in knife-edge, 90 deg of bank, knife=L or R the wing down (the 2006-2010 format)
#CLAUDE+   pylon   one pylon, flown round on side=L or R: the course point is the pylon itself (the chicane is a row of these)
#CLAUDE+   quadro  four pylons in a square of side w round the point (the 2006-2010 format); flown in stage 4
#CLAUDE+           0.27.0: flown in the Red Bull format, through the square twice in knife-edge: on dir=, then a 270 deg turn to turn= (L or R, default R)
#CLAUDE+           and through again at right angles, on dir - 90 after a turn to the right, dir + 90 to the left
#CLAUDE+   wp      a turn point with no pylons
#CLAUDE+ Gate keys, as name tags in the point's <name> or as opts.points[n] in the race_load call, the tag winning; with defaults:
#CLAUDE+   type=  air (point 1: start)        w=     gap between the pylons, m, opts.w, else RACE_GATE_W_M 13.5
#CLAUDE+   side=  L or R, for a pylon: the side of the aircraft the pylon passes on; default the inside of the turn there
#CLAUDE+   knife= L or R, for a knife gate: the wing down; 0.27.0 for a quadro, the wing down on its first pass, default the side of its turn
#CLAUDE+   knife2= L or R, for a quadro: the wing down on its second pass, default knife=     turn= L or R, a quadro's 270 deg turn, default R
#CLAUDE+   hmin= hmax=  the height window at the gate, m above the ground, RACE_HMIN_M 15 and RACE_HMAX_M 25
#CLAUDE+   vmin= vmax=  the speed window at the gate, kt; the start gate's vmax RACE_START_VMAX_KT 200
#CLAUDE+   man=   the manoeuvre for the leg after this gate: turn (default), vtm, hammerhead (stage 4)
#CLAUDE+   dir=   the gate's direction of flight, deg true; default the mean of the legs in and out
#CLAUDE+ Height wanted: unless set, every point is RACE_ALT_M, the middle of the window, above the ground.
#CLAUDE+ Problems, in course_problems: errors no_ground (a gate whose ground is unknown, so no pylon can be placed) and race_param (a value out of range:
#CLAUDE+ hmin >= hmax, vmin >= vmax, an unknown type, side or knife missing); warnings gate_narrow (the gap less than the wingspan plus 2 x
#CLAUDE+ RACE_TIP_CLEAR_M), gate_low (hmin below the 15 m below which the rules disqualify), race_leg (a leg too short for the turns at its ends at
#CLAUDE+ RACE_G and a straight of RACE_GATE_STRAIGHT_S through each gate).
#CLAUDE+ Pylons: RACE_PYLON_DIR holds pylon_blue.ac and pylon_red.ac, cones 25 m tall, 5.0 m base and 0.75 m tip diameter with white bands at 15 m
#CLAUDE+ and the tip; air and start gates blue, the others red. Each is placed with add-model at a fixed position on the ground, found again by its
#CLAUDE+ fsim-pylon child, and removed by removing its /models/model node.
var RACE_GATE_W_M       = 13.5;   # m     gap between a gate's pylons
var RACE_HMIN_M         = 15.0;   # m     the gate window's bottom, above the ground; the rules disqualify a run below 15 m between gates
var RACE_HMAX_M         = 25.0;   # m     the gate window's top
var RACE_ALT_M          = 20.0;   # m     the height wanted, above the ground, unless set
var RACE_START_VMAX_KT  = 200.0;  # kt    start gate speed cap
var RACE_LEVEL_TOL_DEG  = 15.0;   # deg   wings level through an air gate within this
var RACE_TIP_CLEAR_M    = 2.0;    # m     the least clearance each side between a wingtip and a pylon, for the gate_narrow warning
var RACE_G              = 10.0;   # g     the race load limit, for the race_leg check
var RACE_GATE_BETA_DEG  = 5.0;    #CLAUDE+ 0.27.1: deg   the most sideslip for the line-up at an air gate
var RACE_KNIFE_PAD_S    = 0.3;    #CLAUDE+ 0.27.0: s     a knife crossing's straight: the roll to knife-edge at the roll rate plus this, before it
var RACE_KNIFE_OUT_S    = 0.1;    #CLAUDE+ 0.27.0: s     and knife-edge held this long past it
var RACE_GATE_STRAIGHT_S = 1.0;   # s     the straight through each gate, centred on it: room to roll level and steady after a turn; 0.25.1, was 0.5
var RACE_PYLON_DIR      = "./fSim_pylons/";   # relative to fSim.nas, as modelPath (section 4.6)
#CLAUDE-var RACE_TYPES          = { air: 1, start: 1, knife: 1, pylon: 1, quadro: 1, wp: 1 };
var RACE_TYPES          = { air: 1, start: 1, knife: 1, pylon: 1, quadro: 1, wp: 1, bridge: 1 };   #CLAUDE~ 0.28.3: bridge
#CLAUDE+ 0.28.3: type=bridge, a gate under a bridge's deck, as the 2003-2010 Budapest races flew the Chain Bridge (Rob's decision). It has no
#CLAUDE+ pylons: w, default RACE_BRIDGE_W_M 40, is the channel between the piers to fly through; hmin and hmax, the window under the deck, must
#CLAUDE+ be given, and agl= the height to fly at. Its ground is the water's: the lowest of geodinfo at the point and RACE_BRIDGE_PROBE_M before and
#CLAUDE+ after it, as at the deck geodinfo answers the deck's top; the point's height is taken from there. Through the channel above hmax the
#CLAUDE+ aircraft has struck the deck, outside it a pier: a DNF each. Below hmin it is too low, by the rule set. The wings level and the climb
#CLAUDE+ rules hold as at an air gate. The 15 m rule and the pull-up rule are not judged from the gate before a bridge to the gate after it.
var RACE_BRIDGE_W_M     = 40.0;   # m     a bridge gate's channel, unless w= is given
var RACE_BRIDGE_PROBE_M = 40.0;   # m     before and after a bridge gate, where the water is looked for
var RACES = {};
var race_pylon_nodes = [];        # the /models/model nodes of the pylons placed

#CLAUDE+ A gate key for point n: the name tag, else opts.points[n], else the default.
var race_key = func(opts, n, tags, key, dflt) {
    if (tags[key] != nil) return tags[key];
    var po = (opts["points"] != nil) ? opts.points[n] : nil;
    if (po != nil and po[key] != nil) return po[key];
    return dflt;
};

#CLAUDE+ The lat and lon e and n metres from (lat, lon), flat earth as course_en.
var race_offset = func(lat, lon, e, n) {
    return [lat + n / 110574.0, lon + e / (111320.0 * math.cos(lat * D2R))];
};

#CLAUDE+ The wingspan of the aircraft loaded, m, from aspect_ratio and wing_area_m2; nil without an aspect ratio.
var race_wingspan = func {
    var ar = fS.state.perf["aspect_ratio"];
    return (ar != nil) ? math.sqrt(ar * fS.state.perf.wing_area_m2) : nil;
};

var race_load = func(path, opts = nil) {
    opts = opts or {};
    var o = {};
    foreach (var k; keys(opts)) o[k] = opts[k];
    o.loop = 1;
    o.race = 1;
    if (o["alt_ref"] == nil) o.alt_ref = "agl";
    if (o["alt_ft"] == nil) o.alt_ft = RACE_ALT_M / 0.3048;
    var c = course_load(path, o);
    if (c == nil) return nil;
    var bad = 0;
    var gates = [];
    var np = size(c.points);
    forindex (var i; c.points) {
        var p = c.points[i];
        var n = p.n;
        var tg = p.tags;
        var type = race_key(o, n, tg, "type", (n == 1) ? "start" : "air");
        if (!contains(RACE_TYPES, type)) { course_problem("error", "race_param", sprintf("point %d %s: unknown gate type %s", n, p.name, type));  bad = 1;  continue; }
        var g_ = { n: n, name: p.name, type: type, lat: p.lat, lon: p.lon,
                   w: num(race_key(o, n, tg, "w", o["w"] or RACE_GATE_W_M)) or RACE_GATE_W_M,   #CLAUDE~ 0.25.1: opts.w for every gate
                   side: race_key(o, n, tg, "side", nil), knife: race_key(o, n, tg, "knife", nil),
                   knife2: race_key(o, n, tg, "knife2", nil), turn: race_key(o, n, tg, "turn", nil),   #CLAUDE+ 0.27.0: a quadro's
                   hmin: num(race_key(o, n, tg, "hmin", RACE_HMIN_M)), hmax: num(race_key(o, n, tg, "hmax", RACE_HMAX_M)),
                   vmin: num(race_key(o, n, tg, "vmin", 0)), vmax: num(race_key(o, n, tg, "vmax", (type == "start") ? RACE_START_VMAX_KT : 0)),
                   man: race_key(o, n, tg, "man", "turn"), dir_deg: nil, ground_m: nil, pylons: [] };
        #CLAUDE+ the direction of flight through the gate: dir=, else the mean of the leg in and the leg out
        var dd = race_key(o, n, tg, "dir", nil);
        var lin = c.legs[math.mod(i - 1 + size(c.legs), size(c.legs))];  var lout = c.legs[i];
        if (dd != nil and num(dd) != nil) g_.dir_deg = wrap360(num(dd));
        elsif (g_.man == "vtm" or g_.man == "hammerhead") g_.dir_deg = lin.course_deg;   #CLAUDE+ 0.26.0: a VTM gate faces the leg in: the pull-up follows it; 0.26.1 a hammerhead's too
        else {
            var gx = math.sin(lin.course_deg * D2R) + math.sin(lout.course_deg * D2R);
            var gy = math.cos(lin.course_deg * D2R) + math.cos(lout.course_deg * D2R);
            g_.dir_deg = (gx * gx + gy * gy > 1e-4) ? wrap360(math.atan2(gx, gy) * R2D) : lout.course_deg;
        }
        #CLAUDE+ checks
        if (g_.hmin == nil or g_.hmax == nil or g_.hmin >= g_.hmax) { course_problem("error", "race_param", sprintf("point %d %s: height window %s to %s m", n, p.name, g_.hmin, g_.hmax));  bad = 1; }
        if (g_.vmax != nil and g_.vmax > 0 and g_.vmin != nil and g_.vmin >= g_.vmax) { course_problem("error", "race_param", sprintf("point %d %s: speed window %s to %s kt", n, p.name, g_.vmin, g_.vmax));  bad = 1; }
        if (type == "pylon" and g_.side != "L" and g_.side != "R") {
            #CLAUDE+ a pylon's side defaults from the turn there: the pylon on the inside of the turn, so R for a turn to the right
            var tn = wrap180(lout.course_deg - lin.course_deg);
            if (g_.side == nil and math.abs(tn) > 1.0) g_.side = (tn > 0.0) ? "R" : "L";
            else { course_problem("error", "race_param", sprintf("point %d %s: a pylon needs side=L or side=R, and there is no turn to take it from", n, p.name));  bad = 1; }
        }
        if (g_.man != "turn" and g_.man != "vtm" and g_.man != "hammerhead") { course_problem("error", "race_param", sprintf("point %d %s: man=%s; turn, vtm or hammerhead", n, p.name, g_.man));  bad = 1; }   #CLAUDE+ 0.26.0; 0.26.1 hammerhead
        #CLAUDE+ 0.26.1: tilt= for a VTM, deg from the vertical, 0 to 75; pivot= L or R for a hammerhead
        var tl = race_key(o, n, tg, "tilt", nil);
        if (tl != nil) { g_.tilt = num(tl);  if (g_.tilt == nil or g_.tilt < 0 or g_.tilt > 75) { course_problem("error", "race_param", sprintf("point %d %s: tilt=%s; 0 to 75 deg", n, p.name, tl));  bad = 1; } }
        var pv = race_key(o, n, tg, "pivot", nil);
        if (pv != nil) { g_.pivot = pv;  if (pv != "L" and pv != "R") { course_problem("error", "race_param", sprintf("point %d %s: pivot=%s; L or R", n, p.name, pv));  bad = 1; } }
        if (type == "knife" and g_.knife != "L" and g_.knife != "R") { course_problem("error", "race_param", sprintf("point %d %s: a knife gate needs knife=L or knife=R", n, p.name));  bad = 1; }
        #CLAUDE+ 0.27.0: a quadro's turn and knife sides
        if (type == "quadro") {
            if (g_.turn == nil) g_.turn = "R";
            if (g_.knife == nil) g_.knife = g_.turn;
            if (g_.knife2 == nil) g_.knife2 = g_.knife;
            foreach (var kk; [["turn", g_.turn], ["knife", g_.knife], ["knife2", g_.knife2]])
                if (kk[1] != "L" and kk[1] != "R") { course_problem("error", "race_param", sprintf("point %d %s: a quadro's %s= must be L or R", n, p.name, kk[0]));  bad = 1; }
        }
        #CLAUDE+ 0.28.3: a bridge gate's window and channel
        if (type == "bridge") {
            if (race_key(o, n, tg, "hmin", nil) == nil or race_key(o, n, tg, "hmax", nil) == nil) { course_problem("error", "race_param", sprintf("point %d %s: a bridge gate needs hmin= and hmax=, its window under the deck", n, p.name));  bad = 1; }
            if (race_key(o, n, tg, "w", nil) == nil and o["w"] == nil) g_.w = RACE_BRIDGE_W_M;
        }
#CLAUDE-        if (g_.hmin != nil and g_.hmin < RACE_HMIN_M and type != "wp")
        if (g_.hmin != nil and g_.hmin < RACE_HMIN_M and type != "wp" and type != "bridge")   #CLAUDE~ 0.28.3: not a bridge's
            course_problem("warning", "gate_low", sprintf("point %d %s: the window's bottom, %.0f m, is below the 15 m the rules allow", n, p.name, g_.hmin), n);
        var span = race_wingspan();
        if (span != nil and (type == "air" or type == "start" or type == "knife") and g_.w < span + 2.0 * RACE_TIP_CLEAR_M)
            course_problem("warning", "gate_narrow", sprintf("point %d %s: a %.1f m gap leaves %.1f m each side of a %.1f m wingspan", n, p.name, g_.w, 0.5 * (g_.w - span), span), n);
        #CLAUDE+ the ground: the course's, else FlightGear's terrain
        g_.ground_m = (p.ground_ft != nil) ? p.ground_ft * 0.3048 : nil;
        if (g_.ground_m == nil) {
            var gi = call(func { return geodinfo(p.lat, p.lon); }, [], nil, nil, var gerr = []);
            if (!size(gerr) and gi != nil and gi[0] != nil) g_.ground_m = gi[0];
        }
        #CLAUDE+ 0.28.3: a bridge gate's ground is the water's, the lowest at the point and before and after it, and its height is from there
        if (type == "bridge" and p.ele_m == nil) {
            var hd0 = g_.dir_deg * D2R;
            foreach (var dd; [-RACE_BRIDGE_PROBE_M, RACE_BRIDGE_PROBE_M]) {
                var lp = race_offset(p.lat, p.lon, dd * math.sin(hd0), dd * math.cos(hd0));
                var gb = call(func { return geodinfo(lp[0], lp[1]); }, [], nil, nil, var gerr2 = []);
                if (!size(gerr2) and gb != nil and gb[0] != nil and (g_.ground_m == nil or gb[0] < g_.ground_m)) g_.ground_m = gb[0];
            }
        }
        if (type == "bridge" and g_.ground_m != nil and p.alt_ref == "agl") {
            p.ground_ft = g_.ground_m / 0.3048;
            p.alt_ft = p.ground_ft + p.alt_set;
            var hb = p.alt_set * 0.3048;
            if (hb < g_.hmin or hb > g_.hmax) course_problem("warning", "race_param", sprintf("point %d %s: flown at %.1f m, outside its window %.0f-%.0f m under the deck", n, p.name, hb, g_.hmin, g_.hmax), n);
        }
        if (g_.ground_m == nil and type != "wp") { course_problem("error", "no_ground", sprintf("point %d %s: the ground there is not known, so the pylons cannot be placed", n, p.name));  bad = 1; }
        #CLAUDE+ the pylons: across the direction of flight for a gate, at the point for a pylon, a square for a quadro
        var hd = g_.dir_deg * D2R;
        var rx = math.cos(hd);  var ry = -math.sin(hd);      # right of the direction of flight, east and north
        var fx = math.sin(hd);  var fy = math.cos(hd);
        var col = (type == "air" or type == "start") ? "blue" : "red";
        var offs = [];
        if (type == "air" or type == "start" or type == "knife") offs = [[-0.5 * g_.w, 0.0], [0.5 * g_.w, 0.0]];
        elsif (type == "pylon") offs = [[0.0, 0.0]];
        elsif (type == "quadro") offs = [[-0.5 * g_.w, -0.5 * g_.w], [0.5 * g_.w, -0.5 * g_.w], [0.5 * g_.w, 0.5 * g_.w], [-0.5 * g_.w, 0.5 * g_.w]];
        foreach (var of; offs) {
            var ll = race_offset(p.lat, p.lon, of[0] * rx + of[1] * fx, of[0] * ry + of[1] * fy);
            append(g_.pylons, { lat: ll[0], lon: ll[1], colour: col });
        }
        append(gates, g_);
    }
    if (bad) { print("race: not loaded, the circuit has errors");  return nil; }
    #CLAUDE+ legs: room for the turns at RACE_G and a straight through each gate
    forindex (var i; c.legs) {
        var l = c.legs[i];
        var nx = c.legs[math.mod(i + 1, size(c.legs))];  var pv = c.legs[math.mod(i - 1 + size(c.legs), size(c.legs))];
        var v = l.speed_kt * kts_to_mps;
        var R = v * v / (g * math.sqrt(RACE_G * RACE_G - 1.0));
#CLAUDE-        var need = R * math.tan(0.5 * math.abs(pv.turn_deg) * D2R) + R * math.tan(0.5 * math.abs(l.turn_deg) * D2R) + 2.0 * RACE_GATE_STRAIGHT_S * v;
        #CLAUDE+ 0.28.1: a VTM or a hammerhead turns back in the vertical, so its gate's turn takes no room on the leg
        var vert = func(gg) { return gg.man == "vtm" or gg.man == "hammerhead"; };
        var t0 = vert(gates[i]) ? 0.0 : pv.turn_deg;
        var t1 = vert(gates[math.mod(i + 1, size(gates))]) ? 0.0 : l.turn_deg;
        var need = R * math.tan(0.5 * math.abs(t0) * D2R) + R * math.tan(0.5 * math.abs(t1) * D2R) + 2.0 * RACE_GATE_STRAIGHT_S * v;   #CLAUDE~ 0.28.1: t0, t1
        if (need > l.length_m)
            course_problem("warning", "race_leg", sprintf("leg %d, %.0f m: the turns at its ends at %.0f g and %.0f kt and the straights through its gates need %.0f m", l.n, l.length_m, RACE_G, l.speed_kt, need), l.n);
    }
#CLAUDE-    c.race = { gates: gates };
    #CLAUDE+ 0.28.2: a gate whose ground stands RACE_GROUND_ODD_M or more off the course's median: at a water venue, a gate over a bank, a quay
    #CLAUDE+ or a moored boat rather than the water. A warning only: a course over hills may mean it.
    var gms = [];  foreach (var gg; gates) if (gg.ground_m != nil and gg.type != "wp") append(gms, gg.ground_m);
    #CLAUDE+ 0.29.3: only on a course mostly over water. Over land, as Monument Valley's floor, 1572 to 1596 m, the ground differs from gate to
    #CLAUDE+ gate as it is, and the warning was only noise. Water is what geodinfo calls not solid; where it tells neither, as in the harness, warned as before
    var n_wat = 0;  var n_land = 0;
    foreach (var gg; gates) {
        if (gg.type == "wp") continue;
        var gw = call(func { return geodinfo(gg.lat, gg.lon); }, [], nil, nil, var gwe = []);
        if (size(gwe) or gw == nil or gw[1] == nil or gw[1]["solid"] == nil) continue;
        if (gw[1].solid) n_land += 1;  else n_wat += 1;
    }
#CLAUDE-    if (size(gms) >= 3) {
    if (size(gms) >= 3 and n_land <= n_wat) {                          #CLAUDE~ 0.29.3: not a land course
        var srt = sort(gms, func(a, b) { return a - b; });
        var med = srt[int(size(srt) / 2)];
        foreach (var gg; gates) {
            if (gg.ground_m == nil or gg.type == "wp") continue;
            var dg = gg.ground_m - med;
            if (math.abs(dg) >= RACE_GROUND_ODD_M)
                course_problem("warning", "race_ground", sprintf("gate %d %s: its ground %.1f m is %+.1f m off the course's %.1f m; over the water, a bank, a quay or a boat?", gg.n, gg.name, gg.ground_m, dg, med));
        }
    }
    #CLAUDE+ 0.28.0: the rule set, rules= on the start gate or opts.rules; and the safety line, opts.safety
    var rules = c.points[0].tags["rules"] or o["rules"] or RACE_RULES_DEFAULT;
    if (!contains(RACE_RULES, rules)) { course_problem("error", "race_param", sprintf("rules=%s; one of %s", rules, string.join(", ", sort(keys(RACE_RULES), cmp))));  print("race: not loaded, the circuit has errors");  return nil; }
    var safety = [];
    foreach (var sp; o["safety"] or []) append(safety, course_en(c.points[0].lat, c.points[0].lon, sp[0], sp[1]));
    c.race = { gates: gates, rules: rules, safety: [] };   #CLAUDE~ 0.28.0: rules and safety
    foreach (var sxy; safety) append(c.race.safety, [sxy[0], sxy[1]]);
    c.problems = course_problems;
    race_clear();
    race_place(c);
    RACES[c.name] = c;
    race_info(c);
    return c;
};

########################## pylon racing: the race (0.25.1) ###########################
#CLAUDE+ fly_race(name, opts) flies a race circuit loaded by race_load: fSim.fly_race("Berre race", { laps: 2 }), or start_manoeuvre(..., "race",
#CLAUDE+ { race: "Berre race" }). Options: laps (RACE_LAPS 2), speed_kt (each leg's speed, from the race_load call or the course default), tick_s
#CLAUDE+ (the physics tick while racing, RACE_TICK_S), camera (the chase camera's mode for the run, as camera_track: "head" or "full"), turn_g (the load the turns are planned at, RACE_TURN_G), force (fly a circuit with errors).
#CLAUDE+ The path. Each gate is flown straight along its direction of flight for RACE_GATE_STRAIGHT_S at the leg's speed, centred on the gate; a
#CLAUDE+ pylon has no straight and is passed RACE_PYLON_PASS_M plus half the wingspan on its side. Between gates the path is the shortest Dubins
#CLAUDE+ curve: a turn, a straight and a turn, each turn at the radius for turn_g at the speed plus the wind; turn_g is cut to RACE_STALL_FRAC of the
#CLAUDE+ stall load at that speed and of the airframe limit. A join from where the aircraft is, the same way, leads to the start gate. The
#CLAUDE+ heights run straight between the gates' heights wanted.
#CLAUDE+ The flying is the course's, update_course, steering by the path's curvature RACE_FF_S ahead, averaged over RACE_FF_WINDOW_S, with a spring RACE_TRACK_WN and damping
#CLAUDE+ RACE_TRACK_ZETA on the cross-track, with a short L1, RACE_L1_S, for the height reference, the bank limit for the load cap, a load cap of RACE_N_CAP, and firmer
#CLAUDE+ height gains, RACE_GAMMA_GAIN and RACE_GAMMA_G. On a gate's straight the guidance looks along it as if it went on, so the aircraft is
#CLAUDE+ wings level through the gate and starts the next turn after it; the join ends on RACE_JOIN_STRAIGHT_S of straight into the start gate.
#CLAUDE+ Judging, at each gate in turn, when the aircraft crosses the gate's line, at right angles to its direction of flight, going forwards:
#CLAUDE+   time    starts at the first crossing of the start gate and stops at the last, after laps laps
#CLAUDE+   hit     a pylon touched: a wingtip, at the roll then, reaches the pylon's radius at that height; RACE_PEN_HIT_S 3 s
#CLAUDE+   high    above the window, hmax: RACE_PEN_HEIGHT_S 2 s; low, below hmin, the same, fSim's own: the rules disqualify a run too low
#CLAUDE+   level   an air or start gate with more than RACE_LEVEL_TOL_DEG of bank, or a knife gate more than that from 90 deg the right way:
#CLAUDE+           RACE_PEN_LEVEL_S 2 s. Knife gates are flown wings level until stage 4, so they take this penalty
#CLAUDE+   speed   faster than vmax or slower than vmin at a gate, the start gate's 200 kt cap included: RACE_PEN_SPEED_S 1 s
#CLAUDE+   missed  through outside the pylons, a pylon passed on the wrong side, or the gate's line not crossed before the path has gone on: DNF
#CLAUDE+   g       over RACE_G 10 g for more than RACE_G_OVER_S 0.6 s: DNF; over RACE_G_DQ 12 g at all: DQ
#CLAUDE+ A DNF or DQ ends the run. At the end the aircraft climbs to RACE_SAFE_FT above the ground on the last gate's direction, at the race speed.
#CLAUDE+ 0.28.0: the level tolerance, the times, the start speed, the pylon hits and the load are now judged by the rule set (the rule judge
#CLAUDE+ below RACE_PRE_S); RACE_LEVEL_TOL_DEG and RACE_PEN_HIT_S are no longer read.
#CLAUDE+ Result in fS.state.last_race: outcome (completed, dnf, dq, aborted), race, laps, time_s, penalties [{ gate, n, kind, s }], pen_s, total_s,
#CLAUDE+ gates [{ n, name, type, t, x_m, h_m, bank_deg, speed_kt, n_g, pen }], n_max, reason.
var RACE_LAPS          = 2;
var RACE_TICK_S        = 0.05;   # s   the physics tick while racing: 20 Hz; physics_update_interval otherwise
var RACE_TURN_G        = 8.0;    # g   the load the turns are planned at
var RACE_STALL_FRAC    = 0.75;   #     turn_g at most this fraction of the stall load at the leg's speed, and RACE_N_FRAC of n_max_pos
var RACE_N_FRAC        = 0.8;
var RACE_N_CAP         = 9.5;    # g   the load the guidance may ask for: under RACE_G
var RACE_L1_S          = 1.0;    # s   L1 distance, in seconds of flight: for the reference point's height; the steering is by curvature
var RACE_FF_S          = 0.15;   # s   the curvature is taken this far ahead, for the time to roll
var RACE_FF_WINDOW_S   = 0.4;    # s   averaged over this long, so a turn shorter than the time to roll in and out is asked for as its mean
var RACE_TRACK_WN      = 2.0;    # rad/s  cross-track spring
var RACE_TRACK_ZETA    = 0.8;    #     and its damping
var RACE_LEVEL_IN_S    = 0.15;   # s   no cross-track correction this close to a gate, so the wings are level through it
var RACE_LEVEL_FADE_S  = 0.25;   # s   the correction fades back in over this
var RACE_GAMMA_GAIN    = 1.0;    # /s  path angle gain for height
var RACE_GAMMA_G       = 2.0;    # g   most up load for height
var RACE_GAMMA_G_DOWN  = 0.5;    # g   most down load for height: pushing harder leaves the lift too small to bank with any meaning
var RACE_PYLON_PASS_M  = 6.0;    # m   a pylon is passed this far beyond its base radius and half the wingspan
var RACE_PYLON_R_BASE  = 2.5;    # m   pylon radius at the base, and at the top, 25 m up
var RACE_PYLON_R_TOP   = 0.375;
var RACE_PYLON_H       = 25.0;
var RACE_PEN_HIT_S     = 3.0;
var RACE_PEN_HEIGHT_S  = 2.0;
var RACE_PEN_LEVEL_S   = 2.0;
var RACE_PEN_SPEED_S   = 1.0;
var RACE_G_OVER_S      = 0.6;    # s
var RACE_G_DQ          = 12.0;   # g
var RACE_SAFE_FT       = 500.0;  # ft  above the ground after the run
#CLAUDE+ 0.29.0: the race on screen, as well as in the console: FlightGear's screen.window, text over the view, no dialog. opts.screen 0 in
#CLAUDE+ fly_race turns it off for a run; RACE_SCREEN 0 for all. A line per gate, each lap's time, the result and the judge's sheet, which stays
#CLAUDE+ RACE_SCREEN_HOLD_S after the finish. Where there is no screen module, as in the harness without its stub, it stays off.
var RACE_SCREEN         = 1;      #       1: the race on screen too
var RACE_CLOCK_TOL_S    = 0.5;    # s     0.29.3: the race clock and the wall clock may differ this much, or
var RACE_CLOCK_TOL_FRAC = 0.02;   #       this fraction of the race's time, before the finish says so
var race_wall_now = func { return systime(); };   # 0.29.3: the wall clock; the harness, which runs faster than the wall, puts its own
var RACE_SCREEN_X       = 20;     # px    from the left
var RACE_SCREEN_Y       = -110;   # px    from the top, negative
var RACE_SCREEN_LINES   = 14;     #       lines shown; the oldest falls off
var RACE_SCREEN_HOLD_S  = 30.0;   # s     the result stays this long
var RACE_SCREEN_COL = { text: [1.0, 1.0, 1.0], good: [0.4, 1.0, 0.4], pen: [1.0, 0.75, 0.2], out: [1.0, 0.3, 0.3], head: [0.6, 0.85, 1.0] };
var race_screen_win = nil;
var race_screen_gen = 0;          #       counts the runs, so that an old run's clearing timer leaves a new run's lines alone
#CLAUDE+ 0.29.0: the window, made the first time it is needed; nil where FlightGear's screen module is not there
var race_screen = func {
    if (race_screen_win != nil) return race_screen_win;
    var err = [];
    var w = call(func { return screen.window.new(RACE_SCREEN_X, RACE_SCREEN_Y, RACE_SCREEN_LINES, 0); }, [], nil, nil, err);
    if (size(err) or w == nil) return nil;
    w.fg = [1.0, 1.0, 1.0, 1.0];  w.bg = [0.0, 0.0, 0.0, 0.35];  w.align = "left";
    race_screen_win = w;
    return w;
};
#CLAUDE+ 0.29.0: a line on screen for run m, in colour kind of RACE_SCREEN_COL; nothing if the run has the screen off
var race_say = func(m, text, kind = "text") {
    if (m != nil and !m["screen"]) return;
    var w = race_screen();
    if (w == nil) return;
    var c = RACE_SCREEN_COL[kind] or RACE_SCREEN_COL.text;
    call(func { w.write(text, c[0], c[1], c[2], 1.0); }, [], nil, nil, var err = []);
};
var race_screen_clear = func {
    var w = race_screen();
    if (w != nil) call(func { w.clear(); }, [], nil, nil, var err = []);
};

#CLAUDE+ 0.29.0: the ghost. Each completed run is recorded from the start gate to the finish, RACE_GHOST_DT apart: the fSim aircraft's position and
#CLAUDE+ attitude as its model shows them. The best total, time plus penalties, for each race and number of laps is kept in GHOSTS and in a file,
#CLAUDE+ fSim_ghost_<race>_<laps>.txt in RACE_GHOST_DIR, FlightGear's FG_HOME/Export/ where nil, so it outlasts the session. The next run of that race
#CLAUDE+ and laps flies against it: a second model, RACE_GHOST_MODEL or the fSim aircraft's own, starts when the fSim aircraft crosses the start
#CLAUDE+ gate and flies the recording; each gate on screen shows the time against the ghost's there, - ahead, + behind. opts.ghost 0 in fly_race
#CLAUDE+ flies without it and keeps no recording; RACE_GHOST 0 for all. fSim.ghost_info() lists the ghosts, fSim.ghost_forget(name, laps) drops one.
var RACE_GHOST          = 1;      #       1: record each run and fly against the best
var RACE_GHOST_DT       = 0.05;   # s     between samples, 20 a second
var RACE_GHOST_MODEL    = nil;    #       the ghost's model, a path as modelPath takes; nil: the aircraft profile's ghostModelPath, else the fSim aircraft's own
var ghostModelPath      = nil;    #       0.29.1: set by an aircraft profile, beside its modelPath: the Edge's, Rob's Red Bull livery
var RACE_GHOST_DIR      = nil;    #       where the ghosts' files are kept, ending in /; nil: FG_HOME/Export/
var RACE_GHOST_ROOT     = "/fsim-ghost";   # the properties the ghost's model is placed by
var GHOSTS = {};                  #       "race|laps": { race, laps, total_s, time_s, pen_s, rules, aircraft, gates: [time at each gate], s: [[t, lat, lon, alt_ft, hdg, pitch, roll]] }
var ghost_node = nil;             #       the ghost model's /models/model node while it flies

var race_ghost_key = func(name, laps) { return name ~ "|" ~ laps; };
var race_ghost_file = func(name, laps) {
    var dir = RACE_GHOST_DIR;
    if (dir == nil) { var h = getprop("/sim/fg-home");  if (h == nil) return nil;  dir = h ~ "/Export/"; }
    var nm = "";
    for (var i = 0; i < size(name); i += 1) {
        var ch = name[i];
        nm ~= ((ch >= `a` and ch <= `z`) or (ch >= `A` and ch <= `Z`) or (ch >= `0` and ch <= `9`)) ? chr(ch) : "_";
    }
    return sprintf("%sfSim_ghost_%s_%d.txt", dir, nm, laps);
};

#CLAUDE+ Writes ghost g to its file: a header line, the gate times, then a sample a line
var race_ghost_save = func(g) {
    var path = race_ghost_file(g.race, g.laps);
    if (path == nil) return 0;
    var err = [];
    call(func {
        var f = io.open(path, "w");
        io.write(f, sprintf("fSim ghost 1|%s|%d|%.3f|%.3f|%.1f|%s|%s\n", g.race, g.laps, g.total_s, g.time_s, g.pen_s, g.rules, g.aircraft));
        var gl = "gates";  foreach (var t; g.gates) gl ~= sprintf(" %.3f", t);
        io.write(f, gl ~ "\n");
        foreach (var q; g.s) io.write(f, sprintf("%.3f %.7f %.7f %.2f %.2f %.2f %.2f\n", q[0], q[1], q[2], q[3], q[4], q[5], q[6]));
        io.close(f);
    }, [], nil, nil, err);
    if (size(err)) { print("race: the ghost not saved to " ~ path ~ ": " ~ err[0]);  return 0; }
    return 1;
};

#CLAUDE+ The ghost for race name and laps: from GHOSTS, else from its file; nil if none
var race_ghost_load = func(name, laps) {
    var k = race_ghost_key(name, laps);
    if (GHOSTS[k] != nil) return GHOSTS[k];
    var path = race_ghost_file(name, laps);
    if (path == nil) return nil;
    var txt = call(func { return (io.stat(path) != nil) ? io.readfile(path) : nil; }, [], nil, nil, var err = []);
    if (size(err) or txt == nil) return nil;
    var lines = split("\n", txt);
    if (size(lines) < 3) return nil;
    var h = split("|", lines[0]);
    if (size(h) < 8 or h[0] != "fSim ghost 1") return nil;
    var g = { race: h[1], laps: num(h[2]), total_s: num(h[3]), time_s: num(h[4]), pen_s: num(h[5]), rules: h[6], aircraft: h[7], gates: [], s: [] };
    foreach (var w; split(" ", lines[1])) if (w != "gates" and w != "") append(g.gates, num(w));
    for (var i = 2; i < size(lines); i += 1) {
        var w = split(" ", lines[i]);
        if (size(w) < 7) continue;
        append(g.s, [num(w[0]), num(w[1]), num(w[2]), num(w[3]), num(w[4]), num(w[5]), num(w[6])]);
    }
    if (size(g.s) < 2) return nil;
    GHOSTS[k] = g;
    return g;
};

#CLAUDE+ Places the ghost's model, moved by the properties under RACE_GHOST_ROOT
var race_ghost_show = func {
    race_ghost_hide();
#CLAUDE-    var path = fsim_model_path(RACE_GHOST_MODEL or modelPath);
    var path = fsim_model_path(RACE_GHOST_MODEL or ghostModelPath or modelPath);   #CLAUDE~ 0.29.1: the profile's ghost model
    var R = RACE_GHOST_ROOT;
    fgcommand("add-model", props.Node.new({ "path": path,
        "latitude-deg-prop": R ~ "/position/latitude-deg", "longitude-deg-prop": R ~ "/position/longitude-deg", "elevation-ft-prop": R ~ "/position/altitude-ft",
        "heading-deg-prop": R ~ "/orientation/true-heading-deg", "pitch-deg-prop": R ~ "/orientation/pitch-deg", "roll-deg-prop": R ~ "/orientation/roll-deg",
        "fsim-ghost": 1 }));
    var mm = props.globals.getNode("/models");
    if (mm != nil) foreach (var ch; mm.getChildren("model")) if (ch.getValue("fsim-ghost") != nil) ghost_node = ch;
};
var race_ghost_hide = func {
    ghost_play = nil;  if (ghost_timer != nil) ghost_timer.stop();
    if (ghost_node != nil) call(func { ghost_node.remove(); }, [], nil, nil, var err = []);
    ghost_node = nil;
    var mm = props.globals.getNode("/models");
    if (mm != nil) foreach (var ch; mm.getChildren("model")) if (ch.getValue("fsim-ghost") != nil) ch.remove();
};

#CLAUDE+ The angle from a to b the short way round, deg
var race_ghost_dang = func(a, b) { var d = math.mod(b - a + 540.0, 360.0) - 180.0;  return d; };

#CLAUDE+ Each race tick: the sample recorded, from the fSim aircraft's state at the race time; and, at the start gate, the ghost set flying. The
#CLAUDE+ ghost moves every frame on its own timer, by FlightGear's clock from the start gate, so that it is as smooth as the fSim aircraft's model,
#CLAUDE+ which is moved every frame between the physics ticks
var ghost_timer = nil;
var ghost_play = nil;             #       { g, t0: FlightGear's elapsed time at the start gate, k: the sample reached, m: the run }
var race_ghost_tick = func(self, m, dt = 0.0) {
    if (m.t_start == nil or !m["ghost_on"]) return;
    var rt = m.t - m.t_start - dt;    # the state is the last physics step's, dt before the manoeuvre's clock
    if (m.rec_t == nil or rt - m.rec_t >= RACE_GHOST_DT - 1e-6) {
        m.rec_t = rt;
        var pos = own_position(self);
        append(m.rec, [rt, pos.lat, pos.lon, self.alt_ft, self.hdg, self["pitch"] or 0.0, self.roll]);
    }
    if (m["ghost"] != nil and !m.ghost_shown) {
        m.ghost_shown = 1;
        race_ghost_show();
        ghost_play = { g: m.ghost, t0: getprop("/sim/time/elapsed-sec") - rt, k: 0, m: m };
        if (ghost_timer == nil) ghost_timer = maketimer(0.0, race_ghost_frame);
        ghost_timer.start();
        race_ghost_frame();
    }
};
var race_ghost_frame = func {
    var gp = ghost_play;
    if (gp == nil) { if (ghost_timer != nil) ghost_timer.stop();  return; }
    var S = gp.g.s;  var nS = size(S);
    var rt = getprop("/sim/time/elapsed-sec") - gp.t0;
    if (rt > S[nS - 1][0]) {
        race_ghost_hide();
        race_say(gp.m, sprintf("the ghost has finished: %.2f s", gp.g.time_s), "head");
        return;
    }
    while (gp.k < nS - 2 and S[gp.k + 1][0] <= rt) gp.k += 1;
    var a = S[gp.k];  var b = S[gp.k + 1];
    var u = math.clamp((rt - a[0]) / math.max(b[0] - a[0], 1e-3), 0.0, 1.0);
    var R = RACE_GHOST_ROOT;
    setprop(R ~ "/position/latitude-deg", a[1] + (b[1] - a[1]) * u);
    setprop(R ~ "/position/longitude-deg", a[2] + (b[2] - a[2]) * u);
    setprop(R ~ "/position/altitude-ft", a[3] + (b[3] - a[3]) * u);
    setprop(R ~ "/orientation/true-heading-deg", a[4] + race_ghost_dang(a[4], b[4]) * u);
    setprop(R ~ "/orientation/pitch-deg", a[5] + (b[5] - a[5]) * u);
    setprop(R ~ "/orientation/roll-deg", a[6] + race_ghost_dang(a[6], b[6]) * u);
};

#CLAUDE+ Lists the ghosts held, and the files of those not yet loaded are found when their race is flown
var ghost_info = func {
    if (!size(GHOSTS)) print("ghost: none loaded; a race's ghost is read from its file when the race is flown");
    foreach (var k; sort(keys(GHOSTS), cmp)) {
        var g = GHOSTS[k];
        print(sprintf("ghost: %s, %d lap%s: %.2f s + %.0f s = %.2f s, rules %s, %s; %d samples; %s", g.race, g.laps, (g.laps == 1) ? "" : "s", g.time_s, g.pen_s, g.total_s,
                      g.rules, g.aircraft, size(g.s), race_ghost_file(g.race, g.laps) or "no file"));
    }
};
#CLAUDE+ Drops the ghost of race name and laps, and its file
var ghost_forget = func(name, laps = nil) {
    laps = laps or RACE_LAPS;
    delete(GHOSTS, race_ghost_key(name, laps));
    var path = race_ghost_file(name, laps);
    if (path != nil) call(func { if (io.stat(path) != nil) { var f = io.open(path, "w");  io.close(f); } }, [], nil, nil, var err = []);
    print(sprintf("ghost: %s, %d laps, forgotten", name, laps));
};
var RACE_EXIT_M        = 600.0;  # m   the path runs on this far beyond the finish
var RACE_K_SAMPLES     = 5;      #CLAUDE+ 0.26.0: samples for the mean curvature vector in 3D
var RACE_VTM_ENERGY    = 0.85;   #CLAUDE+ 0.26.0: the part of the kinetic energy a VTM's climb keeps against drag, beyond the climb itself
var RACE_VTM_TOP_G     = 4.0;    #CLAUDE+ 0.26.0: g   the load over the top of a VTM
var RACE_VTM_VMIN      = 1.3;    #CLAUDE+ 0.26.0: the least speed in a VTM, times the stalling speed at 1 g
var RACE_VTM_ROLL_PAD_S = 0.15;  #CLAUDE+ 0.26.0: s   added to the roll's time at the vertical
var RACE_VTM_HEADINGS  = 36;     #CLAUDE+ 0.26.0: headings out tried
var RACE_VTM_TILT_DEG  = 45.0;   #CLAUDE+ 0.26.1: deg  a VTM's climb and dive lean this far from the vertical; gate key tilt=
#CLAUDE-var RACE_LDIR_HOLD_N   = 0.5;    #CLAUDE+ 0.26.1: g    in 3D, below this much lift wanted the lift keeps its direction
var RACE_LDIR_HOLD_N   = 0.2;    #CLAUDE~ 0.26.2: g    in 3D, a wanted lift across the wings' normal under this is not rolled for
var RACE_HH_UP_THR     = 0.0;    #CLAUDE+ 0.26.1:      throttle on a hammerhead's climb: idle, so the climb is as short as gravity and drag make it
var RACE_HH_VPIV       = 12.0;   #CLAUDE+ 0.26.1: m/s  a hammerhead pivots when the climb has slowed to this
var RACE_HH_PIVOT_S    = 1.3;    #CLAUDE+ 0.26.1: s    the pivot's time
#CLAUDE-var RACE_HH_PIVOT_THR  = 0.3;    #CLAUDE+ 0.26.1:      throttle in the pivot
var RACE_HH_PIVOT_THR  = 0.0;    #CLAUDE~ 0.26.2:      throttle in the pivot: idle; at 0.3 the thrust along the turning nose pushed the aircraft sideways
var RACE_HH_VEXIT      = 15.0;   #CLAUDE+ 0.26.2: m/s  after the pivot the nose is held down until falling this fast
#CLAUDE-var RACE_HH_EXIT_DEG   = 15.0;   #CLAUDE+ 0.26.2: deg  and within this of the vertical
var RACE_HH_EXIT_DEG   = 30.0;   #CLAUDE~ 0.26.3: deg  and the air's velocity within this of the vertical; the nose is on it by then
var RACE_HH_VBLEND     = 5.0;    #CLAUDE+ 0.26.3: m/s  from this speed the nose turns from straight down towards the air's velocity
var RACE_HH_FALL_MAX_S = 4.0;    #CLAUDE+ 0.26.2: s    but no longer than this
var RACE_LINE_DIR_K    = 1.5;    #CLAUDE+ 0.26.4: 1/s  on a hammerhead's vertical lines, the rate the air velocity is turned back to the line's direction
var RACE_LINE_ROLL_DEG = 1.5;    #CLAUDE+ 0.26.4: deg  and off it across the wings by more than this, the wings are rolled slowly into the error
var RACE_LINE_ROLL_DPS = 60.0;   #CLAUDE+ 0.26.4: deg/s  that slow roll
var RACE_LINE_ALPHA_DEG = 3.0;   #CLAUDE+ 0.26.3: deg  the most angle of attack on a 3D line
var RACE_PREROLL_PAD_S = 0.3;    #CLAUDE+ 0.26.3: s    added to the roll's time before an arc that follows a 3D line
var RACE_PUSH_MAX_G    = 2.0;    #CLAUDE+ 0.26.2: g    in 3D, a wanted lift under this may be flown as a push
var RACE_HH_PIVOT_SIDE = "L";    #CLAUDE+ 0.26.1:      the side the nose goes over to; gate key pivot=
var RACE_HH_DIVE_K     = 0.9;    #CLAUDE+ 0.26.1:      the part of the energy of the dive kept as speed, at idle
var RACE_HH_PULL_FRAC  = 0.8;    #CLAUDE+ 0.26.1:      a hammerhead's pull-out at this part of the turn load, for the margin of a top higher than planned
var RACE_HH_STEP_M     = 1.0;    #CLAUDE+ 0.26.1: m    race_climb_len's step
var RACE_HH_MAX_UP_M   = 1500.0; #CLAUDE+ 0.26.1: m    and its limit
var RACE_HH_UP_EXTRA_M = 150.0;  #CLAUDE+ 0.26.1: m    the line up may run on this far beyond its planned length while the aircraft is still too fast to pivot
var RACE_OVER_M        = 30.0;   #CLAUDE+ 0.26.0: m   a gate's line crossed this far above its window is flown over, not through: a VTM over a gate
var RACE_R_MULTS       = [1.0, 1.5, 2.5, 4.0, 7.0];   #CLAUDE+ 0.25.3: the radii each turn may take, times the least
var RACE_BANK_COST_S   = 0.6;    #CLAUDE+ 0.25.3: s of flight a turn at the full bank costs, less for a gentler one, so small turns are flown gently
var RACE_PRE_S         = 1.5;    #CLAUDE+ 0.25.3: s before a gate over which the most bank is logged, pre_bank_deg

#CLAUDE+ 0.28.0 ########################## pylon racing: the rule judge ###########################
#CLAUDE+ Each run is judged by a rule set, chosen with rules= on the start gate in the GPX, opts.rules in race_load, or opts.rules in fly_race,
#CLAUDE+ the last winning; RACE_RULES_DEFAULT 2018 otherwise. The sets come from the Red Bull Air Race research doc (Rob's stage 2 brief):
#CLAUDE+   2018  the FAI speed-track rules: pylon hit 3 s, the third hit DQ; incorrect level flying (bank over 10 deg) 2 s; climbing or sinking in
#CLAUDE+         the gate 2 s; too high or too low 2 s; start gate 1 s from 1 kt over its cap, DQ from 2 kt over (the 201-201.99 kt and 202 kt
#CLAUDE+         bands of a 200 kt cap); over 10 g for more than 0.6 s 2 s, 12 g or more DQ
#CLAUDE+   2009  the knife-and-level era: touching a gate 6 s; wrong knife, wrong angle or too high 2 s; too low DQ. No start speed rule, no
#CLAUDE+         climb rule, and the 10 g band unknown: only the 12 g DQ, an fSim assumption, as the airframe limit
#CLAUDE+ The safety rules of the FAI list are judged in both, each a DQ, fSim's definitions where the rules give no figure:
#CLAUDE+   low     below RACE_LOW_BETWEEN_M 15 m above the ground anywhere between the start and the finish
#CLAUDE+   pull-up a descent from which a pull at RACE_G would bottom out below RACE_PULLUP_MIN_M 15 m: the close-to-ground pull-up from a descent
#CLAUDE+   neg-g   a load under RACE_NEG_G 0 g within RACE_NEG_G_S 1.5 s of a pylon: a negative-g turn round a pylon
#CLAUDE+   entry   the start gate crossed more than RACE_ENTRY_MAX_DEG 45 deg off its direction of flight
#CLAUDE+   safety  the safety line crossed: opts.safety in race_load, a list of [lat, lon] points, the line between them
#CLAUDE+ Climbing or sinking in the gate: the path angle over the ground at the gate line beyond RACE_CLIMB_TOL_DEG 5 deg; the rules give no figure.
#CLAUDE+ The gate's speed window vmin and vmax, fSim's own, costs RACE_PEN_SPEED_S 1 s in both sets. Smoke and weight are not judged.
#CLAUDE+ fSim plans inside the limits it is judged by: turns at RACE_TURN_G 8 g, the guidance capped at RACE_N_CAP 9.5 g, wings level through
#CLAUDE+ each gate's straight, and a VTM's pull-up after its gate.
var RACE_RULES_DEFAULT  = "2018";
var RACE_CLIMB_TOL_DEG  = 5.0;    # deg  climbing or sinking in a gate beyond this path angle over the ground
var RACE_LOW_BETWEEN_M  = 15.0;   # m    the least height above the ground between the gates
var RACE_PULLUP_MIN_M   = 15.0;   # m    a pull at RACE_PULLUP_G from the descent must bottom out above this
var RACE_PULLUP_G       = nil;    # g    the pull judged possible from a descent; nil: RACE_G
var RACE_NEG_G          = 0.0;    # g    a load under this near a pylon is a negative-g turn round it
var RACE_NEG_G_S        = 1.5;    # s    near: within this of the pylon's crossing
var RACE_ENTRY_MAX_DEG  = 45.0;   # deg  the start gate's entry angle
var RACE_GROUND_ODD_M   = 3.0;    # m    #CLAUDE+ 0.28.2: a gate's ground this far off the course's median is warned of
#CLAUDE+ Each set: s values are penalty seconds, 0 not judged; *_out is the outcome that ends the run, dq or dnf; g_over and g_out nil take
#CLAUDE+ RACE_G and RACE_G_DQ, so a test can lower them.
var RACE_RULES = {
    "2018": { hit_s: 3.0, hit_out_n: 3, hit_out: "dq", level_s: 2.0, level_tol_deg: 10.0, climb_s: 2.0, high_s: 2.0, low_s: 2.0, low_out: "",
              start_pen_kt: 1.0, start_s: 1.0, start_out_kt: 2.0, start_out: "dq",
              g_over: nil, g_over_t: 0.6, g_over_s: 2.0, g_out: nil, g_out_kind: "dq" },
    "2009": { hit_s: 6.0, hit_out_n: 0, hit_out: "", level_s: 2.0, level_tol_deg: 10.0, climb_s: 0.0, high_s: 2.0, low_s: 0.0, low_out: "dq",
              start_pen_kt: 0.0, start_s: 0.0, start_out_kt: 0.0, start_out: "",
              g_over: 99.0, g_over_t: 0.6, g_over_s: 0.0, g_out: nil, g_out_kind: "dq" },
};
var RACE_JOIN_STRAIGHT_S = 3.0;  # s   the join ends on a straight this long into the start gate

var fly_race = func(name, opts = nil) {
    opts = opts or {};
    #CLAUDE+ 0.28.8: called while venue_go waits for the scenery, the race waits too and starts once the fSim aircraft is at the venue and the
    #CLAUDE+ course loaded: fSim.venue_go("budapest"); fSim.fly_race("Budapest") then works typed together. Before, the race started at once,
    #CLAUDE+ wherever the fSim aircraft was, or was refused as the course was not yet loaded
    if (venue_waiting) {
        venue_fly_after = { name: name, opts: opts };
        print("race \"" ~ name ~ "\": waiting for venue_go; it starts once the fSim aircraft is at the venue");
        if ((opts["screen"] != nil) ? opts.screen : RACE_SCREEN) { race_screen_clear();  race_say(nil, name ~ ": waiting for the scenery", "head"); }   #CLAUDE+ 0.29.0
        return nil;
    }
    opts.race = name;
    return start_manoeuvre(modelName, fS.state, "race", opts);
};

#CLAUDE+ Dubins: the shortest turn-straight-turn from (p0, heading unit u0) to (p1, u1), turns of radius R. Returns { len, segs: [[kind, ...], ...] }
#CLAUDE+ where an arc is ["arc", cx, cy, a0, dir, sweep] and a line ["line", ax, ay, ux, uy, len]; nil if none fits.
#CLAUDE- var race_dubins = func(p0, u0, p1, u1, R) {
#CLAUDE-     var best = nil;
#CLAUDE-     var lf = func(u) { return [-u[1], u[0]]; };                          # left of u
#CLAUDE-     foreach (var d0; [1.0, -1.0]) foreach (var d1; [1.0, -1.0]) {
#CLAUDE-         var n0 = lf(u0);  var n1 = lf(u1);
#CLAUDE-         var c0 = [p0[0] + d0 * R * n0[0], p0[1] + d0 * R * n0[1]];
#CLAUDE-         var c1 = [p1[0] + d1 * R * n1[0], p1[1] + d1 * R * n1[1]];
#CLAUDE-         var D = [c1[0] - c0[0], c1[1] - c0[1]];
#CLAUDE-         var dd = math.sqrt(D[0] * D[0] + D[1] * D[1]);
#CLAUDE-         var u = nil;  var L = 0.0;
#CLAUDE-         if (d0 == d1) {
#CLAUDE-             if (dd < 1e-6) { u = u0;  L = 0.0; }
#CLAUDE-             else { u = [D[0] / dd, D[1] / dd];  L = dd; }
#CLAUDE-         } else {
#CLAUDE-             if (dd < 2.0 * R) continue;
#CLAUDE-             L = math.sqrt(dd * dd - 4.0 * R * R);
#CLAUDE-             var al = math.atan2(2.0 * R, L) * d0;                       # LSR: the straight is D turned left by al; RSL: right
#CLAUDE-             var ca = math.cos(al);  var sa = math.sin(al);
#CLAUDE-             u = [(D[0] * ca - D[1] * sa) / dd, (D[0] * sa + D[1] * ca) / dd];
#CLAUDE-         }
#CLAUDE-         #CLAUDE+ the tangent points: on a circle turned dir d, the point where the heading is u is c - d R left(u)
#CLAUDE-         var nu = lf(u);
#CLAUDE-         var t0 = [c0[0] - d0 * R * nu[0], c0[1] - d0 * R * nu[1]];
#CLAUDE-         var t1 = [c1[0] - d1 * R * nu[0], c1[1] - d1 * R * nu[1]];
#CLAUDE-         var a0s = math.atan2(p0[1] - c0[1], p0[0] - c0[0]);  var a0e = math.atan2(t0[1] - c0[1], t0[0] - c0[0]);
#CLAUDE-         var a1s = math.atan2(t1[1] - c1[1], t1[0] - c1[0]);  var a1e = math.atan2(p1[1] - c1[1], p1[0] - c1[0]);
#CLAUDE-         var sw0 = math.mod(d0 * (a0e - a0s), 2.0 * math.pi);  if (sw0 > 2.0 * math.pi - 1e-6) sw0 = 0.0;
#CLAUDE-         var sw1 = math.mod(d1 * (a1e - a1s), 2.0 * math.pi);  if (sw1 > 2.0 * math.pi - 1e-6) sw1 = 0.0;
#CLAUDE-         var tot = R * (sw0 + sw1) + L;
#CLAUDE-         if (best == nil or tot < best.len)
#CLAUDE-             best = { len: tot, segs: [["arc", c0[0], c0[1], a0s, d0, sw0], ["line", t0[0], t0[1], u[0], u[1], L], ["arc", c1[0], c1[1], a1s, d1, sw1]] };
#CLAUDE-     }
#CLAUDE-     return best;
#CLAUDE- };

#CLAUDE~ 0.25.3: each turn may have its own radius, from RACE_R_MULTS times the least, and the curve chosen is the quickest counting a cost for
#CLAUDE+ each turn's bank, RACE_BANK_COST_S of flight for a turn at the full bank: a small heading change before a gate is then flown as a gentle turn,
#CLAUDE+ not a short turn at 8 g between two reversals of bank. Returns { len, cost, segs } with an arc ["arc", cx, cy, a0, dir, sweep, R].
#CLAUDE+ The tangent from circle 0, radius R0, turned d0, to circle 1: with D the line between the centres and k = d1 R1 - d0 R0, the straight's
#CLAUDE+ length is sqrt(|D|^2 - k^2) and its direction is D's turned right by atan2(k, L); none if |D| < |k|.
var race_dubins = func(p0, u0, p1, u1, R, v = 0.0, mults = nil) {
    var best = nil;
    var lf = func(u) { return [-u[1], u[0]]; };                          # left of u
    var n0 = lf(u0);  var n1 = lf(u1);
    var vv = math.max(v, 1.0);
    var bmax = math.atan2(vv * vv, g * R);                                # the bank at the least radius
    var cost_arc = func(Rk, sw) { return (sw * Rk < 0.1) ? 0.0 : RACE_BANK_COST_S * vv * math.atan2(vv * vv, g * Rk) / math.max(bmax, 0.01); };
    foreach (var m0; mults or [1.0]) foreach (var m1; mults or [1.0]) foreach (var d0; [1.0, -1.0]) foreach (var d1; [1.0, -1.0]) {
        var R0 = R * m0;  var R1 = R * m1;
        var c0 = [p0[0] + d0 * R0 * n0[0], p0[1] + d0 * R0 * n0[1]];
        var c1 = [p1[0] + d1 * R1 * n1[0], p1[1] + d1 * R1 * n1[1]];
        var D = [c1[0] - c0[0], c1[1] - c0[1]];
        var dd = math.sqrt(D[0] * D[0] + D[1] * D[1]);
        var k = d1 * R1 - d0 * R0;
        if (dd < math.abs(k) + 1e-6) { if (dd > 1e-6 or math.abs(k) > 1e-6) continue; }
        var L = math.sqrt(math.max(dd * dd - k * k, 0.0));
        var u = u0;
        if (dd > 1e-6) {
            var al = -math.atan2(k, L);
            var ca = math.cos(al);  var sa = math.sin(al);
            u = [(D[0] * ca - D[1] * sa) / dd, (D[0] * sa + D[1] * ca) / dd];
        }
        #CLAUDE+ the tangent points: on a circle turned dir d, the point where the heading is u is c - d R left(u)
        var nu = lf(u);
        var t0 = [c0[0] - d0 * R0 * nu[0], c0[1] - d0 * R0 * nu[1]];
        var t1 = [c1[0] - d1 * R1 * nu[0], c1[1] - d1 * R1 * nu[1]];
        var a0s = math.atan2(p0[1] - c0[1], p0[0] - c0[0]);  var a0e = math.atan2(t0[1] - c0[1], t0[0] - c0[0]);
        var a1s = math.atan2(t1[1] - c1[1], t1[0] - c1[0]);  var a1e = math.atan2(p1[1] - c1[1], p1[0] - c1[0]);
        var sw0 = math.mod(d0 * (a0e - a0s), 2.0 * math.pi);  if (sw0 > 2.0 * math.pi - 1e-6) sw0 = 0.0;
        var sw1 = math.mod(d1 * (a1e - a1s), 2.0 * math.pi);  if (sw1 > 2.0 * math.pi - 1e-6) sw1 = 0.0;
        var tot = R0 * sw0 + R1 * sw1 + L;
        var cost = tot + cost_arc(R0, sw0) + cost_arc(R1, sw1);
        if (best == nil or cost < best.cost)
            best = { len: tot, cost: cost, segs: [["arc", c0[0], c0[1], a0s, d0, sw0, R0], ["line", t0[0], t0[1], u[0], u[1], L], ["arc", c1[0], c1[1], a1s, d1, sw1, R1]] };
    }
    return best;
};

#CLAUDE+ 0.26.0: the vertical turning manoeuvre, man=vtm on a gate: after the gate's straight, a quarter loop up at the pull-up radius R1, a vertical
#CLAUDE+ line up while the aircraft rolls to the plane of the top, a half loop over the top at radius Rt, a vertical line down as long as the one up,
#CLAUDE+ and a quarter loop out at R1, level at the gate's height on heading u_out. The top's plane is the reverse of u_out, so the loop over the top
#CLAUDE+ runs on into the pull-out with no roll; the roll at the vertical turns the lift from behind, at the top of the pull-up, to the top's plane.
#CLAUDE+ R1 is for the pull-up's load at the bottom, n = v^2 / (g R1) + 1, with n the turn load the race plans at. The speed by energy, with
#CLAUDE+ RACE_VTM_ENERGY of the kinetic energy kept against drag and thrust: at the vertical v_q^2 = (v0^2 - 2 g R1) k, over the top v_t^2 = (v_q^2 -
#CLAUDE+ 2 g Lu)(n_t + 1) / (n_t + 3) with Rt = v_t^2 / (g (n_t + 1)) for the load n_t at the top, gravity helping: RACE_VTM_TOP_G, or RACE_STALL_FRAC
#CLAUDE+ of the stall load at v_t if that is less. The line up is the roll's time
#CLAUDE+ at the roll rate, plus RACE_VTM_ROLL_PAD_S, at v_q. u_out is chosen from RACE_VTM_HEADINGS headings for the shortest path on to the next gate,
#CLAUDE+ the turns after costed as in race_dubins. Returns { ok, elems, X, u_out, len, h_top_m, v_top, R1, Rt, reason }.
#CLAUDE- var race_vtm = func(self, f, nxt, e1, s1, z, R_next) {
#CLAUDE-     var u0 = f.u;
#CLAUDE-     var v0 = f.v;
#CLAUDE-     var vs = math.sqrt(2.0 * weight_N / (air_density(z) * self.perf.wing_area_m2 * CL_MAX * cl_mult_now(self)));
#CLAUDE-     var R1 = v0 * v0 / (g * math.max(f.n_ok - 1.0, 1.0));
#CLAUDE-     var vq2 = (v0 * v0 - 2.0 * g * R1) * RACE_VTM_ENERGY;
#CLAUDE-     if (vq2 < (RACE_VTM_VMIN * vs) * (RACE_VTM_VMIN * vs))
#CLAUDE-         return { ok: 0, reason: sprintf("too slow at the vertical: %.0f m/s from %.0f at the gate, pulling up at %.0f m radius", math.sqrt(math.max(vq2, 0.0)), v0, R1) };
#CLAUDE-     var rr = (self.perf["max_roll_rate_aero"] or 90.0) * D2R;
#CLAUDE-     var best = nil;
#CLAUDE-     for (var i = 0; i < RACE_VTM_HEADINGS; i += 1) {
#CLAUDE-         var ps = 2.0 * math.pi * i / RACE_VTM_HEADINGS;
#CLAUDE-         var uo = [math.sin(ps), math.cos(ps)];
#CLAUDE-         var roll = math.acos(math.clamp(u0[0] * uo[0] + u0[1] * uo[1], -1.0, 1.0));
#CLAUDE-         var Lu = math.sqrt(vq2) * (roll / rr + RACE_VTM_ROLL_PAD_S);
#CLAUDE-         #CLAUDE+ the load over the top: RACE_VTM_TOP_G, or less if the stall allows less at the speed there, RACE_STALL_FRAC of (v_t / v_s)^2
#CLAUDE-         var nt = RACE_VTM_TOP_G;  var vt2 = 0.0;
#CLAUDE-         for (var it = 0; it < 5; it += 1) {
#CLAUDE-             vt2 = (vq2 - 2.0 * g * Lu) * (nt + 1.0) / (nt + 3.0);
#CLAUDE-             nt = math.min(RACE_VTM_TOP_G, RACE_STALL_FRAC * vt2 / (vs * vs));
#CLAUDE-         }
#CLAUDE-         vt2 = (vq2 - 2.0 * g * Lu) * (nt + 1.0) / (nt + 3.0);
#CLAUDE-         if (vt2 < (RACE_VTM_VMIN * vs) * (RACE_VTM_VMIN * vs)) continue;
#CLAUDE-         var Rt = vt2 / (g * (nt + 1.0));
#CLAUDE-         var X = [e1[0] + R1 * u0[0] - (2.0 * Rt - R1) * uo[0], e1[1] + R1 * u0[1] - (2.0 * Rt - R1) * uo[1]];
#CLAUDE-         var len = math.pi * R1 + 2.0 * Lu + math.pi * Rt;
#CLAUDE-         var db = race_dubins(X, uo, s1, nxt.u, R_next, nxt.v, RACE_R_MULTS);
#CLAUDE-         if (db == nil) continue;
#CLAUDE-         if (best == nil or len + db.cost < best.cost) best = { cost: len + db.cost, uo: uo, Lu: Lu, Rt: Rt, vt: math.sqrt(vt2), X: X, len: len };
#CLAUDE-     }
#CLAUDE-     if (best == nil) return { ok: 0, reason: sprintf("too slow over the top for any heading out, %.0f m/s at the vertical", math.sqrt(vq2)) };
#CLAUDE-     var up = [0.0, 0.0, 1.0];  var dn = [0.0, 0.0, -1.0];
#CLAUDE-     var u03 = [u0[0], u0[1], 0.0];  var uo3 = [best.uo[0], best.uo[1], 0.0];
#CLAUDE-     var S = [e1[0], e1[1], z];
#CLAUDE-     var el = [];
#CLAUDE-     var cA = v3add(S, v3scale(up, R1));
#CLAUDE-     append(el, { kind: "arc3", c3: cA, e1: dn, e2: u03, R: R1, len: 0.5 * math.pi * R1 });
#CLAUDE-     var P = v3add(cA, v3scale(u03, R1));
#CLAUDE-     if (best.Lu > 0.1) append(el, { kind: "line3", a3: P, u3: up, len: best.Lu });
#CLAUDE-     var P2 = v3add(P, v3scale(up, best.Lu));
#CLAUDE-     var cB = v3add(P2, v3scale(uo3, -best.Rt));
#CLAUDE-     append(el, { kind: "arc3", c3: cB, e1: uo3, e2: up, R: best.Rt, len: math.pi * best.Rt });
#CLAUDE-     var Q = v3add(P2, v3scale(uo3, -2.0 * best.Rt));
#CLAUDE-     if (best.Lu > 0.1) append(el, { kind: "line3", a3: Q, u3: dn, len: best.Lu });
#CLAUDE-     var Q2 = v3add(Q, v3scale(dn, best.Lu));
#CLAUDE-     append(el, { kind: "arc3", c3: v3add(Q2, v3scale(uo3, R1)), e1: v3scale(uo3, -1.0), e2: dn, R: R1, len: 0.5 * math.pi * R1 });
#CLAUDE-     return { ok: 1, elems: el, X: best.X, u_out: best.uo, len: best.len, h_top_m: R1 + best.Lu + best.Rt, v_top: best.vt, R1: R1, Rt: best.Rt,
#CLAUDE-              roll_deg: math.acos(math.clamp(u0[0] * best.uo[0] + u0[1] * best.uo[1], -1.0, 1.0)) * R2D, hdg_out: wrap360(math.atan2(best.uo[0], best.uo[1]) * R2D) };
#CLAUDE- };

#CLAUDE~ 0.26.1: the VTM in a tilted plane. The climb and the dive lean RACE_VTM_TILT_DEG (gate key tilt=, 0 vertical) from the vertical, to one side,
#CLAUDE+ which cuts the height by about cos(tilt): w_up = cos(tilt) up + sin(tilt) s, s across the heading in; w_dn the same across the heading out, on
#CLAUDE+ the side that makes w_dn = w_up for a straight reversal. The top is an arc from w_up to -w_dn, a half loop for a straight reversal. With the
#CLAUDE+ tilt, gravity is cos(tilt) in the plane and sin(tilt) across it, which the lift also carries: at the bottom n^2 = (v^2/(gR) + cos)^2 + sin^2,
#CLAUDE+ at the top n^2 = (v^2/(gR) - cos)^2 + sin^2, so R1 = v0^2 / (g (sqrt(n^2 - sin^2) - cos)) and Rt = v_t^2 / (g K), K = cos + sqrt(n_t^2 - sin^2);
#CLAUDE+ v_q^2 = (v0^2 - 2 g R1 cos) k at the top of the pull-up, v_t^2 = (v_q^2 - 2 g Lu cos) / (1 + 2 cos / K) over the top. The line down is set so the
#CLAUDE+ pull-out ends at the gate's height. Both sides and RACE_VTM_HEADINGS headings out are tried; the cheapest with the next leg wins.
#CLAUDE+ 0.28.8: the height, m, for the point X3 on the leg from gate f to gate nxt: their heights blended by how far along the line between them X3
#CLAUDE+ lies, as race_safety blends their ground; z, gate f's height, where either's is not known
var race_vtm_z_out = func(f, nxt, X3, z) {
    if (nxt == nil or nxt["h_ft"] == nil or f["h_ft"] == nil) return z;
    var lx = nxt.xy[0] - f.xy[0];  var ly = nxt.xy[1] - f.xy[1];
    var tt = math.clamp(((X3[0] - f.xy[0]) * lx + (X3[1] - f.xy[1]) * ly) / math.max(lx * lx + ly * ly, 1.0), 0.0, 1.0);
    return z + (nxt.h_ft - f.h_ft) * 0.3048 * tt;
};

var race_vtm = func(self, f, nxt, e1, s1, z, R_next) {
    var u0 = f.u;
    var v0 = f.v;
    var vs = math.sqrt(2.0 * weight_N / (air_density(z) * self.perf.wing_area_m2 * CL_MAX * cl_mult_now(self)));
    var tilt = ((f.g["tilt"] != nil) ? f.g.tilt : RACE_VTM_TILT_DEG) * D2R;
    var ct = math.cos(tilt);  var st_ = math.sin(tilt);
    var n1 = math.max(f.n_ok, st_ + 1.01);
    var R1 = v0 * v0 / (g * math.max(math.sqrt(n1 * n1 - st_ * st_) - ct, 0.5));
    var vq2 = (v0 * v0 - 2.0 * g * R1 * ct) * RACE_VTM_ENERGY;
    if (vq2 < (RACE_VTM_VMIN * vs) * (RACE_VTM_VMIN * vs))
        return { ok: 0, reason: sprintf("too slow at the top of the pull-up: %.0f m/s from %.0f at the gate, pulling up at %.0f m radius", math.sqrt(math.max(vq2, 0.0)), v0, R1) };
    var rr = (self.perf["max_roll_rate_aero"] or 90.0) * D2R;
    var up = [0.0, 0.0, 1.0];
    var u03 = [u0[0], u0[1], 0.0];
    var best = nil;
    foreach (var sd; [1.0, -1.0]) for (var i = 0; i < RACE_VTM_HEADINGS; i += 1) {
        if (tilt < 0.01 and sd < 0.0) break;
        var ps = 2.0 * math.pi * i / RACE_VTM_HEADINGS;
        var uo = [math.sin(ps), math.cos(ps)];  var uo3 = [uo[0], uo[1], 0.0];
        var s3 = [-sd * u0[1], sd * u0[0], 0.0];  var s2 = [sd * uo[1], -sd * uo[0], 0.0];
        var wup = v3add(v3scale(up, ct), v3scale(s3, st_));  var wdn = v3add(v3scale(up, ct), v3scale(s2, st_));
        var d1 = wup;  var d2 = v3scale(wdn, -1.0);
        var nc = v3sub(d2, v3scale(d1, v3dot(d1, d2)));
        if (v3len(nc) < 1e-3) { var mo = v3scale(uo3, -1.0);  nc = v3sub(mo, v3scale(d1, v3dot(d1, mo))); }
        nc = v3unit(nc);
        var sig = math.atan2(v3len(v3cross(d1, d2)), v3dot(d1, d2));
        if (v3dot(d1, d2) < -0.999) sig = math.pi;
        var roll = math.acos(math.clamp(v3dot(v3scale(u03, -1.0), nc), -1.0, 1.0));
        var Lu = math.sqrt(vq2) * (roll / rr + RACE_VTM_ROLL_PAD_S);
        var A = vq2 - 2.0 * g * Lu * ct;
        var nt = RACE_VTM_TOP_G;  var vt2 = 0.0;  var K = 1.0;
        for (var it = 0; it < 5; it += 1) {
            K = ct + math.sqrt(math.max(nt * nt - st_ * st_, 0.01));
            vt2 = A / (1.0 + 2.0 * ct / K);
            nt = math.max(math.min(RACE_VTM_TOP_G, RACE_STALL_FRAC * vt2 / (vs * vs)), st_ + 0.05);
        }
        if (vt2 < (RACE_VTM_VMIN * vs) * (RACE_VTM_VMIN * vs)) continue;
        var Rt = vt2 / (g * K);
        var S = [e1[0], e1[1], z];
        var cA = v3add(S, v3scale(wup, R1));
        var P = v3add(cA, v3scale(u03, R1));
        var P2 = v3add(P, v3scale(wup, Lu));
        var cB = v3add(P2, v3scale(nc, Rt));
        var Q = v3add(cB, v3scale(v3add(v3scale(nc, -math.cos(sig)), v3scale(d1, math.sin(sig))), Rt));
#CLAUDE-        var Ld = (Q[2] - z - R1 * ct) / math.max(ct, 0.05);
#CLAUDE-        if (Ld < 0.0) continue;
#CLAUDE-        var Q2 = v3add(Q, v3scale(wdn, -Ld));
#CLAUDE-        var cC = v3add(Q2, v3scale(uo3, R1));
#CLAUDE-        var X3 = v3add(cC, v3scale(wdn, -R1));
        #CLAUDE+ 0.28.8: the pull-out ends at the height for where it ends, the gates' heights blended along the leg as the judge blends their ground,
        #CLAUDE+ not at this gate's: a tilted VTM ends well along the leg, and at Monument Valley, the ground rising 4.6 m from G9 to the start, the
        #CLAUDE+ pull-out ended 15.6 m above the blended ground. The line down is made longer or shorter for it; twice, as the end moves with it
        var Ld = 0.0;  var Q2 = nil;  var cC = nil;  var X3 = nil;  var z_out = z;
        for (var zi = 0; zi < 2; zi += 1) {
            Ld = (Q[2] - z_out - R1 * ct) / math.max(ct, 0.05);
            Q2 = v3add(Q, v3scale(wdn, -Ld));
            cC = v3add(Q2, v3scale(uo3, R1));
            X3 = v3add(cC, v3scale(wdn, -R1));
            z_out = race_vtm_z_out(f, nxt, X3, z);
        }
        if (Ld < 0.0) continue;
        var htop = 0.0;
        for (var k = 0; k <= 8; k += 1) {
            var ph = sig * k / 8.0;
            htop = math.max(htop, cB[2] + Rt * (-math.cos(ph) * nc[2] + math.sin(ph) * d1[2]));
        }
        var len = math.pi * R1 + Lu + Ld + sig * Rt;
        var X = [X3[0], X3[1]];
        var db = race_dubins(X, uo, s1, nxt.u, R_next, nxt.v, RACE_R_MULTS);
        if (db == nil) continue;
        if (best == nil or len + db.cost < best.cost)
            best = { cost: len + db.cost, uo: uo, uo3: uo3, wup: wup, wdn: wdn, nc: nc, sig: sig, d1: d1, cA: cA, P: P, cB: cB, Q: Q, cC: cC, Q2: Q2, Lu: Lu, Ld: Ld,
                     Rt: Rt, vt: math.sqrt(vt2), X: X, len: len, htop: htop - z, roll: roll * R2D, side: sd };
    }
    if (best == nil) return { ok: 0, reason: sprintf("too slow over the top for any heading out, %.0f m/s at the top of the pull-up", math.sqrt(vq2)) };
    var b = best;
    var el = [];
    append(el, { kind: "arc3", c3: b.cA, e1: v3scale(b.wup, -1.0), e2: u03, R: R1, len: 0.5 * math.pi * R1 });
    if (b.Lu > 0.1) append(el, { kind: "line3", a3: b.P, u3: b.wup, len: b.Lu });
    append(el, { kind: "arc3", c3: b.cB, e1: v3scale(b.nc, -1.0), e2: b.d1, R: b.Rt, len: b.sig * b.Rt });
    if (b.Ld > 0.1) append(el, { kind: "line3", a3: b.Q, u3: v3scale(b.wdn, -1.0), len: b.Ld });
    append(el, { kind: "arc3", c3: b.cC, e1: v3scale(b.uo3, -1.0), e2: v3scale(b.wdn, -1.0), R: R1, len: 0.5 * math.pi * R1 });
    return { ok: 1, elems: el, X: b.X, u_out: b.uo, len: b.len, h_top_m: b.htop, v_top: b.vt, R1: R1, Rt: b.Rt, roll_deg: b.roll,
             hdg_out: wrap360(math.atan2(b.uo[0], b.uo[1]) * R2D), tilt_deg: tilt * R2D, side: (b.side > 0) ? "left" : "right" };
};

#CLAUDE+ 0.26.1: the attitude for a nose direction f and a body-up direction b, both [e, n, u] unit and at right angles: [pitch, roll, heading], deg.
var att_from_vectors = func(f, b) {
    var th = math.asin(math.clamp(f[2], -1.0, 1.0));
    var ps = math.atan2(f[0], f[1]);
    var u0 = [-math.sin(th) * math.sin(ps), -math.sin(th) * math.cos(ps), math.cos(th)];
    var r0 = [math.cos(ps), -math.sin(ps), 0.0];
    var ph = math.atan2(v3dot(b, r0), v3dot(b, u0));
    return [th * R2D, ph * R2D, wrap360(ps * R2D)];
};

#CLAUDE+ 0.26.1: the speed after climbing vertically at throttle thr: the height over which the speed falls from v_from to v_to, thrust, the drag
#CLAUDE+ at no lift and gravity, in steps of RACE_HH_STEP_M; nil if the speed does not fall that far within RACE_HH_MAX_UP_M.
var race_climb_len = func(self, v_from, v_to, z, thr = 1.0) {
    var v2 = v_from * v_from;  var h = 0.0;
    var m = self.perf.mass_kg;
    while (v2 > v_to * v_to) {
        var v = math.sqrt(v2);
        var rho = air_density(z + h);
        var T = thrust_net(self, thr, v, rho);
        var D = 0.5 * rho * v2 * self.perf.wing_area_m2 * cd0_now(self);
        v2 += 2.0 * RACE_HH_STEP_M * ((T - D) / m - g);
        h += RACE_HH_STEP_M;
        if (h > RACE_HH_MAX_UP_M) return nil;
    }
    return h;
};

#CLAUDE+ 0.26.1: the hammerhead, man=hammerhead on a gate. After the gate's straight: a quarter loop up at R1 into the vertical, a vertical line up at
#CLAUDE+ RACE_HH_UP_THR throttle, idle by default to keep it low, until the speed has fallen to RACE_HH_VPIV, the pivot, a cartwheel about the body's up axis through 180 deg in RACE_HH_PIVOT_S,
#CLAUDE+ nose over to the side pivot= (L or R, default RACE_HH_PIVOT_SIDE), at RACE_HH_PIVOT_THR throttle, then a vertical line down at idle while the
#CLAUDE+ aircraft rolls to the heading out, and a quarter loop out at full throttle to the gate's height. The line up's length from race_climb_len, with
#CLAUDE+ the thrust; the line down and the pull-out radius R3 from L_dn + R3 = R1 + L_up, R3 = v_d^2 / (g (n3 - 1)), v_d^2 = 2 g L_dn RACE_HH_DIVE_K, n3
#CLAUDE+ RACE_HH_PULL_FRAC of the turn load and no more than RACE_STALL_FRAC of the stall load at v_d. The pivot at the top is flown wherever the
#CLAUDE+ speed falls to RACE_HH_VPIV, and the line down starts from there. RACE_VTM_HEADINGS headings out are tried.
var race_hh = func(self, f, nxt, e1, s1, z, R_next) {
    var u0 = f.u;  var v0 = f.v;
    var vs = math.sqrt(2.0 * weight_N / (air_density(z) * self.perf.wing_area_m2 * CL_MAX * cl_mult_now(self)));
    var R1 = v0 * v0 / (g * math.max(f.n_ok - 1.0, 1.0));
    var vq = math.sqrt(math.max((v0 * v0 - 2.0 * g * R1) * RACE_VTM_ENERGY, 0.0));
    var Lup = race_climb_len(self, vq, RACE_HH_VPIV, z + R1, RACE_HH_UP_THR);
    if (Lup == nil) return { ok: 0, reason: "the aircraft does not slow down climbing vertically" };
    var H = R1 + Lup;
    var n3 = RACE_HH_PULL_FRAC * f.n_ok;  var Ldn = 0.0;  var vd2 = 0.0;
#CLAUDE-    for (var it = 0; it < 6; it += 1) {
#CLAUDE-        Ldn = H / (1.0 + 2.0 * RACE_HH_DIVE_K / math.max(n3 - 1.0, 0.2));
#CLAUDE-        vd2 = 2.0 * g * Ldn * RACE_HH_DIVE_K;
#CLAUDE-        n3 = math.min(RACE_HH_PULL_FRAC * f.n_ok, RACE_STALL_FRAC * vd2 / (vs * vs));
#CLAUDE-    }
#CLAUDE-    if (n3 < 1.5) return { ok: 0, reason: sprintf("too slow to pull out of the dive, %.0f m/s after %.0f m", math.sqrt(vd2), Ldn) };
#CLAUDE-    var R3 = vd2 / (g * (n3 - 1.0));
    #CLAUDE~ 0.26.3: the pull-out sized for its bottom, where the speed has grown by the R3 fallen in it: v_b^2 = v_d^2 + 2 g R3 k, n3 = v_b^2 / (g R3) + 1,
    #CLAUDE+ so R3 = v_d^2 / (g nd), nd = n3 - 1 - 2k; it was sized for the start of the pull-out, and the load at the bottom came to 5.8 g, not 3.7
    #CLAUDE+ Two limits: at the bottom n_b = v_b^2 / (g R3) + 1 no more than RACE_HH_PULL_FRAC of the turn load, nd = n_b - 1 - 2k; at the start, falling
    #CLAUDE+ vertically, the lift is all turn, v_d^2 / (g R3), within RACE_STALL_FRAC of the stall load (v_d / v_s)^2, so R3 >= v_s^2 / (RACE_STALL_FRAC g)
    var nb = RACE_HH_PULL_FRAC * f.n_ok;
    var nd = nb - 1.0 - 2.0 * RACE_HH_DIVE_K;
    var Rmin3 = vs * vs / (RACE_STALL_FRAC * g);
    var R3 = 0.0;
    if (nd > 0.2) { Ldn = H / (1.0 + 2.0 * RACE_HH_DIVE_K / nd);  R3 = H - Ldn; }
    if (nd <= 0.2 or R3 < Rmin3) { R3 = Rmin3;  Ldn = H - R3; }
    if (Ldn < 10.0) return { ok: 0, reason: sprintf("no room to pull out of the dive: %.0f m up, a pull-out of %.0f m at the least", H, Rmin3) };
    vd2 = 2.0 * g * Ldn * RACE_HH_DIVE_K;
    n3 = (vd2 + 2.0 * g * R3 * RACE_HH_DIVE_K) / (g * R3) + 1.0;
    var rr = (self.perf["max_roll_rate_aero"] or 90.0) * D2R;
    var up = [0.0, 0.0, 1.0];  var dn = [0.0, 0.0, -1.0];
    var u03 = [u0[0], u0[1], 0.0];
    var side = (f.g["pivot"] != nil) ? f.g.pivot : RACE_HH_PIVOT_SIDE;
    var S = [e1[0], e1[1], z];
    var cA = v3add(S, v3scale(up, R1));
    var P = v3add(cA, v3scale(u03, R1));
    var T = v3add(P, v3scale(up, Lup));                                   # the top, where the pivot is planned
    var best = nil;
    for (var i = 0; i < RACE_VTM_HEADINGS; i += 1) {
        var ps = 2.0 * math.pi * i / RACE_VTM_HEADINGS;
        var uo = [math.sin(ps), math.cos(ps)];  var uo3 = [uo[0], uo[1], 0.0];
        var roll = math.acos(math.clamp(-(u0[0] * uo[0] + u0[1] * uo[1]), -1.0, 1.0));   # from the lift behind, -u0, to uo
        if (math.sqrt(vd2) * 0.5 * (roll / rr + RACE_VTM_ROLL_PAD_S) > Ldn) continue;    # time to roll in the dive, at about half the speed at its end
        var X = [T[0] + R3 * uo[0], T[1] + R3 * uo[1]];
        var db = race_dubins(X, uo, s1, nxt.u, R_next, nxt.v, RACE_R_MULTS);
        if (db == nil) continue;
        if (best == nil or db.cost < best.cost) best = { cost: db.cost, uo: uo, uo3: uo3, X: X, roll: roll * R2D };
    }
    if (best == nil) return { ok: 0, reason: "no heading out leaves time to roll in the dive" };
    var el = [];
    append(el, { kind: "arc3", c3: cA, e1: dn, e2: u03, R: R1, len: 0.5 * math.pi * R1 });
    append(el, { kind: "line3", a3: P, u3: up, len: Lup, hh_up: 1 });
    append(el, { kind: "pivot", len: 0.0, l3: v3scale(u03, -1.0), side: side, top: T });
    append(el, { kind: "line3", a3: T, u3: dn, len: Ldn, hh_dn: 1 });
    var Q2 = v3add(T, v3scale(dn, Ldn));
    append(el, { kind: "arc3", c3: v3add(Q2, v3scale(best.uo3, R3)), e1: v3scale(best.uo3, -1.0), e2: dn, R: R3, len: 0.5 * math.pi * R3 });
    return { ok: 1, elems: el, X: best.X, u_out: best.uo, len: math.pi * 0.5 * (R1 + R3) + Lup + Ldn, h_top_m: H, R1: R1, R3: R3, Lup: Lup, Ldn: Ldn,
             roll_deg: best.roll, hdg_out: wrap360(math.atan2(best.uo[0], best.uo[1]) * R2D), side: side, v_dive: math.sqrt(vd2), n3: n3 };
};

#CLAUDE+ 0.26.1: the pivot at the top of a hammerhead, each tick: the nose turned from up through the side to down about the body's up axis, which
#CLAUDE+ stays e.l3, the direction the lift had at the top of the pull-up, in RACE_HH_PIVOT_S, eased in and out; the attitude set directly through
#CLAUDE+ wind_att.euler, the throttle at RACE_HH_PIVOT_THR. When it is done the lift direction is handed back to wind-axes mode and the line down is
#CLAUDE+ moved to start where the aircraft is.
var race_pivot = func(self, m, e, dt) {
#CLAUDE-    if (m["piv_t"] == nil) { m.piv_t = 0.0;  print(sprintf("race: pivot at %.0f m, %.0f m/s up", self.alt_ft * 0.3048, self.v_up)); }
    #CLAUDE~ 0.26.5: the pivot turns about the body's own top as it is at the start, levelled, not the top planned at the gate: since 0.26.4 the climb
    #CLAUDE+ may roll the wings into the wind's lean, and the top swung 49 deg in one tick as the pivot began
    if (m["piv_t"] == nil) {
        m.piv_t = 0.0;
        var wl = self["wa_l"];
        var lv = (wl != nil) ? [wl[0], wl[1], 0.0] : [0.0, 0.0, 0.0];
        m.piv_l3 = (v3len(lv) > 0.3) ? v3unit(lv) : e.l3;
        print(sprintf("race: pivot at %.0f m, %.0f m/s up; its top %.0f deg from the plan", self.alt_ft * 0.3048, self.v_up,
                      math.acos(math.clamp(v3dot(m.piv_l3, e.l3), -1.0, 1.0)) * R2D));
    }
    m.piv_t += dt;
    var fr = math.clamp(m.piv_t / RACE_HH_PIVOT_S, 0.0, 1.0);
    var ph = math.pi * (0.02 + 0.96 * 0.5 * (1.0 - math.cos(math.pi * fr)));
#CLAUDE-    var l = e.l3;
    var l = m["piv_l3"] or e.l3;                                      #CLAUDE~ 0.26.5
    var sd = v3cross([0.0, 0.0, 1.0], l);                                   # to the left of a nose-up aircraft whose top faces l
    if (e.side == "R") sd = v3scale(sd, -1.0);
    var f = v3add(v3scale([0.0, 0.0, 1.0], math.cos(ph)), v3scale(sd, math.sin(ph)));
    var at = att_from_vectors(f, l);
    self.wind_att = { euler: at };
    self.throttle = RACE_HH_PIVOT_THR;
    #CLAUDE+ 0.26.2: after the cartwheel the nose is held straight down, the attitude still set directly, until the aircraft is falling at
    #CLAUDE+ RACE_HH_VEXIT within RACE_HH_EXIT_DEG of the vertical: at a few m/s the velocity's direction means nothing, and handing over at once made
    #CLAUDE+ the wind-axes mode swing the nose to it, up to 90 deg in a tick
#CLAUDE-    var vv3 = [self.v_east, self.v_north, self.v_up];
    #CLAUDE~ 0.26.3: the air's velocity, as the wind-axes mode takes the nose from it: in 10 kt of wind the ground velocity was 4 deg off the vertical
    #CLAUDE+ at the handover, the air velocity 17, and the nose swung 16 deg
    var vv3 = [self.v_east - (self["wind_e"] or 0.0), self.v_north - (self["wind_n"] or 0.0), self.v_up];
    var vl3 = v3len(vv3);
    var off = (vl3 > 0.1) ? math.acos(math.clamp(-self.v_up / vl3, -1.0, 1.0)) * R2D : 180.0;
    if (fr >= 1.0 and !(vl3 >= RACE_HH_VEXIT and off <= RACE_HH_EXIT_DEG) and m.piv_t < RACE_HH_PIVOT_S + RACE_HH_FALL_MAX_S) {
#CLAUDE-        self.wind_att = { euler: att_from_vectors([0.0, 0.0, -1.0], l) };
        #CLAUDE~ 0.26.3: the nose turns from straight down to the air's velocity as the speed grows from RACE_HH_VBLEND to RACE_HH_VEXIT, so at the
        #CLAUDE+ handover it is where the wind-axes mode will put it: in wind the air's velocity is off the vertical, and a nose held straight down
        #CLAUDE+ swung 15 deg at the handover
        var wb = math.clamp((vl3 - RACE_HH_VBLEND) / (RACE_HH_VEXIT - RACE_HH_VBLEND), 0.0, 1.0);
        var fd = (vl3 > 0.1) ? v3unit(v3add(v3scale([0.0, 0.0, -1.0], 1.0 - wb), v3scale(vv3, wb / vl3))) : [0.0, 0.0, -1.0];
        var lb = v3unit(v3sub(l, v3scale(fd, v3dot(l, fd))));
        self.wind_att = { euler: att_from_vectors(fd, lb) };
        m.piv_l = lb;
        self.throttle = 0.0;
        return;
    }
    if (fr >= 1.0) {
        print(sprintf("race: pivot done, falling at %.0f m/s, %.0f deg off the vertical, after %.1f s", vl3, off, m.piv_t));
        m.piv_t = nil;  m.piv_l3 = nil;                                 #CLAUDE~ 0.26.5: piv_l3
        m.k += 1;
        var dnl = m.path[m.k];
        var zend = dnl.a3[2] - dnl.len;
        var z_now = self.alt_ft * 0.3048;
        dnl.a3 = [dnl.a3[0], dnl.a3[1], z_now];
        dnl.len = math.max(z_now - zend, 0.1);
#CLAUDE-        self.wa_l = l;  self.wa_alpha = 0.0;
#CLAUDE-        self.wind_att = { ldir: l, alpha: 0.0 };
        var lh = m["piv_l"] or l;  m.piv_l = nil;                       #CLAUDE~ 0.26.3: the body's up as the nose was last set
        self.wa_l = lh;  self.wa_alpha = 0.0;
        self.wind_att = { ldir: lh, alpha: 0.0 };
        m.t_last = 0.0;
        race_hh_replan(self, m);                                         #CLAUDE+ 0.26.4
    }
};

#CLAUDE+ 0.26.4: at the end of a hammerhead's pivot, the rest of it re-planned from where the aircraft is. The vertical lines are flown in the air, so
#CLAUDE+ the wind has carried the aircraft off the planned top, and will carry it further in the dive, about the wind times the dive's time. The line
#CLAUDE+ down and the pull-out are moved by that much, and the Dubins turns from the pull-out's end to the next gate's straight are planned again; the
#CLAUDE+ heading out stays, so the roll in the dive is as planned. If no Dubins path is found, the plan is kept as it was.
var race_hh_replan = func(self, m) {
    var path = m.path;  var kd = m.k;  var ka = kd + 1;
    if (ka + 1 >= size(path) or path[ka].kind != "arc3" or path[kd]["hh_dn"] == nil) return;
    var dnl = path[kd];  var arc = path[ka];
    var j = ka + 1;
    while (j < size(path) and !path[j]["gl"]) j += 1;
    if (j >= size(path) or j == ka + 1) return;
    var gl = path[j];  var old = path[ka + 1];
    var p = course_xy_now(self, m.c);
    var wv = [self["wind_e"] or 0.0, self["wind_n"] or 0.0];
    var vd = math.sqrt(RACE_HH_VEXIT * RACE_HH_VEXIT + 2.0 * g * dnl.len * RACE_HH_DIVE_K);
    var t_dn = dnl.len / (0.5 * (RACE_HH_VEXIT + vd));
    var xe = [p[0] + wv[0] * t_dn, p[1] + wv[1] * t_dn];                  # where the line down will end, over the ground
    var D = [xe[0] - dnl.a3[0], xe[1] - dnl.a3[1]];
    var X = [arc.c3[0] + D[0], arc.c3[1] + D[1]];
    var uo = v3unit([-arc.e1[0], -arc.e1[1], 0.0]);
    var R = arc["dub_R"] or 100.0;
    var sp = old.speed_mps;
    var db = race_dubins(X, [uo[0], uo[1]], [gl.ax, gl.ay], [gl.ux, gl.uy], R, sp, RACE_R_MULTS);
    if (db == nil) { print("race: hammerhead not re-planned, no path from the pull-out to the next gate");  return; }
    var els = [];
    foreach (var sg; db.segs) {
        if (sg[0] == "arc") {
            if (sg[5] * sg[6] < 0.1) continue;
            append(els, { kind: "arc", cx: sg[1], cy: sg[2], R: sg[6], a0: sg[3], dir: sg[4], len: sg[5] * sg[6] });
        } elsif (sg[5] > 0.1) append(els, { kind: "line", ax: sg[1], ay: sg[2], ux: sg[3], uy: sg[4], len: sg[5], gl: 0 });
    }
    if (!size(els)) return;
    var h0 = old.h_a;  var h1 = path[j - 1].h_b;
    var tot = 0.0;  foreach (var ne; els) tot += ne.len;
    var run = 0.0;
    foreach (var ne; els) {
        ne.leg = old.leg;  ne.lap = old.lap;  ne.to = old.to;  ne.pt = old.pt;  ne.speed_mps = sp;  ne.floor_ft = -1e9;
        ne.h_a = h0 + (h1 - h0) * run / math.max(tot, 0.1);  run += ne.len;  ne.h_b = h0 + (h1 - h0) * run / math.max(tot, 0.1);
    }
    dnl.a3 = [xe[0], xe[1], dnl.a3[2]];
    arc.c3 = [X[0], X[1], arc.c3[2]];
    var np = subvec(path, 0, ka + 1) ~ els ~ subvec(path, j);
    var dk = size(els) - (j - ka - 1);
    var mk = m.race.marks;
    forindex (var q; mk) if (mk[q] >= j) mk[q] += dk;
    m.path = np;  m.race.path = np;
    print(sprintf("race: hammerhead re-planned at the pivot: %.0f m drift by the pull-out", math.sqrt(D[0] * D[0] + D[1] * D[1])));
};

#CLAUDE+ The path of a race: elements as course_path's, with h_a and h_b heights, ft. Also returns the gates in course coordinates, in the order flown.
var race_path = func(self, c, p0, u0, laps, wind_mps, turn_g) {
    var o = c.points[0];
    var gates = c.race.gates;
    var N = size(gates);
    var span = race_wingspan() or 10.0;
    var qS1 = 0.5 * air_density(o.alt_ft * 0.3048) * self.perf.wing_area_m2;
    #CLAUDE+ each gate: where the path crosses it, its direction, speed, the half straight and the height wanted
    var gp = [];
    var vtms = [];                                                   #CLAUDE+ 0.27.0: here, for the quadros' lines
    forindex (var i; gates) {
        var g_ = gates[i];
        var pt = c.points[i];
        var xy = course_en(o.lat, o.lon, g_.lat, g_.lon);
        var u = [math.sin(g_.dir_deg * D2R), math.cos(g_.dir_deg * D2R)];
        var v = c.legs[i].speed_kt * kts_to_mps;
        var hs = (g_.type == "pylon" or g_.type == "wp") ? 0.0 : 0.5 * RACE_GATE_STRAIGHT_S * v;
        var cxy = xy;
        if (g_.type == "pylon") {
            var off = RACE_PYLON_R_BASE + 0.5 * span + RACE_PYLON_PASS_M;
            var sgn = (g_.side == "R") ? 1.0 : -1.0;                   # pylon on the right: the path to its left
            cxy = [xy[0] - sgn * off * u[1], xy[1] + sgn * off * u[0]];
        }
        var n_ok = math.min(turn_g, RACE_STALL_FRAC * qS1 * v * v * CL_MAX * cl_mult_now(self) / weight_N, RACE_N_FRAC * (self.perf["n_max_pos"] or 6.0));
        var vw = v + wind_mps;
#CLAUDE-        append(gp, { g: g_, xy: xy, c: cxy, u: u, v: v, hs: hs, h_ft: pt.alt_ft, R: vw * vw / (g * math.sqrt(math.max(n_ok * n_ok - 1.0, 0.25))), n_ok: n_ok });
        #CLAUDE~ 0.27.0: each entry of gp is a crossing; a quadro gives two, through the square on dir and, after its 270 deg turn, at right angles.
        #CLAUDE+ A knife crossing has knife, the wing down, and kw, its length through the pylons, and a straight long enough to roll to knife-edge
        #CLAUDE+ at the roll rate, plus RACE_KNIFE_PAD_S, before it
        var Rg = vw * vw / (g * math.sqrt(math.max(n_ok * n_ok - 1.0, 0.25)));
        var rrk = self.perf["max_roll_rate_aero"] or 90.0;
        var hsk = func(kw) { return math.max(hs, 0.5 * kw + v * (90.0 / rrk + RACE_KNIFE_PAD_S)); };
        if (g_.type == "quadro") {
            var d2 = g_.dir_deg + ((g_.turn == "L") ? 90.0 : -90.0);
            var u2 = [math.sin(d2 * D2R), math.cos(d2 * D2R)];
            append(gp, { g: g_, xy: xy, c: xy, u: u, v: v, hs: hsk(g_.w), h_ft: pt.alt_ft, R: Rg, n_ok: n_ok, knife: g_.knife, kw: g_.w, pass: "a" });
            append(gp, { g: g_, xy: xy, c: xy, u: u2, v: v, hs: hsk(g_.w), h_ft: pt.alt_ft, R: Rg, n_ok: n_ok, knife: g_.knife2, kw: g_.w, pass: "b" });
            append(vtms, sprintf("quadro at gate %d %s: through on %03.0f, knife-edge %s wing down; a 270 deg turn to the %s; through on %03.0f, %s wing down",
                                 g_.n, g_.name, g_.dir_deg, (g_.knife == "L") ? "left" : "right", (g_.turn == "L") ? "left" : "right", wrap360(d2),
                                 (g_.knife2 == "L") ? "left" : "right"));
        } elsif (g_.type == "knife") append(gp, { g: g_, xy: xy, c: cxy, u: u, v: v, hs: hsk(0.0), h_ft: pt.alt_ft, R: Rg, n_ok: n_ok, knife: g_.knife, kw: 0.0, pass: "" });
        else append(gp, { g: g_, xy: xy, c: cxy, u: u, v: v, hs: hs, h_ft: pt.alt_ft, R: Rg, n_ok: n_ok });
    }
    N = size(gp);                                                    #CLAUDE+ 0.27.0: the crossings a lap
    var path = [];
    var loops = [];  var loops_h = {};
#CLAUDE-    var vtms = [];  var vtm_bad = [];  var vtm_bad_h = {};           #CLAUDE+ 0.26.0
    var vtm_bad = [];  var vtm_bad_h = {};                           #CLAUDE~ 0.27.0: vtms declared before the crossings, which add the quadros' lines
    var rmin = 1e9;
    var mk_line = func(a, u, len, leg, lap, to, pt, sp, gl = 0) {
        return { kind: "line", ax: a[0], ay: a[1], ux: u[0], uy: u[1], len: len, leg: leg, lap: lap, to: to, speed_mps: sp, pt: pt, floor_ft: -1e9, gl: gl };
    };
    var add_dubins = func(a, ua, b, ub, R, leg, lap, to, pt, sp, tag) {
        var db = race_dubins(a, ua, b, ub, R, sp, RACE_R_MULTS);   #CLAUDE~ 0.25.3: radii from RACE_R_MULTS, the bank costed
        if (db == nil) return 0;
        var turned = 0.0;
        foreach (var sg; db.segs) {
            if (sg[0] == "arc") {
                var Ra = sg[6];                                         #CLAUDE+ 0.25.3: each arc its own radius
                if (sg[5] * Ra < 0.1) continue;
                turned += sg[5];
                if (Ra < rmin) rmin = Ra;
                append(path, { kind: "arc", cx: sg[1], cy: sg[2], R: Ra, a0: sg[3], dir: sg[4], len: sg[5] * Ra, leg: leg, lap: lap, to: to, speed_mps: sp,   #CLAUDE~ 0.25.3: R was the one radius
                               pt: pt, floor_ft: -1e9 });
            } elsif (sg[5] > 0.1) append(path, mk_line([sg[1], sg[2]], [sg[3], sg[4]], sg[5], leg, lap, to, pt, sp));
        }
        if (turned > 1.5 * math.pi and tag != nil and !contains(loops_h, tag)) { append(loops, tag);  loops_h[tag] = 1; }
        return 1;
    };
    #CLAUDE+ the order: the start gate, then gates 2 to N and the start gate again, laps times
    var seq = [0];
    for (var lap = 1; lap <= laps; lap += 1) for (var i = 1; i <= N; i += 1) append(seq, math.mod(i, N));
    #CLAUDE+ the join
    var f0 = gp[0];
    var lead = f0.hs + RACE_JOIN_STRAIGHT_S * f0.v;                 # the join ends on a straight into the start gate
    var s0 = [f0.c[0] - f0.u[0] * lead, f0.c[1] - f0.u[1] * lead];
    var k_join = size(path);
    add_dubins(p0.xy, u0, s0, f0.u, f0.R, 0, 0, 1, f0.c, f0.v, nil);
    append(path, mk_line(s0, f0.u, lead - f0.hs, 0, 0, 1, f0.c, f0.v));
    var marks = [];                                                  # the index in path of each gate's crossing, in seq order
    forindex (var q; seq) {
        var gi = seq[q];  var f = gp[gi];
        var lap = (q == 0) ? 1 : int((q - 1) / N) + 1;
        var nxt = (q + 1 < size(seq)) ? gp[seq[q + 1]] : nil;
        var leg_in = (q == 0) ? 0 : gp[seq[q - 1]].g.n;
        var lap_in = (q == 0) ? 0 : lap;
        if (f.hs > 0.0) append(path, mk_line([f.c[0] - f.u[0] * f.hs, f.c[1] - f.u[1] * f.hs], f.u, f.hs, leg_in, lap_in, f.g.n, f.c, f.v, 1));
        if (f.hs > 0.0 and f["knife"] != nil) { path[size(path) - 1].knife = f.knife;  path[size(path) - 1].kw = f.kw; }   #CLAUDE+ 0.27.0
        append(marks, size(path));
        var lap_out = (q + 1 < size(seq) and math.mod(q, N) == 0 and q > 0) ? lap + 1 : lap;
        if (q == 0) lap_out = 1;
        if (nxt == nil) { append(path, mk_line(f.c, f.u, f.hs + RACE_EXIT_M, f.g.n, lap, f.g.n, f.c, f.v, 1));  break; }
        var e1 = [f.c[0] + f.u[0] * f.hs, f.c[1] + f.u[1] * f.hs];
        if (f.hs > 0.0) append(path, mk_line(f.c, f.u, f.hs, f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v, 1));
        if (f.hs > 0.0 and f["knife"] != nil) { path[size(path) - 1].knife = f.knife;  path[size(path) - 1].kw = f.kw; }   #CLAUDE+ 0.27.0
        var s1 = [nxt.c[0] - nxt.u[0] * nxt.hs, nxt.c[1] - nxt.u[1] * nxt.hs];
        #CLAUDE+ 0.26.0: a vertical turning manoeuvre after the gate, then on to the next gate from where it ends
        var u_from = f.u;
        if (f.g.man == "vtm" or f.g.man == "hammerhead") {               #CLAUDE~ 0.26.1: or the hammerhead
            var vt = (f.g.man == "vtm") ? race_vtm(self, f, nxt, e1, s1, f.h_ft * 0.3048, nxt.R) : race_hh(self, f, nxt, e1, s1, f.h_ft * 0.3048, nxt.R);
            if (vt.ok) {
                foreach (var ve; vt.elems) {
                    ve.leg = f.g.n;  ve.lap = lap_out;  ve.to = nxt.g.n;  ve.pt = nxt.c;  ve.speed_mps = f.v;  ve.floor_ft = -1e9;
                    append(path, ve);
                }
                if (q <= N and f.g.man == "vtm") append(vtms, sprintf("VTM at gate %d %s: tilted %.0f deg to the %s, up to %.0f m above it, %.0f kt over the top; pull-up %.0f m, top %.0f m radius; %.0f deg roll on the climb; out on %03.0f",
                                                  f.g.n, f.g.name, vt.tilt_deg, vt.side, vt.h_top_m, vt.v_top / kts_to_mps, vt.R1, vt.Rt, vt.roll_deg, vt.hdg_out));   #CLAUDE~ 0.26.1: the tilt
                if (q <= N and f.g.man == "hammerhead") append(vtms, sprintf("hammerhead at gate %d %s: pull-up %.0f m, %.0f m up to the pivot, %.0f m above the gate, pivot to the %s; %.0f m dive at idle to %.0f kt, pull-out %.0f m at %.1f g; %.0f deg roll in the dive; out on %03.0f",
                                                  f.g.n, f.g.name, vt.R1, vt.Lup, vt.h_top_m, (vt.side == "L") ? "left" : "right", vt.Ldn, vt.v_dive / kts_to_mps, vt.R3, vt.n3, vt.roll_deg, vt.hdg_out));
                vt.elems[size(vt.elems) - 1].dub_R = math.min(f.R, nxt.R);   #CLAUDE+ 0.26.4: for the re-plan at the pivot
                e1 = vt.X;  u_from = vt.u_out;
            } elsif (!contains(vtm_bad_h, f.g.n)) { append(vtm_bad, sprintf("gate %d %s: %s", f.g.n, f.g.name, vt.reason));  vtm_bad_h[f.g.n] = 1; }
        }
#CLAUDE-        if (!add_dubins(e1, f.u, s1, nxt.u, math.min(f.R, nxt.R), f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v, sprintf("%d to %d", f.g.n, nxt.g.n)))
#CLAUDE-            append(path, mk_line(e1, f.u, 1.0, f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v));
#CLAUDE-        if (!add_dubins(e1, u_from, s1, nxt.u, math.min(f.R, nxt.R), f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v, sprintf("%d to %d", f.g.n, nxt.g.n)))   #CLAUDE~ 0.26.0: from u_from
        #CLAUDE+ 0.27.0: between a quadro's two passes, its 270 deg turn, the Red Bull figure: on past the square by R - hs, a 270 deg arc of R to the side
        #CLAUDE+ of the turn, and back to the second pass's straight, R the turn radius and at least each pass's half straight. A Dubins path cannot
        #CLAUDE+ start or end with a straight, and its best, two 225 deg turns the other way, was half as long again
        if (f.g == nxt.g) {
            var Rq = math.max(math.min(f.R, nxt.R), f.hs, nxt.hs);
            var sq = (f.g.turn == "L") ? [-f.u[1], f.u[0]] : [f.u[1], -f.u[0]];    # to the side of the turn
            var d1 = Rq - f.hs;  var d2 = Rq - nxt.hs;
            var P0 = [e1[0] + f.u[0] * d1, e1[1] + f.u[1] * d1];
            if (d1 > 0.1) append(path, mk_line(e1, f.u, d1, f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v));
            #CLAUDE+ as two arcs of 135 deg: the place along an arc is found from its angle, which cannot tell 270 deg from -90
            var qd = (f.g.turn == "L") ? 1 : -1;  var qa = math.atan2(-sq[1], -sq[0]);
            foreach (var hq; [0, 1])
                append(path, { kind: "arc", cx: P0[0] + sq[0] * Rq, cy: P0[1] + sq[1] * Rq, R: Rq, a0: qa + qd * hq * 0.75 * math.pi, dir: qd,
                               len: 0.75 * math.pi * Rq, leg: f.g.n, lap: lap_out, to: nxt.g.n, speed_mps: nxt.v, pt: nxt.c, floor_ft: -1e9 });
            if (Rq < rmin) rmin = Rq;
            if (d2 > 0.1) append(path, mk_line([f.c[0] + sq[0] * Rq, f.c[1] + sq[1] * Rq], [-sq[0], -sq[1]], d2, f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v));
            continue;
        }
        if (!add_dubins(e1, u_from, s1, nxt.u, math.min(f.R, nxt.R), f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v, (f.g == nxt.g) ? nil : sprintf("%d to %d", f.g.n, nxt.g.n)))
            append(path, mk_line(e1, u_from, 1.0, f.g.n, lap_out, nxt.g.n, nxt.c, nxt.v));
    }
    #CLAUDE+ heights: straight from gate to gate by distance along the path; the join from the aircraft's height
    var hk = [p0.alt_ft];  var kk = [k_join];
    forindex (var q; seq) { append(hk, gp[seq[q]].h_ft);  append(kk, marks[q]); }
    append(kk, size(path));  append(hk, gp[seq[size(seq) - 1]].h_ft);
    #CLAUDE+ 0.28.8: a VTM or hammerhead's 3D elements have their own heights, so they take no share of the change from gate to gate: before the
    #CLAUDE+ manoeuvre the 2D elements hold the gate's height, where it starts, and after it they run from where it ends to the next gate's height.
    #CLAUDE+ Counted over the VTM too, the line after it started metres below the pull-out at Monument Valley, where the gates' ground differs
    for (var j = 0; j + 1 < size(kk); j += 1) {
        var k3 = -1;  for (var k = kk[j]; k < kk[j + 1]; k += 1) if (course_is3(path[k])) k3 = k;   #CLAUDE+ 0.28.8
        var h0 = hk[j];  var kf = kk[j];                                                              #CLAUDE+ 0.28.8
        if (k3 >= 0) { h0 = course_elem3(path[k3], path[k3].len).p[2] / 0.3048;  kf = k3 + 1; }     #CLAUDE+ 0.28.8
        for (var k = kk[j]; k < kf; k += 1) if (!course_is3(path[k])) { path[k].h_a = hk[j];  path[k].h_b = hk[j]; }   #CLAUDE+ 0.28.8
        var tot = 0.0;
#CLAUDE-        for (var k = kk[j]; k < kk[j + 1]; k += 1) tot += path[k].len;
        for (var k = kf; k < kk[j + 1]; k += 1) tot += path[k].len;      #CLAUDE~ 0.28.8: from the manoeuvre's end
        var run = 0.0;
#CLAUDE-        for (var k = kk[j]; k < kk[j + 1]; k += 1) {
        for (var k = kf; k < kk[j + 1]; k += 1) {                        #CLAUDE~ 0.28.8
            var e = path[k];
#CLAUDE-            e.h_a = hk[j] + (hk[j + 1] - hk[j]) * run / math.max(tot, 0.1);
            e.h_a = h0 + (hk[j + 1] - h0) * run / math.max(tot, 0.1);    #CLAUDE~ 0.28.8: from h0
            run += e.len;
#CLAUDE-            e.h_b = hk[j] + (hk[j + 1] - hk[j]) * run / math.max(tot, 0.1);
            e.h_b = h0 + (hk[j + 1] - h0) * run / math.max(tot, 0.1);    #CLAUDE~ 0.28.8
        }
    }
    return { path: path, gp: gp, seq: seq, marks: marks, rmin: rmin, loops: loops, vtms: vtms, vtm_bad: vtm_bad };   #CLAUDE~ 0.26.0: vtms, vtm_bad
};

#CLAUDE+ 0.29.0: a refusal, in the console and on screen unless opts.screen is 0
var race_refused = func(opts, text) {
    print(text);
    if (((opts or {})["screen"] != nil) ? opts.screen : RACE_SCREEN) { race_screen_clear();  race_say(nil, text, "out"); }
};

var start_race = func(self, opts = nil) {
    opts = opts or {};
    var c = opts["race"];
    if (typeof(c) == "scalar") c = RACES[c];
    if (c == nil) {
#CLAUDE- print("race refused: no such race" ~ (typeof(opts["race"]) == "scalar" ? " \"" ~ opts.race ~ "\"" : "") ~ "; loaded: " ~ string.join(", ", keys(RACES)));
        race_refused(opts, "race refused: no such race" ~ (typeof(opts["race"]) == "scalar" ? " \"" ~ opts.race ~ "\"" : "") ~ "; loaded: " ~ string.join(", ", keys(RACES)));   #CLAUDE~ 0.29.0: on screen too
        self.last_race = { outcome: "refused" };
        return nil;
    }
#CLAUDE- if (self["on_ground"]) { print("race refused: on the ground; take off first");  self.last_race = { outcome: "refused" };  return nil; }
    if (self["on_ground"]) { race_refused(opts, "race refused: on the ground; take off first");  self.last_race = { outcome: "refused" };  return nil; }   #CLAUDE~ 0.29.0: on screen too
    var nerr = 0;
    foreach (var pr; c["problems"] or []) if (pr.level == "error") nerr += 1;
#CLAUDE- if (nerr and !opts["force"]) { print("race refused: the circuit has errors");  self.last_race = { outcome: "refused" };  return nil; }
    if (nerr and !opts["force"]) { race_refused(opts, "race refused: the circuit has errors");  self.last_race = { outcome: "refused" };  return nil; }   #CLAUDE~ 0.29.0: on screen too
    var laps = math.max(int(opts["laps"] or RACE_LAPS), 1);
    var rules = opts["rules"] or c.race["rules"] or RACE_RULES_DEFAULT;   #CLAUDE+ 0.28.0: the rule set
#CLAUDE- if (!contains(RACE_RULES, rules)) { print("race refused: no rule set \"" ~ rules ~ "\"; " ~ string.join(", ", sort(keys(RACE_RULES), cmp)));  self.last_race = { outcome: "refused", reason: "rules" };  return nil; }
    if (!contains(RACE_RULES, rules)) { race_refused(opts, "race refused: no rule set \"" ~ rules ~ "\"; " ~ string.join(", ", sort(keys(RACE_RULES), cmp)));  self.last_race = { outcome: "refused", reason: "rules" };  return nil; }   #CLAUDE~ 0.29.0: on screen too
    var p0 = course_xy_now(self, c);
    var vgl = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
    var u0 = (vgl > 1.0) ? [self.v_east / vgl, self.v_north / vgl] : [math.sin(self.hdg * D2R), math.cos(self.hdg * D2R)];
    var wind = math.sqrt((self["wind_e"] or 0.0) * (self["wind_e"] or 0.0) + (self["wind_n"] or 0.0) * (self["wind_n"] or 0.0));
    var turn_g = opts["turn_g"] or RACE_TURN_G;
    var rp = race_path(self, c, { xy: p0, alt_ft: self.alt_ft }, u0, laps, wind, turn_g);
    var tick = opts["tick_s"] or RACE_TICK_S;
    var m = {
        name: "race", phase: "fly", t: 0.0, c: c, path: rp.path, k: 0, laps: laps,
        lap_t0: nil, lap_times: [], stats: [], st: nil, gate: nil, gate_s: nil,
        bank_max: 0.0, n_max: 0.0, update: update_course,
        race: rp, bank_hist: [], q: 0, s_prev: nil, p_prev: nil, h_prev: nil, t_start: nil, t_lap: nil, pens: [], log: [], g_over: 0.0, outcome: nil, reason: "",
        l1_s: RACE_L1_S, ff: 1, bank_max_deg: math.acos(1.0 / RACE_N_CAP) * R2D, n_cap: RACE_N_CAP, gamma_gain: RACE_GAMMA_GAIN, gamma_g: RACE_GAMMA_G, gamma_g_down: RACE_GAMMA_G_DOWN,
        span: race_wingspan() or 10.0, tick_s: tick,
        rules_id: rules, rules: RACE_RULES[rules], hits: 0, g_pen: 0, h_min: 999.0, t_pylon: -99.0,   #CLAUDE+ 0.28.0: the judge's state
        on_tick: race_tick, on_finish: race_finish,
        abort: func(self, m) { course_finish(self, m, "aborted"); }
    };
    var d1 = 0.0;
    for (var k = 0; k < rp.marks[0]; k += 1) d1 += rp.path[k].len;
    var nmin = 99.0;  foreach (var f; rp.gp) nmin = math.min(nmin, f.n_ok);
#CLAUDE-    print(sprintf("race phase 0: \"%s\", %d gates, %d laps, %.1f km to the start gate, then %.1f km; turns at %.1f g, tightest %.0f m radius; tick %.0f Hz",
#CLAUDE-                  c.name, size(rp.gp), laps, d1 / 1000.0, race_len(rp) / 1000.0, nmin, rp.rmin, 1.0 / tick));
    print(sprintf("race phase 0: \"%s\", %d gates, %d laps, %.1f km to the start gate, then %.1f km; turns at %.1f g, tightest %.0f m radius; tick %.0f Hz; rules %s",
                  c.name, size(rp.gp), laps, d1 / 1000.0, race_len(rp) / 1000.0, nmin, rp.rmin, 1.0 / tick, rules));   #CLAUDE~ 0.28.0: rules
    foreach (var vl; rp.vtms) print("race phase 0: " ~ vl);   #CLAUDE+ 0.26.0
    if (size(rp.vtm_bad) and !opts["force"]) {
#CLAUDE- print("race refused: a vertical manoeuvre cannot be flown: " ~ string.join("; ", rp.vtm_bad));
        race_refused(opts, "race refused: a vertical manoeuvre cannot be flown: " ~ string.join("; ", rp.vtm_bad));   #CLAUDE~ 0.29.0: on screen too
        self.last_race = { outcome: "refused", reason: "vtm" };
        return nil;
    }
    #CLAUDE+ a path that circles between two gates means the aircraft cannot turn tightly enough for the circuit at that speed
    if (size(rp.loops) and !opts["force"]) {
#CLAUDE- print(sprintf("race refused: the circuit is too tight for this aircraft: at %.0f kt it turns at %.1f g, %.0f m radius at the least, and would have to circle round between gates %s",
        race_refused(opts, sprintf("race refused: the circuit is too tight for this aircraft: at %.0f kt it turns at %.1f g, %.0f m radius at the least, and would have to circle round between gates %s",   #CLAUDE~ 0.29.0: on screen too
                      c.legs[0].speed_kt, nmin, rp.rmin, string.join(", ", rp.loops)));
        self.last_race = { outcome: "refused", reason: "too tight" };
        return nil;
    }
    m.st = course_stats_new(rp.path[0]);
    self.last_race = nil;
    self.aerobatic = 1;
    self.wa_mu = nil;  self.wa_l = nil;   #CLAUDE+ 0.26.0
    self.manoeuvre = m;
    physics_timer.restart(tick);
    #CLAUDE+ 0.29.0: on screen: the header
    m.screen = (opts["screen"] != nil) ? opts.screen : RACE_SCREEN;
    if (m.screen) {
        race_screen_gen += 1;
        race_screen_clear();
        race_say(m, sprintf("%s: %d gates, %d lap%s, rules %s", c.name, size(rp.gp), laps, (laps == 1) ? "" : "s", rules), "head");
        race_say(m, sprintf("%.1f km to the start gate", d1 / 1000.0));
    }
    #CLAUDE+ 0.29.0: the ghost to fly against, and the recording of this run
    m.ghost_on = (opts["ghost"] != nil) ? opts.ghost : RACE_GHOST;
    m.rec = [];  m.rec_t = nil;  m.ghost = nil;  m.gk = 0;  m.ghost_shown = 0;
    race_ghost_hide();
    if (m.ghost_on) {
        m.ghost = race_ghost_load(c.name, laps);
        if (m.ghost != nil) {
            print(sprintf("race: flying against the ghost of %.2f s + %.0f s = %.2f s, %s", m.ghost.time_s, m.ghost.pen_s, m.ghost.total_s, m.ghost.aircraft));
            race_say(m, sprintf("ghost to beat: %.2f s + %.0f s = %.2f s, %s", m.ghost.time_s, m.ghost.pen_s, m.ghost.total_s, m.ghost.aircraft), "head");
        }
    }
    #CLAUDE+ 0.25.2: opts.camera sets the chase camera's mode for the run, put back after; e.g. "head"
    if (opts["camera"] != nil) { m.camera_was = camera_mode;  camera_track(opts.camera); }
    return m;
};

#CLAUDE+ The length of a race path from the start gate to the finish.
var race_len = func(rp) {
    var L = 0.0;
    for (var k = rp.marks[0]; k < rp.marks[size(rp.marks) - 1]; k += 1) L += rp.path[k].len;
    return L;
};

#CLAUDE+ The pylon's radius at height h, m.
var race_pylon_r = func(h) {
    if (h > RACE_PYLON_H or h < 0.0) return -1.0;
    return RACE_PYLON_R_BASE - (RACE_PYLON_R_BASE - RACE_PYLON_R_TOP) * h / RACE_PYLON_H;
};

#CLAUDE+ Ends the run with a DNF or DQ.
var race_stop = func(self, m, outcome, reason) {
    if (self.manoeuvre != m) return;                                  #CLAUDE+ 0.28.0: once
    m.outcome = outcome;  m.reason = reason;
#CLAUDE-    print(sprintf("race: %s at %.1f s: %s", (outcome == "dq") ? "DQ" : "DNF", m.t, reason));
    #CLAUDE~ 0.28.2: the race time from the start gate, as the gate lines give it; the time since the manoeuvre began, with the join, before it
    if (m.t_start != nil) print(sprintf("race: %s at %.2f s: %s", (outcome == "dq") ? "DQ" : "DNF", m.t - m.t_start, reason));
    else print(sprintf("race: %s %.1f s into the join, before the start gate: %s", (outcome == "dq") ? "DQ" : "DNF", m.t, reason));
    race_say(m, sprintf("%s: %s", (outcome == "dq") ? "DQ" : "DNF", reason), "out");   #CLAUDE+ 0.29.0
    course_finish(self, m, outcome);
};

#CLAUDE+ 0.32.0 ########################## aerial firefighting: the scenario, the drop and its score ###########################
#CLAUDE+ A water-scooping aircraft, the CL-415 first, against a grass or forest fire. This part has no aircraft in it: it reads the scenario,
#CLAUDE+ surveys the ground, the fire and the water, works out where a load of water lands and scores it. The aircraft's side, its mass changing
#CLAUDE+ as it scoops and drops, is set_payload; the flights for the scoop and the drop come later.
#CLAUDE+ The scenario is one GPX file, drawn in gpx.studio: a closed track or route whose name starts "fire", the fire's edge, and one or more
#CLAUDE+ whose names start "water", the water bodies the aircraft may scoop from. Tags in the fire's name set the fire: veg=O1a the vegetation (or
#CLAUDE+ C2, C2s, C3, C3s: FF_VEG; fire_fuel= or fuel= also read), hfi=1500 the head fire intensity, kW/m, ros=10 the head's rate of spread, m/min,
#CLAUDE+ canopy=12 the trees' height, m. "fire veg=C2 hfi=900 ros=4 canopy=14".
#CLAUDE+ The fire is described at its edge, not over its area: the edge is where it burns and where water stops it. Each point of the edge gets
#CLAUDE+ its own intensity from where it faces: the head, facing the way the fire spreads, burns at hfi; the flanks at a fraction from the
#CLAUDE+ length-to-breadth ratio; the heel, the back, at less. The fire spreads with the wind and up the slope, so the head is the downwind and
#CLAUDE+ upslope edge, found from FlightGear's wind and the ground, not from the order of the points.
#CLAUDE+ ff_load(path, opts) reads it; ff_survey(sc) surveys it; ff_drop(sc, release, opts) lays a load of water on the ground; ff_score(sc,
#CLAUDE+ drop) scores it against the edge; ff_drop_test(name, opts) aims a drop along a flank, drops it and scores it; ff_drop_now(name, opts)
#CLAUDE+ drops the fSim aircraft's water from where it is now.
#CLAUDE+ Sources: Natural Resources Canada, airtanker drop guide (Fo123-2-35-2023): the depth of water each fuel and intensity needs, the CL-415's
#CLAUDE+ effective drop sizes in each, the share of water lost to the flames, the intensity classes, the drop speeds and heights and the drops an
#CLAUDE+ hour against the distance to water; De Havilland's DHC-515 and the CL-415 specifications and the US scooper user guide: the scoop at 70 kt
#CLAUDE+ over about 410 m in 12 s, 1,340 m from 15 m height to 15 m, 1.8 m depth, waves to 2 m, 15 to 20 s on the water.
var FF_SCENARIOS = {};
var FF_TANK_L          = 6137.0;  # L     the CL-415's tank, when the profile gives none
var FF_DOORS           = 4;       #       its doors, two tanks of two
#CLAUDE+ The fuels, from NRCan's tables for the CL-415: the depth of water needed, mm on the surface fuel, against the head fire intensity, kW/m,
#CLAUDE+ to bring the fire down to intensity class 1; linear between the rows, held beyond them. canopy_mm, the water a tree canopy holds back
#CLAUDE+ from each drop, 0.5 to 1 mm in the guide: 0.75 for a full canopy and 0.5 for a sparse one are estimates in that range. resid_s, how long
#CLAUDE+ the flame front burns at a point, which with the rate of spread gives the flame zone's width: estimates, a few seconds in grass and longer in forest.
#CLAUDE+ 0.32.1: the depth of water here is the water coverage, mm, a litre per square metre; canopy_mm the canopy interception, the coverage the
#CLAUDE+ crowns catch; canopy_m the trees' height, the default for the canopy= tag: estimates for stands of each type, to be set where known.
#CLAUDE- var FF_FUELS = {
var FF_VEG = {   #CLAUDE~ 0.32.1: FF_FUELS renamed, the vegetation that burns, not the aircraft's fuel
    O1a: { name: "O-1a matted grass",               canopy_mm: 0.0,  canopy_m: 0.0,  resid_s: 10.0, grass: 1,
           need: [[10.0, 0.25], [100.0, 0.25], [500.0, 0.5], [1000.0, 0.75], [2100.0, 1.5], [3200.0, 1.5], [4200.0, 2.0]] },
    C2:  { name: "C-2 boreal spruce, full canopy",  canopy_mm: 0.75, canopy_m: 12.0, resid_s: 40.0, grass: 0,
           need: [[10.0, 0.25], [300.0, 0.5], [900.0, 0.5], [1300.0, 0.75], [3200.0, 1.5], [7700.0, 2.5], [12000.0, 4.0]] },
    C2s: { name: "C-2 boreal spruce, sparse canopy", canopy_mm: 0.5, canopy_m: 10.0, resid_s: 40.0, grass: 0,
           need: [[10.0, 0.25], [300.0, 0.5], [900.0, 0.5], [1300.0, 0.75], [3200.0, 1.5], [7700.0, 2.5]] },
    C3:  { name: "C-3 mature pine, full canopy",    canopy_mm: 0.75, canopy_m: 18.0, resid_s: 40.0, grass: 0,
           need: [[10.0, 0.25], [200.0, 0.25], [1200.0, 0.75], [2900.0, 1.0], [4300.0, 1.5]] },
    C3s: { name: "C-3 mature pine, sparse canopy",  canopy_mm: 0.5,  canopy_m: 15.0, resid_s: 40.0, grass: 0,
           need: [[10.0, 0.25], [200.0, 0.25], [1200.0, 0.75], [2900.0, 1.0], [4300.0, 1.5], [7700.0, 2.5]] },
};
var FF_PERIM_STEP_M    = 5.0;     # m     the edge is scored at points this far apart
var FF_GROUND_CELL_M   = 10.0;    # m     the ground is asked of geodinfo on a grid this fine, and kept
#CLAUDE- var FF_SLOPE_KMH       = 10.0;    # km/h  the slope's push on the spread, per unit of (FBP slope factor - 1), added to the wind: an estimate
var FF_D_MIN_M         = 0.5;     # m     the least width of the flame zone across the edge
#CLAUDE+ The drop. The water leaves each door as a tank empties through an orifice, the flow falling as the head of water falls: the volume left
#CLAUDE+ V0 (1 - t / T)^2, T the door's drain time, FF_DOOR_DRAIN_S for a full compartment and less, as the square root of the volume, for less.
#CLAUDE+ Every FF_PARCEL_DT a parcel of water leaves the aircraft at its velocity and breaks up into drops of FF_CLASSES' fall speeds. Each class
#CLAUDE+ slows in the air with the time constant of its fall speed, vt / g, so it keeps its forward speed for a moment and then falls straight,
#CLAUDE+ the "safe drop height" of the guides being the height by which it falls vertically; and it drifts with the wind all the way down. Where
#CLAUDE+ it meets the ground it is spread as a round Gaussian: FF_SIGMA0_M from the breakup, FF_SPREAD_MPS from the cloud's spreading, slowed as the
#CLAUDE+ drops are, FF_DIFF_MPS times the fall time, the cloud's own slow spreading, and the turbulence's speed times the fall time. The fall speeds and the spreads are fitted to NRCan's CL-415 sizes in grass
#CLAUDE+ (O-1a): 130 by 60 m at 0.25 mm, 120 by 50 at 0.5, 100 by 40 at 0.75, 70 by 30 at 1.5, from drops at 100 to 150 ft and 105 to 115 kt.
var FF_DOOR_DRAIN_S    = 1.9;     # s     a full compartment empties through its door in this: fitted
var FF_PARCEL_DT       = 0.1;     # s
var FF_CLASSES = [[2.5, 0.10], [4.5, 0.20], [6.5, 0.30], [8.5, 0.25], [11.0, 0.15]];   # [fall speed m/s, share of the water]: fitted
var FF_SIGMA0_M        = 9.0;     # m     fitted
var FF_SPREAD_MPS      = 4.0;     # m/s   fitted
var FF_DIFF_MPS        = 1.5;     # m/s   the cloud's own slow spreading, still air, times the fall time: so a higher drop lands wider: fitted
var FF_TURB_INT        = 0.2;     #       turbulence near the ground over rough country, sigma / wind speed: the turbulence used is this or fSim's, the more
var FF_CELL_M          = 3.0;     # m     the drop's ground grid
var FF_TRAIL_S         = 0.5;     # s     a trail drop's interval between doors, when not given
var FF_OFFSETS = [-10.0, -5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 40.0];   # m   the aim offsets outward of the edge ff_drop_test tries for "best" (0.32.2)
#CLAUDE+ The fire's plume: hot air rising over the flame front. Over a line fire its speed scales as (g I / (rho cp T))^(1/3), I the intensity:
#CLAUDE+ 3 m/s at 1,000 kW/m, 6.5 m/s at 10,000. It leans downwind, by the wind over its speed at FF_PLUME_REF_M up, and in a wind it lies over,
#CLAUDE+ filling only a layer near the ground. Drops falling through it fall slower by its speed; those it holds up, where it stands up, are
#CLAUDE+ carried off and lost; and its turbulence, FF_PLUME_TURB of its speed, spreads them more.
#CLAUDE+ The water that lands in the flame front loses a share to the heat as well, NRCan's: none at 10 kW/m rising to all of it at 10,000.
var FF_PLUME_REF_M     = 20.0;    # m
var FF_PLUME_TURB      = 0.5;     #       an estimate
var FF_PLUME_REACH_M   = 15.0;    # m     the plume's half-width beyond the flame front
var FF_LOST_MPS        = 1.0;     # m/s   drops falling slower than this through the plume, a minute or more in its heat and turbulence, are carried off
#CLAUDE+ Practice for the drop, the judge's: NRCan, the CL-415 at 105 to 115 kt, 100 to 150 ft above the ground; the US Forest Service, drop downhill
#CLAUDE+ and away from the sun, and into the wind for the best accuracy.
#CLAUDE+ Water on the unburnt fuel beyond the edge is useful as far as the fire will spread while it lasts, FF_WATER_LIFE_S at the local rate of
#CLAUDE+ spread, and at least a flame length; nearer the edge than the flame zone's width inside it, useful too; further in, on burnt ground.
var FF_WATER_LIFE_S    = 900.0;   # s     how long water on the fuel keeps it from burning: an estimate, minutes on a hot afternoon
var FF_DROP_MIN_FT     = 100.0;   # ft
var FF_DROP_MAX_FT     = 150.0;   # ft
var FF_DROP_KT         = [105.0, 115.0];
var FF_UPHILL_DEG      = 3.0;     # deg   a drop run rising more than this is flagged
var FF_TAILWIND_KMH    = 10.0;    # km/h  a tailwind more than this is flagged
#CLAUDE+ The scoop, from the published CL-415 figures: 70 kt, 15 to 20 s on the water, 1,340 m from 15 m up to 15 m up again with 410 m of it
#CLAUDE+ scooping, so about 465 m each side in the air below 15 m; then the climb, at the gradient fSim's own model gives at the full weight.
var FF_SCOOP_KT        = 70.0;    # kt    indicated
#CLAUDE- var FF_ON_WATER_S      = 17.0;    # s
var FF_ON_WATER_S      = 21.0;    # s     #CLAUDE~ 0.32.1: the TSB's CL-415 report A13A0075, normal scoops: probes up 11 s after touchdown, lift-off 10 s later
var FF_AIR_SEG_M       = 465.0;   # m     each side of the water run, in the air below 15 m
var FF_AIR_SEG_H_M     = 15.0;    # m
var FF_DEPART_M        = 3000.0;  # m     the climb-out checked this far
var FF_DEPART_CLEAR_M  = 15.0;    # m     the least clearance over the ground on the climb-out
var FF_SCOOP_FLAPS     = 0.6;     #       flap, a fraction of full, for the climb gradient: an estimate of the scooping setting
var FF_RUN_STEP_M      = 25.0;    # m     scoop runs looked for on lines this far apart
var FF_WAVE_MAX_M      = 2.0;     # m     the DHC-515's published wave limit; the CL-415's taken as the same
#CLAUDE+ NRCan's drops an hour for the CL-415 against the distance from the fire to the water, NM
var FF_DROPS_HR = [[0.0, 20.0], [5.0, 12.0], [10.0, 9.0], [15.0, 7.0], [20.0, 6.0]];
var FF_SURVEY_WAIT_S   = 60.0;    # s     ff_survey_wait tries this long for the scenery to come in
var FF_SURVEY_RETRY_S  = 2.0;     # s

var ff_lc = func(s) {
    var o = "";
    for (var i = 0; i < size(s); i += 1) { var c = s[i];  o ~= chr((c >= 65 and c <= 90) ? c + 32 : c); }
    return o;
};
var ff_table = func(tb, x) {
    var n = size(tb);
    if (x <= tb[0][0]) return tb[0][1];
    for (var i = 1; i < n; i += 1) if (x <= tb[i][0]) return tb[i - 1][1] + (tb[i][1] - tb[i - 1][1]) * (x - tb[i - 1][0]) / (tb[i][0] - tb[i - 1][0]);
    return tb[n - 1][1];
};
var ff_path = func(path) {
    if (size(path) and path[0] != `/` and !(size(path) > 1 and path[1] == `:`)) {
        var s = -1;
        for (var i = 0; i < size(FSIM_FILE); i += 1) if (FSIM_FILE[i] == `/` or FSIM_FILE[i] == `\\`) s = i;
        return substr(FSIM_FILE, 0, s + 1) ~ path;
    }
    return path;
};

#CLAUDE+ The scenario's own flat frame, east and north metres from (lat0, lon0), with the length of a degree at that latitude
var ff_frame = func(sc, lat0, lon0) {
    sc.lat0 = lat0;  sc.lon0 = lon0;
    var p = lat0 * D2R;
    sc.mlat = 111132.954 - 559.822 * math.cos(2.0 * p) + 1.175 * math.cos(4.0 * p);
    sc.mlon = 111412.84 * math.cos(p) - 93.5 * math.cos(3.0 * p);
};
var ff_xy = func(sc, lat, lon) { return [(lon - sc.lon0) * sc.mlon, (lat - sc.lat0) * sc.mlat]; };
var ff_ll = func(sc, e, n) { return { lat: sc.lat0 + n / sc.mlat, lon: sc.lon0 + e / sc.mlon }; };

#CLAUDE+ Polygons, [[e, n], ...], not closed: the signed area, positive anticlockwise; inside; the distance to the edge, negative inside
var ff_area = func(xy) {
    var a = 0.0;  var n = size(xy);
    for (var i = 0; i < n; i += 1) { var p = xy[i];  var q = xy[math.mod(i + 1, n)];  a += p[0] * q[1] - q[0] * p[1]; }
    return 0.5 * a;
};
var ff_inside = func(xy, e, n) {
    var c = 0;  var m = size(xy);
    for (var i = 0; i < m; i += 1) {
        var a = xy[i];  var b = xy[math.mod(i + 1, m)];
        if ((a[1] > n) != (b[1] > n) and e < a[0] + (b[0] - a[0]) * (n - a[1]) / (b[1] - a[1])) c = !c;
    }
    return c;
};
var ff_sdist = func(xy, e, n) {
    var dmin = 1e12;  var m = size(xy);
    for (var i = 0; i < m; i += 1) {
        var a = xy[i];  var b = xy[math.mod(i + 1, m)];
        var dx = b[0] - a[0];  var dy = b[1] - a[1];  var L2 = dx * dx + dy * dy;
        var t = (L2 > 0.0) ? math.clamp(((e - a[0]) * dx + (n - a[1]) * dy) / L2, 0.0, 1.0) : 0.0;
        var ex = a[0] + t * dx - e;  var ey = a[1] + t * dy - n;
        var d = math.sqrt(ex * ex + ey * ey);
        if (d < dmin) dmin = d;
    }
    return ff_inside(xy, e, n) ? -dmin : dmin;
};
var ff_perimeter = func(xy) {
    var L = 0.0;  var m = size(xy);
    for (var i = 0; i < m; i += 1) { var a = xy[i];  var b = xy[math.mod(i + 1, m)];  L += math.sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1])); }
    return L;
};
#CLAUDE+ The stretches of the line p + t u, u a unit vector, inside the polygon: [[t0, t1], ...] in order
var ff_chords = func(xy, p, u) {
    var ts = [];  var m = size(xy);
    for (var i = 0; i < m; i += 1) {
        var a = xy[i];  var b = xy[math.mod(i + 1, m)];
        var ex = b[0] - a[0];  var ey = b[1] - a[1];
        var den = u[0] * ey - u[1] * ex;
        if (math.abs(den) < 1e-9) continue;
        var wx = a[0] - p[0];  var wy = a[1] - p[1];
        var t = (wx * ey - wy * ex) / den;
        var s = (wx * u[1] - wy * u[0]) / den;
        if (s >= 0.0 and s < 1.0) append(ts, t);
    }
    ts = sort(ts, func(a, b) { return (a < b) ? -1 : ((a > b) ? 1 : 0); });
    var out = [];
    for (var i = 0; i + 1 < size(ts); i += 2) append(out, [ts[i], ts[i + 1]]);
    return out;
};

#CLAUDE+ The ground, m, at (e, n) of the scenario's frame: geodinfo on a grid of FF_GROUND_CELL_M, each point asked once and kept, bilinear
#CLAUDE+ between them; nil where the scenery is not loaded. ff_gsample keeps [height, solid] per grid point; a point not answered is asked again.
var ff_gsample = func(sc, i, j, cz = nil) {
    if (cz == nil) cz = FF_GROUND_CELL_M;
    var k = i ~ ":" ~ j ~ ":" ~ cz;
    var c = sc.gcache[k];
    if (c != nil) return c;
    var ll = ff_ll(sc, i * cz, j * cz);
    sc.gcalls += 1;
    var gi = call(func { return geodinfo(ll.lat, ll.lon); }, [], nil, nil, var err = []);
    if (size(err) or gi == nil or gi[0] == nil) return nil;
    var solid = 1;
    if (gi[1] != nil and gi[1]["solid"] != nil) solid = gi[1].solid ? 1 : 0;
    c = [gi[0], solid];
    sc.gcache[k] = c;
    return c;
};
#CLAUDE+ cz, a coarser grid, FF_COARSE_CELL_M, for the scoop runs' approach and climb-out, which reach kilometres out in every direction
var FF_COARSE_CELL_M = 40.0;   # m
var ff_ground_at = func(sc, e, n, cz = nil) {
    if (cz == nil) cz = FF_GROUND_CELL_M;
    var fi = e / cz;  var fj = n / cz;
    var i = math.floor(fi);  var j = math.floor(fj);
    var a = ff_gsample(sc, i, j, cz);  var b = ff_gsample(sc, i + 1, j, cz);  var c = ff_gsample(sc, i, j + 1, cz);  var d = ff_gsample(sc, i + 1, j + 1, cz);
    if (a == nil or b == nil or c == nil or d == nil) {
        foreach (var q; [a, b, c, d]) if (q != nil) return q[0];
        return nil;
    }
    var x = fi - i;  var y = fj - j;
    return (a[0] * (1.0 - x) + b[0] * x) * (1.0 - y) + (c[0] * (1.0 - x) + d[0] * x) * y;
};
var ff_water_at = func(sc, e, n) {   # 1 water, 0 land, nil not loaded: the nearest grid point's material
    var q = ff_gsample(sc, math.floor(e / FF_GROUND_CELL_M + 0.5), math.floor(n / FF_GROUND_CELL_M + 0.5));
    return (q == nil) ? nil : (q[1] ? 0 : 1);
};

#CLAUDE+ The GPX file's tracks and routes, each { kind, name, pts: [[lat, lon], ...] }; nil if it cannot be read
var ff_read_shapes = func(path) {
    var shapes = [];  var cur = nil;  var text = "";  var stack = [];
    var on_start = func(name, attrs) {
        append(stack, name);  text = "";
        if (name == "trk" or name == "rte") cur = { kind: name, name: "", pts: [] };
        elsif ((name == "trkpt" or name == "rtept") and cur != nil) {
            var la = num(attrs["lat"] or "");  var lo = num(attrs["lon"] or "");
            if (la != nil and lo != nil) append(cur.pts, [la, lo]);
        }
    };
    var on_data = func(t) { text ~= t; };
    var on_end = func(name) {
        var parent = (size(stack) >= 2) ? stack[size(stack) - 2] : "";
        if (cur != nil and name == "name" and (parent == "trk" or parent == "rte")) cur.name = fsim_trim(text);
        elsif (cur != nil and (name == "trk" or name == "rte")) { append(shapes, cur);  cur = nil; }
        if (size(stack)) pop(stack);
        text = "";
    };
    if (io.stat(path) == nil) { print("fire: no file " ~ path);  return nil; }
    var err = [];
    call(parsexml, [path, on_start, on_end, on_data, nil], nil, nil, err);
    if (size(err)) { print("fire: cannot read " ~ path ~ ": " ~ err[0]);  return nil; }
    return shapes;
};

#CLAUDE+ A closed shape from the file: the closing point dropped, anticlockwise in the frame
var ff_polygon = func(sc, pts) {
    var ll = [];
    foreach (var p; pts) if (!size(ll) or math.abs(p[0] - ll[size(ll) - 1][0]) + math.abs(p[1] - ll[size(ll) - 1][1]) > 1e-7) append(ll, p);
    if (size(ll) > 2 and math.abs(ll[0][0] - ll[size(ll) - 1][0]) + math.abs(ll[0][1] - ll[size(ll) - 1][1]) < 1e-6) pop(ll);
    var xy = [];  foreach (var p; ll) append(xy, ff_xy(sc, p[0], p[1]));
    if (size(xy) >= 3 and ff_area(xy) < 0.0) {
        var r1 = [];  var r2 = [];
        for (var i = size(xy) - 1; i >= 0; i -= 1) { append(r1, xy[i]);  append(r2, ll[i]); }
        xy = r1;  ll = r2;
    }
    return { ll: ll, xy: xy };
};

#CLAUDE+ ff_load(path, opts): the scenario from the GPX file, path from fSim.nas's folder as for courses; opts: name, and fuel, hfi, ros where the
#CLAUDE+ fire's name has no tag for them. Kept in FF_SCENARIOS[name], the name opts.name or the file's name.
var ff_load = func(path, opts = nil) {
    opts = opts or {};
    var shapes = ff_read_shapes(ff_path(path));
    if (shapes == nil) return nil;
    var fire = nil;  var waters = [];
    foreach (var s; shapes) {
        var nt = course_name_tags(s.name);
        var w = split(" ", nt.name);
        var w0 = size(w) ? ff_lc(w[0]) : "";
        if (w0 == "fire" and fire == nil) fire = { name: nt.name, tags: nt.tags, pts: s.pts };
        elsif (w0 == "water" or w0 == "lake" or w0 == "river") append(waters, { name: nt.name, tags: nt.tags, pts: s.pts });
    }
    if (fire == nil) { print("fire: " ~ path ~ " has no track or route named \"fire ...\"");  return nil; }
    var la = 0.0;  var lo = 0.0;
    foreach (var p; fire.pts) { la += p[0];  lo += p[1]; }
    var nm = opts["name"];
    if (nm == nil) {
        var s0 = -1;  for (var i = 0; i < size(path); i += 1) if (path[i] == `/`) s0 = i;
        nm = substr(path, s0 + 1);
        if (size(nm) > 4 and substr(nm, size(nm) - 4) == ".gpx") nm = substr(nm, 0, size(nm) - 4);
    }
    var sc = { name: nm, path: path, gcache: {}, gcalls: 0, survey: nil, perim: nil };
    ff_frame(sc, la / size(fire.pts), lo / size(fire.pts));
    var fp = ff_polygon(sc, fire.pts);
    if (size(fp.xy) < 3) { print("fire: the fire's edge needs 3 points or more");  return nil; }
#CLAUDE-    var fuel = fire.tags["fuel"] or opts["fuel"] or "O1a";
#CLAUDE-    if (FF_FUELS[fuel] == nil) { print("fire: fuel " ~ fuel ~ " unknown; known: " ~ string.join(", ", sort(keys(FF_FUELS), cmp)) ~ "; O1a used");  fuel = "O1a"; }
    #CLAUDE~ 0.32.1: veg=, the vegetation; fire_fuel= and fuel= still read. canopy= the trees' height, m, or the vegetation's default
    var veg = fire.tags["veg"] or fire.tags["fire_fuel"] or fire.tags["fuel"] or opts["veg"] or opts["fuel"] or "O1a";
    if (FF_VEG[veg] == nil) { print("fire: vegetation " ~ veg ~ " unknown; known: " ~ string.join(", ", sort(keys(FF_VEG), cmp)) ~ "; O1a used");  veg = "O1a"; }
    var cnp = num(fire.tags["canopy"] or "");
    if (cnp == nil) cnp = opts["canopy"];
    if (cnp == nil) cnp = FF_VEG[veg].canopy_m;
    var hfi = num(fire.tags["hfi"] or "") or opts["hfi"] or 1000.0;
    var ros = num(fire.tags["ros"] or "") or opts["ros"] or 10.0;
    sc.fire = { name: fire.name, ll: fp.ll, xy: fp.xy, veg: veg, canopy_m: cnp, hfi: hfi, ros: ros, area_m2: ff_area(fp.xy), perimeter_m: ff_perimeter(fp.xy) };   #CLAUDE~ 0.32.1: veg, canopy_m
    sc.waters = [];
    foreach (var w; waters) {
        var wp = ff_polygon(sc, w.pts);
        if (size(wp.xy) >= 3) append(sc.waters, { name: w.name, ll: wp.ll, xy: wp.xy, area_m2: ff_area(wp.xy) });
    }
    FF_SCENARIOS[nm] = sc;
    print(sprintf("fire: scenario \"%s\" loaded: the fire %.0f ha, %.0f m round, %s%s, head fire %.0f kW/m spreading %.0f m/min; %d water bod%s",   #CLAUDE~ 0.32.1
                  nm, sc.fire.area_m2 / 10000.0, sc.fire.perimeter_m, FF_VEG[veg].name, (cnp > 0.0) ? sprintf(", trees %.0f m", cnp) : "", hfi, ros, size(sc.waters), (size(sc.waters) == 1) ? "y" : "ies"));
    return sc;
};
var ff_scenario = func(s) { return (typeof(s) == "hash") ? s : FF_SCENARIOS[s]; };

#CLAUDE+ The fire at its edge. The ground's slope from a plane fitted to geodinfo's heights over the fire; the wind at 10 m, as the Canadian
#CLAUDE+ Fire Behaviour Prediction (FBP) System takes it; the spread's direction, the wind's plus the slope's push up the hill, the FBP slope
#CLAUDE+ factor exp(3.533 (slope % / 100)^1.2) turned into a wind, the FBP's slope-equivalent wind (0.32.2); the length-to-breadth ratio from the FBP's equations on that
#CLAUDE+ net wind (grass 1.1 W^0.464, other fuels 1 + 8.729 (1 - exp(-0.030 W))^2.155); the flank's share of the head's spread, as the FBP's
#CLAUDE+ (head + back) / (2 LB), and the back's, exp(-0.1008 W), a reading of the FBP's back-fire wind function. Each point of the edge, every
#CLAUDE+ FF_PERIM_STEP_M, then has: c, the cosine between its outward normal and the spread; its class, head (c > 0.71), heel (c < -0.71), or the
#CLAUDE+ left or right flank, seen from the heel looking at the head; its intensity, the head's times 1 at the head, the flank share at c = 0, the
#CLAUDE+ back share at the heel, square in c between; the depth of water it needs (FF_VEG); the flame length, Byram's 0.0775 I^0.46 m; the flame
#CLAUDE+ front's depth, its rate of spread times the fuel's resid_s; and the share of water the flames take, NRCan's linear 10 to 10,000 kW/m.
#CLAUDE+ Returns 0 if the ground was not loaded over the fire, so it can be tried again.
var ff_fire_analyse = func(sc) {
    var f = sc.fire;  var xy = f.xy;
    var e0 = 1e12;  var e1 = -1e12;  var n0 = 1e12;  var n1 = -1e12;
    foreach (var p; xy) { e0 = math.min(e0, p[0]);  e1 = math.max(e1, p[0]);  n0 = math.min(n0, p[1]);  n1 = math.max(n1, p[1]); }
    var S = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];  var R = [0.0, 0.0, 0.0];  var cnt = 0;  var miss = 0;  var zs = 0.0;
    var N = 12;
    for (var i = 0; i <= N; i += 1) for (var j = 0; j <= N; j += 1) {
        var e = e0 + (e1 - e0) * i / N;  var n = n0 + (n1 - n0) * j / N;
        if (!ff_inside(xy, e, n)) continue;
        var z = ff_ground_at(sc, e, n);
        if (z == nil) { miss += 1;  continue; }
        var v = [e, n, 1.0];
        for (var a = 0; a < 3; a += 1) { R[a] += v[a] * z;  for (var b = 0; b < 3; b += 1) S[a * 3 + b] += v[a] * v[b]; }
        cnt += 1;  zs += z;
    }
    foreach (var p; xy) {   # and the corners
        var z = ff_ground_at(sc, p[0], p[1]);
        if (z == nil) { miss += 1;  continue; }
        var v = [p[0], p[1], 1.0];
        for (var a = 0; a < 3; a += 1) { R[a] += v[a] * z;  for (var b = 0; b < 3; b += 1) S[a * 3 + b] += v[a] * v[b]; }
        cnt += 1;  zs += z;
    }
    if (cnt < 4 or miss > 0) return 0;
    var pl = ff_solve3(S, R);
    var gx = pl[0];  var gy = pl[1];  var gl = math.sqrt(gx * gx + gy * gy);
    var slope = math.atan(gl) * R2D;
    var up = (gl > 1e-6) ? [gx / gl, gy / gl] : [0.0, 0.0];
    var zm = zs / cnt;
    var wv = wind_at_height(33.0, (zm + 10.0) / 0.3048);
    var ws = math.sqrt(wv.e * wv.e + wv.n * wv.n) * 3.6;
    var wu = (ws > 0.01) ? [wv.e * 3.6 / ws, wv.n * 3.6 / ws] : [0.0, 0.0];
    var gs = 100.0 * math.tan(slope * D2R);
#CLAUDE-    var sf = math.exp(3.533 * math.pow(math.min(gs, 60.0) / 100.0, 1.2));
#CLAUDE-    var dv = [ws * wu[0] + FF_SLOPE_KMH * (sf - 1.0) * up[0], ws * wu[1] + FF_SLOPE_KMH * (sf - 1.0) * up[1]];
    #CLAUDE~ 0.32.2: the FBP's slope-equivalent wind. The slope factor multiplies the spread; the FBP finds the wind that would raise the Initial
    #CLAUDE~ Spread Index as much, whose wind function is exp(0.05039 W), and adds it up the slope to the real wind. Taking the spread index in
    #CLAUDE~ step with the spread rate, the wind is ln(SF) / 0.05039 km/h; the FBP caps the slope factor at 10, from 70 % slope
    var sf = (gs >= 70.0) ? 10.0 : math.exp(3.533 * math.pow(gs / 100.0, 1.2));
    var wse = math.ln(sf) / 0.05039;
    var dv = [ws * wu[0] + wse * up[0], ws * wu[1] + wse * up[1]];
    var wsv = math.sqrt(dv[0] * dv[0] + dv[1] * dv[1]);
    var d = (wsv > 0.1) ? [dv[0] / wsv, dv[1] / wsv] : [0.0, 1.0];
    var fu = FF_VEG[f.veg];   #CLAUDE~ 0.32.1
    var lb = fu.grass ? ((wsv < 1.0) ? 1.0 : 1.1 * math.pow(wsv, 0.464)) : 1.0 + 8.729 * math.pow(1.0 - math.exp(-0.030 * wsv), 2.155);
    lb = math.max(lb, 1.0);
    var bf = math.exp(-0.1008 * wsv);
    var ffr = math.min((1.0 + bf) / (2.0 * lb), 1.0);
    #CLAUDE+ the points of the edge
    var P = [];  var lens = { head: 0.0, left: 0.0, right: 0.0, heel: 0.0 };
    var m = size(xy);
    var hp = nil;  var hpj = -1e12;
    for (var i = 0; i < m; i += 1) {
        var a = xy[i];  var b = xy[math.mod(i + 1, m)];
        var dx = b[0] - a[0];  var dy = b[1] - a[1];  var L = math.sqrt(dx * dx + dy * dy);
        if (L < 0.01) continue;
        var nx = dy / L;  var ny = -dx / L;          # outward, the polygon being anticlockwise
        var k = math.max(1, int(L / FF_PERIM_STEP_M + 0.5));
        for (var s = 0; s < k; s += 1) {
            var t = (s + 0.5) / k;
            var pe = a[0] + dx * t;  var pn = a[1] + dy * t;
            var c = nx * d[0] + ny * d[1];
            var fr = (c >= 0.0) ? ffr + (1.0 - ffr) * c * c : ffr + (bf - ffr) * c * c;
            var I = f.hfi * fr;
            var cls = (c >= 0.7071) ? "head" : ((c <= -0.7071) ? "heel" : ((d[0] * ny - d[1] * nx > 0.0) ? "left" : "right"));
            var need = ff_table(fu.need, I);
            var Lf = 0.0775 * math.pow(math.max(I, 1.0), 0.46);
            var Df = math.max(FF_D_MIN_M, f.ros / 60.0 * fu.resid_s * fr);
            var loss = math.clamp((I - 10.0) / (10000.0 - 10.0), 0.0, 1.0);
            var Wo = math.max(Lf, f.ros * fr * FF_WATER_LIFE_S / 60.0);
            append(P, { e: pe, n: pn, ne: nx, nn: ny, c: c, cls: cls, I: I, need: need, Lf: Lf, Df: Df, Wo: Wo, loss: loss, len: L / k, held: 0 });
            lens[cls] += L / k;
            var pj = pe * d[0] + pn * d[1];
            if (pj > hpj) { hpj = pj;  hp = [pe, pn]; }
        }
    }
    sc.perim = P;
    sc.fire_info = { wse_kmh: wse, slope_deg: slope, up_deg: math.mod(math.atan2(up[0], up[1]) * R2D + 360.0, 360.0), up: up, ground_m: zm,
                     wind_kmh: ws, wind_from_deg: math.mod(math.atan2(-wv.e, -wv.n) * R2D + 360.0, 360.0), wind: [wv.e, wv.n],
                     spread: d, spread_deg: math.mod(math.atan2(d[0], d[1]) * R2D + 360.0, 360.0), wsv_kmh: wsv, lb: lb, flank_frac: ffr, back_frac: bf,
                     lens: lens, head: hp };
    return 1;
};
#CLAUDE+ 3 by 3 linear solve, row-major S, by Cramer's rule
var ff_solve3 = func(S, R) {
    var det = func(m) { return m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]); };
    var D = det(S);
    if (math.abs(D) < 1e-12) return [0.0, 0.0, R[2] / math.max(S[8], 1.0)];
    var out = [];
    for (var c = 0; c < 3; c += 1) {
        var M = [];  foreach (var x; S) append(M, x);
        for (var r = 0; r < 3; r += 1) M[r * 3 + c] = R[r];
        append(out, det(M) / D);
    }
    return out;
};

#CLAUDE+ The climb gradient at the full weight after a scoop, from fSim's own model: full thrust at the lake's height, 1.25 x the stall speed with
#CLAUDE+ FF_SCOOP_FLAPS of flap, the drag of that flap; and that full weight, the base mass plus the tank or as much as the maximum weight allows
var ff_full_mass = func {
    var pp = perf_profile;
    var base = (MASS.base_kg != nil) ? MASS.base_kg : pp.mass_kg;
    var tank = pp["tank_l"] or FF_TANK_L;
    var mx = pp["max_mass_kg"] or (base + tank);
    return { base: base, water: math.max(0.0, math.min(tank, mx - base)), full: math.min(base + tank, mx) };
};
#CLAUDE-var ff_climb_gradient = func(level_m) {
var ff_climb_gradient = func(level_m, mass_kg = nil) {   #CLAUDE~ 0.32.3: mass_kg, the drop run's climb away empty; full by default
    var pp = perf_profile;
    var fm = ff_full_mass();
    if (mass_kg != nil) fm.full = mass_kg;   #CLAUDE+ 0.32.3
    var W = fm.full * g;
    var rho = air_density(level_m);
    var probe = { alt_ft: level_m / 0.3048, perf: pp, flaps: FF_SCOOP_FLAPS };
    var clm = cl_mult_now(probe);
    var vs = math.sqrt(2.0 * W / (rho * pp.wing_area_m2 * CL_MAX * clm));
    var v = 1.25 * vs;
    var qS = 0.5 * rho * v * v * pp.wing_area_m2;
    var CL = W / qS;
    var cd0 = C_D0 * (1.0 + FF_SCOOP_FLAPS * (flap_cd0_mult(probe) - 1.0));
    var D = qS * (cd0 + K_IND * CL * CL);
    var T = thrust_at(probe, v, rho);
    return { grad: (T - D) / W, v: v, mass: fm.full };
};

#CLAUDE+ A water body: its level and how much of it geodinfo calls water; then every scoop run across it, on lines FF_RUN_STEP_M apart every 5 deg,
#CLAUDE+ each the longest stretch inside the shape on its line, each flown both ways. A run is usable when: the stretch holds the time on the
#CLAUDE+ water at the scoop's ground speed, 70 kt indicated made true at the lake's height, less the headwind; the water is water all along it;
#CLAUDE+ the ground before and after it stays under the 15 m line of the descent and the lift-off, FF_AIR_SEG_M each side; the climb-out at
#CLAUDE+ ff_climb_gradient clears the ground by FF_DEPART_CLEAR_M for FF_DEPART_M; and the waves are within FF_WAVE_MAX_M: the significant wave
#CLAUDE+ height of a fetch-limited sea, 0.0016 U sqrt(F / g) (JONSWAP), at most the fully developed 0.21 U^2 / g, U the wind at 10 m and F the
#CLAUDE+ fetch, the stretch of water upwind of the run's middle. Of the usable runs the one most into the wind is chosen, then the longest.
#CLAUDE+ The ground round scoop run c, on the coarse grid: under the 15 m line of the descent before it and the lift-off after it, from the first
#CLAUDE+ 25 m off the water run; under the climb-out at grad for FF_DEPART_M after that. Sets c.clear_app, clear_dep, clear_climb, usable.
#CLAUDE+ 0.32.1: the run placed three ways along its stretch of water, as a crew would choose: touching down at the near shore, in the middle, or
#CLAUDE+ lifting off at the far shore; the usable placement with the most clearance kept. Centred only, the 21 s run on a 1.6 km lake met a
#CLAUDE+ ridge beyond its near shore that touching down later clears.
var ff_run_check = func(sc, lv, grad, c) {
    var best = nil;
    var L = c.len;  var du = c.du;
    var offs = [0.5 * (L - c.need)];
    if (L > c.need + 1.0) { append(offs, 0.0);  append(offs, L - c.need); }
    foreach (var o; offs) {
        var s0 = [c.ca_[0] + du[0] * o, c.ca_[1] + du[1] * o];
        var s1 = [s0[0] + du[0] * c.need, s0[1] + du[1] * c.need];
        var r = ff_run_place(sc, lv, grad, c, s0, s1);
        var m = math.min(math.min(r.ca, r.cd), r.cl - FF_DEPART_CLEAR_M);
        if (best == nil or (r.ok and !best.ok) or (r.ok == best.ok and m > best.m)) { best = r;  best.m = m;  best.s0 = s0;  best.s1 = s1; }
    }
    c.a = best.s0;  c.b = best.s1;  c.land = best.land;
    c.clear_app = best.ca;  c.clear_dep = best.cd;  c.clear_climb = best.cl;  c.checked = 1;
    c.usable = best.ok;
    return c;
};
var ff_run_place = func(sc, lv, grad, c, s0, s1) {
    var du = c.du;
    var land = 0;
    for (var s = 0.0; s <= c.need; s += 25.0) { var wt = ff_water_at(sc, s0[0] + du[0] * s, s0[1] + du[1] * s);  if (wt != nil and !wt) land += 1; }
    var ca = 1e9;  var cd = 1e9;
    for (var s = 25.0; s <= FF_AIR_SEG_M; s += 25.0) {
        var h = lv + FF_AIR_SEG_H_M * s / FF_AIR_SEG_M;
        var za = ff_ground_at(sc, s0[0] - du[0] * s, s0[1] - du[1] * s, FF_COARSE_CELL_M);
        var zd = ff_ground_at(sc, s1[0] + du[0] * s, s1[1] + du[1] * s, FF_COARSE_CELL_M);
        if (za != nil) ca = math.min(ca, h - za);
        if (zd != nil) cd = math.min(cd, h - zd);
    }
    var cl = 1e9;
    for (var s = 100.0; s <= FF_DEPART_M; s += 100.0) {
        var h = lv + FF_AIR_SEG_H_M + grad * s;
        var z = ff_ground_at(sc, s1[0] + du[0] * (FF_AIR_SEG_M + s), s1[1] + du[1] * (FF_AIR_SEG_M + s), FF_COARSE_CELL_M);
        if (z != nil) cl = math.min(cl, h - z);
    }
    var ok = (c.len >= c.need and land == 0 and ca >= 0.0 and cd >= 0.0 and cl >= FF_DEPART_CLEAR_M and c.Hs <= FF_WAVE_MAX_M) ? 1 : 0;
    return { ok: ok, land: land, ca: ca, cd: cd, cl: cl };
};
var ff_water_analyse = func(sc, w) {
    var xy = w.xy;
    var e0 = 1e12;  var e1 = -1e12;  var n0 = 1e12;  var n1 = -1e12;
    foreach (var p; xy) { e0 = math.min(e0, p[0]);  e1 = math.max(e1, p[0]);  n0 = math.min(n0, p[1]);  n1 = math.max(n1, p[1]); }
    var nw = 0;  var nl = 0;  var nu = 0;  var lv = nil;  var N = 10;
    for (var i = 0; i <= N; i += 1) for (var j = 0; j <= N; j += 1) {
        var e = e0 + (e1 - e0) * i / N;  var n = n0 + (n1 - n0) * j / N;
        if (ff_sdist(xy, e, n) > -FF_GROUND_CELL_M) continue;    # inside, and a grid cell clear of the shore
        var wt = ff_water_at(sc, e, n);
        if (wt == nil) { nu += 1;  continue; }
        if (wt) { nw += 1;  var z = ff_ground_at(sc, e, n);  if (z != nil and (lv == nil or z < lv)) lv = z; } else nl += 1;
    }
    if (nu > 0) return nil;
    if (lv == nil) { foreach (var p; xy) { var z = ff_ground_at(sc, p[0], p[1]);  if (z != nil and (lv == nil or z < lv)) lv = z; } }
    if (lv == nil) return nil;
    var wv = wind_at_height(33.0, (lv + 10.0) / 0.3048);
    var U = math.sqrt(wv.e * wv.e + wv.n * wv.n);
    var cg = ff_climb_gradient(lv);
    var vsc = FF_SCOOP_KT * kts_to_mps * math.sqrt(rho0 / air_density(lv));
    var cands = [];
    for (var th = 0; th < 180; th += 5) {
        var u = [math.sin(th * D2R), math.cos(th * D2R)];  var nr = [u[1], -u[0]];
        var o0 = 1e12;  var o1 = -1e12;
        foreach (var p; xy) { var o = p[0] * nr[0] + p[1] * nr[1];  o0 = math.min(o0, o);  o1 = math.max(o1, o); }
        var best = nil;
        for (var o = o0 + 0.5 * FF_RUN_STEP_M; o < o1; o += FF_RUN_STEP_M) {
            var p = [nr[0] * o, nr[1] * o];
            foreach (var iv; ff_chords(xy, p, u)) {
                var L = iv[1] - iv[0];
                if (best == nil or L > best.len) best = { len: L, a: [p[0] + u[0] * iv[0], p[1] + u[1] * iv[0]], b: [p[0] + u[0] * iv[1], p[1] + u[1] * iv[1]] };
            }
        }
        if (best == nil) continue;
        foreach (var dir; [1, -1]) {
            var a = (dir > 0) ? best.a : best.b;  var b = (dir > 0) ? best.b : best.a;
            var du = [dir * u[0], dir * u[1]];
            var hw = -(wv.e * du[0] + wv.n * du[1]);
            var gsp = math.max(vsc - hw, 5.0);
            var need = FF_ON_WATER_S * gsp;
            var mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
            var s0 = [mid[0] - du[0] * 0.5 * need, mid[1] - du[1] * 0.5 * need];
            var s1 = [mid[0] + du[0] * 0.5 * need, mid[1] + du[1] * 0.5 * need];
            var land = 0;  var unk = 0;
            for (var s = 0.0; s <= need; s += 25.0) {
                var wt = ff_water_at(sc, s0[0] + du[0] * s, s0[1] + du[1] * s);
                if (wt == nil) unk += 1; elsif (!wt) land += 1;
            }
            #CLAUDE+ the fetch: from the middle upwind to the shore
            var F = 0.0;
            if (U > 0.1) {
                var uu = [-wv.e / U, -wv.n / U];
                foreach (var iv; ff_chords(xy, mid, uu)) if (iv[0] <= 0.0 and iv[1] >= 0.0) F = iv[1];
            }
            var Hs = (U > 0.1) ? math.min(0.0016 * U * math.sqrt(F / g), 0.21 * U * U / g) : 0.0;
            append(cands, { hdg: math.mod(math.atan2(du[0], du[1]) * R2D + 360.0, 360.0), len: best.len, need: need, hw: hw, land: land, unk: unk,
                            fetch: F, Hs: Hs, mid: mid, a: s0, b: s1, du: du, checked: 0, usable: 0, clear_app: nil, clear_dep: nil, clear_climb: nil,
                            ca_: a, cb_: b });   #CLAUDE~ 0.32.1: ca_, cb_ the stretch's ends, for placing the run along it
        }
    }
    #CLAUDE+ the ground round each run, the costly part, looked at only for the runs long enough and wet enough, the most into the wind first,
    #CLAUDE+ until one is usable; and the longest, for the report
    var pick = nil;  var longest = nil;
    foreach (var c; cands) if (longest == nil or c.len > longest.len) longest = c;
    foreach (var c; cands) c.hwk = math.floor(c.hw * 2.0 + 0.5);    # the headwind to half a m/s, so a longer run wins between near equals
    var order = sort(cands, func(a, b) { return (a.hwk > b.hwk) ? -1 : ((a.hwk < b.hwk) ? 1 : ((a.len > b.len) ? -1 : ((a.len < b.len) ? 1 : 0))); });
    foreach (var c; order) {
        if (c.len < c.need or c.land > 0 or c.Hs > FF_WAVE_MAX_M) continue;
        ff_run_check(sc, lv, cg.grad, c);
        if (c.usable) { pick = c;  break; }
    }
    if (longest != nil and !longest.checked) ff_run_check(sc, lv, cg.grad, longest);
    var ref = (pick != nil) ? pick : longest;
    var dist = (ref != nil) ? math.sqrt(ref.mid[0] * ref.mid[0] + ref.mid[1] * ref.mid[1]) : nil;
    var dph = (dist != nil) ? ff_table(FF_DROPS_HR, dist / 1852.0) : nil;
    return { name: w.name, level_m: lv, water_frac: (nw + nl > 0) ? nw / (nw + nl) : 0.0, wind_kmh: U * 3.6, grad: cg.grad, full_kg: cg.mass,
             run: pick, longest: longest, runs: cands, dist_m: dist, drops_hr: dph };
};

#CLAUDE+ ff_survey(sc): the fire and each water body, printed; sc.survey keeps them, survey.ready 0 while any of it waits for the scenery
var ff_survey = func(sc, quiet = 0) {
    sc = ff_scenario(sc);
    if (sc == nil) { print("fire: no such scenario");  return nil; }
    var ok = ff_fire_analyse(sc);
    var wl = [];  var wait = !ok;
    foreach (var w; sc.waters) { var r = ff_water_analyse(sc, w);  if (r == nil) wait = 1;  append(wl, r); }
    sc.survey = { ready: !wait, fire: ok, waters: wl };
    if (wait) return sc.survey;
    if (quiet) return sc.survey;
    var fi = sc.fire_info;  var f = sc.fire;
    print(sprintf("fire: survey of \"%s\": %s%s; the head %.0f kW/m, spreading %.0f m/min", sc.name, FF_VEG[f.veg].name, (f.canopy_m > 0.0) ? sprintf(", trees %.0f m", f.canopy_m) : "", f.hfi, f.ros));   #CLAUDE~ 0.32.2
#CLAUDE-    print(sprintf("fire: the ground over the fire %.0f m, sloping %.1f deg up towards %03.0f; wind at 10 m %.0f km/h from %03.0f; the fire spreads to %03.0f, net wind %.0f km/h with the slope's, length to breadth %.2f",
#CLAUDE-                  fi.ground_m, fi.slope_deg, fi.up_deg, fi.wind_kmh, fi.wind_from_deg, fi.spread_deg, fi.wsv_kmh, fi.lb));
    #CLAUDE~ 0.32.2: in three lines, more plainly
    print(sprintf("fire:   the ground %.0f m, sloping %.1f deg up towards %03.0f; the wind at 10 m %.0f km/h from %03.0f", fi.ground_m, fi.slope_deg, fi.up_deg, fi.wind_kmh, fi.wind_from_deg));
    print(sprintf("fire:   the slope pushes the fire uphill as a wind of %.0f km/h would; with the real wind, a net wind of %.0f km/h towards %03.0f", fi.wse_kmh, fi.wsv_kmh, fi.spread_deg));
    print(sprintf("fire:   so the fire spreads towards %03.0f, the head facing that way; length to breadth %.2f", fi.spread_deg, fi.lb));
    var desc = func(cls) {
        var L = fi.lens[cls];  if (L < 1.0) return cls ~ " none";
        var Is = 0.0;  var ns = 0.0;  var Ls = 0.0;  var nn = 0;
        foreach (var p; sc.perim) if (p.cls == cls) { Is += p.I * p.len;  ns += p.need * p.len;  Ls += p.Lf * p.len; }
        return sprintf("%s %.0f m (%.0f kW/m, %.2f mm needed, flames %.1f m)", (cls == "left" or cls == "right") ? cls ~ " flank" : cls, L, Is / L, ns / L, Ls / L);
    };
#CLAUDE-    print(sprintf("fire: the edge, %.0f m: %s; %s; %s; %s", f.perimeter_m, desc("head"), desc("left"), desc("right"), desc("heel")));
    print(sprintf("fire:   the edge, %.0f m round:", f.perimeter_m));   #CLAUDE~ 0.32.2: a line for each part of the edge
    foreach (var k; ["head", "left", "right", "heel"]) print("fire:     " ~ desc(k));
    foreach (var r; wl) {
        var u = r.run;
        if (u == nil) {
            var lg = r.longest;
#CLAUDE-            print(sprintf("fire: water \"%s\": level %.0f m, %.0f%% water; no usable scoop run%s", r.name, r.level_m, 100.0 * r.water_frac,
#CLAUDE-                          (lg == nil) ? "" : sprintf("; the longest, %.0f m heading %03.0f, needs %.0f m on the water, approach clear by %.0f m, lift-off by %.0f m, climb-out by %.0f m, %d land points, waves %.1f m",
#CLAUDE-                                                     lg.len, lg.hdg, lg.need, lg.clear_app, lg.clear_dep, lg.clear_climb, lg.land, lg.Hs)));
            #CLAUDE~ 0.32.2: in lines
            print(sprintf("fire: water \"%s\": level %.0f m, %.0f%% of it water; no usable scoop run", r.name, r.level_m, 100.0 * r.water_frac));
            if (lg != nil) {
                print(sprintf("fire:   the longest, heading %03.0f: %.0f m of water for the %.0f m needed, %d points of land on it", lg.hdg, lg.len, lg.need, lg.land));
                print(sprintf("fire:   clear of the ground by %.0f m on the approach, %.0f m at the lift-off and %.0f m on the climb-out; waves %.1f m", lg.clear_app, lg.clear_dep, lg.clear_climb, lg.Hs));
            }
        } else {
#CLAUDE-            print(sprintf("fire: water \"%s\": level %.0f m, %.0f%% water; scoop run heading %03.0f, %.0f m of water for %.0f m needed, %s %.0f km/h; approach clear by %.0f m, lift-off by %.0f m, climb-out at %.1f%% (%.0f kg) by %.0f m; waves %.2f m from %.1f km of fetch (limit %.1f m); %.1f km from the fire: about %.0f drops an hour",
#CLAUDE-                          r.name, r.level_m, 100.0 * r.water_frac, u.hdg, u.len, u.need, (u.hw >= 0.0) ? "into a headwind of" : "with a tailwind of", math.abs(u.hw) * 3.6,
#CLAUDE-                          u.clear_app, u.clear_dep, 100.0 * r.grad, r.full_kg, u.clear_climb, u.Hs, u.fetch / 1000.0, FF_WAVE_MAX_M, r.dist_m / 1000.0, r.drops_hr));
            #CLAUDE~ 0.32.2: in four lines
            print(sprintf("fire: water \"%s\": level %.0f m, %.0f%% of it water", r.name, r.level_m, 100.0 * r.water_frac));
            print(sprintf("fire:   scoop run heading %03.0f: %.0f m of water for the %.0f m needed, %s %.0f km/h", u.hdg, u.len, u.need, (u.hw >= 0.0) ? "into a headwind of" : "with a tailwind of", math.abs(u.hw) * 3.6));
            print(sprintf("fire:   clear of the ground by %.0f m on the approach and %.0f m at the lift-off, both below 15 m from the water; the climb-out at %.1f%% (%.0f kg) by %.0f m",
                          u.clear_app, u.clear_dep, 100.0 * r.grad, r.full_kg, u.clear_climb));
            print(sprintf("fire:   waves %.2f m from %.1f km of fetch (limit %.1f m); %.1f km from the fire: about %.0f drops an hour", u.Hs, u.fetch / 1000.0, FF_WAVE_MAX_M, r.dist_m / 1000.0, r.drops_hr));
        }
    }
    return sc.survey;
};
#CLAUDE+ ff_survey_wait(sc, then): the survey, tried every FF_SURVEY_RETRY_S until the scenery is in, for FF_SURVEY_WAIT_S at most; then(sc) after
var ff_survey_wait = func(sc, then = nil) {
    sc = ff_scenario(sc);
    var t0 = venue_now();
    var tm = nil;
    var go = func {
        var sv = ff_survey(sc);
        if (sv != nil and sv.ready) { if (tm != nil) tm.stop();  if (then != nil) then(sc);  return; }
        if (venue_now() - t0 > FF_SURVEY_WAIT_S) { if (tm != nil) tm.stop();  print("fire: survey of \"" ~ sc.name ~ "\" given up: the scenery is not loaded over the fire or the water");  return; }
        if (tm == nil) { tm = maketimer(FF_SURVEY_RETRY_S, go);  tm.start(); }
    };
    go();
};

#CLAUDE+ The plume's rising speed over the point (e, n), m/s, and its turbulence: the strongest of the edge's points near it, each leaning downwind
var ff_plume = func(sc, e, n, w) {
    if (sc.perim == nil) return [0.0, 0.0];
    var wmax = 0.0;
    foreach (var p; sc.perim) {
        if (p.I < 10.0) continue;
        var wp = math.pow(g * p.I * 1000.0 / (1.2 * 1005.0 * 293.0), 1.0 / 3.0);
        var tilt = FF_PLUME_REF_M / wp;
        var ce = p.e + w[0] * tilt;  var cn = p.n + w[1] * tilt;
        var dd = (e - ce) * (e - ce) + (n - cn) * (n - cn);
        var r = p.Df + p.Lf + FF_PLUME_REACH_M;
        if (dd > 9.0 * r * r) continue;
        var wl = wp * math.exp(-dd / (r * r));
        if (wl > wmax) wmax = wl;
    }
    return [wmax, FF_PLUME_TURB * wmax];
};

#CLAUDE+ The turbulence's speed, m/s, for the drops' spread: FF_TURB_INT of the wind, or fSim's turbulence at half the drop's height, the more
var ff_turb_sigma = func(w, hagl_m, z_m) {
    var U = math.sqrt(w[0] * w[0] + w[1] * w[1]);
    var s = FF_TURB_INT * U;
    var tp = call(func {
        var h_ft = 0.5 * hagl_m / 0.3048;
        var mg = turb_magnitude(h_ft, z_m / 0.3048);
        return (mg > 0.0) ? turb_params(mg, h_ft, z_m / 0.3048, U / kts_to_mps) : nil;
    }, [], nil, nil, var err = []);
    if (!size(err) and tp != nil) s = math.max(s, tp.su * 0.3048);
    return s;
};

#CLAUDE+ Where a drop of fall speed vt lands, released at (p, z) with the air velocity va [e, n, up] in the wind w: [e, n, fall time]. Linear drag
#CLAUDE+ of time constant tau = vt / g: the velocity through the air goes from va to (0, 0, -vt) as exp(-t / tau), and the wind carries it all.
var ff_fall = func(sc, p, z, va, vt, w, z_floor) {
    var tau = vt / g;
    var pos = func(t) {
        var k = tau * (1.0 - math.exp(-t / tau));
        return [p[0] + w[0] * t + va[0] * k, p[1] + w[1] * t + va[1] * k, z - vt * t + (va[2] + vt) * k];
    };
    var cnp = sc.fire["canopy_m"] or 0.0;   #CLAUDE+ 0.32.1: the water falls to the treetops
    var above = func(t) {
        var q = pos(t);
        var gz = ff_ground_at(sc, q[0], q[1]);
        return q[2] - ((gz != nil) ? gz + cnp : z_floor);   #CLAUDE~ 0.32.1: + cnp
    };
    var t0 = 0.0;  var t1 = 0.25;
    while (above(t1) > 0.0 and t1 < 120.0) { t0 = t1;  t1 += 0.25; }
    for (var i = 0; i < 10; i += 1) { var tm = 0.5 * (t0 + t1);  if (above(tm) > 0.0) t0 = tm; else t1 = tm; }
    var q = pos(t1);
    return [q[0], q[1], t1, tau];
};

#CLAUDE+ ff_drop(sc, r, opts): a load of water, released from r = { lat, lon, alt_ft, track_deg, tas_mps, vz_mps (0), volume_l (the tank),
#CLAUDE+ mode "salvo" (every door at once), "trail" (one door after another, interval_s apart, FF_TRAIL_S if not given) or "split" (two doors,
#CLAUDE+ then two more interval_s later), doors }. The aircraft holds its track, crabbed into the wind, and flies straight on while the doors
#CLAUDE+ empty. opts: wind { e, n } in place of fSim's, calm 1 for still air without turbulence, plume 0 to leave the fire's plume out, compare 1 to
#CLAUDE+ drop the same in calm air as well, kept as drop.calm. Returns the water on the ground, a grid of depths in mm: { grid: { e0, n0, cell,
#CLAUDE+ ne, nn, d }, released_l, landed_l, lost_l (carried off by the plume), centroid, release, r }.
var ff_drop = func(sc, r, opts = nil) {
    sc = ff_scenario(sc);
    opts = opts or {};
    var calm = opts["calm"] or 0;
    var p0 = ff_xy(sc, r.lat, r.lon);
    var g0 = ff_ground_at(sc, p0[0], p0[1]);
    if (g0 == nil) { print("fire: drop: no ground under the release point; is the scenery loaded?");  return nil; }
    g0 += sc.fire["canopy_m"] or 0.0;   #CLAUDE+ 0.32.1: the height of the drop above the treetops
    var z0 = r.alt_ft * 0.3048;
    var hagl = z0 - g0;
    var trk = r.track_deg * D2R;
    var tu = [math.sin(trk), math.cos(trk)];  var tr = [tu[1], -tu[0]];
    var w = [0.0, 0.0];
    if (!calm) {
        if (opts["wind"] != nil) w = [opts.wind.e, opts.wind.n];
        else { var wv = wind_at_height(0.5 * hagl / 0.3048, (g0 + 0.5 * hagl) / 0.3048);  w = [wv.e, wv.n]; }
    }
    var tas = r.tas_mps;
    var wc = w[0] * tr[0] + w[1] * tr[1];  var wt = w[0] * tu[0] + w[1] * tu[1];
    var at = math.sqrt(math.max(tas * tas - wc * wc, 1.0));
    var va = [tu[0] * at - tr[0] * wc, tu[1] * at - tr[1] * wc, r["vz_mps"] or 0.0];
    var gsp = at + wt;
    var su = calm ? 0.0 : ff_turb_sigma(w, hagl, z0);
    var use_plume = !calm and (opts["plume"] == nil or opts.plume) and sc.perim != nil;
    #CLAUDE+ the doors
    var nd = r["doors"] or perf_profile["doors"] or FF_DOORS;
    var tank = perf_profile["tank_l"] or FF_TANK_L;
    var vol = r["volume_l"] or tank;
    var mode = r["mode"] or "salvo";
    var iv = r["interval_s"] or FF_TRAIL_S;
    var V0 = vol / nd;
    var Td = FF_DOOR_DRAIN_S * math.sqrt(math.max(V0 / (tank / nd), 0.01));
    var opens = [];
    for (var k = 0; k < nd; k += 1) append(opens, (mode == "trail") ? k * iv : ((mode == "split" and k >= nd / 2) ? iv : 0.0));
    var t_end = 0.0;  foreach (var to; opens) t_end = math.max(t_end, to + Td);
    var left = func(t, to) { var x = math.clamp((t - to) / Td, 0.0, 1.0);  return V0 * (1.0 - x) * (1.0 - x); };
    var deps = [];  var lost = 0.0;  var released = 0.0;
    var plume_met = 0.0;  var plume_lay = 0.0;   #CLAUDE+ 0.32.3: water that met the plume, and of it where the plume lay over
    for (var t = 0.0; t < t_end - 1e-6; t += FF_PARCEL_DT) {
        var dv = 0.0;
        foreach (var to; opens) dv += left(t, to) - left(t + FF_PARCEL_DT, to);
        if (dv <= 0.0) continue;
        released += dv;
        var tm = t + 0.5 * FF_PARCEL_DT;
        var pp = [p0[0] + tu[0] * gsp * tm, p0[1] + tu[1] * gsp * tm];
        var zp = z0 + va[2] * tm;
        foreach (var cl; FF_CLASSES) {
            var vt = cl[0];  var v = dv * cl[1];
            var ld = ff_fall(sc, pp, zp, va, vt, w, g0);
            var sx = 0.0;
            if (use_plume) {
                #CLAUDE+ the plume, bent over by the wind, fills only a layer near the ground: its reach times its rise over the wind, the whole fall
                #CLAUDE+ in still air. Drops that cannot fall through it are carried off where it stands up; where it lies over, they are held in it a
                #CLAUDE+ while and fall the slower for it, which the fall speed made good over the whole height stands for
                var pl = ff_plume(sc, ld[0], ld[1], w);
                if (pl[0] > 0.05) {
                    var U = math.sqrt(w[0] * w[0] + w[1] * w[1]);
                    var lay = (U > 0.1) ? math.min(hagl, 3.0 * FF_PLUME_REACH_M * pl[0] / U) : hagl;
                    plume_met += v;  if (lay < 0.5 * hagl) plume_lay += v;   #CLAUDE+ 0.32.3
                    var vin = vt - pl[0];
                    if (vin < FF_LOST_MPS and lay >= 0.5 * hagl) { lost += v;  continue; }
                    var dt_ = lay * (1.0 / math.max(vin, FF_LOST_MPS) - 1.0 / vt);
                    var vte = hagl / (hagl / vt + dt_);
                    ld = ff_fall(sc, pp, zp, va, vte, w, g0);
                    sx = pl[1] * lay / math.max(hagl, 1.0);
                }
            }
            var tf = ld[2];  var tau = ld[3];
            var sb = FF_SPREAD_MPS * tau * (1.0 - math.exp(-tf / tau));
            var st_ = (su + sx) * tf;
            var sdf = FF_DIFF_MPS * tf;
            var sig = math.sqrt(FF_SIGMA0_M * FF_SIGMA0_M + sb * sb + st_ * st_ + sdf * sdf);
            append(deps, [ld[0], ld[1], sig, v]);
        }
    }
    var drop = ff_deposit(sc, deps);
    drop.released_l = released;  drop.lost_l = lost;
    drop.release = p0;  drop.r = r;  drop.hagl_m = hagl;  drop.wind = w;  drop.gs_mps = gsp;  drop.sigma_turb = su;
    drop.mode = mode;  drop.calm_air = calm;
    drop.plume_met_l = plume_met;  drop.plume_lay_l = plume_lay;  drop.aimed = opts["aimed"] or 0;   #CLAUDE+ 0.32.3
#CLAUDE-    if (opts["compare"] and !calm) drop.calm = ff_drop(sc, r, { calm: 1 });
    #CLAUDE~ 0.32.3: the still-air drop moved onto the windy drop's centre, so the two differ by the wind's spreading alone; the drift, which an
    #CLAUDE~ aimed drop allows for, kept apart. Compared where it fell, a still-air drop from the windy drop's release point lands 60 to 80 m
    #CLAUDE~ upwind in a 19 km/h wind, on another stretch of the edge
    if (opts["compare"] and !calm) {
        var dc = ff_drop(sc, r, { calm: 1 });
        drop.drift = [drop.centroid[0] - dc.centroid[0], drop.centroid[1] - dc.centroid[1]];
        dc.grid.e0 += drop.drift[0];  dc.grid.n0 += drop.drift[1];
        dc.centroid = [drop.centroid[0], drop.centroid[1]];
        drop.calm = dc;
    }
    return drop;
};

#CLAUDE+ The water of each class laid on a grid of FF_CELL_M, each a round Gaussian cut at 3 sigma and scaled so it keeps its volume, the depth
#CLAUDE+ taken across the sloping ground, so the depth is the volume times the cosine of the slope over the cell's level area
var ff_deposit = func(sc, deps) {
    var e0 = 1e12;  var e1 = -1e12;  var n0 = 1e12;  var n1 = -1e12;
    foreach (var d; deps) { e0 = math.min(e0, d[0] - 3.0 * d[2]);  e1 = math.max(e1, d[0] + 3.0 * d[2]);  n0 = math.min(n0, d[1] - 3.0 * d[2]);  n1 = math.max(n1, d[1] + 3.0 * d[2]); }
    var c = FF_CELL_M;
    if (!size(deps)) { e0 = 0.0;  e1 = c;  n0 = 0.0;  n1 = c; }
    e0 = math.floor(e0 / c) * c;  n0 = math.floor(n0 / c) * c;
    var ne = math.min(int((e1 - e0) / c) + 2, 600);  var nn = math.min(int((n1 - n0) / c) + 2, 600);
    var D = setsize([], ne * nn);
    forindex (var i; D) D[i] = 0.0;
    var landed = 0.0;  var se = 0.0;  var sn = 0.0;
    foreach (var d; deps) {
        var s = d[2];
        var i0 = math.max(0, int((d[0] - 3.0 * s - e0) / c));  var i1 = math.min(ne - 1, int((d[0] + 3.0 * s - e0) / c) + 1);
        var j0 = math.max(0, int((d[1] - 3.0 * s - n0) / c));  var j1 = math.min(nn - 1, int((d[1] + 3.0 * s - n0) / c) + 1);
        var wx = [];  var sx = 0.0;
        for (var i = i0; i <= i1; i += 1) { var x = (e0 + (i + 0.5) * c - d[0]) / s;  var v = math.exp(-0.5 * x * x);  append(wx, v);  sx += v; }
        var wy = [];  var sy = 0.0;
        for (var j = j0; j <= j1; j += 1) { var y = (n0 + (j + 0.5) * c - d[1]) / s;  var v = math.exp(-0.5 * y * y);  append(wy, v);  sy += v; }
        if (sx <= 0.0 or sy <= 0.0) continue;
        #CLAUDE+ the slope at the drop's centre, from the ground a cell either side
        var cosq = 1.0;
        var zx0 = ff_ground_at(sc, d[0] - c, d[1]);  var zx1 = ff_ground_at(sc, d[0] + c, d[1]);
        var zy0 = ff_ground_at(sc, d[0], d[1] - c);  var zy1 = ff_ground_at(sc, d[0], d[1] + c);
        if (zx0 != nil and zx1 != nil and zy0 != nil and zy1 != nil) {
            var gx = (zx1 - zx0) / (2.0 * c);  var gy = (zy1 - zy0) / (2.0 * c);
            cosq = 1.0 / math.sqrt(1.0 + gx * gx + gy * gy);
        }
        var k = d[3] * cosq / (sx * sy * c * c);
        for (var j = j0; j <= j1; j += 1) {
            var row = j * ne;  var kj = k * wy[j - j0];
            for (var i = i0; i <= i1; i += 1) D[row + i] += kj * wx[i - i0];
        }
        landed += d[3];  se += d[3] * d[0];  sn += d[3] * d[1];
    }
    var cen = (landed > 0.0) ? [se / landed, sn / landed] : [0.0, 0.0];
    return { grid: { e0: e0, n0: n0, cell: c, ne: ne, nn: nn, d: D }, landed_l: landed, centroid: cen, deps: deps };
};
#CLAUDE+ The depth, mm, at (e, n), bilinear between cell centres; 0 off the grid
var ff_depth = func(drop, e, n) {
    var gr = drop.grid;  var c = gr.cell;
    var fx = (e - gr.e0) / c - 0.5;  var fy = (n - gr.n0) / c - 0.5;
    var i = math.floor(fx);  var j = math.floor(fy);
    if (i < 0 or j < 0 or i + 1 >= gr.ne or j + 1 >= gr.nn) return 0.0;
    var x = fx - i;  var y = fy - j;
    var D = gr.d;  var k = j * gr.ne + i;
    return (D[k] * (1.0 - x) + D[k + 1] * x) * (1.0 - y) + (D[k + gr.ne] * (1.0 - x) + D[k + gr.ne + 1] * x) * y;
};
#CLAUDE+ The size of the water laid at depth mm or more: [length along the track, width across], m, from the cells at that depth
var ff_contour = func(drop, mm, track_deg) {
    var gr = drop.grid;  var c = gr.cell;
    var tu = [math.sin(track_deg * D2R), math.cos(track_deg * D2R)];
    var a0 = 1e12;  var a1 = -1e12;  var b0 = 1e12;  var b1 = -1e12;  var any = 0;
    for (var j = 0; j < gr.nn; j += 1) for (var i = 0; i < gr.ne; i += 1) {
        if (gr.d[j * gr.ne + i] < mm) continue;
        var e = gr.e0 + (i + 0.5) * c;  var n = gr.n0 + (j + 0.5) * c;
        var a = e * tu[0] + n * tu[1];  var b = e * tu[1] - n * tu[0];
        a0 = math.min(a0, a);  a1 = math.max(a1, a);  b0 = math.min(b0, b);  b1 = math.max(b1, b);  any = 1;
    }
    return any ? [a1 - a0 + c, b1 - b0 + c] : [0.0, 0.0];
};

#CLAUDE+ ff_score(sc, drop): the drop against the fire's edge. A point of the edge is held when the water coverage across it is enough all the
#CLAUDE+ way from the flame zone's width inside it, where the flames take their share, to a flame length outside it, on the unburnt fuel: the
#CLAUDE+ coverage there, less the canopy's interception, at least what its intensity needs. This is NRCan's breach rule turned round: a drop fails
#CLAUDE+ where the flame front is wider than the water on the burning side, or the flames longer than it on the unburnt side. The water is counted
#CLAUDE+ as useful within that band, on the burnt or burning ground further in, off the fire further out, or carried off by the plume. With
#CLAUDE+ drop.calm the same drop in calm air is scored too: the drift and the length the wind's dispersion cost.
var ff_score = func(sc, drop, quiet = 0) {
    sc = ff_scenario(sc);
    if (sc.perim == nil) { print("fire: score: survey the fire first, ff_survey");  return nil; }
    var fu = FF_VEG[sc.fire.veg];   #CLAUDE~ 0.32.1
    var held = { head: 0.0, left: 0.0, right: 0.0, heel: 0.0 };  var segs = [];
    var bandmax = 0.0;
    foreach (var p; sc.perim) {
        bandmax = math.max(bandmax, math.max(p.Df, p.Lf));
        var dmin = 1e9;
        var a = -p.Df;  var b = p.Lf;
        var k = math.max(2, int((b - a) / 1.5 + 0.5));
        for (var i = 0; i <= k; i += 1) {
            var s = a + (b - a) * i / k;
            var dd = ff_depth(drop, p.e + p.ne * s, p.n + p.nn * s);
            if (s < 0.0) dd *= (1.0 - p.loss);
            dd -= fu.canopy_mm;
            if (dd < dmin) dmin = dd;
        }
        p.held = (dmin >= p.need) ? 1 : 0;
        p.dmin = dmin;
        if (p.held) { held[p.cls] += p.len;  append(segs, p); }
    }
    #CLAUDE+ where the water went: each cell against the nearest point of the edge, of those near the drop
    var gr = drop.grid;  var c = gr.cell;  var useful = 0.0;  var inside = 0.0;  var outside = 0.0;
    var canopy_l = 0.0;   #CLAUDE+ 0.32.3: the water the crowns caught
    var xy = sc.fire.xy;
    var ge1 = gr.e0 + gr.ne * c;  var gn1 = gr.n0 + gr.nn * c;
    var near = [];  var reach = 0.0;
    foreach (var p; sc.perim) reach = math.max(reach, p.Wo);
    foreach (var p; sc.perim) if (p.e > gr.e0 - reach - 50.0 and p.e < ge1 + reach + 50.0 and p.n > gr.n0 - reach - 50.0 and p.n < gn1 + reach + 50.0) append(near, p);
    for (var j = 0; j < gr.nn; j += 1) for (var i = 0; i < gr.ne; i += 1) {
        var dd = gr.d[j * gr.ne + i];
        if (dd < 0.01) continue;
#CLAUDE-        var v = dd * c * c;
        var ci = math.min(dd, fu.canopy_mm);  canopy_l += ci * c * c;   #CLAUDE+ 0.32.3: the canopy's catch first
        var v = (dd - ci) * c * c;                                      #CLAUDE~ 0.32.3: what reaches the surface fuel
        if (v <= 0.0) continue;
        var e = gr.e0 + (i + 0.5) * c;  var n = gr.n0 + (j + 0.5) * c;
        var sd = ff_sdist(xy, e, n);
        var pn = nil;  var d2 = 1e18;
        foreach (var p; near) { var q = (p.e - e) * (p.e - e) + (p.n - n) * (p.n - n);  if (q < d2) { d2 = q;  pn = p; } }
        if (pn == nil) { if (sd < 0.0) inside += v; else outside += v;  continue; }
        if (sd < -(pn.Df + c)) inside += v;  elsif (sd > pn.Wo + c) outside += v;  else useful += v;
    }
    var tot = held.head + held.left + held.right + held.heel;
    var res = { held_m: tot, held: held, useful_l: useful, inside_l: inside, outside_l: outside, lost_l: drop.lost_l, released_l: drop.released_l,
                canopy_l: canopy_l, efficiency: useful / math.max(drop.released_l, 1.0), segments: segs };   #CLAUDE~ 0.32.3: canopy_l
    if (drop["calm"] != nil) {
        var keep = [];  foreach (var p; sc.perim) append(keep, p.held);
        var rc = ff_score(sc, drop.calm, 1);
        forindex (var i; sc.perim) sc.perim[i].held = keep[i];
        res.held_calm_m = rc.held_m;
#CLAUDE-        res.drift = [drop.centroid[0] - drop.calm.centroid[0], drop.centroid[1] - drop.calm.centroid[1]];
        res.drift = drop["drift"] or [0.0, 0.0];   #CLAUDE~ 0.32.3: the drift as it fell, the still-air drop being moved onto the windy one
        res.drift_m = math.sqrt(res.drift[0] * res.drift[0] + res.drift[1] * res.drift[1]);
    }
    #CLAUDE+ the judge: practice for the drop
    var fl = [];
    var r = drop.r;
    var hft = drop.hagl_m / 0.3048;
    var abv = ((sc.fire["canopy_m"] or 0.0) > 0.0) ? "the treetops" : "the ground";   #CLAUDE+ 0.32.1
    if (hft < FF_DROP_MIN_FT) append(fl, sprintf("low, %.0f ft above %s (%.0f to %.0f)", hft, abv, FF_DROP_MIN_FT, FF_DROP_MAX_FT));   #CLAUDE~ 0.32.1: abv
    if (hft > FF_DROP_MAX_FT) append(fl, sprintf("high, %.0f ft above %s (%.0f to %.0f)", hft, abv, FF_DROP_MIN_FT, FF_DROP_MAX_FT));   #CLAUDE~ 0.32.1: abv
    var ias = r.tas_mps * math.sqrt(air_density(r.alt_ft * 0.3048) / rho0) / kts_to_mps;
    if (ias < FF_DROP_KT[0] or ias > FF_DROP_KT[1]) append(fl, sprintf("%.0f kt indicated (%.0f to %.0f)", ias, FF_DROP_KT[0], FF_DROP_KT[1]));
    if (sc["fire_info"] != nil) {
        var fi = sc.fire_info;
        var tu = [math.sin(r.track_deg * D2R), math.cos(r.track_deg * D2R)];
        var rise = math.tan(fi.slope_deg * D2R) * (tu[0] * fi.up[0] + tu[1] * fi.up[1]);
        if (math.atan(rise) * R2D > FF_UPHILL_DEG) append(fl, sprintf("uphill, the ground rising %.1f deg along the run", math.atan(rise) * R2D));
    }
    var tw = (drop.wind[0] * math.sin(r.track_deg * D2R) + drop.wind[1] * math.cos(r.track_deg * D2R)) * 3.6;
    if (tw > FF_TAILWIND_KMH) append(fl, sprintf("downwind, a %.0f km/h tailwind", tw));
    res.flags = fl;
    sc.last_score = res;
    if (!quiet) {
        var part = [];
        foreach (var k; ["head", "left", "right", "heel"]) if (held[k] > 0.0) append(part, sprintf("%.0f m of the %s of %.0f m", held[k], (k == "left" or k == "right") ? k ~ " flank" : k, sc.fire_info.lens[k]));
#CLAUDE-        print(sprintf("fire: %s drop of %.0f L at %.0f ft, %.0f kt on %03.0f: %s held; %.0f L useful (%.0f%%), %.0f L on the burnt or burning ground, %.0f L off the fire, %.0f L carried off by the plume",
#CLAUDE-                      drop.mode, drop.released_l, hft, ias, r.track_deg, size(part) ? string.join(", ", part) : "nothing", useful, 100.0 * res.efficiency, inside, outside, drop.lost_l));
#CLAUDE-        if (res["drift_m"] != nil)
#CLAUDE-            print(sprintf("fire: the wind moved it %.0f m to %03.0f from where it would fall in calm air, where it would hold %.0f m: dispersion cost %.0f m",
#CLAUDE-                          res.drift_m, math.mod(math.atan2(res.drift[0], res.drift[1]) * R2D + 360.0, 360.0), res.held_calm_m, res.held_calm_m - tot));
        #CLAUDE~ 0.32.3: in plainer lines: the drop and what it held; where the water went; the drift; the spreading
        print(sprintf("fire: %s drop of %.0f L at %.0f ft, %.0f kt on %03.0f: %s held", drop.mode, drop.released_l, hft, ias, r.track_deg, size(part) ? string.join(", ", part) : "nothing"));
        var pln = (drop.lost_l > 0.5) ? sprintf("%.0f L carried off by the plume", drop.lost_l)
                : (((drop["plume_met_l"] or 0.0) > 1.0) ? (((drop["plume_lay_l"] or 0.0) > 0.5 * drop.plume_met_l) ? "none carried off by the plume, which lay over in the wind" : "none carried off by the plume") : "none fell through the plume");
        print(sprintf("fire:   the water: %.0f L useful (%.0f%%), %.0f L on the burnt or burning ground, %.0f L off the fire%s; %s", useful, 100.0 * res.efficiency, inside, outside,
                      (canopy_l > 0.5) ? sprintf(", %.0f L caught by the canopy", canopy_l) : "", pln));
        if (res["drift_m"] != nil) {
            print(sprintf("fire:   the wind carried the water %.0f m towards %03.0f as it fell%s", res.drift_m, math.mod(math.atan2(res.drift[0], res.drift[1]) * R2D + 360.0, 360.0),
                          drop.aimed ? "; the aim allowed for it" : ""));
            var dl = res.held_calm_m - tot;
            print(sprintf("fire:   its turbulence spread the water wider and thinner: in still air the same drop would hold %.0f m, %s", res.held_calm_m,
                          (math.abs(dl) < 0.5) ? "the same" : sprintf("%.0f m %s", math.abs(dl), (dl > 0.0) ? "more" : "less")));
        }
        if (size(fl)) print("fire: the judge: " ~ string.join("; ", fl));
    }
    setprop("/fsim/fire/held-m", tot);
    setprop("/fsim/fire/useful-l", useful);
    return res;
};

#CLAUDE+ ff_aim(sc, target, track_deg, h_ft, tas_mps, r_extra): the release point for the water's centre to land on target [e, n], flying track_deg
#CLAUDE+ h_ft above the ground at tas_mps: the throw forward and the drift, the plume's too, found by dropping and moving the release by the miss, four times
var ff_aim = func(sc, target, track_deg, h_ft, tas_mps, rx = nil, dopts = nil) {   # dopts: ff_drop's opts, wind or calm
    sc = ff_scenario(sc);
    var rel = [target[0] - 60.0 * math.sin(track_deg * D2R), target[1] - 60.0 * math.cos(track_deg * D2R)];
    var mk = func {
        var z = ff_ground_at(sc, rel[0], rel[1]);
        if (z == nil) return nil;
        z += sc.fire["canopy_m"] or 0.0;   #CLAUDE+ 0.32.1: h_ft above the treetops
        var ll = ff_ll(sc, rel[0], rel[1]);
        var r = { lat: ll.lat, lon: ll.lon, alt_ft: z / 0.3048 + h_ft, track_deg: track_deg, tas_mps: tas_mps };
        if (rx != nil) foreach (var k; keys(rx)) r[k] = rx[k];
        return r;
    };
    for (var it = 0; it < 4; it += 1) {
        var r = mk();
        if (r == nil) return nil;
        var d = ff_drop(sc, r, dopts);
        if (d == nil) return nil;
        rel = [rel[0] + target[0] - d.centroid[0], rel[1] + target[1] - d.centroid[1]];
    }
    return mk();
};

#CLAUDE+ ff_drop_test(name, opts): a drop aimed along a flank, flown along the edge into the wind, its water centred on the edge so half lands on
#CLAUDE+ the burning side and half on the unburnt, as NRCan takes it for a direct attack. opts: side "left" (default) or "right", h_ft 125, kt 110,
#CLAUDE+ mode, volume_l, interval_s, along (the share along the flank from the heel's end, 0.5), track_deg, with, wind, calm.
#CLAUDE+ 0.32.2: offset_m, the water's centre that far outward of the edge, onto the unburnt fuel; or offset "best", the offset from FF_OFFSETS
#CLAUDE+ that holds the most line, the most useful water between equals. Centred on a low-intensity flank, whose flame zone is a metre or less
#CLAUDE+ wide, half of a 60 m wide drop lands where the fire has already been; moved outward the water still covers the flame zone and wets the
#CLAUDE+ fuel the fire is coming to.
#CLAUDE+ Dropped with the comparison in calm air, scored and printed. Returns { r, drop, score }.
#CLAUDE~ 0.32.3: the plan split from the drop, so the drop run can fly it: ff_drop_plan(sc, opts) returns { r, tp, off, best, trk, h, tas, aop }
var ff_drop_plan = func(sc, opts) {
    if (sc.perim == nil) { var sv = ff_survey(sc);  if (sv == nil or !sv.fire) { print("fire: the fire cannot be surveyed yet");  return nil; } }
    var side = opts["side"] or "left";
    var pts = [];  foreach (var p; sc.perim) if (p.cls == side) append(pts, p);
    if (!size(pts)) { print("fire: no " ~ side ~ " flank");  return nil; }
    var d = sc.fire_info.spread;
    #CLAUDE+ along the flank towards the head: the points ordered by how far they lie along the spread
    pts = sort(pts, func(a, b) { var x = a.e * d[0] + a.n * d[1];  var y = b.e * d[0] + b.n * d[1];  return (x < y) ? -1 : ((x > y) ? 1 : 0); });
    var f = opts["along"] or 0.5;
    var tp = pts[math.min(int(f * size(pts)), size(pts) - 1)];
    #CLAUDE+ the run along the edge into the wind, for the best accuracy, as the US Forest Service advises; the drops still work along the flank
    #CLAUDE+ from the anchor towards the head, each tagged onto the last. opts.with 1 flies it the other way, with the spread
    var tv = [-tp.nn, tp.ne];                               # along the edge
    var wd = sc.fire_info.wind;
    if ((wd[0] * wd[0] + wd[1] * wd[1] > 0.01) ? (tv[0] * wd[0] + tv[1] * wd[1] > 0.0) : (tv[0] * d[0] + tv[1] * d[1] < 0.0)) tv = [-tv[0], -tv[1]];
    if (opts["with"]) tv = [-tv[0], -tv[1]];
    var trk = (opts["track_deg"] != nil) ? opts.track_deg : math.mod(math.atan2(tv[0], tv[1]) * R2D + 360.0, 360.0);
    var h = opts["h_ft"] or 125.0;
    var kt = opts["kt"] or 110.0;
    var z = ff_ground_at(sc, tp.e, tp.n);
    var tas = kt * kts_to_mps * math.sqrt(rho0 / air_density((z or 0.0) + h * 0.3048));
    var rx = {};  foreach (var k; ["mode", "volume_l", "interval_s", "doors"]) if (opts[k] != nil) rx[k] = opts[k];
    var aop = {};  foreach (var k; ["wind", "calm", "plume"]) if (opts[k] != nil) aop[k] = opts[k];
    #CLAUDE~ 0.32.2: the aim offset outward of the edge
    var off = (opts["offset_m"] != nil) ? opts.offset_m : 0.0;
    var best = (opts["offset"] != nil and opts.offset == "best");
    var r = ff_aim(sc, [tp.e + tp.ne * (best ? 0.0 : off), tp.n + tp.nn * (best ? 0.0 : off)], trk, h, tas, rx, aop);
    if (r == nil) { print("fire: drop test: the ground is not loaded along the run");  return nil; }
    if (best) {
        var r0 = r;  var p0 = ff_xy(sc, r0.lat, r0.lon);
        var top = nil;
        foreach (var o; FF_OFFSETS) {
            var ll = ff_ll(sc, p0[0] + tp.ne * o, p0[1] + tp.nn * o);
            var z = ff_ground_at(sc, p0[0] + tp.ne * o, p0[1] + tp.nn * o);
            if (z == nil) continue;
            var ro = {};  foreach (var k; keys(r0)) ro[k] = r0[k];
            ro.lat = ll.lat;  ro.lon = ll.lon;  ro.alt_ft = (z + (sc.fire["canopy_m"] or 0.0)) / 0.3048 + h;
            var d_ = ff_drop(sc, ro, aop);
            if (d_ == nil) continue;
            var s_ = ff_score(sc, d_, 1);
            if (top == nil or s_.held_m > top.held + 0.5 or (math.abs(s_.held_m - top.held) <= 0.5 and s_.useful_l > top.useful)) top = { off: o, r: ro, held: s_.held_m, useful: s_.useful_l };
        }
        if (top != nil) { r = top.r;  off = top.off; }
    }
    return { r: r, tp: tp, off: off, best: best, trk: trk, h: h, tas: tas, aop: aop };
};
var ff_drop_test = func(name, opts = nil) {
    var sc = ff_scenario(name);
    opts = opts or {};
    if (sc == nil) { print("fire: no scenario " ~ name);  return nil; }
    var pl = ff_drop_plan(sc, opts);   #CLAUDE~ 0.32.3
    if (pl == nil) return nil;
    var r = pl.r;  var off = pl.off;  var best = pl.best;  var aop = pl.aop;  var tp = pl.tp;
    var dop = { compare: 1, aimed: 1 };  foreach (var k; keys(aop)) dop[k] = aop[k];   #CLAUDE~ 0.32.3: aimed
    var dr = ff_drop(sc, r, dop);
    if (off != 0.0 or best) print(sprintf("fire: aimed %.0f m %s of the edge%s", math.abs(off), (off >= 0.0) ? "outward" : "inward", best ? ", the offset that holds the most" : ""));
    var s = ff_score(sc, dr);
    return { r: r, drop: dr, score: s, target: tp, offset_m: off };
};

#CLAUDE+ 0.32.3 ########################## the drop run ###########################
#CLAUDE+ ff_drop_run(name, opts): the fSim aircraft flies the drop ff_drop_test plans, and drops its water. The plan gives the release point and
#CLAUDE+ the track; the run is a course of three points made in memory: FINAL, FF_RUN_IN_M before the release point on the track, RELEASE, and
#CLAUDE+ EXIT, FF_RUN_OUT_M after it. It is flown with the terrain follower, its clearance set for each leg: FF_TRANSIT_FT to the final, from
#CLAUDE+ wherever the aircraft is, then the drop height over the ground, the trees' height added, along the final and on past the release; the
#CLAUDE+ follower's 6 deg descent brings it down within the final. Steering round high ground is off: the run is the line planned; and the
#CLAUDE+ follower's look to either side of the line is off, as the height is judged under the aircraft (on a 20 % cross-slope it held 33 ft high). As the
#CLAUDE+ aircraft passes the release point the doors open: the water falls from where the aircraft really is, at its real height, speed and
#CLAUDE+ track (ff_drop_now), scored at once, and its weight leaves as the doors empty, so the aircraft balloons. At EXIT the run ends and the
#CLAUDE+ aircraft climbs FF_EXIT_CLIMB_FT. opts: those of ff_drop_test, and fill 1 to load a full tank first. sc.run keeps the result.
#CLAUDE+ The final's length: long enough to be lined up and steady at the drop height, as scooper crews fly it; an estimate.
var FF_RUN_IN_M        = 2000.0;  # m
var FF_RUN_OUT_M       = 1500.0;  # m
var FF_TRANSIT_FT      = 300.0;   # ft    above the ground to the final, 175 ft above the drop height: the 6 deg descent takes 500 m
var FF_EXIT_CLIMB_FT   = 500.0;   # ft
var FF_RUN_POLL_S      = 0.05;    # s     the release watched this often
var ff_drop_run = func(name, opts = nil) {
    var sc = ff_scenario(name);
    opts = opts or {};
    if (sc == nil) { print("fire: no scenario " ~ name);  return nil; }
    var st = fS.state;
    if (st.manoeuvre != nil) { print("fire: drop run refused: a manoeuvre is flying");  return nil; }
    if (opts["fill"]) set_payload(ff_full_mass().water);
    if (MASS.payload_kg < 1.0) { print("fire: drop run refused: no water on board; set_payload, or fill: 1");  return nil; }
    var po = {};  foreach (var k; keys(opts)) po[k] = opts[k];
    po.volume_l = math.min(opts["volume_l"] or MASS.payload_kg, MASS.payload_kg);
    var pl = ff_drop_plan(sc, po);
    if (pl == nil) return nil;
    var r = pl.r;
    var R = ff_xy(sc, r.lat, r.lon);
    var u = [math.sin(pl.trk * D2R), math.cos(pl.trk * D2R)];
    var lin = ff_ll(sc, R[0] - u[0] * FF_RUN_IN_M, R[1] - u[1] * FF_RUN_IN_M);
    var lout = ff_ll(sc, R[0] + u[0] * FF_RUN_OUT_M, R[1] + u[1] * FF_RUN_OUT_M);
    var cnp_ft = (sc.fire["canopy_m"] or 0.0) / 0.3048;
    var hd = pl.h + cnp_ft;
    #CLAUDE+ the climb away: from the release height, empty, at 80 % of the climb gradient at the scoop flap, 15 m over the ground or the trees
    #CLAUDE+ beyond the release; if it does not clear, the run is refused: the drop may be flown the other way, with: 1, or from another point
    var gz0 = ff_ground_at(sc, R[0], R[1]);
    if (gz0 != nil) {
        var me = MASS.base_kg or perf_profile.mass_kg;
        var ce = ff_climb_gradient(gz0, me);
        #CLAUDE+ and no better than the published climb, at the run's speed, scaled by the weight: the CL-415 profile's model climbs twice as well
        #CLAUDE+ as its published 1375 ft/min, which is taken here as at the most weight
        var gr = ce.grad;
        if (perf_profile["climb_rate"] != nil)
            gr = math.min(gr, 0.9 * perf_profile.climb_rate * 0.00508 / math.max(pl.tas, 30.0) * (perf_profile["max_mass_kg"] or me) / me);
        ce.grad = gr;
        var z0 = gz0 + hd * 0.3048;
        for (var x = 50.0; x <= FF_RUN_OUT_M + 1500.0; x += 50.0) {
            var gz = ff_ground_at(sc, R[0] + u[0] * x, R[1] + u[1] * x);
            if (gz != nil and gz + (sc.fire["canopy_m"] or 0.0) + 15.0 > z0 + 0.8 * ce.grad * x) {
                print(sprintf("fire: drop run refused: the ground rises %.0f m in the %.0f m after the release; empty, the climb away at %.0f%% would not clear it. Try with: 1, or another point",
                              gz - gz0, x, 80.0 * ce.grad));
                return nil;
            }
        }
    }
    var nm = "drop run " ~ sc.name;
    var c = course_load("", { raw: [{ lat: lin.lat, lon: lin.lon, ele: nil, name: "FINAL" }, { lat: r.lat, lon: r.lon, ele: nil, name: "RELEASE" }, { lat: lout.lat, lon: lout.lon, ele: nil, name: "EXIT" }],
                              name: nm, speed_kt: pl.tas / kts_to_mps, alt_ref: "agl", alt_ft: hd });
    if (c == nil) { print("fire: drop run: the course could not be made; is the scenery loaded along it?");  return nil; }
    var run = { sc: sc.name, plan: pl, released: 0, result: nil, xte_m: nil, h_ft: nil, kias: nil, along_m: nil, done: 0 };
    sc.run = run;
    var tm = nil;
    var finish = func(self, m, outcome) {
        run.done = 1;  run.outcome = outcome;
        if (tm != nil) tm.stop();
        if (outcome == "completed") self.tgt_altitude_ft = self.alt_ft + FF_EXIT_CLIMB_FT;
        if (!run.released) print("fire: drop run " ~ outcome ~ " before the release point: no water dropped");
        else print(sprintf("fire: drop run %s; climbing away", outcome));
    };
    var m = start_manoeuvre(modelName, st, "course", { course: nm, on_finish: finish,
                            tf: { steer: 0, lateral_m: 0.0, hold_leg: 2, clear_leg: { "0": FF_TRANSIT_FT + cnp_ft, "1": hd, "2": hd } } });
    if (m == nil) { print("fire: drop run refused by the course");  return nil; }
    print(sprintf("fire: drop run on \"%s\": the %s, %.0f km final on %03.0f at %.0f ft above the %s, %.0f kt indicated; %s drop of %.0f L",
                  sc.name, (pl.tp.cls == "left" or pl.tp.cls == "right") ? pl.tp.cls ~ " flank" : pl.tp.cls, FF_RUN_IN_M / 1000.0, pl.trk, pl.h,
                  (cnp_ft > 0.0) ? "treetops" : "ground", opts["kt"] or 110.0, r["mode"] or "salvo", po.volume_l));
    #CLAUDE+ the release: the doors open as the aircraft crosses the line through the release point square to the track
    tm = maketimer(FF_RUN_POLL_S, func {
        if (run.released or run.done) return;
        var pos = own_position(st);
        var p = ff_xy(sc, pos.lat, pos.lon);
        var a = (p[0] - R[0]) * u[0] + (p[1] - R[1]) * u[1];
        if (a < 0.0) return;
        run.released = 1;
        run.xte_m = (p[0] - R[0]) * u[1] - (p[1] - R[1]) * u[0];
        run.along_m = a;
        var gz = ff_ground_at(sc, p[0], p[1]);
        run.h_ft = (gz == nil) ? nil : st.alt_ft - (gz + (sc.fire["canopy_m"] or 0.0)) / 0.3048;
        print(sprintf("fire: doors open %.0f m %s of the line%s", math.abs(run.xte_m), (run.xte_m >= 0.0) ? "right" : "left",
                      (run.h_ft == nil) ? "" : sprintf(", %.0f ft above the %s", run.h_ft, (cnp_ft > 0.0) ? "treetops" : "ground")));
        run.result = ff_drop_now(sc, { mode: r["mode"] or "salvo", interval_s: r["interval_s"], volume_l: po.volume_l, aimed: 1 });
    });
    tm.start();
    return run;
};

#CLAUDE+ ff_drop_now(name, opts): the fSim aircraft's water dropped from where it is: its position, track, true airspeed and climb now, the volume
#CLAUDE+ its payload holds, as litres of water (opts.volume_l less), mode as ff_drop. The water lands as ff_drop works out, scored at once; the
#CLAUDE+ payload goes as the doors empty, so the aircraft feels the weight leave.
var ff_drop_now = func(name, opts = nil) {
    var sc = ff_scenario(name);
    opts = opts or {};
    if (sc == nil) { print("fire: no scenario " ~ name);  return nil; }
    var st = fS.state;
    var pos = own_position(st);
    var wv = [st["wind_e"] or 0.0, st["wind_n"] or 0.0];
    var ae = st.v_east - wv[0];  var an = st.v_north - wv[1];
    var tas = math.sqrt(ae * ae + an * an + st.v_up * st.v_up);
    var vol = math.min(opts["volume_l"] or MASS.payload_kg, MASS.payload_kg);
    if (vol < 1.0) { print("fire: drop: no water on board");  return nil; }
    var r = { lat: pos.lat, lon: pos.lon, alt_ft: st.alt_ft, track_deg: math.mod(math.atan2(st.v_east, st.v_north) * R2D + 360.0, 360.0),
              tas_mps: tas, vz_mps: st.v_up, volume_l: vol, mode: opts["mode"] or "salvo", interval_s: opts["interval_s"] };
    var dr = ff_drop(sc, r, { compare: 1, aimed: opts["aimed"] or 0 });   #CLAUDE~ 0.32.3: aimed, from the drop run
    if (dr == nil) return nil;
    var s = (sc.perim != nil) ? ff_score(sc, dr) : nil;
    #CLAUDE+ the weight leaving, over the doors' time
    var nd = perf_profile["doors"] or FF_DOORS;  var tank = perf_profile["tank_l"] or FF_TANK_L;
    var Td = FF_DOOR_DRAIN_S * math.sqrt(math.max(vol / nd / (tank / nd), 0.01));
    var iv = r.interval_s or FF_TRAIL_S;
    var t_end = Td + ((r.mode == "trail") ? (nd - 1) * iv : ((r.mode == "split") ? iv : 0.0));
    var p_start = MASS.payload_kg;  var t0 = sim_time();
    var tm = nil;
    tm = maketimer(0.05, func {
        var t = sim_time() - t0;
        var f = math.clamp(t / t_end, 0.0, 1.0);
        set_payload(p_start - vol * f, 1);
        if (f >= 1.0) tm.stop();
    });
    tm.start();
    return { r: r, drop: dr, score: s };
};

#CLAUDE+ 0.32.0 ########################## the mass changing in flight ###########################
#CLAUDE+ The profile's mass_kg is the aircraft without payload: for the CL-415 empty with its crew and some fuel, no water. set_payload(kg) adds
#CLAUDE+ a payload, the water scooped, and fSim flies with the new mass at once: weight_N, the mass in the physics, the stall speed, the climb, the
#CLAUDE+ load the guidance can ask for, all follow it, as they read the mass where they need it. The wing and the drag do not change: C_D0, the
#CLAUDE+ lift curve and the stall angle were fixed at load from the profile's own mass and stay. A payload that would take the aircraft over the
#CLAUDE+ profile's max_mass_kg is cut to it, and said so unless quiet.
#CLAUDE+ The lift does not follow at once. When the weight changes in flight the wing still has its angle of attack: a CL-415 losing 6 t of
#CLAUDE+ water in a second and a half balloons, lift a third more than its new weight, until the pilot and the trim bring the nose down; scooping,
#CLAUDE+ the other way, it settles. So the angle of attack the old weight needed is kept as an excess, mass_dalpha_deg, added to what the
#CLAUDE+ manoeuvre asks for and dying away over MASS_TRIM_TAU_S (wind_axes_attitude). On the ground or on the water there is none.
var MASS = { base_kg: nil, payload_kg: 0.0 };
var MASS_TRIM_TAU_S = 1.5;   # s   the pilot's and the trim's time to take out the angle of attack the old weight needed: an estimate
var mass_base = func { if (MASS.base_kg == nil) MASS.base_kg = perf_profile.mass_kg;  return MASS.base_kg; };
var set_payload = func(kg, quiet = 0) {
    var st = fS.state;
    var base = mass_base();
    var mx = perf_profile["max_mass_kg"];
    kg = math.max(kg, 0.0);
    if (mx != nil and base + kg > mx + 0.01) {
        if (!quiet) print(sprintf("mass: %.0f kg of payload would take the aircraft to %.0f kg, over its %.0f kg maximum; %.0f kg taken", kg, base + kg, mx, mx - base));
        kg = mx - base;
    }
    var w_old = weight_N;
    MASS.payload_kg = kg;
    perf_profile.mass_kg = base + kg;
    weight_N = perf_profile.mass_kg * g;
    #CLAUDE+ the angle of attack the old weight needed, kept for a moment
    var v = (st["speed"] or 0.0) * kts_to_mps;
    if (!st["on_ground"] and v > 10.0 and st["wind_att"] != nil) {
        var qS = 0.5 * air_density(st.alt_ft * 0.3048) * v * v * perf_profile.wing_area_m2;
        st.mass_dalpha_deg = (st["mass_dalpha_deg"] or 0.0) + (w_old - weight_N) / (qS * cl_mult_now(st) * CL_ALPHA) * R2D;
    }
    return perf_profile.mass_kg;
};
var payload = func { return MASS.payload_kg; };
var mass_now = func { return perf_profile.mass_kg; };

#CLAUDE+ 0.28.1 ########################## pylon racing: the venues ###########################
#CLAUDE+ The Red Bull Air Race venues, Ascot left out, for stage 3: a point on each race site, the track's direction where it follows a river or
#CLAUDE+ a shore, and the courses made so far. The points are to about a kilometre, from the venues' maps and the sources in the research doc,
#CLAUDE+ enough to fly there and lay a course; Budapest and Kazan are closer. fSim.venues() lists them; fSim.venue_go(id) flies there.
#CLAUDE+ hdg is the direction a course's start runs, 0 where not known.
#CLAUDE+ 0.28.2: date, the last race day there, from the results pages (whel.de): venue_go sets FlightGear's clock to it. St Petersburg dropped.
var VENUES = {
    zeltweg:         { name: "Zeltweg / Spielberg, Red Bull Ring", country: "Austria",     lat: 47.2197, lon:  14.7647, hdg:   0, date: "2016-04-24", seasons: "2003, 2005, 2014-2016" },
    budapest:        { name: "Budapest, Danube",                   country: "Hungary",     lat: 47.5065, lon:  19.0430, hdg:   0, date: "2018-06-24", seasons: "2003-2010, 2015, 2017, 2018", course: "budapest.gpx" },
    kemble:          { name: "Kemble, Cotswold Airport",           country: "UK",          lat: 51.6681, lon:  -2.0569, hdg:   0, date: "2004-06-20", seasons: "2004" },
    reno:            { name: "Reno, Stead",                        country: "USA",         lat: 39.6680, lon: -119.8756, hdg:  0, date: "2004-09-18", seasons: "2004" },
    rotterdam:       { name: "Rotterdam, Maas",                    country: "Netherlands", lat: 51.9075, lon:   4.4880, hdg:  90, date: "2008-07-20", seasons: "2005, 2008" },
    cashel:          { name: "Rock of Cashel",                     country: "Ireland",     lat: 52.5200, lon:  -7.8906, hdg:   0, date: "2005-07-27", seasons: "2005" },
    longleat:        { name: "Longleat",                           country: "UK",          lat: 51.1862, lon:  -2.2765, hdg:   0, date: "2006-09-02", seasons: "2005, 2006" },
    san_francisco:   { name: "San Francisco Bay, off the Marina",  country: "USA",         lat: 37.8080, lon: -122.4480, hdg: 90, date: "2006-10-07", seasons: "2005, 2006", course: "san_francisco.gpx" },   #CLAUDE~ 0.28.6: its course
    abu_dhabi:       { name: "Abu Dhabi, Corniche",                country: "UAE",         lat: 24.4800, lon:  54.3300, hdg:  50, date: "2019-02-09", seasons: "2005-2010, 2014-2019" },
    perth:           { name: "Perth, Swan River",                  country: "Australia",   lat: -31.9620, lon: 115.8660, hdg: 60, date: "2010-04-18", seasons: "2006-2008, 2010" },
    berlin:          { name: "Berlin, Tempelhof Airport",          country: "Germany",     lat: 52.4730, lon:  13.4030, hdg:  90, date: "2006-05-27", seasons: "2006" },
    barcelona:       { name: "Barcelona, off Bogatell beach",      country: "Spain",       lat: 41.3930, lon:   2.2050, hdg:  45, date: "2009-10-04", seasons: "2006, 2009", course: "barcelona.gpx" },   #CLAUDE~ 0.28.6: its course
#CLAUDE-    st_petersburg:   { name: "St Petersburg, Neva",                country: "Russia",      lat: 59.9470, lon:  30.3150, hdg:  90, seasons: "2006" },   #CLAUDE- 0.28.2: not a venue: the 2006 results list no race there; the 2006 calendar of 0.28.1 was wrong
    istanbul:        { name: "Istanbul, Golden Horn",              country: "Turkey",      lat: 41.0250, lon:  28.9650, hdg: 300, date: "2007-06-02", seasons: "2006, 2007" },
    rio:             { name: "Rio de Janeiro, Botafogo",           country: "Brazil",      lat: -22.9450, lon: -43.1750, hdg:  0, date: "2010-05-09", seasons: "2007, 2010" },
    porto:           { name: "Porto / Gaia, Douro",                country: "Portugal",    lat: 41.1430, lon:  -8.6200, hdg: 270, date: "2017-09-03", seasons: "2007-2009, 2017" },
    interlaken:      { name: "Interlaken airfield",                country: "Switzerland", lat: 46.6760, lon:   7.8790, hdg: 45.8, date: "2007-07-15", seasons: "2007", course: "interlaken.gpx" },   #CLAUDE~ 0.28.6: its course and the course's direction
#CLAUDE-    london:          { name: "London, Thames by the O2",           country: "UK",          lat: 51.5030, lon:   0.0050, hdg:   0, date: "2008-08-03", seasons: "2007, 2008" },
    london:          { name: "London, Thames by the O2",           country: "UK",          lat: 51.5010, lon:  -0.0040, hdg:   0, date: "2008-08-03", seasons: "2007, 2008", course: "london.gpx" },   #CLAUDE~ 0.28.7: its course, and the point on Blackwall Reach, not on the O2
    monument_valley: { name: "Monument Valley",                    country: "USA",         lat: 36.9830, lon: -110.1000, hdg: 90, date: "2007-05-12", seasons: "2007", course: "monument_valley.gpx" },   #CLAUDE~ 0.28.6: its course and the course's direction
    #CLAUDE+ 0.30.0: not a race: the 105 Squadron Mosquito raid on Oslo, 25 September 1942, from landfall at Skudesnes over the mountains to Oslo and
    #CLAUDE+ out by Lista, flown with terrain following; kind "tf", the course loaded with copts; hour, local solar time, about 17:00 by the clock
    oslo_raid:       { name: "Oslo raid, 105 Sqn, Skudesnes to Lista", country: "Norway",    lat: 59.1450, lon:   5.2600, hdg: 69, date: "1942-09-25", seasons: "1942", hour: 15.5,
                       course: "oslo-mosquito-raid-1942-09-25.gpx", kind: "tf", copts: { from: "WP3", to: "WP9", ele: "ignore", speed_kt: 280, name: "Oslo raid" } },
    #CLAUDE+ 0.32.0: not a race: aerial firefighting, kind "fire", the scenario a GPX of the fire's edge and the water; the fire on the slopes west of
    #CLAUDE+ West Kelowna above Okanagan Lake, British Columbia, a valley of relief with a long lake beside it. The shapes are rough, to be drawn again
    #CLAUDE+ in gpx.studio on the map: the survey says if the water shape strays onto land. hour, local solar time, an afternoon in the fire season
    okanagan_fire:   { name: "Okanagan Lake, West Kelowna slopes", country: "Canada",    lat: 49.8650, lon: -119.5650, hdg: 270, date: "2023-08-18", seasons: "fire", hour: 15.0,
                       scenario: "okanagan_fire.gpx", kind: "fire", copts: { speed_kt: 150 } },
    san_diego:       { name: "San Diego Bay",                      country: "USA",         lat: 32.7160, lon: -117.1780, hdg:  0, date: "2017-04-16", seasons: "2007-2009, 2017" },
    detroit:         { name: "Detroit River, Detroit",             country: "USA",         lat: 42.3270, lon: -83.0420, hdg:  60, date: "2008-06-01", seasons: "2008" },
    windsor:         { name: "Detroit River, Windsor",             country: "Canada",      lat: 42.3190, lon: -83.0350, hdg:  60, date: "2010-06-06", seasons: "2009, 2010" },
    lausitz:         { name: "Lausitz, EuroSpeedway",              country: "Germany",     lat: 51.5325, lon:  13.9250, hdg:   0, date: "2017-09-17", seasons: "2010, 2016, 2017" },
    new_york:        { name: "New York, Hudson",                   country: "USA",         lat: 40.7050, lon: -74.0280, hdg:   0, date: "2010-06-20", seasons: "2010" },
    rovinj:          { name: "Rovinj",                             country: "Croatia",     lat: 45.0800, lon:  13.6350, hdg:   0, date: "2015-05-31", seasons: "2014, 2015" },
    putrajaya:       { name: "Putrajaya, lake",                    country: "Malaysia",    lat:  2.9350, lon: 101.6950, hdg:   0, date: "2014-05-18", seasons: "2014" },
    gdynia:          { name: "Gdynia",                             country: "Poland",      lat: 54.5200, lon:  18.5600, hdg:   0, date: "2014-07-27", seasons: "2014" },
    fort_worth:      { name: "Fort Worth, Texas Motor Speedway",   country: "USA",         lat: 33.0372, lon: -97.2811, hdg:   0, date: "2018-11-18", seasons: "2014, 2015, 2018" },
    las_vegas:       { name: "Las Vegas Motor Speedway",           country: "USA",         lat: 36.2723, lon: -115.0110, hdg:  0, date: "2015-10-18", seasons: "2014, 2015" },
    chiba:           { name: "Chiba, Makuhari beach",              country: "Japan",       lat: 35.6440, lon: 140.0360, hdg: 320, date: "2019-09-08", seasons: "2015-2019" },
    indianapolis:    { name: "Indianapolis Motor Speedway",        country: "USA",         lat: 39.7950, lon: -86.2350, hdg:   0, date: "2018-10-07", seasons: "2016-2018" },
    kazan:           { name: "Kazan, Kazanka River",               country: "Russia",      lat: 55.79806, lon: 49.09278, hdg:  0, date: "2019-06-16", seasons: "2017-2019" },
    cannes:          { name: "Cannes, the bay",                    country: "France",      lat: 43.5470, lon:   7.0280, hdg:  90, date: "2018-04-22", seasons: "2018", course: "cannes.gpx" },   #CLAUDE~ 0.28.6: its course
    wiener_neustadt: { name: "Wiener Neustadt Ost airfield",       country: "Austria",     lat: 47.8430, lon:  16.2600, hdg:   0, date: "2018-09-16", seasons: "2018" },
    zamardi:         { name: "Zamardi, Lake Balaton",              country: "Hungary",     lat: 46.8920, lon:  17.9500, hdg:  45, date: "2019-07-14", seasons: "2019" },
};

var venues = func {
    var ids = sort(keys(VENUES), cmp);
    foreach (var id; ids) {
        var v = VENUES[id];
#CLAUDE-        print(sprintf("%-16s %9.4f %10.4f  %-40s %-12s %s%s", id, v.lat, v.lon, v.name, v.country, v.seasons, (v["course"] != nil) ? "  course " ~ v.course : ""));
        print(sprintf("%-16s %9.4f %10.4f  %-40s %-12s %s  %s%s", id, v.lat, v.lon, v.name, v.country, v.date, v.seasons, (v["course"] != nil) ? "  course " ~ v.course : ""));   #CLAUDE~ 0.28.2: the date
    }
    return ids;
};

#CLAUDE+ venue_go: FlightGear's main aircraft, the UFO, to the venue, and the fSim aircraft placed to fly in.
#CLAUDE+ The UFO's position properties are written directly; the UFO takes them as they are, where a JSBSim or YASim aircraft's flight model would
#CLAUDE+ overwrite them, so mode "reposition" uses FlightGear's own reset through /sim/presets and fgcommand("reposition"), as its Location dialog
#CLAUDE+ does. Either way the scenery comes by itself: FlightGear's tile manager loads the tiles round the view, and TerraSync, if on, downloads
#CLAUDE+ those it does not have. Until they are in there is no ground, so the UFO waits VENUE_HIGH_FT up, and a timer asks geodinfo for the ground
#CLAUDE+ at the venue every VENUE_POLL_S, for up to VENUE_WAIT_S; when it answers, the UFO goes down to agl_ft and the fSim aircraft is placed
#CLAUDE+ back_m short of the venue along hdg, fsim_agl_ft up, heading hdg at speed_kt, under fSim's own control; any manoeuvre is ended first.
#CLAUDE+ opts: agl_ft 1000, mode "direct" or "reposition", fsim 1 to move the fSim aircraft, back_m 3000, fsim_agl_ft 500, speed_kt 180,
#CLAUDE+ course: a GPX path to race_load once there (a venue with a course: its file in VENUE_COURSE_DIR).
var VENUE_HIGH_FT    = 15000.0;   # ft  where the UFO waits for the scenery
var VENUE_POLL_S     = 0.5;       # s
var VENUE_WAIT_S     = 180.0;     # s   TerraSync can take minutes for a new area
#CLAUDE-var VENUE_COURSE_DIR = "";        # the folder of the venues' GPX files, ending in /; Rob to set
var VENUE_COURSE_DIR = "Courses/";        # the folder of the venues' GPX files, ending in /; Rob to set   #CLAUDE~ 0.28.3: Rob's "/Courses" as a path from fSim.nas's folder, his Nasal/Courses: course_load reads a leading / as the filesystem's root, and the file name is added straight after, so the folder needs its closing /
#CLAUDE+ 0.28.2: the clock, the scenery check and the race.
#CLAUDE+ time: "race" (default) sets FlightGear's clock to VENUE_HOUR local solar time on the venue's race date, opts.date ("YYYY-MM-DD") and
#CLAUDE+ opts.hour overriding; "keep" leaves it. FlightGear's time is the real time plus /sim/time/warp, s, so the warp is the target UTC less
#CLAUDE+ the real UTC now; local solar time is UTC plus the longitude / 15 h, so no time zone is needed, and the sun stands where it stood.
#CLAUDE+ The scenery: geodinfo's first answer can come from the sea-level ocean tile FlightGear makes where it has no terrain yet; TerraSync
#CLAUDE+ then brings the real tile, which the tile manager does not load over it (Rob's Porto at -1 ft, then 45 ft on a second visit). So the
#CLAUDE+ ground's material is printed, VENUE_TS_BUSY, a property true while TerraSync is downloading (Rob to name it), holds the wait while it
#CLAUDE+ is true, and reload: 1 asks the tile manager to reload once the ground is in, then reads the ground again (FlightGear's reinit
#CLAUDE+ command with subsystem VENUE_TILE_SUBSYSTEM, a name to confirm in FlightGear).
#CLAUDE+ fly: a hash of fly_race options; the venue's course is flown once the fSim aircraft is placed, so the race starts from there and not
#CLAUDE+ from wherever the aircraft was when venue_go was called.
var VENUE_HOUR = 14.0;               # h    local solar time set on arrival
#CLAUDE-var VENUE_TS_BUSY = "";              # property true while TerraSync downloads; "" not checked
#CLAUDE+ 0.28.3: Rob's dumps of /sim/terrasync at Rio show no flag for the download: busy stayed 0, and at the teleport pending-kbytes was 0 as
#CLAUDE+ the sync had not been queued yet; it started 0.06 s later, and the venue's tile was made an ocean tile 0.5 s before TerraSync reached
#CLAUDE+ its folder and was not loaded again after. So TerraSync counts as quiet when pending-kbytes is 0 and downloaded-kbytes and update-count
#CLAUDE+ have not changed for VENUE_TS_QUIET_S, and not before VENUE_TS_MIN_S after the teleport. If it downloaded anything while venue_go
#CLAUDE+ waited, a tile may be an ocean placeholder, so reload "auto" (the default) reloads the tiles; 1 always, 0 never. With TerraSync off
#CLAUDE+ (/sim/terrasync/enabled false) there is nothing to wait for.
var VENUE_TS_MIN_S   = 3.0;          # s    the least wait for TerraSync to take up the new place
var VENUE_TS_QUIET_S = 3.0;          # s    no change in its counts for this long: quiet
#CLAUDE+ 0.28.4: Rob's Budapest, its scenery already on disk, timed out after 180 s with the tiles loaded: TerraSync's counts never went quiet,
#CLAUDE+ whatever kept them moving. So once the ground answers, TerraSync is waited for VENUE_TS_MAX_S at most; and every VENUE_REPORT_S the
#CLAUDE+ wait prints what it is waiting for: the ground, and TerraSync's pending kB, downloaded kB, update count and the time since they changed.
var VENUE_TS_MAX_S   = 20.0;         # s    the longest wait for TerraSync once the ground is in
var VENUE_REPORT_S   = 15.0;         # s    the wait's report
#CLAUDE+ 0.28.5: Rob's survey at Cannes: the tile loaded at once, TerraSync quiet, and geodinfo at the venue's point gave nothing for 90 s and
#CLAUDE+ more (in 0.28.1 it answered at once, then likely from an ocean placeholder). So the ground is looked for in three places, the first
#CLAUDE+ to answer used: geodinfo at the point; geodinfo at VENUE_RING_M in eight directions round it, the lowest; and, from VENUE_GROUND_ALT_S
#CLAUDE+ after the teleport, /position/ground-elev-ft, FlightGear's own ground under its aircraft, which stands over the point. The report
#CLAUDE+ says what each gave.
var VENUE_RING_M        = 300.0;     # m
var VENUE_GROUND_ALT_S  = 10.0;      # s
#CLAUDE+ 0.28.3: the waits run on FlightGear's elapsed time, so they hold while the simulation is paused and keep pace with it
var venue_now = func { return getprop("/sim/time/elapsed-sec") or systime(); };
var venue_ts_counts = func {
    return [getprop("/sim/terrasync/pending-kbytes") or 0, getprop("/sim/terrasync/downloaded-kbytes") or 0, getprop("/sim/terrasync/update-count") or 0];
};
#CLAUDE- var VENUE_TILE_SUBSYSTEM = "tile-manager";
var VENUE_TILE_SUBSYSTEM = "scenery";   #CLAUDE~ 0.29.2: Rob's log: "Subsystem tile-manager not found"; FlightGear renamed it in 2017, and its Debug menu's Reload Scenery is reinit scenery
var VENUE_RELOAD_WAIT_S = 30.0;   #CLAUDE+ 0.29.2: s, the longest wait for /sim/sceneryloaded after the reload
#CLAUDE+ 0.29.1: the tiles the race needs, on disk. Rob's Cannes from an empty TerraSync folder: the race started over an empty tile, the ones
#CLAUDE+ round it loaded. Before its tile arrives FlightGear shows the place as plain sea, and geodinfo answers from it, so the ground was "in" at
#CLAUDE+ once; and TerraSync, busy with a new area, was given up on 20 s later. Now venue_go also waits, up to VENUE_WAIT_S, until the tile of each
#CLAUDE+ place it looks at, the venue, VENUE_TILE_RING_M round it and where the fSim aircraft starts, is in TerraSync's folder; or TerraSync's
#CLAUDE+ index for the tile's degree square says it has no terrain file, a tile of open sea. A tile that arrived during the wait reloads the tiles.
var VENUE_TILE_RING_M = 1500.0;      # m    the places round the venue whose tiles are waited for
#CLAUDE+ The tile at lat, lon, as FlightGear's SGBucket numbers it: { dir: "e000n40/e007n43", index: 3072352 }
var venue_tile = func(lat, lon) {
    var al = math.abs(lat);
    var span = (al >= 89.0) ? 12.0 : (al >= 86.0) ? 4.0 : (al >= 83.0) ? 2.0 : (al >= 76.0) ? 1.0 : (al >= 62.0) ? 0.5 : (al >= 22.0) ? 0.25 : 0.125;
    var by = math.floor(lat);  var y = int((lat - by) * 8.0);
    var bx = 0;  var x = 0;
    if (span <= 1.0) { bx = math.floor(lon);  x = int((lon - bx) / span); }
    else { bx = math.floor(math.floor((lon + 1e-11) / span) * span);  x = 0; }
    var idx = (bx + 180) * 16384 + (by + 90) * 64 + y * 8 + x;
    var dx = math.floor(bx / 10.0) * 10;  var dy = math.floor(by / 10.0) * 10;
    var ew = func(v) { return sprintf("%s%03d", (v >= 0) ? "e" : "w", math.abs(v)); };
    var ns = func(v) { return sprintf("%s%02d", (v >= 0) ? "n" : "s", math.abs(v)); };
    return { dir: ew(dx) ~ ns(dy) ~ "/" ~ ew(bx) ~ ns(by), index: idx };
};
#CLAUDE+ Tile t in TerraSync's folder: "in", its .stg there; "sea", the degree square's .dirindex there without it; "pending"; "unknown", no folder
var venue_tile_state = func(t) {
    var sd = getprop("/sim/terrasync/scenery-dir");
    if (sd == nil or sd == "") return "unknown";
    var base = sd ~ "/Terrain/" ~ t.dir ~ "/";
    var st_ = call(func { return io.stat(base ~ t.index ~ ".stg"); }, [], nil, nil, var e1 = []);
    if (!size(e1) and st_ != nil) return "in";
    var di = call(func { return (io.stat(base ~ ".dirindex") != nil) ? io.readfile(base ~ ".dirindex") : nil; }, [], nil, nil, var e2 = []);
    if (!size(e2) and di != nil and find(t.index ~ ".stg", di) < 0) return "sea";
    return "pending";
};

#CLAUDE+ 0.28.2: days from 1970-01-01 to the civil date y-m-d (H. Hinnant's days_from_civil).
var days_from_civil = func(y, mo, d) {
    y -= (mo <= 2) ? 1 : 0;
    var era = math.floor(y / 400);
    var yoe = y - era * 400;
    var mp = math.mod(mo + 9, 12);
    var doy = int((153 * mp + 2) / 5) + d - 1;
    var doe = yoe * 365 + int(yoe / 4) - int(yoe / 100) + doy;
    return era * 146097 + doe - 719468;
};

#CLAUDE+ 0.28.2: FlightGear's clock to hour local solar time on date "YYYY-MM-DD" at longitude lon; returns the warp, s.
#CLAUDE+ 0.30.1: FlightGear's warp is a 32-bit whole number of seconds, so it reaches back 68 years at most: Rob's Oslo raid, set for 1942,
#CLAUDE+ came out at 19 November 1958, the warp stuck at its least. A date further back is moved forward by whole leap cycles, 4 years at a time,
#CLAUDE+ to the first year in reach: the same day of the year in the same place in the leap cycle, so the sun stands as it stood within a minute.
#CLAUDE+ venue_clock_year holds the year used.
var venue_clock_year = nil;
var venue_clock = func(date, hour, lon) {
    var pt = split("-", date);
    var utc_h = hour - lon / 15.0;
    var y = num(pt[0]);
#CLAUDE-    var t = days_from_civil(num(pt[0]), num(pt[1]), num(pt[2])) * 86400.0 + utc_h * 3600.0;
    var now = systime();
    var t = days_from_civil(y, num(pt[1]), num(pt[2])) * 86400.0 + utc_h * 3600.0;   #CLAUDE~ 0.30.1
    while (t - now < -2147000000.0) { y += 4;  t = days_from_civil(y, num(pt[1]), num(pt[2])) * 86400.0 + utc_h * 3600.0; }   #CLAUDE+ 0.30.1
    venue_clock_year = y;                                              #CLAUDE+ 0.30.1
#CLAUDE-    var warp = int(t - systime());
    var warp = int(t - now);                                           #CLAUDE~ 0.30.1
    setprop("/sim/time/warp", warp);
    return warp;
};
var venue_timer = nil;
var venue_waiting = 0;        #CLAUDE+ 0.28.8: 1 while venue_go waits for the scenery
var venue_fly_after = nil;    #CLAUDE+ 0.28.8: a fly_race asked for meanwhile, { name, opts }
var venue_go = func(id, opts = nil) {
    opts = opts or {};
    var v = VENUES[id];
    if (v == nil) { print("venue: no venue \"" ~ id ~ "\"; fSim.venues() lists them");  return nil; }
    var agl = opts["agl_ft"] or 1000.0;
    var mode = opts["mode"] or "direct";
    if (mode == "direct" and (getprop("/sim/flight-model") or "ufo") != "ufo")
        print("venue: FlightGear's main aircraft flies with " ~ getprop("/sim/flight-model") ~ ", which may not take a new position written to it; mode \"reposition\" resets it there");
    if (mode == "reposition") {
        setprop("/sim/presets/airport-id", "");  setprop("/sim/presets/runway", "");  setprop("/sim/presets/parkpos", "");
        setprop("/sim/presets/offset-distance-nm", 0);  setprop("/sim/presets/onground", 0);
        setprop("/sim/presets/latitude-deg", v.lat);  setprop("/sim/presets/longitude-deg", v.lon);
        setprop("/sim/presets/altitude-ft", VENUE_HIGH_FT);  setprop("/sim/presets/heading-deg", v.hdg);
        fgcommand("reposition");
    } else {
        setprop("/position/latitude-deg", v.lat);  setprop("/position/longitude-deg", v.lon);  setprop("/position/altitude-ft", VENUE_HIGH_FT);
        setprop("/orientation/heading-deg", v.hdg);
    }
    print(sprintf("venue: %s, %s: %.4f %.4f; waiting for the scenery", v.name, v.country, v.lat, v.lon));
    #CLAUDE+ 0.28.6: FlightGear loads the scenery round the view, not round its aircraft. With the view on the fSim aircraft, left behind, Rob's
    #CLAUDE+ survey loaded at each venue only the tile under the UFO (for its own ground), and geodinfo found nothing anywhere: the tile manager
    #CLAUDE+ stayed at Marseille. So the wait switches to view 0, FlightGear's aircraft's, and puts the view back once the fSim aircraft is placed
    #CLAUDE+ at the venue; with fsim: 0 it stays on view 0, as going back would leave the venue. view: "keep" leaves the view alone.
    var view_prev = nil;
    if ((opts["view"] or "") != "keep") {
        view_prev = getprop("/sim/current-view/view-number-raw");
        if (view_prev == nil) view_prev = getprop("/sim/current-view/view-number");
        if (view_prev != nil and view_prev != 0) view.setViewByIndex(0);
    }
    var t0 = venue_now();   #CLAUDE~ 0.28.3: FlightGear's elapsed time, was systime()
    var reloaded = 0;                                                 #CLAUDE+ 0.28.2
    var ts_on = getprop("/sim/terrasync/enabled") ? 1 : 0;            #CLAUDE+ 0.28.3: TerraSync's counts at the teleport, and when they last changed
    var ts0 = venue_ts_counts();  var ts_last = ts0;  var ts_t = venue_now();
    var t_ground = nil;  var t_rep = venue_now();
    var t_reload = nil;                                                #CLAUDE+ 0.29.2: when the tiles were reloaded
    #CLAUDE+ 0.29.1: the tiles to wait for, and which of them were not yet on disk
    var tiles = [];  var tkeys = {};
    var back0 = opts["back_m"] or 3000.0;  var hb = (v.hdg + 180.0) * D2R;
    foreach (var off; [[0.0, 0.0], [VENUE_TILE_RING_M, 0.0], [-VENUE_TILE_RING_M, 0.0], [0.0, VENUE_TILE_RING_M], [0.0, -VENUE_TILE_RING_M],
                       [back0 * math.sin(hb), back0 * math.cos(hb)]]) {
        var ll0 = lat_lon_at(v.lat, v.lon, off[0], off[1]);
        var tl = venue_tile(ll0.lat, ll0.lon);
        if (!contains(tkeys, tl.index ~ "")) { tkeys[tl.index ~ ""] = 1;  append(tiles, tl); }
    }
    var tiles_new = {};
    if (ts_on) foreach (var tl; tiles) if (venue_tile_state(tl) == "pending") tiles_new[tl.index ~ ""] = 1;                  #CLAUDE+ 0.28.4: when the ground first answered; the last report
    var tick = func {
        var gi = geodinfo(v.lat, v.lon);
        #CLAUDE+ 0.28.5: else the ring round the point, else FlightGear's ground under its aircraft
        var g_src = "geodinfo at the venue";
        if (gi == nil or gi[0] == nil) {
            var rmin = nil;
            for (var a = 0; a < 360; a += 45) {
                var ll = lat_lon_at(v.lat, v.lon, VENUE_RING_M * math.sin(a * D2R), VENUE_RING_M * math.cos(a * D2R));
                var gr = geodinfo(ll.lat, ll.lon);
                if (gr != nil and gr[0] != nil and (rmin == nil or gr[0] < rmin[0])) rmin = gr;
            }
            gi = rmin;  g_src = sprintf("the lowest %.0f m round the venue, geodinfo giving nothing at it", VENUE_RING_M);
        }
        if ((gi == nil or gi[0] == nil) and venue_now() - t0 >= VENUE_GROUND_ALT_S and mode != "reposition") {
            var gef = getprop("/position/ground-elev-ft");
            if (gef != nil) { gi = [gef * 0.3048, nil];  g_src = "FlightGear's ground under its aircraft, geodinfo giving nothing"; }
        }
#CLAUDE-        if (VENUE_TS_BUSY != "" and getprop(VENUE_TS_BUSY)) gi = nil;   #CLAUDE+ 0.28.2: TerraSync still downloading
#CLAUDE-        if (ts_on) {                                                  #CLAUDE+ 0.28.3: wait for TerraSync to go quiet
#CLAUDE-            var tc = venue_ts_counts();
#CLAUDE-            if (tc[0] != ts_last[0] or tc[1] != ts_last[1] or tc[2] != ts_last[2]) { ts_last = tc;  ts_t = venue_now(); }
#CLAUDE-            if (venue_now() - t0 < VENUE_TS_MIN_S or tc[0] > 0 or venue_now() - ts_t < VENUE_TS_QUIET_S) gi = nil;
#CLAUDE-        }
#CLAUDE-        if (gi == nil or gi[0] == nil) {
#CLAUDE-            if (venue_now() - t0 > (opts["wait_s"] or VENUE_WAIT_S)) { venue_timer.stop();  print("venue: no scenery at " ~ id ~ " after " ~ int(venue_now() - t0) ~ " s: is TerraSync on?"); }
#CLAUDE-            return;
#CLAUDE-        }
        #CLAUDE~ 0.28.4: the ground first; then TerraSync quiet, or VENUE_TS_MAX_S since the ground answered
        var now = venue_now();
        var g_ok = (gi != nil and gi[0] != nil);
        if (g_ok and t_ground == nil) t_ground = now;
        var tc = venue_ts_counts();
        if (tc[0] != ts_last[0] or tc[1] != ts_last[1] or tc[2] != ts_last[2]) { ts_last = tc;  ts_t = now; }
        var ts_quiet = !ts_on or (now - t0 >= VENUE_TS_MIN_S and tc[0] <= 0 and now - ts_t >= VENUE_TS_QUIET_S);
        var ts_done = ts_quiet or (t_ground != nil and now - t_ground >= VENUE_TS_MAX_S);
        #CLAUDE+ 0.29.1: every tile on disk, or known to be open sea
        var t_in = 0;  var t_pend = [];
        foreach (var tl; tiles) { var ts_ = ts_on ? venue_tile_state(tl) : "unknown";  if (ts_ == "pending") append(t_pend, tl.index ~ "");  else t_in += 1; }
        var tiles_ok = !size(t_pend);
#CLAUDE-        if (!g_ok or !ts_done) {
        if (!g_ok or !ts_done or !tiles_ok) {                            #CLAUDE~ 0.29.1: and the tiles
            if (now - t_rep >= VENUE_REPORT_S) {
                t_rep = now;
                var gp = geodinfo(v.lat, v.lon);                     #CLAUDE+ 0.28.5: what each ground source gives
                print(sprintf("venue: waiting %.0f s: ground %s (geodinfo at the venue %s, FlightGear's ground under its aircraft %s ft); TerraSync %s, pending %d kB, downloaded %d kB, %d updates, last change %.0f s ago",
                              now - t0, g_ok ? "in" : "not yet", (gp != nil and gp[0] != nil) ? sprintf("%.1f m", gp[0]) : "nothing",
                              (getprop("/position/ground-elev-ft") != nil) ? sprintf("%.0f", getprop("/position/ground-elev-ft")) : "none",
                              ts_on ? "on" : "off", tc[0], tc[1] - ts0[1], tc[2] - ts0[2], now - ts_t));
                if (!tiles_ok) print(sprintf("venue: tiles on disk %d of %d; waiting for %s", t_in, size(tiles), string.join(", ", t_pend)));   #CLAUDE+ 0.29.1
            }
            if (now - t0 > (opts["wait_s"] or VENUE_WAIT_S)) {
                venue_timer.stop();
                venue_waiting = 0;                                       #CLAUDE+ 0.28.8
                if (venue_fly_after != nil) { print("race \"" ~ venue_fly_after.name ~ "\" not started: no scenery at the venue");  venue_fly_after = nil; }   #CLAUDE+ 0.28.8
                if (view_prev != nil and view_prev != 0) view.setViewByIndex(view_prev);   #CLAUDE+ 0.28.6
                print(sprintf("venue: no scenery at %s after %d s: the ground %s, TerraSync pending %d kB%s", id, now - t0, g_ok ? "in" : "never answered", tc[0],
                              size(t_pend) ? ", tiles not on disk " ~ string.join(", ", t_pend) : ""));   #CLAUDE~ 0.29.1: the tiles
            }
            return;
        }
        if (!ts_quiet) print(sprintf("venue: TerraSync not quiet %.0f s after the ground answered (pending %d kB, last change %.0f s ago); going on", now - t_ground, tc[0], now - ts_t));
        #CLAUDE+ 0.28.2: reload: once the ground is in, the tile manager reloads, and the ground is read again on the next poll
#CLAUDE-        if (opts["reload"] and !reloaded) {
        var rl = (opts["reload"] != nil) ? opts.reload : "auto";      #CLAUDE+ 0.28.3: auto: if TerraSync downloaded while waiting
        var dl = ts_on ? (venue_ts_counts()[1] - ts0[1]) : 0;
#CLAUDE-        var t_arr = 0;  foreach (var k; keys(tiles_new)) t_arr += 1;     #CLAUDE+ 0.29.1: tiles that arrived during the wait
        #CLAUDE+ 0.29.3: only a tile with terrain that arrived during the wait needs the reload. Rob's logs show FlightGear building the tile under
        #CLAUDE+ its aircraft at once, as plain sea if its file is not there, a moment before TerraSync starts on its square; the tiles round it it
        #CLAUDE+ holds back until their square is in. A tile that turned out to be open sea was right as built, and TerraSync's downloads alone,
        #CLAUDE+ objects and models, need no reload: each reload costs seconds and FlightGear's splash screen. Where the tiles cannot be checked,
        #CLAUDE+ no TerraSync folder, a download still reloads as before
        var t_arr = 0;  foreach (var tl; tiles) if (tiles_new[tl.index ~ ""] and venue_tile_state(tl) == "in") t_arr += 1;
        var tiles_known = ts_on and getprop("/sim/terrasync/scenery-dir") != nil and getprop("/sim/terrasync/scenery-dir") != "";
#CLAUDE-        if (!reloaded and (rl == 1 or (rl == "auto" and dl > 0))) {   #CLAUDE~ 0.28.3
#CLAUDE-        if (!reloaded and (rl == 1 or (rl == "auto" and (dl > 0 or t_arr > 0)))) {   #CLAUDE~ 0.29.1: or a tile arrived
        if (!reloaded and (rl == 1 or (rl == "auto" and (t_arr > 0 or (!tiles_known and dl > 0))))) {   #CLAUDE~ 0.29.3: a tile with terrain arrived
            reloaded = 1;
            var okc = fgcommand("reinit", props.Node.new({ subsystem: VENUE_TILE_SUBSYSTEM }));
            if (!okc) okc = fgcommand("tile-cache-reload");              #CLAUDE+ 0.29.2: FlightGear 2024's own command, should the reinit fail
            t_reload = now;                                              #CLAUDE+ 0.29.2
#CLAUDE-            print("venue: scenery in after " ~ int(venue_now() - t0) ~ " s; reloading the tiles");
            print(sprintf("venue: scenery in after %d s, TerraSync brought %d kB and %d tile%s; reloading the tiles (%s)", venue_now() - t0, dl, t_arr, (t_arr == 1) ? "" : "s", okc ? "done" : "the command failed"));   #CLAUDE~ 0.29.1: and the tiles
            return;
        }
        #CLAUDE+ 0.29.2: after the reload, the tiles loaded again before going on: FlightGear sets /sim/sceneryloaded false while it reloads
        var sl_ = getprop("/sim/sceneryloaded");
        if (t_reload != nil and sl_ != nil and !sl_ and now - t_reload < VENUE_RELOAD_WAIT_S) {
            if (now - t_rep >= VENUE_REPORT_S) { t_rep = now;  print(sprintf("venue: waiting %.0f s for the tiles to load again", now - t_reload)); }
            return;
        }
        venue_timer.stop();
        venue_waiting = 0;                                               #CLAUDE+ 0.28.8
        var gft = gi[0] * 3.28084;
        var mat = (gi[1] != nil and gi[1]["names"] != nil and size(gi[1].names)) ? gi[1].names[0] : "unknown";   #CLAUDE+ 0.28.2
#CLAUDE-        print(sprintf("venue: scenery in after %.0f s; the ground at the venue %s", venue_now() - t0, mat));   #CLAUDE+ 0.28.2
        print(sprintf("venue: scenery in after %.0f s; the ground from %s, %s", venue_now() - t0, g_src, mat));   #CLAUDE~ 0.28.5: and where from
        if ((opts["time"] or "race") == "race") {                     #CLAUDE+ 0.28.2: the clock
            var dt_ = opts["date"] or v["date"];
#CLAUDE-            var hr = (opts["hour"] != nil) ? opts.hour : VENUE_HOUR;
            var hr = (opts["hour"] != nil) ? opts.hour : ((v["hour"] != nil) ? v.hour : VENUE_HOUR);   #CLAUDE~ 0.30.0: a venue's own hour
#CLAUDE-            if (dt_ != nil) { var wp = venue_clock(dt_, hr, v.lon);  print(sprintf("venue: clock set to %s, %05.2f local solar time (warp %d s)", dt_, hr, wp)); }
            if (dt_ != nil) {                                          #CLAUDE~ 0.30.1: and the year used, where FlightGear's clock cannot reach the date's
                var wp = venue_clock(dt_, hr, v.lon);
                var yd = num(split("-", dt_)[0]);
                print(sprintf("venue: clock set to %s, %05.2f local solar time (warp %d s)%s", dt_, hr, wp,
                              (venue_clock_year != yd) ? sprintf("; FlightGear's clock reaches back only 68 years, so %d, the same day and sun", venue_clock_year) : ""));
            }
        }
        if (mode != "reposition") setprop("/position/altitude-ft", gft + agl);
        var msg = sprintf("venue: %s ground %.0f ft; FlightGear's aircraft %.0f ft above it", id, gft, agl);
        if (opts["fsim"] == nil or opts.fsim) {
            var st = fS.state;
            if (st.manoeuvre != nil) abort_manoeuvre();
            var back = opts["back_m"] or 3000.0;
            var h = (v.hdg + 180.0) * D2R;
            var ll = lat_lon_at(v.lat, v.lon, back * math.sin(h), back * math.cos(h));
            var alt = gft + (opts["fsim_agl_ft"] or 500.0);
#CLAUDE-            var spd = opts["speed_kt"] or 180.0;
            var spd = opts["speed_kt"] or (v["copts"] != nil ? v.copts["speed_kt"] : nil) or 180.0;   #CLAUDE~ 0.30.0: a terrain-following venue's speed
            series_reset_state({ auto_throttle: 1 }, { lat: ll.lat, lon: ll.lon, alt_ft: alt, hdg: v.hdg, speed_kt: spd, throttle: 0.6 });
            st.tgt_altitude_ft = alt;  st.tgt_heading = v.hdg;  st.tgt_speed = spd;
            msg ~= sprintf("; the fSim aircraft %.0f m short of it, %.0f ft, heading %03d", back, alt, v.hdg);
        }
        print(msg);
        var cpath = opts["course"] or ((v["course"] != nil) ? VENUE_COURSE_DIR ~ v.course : nil);
#CLAUDE-        if (cpath != nil) {
        if (cpath != nil and v["kind"] == "tf") {                    #CLAUDE+ 0.30.0: a terrain-following venue: the course, not a race
            var co = course_load(cpath, opts["course_opts"] or v["copts"] or {});
            if (co != nil and opts["fly"] != nil) {
                var fo = {};  foreach (var k; keys(opts.fly)) fo[k] = opts.fly[k];
                if (fo["tf"] == nil) fo.tf = {};
                print("venue: course \"" ~ co.name ~ "\" loaded; flying it, following the terrain");
                fly_course(co.name, fo);
            }
            elsif (co != nil and venue_fly_after == nil) print("venue: course \"" ~ co.name ~ "\" loaded; fSim.fly_course(\"" ~ co.name ~ "\", { tf: {} }) to fly it");
        }
        elsif (cpath != nil) {                                         #CLAUDE~ 0.30.0: a race venue, as before
            var c = race_load(cpath, opts["race"] or {});
#CLAUDE-            if (c != nil) print("venue: course \"" ~ c.name ~ "\" loaded; fSim.fly_race(\"" ~ c.name ~ "\") to fly it");
            if (c != nil and opts["fly"] != nil) { print("venue: course \"" ~ c.name ~ "\" loaded; flying it");  fly_race(c.name, opts.fly); }   #CLAUDE+ 0.28.2: fly
            elsif (c != nil and venue_fly_after == nil) print("venue: course \"" ~ c.name ~ "\" loaded; fSim.fly_race(\"" ~ c.name ~ "\") to fly it");   #CLAUDE~ 0.28.8: unless a race waits
        }
        #CLAUDE+ 0.32.0: a firefighting venue: its scenario loaded and surveyed once the scenery over the fire and the water is in
        if (v["kind"] == "fire") {
            var sp = opts["scenario"] or ((v["scenario"] != nil) ? VENUE_COURSE_DIR ~ v.scenario : nil);
            var sc_ = (sp != nil) ? ff_load(sp, v["fopts"] or {}) : nil;
            if (sc_ != nil) ff_survey_wait(sc_, opts["fire_then"]);
        }
        #CLAUDE+ 0.28.8: the race asked for while waiting
        if (venue_fly_after != nil and opts["fly"] == nil) {
            var vf = venue_fly_after;  venue_fly_after = nil;
            print("venue: starting the race \"" ~ vf.name ~ "\" asked for while waiting");
#CLAUDE-            fly_race(vf.name, vf.opts);
            if (vf["course"]) fly_course(vf.name, vf.opts);  else fly_race(vf.name, vf.opts);   #CLAUDE~ 0.30.0: or a course
        }
        venue_fly_after = nil;
        #CLAUDE+ 0.28.6: the view back, if the fSim aircraft is here to be seen
        if (view_prev != nil and view_prev != 0 and (opts["fsim"] == nil or opts.fsim)) view.setViewByIndex(view_prev);
        if (opts["then"] != nil) opts.then(v);                       #CLAUDE+ 0.28.4: then, a function of the venue, once there
    };
    #CLAUDE+ its own timer, not one of fSim's: it stops itself when the scenery is in or after wait_s, and an aircraft switch's count of
    #CLAUDE+ fSim's timers stays as it was
    if (venue_timer != nil) venue_timer.stop();
    venue_waiting = 1;  venue_fly_after = nil;                         #CLAUDE+ 0.28.8
    venue_timer = maketimer(VENUE_POLL_S, tick);
    venue_timer.start();
    return v;
};

#CLAUDE+ 0.28.2: water_scan, for laying a course on a river, a lake or a shore from FlightGear's own scenery. Rows of geodinfo samples, rows
#CLAUDE+ from lat0 to lat1, each from lon0 to lon1 every step_m metres. In each row the water's level is the lowest ground found; the water is
#CLAUDE+ where the ground is within tol_m of it. Each row prints its water spans, west to east, with their width and middle, the material at the
#CLAUDE+ widest span's middle. A short gap between two spans is something standing in the water more than tol_m above it: a moored boat, a
#CLAUDE+ pontoon, a bridge pier. At Budapest the Pest-side pylons stood on ground 2-6 m above the water. The rows come back as a vector:
#CLAUDE+ { lat, level_m, spans: [{ lon0, lon1, mid, width_m }], material }, the spans west to east. Run it where the scenery is loaded: a row
#CLAUDE+ with any sample not loaded is skipped and said so.
var water_scan = func(lat0, lat1, rows, lon0, lon1, step_m = 5.0, tol_m = 1.0) {
    var out = [];
    var mlon = m_per_deg_lat * math.cos(0.5 * (lat0 + lat1) * D2R);
    var n = math.max(int((lon1 - lon0) * mlon / step_m), 1);
    for (var r = 0; r < math.max(rows, 1); r += 1) {
        var lat = (rows > 1) ? lat0 + (lat1 - lat0) * r / (rows - 1) : lat0;
        #CLAUDE~ 0.28.6: a sample geodinfo gives nothing for is left out, not the whole row: Rob's London scan, across the 0 deg meridian and
        #CLAUDE~ so two tiles, lost every row; a row is skipped only if no sample answered, and the missing ones are counted
        var el = [];  var miss = 0;
        for (var i = 0; i <= n; i += 1) {
            var gi = geodinfo(lat, lon0 + (lon1 - lon0) * i / n);
            if (gi == nil or gi[0] == nil) { miss += 1;  append(el, nil); }
            else append(el, gi[0]);
        }
        if (miss > n) { print(sprintf("water_scan %.5f: the scenery is not loaded here", lat));  continue; }
        var lv = nil;  foreach (var e; el) if (e != nil and (lv == nil or e < lv)) lv = e;
        var spans = [];  var i0 = -1;
        for (var i = 0; i <= n + 1; i += 1) {
            var w = (i <= n and el[i] != nil and el[i] <= lv + tol_m);   #CLAUDE~ 0.28.6: a missing sample is not water
            if (w and i0 < 0) i0 = i;
            if (!w and i0 >= 0) {
                var a = lon0 + (lon1 - lon0) * i0 / n;  var b = lon0 + (lon1 - lon0) * (i - 1) / n;
                append(spans, { lon0: a, lon1: b, mid: 0.5 * (a + b), width_m: (b - a) * mlon, i0: i0, i1: i - 1 });
                i0 = -1;
            }
        }
        var wide = nil;  foreach (var sp; spans) if (wide == nil or sp.width_m > wide.width_m) wide = sp;
        var txt = "";
        foreach (var sp; spans) txt ~= sprintf(" %.5f-%.5f (%.0f m, middle %.5f)", sp.lon0, sp.lon1, sp.width_m, sp.mid);
        var mat = "";
        if (wide != nil) {
            var gm = geodinfo(lat, wide.mid);
            mat = (gm != nil and gm[1] != nil and gm[1]["names"] != nil and size(gm[1].names)) ? gm[1].names[0] : "";
        }
#CLAUDE-        print(sprintf("water_scan %.5f: water at %.1f m%s%s", lat, lv, txt, (mat != "") ? "; " ~ mat ~ " mid-river" : ""));
        print(sprintf("water_scan %.5f: water at %.1f m%s%s%s", lat, lv, txt, (mat != "") ? "; " ~ mat ~ " mid-river" : "",
                      miss ? sprintf("; %d of %d samples not loaded", miss, n + 1) : ""));   #CLAUDE~ 0.28.6: the missing samples
        append(out, { lat: lat, level_m: lv, spans: spans, material: mat, missing: miss });   #CLAUDE~ 0.28.6: missing
    }
    return out;
};

#CLAUDE+ 0.28.4: ground_grid, the scenery's heights on a grid, for a course over land: rows from lat0 (south) to lat1, cols from lon0 to lon1,
#CLAUDE+ each row printed north first as heights in m, "-" where the scenery is not loaded, with the material at the middle.
var ground_grid = func(lat0, lat1, rows, lon0, lon1, cols) {
    var out = [];
    for (var r = math.max(rows, 1) - 1; r >= 0; r -= 1) {
        var lat = (rows > 1) ? lat0 + (lat1 - lat0) * r / (rows - 1) : lat0;
        var line = sprintf("ground_grid %.5f:", lat);  var row = [];
        for (var k = 0; k < math.max(cols, 1); k += 1) {
            var lon = (cols > 1) ? lon0 + (lon1 - lon0) * k / (cols - 1) : lon0;
            var gi = geodinfo(lat, lon);
            if (gi == nil or gi[0] == nil) { line ~= "     -";  append(row, nil); }
            else { line ~= sprintf(" %5.0f", gi[0]);  append(row, gi[0]); }
        }
        print(line);
        append(out, { lat: lat, h: row });
    }
    var gm = geodinfo(0.5 * (lat0 + lat1), 0.5 * (lon0 + lon1));
    print(sprintf("ground_grid: lon %.5f to %.5f in %d columns; the middle is %s", lon0, lon1, cols,
                  (gm != nil and gm[1] != nil and gm[1]["names"] != nil and size(gm[1].names)) ? gm[1].names[0] : "unknown"));
    return out;
};

#CLAUDE+ 0.28.4: survey, the scenery at several venues in one run, for laying their courses: each item { venue, scan: [lat0, lat1, rows, lon0,
#CLAUDE+ lon1, step_m], grid: [lat0, lat1, rows, lon0, lon1, cols], airport: "ICAO" }, any of the last three; venue_go takes FlightGear's aircraft
#CLAUDE+ to each in turn (fsim: 0, the fSim aircraft left where it is) and, once the scenery is in, runs the scan, the grid and prints the
#CLAUDE+ airport's runways, then goes on to the next. SURVEY_RECT, Rob's six next venues; fSim.survey() runs it.
var SURVEY_RECT = [
    { venue: "cannes",          scan: [43.5380, 43.5520, 15, 7.0050, 7.0450, 10] },
    { venue: "interlaken",      airport: "LSMI", grid: [46.6650, 46.6870, 12, 7.8600, 7.9000, 16] },
    { venue: "london",          scan: [51.4950, 51.5120, 18, -0.0250, 0.0250, 10] },
    { venue: "barcelona",       scan: [41.3830, 41.4010, 19, 2.1850, 2.2200, 10] },
    { venue: "san_francisco",   scan: [37.8020, 37.8160, 15, -122.4600, -122.4150, 10] },
    { venue: "monument_valley", grid: [36.9600, 37.0100, 16, -110.1400, -110.0600, 21] },
];
var survey = func(items = nil, k = 0, view_prev = nil) {   #CLAUDE~ 0.28.6: view_prev
    items = items or SURVEY_RECT;
    if (k == 0) {                                                     #CLAUDE+ 0.28.6: on view 0 throughout, the first view back at the end
        view_prev = getprop("/sim/current-view/view-number-raw");
        if (view_prev == nil) view_prev = getprop("/sim/current-view/view-number");
        if (view_prev != nil and view_prev != 0) view.setViewByIndex(0);
    }
    if (k >= size(items)) {
        print("survey: done, " ~ size(items) ~ " venues");
        if (view_prev != nil and view_prev != 0) view.setViewByIndex(view_prev);   #CLAUDE+ 0.28.6
        return;
    }
    var it = items[k];
    print(sprintf("survey %d of %d: %s", k + 1, size(items), it.venue));
    venue_go(it.venue, { fsim: 0, time: "keep", view: "keep", then: func(v) {   #CLAUDE~ 0.28.6: view keep
        if (it["scan"] != nil) { var a = it.scan;  water_scan(a[0], a[1], a[2], a[3], a[4], a[5], 1.0); }
        if (it["grid"] != nil) { var b = it.grid;  ground_grid(b[0], b[1], b[2], b[3], b[4], b[5]); }
        if (it["airport"] != nil) {
            var ap = airportinfo(it.airport);
            if (ap == nil) print("survey: no airport " ~ it.airport);
            else foreach (var rid; sort(keys(ap.runways), cmp)) {
                var rw = ap.runways[rid];
                print(sprintf("survey: %s runway %s: threshold %.6f %.6f, heading %.1f, %.0f m long, %.0f m wide", it.airport, rid, rw.lat, rw.lon, rw.heading, rw.length, rw.width or 0));
            }
        }
        survey(items, k + 1, view_prev);                              #CLAUDE~ 0.28.6: view_prev
    } });
};

#CLAUDE+ 0.28.0: the gate number the aircraft is at or flying to, for a DNF or DQ's reason.
var race_gate_near = func(m) {
    var rp = m.race;
    return rp.gp[rp.seq[math.min(m.q, size(rp.seq) - 1)]].g.n;
};

#CLAUDE+ 0.28.0: a penalty not tied to a gate crossing, logged against the gate being flown to.
var race_penalty = func(m, kind, sec, why) {
    var gn = race_gate_near(m);
    append(m.pens, { gate: m.q, n: gn, kind: kind, s: sec, why: why });
    print(sprintf("race: penalty %s +%.0f s near gate %d: %s", kind, sec, gn, why));
};

#CLAUDE+ 0.28.0: the safety rules, each tick between the start and the finish; 1 when the run has been stopped. f is the next gate's crossing,
#CLAUDE+ p the position, h_m the height above that gate's ground, n the load, sv the distance along the gate's direction, negative before it.
var race_safety = func(self, m, f, p, h_m, n, sv) {
    if (m.t_start == nil) return 0;
    var gn = f.g.n;
    #CLAUDE+ 0.28.3: from the gate before a bridge to the gate after it, the 15 m and pull-up rules are not judged
    var rp_ = m.race;
    var by_bridge = (f.g.type == "bridge") or (m.q > 0 and rp_.gp[rp_.seq[m.q - 1]].g.type == "bridge");
    if (!by_bridge) m.h_min = math.min(m.h_min, h_m);
    if (!by_bridge and h_m < RACE_LOW_BETWEEN_M) { race_stop(self, m, "dq", sprintf("gate %d: %.1f m above the ground, below %.0f m between the gates", gn, h_m, RACE_LOW_BETWEEN_M));  return 1; }
    #CLAUDE+ the pull-up: from a descent at sink w and speed v, a pull at RACE_G on a circle of radius v^2 / (g (RACE_G - 1)) loses r (1 - cos th),
    #CLAUDE+ th the path angle below the horizon
    var v = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north + self.v_up * self.v_up);
    if (!by_bridge and self.v_up < 0.0 and v > 1.0) {   #CLAUDE~ 0.28.3: not by a bridge
        var th = math.asin(math.clamp(-self.v_up / v, 0.0, 1.0));
        var gp = (RACE_PULLUP_G != nil) ? RACE_PULLUP_G : RACE_G;
        var r = v * v / (g * math.max(gp - 1.0, 0.1));
        var bottom = h_m - r * (1.0 - math.cos(th));
        if (bottom < RACE_PULLUP_MIN_M) { race_stop(self, m, "dq", sprintf("gate %d: close-to-ground pull-up from a descent: %.0f deg down at %.1f m, a %.1f g pull bottoms at %.1f m", gn, th * R2D, h_m, gp, bottom));  return 1; }
    }
    #CLAUDE+ negative g round a pylon: near the next pylon's crossing, or after the last
    var near = (f.g.type == "pylon" and sv > -RACE_NEG_G_S * math.max(v, 1.0)) or (m.t - m.t_pylon < RACE_NEG_G_S);
    if (near and n < RACE_NEG_G) { race_stop(self, m, "dq", sprintf("gate %d: a negative-g turn round a pylon, %.1f g", gn, n));  return 1; }
    #CLAUDE+ the safety line, crossed between the last position and this one
    var sl = m.c.race["safety"] or [];
    if (m.p_prev != nil) for (var i = 0; i + 1 < size(sl); i += 1) {
        if (race_segs_cross(m.p_prev, p, sl[i], sl[i + 1])) { race_stop(self, m, "dq", sprintf("gate %d: the safety line crossed", gn));  return 1; }
    }
    return 0;
};

#CLAUDE+ 0.28.0: 1 when segment a-b crosses segment c-d, in the plane.
var race_segs_cross = func(a, b, c, d) {
    var o = func(p, q, r) { return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]); };
    var d1 = o(c, d, a);  var d2 = o(c, d, b);  var d3 = o(a, b, c);  var d4 = o(a, b, d);
    return ((d1 > 0.0) != (d2 > 0.0)) and ((d3 > 0.0) != (d4 > 0.0));
};

#CLAUDE+ Each tick of a race: the load, and the next gate's line.
var race_tick = func(self, m, p, dt) {
    if (self.manoeuvre != m) return;
    race_ghost_tick(self, m, dt);                                     #CLAUDE+ 0.29.0: the recording and the ghost
    var n = self.n_load or 0.0;
#CLAUDE-    if (n > RACE_G_DQ) { race_stop(self, m, "dq", sprintf("%.1f g, over %.0f g", n, RACE_G_DQ));  return; }
#CLAUDE-    if (n > RACE_G) {
#CLAUDE-        m.g_over += dt;
#CLAUDE-        if (m.g_over > RACE_G_OVER_S) { race_stop(self, m, "dnf", sprintf("over %.0f g for %.1f s", RACE_G, m.g_over));  return; }
#CLAUDE-    } else m.g_over = 0.0;
    #CLAUDE~ 0.28.0: the load by the rule set: g_out ends the run; over g_over for longer than g_over_t a penalty once per excursion, or a DNF where the set has no penalty
    var R = m.rules;
    var g_out = (R.g_out != nil) ? R.g_out : RACE_G_DQ;
    var g_ovr = (R.g_over != nil) ? R.g_over : RACE_G;
    if (n >= g_out) { race_stop(self, m, R.g_out_kind, sprintf("gate %d: %.1f g, %.0f g or more", race_gate_near(m), n, g_out));  return; }
    if (n > g_ovr) {
        m.g_over += dt;
        if (m.g_over > R.g_over_t and !m.g_pen) {
            if (R.g_over_s > 0.0) { race_penalty(m, "g", R.g_over_s, sprintf("over %.0f g for %.1f s", g_ovr, m.g_over));  m.g_pen = 1; }
            else { race_stop(self, m, "dnf", sprintf("gate %d: over %.0f g for %.1f s", race_gate_near(m), g_ovr, m.g_over));  return; }
        }
    } else { m.g_over = 0.0;  m.g_pen = 0; }
    var rp = m.race;
    #CLAUDE+ 0.25.3: the bank over the last RACE_PRE_S, for the most before each gate
    append(m.bank_hist, [m.t, self.roll]);
    while (size(m.bank_hist) > 1 and m.bank_hist[0][0] < m.t - RACE_PRE_S) m.bank_hist = subvec(m.bank_hist, 1);
    if (m.q >= size(rp.seq)) return;
    var f = rp.gp[rp.seq[m.q]];
    var g_ = f.g;
    var h_m = self.alt_ft * 0.3048 - (g_.ground_m or 0.0);
    var sv = (p[0] - f.xy[0]) * f.u[0] + (p[1] - f.xy[1]) * f.u[1];
#CLAUDE-    if (race_safety(self, m, f, p, h_m, n, sv)) return;              #CLAUDE+ 0.28.0: the safety rules
    #CLAUDE+ 0.28.2: the safety rules judge the height above the ground blended along the leg, from the last gate's ground to the next's, by how far
    #CLAUDE+ along the leg the aircraft is; the next gate's ground alone made a step at a gate line, and at Budapest a DQ 0.05 s after the start
    #CLAUDE+ gate, 18 m over the water but 14.4 m above the next gate's ground, 4 m higher
    var h_s = h_m;
    if (m.q > 0 and g_.ground_m != nil) {
        var fp = rp.gp[rp.seq[m.q - 1]];
        if (fp.g.ground_m != nil) {
            var lx = f.xy[0] - fp.xy[0];  var ly = f.xy[1] - fp.xy[1];
            var ll2 = math.max(lx * lx + ly * ly, 1.0);
            var tt = math.clamp(((p[0] - fp.xy[0]) * lx + (p[1] - fp.xy[1]) * ly) / ll2, 0.0, 1.0);
            h_s = self.alt_ft * 0.3048 - (fp.g.ground_m + tt * (g_.ground_m - fp.g.ground_m));
        }
    }
    if (race_safety(self, m, f, p, h_s, n, sv)) return;              #CLAUDE~ 0.28.2: h_s, the height above the blended ground
    if (m.s_prev != nil and m.s_prev < 0.0 and sv >= 0.0) {
        var fr = -m.s_prev / math.max(sv - m.s_prev, 1e-6);
        var X = [m.p_prev[0] + fr * (p[0] - m.p_prev[0]), m.p_prev[1] + fr * (p[1] - m.p_prev[1])];
        var x = (X[0] - f.xy[0]) * f.u[1] - (X[1] - f.xy[1]) * f.u[0];     # right of the gate's centre, or of the pylon
        var h_x = m.h_prev + fr * (h_m - m.h_prev);
        if (math.abs(x) < 300.0 and h_x < g_.hmax + RACE_OVER_M) { race_transit(self, m, f, x, m.h_prev + fr * (h_m - m.h_prev), m.t - (1.0 - fr) * dt);  m.s_prev = nil;  m.p_prev = p;  m.h_prev = h_m;  return; }
    }
    #CLAUDE+ missed: the path has gone two elements past this gate's crossing without it
    if (m.k > rp.marks[m.q] + 1 and sv > 0.0) {
        race_stop(self, m, "dnf", sprintf("gate %d %s missed: its line not crossed", g_.n, g_.name));
        return;
    }
    m.s_prev = sv;  m.p_prev = p;  m.h_prev = h_m;
};

#CLAUDE+ Judges a gate crossing: x m right of its centre, h m above the ground, at time t.
var race_transit = func(self, m, f, x, h, t) {
    var g_ = f.g;
    var rp = m.race;
    var q = m.q;
    var R = m.rules;                                                  #CLAUDE+ 0.28.0
    var stop = "";  var stop_kind = "";                               #CLAUDE+ 0.28.0: a rule that ends the run at this gate
    m.q += 1;
    var bank = self.roll;
    var kt = self.speed;
    var pens = [];
    var half = math.max(0.5 * m.span * math.abs(math.cos(bank * D2R)), 0.5);   # the wingtip's reach across the gate; in knife-edge the fuselage
    var r = race_pylon_r(h);
    var missed = "";
#CLAUDE-    if (g_.type == "air" or g_.type == "start" or g_.type == "knife") {
    if (g_.type == "air" or g_.type == "start" or g_.type == "knife" or g_.type == "quadro") {   #CLAUDE~ 0.27.0: a quadro's pass, between its pylons
        var hw = 0.5 * g_.w;
        if (r >= 0.0 and math.abs(x) - half >= hw + r) missed = sprintf("through outside the pylons, %.1f m from the centre", x);
        elsif (r < 0.0 and math.abs(x) > hw) missed = sprintf("over the pylons and outside them, %.1f m from the centre", x);
#CLAUDE-        elsif (r >= 0.0 and math.abs(x) + half > hw - r) append(pens, ["hit", RACE_PEN_HIT_S]);
        elsif (r >= 0.0 and math.abs(x) + half > hw - r) append(pens, ["hit", R.hit_s]);   #CLAUDE~ 0.28.0: the rule set's
        var tgt = 0.0;
#CLAUDE-        if (g_.type == "knife") tgt = (g_.knife == "L") ? -90.0 : 90.0;
        if (f["knife"] != nil) tgt = (f.knife == "L") ? -90.0 : 90.0;   #CLAUDE~ 0.27.0: the crossing's, a quadro's pass its own
#CLAUDE-        if (math.abs(wrap180(bank - tgt)) > RACE_LEVEL_TOL_DEG) append(pens, ["level", RACE_PEN_LEVEL_S]);
        if (math.abs(wrap180(bank - tgt)) > R.level_tol_deg) append(pens, ["level", R.level_s]);   #CLAUDE~ 0.28.0: the rule set's tolerance and time
        #CLAUDE+ 0.28.0: climbing or sinking in the gate, the path angle over the ground
        var vh = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
        var gam = math.atan2(self.v_up, math.max(vh, 1.0)) * R2D;
        if (R.climb_s > 0.0 and math.abs(gam) > RACE_CLIMB_TOL_DEG) append(pens, [(gam > 0.0) ? "climb" : "sink", R.climb_s]);
        #CLAUDE+ 0.28.0: the start gate's entry angle
        if (q == 0) {
            var ent = math.abs(math.atan2(self.v_east * f.u[1] - self.v_north * f.u[0], self.v_east * f.u[0] + self.v_north * f.u[1])) * R2D;
            if (ent > RACE_ENTRY_MAX_DEG) { stop = sprintf("entered the course at %.1f deg, over %.1f", ent, RACE_ENTRY_MAX_DEG);  stop_kind = "dq"; }
        }
    } elsif (g_.type == "bridge") {                                   #CLAUDE+ 0.28.3: under the deck, between the piers
        if (math.abs(x) + half > 0.5 * g_.w) { stop = sprintf("struck a pier, %.1f m from the channel's middle", x);  stop_kind = "dnf"; }
        elsif (h > g_.hmax) { stop = sprintf("struck the deck, %.1f m up under a %.0f m window", h, g_.hmax);  stop_kind = "dnf"; }
        if (math.abs(wrap180(bank)) > R.level_tol_deg) append(pens, ["level", R.level_s]);
        var vhb = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
        var gab = math.atan2(self.v_up, math.max(vhb, 1.0)) * R2D;
        if (R.climb_s > 0.0 and math.abs(gab) > RACE_CLIMB_TOL_DEG) append(pens, [(gab > 0.0) ? "climb" : "sink", R.climb_s]);
    } elsif (g_.type == "pylon") {
        var sx = (g_.side == "R") ? -x : x;                               # the distance to the side it should be passed on
        var rr = math.max(r, 0.0);
        if (sx < -(rr + half)) missed = sprintf("pylon passed on the wrong side, %.1f m", -sx);
#CLAUDE-        elsif (r >= 0.0 and sx < rr + half) append(pens, ["hit", RACE_PEN_HIT_S]);
        elsif (r >= 0.0 and sx < rr + half) append(pens, ["hit", R.hit_s]);   #CLAUDE~ 0.28.0: the rule set's
        m.t_pylon = m.t;                                              #CLAUDE+ 0.28.0: for the negative-g rule
    }
#CLAUDE-    if (g_.type != "wp") {
#CLAUDE-        if (h > g_.hmax) append(pens, ["high", RACE_PEN_HEIGHT_S]);
#CLAUDE-        elsif (h < g_.hmin) append(pens, ["low", RACE_PEN_HEIGHT_S]);
#CLAUDE-        if ((g_.vmax > 0 and kt > g_.vmax and (g_.type != "start" or q == 0)) or (g_.vmin > 0 and kt < g_.vmin)) append(pens, ["speed", RACE_PEN_SPEED_S]);
#CLAUDE-    }
    if (g_.type != "wp") {   #CLAUDE~ 0.28.0: the heights, and the start gate's speed bands, by the rule set
        if (h > g_.hmax and R.high_s > 0.0 and g_.type != "bridge") append(pens, ["high", R.high_s]);   #CLAUDE~ 0.28.3: a bridge's top is its deck
        elsif (h < g_.hmin) {
            if (R.low_out != "") { stop = sprintf("%.1f m up, below the window's %.0f m", h, g_.hmin);  stop_kind = R.low_out; }
            elsif (R.low_s > 0.0) append(pens, ["low", R.low_s]);
        }
        if (g_.type == "start" and q == 0 and g_.vmax > 0) {
            var over = kt - g_.vmax;
            if (R.start_out != "" and over >= R.start_out_kt) { stop = sprintf("%.1f kt at the start gate, %.0f kt or more over its %.0f kt", kt, R.start_out_kt, g_.vmax);  stop_kind = R.start_out; }
            elsif (R.start_s > 0.0 and over >= R.start_pen_kt) append(pens, ["speed", R.start_s]);
        }
        elsif (g_.type != "start" and ((g_.vmax > 0 and kt > g_.vmax) or (g_.vmin > 0 and kt < g_.vmin))) append(pens, ["speed", RACE_PEN_SPEED_S]);
        elsif (g_.type == "start" and g_.vmin > 0 and kt < g_.vmin) append(pens, ["speed", RACE_PEN_SPEED_S]);
    }
    #CLAUDE+ 0.28.0: the pylon hits so far; the rule set's last one ends the run
    foreach (var pn; pens) if (pn[0] == "hit") m.hits += 1;
    if (R.hit_out_n > 0 and m.hits >= R.hit_out_n and stop == "") { stop = sprintf("pylon hit %d", m.hits);  stop_kind = R.hit_out; }
#CLAUDE-    if (q == 0) m.t_start = t;
    if (q == 0) {                                                      #CLAUDE~ 0.29.3: and the clocks, to check the race's time by at the finish
        m.t_start = t;
        m.wall0 = race_wall_now();  m.el0 = getprop("/sim/time/elapsed-sec") or 0.0;  m.clamp0 = m["clamped_s"] or 0.0;
    }
    var rt = (m.t_start != nil) ? t - m.t_start : 0.0;
#CLAUDE-    var ps = [];  foreach (var pn; pens) { append(m.pens, { gate: q, n: g_.n, kind: pn[0], s: pn[1] });  append(ps, sprintf("%s +%.0f s", pn[0], pn[1])); }
    var ps = [];  foreach (var pn; pens) { if (stop == "") append(m.pens, { gate: q, n: g_.n, kind: pn[0], s: pn[1] });  append(ps, sprintf("%s +%.0f s", pn[0], pn[1])); }   #CLAUDE~ 0.28.0: none counted at a gate whose rule ends the run
    var pre = 0.0;  var pre_l = 0.0;  var pre_r = 0.0;                     #CLAUDE+ 0.25.3: the most bank, and each way, over RACE_PRE_S before
    foreach (var bh; m.bank_hist) { pre = math.max(pre, math.abs(bh[1]));  pre_l = math.min(pre_l, bh[1]);  pre_r = math.max(pre_r, bh[1]); }
    append(m.log, { n: g_.n, pass: f["pass"] or "", name: g_.name, type: g_.type, t: rt, x_m: x, h_m: h, bank_deg: bank, speed_kt: kt, n_g: self.n_load or 0.0, pen: ps,
                    pre_bank_deg: pre, pre_left_deg: pre_l, pre_right_deg: pre_r, beta_deg: self["beta_deg"] or 0.0 });   #CLAUDE~ 0.25.3: pre_bank_deg, pre_left_deg, pre_right_deg; 0.27.0 beta_deg
    var side = (g_.type == "pylon") ? sprintf("%.1f m %s of it", math.abs(x), x > 0 ? "right" : "left") : sprintf("%.1f m %s of centre", math.abs(x), x > 0 ? "right" : "left");
#CLAUDE-    print(sprintf("race: gate %d %s %s at %.2f s: %s, %.1f m up, bank %.0f, %.0f kt, %.1f g%s", g_.n, g_.name, g_.type, rt, side, h, bank, kt, self.n_load or 0.0,
    print(sprintf("race: gate %d%s %s %s at %.2f s: %s, %.1f m up, bank %.0f, %.0f kt, %.1f g%s", g_.n, f["pass"] or "", g_.name, g_.type, rt, side, h, bank, kt, self.n_load or 0.0,   #CLAUDE~ 0.27.0: a quadro's pass a or b
                  missed != "" ? "; MISSED" : (size(ps) ? "; " ~ string.join(", ", ps) : "; clean")));
    #CLAUDE+ 0.29.0: on screen: the gate, its time and what it cost
    if (missed == "" and stop == "")
        race_say(m, sprintf("%-3s %-6s %7.2f s  %s%s", g_.name ~ (f["pass"] or ""), g_.type, rt, size(ps) ? string.join(", ", ps) : "clean",
                            (m["ghost"] != nil and q < size(m.ghost.gates)) ? sprintf("  %+.2f", rt - m.ghost.gates[q]) : ""), size(ps) ? "pen" : "text");   #CLAUDE+ 0.29.0: against the ghost
    if (missed != "") { race_stop(self, m, "dnf", sprintf("gate %d %s %s", g_.n, g_.name, missed));  return; }
    if (stop != "") { race_stop(self, m, stop_kind, sprintf("gate %d %s: %s", g_.n, g_.name, stop));  return; }   #CLAUDE+ 0.28.0
    var N = size(rp.gp);
    if (q > 0 and math.mod(q, N) == 0) {
        var lt = t - ((m.t_lap != nil) ? m.t_lap : m.t_start);
        append(m.lap_times, lt);
        print(sprintf("race: lap %d of %d in %.2f s", size(m.lap_times), m.laps, lt));
        race_say(m, sprintf("lap %d of %d: %.2f s", size(m.lap_times), m.laps, lt), "good");   #CLAUDE+ 0.29.0
    }
    if (q == 0 or math.mod(q, N) == 0) m.t_lap = t;
    if (m.q >= size(rp.seq)) { m.outcome = "completed";  m.t_finish = t;  course_finish(self, m, "completed"); }
};

#CLAUDE+ The race's result, and the climb away; the physics tick back to normal.
var race_finish = func(self, m, outcome) {
    physics_timer.restart(physics_update_interval);
    if (m["camera_was"] != nil) camera_track(m.camera_was);   #CLAUDE+ 0.25.2
    if (m.outcome == nil) m.outcome = outcome;
    var ps = 0.0;  foreach (var pn; m.pens) ps += pn.s;
    var tm = (m.t_start != nil and m["t_finish"] != nil) ? m.t_finish - m.t_start : nil;
    self.last_race = { outcome: m.outcome, race: m.c.name, laps: m.laps, time_s: tm, penalties: m.pens, pen_s: ps, total_s: (tm != nil) ? tm + ps : nil,
                       gates: m.log, lap_times: m.lap_times, n_max: m.n_max, bank_max_deg: m.bank_max, reason: m.reason,
                       rules: m.rules_id, h_min_m: m.h_min };   #CLAUDE+ 0.28.0: the rule set and the lowest height between the gates
    var lr = self.last_race;
    if (tm != nil) print(sprintf("race \"%s\" %s: %.2f s, %.0f s of penalties, %.2f s; %d laps; up to %.1f g", lr.race, lr.outcome, tm, ps, tm + ps, m.laps, m.n_max));
    else print(sprintf("race \"%s\" %s%s; up to %.1f g", lr.race, lr.outcome, m.reason != "" ? ": " ~ m.reason : "", m.n_max));
    #CLAUDE+ 0.28.0: the judge's sheet: each penalty with its gate, as the results pages list them
    var LBL = { hit: "pylon hit", level: "incorrect level flying", climb: "climbing in the gate", sink: "sinking in the gate", high: "too high",
                low: "too low", speed: "speed", g: "over-g" };
    foreach (var pn; m.pens) print(sprintf("race:   gate %d: %s +%.0f s", pn.n, LBL[pn.kind] or pn.kind, pn.s));
    print(sprintf("race:   rules %s; lowest between the gates %.1f m", m.rules_id, (m.h_min < 900.0) ? m.h_min : 0.0));
    #CLAUDE+ 0.29.0: on screen: the result and the judge's sheet, cleared RACE_SCREEN_HOLD_S later unless another run has begun
    if (m["screen"]) {
        if (tm != nil) race_say(m, sprintf("%s: %.2f s + %.0f s = %.2f s", m.outcome, tm, ps, tm + ps), (ps > 0.0) ? "pen" : "good");
        elsif (m.outcome == "aborted") race_say(m, "aborted", "out");
        foreach (var pn; m.pens) race_say(m, sprintf("  gate %d: %s +%.0f s", pn.n, LBL[pn.kind] or pn.kind, pn.s), "pen");
        race_say(m, sprintf("  lowest %.1f m, up to %.1f g", (m.h_min < 900.0) ? m.h_min : 0.0, m.n_max));
        var gen = race_screen_gen;
        settimer(func { if (gen == race_screen_gen) race_screen_clear(); }, RACE_SCREEN_HOLD_S);
    }
    #CLAUDE+ 0.29.3: the race's time by its own clock, the simulated time, against the wall clock's from the start gate. Rob asked for a report when they
    #CLAUDE+ differ, not two clocks in every message: a pause, FlightGear holding its clock while scenery loads, a speed-up, or frames longer than
    #CLAUDE+ MAX_DT, whose excess is not simulated, would each make the time something other than the flight's
    if (tm != nil and m["wall0"] != nil) {
        var wall = race_wall_now() - m.wall0;
        var el = (getprop("/sim/time/elapsed-sec") or 0.0) - m.el0;
        var lost = (m["clamped_s"] or 0.0) - m.clamp0;
        if (math.abs(wall - tm) > math.max(RACE_CLOCK_TOL_S, RACE_CLOCK_TOL_FRAC * tm))
            print(sprintf("race:   warning: %.2f s by the race clock but %.2f s by the wall clock; FlightGear's clock ran %.2f s%s, and %.2f s went unsimulated in frames longer than %.2f s",
                          tm, wall, el, ((getprop("/sim/speed-up") or 1.0) != 1.0) ? sprintf(" at speed-up %.2f", getprop("/sim/speed-up")) : "", lost, MAX_DT));
    }
    #CLAUDE+ 0.29.0: the ghost: the result against it, and this run kept as the new ghost if it is the best
    race_ghost_hide();
    if (m["ghost_on"] and tm != nil) {
        var gh = m["ghost"];
        if (gh != nil) {
            var dg = tm + ps - gh.total_s;
            print(sprintf("race:   against the ghost: %+.2f s", dg));
            race_say(m, sprintf("  against the ghost: %+.2f s", dg), (dg < 0.0) ? "good" : "pen");
        }
        if (gh == nil or tm + ps < gh.total_s) {
            var gates = [];  foreach (var lg; m.log) append(gates, lg.t);
            var ng = { race: m.c.name, laps: m.laps, total_s: tm + ps, time_s: tm, pen_s: ps, rules: m.rules_id, aircraft: substr(modelName, 1), gates: gates, s: m.rec };
            GHOSTS[race_ghost_key(ng.race, ng.laps)] = ng;
            var saved = race_ghost_save(ng);
            print(sprintf("race:   the new ghost for \"%s\", %d laps: %.2f s%s", ng.race, ng.laps, ng.total_s, saved ? ", saved to " ~ race_ghost_file(ng.race, ng.laps) : ""));
            race_say(m, "  the new ghost to beat", "good");
        }
    }
    m.rec = [];
    #CLAUDE+ climb away, unless aborted: abort holds where it is, as for a course
    if (outcome != "aborted") {
        var gm = (m.race.gp[m.race.seq[math.min(m.q, size(m.race.seq) - 1)]].g.ground_m or 0.0) / 0.3048;
        self.tgt_altitude_ft = gm + RACE_SAFE_FT;
    }
};

#CLAUDE+ Places the pylons of race circuit c: one add-model each, at a fixed position on the ground.
var race_place = func(c) {
    var n = 0;
    foreach (var g_; c.race.gates) foreach (var py; g_.pylons) {
        var path = fsim_model_path(RACE_PYLON_DIR ~ "pylon_" ~ py.colour ~ ".ac");
        n += 1;
        var id = sprintf("%s/%d/%d", c.name, g_.n, n);
        fgcommand("add-model", props.Node.new({
            "path": path, "latitude-deg": py.lat, "longitude-deg": py.lon, "elevation-ft": g_.ground_m / 0.3048,
            "heading-deg": g_.dir_deg, "pitch-deg": 0.0, "roll-deg": 0.0, "fsim-pylon": id }));
        var mm = props.globals.getNode("/models");
        if (mm != nil) foreach (var ch; mm.getChildren("model")) if (ch.getValue("fsim-pylon") == id) append(race_pylon_nodes, ch);
    }
    print(sprintf("race: %d pylons placed for \"%s\"", n, c.name));
};

#CLAUDE+ Takes down every pylon fSim placed.
var race_clear = func {
    race_ghost_hide();                                                #CLAUDE+ 0.29.0
    var n = size(race_pylon_nodes);
    foreach (var nd; race_pylon_nodes) call(func { nd.remove(); }, [], nil, nil, var err = []);
    race_pylon_nodes = [];
    #CLAUDE+ any left by an earlier copy of fSim, found by their fsim-pylon child
    var mm = props.globals.getNode("/models");
    if (mm != nil) foreach (var ch; mm.getChildren("model")) if (ch.getValue("fsim-pylon") != nil) { ch.remove();  n += 1; }
    if (n) print(sprintf("race: %d pylons taken down", n));
    return n;
};

#CLAUDE+ Prints a race circuit's gates: by name, or the circuit itself.
var race_info = func(c) {
    if (typeof(c) == "scalar") c = RACES[c];
    if (c == nil or c["race"] == nil) { print("race_info: no such race; loaded: " ~ string.join(", ", keys(RACES)));  return; }
    print(sprintf("race \"%s\": %d gates, %.2f km a lap", c.name, size(c.race.gates), c.length_m / 1000.0));
    print("  gate  name      type    gap m  side  window m   speed kt   dir   then        ground m");
    foreach (var g_; c.race.gates)
        print(sprintf("  %4d  %-8s  %-6s  %5.1f  %-4s  %3.0f-%-3.0f    %3s-%-3s    %5.1f %-11s %5.1f", g_.n, substr(g_.name, 0, 8), g_.type, g_.w,
                      (g_.type == "pylon") ? g_.side : ((g_.type == "knife") ? g_.knife : "-"), g_.hmin, g_.hmax,
                      (g_.vmin > 0) ? sprintf("%.0f", g_.vmin) : "", (g_.vmax > 0) ? sprintf("%.0f", g_.vmax) : "", g_.dir_deg, g_.man,
                      (g_.ground_m != nil) ? g_.ground_m : -1));
};

########################## flying a course (0.22.0) ###########################
#CLAUDE+ Flies a course loaded with course_load: fSim.fly_course("sogne", { laps: 2 }), or start_manoeuvre(..., "course", { course: "sogne" }).
#CLAUDE+ The path is a list of segments built at the start: a join segment from where the aircraft is to point 1, then the course's legs, repeated
#CLAUDE+ for each lap of a looped course. Points are fly-by: the turn starts before the point and the corner is rounded.
#CLAUDE+ Lateral guidance is L1 guidance (Park, Deyst and How, 2004): the reference point is on the path a distance L1 from the aircraft, carried on
#CLAUDE+ round the corner onto the next segment, and the lateral acceleration is a = 2 v^2 sin(eta) / L1, eta the angle from the track over the
#CLAUDE+ ground to the reference point. On a straight it acts as a spring and damper on the cross-track error, period about pi L1 / v. The
#CLAUDE+ corners are planned as circular fillets (course_path), and on a circle L1 guidance commands exactly v^2 / R. L1 = max(COURSE_L1_S v,
#CLAUDE+ COURSE_L1_R x the radius at COURSE_MAX_BANK_DEG): 2.5 s and 0.6 held the Spitfire within 7 m after the corners of a 3 km square, where
#CLAUDE+ 4 s and 1.2 let it overshoot 26 m. A reference point behind the aircraft, at the start, gives the full turn the shorter way.
#CLAUDE+ Height: the height wanted runs straight from each point's alt_ft to the next, and is never below the leg's highest ground plus COURSE_MIN_AGL_FT
#CLAUDE+ when the file had elevation. The path angle wanted points at the height wanted at the reference point, capped at COURSE_MAX_GAMMA_DEG.
#CLAUDE+ Speed: hold_speed to the segment's speed; the join segment flies at leg 1's speed.
#CLAUDE+ The lateral and vertical accelerations go to lift_for_accel and the wind-axes attitude (section on the barrel roll), so the bank can go
#CLAUDE+ past the Euler mode's limit.
#CLAUDE+ The end: a course that is not looped ends at its last point; a looped course after opts.laps laps (default 1), back at point 1. Then cruise,
#CLAUDE+ on the last segment's course, at its height and speed. 0.22.2: fSim.course_abort() ends it where it is, outcome "aborted", results kept;
#CLAUDE+ cruise then holds the heading and height it has, at the leg's speed.
#CLAUDE+ Phase 0 refuses on the ground, for a course not loaded, or for a course that has errors; it prints the course's warnings and how far it is
#CLAUDE+ to point 1.
#CLAUDE+ opts: course (name or hash), laps (default 1), force
#CLAUDE+ Result in last_course: { outcome, course, laps, t, lap_times, legs: [{ leg, lap, t, xte_max_m, xte_rms_m, h_err_max_ft, d_point_m }],
#CLAUDE+                           xte_max_m, h_err_max_ft, bank_max_deg, n_max }. The cross-track and height errors are taken on the straight part of each
#CLAUDE+ segment, L1 from either end; d_point_m is how close the aircraft came to the point the segment ends at.
var COURSE_L1_S         = 2.5;   # s     L1 as a time at the ground speed
var COURSE_L1_R         = 0.6;   #       L1 at least this multiple of the turn radius at COURSE_MAX_BANK_DEG
var COURSE_MAX_BANK_DEG = 70.0;  # deg   the most bank the guidance asks for
var COURSE_TURN_BANK_DEG = 55.0; # deg   the bank the corners are planned for
var COURSE_MIN_AGL_FT   = 150.0; # ft    the height wanted is never less than this over the leg's highest ground
var COURSE_MAX_GAMMA_DEG = 20.0; # deg   the largest path angle the height guidance asks for
var COURSE_GAMMA_GAIN   = 0.8;   # 1/s   path angle error gain
var COURSE_GAMMA_G      = 1.0;   # g     the most load the height guidance adds or takes away

var fly_course = func(name, opts = nil) {
    opts = opts or {};
    #CLAUDE+ 0.30.0: typed straight after venue_go, it waits as fly_race does
    if (venue_waiting) {
        venue_fly_after = { name: name, opts: opts, course: 1 };
        print("course \"" ~ name ~ "\": waiting for venue_go; it starts once the fSim aircraft is at the venue");
        return nil;
    }
    opts.course = name;
    return start_manoeuvre(modelName, fS.state, "course", opts);
};

#CLAUDE+ The path for course c flown from p0 = { xy, alt_ft }, laps laps: a list of elements, lines and arcs. The polyline from p0 through point 1 and the
#CLAUDE+ course's legs, repeated for each lap of a looped course, gets a circular fillet at every corner: radius R for the bank COURSE_TURN_BANK_DEG at
#CLAUDE+ the leg's speed plus the wind, starting R tan(turn / 2) before the point. Where two fillets would overlap, the lead is cut to half the
#CLAUDE+ shorter leg and the radius with it, which asks for more bank. L1 guidance on a circle of radius R commands exactly v^2 / R, so the arcs are
#CLAUDE+ followed without feed-forward; the margin from COURSE_TURN_BANK_DEG to COURSE_MAX_BANK_DEG is for corrections and gusts.
#CLAUDE+ Element: { kind: "line" or "arc", len, leg, lap, to, speed_mps, alt_a, alt_b, floor_ft, pt: [x, y] of the corner it rounds or ends at,
#CLAUDE+   line: ax, ay, ux, uy;  arc: cx, cy, R, a0 (rad, the angle of the start point about the centre), dir (+1 left, -1 right) }.
#CLAUDE+ Coordinates are east and north metres from point 1.
var course_path = func(c, p0, laps, wind_mps) {
    var o = c.points[0];
    var xy = [];
    foreach (var p; c.points) append(xy, course_en(o.lat, o.lon, p.lat, p.lon));
    #CLAUDE+ the polyline: vertices with the leg arriving at each
    var vx = [p0.xy];  var valt = [p0.alt_ft];  var vleg = [nil];  var vlap = [0];  var vto = [0];
    append(vx, xy[0]);  append(valt, c.points[0].alt_ft);  append(vleg, nil);  append(vlap, 0);  append(vto, 1);
    var nl = c.loop ? laps : 1;
    for (var lap = 1; lap <= nl; lap += 1)
        foreach (var l; c.legs) {
            var ib = math.mod(l.to - 1, size(c.points));
            append(vx, xy[ib]);  append(valt, c.points[ib].alt_ft);  append(vleg, l);  append(vlap, lap);  append(vto, ib + 1);
        }
    var nv = size(vx);
    var sp = func(i) { return ((vleg[i] != nil) ? vleg[i].speed_kt : c.legs[0].speed_kt) * kts_to_mps; };   # speed of the leg arriving at vertex i
    var fl = func(i) { return (vleg[i] != nil and vleg[i].ground_max_m != nil) ? vleg[i].ground_max_m / 0.3048 + COURSE_MIN_AGL_FT : -1e9; };
    #CLAUDE+ directions and lengths of the polyline's segments; the lead and radius at each inner vertex
    var su = [];  var sl = [];
    for (var i = 0; i + 1 < nv; i += 1) {
        var dx = vx[i + 1][0] - vx[i][0];  var dy = vx[i + 1][1] - vx[i][1];
        var L = math.max(math.sqrt(dx * dx + dy * dy), 0.1);
        append(su, [dx / L, dy / L]);  append(sl, L);
    }
    var lead = setsize([], nv);  var rad = setsize([], nv);  var turn = setsize([], nv);
    forindex (var i; lead) { lead[i] = 0.0;  rad[i] = 0.0;  turn[i] = 0.0; }
    var tb = math.tan(COURSE_TURN_BANK_DEG * D2R);
    for (var i = 1; i + 1 < nv; i += 1) {
        var u0 = su[i - 1];  var u1 = su[i];
        var cr = u0[0] * u1[1] - u0[1] * u1[0];  var dt = u0[0] * u1[0] + u0[1] * u1[1];
        var th = math.atan2(cr, dt);                              # turn, + left
        turn[i] = th;
        if (math.abs(th) < 0.5 * D2R) continue;
        var v = math.max(sp(i), sp(i + 1)) + wind_mps;
        var R = v * v / (g * tb);
        var ld = R * math.tan(0.5 * math.abs(th));
        var ld_max = 0.5 * math.min(sl[i - 1], sl[i]);
        if (i == 1) ld_max = math.min(0.5 * sl[i], 0.9 * sl[0]);  # the join may give up most of its length
        if (ld > ld_max) { ld = ld_max;  R = ld / math.tan(0.5 * math.abs(th)); }
        lead[i] = ld;  rad[i] = R;
    }
    #CLAUDE+ 0.22.1: the leg each segment flies, for the height wanted; the join is a leg of its own, number 0, straight to point 1's height
    var join = { n: 0, length_m: sl[0], alt_a: p0.alt_ft, alt_b: c.points[0].alt_ft, profile: [], agl: 0, ground_max_m: nil };
    var segleg = func(i) { return (vleg[i + 1] != nil) ? vleg[i + 1] : join; };
    #CLAUDE+ the elements: for each segment, its line between the leads, then the arc at its end vertex
    var path = [];
    for (var i = 0; i + 1 < nv; i += 1) {
        var u = su[i];
        var t0 = lead[i];  var t1 = sl[i] - lead[i + 1];
        var alt_at = func(t) { return valt[i] + (valt[i + 1] - valt[i]) * math.clamp(t / sl[i], 0.0, 1.0); };
        var leg_n = (vleg[i + 1] != nil) ? vleg[i + 1].n : 0;
        if (t1 > t0 + 0.1)
            append(path, { kind: "line", ax: vx[i][0] + u[0] * t0, ay: vx[i][1] + u[1] * t0, ux: u[0], uy: u[1], len: t1 - t0,
                           leg: leg_n, lap: vlap[i + 1], to: vto[i + 1], speed_mps: sp(i + 1), alt_a: alt_at(t0), alt_b: alt_at(t1), floor_ft: fl(i + 1),
                           pt: vx[i + 1], lg: segleg(i), s0: t0 });
        var k = i + 1;
        if (k + 1 < nv and lead[k] > 0.0) {
            var dir = (turn[k] > 0.0) ? 1.0 : -1.0;
            var R = rad[k];
            var sx = vx[k][0] - u[0] * lead[k];  var sy = vx[k][1] - u[1] * lead[k];
            var cx = sx - dir * u[1] * R;  var cy = sy + dir * u[0] * R;   # centre: left of the track for a left turn
            var alt_b = valt[k] + (valt[k + 1] - valt[k]) * math.clamp(lead[k] / sl[k], 0.0, 1.0);
            append(path, { kind: "arc", cx: cx, cy: cy, R: R, a0: math.atan2(sy - cy, sx - cx), dir: dir, len: R * math.abs(turn[k]),
                           leg: leg_n, lap: vlap[k], to: vto[k], speed_mps: sp(k + 1), alt_a: alt_at(t1), alt_b: alt_b,
                           floor_ft: math.max(fl(k), fl(k + 1)), pt: vx[k], lg_in: segleg(i), sin0: sl[i] - lead[k], lg_out: segleg(k), lead: lead[k] });
        }
    }
    return path;
};

#CLAUDE+ Where xy p is against element e: { t along it, xte right of it, m }.
var course_elem_where = func(e, p) {
    if (e.kind == "line") {
        var dx = p[0] - e.ax;  var dy = p[1] - e.ay;
        return { t: dx * e.ux + dy * e.uy, xte: dx * e.uy - dy * e.ux };
    }
    var dx = p[0] - e.cx;  var dy = p[1] - e.cy;
    var r = math.sqrt(dx * dx + dy * dy);
    var a = math.atan2(dy, dx);
    var sw = wrap180((a - e.a0) * R2D) * D2R * e.dir;            # swept the way the arc goes
    if (sw < -0.5 * math.pi) sw += 2.0 * math.pi;
    #CLAUDE+ right of the track: outside a left arc, inside a right one
    return { t: sw * e.R, xte: e.dir * (r - e.R) };
};

#CLAUDE+ The point at distance t along element e.
var course_elem_point = func(e, t) {
    if (course_is3(e)) { var q = course_elem3(e, t);  return [q.p[0], q.p[1]]; }   #CLAUDE+ 0.26.0
    if (e.kind == "line") return [e.ax + e.ux * t, e.ay + e.uy * t];
    var a = e.a0 + e.dir * t / e.R;
    return [e.cx + e.R * math.cos(a), e.cy + e.R * math.sin(a)];
};

#CLAUDE+ 0.26.0: elements in three dimensions, for a race's vertical manoeuvres. A line3 runs from a [x, y, z] along unit u3 for len; an arc3 has
#CLAUDE+ centre c3, radius R, e1 the unit from the centre to its start, e2 the direction at its start, and sweeps len / R. x, y in m from point 1 as
#CLAUDE+ ever, z in m above sea level. The 2D elements of a race, with their heights h_a to h_b in ft, are seen in 3D too.
var course_is3 = func(e) { return e.kind == "line3" or e.kind == "arc3" or e.kind == "pivot"; };   #CLAUDE~ 0.26.1: pivot

#CLAUDE+ The point, unit tangent and curvature vector, towards the centre, 1/m, at distance t along element e, in 3D.
var course_elem3 = func(e, t) {
    if (e.kind == "line3") return { p: v3add(e.a3, v3scale(e.u3, t)), T: e.u3, K: [0.0, 0.0, 0.0] };
    if (e.kind == "pivot") return { p: e.top, T: [0.0, 0.0, 1.0], K: [0.0, 0.0, 0.0] };   #CLAUDE+ 0.26.1
    if (e.kind == "arc3") {
        var ph = t / e.R;  var c = math.cos(ph);  var s_ = math.sin(ph);
        var rad = v3add(v3scale(e.e1, c), v3scale(e.e2, s_));
        return { p: v3add(e.c3, v3scale(rad, e.R)), T: v3add(v3scale(e.e1, -s_), v3scale(e.e2, c)), K: v3scale(rad, -1.0 / e.R) };
    }
    var xy = course_elem_point(e, t);
    var ha = (e["h_a"] != nil) ? e.h_a : 0.0;  var hb = (e["h_b"] != nil) ? e.h_b : ha;
    var z = (ha + (hb - ha) * math.clamp(t / math.max(e.len, 0.1), 0.0, 1.0)) * 0.3048;
    var dz = (hb - ha) * 0.3048 / math.max(e.len, 0.1);
    if (e.kind == "line") return { p: [xy[0], xy[1], z], T: v3unit([e.ux, e.uy, dz]), K: [0.0, 0.0, 0.0] };
    var a = e.a0 + e.dir * t / e.R;
    return { p: [xy[0], xy[1], z], T: v3unit([-e.dir * math.sin(a), e.dir * math.cos(a), dz]), K: [-math.cos(a) / e.R, -math.sin(a) / e.R, 0.0] };
};

#CLAUDE+ Where the 3D point p3 is against a 3D element: { t, xte: 0 }. On an arc3 the angle round it is taken nearest to hint, the distance along it
#CLAUDE+ last time, as an arc of more than half a turn is otherwise ambiguous.
var course_elem_where3 = func(e, p3, hint) {
    if (e.kind == "line3") return { t: v3dot(v3sub(p3, e.a3), e.u3), xte: 0.0 };
    if (e.kind == "pivot") return { t: 0.0, xte: 0.0 };                #CLAUDE+ 0.26.1
    var d = v3sub(p3, e.c3);
    var ph = math.atan2(v3dot(d, e.e2), v3dot(d, e.e1));
    var want = (hint != nil) ? hint / e.R : 0.0;
    while (ph < want - math.pi) ph += 2.0 * math.pi;
    while (ph > want + math.pi) ph -= 2.0 * math.pi;
    return { t: ph * e.R, xte: 0.0 };
};

#CLAUDE+ The mean curvature vector of a path from distance a to b, measured from the start of element k, sampled RACE_K_SAMPLES times.
var course_mean_K3 = func(path, k, a, b) {
    var sum = [0.0, 0.0, 0.0];
    var n = RACE_K_SAMPLES;
    for (var i = 0; i < n; i += 1) {
        var d = a + (b - a) * (i + 0.5) / n;
        var j = k;  var t0 = 0.0;
        while (j < size(path) - 1 and d > t0 + path[j].len) { t0 += path[j].len;  j += 1; }
        sum = v3add(sum, course_elem3(path[j], math.clamp(d - t0, 0.0, path[j].len)).K);
    }
    return v3scale(sum, 1.0 / n);
};

#CLAUDE+ Whether any element from distance a to b, from the start of element k, is in 3D.
var course_window3 = func(path, k, a, b) {
    var t0 = 0.0;
    for (var j = k; j < size(path); j += 1) {
        if (t0 + path[j].len >= a and course_is3(path[j])) return 1;
        t0 += path[j].len;
        if (t0 > b) break;
    }
    return 0;
};

var course_xy_now = func(self, c) {
    var pos = own_position(self);
    return course_en(c.points[0].lat, c.points[0].lon, pos.lat, pos.lon);
};

########################## terrain following (0.30.0) ##########################
#CLAUDE+ 0.30.0: a course flown low over the ground, as the Mosquito crews flew their daylight raids. fly_course(name, { tf: { ... } }) keeps the
#CLAUDE+ course's path for the direction and takes the height from the terrain ahead, sampled along that path as it comes:
#CLAUDE+  - coarse: a sample every TF_COARSE_M as far as TF_COARSE_S of flight ahead, the ground the highest of three points across the track,
#CLAUDE+    the path and TF_LATERAL_M either side of it, for the wingspan and the drift;
#CLAUDE+  - fine: within TF_FINE_S, each coarse interval split where the ground between its ends is not a straight line within TF_REFINE_M, down
#CLAUDE+    to TF_FINE_M; a flat fjord costs nothing more, a ridge gets its shape.
#CLAUDE+ Every point is asked of geodinfo once and kept, for both windows and every later tick. The height wanted, from the samples:
#CLAUDE+  - the ground plus the clearance, TF_CLEAR_FT over land, TF_CLEAR_WATER_FT over water (geodinfo's not solid);
#CLAUDE+  - backwards from the far end, never below what the climb angle can reach in time: the climb starts early enough;
#CLAUDE+  - forwards, never falling faster than the descent angle: the aircraft does not dive into the valley beyond a ridge;
#CLAUDE+  - the highest of the next pull-up's length, so the climb begins before the angle is reached.
#CLAUDE+ A point geodinfo does not answer, its scenery not loaded, is taken as TF_UNKNOWN_FT above the highest ground known, and asked again.
#CLAUDE+ The course guidance follows that height at its reference point, as it follows a leg's. Rob measured geodinfo at 9 microseconds a call in
#CLAUDE+ FlightGear, so the budget, TF_MAX_CALLS a tick, is generous; it is there so that a burst of refinement never stalls a frame.
var TF_CLEAR_FT        = 150.0;   # ft    over land
var COURSE_ROLL_HOLD_N  = 0.35;   #       0.30.1: below this load the roll is held, not taken from the lift's direction
var COURSE_ROLL_EASE_DPS = 30.0;  # deg/s and eased back towards wings level at this rate
var TF_CLEAR_WATER_FT  = 50.0;    # ft    over water
var TF_COARSE_S        = 60.0;    # s     the coarse window, as time of flight ahead
var TF_FINE_S          = 20.0;    # s     the fine window
var TF_COARSE_M        = 200.0;   # m     between coarse samples
var TF_FINE_M          = 25.0;    # m     the finest refinement
var TF_REFINE_M        = 3.0;     # m     an interval is split where its middle is further than this from the line between its ends
var TF_LATERAL_M       = 50.0;    # m     the two side points of each sample
var TF_CLIMB_MULT      = 1.5;     #       the climb angle: the aircraft's steady climb angle at its speed, times up to this, for a zoom on the speed it has
var TF_CLIMB_MIN_DEG   = 3.0;     # deg   and at least this
var TF_CLIMB_MAX_DEG   = 12.0;    # deg   and at most this
var TF_DESCENT_DEG     = 6.0;     # deg   the steepest planned descent
var TF_PULL_G          = 3.0;     # g     the pull-up the plan allows for
#CLAUDE-var TF_PUSH_G          = 0.0;     # g     the push-over: none below this, as a pilot would accept
var TF_BANK_MAX_DEG    = 45.0;    # deg   following the terrain, the most bank the guidance asks for in a push-over   #CLAUDE+ 0.31.0
var TF_PUSH_G          = 0.3;     # g     the push-over: none below this, as a pilot of a heavy twin would accept   #CLAUDE~ 0.30.1: 0.3, not 0, away from the load where the lift has no direction
var TF_UNKNOWN_FT      = 500.0;   # ft    over the highest known ground, where the ground is not yet known
var TF_MAX_CALLS       = 60;      #       geodinfo calls a tick, at most
var TF_KEEP_BEHIND_M   = 500.0;   # m     samples kept behind the aircraft
var TF_RETRY_S         = 1.0;     # s     an unanswered point is asked again no sooner than this
var TF_SCORE_S         = 0.5;     # s     between the height checks for the score
var TF_EXPOSE_FT       = 500.0;   # ft    above the ground counts as exposed, seen by radar
var TF_SCREEN_S        = 30.0;    # s     between the progress lines on screen

#CLAUDE+ lat, lon of the point x east, y north metres from (lat0, lon0): course_en the other way
var course_ll = func(lat0, lon0, x, y) {
    var lat = lat0 + y / (110574.0 + 1000.0 * math.sin(lat0 * D2R) * math.sin(lat0 * D2R));
    return { lat: lat, lon: lon0 + x / (111320.0 * math.cos(0.5 * (lat0 + lat) * D2R)) };
};

#CLAUDE+ 0.31.0: steering round high ground (D). Within TF_STEER_RANGE_M ahead the follower also looks either side of the path, at offsets of
#CLAUDE+ TF_STEER_STEP_Y_M out to TF_STEER_MAX_M, every TF_STEER_STEP_M along it, and chooses the offset at each station by dynamic programming:
#CLAUDE+ the cheapest track through the grid, its cost at each station the height it would need there, the ground plus the clearance as the
#CLAUDE+ climb and descent angles shape it down that offset's line (the height samples along the track chosen take care of the drift), plus TF_STEER_DEV_FT_PER_KM for each km off the line and
#CLAUDE+ TF_STEER_MOVE_FT for each step across. A track may move one step across per station, 250 m in 1000 m, 14 deg off the line at most, so
#CLAUDE+ that a heavy aircraft can fly it without steep banks; and it must be on the line within TF_STEER_WP_M of a waypoint and at the end, so the waypoints and the target are still crossed.
#CLAUDE+ It leaves the line only where the ground off it is low enough for long enough to pay for the distance; a ridge with a col beside it is
#CLAUDE+ crossed at the col, a valley running beside the line is followed, and a wall right across, the head of a fjord, is climbed. The plan
#CLAUDE+ nearer than TF_STEER_COMMIT_M is kept, so the track flown does not change under the aircraft; beyond it, the plan is made again as the
#CLAUDE+ window moves on. The offset goes to the course guidance as a cross-track target, and the height samples are taken along the offset track.
var TF_STEER_RANGE_M       = 15000.0;   # m     the window ahead
var TF_STEER_STEP_M        = 1000.0;    # m     between stations along the path
var TF_STEER_STEP_Y_M      = 250.0;     # m     between offsets across it
var TF_STEER_MAX_M         = 2000.0;    # m     the farthest off the line
var TF_STEER_DEV_FT_PER_KM = 150.0;     # ft    the cost of each km off the line, at each station, against the height saved there
var TF_STEER_MOVE_FT       = 20.0;      # ft    the cost of each step across, against weaving
var TF_STEER_COMMIT_M      = 3000.0;    # m     the plan nearer than this is kept
var TF_STEER_WP_M          = 1500.0;    # m     on the line this near a waypoint
var TF_STEER_RESAMPLE_M    = 40.0;      # m     a height sample taken this far from the track now planned is taken again

#CLAUDE+ The path's unit tangent at element e, distance t
var tf_tangent = func(e, t) {
    if (e.kind == "line") return [e.ux, e.uy];
    if (e.kind == "arc") { var a = e.a0 + e.dir * t / e.R;  return [-e.dir * math.sin(a), e.dir * math.cos(a)]; }
    return [1.0, 0.0];
};

#CLAUDE+ The point at path distance s, y m to the right of the path
var tf_point_off = func(tf, s, y) {
    var kt = tf_at(tf, s);
    var e = tf.path[kt[0]];
    var p = course_elem_point(e, kt[1]);
    var u = tf_tangent(e, kt[1]);
    return [p[0] + u[1] * y, p[1] - u[0] * y];
};

#CLAUDE+ The steering set up for tf: the offsets, and the waypoints' distances along the path, where the track must be on the line
var tf_steer_new = func(tf, c) {
    tf.Y = [];
    for (var y = -TF_STEER_MAX_M; y <= TF_STEER_MAX_M + 1.0; y += TF_STEER_STEP_Y_M) append(tf.Y, y);
    tf.j0 = int(size(tf.Y) / 2);
    tf.ST = [];  tf.st_front = 0.0;  tf.plan_changed = 0;  tf.y_max = 0.0;  tf.y_sum = 0.0;  tf.y_t = 0.0;
    #CLAUDE+ each waypoint where the path comes closest to it, sampled every 100 m
    tf.s_wp = [];
    var pts = [];  foreach (var cp; c.points) { var en = course_en(tf.lat0, tf.lon0, cp.lat, cp.lon);  append(pts, [en[0], en[1]]); }
    var best = setsize([], size(pts));  var bs = setsize([], size(pts));
    for (var s = 0.0; s <= tf.total; s += 100.0) {
        var kt = tf_at(tf, s);
        var p = course_elem_point(tf.path[kt[0]], kt[1]);
        forindex (var i; pts) {
            var d2 = (p[0] - pts[i][0]) * (p[0] - pts[i][0]) + (p[1] - pts[i][1]) * (p[1] - pts[i][1]);
            if (best[i] == nil or d2 < best[i]) { best[i] = d2;  bs[i] = s; }
        }
    }
    foreach (var s; bs) append(tf.s_wp, s);
    append(tf.s_wp, tf.total);
};

#CLAUDE+ One station at path distance s: the height needed, ft, at each offset; nil where the ground is not known
var tf_steer_station = func(tf, s) {
    var need = setsize([], size(tf.Y));  var ok = 1;
    forindex (var j; tf.Y) {
        var pq = tf_point_off(tf, s, tf.Y[j]);
        var ll = course_ll(tf.lat0, tf.lon0, pq[0], pq[1]);
        tf.calls += 1;  tf.steer_calls = (tf["steer_calls"] or 0) + 1;
        var gi = call(func { return geodinfo(ll.lat, ll.lon); }, [], nil, nil, var err = []);
        if (size(err) or gi == nil or gi[0] == nil) { ok = 0;  continue; }
        var wat = (gi[1] != nil and gi[1]["solid"] != nil and !gi[1].solid);
        need[j] = gi[0] / 0.3048 + (wat ? tf.clear_w : tf.clear);
    }
    return { s: s, need: need, ok: ok, t_ask: tf.t };
};

#CLAUDE+ Whether the track must be on the line at s
var tf_steer_pinned = func(tf, s) {
    foreach (var sw; tf.s_wp) if (math.abs(s - sw) < TF_STEER_WP_M) return 1;
    return 0;
};

#CLAUDE+ Each tick: the stations moved on, the unknown asked again, the plan made again from the commit point when anything changed
var tf_steer_update = func(tf, s_now, budget) {
    var c0 = tf.calls;
    var changed = 0;
    var far = math.min(tf.total, s_now + TF_STEER_RANGE_M);
    if (tf.st_front < s_now) tf.st_front = TF_STEER_STEP_M * math.ceil(s_now / TF_STEER_STEP_M);
    while (tf.st_front <= far and tf.calls - c0 + size(tf.Y) <= budget) {
        append(tf.ST, tf_steer_station(tf, tf.st_front));  changed = 1;
        tf.st_front += TF_STEER_STEP_M;
    }
    #CLAUDE+ the unknown again, nearest first; one that is still unknown holds every retry back TF_RETRY_S, as the scenery loads outwards
    if (tf.t >= (tf["st_retry_t"] or 0.0)) forindex (var i; tf.ST) {
        var q = tf.ST[i];
        if (q.ok or q.s < s_now) continue;
        if (tf.calls - c0 + size(tf.Y) > budget) break;
        #CLAUDE+ a probe first, the farthest offset's point that was unknown: one call, not a station's worth, while the scenery is not yet there
        var jp = -1;  forindex (var jj; q.need) if (q.need[jj] == nil and (jp < 0 or math.abs(tf.Y[jj]) > math.abs(tf.Y[jp]))) jp = jj;
        if (jp >= 0) {
            var pp = tf_point_off(tf, q.s, tf.Y[jp]);  var lp = course_ll(tf.lat0, tf.lon0, pp[0], pp[1]);
            tf.calls += 1;  tf.steer_calls = (tf["steer_calls"] or 0) + 1;
            var gp = call(func { return geodinfo(lp.lat, lp.lon); }, [], nil, nil, var ep = []);
            if (size(ep) or gp == nil or gp[0] == nil) { tf.st_retry_t = tf.t + TF_RETRY_S;  break; }
        }
        var r = tf_steer_station(tf, q.s);
        tf.ST[i] = r;  changed = 1;
        if (!r.ok) { tf.st_retry_t = tf.t + TF_RETRY_S;  break; }
    }
    var cut = 0;  while (cut < size(tf.ST) and tf.ST[cut].s < s_now - TF_STEER_STEP_M) cut += 1;
    if (cut > 0) tf.ST = subvec(tf.ST, cut);
    if (changed) tf_steer_plan(tf, s_now);
};

#CLAUDE+ The plan: the cheapest track through the stations beyond the commit point, starting from the offset planned there
var tf_steer_plan = func(tf, s_now) {
    var n = size(tf.ST);
    if (n < 2) return;
    var nY = size(tf.Y);
    var s_c = s_now + TF_STEER_COMMIT_M;
    var k0 = 0;  while (k0 < n and tf.ST[k0].s < s_c) k0 += 1;
    if (k0 >= n) return;
    var y0 = tf_offset(tf, tf.ST[k0].s);
    var jstart = math.clamp(int(math.round((y0 + TF_STEER_MAX_M) / TF_STEER_STEP_Y_M)), 0, nY - 1);
    var hk = 0.0;  foreach (var q; tf.ST) foreach (var h; q.need) if (h != nil and h > hk) hk = h;
    #CLAUDE+ the height needed at each station and offset as the climb and descent angles shape it, down each offset's line: a ridge costs
    #CLAUDE+ the climb before it and the descent after it, not its top alone, so the saving at a col is counted in full
    var tc = math.tan((tf["gc_deg"] or 5.0) * D2R);  var td = math.tan(TF_DESCENT_DEG * D2R);
    var E = setsize([], n);
    for (var k = 0; k < n; k += 1) {
        E[k] = setsize([], nY);
        for (var j = 0; j < nY; j += 1) E[k][j] = (tf.ST[k].need[j] != nil) ? tf.ST[k].need[j] : hk + TF_UNKNOWN_FT;
    }
    for (var k = n - 2; k >= 0; k -= 1) { var ds = (tf.ST[k + 1].s - tf.ST[k].s) / 0.3048;  for (var j = 0; j < nY; j += 1) E[k][j] = math.max(E[k][j], E[k + 1][j] - tc * ds); }
    for (var k = 1; k < n; k += 1) { var ds = (tf.ST[k].s - tf.ST[k - 1].s) / 0.3048;  for (var j = 0; j < nY; j += 1) E[k][j] = math.max(E[k][j], E[k - 1][j] - td * ds); }
    var BIG = 1e12;
    var cost = setsize([], nY);  forindex (var j; cost) cost[j] = (j == jstart) ? 0.0 : BIG;
    var back = [];
    for (var k = k0 + 1; k < n; k += 1) {
        var q = tf.ST[k];
        var pin = tf_steer_pinned(tf, q.s);
        var nc = setsize([], nY);  var bk = setsize([], nY);
        for (var j = 0; j < nY; j += 1) {
            nc[j] = BIG;  bk[j] = j;
            if (pin and j != tf.j0) continue;
            var h = E[k][j];                                         # the height needed here, as shaped down the offset's line
            var here = h + TF_STEER_DEV_FT_PER_KM * math.abs(tf.Y[j]) / 1000.0;
            for (var jp = math.max(j - 1, 0); jp <= math.min(j + 1, nY - 1); jp += 1) {
                if (cost[jp] >= BIG) continue;
                var cc = cost[jp] + here + ((jp != j) ? TF_STEER_MOVE_FT : 0.0);
                if (cc < nc[j]) { nc[j] = cc;  bk[j] = jp; }
            }
        }
        append(back, bk);  cost = nc;
    }
    #CLAUDE+ the best end, then back along the choices
    var jb = 0;  forindex (var j; cost) if (cost[j] < cost[jb]) jb = j;
    if (cost[jb] >= BIG) return;
    var ys = setsize([], n - k0);
    ys[n - k0 - 1] = tf.Y[jb];
    for (var k = size(back) - 1; k >= 0; k -= 1) { jb = back[k][jb];  ys[k] = tf.Y[jb]; }
    #CLAUDE+ the kept part of the old plan, then the new
    var plan = [];
    foreach (var pq; (tf["plan"] or [])) if (pq[0] < tf.ST[k0].s) append(plan, pq);
    for (var k = k0; k < n; k += 1) append(plan, [tf.ST[k].s, ys[k - k0]]);
    tf.plan = plan;
    tf.plan_changed = 1;
};

#CLAUDE+ The planned offset, m to the right of the path, at path distance s; 0 where nothing is planned
#CLAUDE+ The offset, m, at path distance s: the plan's straight pieces averaged over TF_STEER_SMOOTH_M either side, so the track curves where the
#CLAUDE+ plan turns. Unsmoothed, the track turned 14 deg at once at a station, and where that fell on the push-over beyond a col it banked the
#CLAUDE+ Mosquito to 68 deg
var TF_STEER_SMOOTH_M = 600.0;   # m   the averaging either side
var TF_STEER_SMOOTH_N = 8;       #     in this many steps
var tf_offset = func(tf, s) {
    if (tf["plan"] == nil or !size(tf.plan)) return 0.0;
    var sum = 0.0;
    for (var k = 0; k <= TF_STEER_SMOOTH_N; k += 1) sum += tf_offset_lin(tf, s + TF_STEER_SMOOTH_M * (2.0 * k / TF_STEER_SMOOTH_N - 1.0));
    return sum / (TF_STEER_SMOOTH_N + 1);
};
var tf_offset_lin = func(tf, s) {   #CLAUDE~ 0.31.0: was tf_offset, the plan's straight pieces
    var pl = tf["plan"];
    if (pl == nil or !size(pl)) return 0.0;
    var n = size(pl);
    if (s <= pl[0][0]) return pl[0][1];
    if (s >= pl[n - 1][0]) return pl[n - 1][1];
    var lo = 0;  var hi = n - 1;
    while (hi - lo > 1) { var mid = int((lo + hi) / 2);  if (pl[mid][0] <= s) lo = mid;  else hi = mid; }
    return pl[lo][1] + (pl[hi][1] - pl[lo][1]) * (s - pl[lo][0]) / math.max(pl[hi][0] - pl[lo][0], 1.0);
};

#CLAUDE+ The terrain follower for run m on path, course c; o its options: clear_ft, clear_water_ft, and any TF_ setting by its name in lower case
var tf_new = func(m, path, c, o) {
    o = (typeof(o) == "hash") ? o : {};
    var s0 = [];  var tot = 0.0;
    foreach (var e; path) { append(s0, tot);  tot += e.len; }
    var tf = { path: path, s0: s0, total: tot, lat0: c.points[0].lat, lon0: c.points[0].lon,
               S: [], front: 0.0, changed: 1, H: [], calls: 0, unknown: 0,
               clear: (o["clear_ft"] != nil) ? o.clear_ft : TF_CLEAR_FT, clear_w: (o["clear_water_ft"] != nil) ? o.clear_water_ft : TF_CLEAR_WATER_FT,
               coarse_s: o["coarse_s"] or TF_COARSE_S, fine_s: o["fine_s"] or TF_FINE_S, coarse_m: o["coarse_m"] or TF_COARSE_M,
               fine_m: o["fine_m"] or TF_FINE_M, refine_m: o["refine_m"] or TF_REFINE_M, lateral_m: (o["lateral_m"] != nil) ? o.lateral_m : TF_LATERAL_M,
               steer: (o["steer"] != nil) ? o.steer : 1, plan: nil,          # 0.31.0
               clear_leg: o["clear_leg"],                                    # 0.32.3: { leg number as a string: ft }, over land and water alike
               hold_leg: o["hold_leg"],                                      # 0.32.3: no climb before this leg for the ground beyond its start
               t: 0.0, score_t: 0.0, agl_sum: 0.0, agl_t: 0.0, agl_min: 1e9, agl_min_at: nil, exposed_t: 0.0, collided: 0, screen_t: 0.0, s_now: 0.0 };
    return tf;
};

#CLAUDE+ The element and distance along it at path distance s: [k, t]
var tf_at = func(tf, s) {
    var lo = 0;  var hi = size(tf.s0) - 1;
    while (lo < hi) { var mid = int((lo + hi + 1) / 2);  if (tf.s0[mid] <= s) lo = mid;  else hi = mid - 1; }
    return [lo, math.clamp(s - tf.s0[lo], 0.0, tf.path[lo].len)];
};

#CLAUDE+ One sample at path distance s: { s, h: the ground, m, the highest of the three points; water: all three water; ok: the middle answered }
var tf_sample = func(tf, s) {
    var kt = tf_at(tf, s);
    var e = tf.path[kt[0]];
    var p = course_elem_point(e, kt[1]);
    var tx = 1.0;  var ty = 0.0;
    if (e.kind == "line") { tx = e.ux;  ty = e.uy; }
    elsif (e.kind == "arc") { var a = e.a0 + e.dir * kt[1] / e.R;  tx = -e.dir * math.sin(a);  ty = e.dir * math.cos(a); }
    var yo = tf.steer ? tf_offset(tf, s) : 0.0;                         #CLAUDE+ 0.31.0: along the track planned, off the path
    p = [p[0] + ty * yo, p[1] - tx * yo];
    var h = nil;  var water = 1;  var ok = 0;
    foreach (var off; [0.0, tf.lateral_m, -tf.lateral_m]) {
        if (off != 0.0 and tf.lateral_m <= 0.0) continue;
        var ll = course_ll(tf.lat0, tf.lon0, p[0] + ty * off, p[1] - tx * off);
        tf.calls += 1;
        var gi = call(func { return geodinfo(ll.lat, ll.lon); }, [], nil, nil, var err = []);
        if (size(err) or gi == nil or gi[0] == nil) continue;
        if (off == 0.0) ok = 1;
        if (h == nil or gi[0] > h) h = gi[0];
        if (gi[1] == nil or gi[1]["solid"] == nil or gi[1].solid) water = 0;
    }
    if (h == nil) water = 0;
    return { s: s, h: h, water: water, ok: ok and h != nil, fine: 0, y: yo, leg: e.leg };   #CLAUDE~ 0.32.3: leg
};

#CLAUDE+ Each tick: the coarse front moved on, the fine window refined, the unanswered asked again, the old dropped, the heights made again if
#CLAUDE+ anything changed. s_now, the aircraft's distance along the path; v, its speed, m/s.
var tf_update = func(tf, self, s_now, v) {
    tf.s_now = s_now;
    #CLAUDE+ 0.31.0: the steering first, on its own budget; where its plan changed, the height samples taken along the old track are dropped
    #CLAUDE+ from the first that is now off the track, and the coarse front goes back there
    if (tf.steer) {
        tf_steer_update(tf, s_now, TF_MAX_CALLS);
        if (tf.plan_changed) {
            tf.plan_changed = 0;
            var cutk = -1;
            forindex (var i; tf.S) {
                var q = tf.S[i];
                if (q.s <= s_now + 50.0) continue;
                if (math.abs((q["y"] or 0.0) - tf_offset(tf, q.s)) > TF_STEER_RESAMPLE_M) { cutk = i;  break; }
            }
            if (cutk >= 0) {
                tf.front = tf.S[cutk].s;
                tf.S = subvec(tf.S, 0, cutk);
                if (size(tf.S)) tf.S[size(tf.S) - 1].fine = 0;
                tf.changed = 1;
            }
        }
    }
    var budget = TF_MAX_CALLS;
    var c0 = tf.calls;
    var spent = func { return tf.calls - c0; };
    var far = math.min(tf.total, s_now + math.max(v, 50.0) * tf.coarse_s);
    while (tf.front <= far and spent() < budget) {
        var q0 = tf_sample(tf, tf.front);  q0.t_ask = tf.t;
        append(tf.S, q0);  tf.changed = 1;
        if (tf.front >= tf.total) { tf.front = tf.total + 1.0;  break; }
        tf.front = math.min(tf.front + tf.coarse_m, tf.total);
    }
    #CLAUDE+ the unanswered, again, nearest first, each no sooner than TF_RETRY_S after it was last asked
    if (tf.t >= (tf["retry_t"] or 0.0)) forindex (var i; tf.S) {      #CLAUDE~ 0.31.0: a failed retry holds all retries back, not only its own
        if (spent() >= budget) break;
        var q = tf.S[i];
        if (q.ok or q.s < s_now - 100.0) continue;
        var r = tf_sample(tf, q.s);
        r.t_ask = tf.t;
        if (r.ok) { r.fine = q.fine;  tf.S[i] = r;  tf.changed = 1; }
        else { tf.S[i].t_ask = tf.t;  tf.retry_t = tf.t + TF_RETRY_S;  break; }   # scenery loads outwards: if the nearest is not in, the farther are not either
    }
    #CLAUDE+ the fine window: split an interval where its middle leaves the straight line by more than refine_m
    var fine_end = s_now + math.max(v, 50.0) * tf.fine_s;
    var i = 0;
    while (i + 1 < size(tf.S) and spent() < budget) {
        var a = tf.S[i];  var b = tf.S[i + 1];
        if (a.s > fine_end) break;
        if (b.s < s_now or a.fine or !a.ok or !b.ok or b.s - a.s <= 1.5 * tf.fine_m) { i += 1;  continue; }
        var mq = tf_sample(tf, 0.5 * (a.s + b.s));
        var dev = mq.ok ? math.abs(mq.h - 0.5 * (a.h + b.h)) : 1e9;
        #CLAUDE+ a straight stretch is marked, and its middle kept as well: the sample is paid for
        var nv = [];  for (var k = 0; k <= i; k += 1) append(nv, tf.S[k]);
        append(nv, mq);
        for (var k = i + 1; k < size(tf.S); k += 1) append(nv, tf.S[k]);
        tf.S = nv;  tf.changed = 1;
        if (dev <= tf.refine_m) { tf.S[i].fine = 1;  tf.S[i + 1].fine = 1;  i += 2; }
    }
    #CLAUDE+ the old, behind
    var cut = 0;
    while (cut + 1 < size(tf.S) and tf.S[cut + 1].s < s_now - TF_KEEP_BEHIND_M) cut += 1;
    if (cut > 0) { tf.S = subvec(tf.S, cut);  tf.changed = 1; }
    if (tf.changed) { tf_heights(tf, self, v);  tf.changed = 0; }
};

#CLAUDE+ The height wanted, ft, at each sample, into tf.H
var tf_heights = func(tf, self, v) {
    var n = size(tf.S);
    var H = setsize([], n);
    if (!n) { tf.H = H;  return; }
    var hk = -1e9;  foreach (var q; tf.S) if (q.ok and q.h > hk) hk = q.h;
    tf.unknown = 0;
    forindex (var i; tf.S) {
        var q = tf.S[i];
#CLAUDE-        if (q.h != nil) H[i] = q.h / 0.3048 + (q.water ? tf.clear_w : tf.clear);
        var cl = (q.water ? tf.clear_w : tf.clear);                                                       #CLAUDE+ 0.32.3: the leg's own clearance
        if (tf["clear_leg"] != nil and q["leg"] != nil and tf.clear_leg[sprintf("%d", q.leg)] != nil) cl = tf.clear_leg[sprintf("%d", q.leg)];
        if (q.h != nil) H[i] = q.h / 0.3048 + cl;   #CLAUDE~ 0.32.3: cl
        else { H[i] = ((hk > -1e8) ? hk / 0.3048 : self.alt_ft) + TF_UNKNOWN_FT;  tf.unknown += 1; }
    }
    v = math.max(v, 30.0);
    var cr = (self.perf["climb_rate"] or 2000.0) * 0.00508;          # ft/min to m/s
    #CLAUDE+ the zoom on the speed in hand counts for a fast aircraft, not for a slow one: TF_CLIMB_MULT from 120 m/s, nothing more below 70 m/s;
    #CLAUDE+ and the steady climb at the course's speed taken as 90 % of the best. A Dr.I at 100 kt fell short of a 400 m ridge planned at 1.5 times
    var mult = 1.0 + (TF_CLIMB_MULT - 1.0) * math.clamp((v - 70.0) / 50.0, 0.0, 1.0);
    var gc = math.clamp(math.asin(math.clamp(0.9 * cr / v, 0.0, 1.0)) * R2D * mult, TF_CLIMB_MIN_DEG, TF_CLIMB_MAX_DEG);
    var tc = math.tan(gc * D2R);  var td = math.tan(TF_DESCENT_DEG * D2R);
#CLAUDE-    for (var i = n - 2; i >= 0; i -= 1) H[i] = math.max(H[i], H[i + 1] - tc * (tf.S[i + 1].s - tf.S[i].s) / 0.3048);
    #CLAUDE~ 0.32.3: tf.hold_leg: the ground from that leg on is not climbed for before it. The drop run holds its height to the release point,
    #CLAUDE~ where the aircraft, 6 t lighter, climbs far better than the follower would plan for; ff_drop_run checks that climb clears the ground
    var hl = tf["hold_leg"];
    var cut = func(i) { return hl != nil and tf.S[i]["leg"] != nil and tf.S[i + 1]["leg"] != nil and tf.S[i].leg < hl and tf.S[i + 1].leg >= hl; };
    for (var i = n - 2; i >= 0; i -= 1) if (!cut(i)) H[i] = math.max(H[i], H[i + 1] - tc * (tf.S[i + 1].s - tf.S[i].s) / 0.3048);
    for (var i = 1; i < n; i += 1) H[i] = math.max(H[i], H[i - 1] - td * (tf.S[i].s - tf.S[i - 1].s) / 0.3048);
    #CLAUDE+ the pull-up's length: the arc that turns the path up to the climb angle at TF_PULL_G
    var w = v * v / (g * math.max(TF_PULL_G - 1.0, 0.2)) * gc * D2R;
    var Hm = setsize([], n);
    var j = 0;
    for (var i = 0; i < n; i += 1) {
        var mx = H[i];
        if (j < i) j = i;
#CLAUDE-        for (var k = i; k < n and tf.S[k].s <= tf.S[i].s + w; k += 1) if (H[k] > mx) mx = H[k];
        for (var k = i; k < n and tf.S[k].s <= tf.S[i].s + w; k += 1) { if (k > i and cut(k - 1)) break;  if (H[k] > mx) mx = H[k]; }   #CLAUDE~ 0.32.3: hold_leg
        Hm[i] = mx;
    }
    tf.H = Hm;  tf.gc_deg = gc;  tf.pull_m = w;
};

#CLAUDE+ The height wanted, ft, at path distance s: between the samples on either side; beyond the last, the last
var tf_height = func(tf, s, fallback) {
    var n = size(tf.S);
    if (!n or size(tf.H) != n) return fallback;
    if (s <= tf.S[0].s) return tf.H[0];
    if (s >= tf.S[n - 1].s) return tf.H[n - 1];
    var lo = 0;  var hi = n - 1;
    while (hi - lo > 1) { var mid = int((lo + hi) / 2);  if (tf.S[mid].s <= s) lo = mid;  else hi = mid; }
    var f = (s - tf.S[lo].s) / math.max(tf.S[hi].s - tf.S[lo].s, 0.1);
    return tf.H[lo] + (tf.H[hi] - tf.H[lo]) * f;
};

#CLAUDE+ The highest height wanted from path distance a to b, ft: what the guidance aims for, so that it does not begin to level off for the far
#CLAUDE+ side of a crest before it has crossed it. Aimed at the height at the reference point alone, an F-15 crossed a steep 250 m ridge 53 ft low.
var tf_height_max = func(tf, a, b, fallback) {
    var h = tf_height(tf, b, fallback);
    h = math.max(h, tf_height(tf, a, fallback));
    var n = size(tf.S);
    if (n and size(tf.H) == n) for (var i = 0; i < n; i += 1) {
        if (tf.S[i].s < a) continue;
        if (tf.S[i].s > b) break;
        if (tf.H[i] > h) h = tf.H[i];
    }
    return h;
};

#CLAUDE+ The score, every TF_SCORE_S: the height above the ground under the aircraft, its mean and least, the time exposed, a collision
var tf_score = func(tf, self, m, dt) {
    tf.score_t += dt;
    if (tf.score_t < TF_SCORE_S) return;
    var step = tf.score_t;  tf.score_t = 0.0;
    var pos = own_position(self);
    var gi = call(func { return geodinfo(pos.lat, pos.lon); }, [], nil, nil, var err = []);
    if (size(err) or gi == nil or gi[0] == nil) return;
    var agl = self.alt_ft - gi[0] / 0.3048;
    tf.agl_sum += agl * step;  tf.agl_t += step;
    if (agl < tf.agl_min) { tf.agl_min = agl;  tf.agl_min_at = m.t; }
    if (agl > TF_EXPOSE_FT) tf.exposed_t += step;
    if (agl <= 0.0) tf.collided = 1;
};

#CLAUDE+ The result, at the end of the run
var tf_report = func(self, m, outcome) {
    var tf = m.tf;
    var mean = (tf.agl_t > 0.0) ? tf.agl_sum / tf.agl_t : 0.0;
    var r = { outcome: outcome, course: m.c.name, t: m.t, agl_mean_ft: mean, agl_min_ft: (tf.agl_min < 1e8) ? tf.agl_min : nil, exposed_s: tf.exposed_t,
              collided: tf.collided, calls: tf.calls, km: tf.total / 1000.0,
              steer: tf.steer, y_max_m: tf["y_max"] or 0.0, y_mean_m: (tf.steer and tf.y_t > 0.0) ? tf.y_sum / tf.y_t : 0.0 };   #CLAUDE~ 0.31.0: the offsets
    self.last_tf = r;
    print(sprintf("terrain following \"%s\" %s: %.0f s for %.0f km; %.0f ft above the ground on average, %s at the least; %.0f s above %.0f ft; %s; %d geodinfo calls",
                  r.course, outcome, r.t, r.km, mean, (r.agl_min_ft != nil) ? sprintf("%.0f ft", r.agl_min_ft) : "not known", r.exposed_s, TF_EXPOSE_FT,
                  r.collided ? "HIT THE GROUND" : "no collision", r.calls));
    if (r.steer) print(sprintf("terrain following: off the line up to %.0f m, %.0f m on average", r.y_max_m, r.y_mean_m));   #CLAUDE+ 0.31.0
    race_say(m, sprintf("%s %s: %.0f s, mean %.0f ft, least %s, exposed %.0f s%s", r.course, outcome, r.t, mean, (r.agl_min_ft != nil) ? sprintf("%.0f ft", r.agl_min_ft) : "?",
                        r.exposed_s, r.collided ? ", HIT THE GROUND" : ""), (r.collided or outcome != "completed") ? "out" : "good");
};

#CLAUDE+ Each course tick with terrain following: the sampler moved on, the score kept, a collision ends the run, progress on screen
var tf_tick = func(self, m, w, dt) {
    var tf = m.tf;
    tf.t += dt;
    var v = self.speed * kts_to_mps;
    tf_update(tf, self, tf.s0[m.k] + math.clamp(w.t, 0.0, m.path[m.k].len), v);
    tf_score(tf, self, m, dt);
    if (tf.steer) { var yn = math.abs(tf_offset(tf, tf.s_now));  tf.y_sum += yn * dt;  tf.y_t += dt;  if (yn > tf.y_max) tf.y_max = yn; }   #CLAUDE+ 0.31.0
    if (tf.collided) { print("terrain following: the fSim aircraft hit the ground");  course_finish(self, m, "collision");  return 0; }
    tf.screen_t += dt;
    if (tf.screen_t >= TF_SCREEN_S) {
        tf.screen_t = 0.0;
        race_say(m, sprintf("%.0f km to go, %.0f ft above the ground on average", (tf.total - tf.s_now) / 1000.0, (tf.agl_t > 0.0) ? tf.agl_sum / tf.agl_t : 0.0));
    }
    return 1;
};

var start_course = func(self, opts = nil) {
    opts = opts or {};
    var c = opts["course"];
    if (typeof(c) == "scalar") c = COURSES[c];
    if (c == nil) {
        print("course refused: no such course" ~ (typeof(opts["course"]) == "scalar" ? " \"" ~ opts.course ~ "\"" : "") ~ "; loaded: " ~ string.join(", ", keys(COURSES)));
        self.last_course = { outcome: "refused" };
        return nil;
    }
    if (self["on_ground"]) { print("course refused: on the ground; take off first");  self.last_course = { outcome: "refused" };  return nil; }
    var nerr = 0;
    foreach (var pr; c["problems"] or []) if (pr.level == "error") nerr += 1;
    if (nerr and !opts["force"]) { print("course refused: the course has errors");  self.last_course = { outcome: "refused" };  return nil; }
    var laps = c.loop ? math.max(int(opts["laps"] or 1), 1) : 1;
    var p0 = course_xy_now(self, c);
    var wind = math.sqrt((self["wind_e"] or 0.0) * (self["wind_e"] or 0.0) + (self["wind_n"] or 0.0) * (self["wind_n"] or 0.0));
    var path = course_path(c, { xy: p0, alt_ft: self.alt_ft }, laps, wind);
    var m = {
        name: "course", phase: "fly", t: 0.0, c: c, path: path, k: 0, laps: laps,
        lap_t0: nil, lap_times: [], stats: [], st: nil, gate: nil, gate_s: nil,
        bank_max: 0.0, n_max: 0.0, update: update_course,
        abort: func(self, m) { course_finish(self, m, "aborted"); }   #CLAUDE+ 0.22.2
    };
    if (c.loop) {
        var l1 = c.legs[0];  var ln = c.legs[size(c.legs) - 1];
        var gx = math.sin(l1.course_deg * D2R) + math.sin(ln.course_deg * D2R);
        var gy = math.cos(l1.course_deg * D2R) + math.cos(ln.course_deg * D2R);
        var gl = math.sqrt(gx * gx + gy * gy);
        m.gate = (gl > 0.01) ? [gx / gl, gy / gl] : [math.sin(l1.course_deg * D2R), math.cos(l1.course_deg * D2R)];
    }
    var d1 = 0.0;
    foreach (var e; path) { if (e.lap > 0) break;  d1 += e.len; }
    var rmin = 1e9;
    foreach (var e; path) if (e.kind == "arc" and e.R < rmin) rmin = e.R;
    print(sprintf("course phase 0: \"%s\", %d legs%s, %.1f km to point 1, then %.1f km; %s; %d warnings%s",
                  c.name, size(c.legs), c.loop ? sprintf(", %d laps", laps) : "", d1 / 1000.0, c.length_m * (c.loop ? laps : 1) / 1000.0,
                  (rmin < 1e9) ? sprintf("tightest corner %.0f m radius", rmin) : "no corners", size(c.warnings), size(c.warnings) ? ": " ~ c.warnings[0] ~ (size(c.warnings) > 1 ? " ..." : "") : ""));
    m.st = course_stats_new(path[0]);
    if (opts["on_finish"] != nil) m.on_finish = opts.on_finish;   #CLAUDE+ 0.32.3: the drop run's climb-away
    #CLAUDE+ 0.30.0: terrain following, the height from the ground ahead; the pull-up and push-over the plan allows for given to the guidance
    if (opts["tf"] != nil) {
        m.tf = tf_new(m, path, c, opts.tf);
        if (m.tf.steer) tf_steer_new(m.tf, c);                        #CLAUDE+ 0.31.0: steering round high ground
        m.gamma_g = TF_PULL_G - 1.0;  m.gamma_g_down = 1.0 - TF_PUSH_G;
        m.screen = (opts["screen"] != nil) ? opts.screen : RACE_SCREEN;
        if (m.screen) { race_screen_clear();  race_say(m, sprintf("%s: terrain following, %.0f km, %.0f ft over land, %.0f ft over water", c.name, m.tf.total / 1000.0, m.tf.clear, m.tf.clear_w), "head"); }
        self.last_tf = nil;
    }
    self.last_course = nil;
    self.aerobatic = 1;
    self.wa_mu = nil;  self.wa_l = nil;   #CLAUDE+ 0.26.0
    self.manoeuvre = m;
    return m;
};

#CLAUDE+ Statistics per leg: started on the leg's line, closed when the next leg's line starts. On the join, leg 0.
var course_stats_new = func(e) { return { leg: e.leg, lap: e.lap, to: e.to, pt: e.pt, t0: nil, t: 0.0, xte_max: 0.0, xte_sq: 0.0, n: 0, h_err_max: 0.0, d_point: 1e9 }; };

#CLAUDE+ The height wanted on element e at distance t along it, ft above sea level. 0.22.1: from the legs, course_leg_h, so a leg set above ground
#CLAUDE+ follows the ground; the first half of an arc is on the leg coming in, the second half on the leg going out.
var course_elem_h = func(e, t) {
    if (course_is3(e)) return course_elem3(e, t).p[2] / 0.3048;   #CLAUDE+ 0.26.0
    if (e["h_a"] != nil) return e.h_a + (e.h_b - e.h_a) * math.clamp(t / math.max(e.len, 0.1), 0.0, 1.0);   #CLAUDE+ 0.25.1: a race element's own heights, ft
    if (e.kind == "line") return course_leg_h(e.lg, e.s0 + t);
    var half = 0.5 * e.len;
    if (t < half) return course_leg_h(e.lg_in, e.sin0 + e.lead * t / half);
    return course_leg_h(e.lg_out, e.lead * (t - half) / half);
};

var update_course = func(self, dt) {
    var m = self.manoeuvre;
    m.t += dt;
    var path = m.path;
    var last = size(path) - 1;
    var p = course_xy_now(self, m.c);
    var vg = [self.v_east, self.v_north];
    var vgl = math.max(math.sqrt(vg[0] * vg[0] + vg[1] * vg[1]), 1.0);
    var v = self.speed * kts_to_mps;
    if (m.st.t0 == nil) m.st.t0 = m.t;

    #CLAUDE+ laps are timed at a gate through point 1, across the mean of the last leg's and leg 1's directions, as a start and finish line:
    #CLAUDE+ a fly-by corner does not pass the point itself. Point 1 is the origin of the course's coordinates.
    if (m.gate != nil) {
        var gs = p[0] * m.gate[0] + p[1] * m.gate[1];
        var gd = math.abs(p[0] * m.gate[1] - p[1] * m.gate[0]);
        if (m.gate_s != nil and m.gate_s < 0.0 and gs >= 0.0 and gd < 3000.0) {
            if (m.lap_t0 != nil) {
                append(m.lap_times, m.t - m.lap_t0);
                print(sprintf("course: lap %d of %d in %.1f s", size(m.lap_times), m.laps, m.t - m.lap_t0));   #CLAUDE+ 0.22.1
            }
            m.lap_t0 = m.t;
        }
        m.gate_s = gs;
    }

    #CLAUDE+ the element: move on when the aircraft passes its end
    var p3 = [p[0], p[1], self.alt_ft * 0.3048];                   #CLAUDE+ 0.26.0
    var e = path[m.k];
#CLAUDE-    var w = course_elem_where(e, p);
    var w = course_is3(e) ? course_elem_where3(e, p3, m["t_last"]) : course_elem_where(e, p);   #CLAUDE~ 0.26.0
    if (e.kind == "pivot") w = { t: 0.0, xte: 0.0 };                  #CLAUDE+ 0.26.1
    #CLAUDE+ 0.26.1: a hammerhead's line up ends when the speed has fallen to RACE_HH_VPIV, wherever that is
    if (e["hh_up"] != nil and self.v_up < RACE_HH_VPIV) { m.k += 1;  e = path[m.k];  w = { t: 0.0, xte: 0.0 }; }
    while (w.t >= e.len and m.k < last and e.kind != "pivot"
           and !(e["hh_up"] != nil and self.v_up >= RACE_HH_VPIV and w.t < e.len + RACE_HH_UP_EXTRA_M)) {   #CLAUDE~ 0.26.1: not past a pivot, nor off the line up too fast
        m.k += 1;
        e = path[m.k];
#CLAUDE-        w = course_elem_where(e, p);
        w = course_is3(e) ? course_elem_where3(e, p3, 0.0) : ((e.kind == "pivot") ? { t: 0.0, xte: 0.0 } : course_elem_where(e, p));   #CLAUDE~ 0.26.0; 0.26.1 pivot
        if (e.kind == "line" and (e.leg != m.st.leg or e.lap != m.st.lap)) {
            var old = m.st;
            course_seg_close(self, m);
            m.st = course_stats_new(e);
            m.st.t0 = m.t;
            course_point_log(m, old, w.t);
        }
    }
    if (m.k == last and w.t >= e.len) { course_finish(self, m, "completed");  return; }
    m.t_last = w.t;                                                  #CLAUDE+ 0.26.0: the hint for an arc3
    if (m["tf"] != nil and !tf_tick(self, m, w, dt)) return;           #CLAUDE+ 0.30.0: terrain following
    if (e.kind == "pivot") {                                         #CLAUDE+ 0.26.1: the hammerhead's pivot flies itself
        race_pivot(self, m, e, dt);
        if ((self.n_load or 0.0) > m.n_max) m.n_max = self.n_load;
        if (m["on_tick"] != nil) m.on_tick(self, m, p, dt);
        return;
    }
    var xte = w.xte;
    #CLAUDE+ 0.31.0: the terrain follower's offset, the track to hold to the right of the path
    var steer_on = (m["tf"] != nil and m.tf.steer);
    if (steer_on) xte -= tf_offset(m.tf, m.tf.s_now);

    #CLAUDE+ L1 and the reference point, carried along the elements
    #CLAUDE+ 0.25.1: a race sets its own L1 time, bank limit, load cap and height gains in m; a course uses the COURSE_ constants
    var bmax = m["bank_max_deg"] or COURSE_MAX_BANK_DEG;
#CLAUDE-    var L1 = math.max(COURSE_L1_S * vgl, COURSE_L1_R * vgl * vgl / (g * math.tan(COURSE_MAX_BANK_DEG * D2R)));
    var L1 = math.max((m["l1_s"] or COURSE_L1_S) * vgl, COURSE_L1_R * vgl * vgl / (g * math.tan(bmax * D2R)));   #CLAUDE~ 0.25.1
    var ahead = (math.abs(xte) < L1) ? math.sqrt(L1 * L1 - xte * xte) : 0.0;
    var j = m.k;  var tj = math.clamp(w.t, 0.0, e.len);  var rem = ahead;
#CLAUDE-    while (tj + rem > path[j].len and j < last) { rem -= path[j].len - tj;  j += 1;  tj = 0.0; }
    #CLAUDE+ 0.25.1: a race gate's straight, gl, is looked along as if it went on, so the turn after it does not start before the gate
    while (tj + rem > path[j].len and j < last and !(path[j]["gl"] and !path[j + 1]["gl"])) { rem -= path[j].len - tj;  j += 1;  tj = 0.0; }   #CLAUDE~ 0.25.1
    var ej = path[j];
#CLAUDE-    var tr = math.min(tj + rem, ej.len);
    var tr = ej["gl"] ? tj + rem : math.min(tj + rem, ej.len);   #CLAUDE~ 0.25.1: beyond a gate straight's end, on its line
    var r = course_elem_point(ej, tr);
    if (steer_on) { var yr = tf_offset(m.tf, m.tf.s0[j] + tr);  var ur = tf_tangent(ej, tr);  r = [r[0] + ur[1] * yr, r[1] - ur[0] * yr]; }   #CLAUDE+ 0.31.0
    var dx = r[0] - p[0];  var dy = r[1] - p[1];
    var dl = math.max(math.sqrt(dx * dx + dy * dy), 1.0);
    #CLAUDE+ eta from the track to the reference point; behind the aircraft, the full turn the shorter way
    var sin_eta = (vg[0] * dy - vg[1] * dx) / (vgl * dl);
    var cos_eta = (vg[0] * dx + vg[1] * dy) / (vgl * dl);
#CLAUDE-    var a_max = g * math.tan(COURSE_MAX_BANK_DEG * D2R);
    var a_max = g * math.tan(bmax * D2R);   #CLAUDE~ 0.25.1
    var a_lat = (cos_eta > 0.0) ? 2.0 * vgl * vgl * sin_eta / L1 : ((sin_eta >= 0.0) ? a_max : -a_max);
    var rud_a = 0.0;                                                 #CLAUDE+ 0.27.1: m/s^2, positive to the left, for the rudder at a gate
    #CLAUDE+ 0.25.1: a race steers by the path's curvature a little ahead, RACE_FF_S, plus a spring and damper on the cross-track and its rate:
    #CLAUDE+ L1 alone settles in two or three L1 times, too slowly for a gate straight half a second after a turn
    if (m["ff"]) {
        var t_now = math.clamp(w.t, 0.0, e.len);
        var kap = course_mean_kappa(path, m.k, t_now + v * (RACE_FF_S - 0.5 * RACE_FF_WINDOW_S), t_now + v * (RACE_FF_S + 0.5 * RACE_FF_WINDOW_S));
        var tx = 0.0;  var ty = 0.0;
        if (e.kind == "arc") { var aa = math.atan2(p[1] - e.cy, p[0] - e.cx);  tx = -e.dir * math.sin(aa);  ty = e.dir * math.cos(aa); }
        elsif (e.kind == "line") { tx = e.ux;  ty = e.uy; }
        else { var q2 = course_elem3(e, math.clamp(w.t, 0.0, e.len));  tx = q2.T[0];  ty = q2.T[1]; }   #CLAUDE+ 0.26.0: a 3D element
        var xdot = vg[0] * ty - vg[1] * tx;                             # moving right of the path, m/s
        var wn = RACE_TRACK_WN;
        #CLAUDE+ near a gate the corrections fade out, as a pilot levels the wings for the gate and takes the small error with him: within
        #CLAUDE+ RACE_LEVEL_IN_S of the gate none, full again RACE_LEVEL_FADE_S further away
        var fade = 1.0;
        if (e["gl"]) {
            var dg = ((m.k + 1 <= last and path[m.k + 1]["gl"]) ? e.len - w.t : w.t) / math.max(vgl, 1.0);
            fade = math.clamp((dg - RACE_LEVEL_IN_S) / RACE_LEVEL_FADE_S, 0.0, 1.0);
        }
        a_lat = vgl * vgl * kap + fade * (wn * wn * xte + 2.0 * RACE_TRACK_ZETA * wn * xdot);
        rud_a = (1.0 - fade) * (wn * wn * xte + 2.0 * RACE_TRACK_ZETA * wn * xdot);   #CLAUDE+ 0.27.1: what the fade leaves, for the rudder
    }
    a_lat = math.clamp(a_lat, -a_max, a_max);                    # positive to the left
    var left = [-vg[1] / vgl, vg[0] / vgl, 0.0];

    #CLAUDE+ height: the path angle that reaches the height wanted at the reference point
    var h_ref = course_elem_h(ej, tr);
    if (m["tf"] != nil) h_ref = tf_height_max(m.tf, m.tf.s_now, m.tf.s0[j] + tr, h_ref);   #CLAUDE+ 0.30.0: the terrain follower's height, the highest up to the reference point
    var gam_cmd = math.clamp(math.atan2((h_ref - self.alt_ft) * 0.3048, dl), -COURSE_MAX_GAMMA_DEG * D2R, COURSE_MAX_GAMMA_DEG * D2R);
    var gam = (self.gamma_deg or 0.0) * D2R;
#CLAUDE-    var gl = COURSE_GAMMA_G * g;
#CLAUDE-    var a_up = math.clamp(COURSE_GAMMA_GAIN * (gam_cmd - gam) * v, -gl, gl);
    var gl = (m["gamma_g"] or COURSE_GAMMA_G) * g;                                          #CLAUDE~ 0.25.1
    var gd = (m["gamma_g_down"] != nil) ? m.gamma_g_down * g : gl;                         #CLAUDE+ 0.25.1: a race pushes less, so the lift keeps a direction
    var a_up = math.clamp((m["gamma_gain"] or COURSE_GAMMA_GAIN) * (gam_cmd - gam) * v, -gd, gl);   #CLAUDE~ 0.25.1
    #CLAUDE+ 0.31.0: following the terrain, in a push-over the sideways pull is held to what TF_BANK_MAX_DEG gives with the lift that is holding the
    #CLAUDE+ aircraft up: beyond a col, with little lift, the full sideways demand banked the Mosquito to 64 deg. Not in level flight or a pull-up, where
    #CLAUDE+ the corners need the full bank: held to 45 deg there, the F-15 and the Spitfire ran wide of a corner over unsampled ground. Applied here
    #CLAUDE+ only, not to the bank the look-ahead distance is worked from: a longer look-ahead aims at the height farther on, and the pull-up comes late
    if (m["tf"] != nil and a_up < 0.0) { var lat_lim = math.max(g + a_up, 0.3 * g) * math.tan(math.min(bmax, TF_BANK_MAX_DEG) * D2R);  a_lat = math.clamp(a_lat, -lat_lim, lat_lim); }
    var va = [self.v_east - (self["wind_e"] or 0.0), self.v_north - (self["wind_n"] or 0.0), self.v_up];
    var vh = v3unit(va);
    var up = v3unit(v3sub([0.0, 0.0, 1.0], v3scale(vh, vh[2])));
    var a = v3add(v3scale(left, a_lat), v3scale(up, a_up));

    #CLAUDE+ the lift for it, in wind-axes mode
    var lf = lift_for_accel(va, a);
    var qS = 0.5 * air_density(self.alt_ft * 0.3048) * v * v * self.perf.wing_area_m2;
    var n_lim = math.min(0.9 * (self.perf["n_max_pos"] or 6.0), 0.85 * qS * CL_MAX * cl_mult_now(self) / weight_N);
    if (m["n_cap"] != nil) n_lim = math.min(n_lim, m.n_cap);   #CLAUDE+ 0.25.1: a race keeps under its g limit
    var n_cmd = math.clamp(lf.n, 0.0, n_lim);
#CLAUDE-    self.wind_att = { mu: wrap180(lf.roll_deg), alpha: alpha_for_load(self, n_cmd, qS) * R2D };
    #CLAUDE+ 0.30.1: with little lift asked for, its direction is the roll, and as the load nears 0 g in a push-over that direction swings on any
    #CLAUDE+ small sideways demand: Rob's Mosquito, the ground falling away beyond a ridge, rolled past 45 deg one way and then the other. Below
    #CLAUDE+ COURSE_ROLL_HOLD_N the roll is held where it was, eased back towards wings level at COURSE_ROLL_EASE_DPS: so little lift turns the
    #CLAUDE+ aircraft hardly at all whichever way it points
    var mu_c = wrap180(lf.roll_deg);
    if (lf.n < COURSE_ROLL_HOLD_N and m["mu_last"] != nil) {
        var ease = COURSE_ROLL_EASE_DPS * dt;
        mu_c = m.mu_last - math.clamp(m.mu_last, -ease, ease);
    }
    m.mu_last = mu_c;
    self.wind_att = { mu: mu_c, alpha: alpha_for_load(self, n_cmd, qS) * R2D };   #CLAUDE~ 0.30.1: the roll held at a low load
    #CLAUDE+ 0.27.0: knife-edge through a knife crossing, a knife gate or a quadro's pass. From where the roll to 90 deg at the roll rate, plus
    #CLAUDE+ RACE_KNIFE_PAD_S, ends at the pylons until RACE_KNIFE_OUT_S past them, the lift is held level, to the side of the wing down, and the force
    #CLAUDE+ wanted is split: across the gate by the lift, with the angle of attack; up, against gravity and for the height, by the rudder's side force,
    #CLAUDE+ with wind_att.beta, within beta_max_deg. Before and after, the race's own steering, so the roll back level and into the turn is as usual
    #CLAUDE+ 0.27.1: the last of the line-up at an air or start gate by rudder, wings level: near the gate the race's corrections fade out so the wings
    #CLAUDE+ come level, and since 0.25.3 the error left was taken through the gate; the part faded out is now flown by the side force instead, with
    #CLAUDE+ sideslip, within beta_max_deg, as a racer lines up with his feet. Positive beta, nose right, pushes right, so a correction left is negative
    if (m["ff"] and e["gl"] and e["knife"] == nil and rud_a != 0.0) {
        var bmg = math.min(self.perf["beta_max_deg"] or SIDE_BETA_MAX_DEG, RACE_GATE_BETA_DEG);   #CLAUDE~ 0.27.1: a little rudder, not a skid
        self.wind_att.beta = math.clamp(-rud_a * self.perf.mass_kg / math.max(qS, 1.0) / (self.perf["side_cy_rad"] or SIDE_CY_RAD) * R2D, -bmg, bmg);
    }
    var knife_on = 0;
    if (m["ff"] and e["knife"] != nil) {
        var bef = (m.k + 1 <= last and path[m.k + 1]["gl"]);
        var dto = bef ? e.len - w.t : -w.t;                              # to the crossing, along the path
        var kw2 = 0.5 * (e["kw"] or 0.0);
        var rrk = self.perf["max_roll_rate_aero"] or 90.0;
        if (dto <= vgl * (90.0 / rrk + RACE_KNIFE_PAD_S) + kw2 and dto >= -(kw2 + vgl * RACE_KNIFE_OUT_S)) {
            knife_on = 1;
            var vhl = math.max(math.sqrt(va[0] * va[0] + va[1] * va[1]), 1.0);
            var lft = [-va[1] / vhl, va[0] / vhl, 0.0];                  # level, to the left of the air velocity
            var lk = (e.knife == "L") ? lft : v3scale(lft, -1.0);        # the body's top: to the left with the left wing down
            var vk = v3unit(va);
            var sk = v3unit(v3cross(vk, lk));                            # where a nose-right sideslip pushes, the right wing
            var req = v3add(a, [0.0, 0.0, g]);                           # the force wanted, per kg, against gravity too
            req = v3sub(req, v3scale(vk, v3dot(req, vk)));
            var bmk = self.perf["beta_max_deg"] or SIDE_BETA_MAX_DEG;
            var sig = math.clamp(v3dot(req, sk) * self.perf.mass_kg / math.max(qS, 1.0) / (self.perf["side_cy_rad"] or SIDE_CY_RAD) * R2D, -bmk, bmk);
            self.wind_att = { ldir: lk, alpha: alpha_for_load(self, v3dot(req, lk) / g, qS) * R2D, beta: sig };
        }
    }
    #CLAUDE+ 0.26.0: in three dimensions, for a race on or near a vertical manoeuvre: the path's mean curvature vector ahead, as in 2D, and a spring
    #CLAUDE+ and damper on the error across the path in every direction; the lift is set as a direction, wind_att.ldir, which works vertically
#CLAUDE-    if (m["ff"]) {
    if (m["ff"] and !knife_on) {                                     #CLAUDE~ 0.27.0: not at knife-edge
        var t3 = math.clamp(w.t, 0.0, e.len);
        var wa3 = t3 + v * (RACE_FF_S - 0.5 * RACE_FF_WINDOW_S);  var wb3 = t3 + v * (RACE_FF_S + 0.5 * RACE_FF_WINDOW_S);
        if (course_is3(e) or course_window3(path, m.k, wa3, wb3)) {
            var q3 = course_elem3(e, t3);
            var vg3 = [self.v_east, self.v_north, self.v_up];
            var vv = v3len(vg3);
            var err = v3sub(q3.p, p3);  err = v3sub(err, v3scale(q3.T, v3dot(err, q3.T)));
            var vperp = v3sub(vg3, v3scale(q3.T, v3dot(vg3, q3.T)));
            var wn3 = RACE_TRACK_WN;
            var a3 = v3add(v3scale(course_mean_K3(path, m.k, wa3, wb3), vv * vv), v3sub(v3scale(err, wn3 * wn3), v3scale(vperp, 2.0 * RACE_TRACK_ZETA * wn3)));
#CLAUDE- var lf3 = lift_for_accel(va, a3);
#CLAUDE- var n3 = math.clamp(lf3.n, 0.0, n_lim);
#CLAUDE- #CLAUDE+ 0.26.1: on a 3D line with no turn coming, the lift keeps its direction and only the part of the correction along it is flown, as a
#CLAUDE- #CLAUDE+ pilot holds the wings still on a vertical line: otherwise each small correction across the line rolls the aircraft round it
#CLAUDE- var ff3 = v3len(course_mean_K3(path, m.k, wa3, wb3)) * vv * vv;
#CLAUDE- if (e.kind == "line3" and ff3 < RACE_LDIR_HOLD_N * g and self["wa_l"] != nil) {
#CLAUDE- n3 = math.clamp(lf3.n * v3dot(lf3.dir, self.wa_l), 0.0, n_lim);
#CLAUDE- lf3.n = 0.0;
#CLAUDE- }
#CLAUDE- #CLAUDE+ 0.26.1: when little lift is wanted, under RACE_LDIR_HOLD_N, its direction is noise: the lift keeps the direction it has, so the
#CLAUDE- #CLAUDE+ aircraft does not roll about on a vertical line
#CLAUDE- self.wind_att = { ldir: (lf3.n > RACE_LDIR_HOLD_N or self["wa_l"] == nil) ? lf3.dir : self.wa_l, mu: wrap180(lf3.roll_deg), alpha: alpha_for_load(self, n3, qS) * R2D };   #CLAUDE~ 0.26.1
#CLAUDE- if (self.wind_att.ldir == nil) self.wind_att.ldir = self["wa_l"];
            var lf3 = lift_for_accel(va, a3);
            #CLAUDE~ 0.26.2: the lift may be signed. Up to 0.26.1 the lift was always pulled towards its wanted direction, so on a vertical line each small
            #CLAUDE+ correction that changed side swung the aircraft through 180 deg about its own vertical axis, and the hold of 0.26.1 flew only the
            #CLAUDE+ part along the wings' normal, so an error across it was not corrected and a climb a few degrees off the vertical curved over.
            #CLAUDE+ Now: a small wanted lift, under RACE_PUSH_MAX_G, is flown by pull or push along whichever of +-dir is nearer where the lift is, so
            #CLAUDE+ the roll is never more than 90 deg; a part across the wings' normal under RACE_LDIR_HOLD_N g is not rolled for, only the part along
            #CLAUDE+ the normal is flown. A large lift is always a pull, rolling to it.
            var n_pos3 = n_lim;
            var n_neg3 = math.min(0.9 * math.abs(self.perf["n_max_neg"] or 3.0), n_lim);
            var ldir3 = lf3.dir;  var n3 = math.clamp(lf3.n, 0.0, n_pos3);
            var cur3 = self["wa_l"];
            #CLAUDE+ 0.26.4: a hammerhead's vertical lines are flown in the air, not over the ground. The roll is held and the air velocity is turned back
            #CLAUDE+ to the line's direction at RACE_LINE_DIR_K by pull or push in the plane of the wings; an error across the wings is left unless it
            #CLAUDE+ grows past RACE_LINE_ROLL_DEG, which a wind does not do. Held to the ground line, in 10 kt of wind the aircraft rolled 330 deg about
            #CLAUDE+ the climb, as the correction the wind needed went round the line. The wind's drift is taken out by the re-plan at the pivot
            var air3 = (e.kind == "line3" and (e["hh_up"] != nil or e["hh_dn"] != nil) and cur3 != nil);
            var sig3 = nil;                                              #CLAUDE+ 0.27.1: the sideslip on a hammerhead's line
            if (air3) {
                var vh3 = v3unit(va);  var va3 = v3len(va);
                if (m["line_k"] != m.k or m["line_l"] == nil) { m.line_k = m.k;  m.line_l = cur3;  m.line_roll = 0; }
                var lh3 = v3unit(v3sub(m.line_l, v3scale(vh3, v3dot(m.line_l, vh3))));
                var dv3 = v3sub(e.u3, v3scale(vh3, v3dot(e.u3, vh3)));            # the direction error, sin of the angle, across the velocity
                var ein3 = v3dot(dv3, lh3);
                var eout3 = v3len(v3sub(dv3, v3scale(lh3, ein3)));
                #CLAUDE+ an error across the wings cannot be pulled out, and gravity makes it grow as the speed falls, so the wings are rolled into it at
                #CLAUDE+ RACE_LINE_ROLL_DPS, the shorter way; once it lies in the plane of the wings it stays there, and only pull or push is needed
                #CLAUDE+ while rolling there is no pull for the error, only for gravity: pulling out the part in the plane of the wings as they turn left the
                #CLAUDE+ rest across them, and the error went round the line with the wings after it. The roll goes on until the error is in their plane
                #CLAUDE+ 0.27.1: the rudder first. The error across the wings is turned back at RACE_LINE_DIR_K by the side force, with sideslip along the
                #CLAUDE+ right wing, v x top, gravity's part across the wings included; only when that needs more than beta_max_deg, slow near the top, is the
                #CLAUDE+ roll below used. Fast, early in the climb, the rudder takes out what the wind left across the wings, so gravity has nothing to grow
                var sk3 = v3unit(v3cross(vh3, lh3));
                var eside3 = v3dot(dv3, sk3);
                var bmx3 = self.perf["beta_max_deg"] or SIDE_BETA_MAX_DEG;
                var sw3 = (RACE_LINE_DIR_K * va3 * eside3 + g * sk3[2]) * self.perf.mass_kg / math.max(qS, 1.0) / (self.perf["side_cy_rad"] or SIDE_CY_RAD) * R2D;
                sig3 = math.clamp(sw3, -bmx3, bmx3);
#CLAUDE-                if (m["line_k"] == m.k and !m["line_roll"] and eout3 > math.sin(RACE_LINE_ROLL_DEG * D2R)) m.line_roll = 1;
                if (m["line_k"] == m.k and !m["line_roll"] and eout3 > math.sin(RACE_LINE_ROLL_DEG * D2R) and math.abs(sw3) > bmx3) m.line_roll = 1;   #CLAUDE~ 0.27.1: and beyond the rudder
                if (m["line_roll"] and eout3 < math.sin(0.2 * RACE_LINE_ROLL_DEG * D2R)) m.line_roll = 0;
                if (m["line_roll"]) {
                    var tg3 = v3unit(dv3);
                    if (v3dot(tg3, lh3) < 0.0) tg3 = v3scale(tg3, -1.0);
                    var an3 = math.acos(math.clamp(v3dot(tg3, lh3), -1.0, 1.0));
                    var st3 = math.min(an3, RACE_LINE_ROLL_DPS * D2R * dt);
                    var pp3 = v3sub(tg3, v3scale(lh3, v3dot(tg3, lh3)));
                    if (v3len(pp3) > 1e-6) lh3 = v3unit(v3add(v3scale(lh3, math.cos(st3)), v3scale(v3unit(pp3), math.sin(st3))));
                    m.line_l = lh3;
                    ein3 = 0.0;
                }
                lf3 = lift_for_accel(va, v3scale(lh3, RACE_LINE_DIR_K * va3 * ein3));
                ldir3 = lh3;  n3 = math.clamp(lf3.n * v3dot(lf3.dir, lh3), -n_neg3, n_pos3);
            }
            if (!air3 and cur3 != nil and lf3.n < RACE_PUSH_MAX_G) {    #CLAUDE~ 0.26.4: not on a hammerhead's line
                var c3 = v3dot(lf3.dir, cur3);
                var perp3 = lf3.n * math.sqrt(math.max(1.0 - c3 * c3, 0.0));
                if (perp3 < RACE_LDIR_HOLD_N) { ldir3 = cur3;  n3 = math.clamp(lf3.n * c3, -n_neg3, n_pos3); }
                elsif (c3 < 0.0) { ldir3 = v3scale(lf3.dir, -1.0);  n3 = math.clamp(-lf3.n, -n_neg3, n_pos3); }
            }
            #CLAUDE+ 0.26.3: on a 3D line before an arc, the aircraft rolls to the arc's lift, towards its centre, in time: within the distance the roll
            #CLAUDE+ takes at the roll rate, plus RACE_PREROLL_PAD_S, of the arc. Only the part of the correction along that direction is flown meanwhile.
            #CLAUDE+ Before this the roll waited for the pull to pass RACE_PUSH_MAX_G and came in the pull-out itself: 145 deg in 1.5 s in a hammerhead in wind
            if (e.kind == "line3" and m.k + 1 <= last and path[m.k + 1].kind == "arc3" and cur3 != nil) {
                var cdir = v3scale(path[m.k + 1].e1, -1.0);
                var ang3 = math.acos(math.clamp(v3dot(cur3, cdir), -1.0, 1.0));
                var lead3 = vv * (ang3 / ((self.perf["max_roll_rate_aero"] or 90.0) * D2R) + RACE_PREROLL_PAD_S);
#CLAUDE-                if (e.len - t3 < lead3) { ldir3 = cdir;  n3 = math.clamp(lf3.n * v3dot(lf3.dir, cdir), -n_neg3, n_pos3); }
                if (e.len - t3 < lead3) { ldir3 = cdir;  n3 = math.clamp(lf3.n * v3dot(lf3.dir, cdir), -n_neg3, n_pos3);  sig3 = nil; }   #CLAUDE~ 0.27.1: no rudder while rolling to the pull-out
            }
#CLAUDE-            self.wind_att = { ldir: ldir3, mu: wrap180(lf3.roll_deg), alpha: alpha_for_load(self, n3, qS) * R2D };
            #CLAUDE~ 0.26.3: on a 3D line the angle of attack is held within RACE_LINE_ALPHA_DEG: slow, near the top of a hammerhead's climb, a correction
            #CLAUDE+ of a tenth of a g took 7 deg of alpha and the nose jumped about at the pitch rate
            var al3 = alpha_for_load(self, n3, qS) * R2D;
            if (e.kind == "line3") al3 = math.clamp(al3, -RACE_LINE_ALPHA_DEG, RACE_LINE_ALPHA_DEG);
#CLAUDE-            self.wind_att = { ldir: ldir3, mu: wrap180(lf3.roll_deg), alpha: al3 };
            self.wind_att = { ldir: ldir3, mu: wrap180(lf3.roll_deg), alpha: al3 };
            if (sig3 != nil) self.wind_att.beta = sig3;                    #CLAUDE+ 0.27.1
        }
    }
#CLAUDE-    hold_speed(self, e.speed_mps);
    if (e["hh_dn"] != nil) self.throttle = 0.0;                      #CLAUDE~ 0.26.1: idle in a hammerhead's dive
    elsif (e["hh_up"] != nil) self.throttle = RACE_HH_UP_THR;        #CLAUDE+ 0.26.1: and RACE_HH_UP_THR on its climb
    else hold_speed(self, e.speed_mps);

    #CLAUDE+ statistics: cross-track and height on the leg's line; the closest approach to its corner point
    var st = m.st;
    st.t = m.t - st.t0;
    if (e.kind == "line" and e.leg == st.leg) {
        var he = self.alt_ft - course_elem_h(e, w.t);
        if (math.abs(xte) > st.xte_max) st.xte_max = math.abs(xte);
        if (math.abs(he) > st.h_err_max) st.h_err_max = math.abs(he);
        st.xte_sq += xte * xte;  st.n += 1;
    }
    var dpx = p[0] - st.pt[0];  var dpy = p[1] - st.pt[1];
    var dp = math.sqrt(dpx * dpx + dpy * dpy);
    if (dp < st.d_point) st.d_point = dp;
    if (math.abs(self.roll) > m.bank_max) m.bank_max = math.abs(self.roll);
    if ((self.n_load or 0.0) > m.n_max) m.n_max = self.n_load;
    if (m["on_tick"] != nil) m.on_tick(self, m, p, dt);   #CLAUDE+ 0.25.1: a race's gates, penalties and limits
};

#CLAUDE+ 0.25.1: the mean curvature of a path from distance a to b along it, measured from the start of element k: + to the left, 1/m.
var course_mean_kappa = func(path, k, a, b) {
    var turn = 0.0;  var t0 = 0.0;
    for (var j = k; j < size(path); j += 1) {
        var e = path[j];
        var lo = math.max(a, t0);  var hi = math.min(b, t0 + e.len);
        if (hi > lo and e.kind == "arc") turn += e.dir * (hi - lo) / e.R;
        t0 += e.len;
        if (t0 >= b) break;
    }
    return turn / math.max(b - a, 0.1);
};

#CLAUDE+ 0.22.1: one line in the log as each course point is passed, when the line of the next leg begins: the point, how close the aircraft came
#CLAUDE+ to it in the turn, the next leg and how far it is round the path to the end of the lap, or of the course. t is the distance along the new
#CLAUDE+ line already flown.
var course_point_log = func(m, old, t) {
    if (old.leg == 0 and old.to == 0) return;
    if (m["race"] != nil) return;   #CLAUDE+ 0.25.1: a race logs its gates itself
    var c = m.c;
    var pt = c.points[math.mod(old.to - 1, size(c.points))];
    var e = m.path[m.k];
    var rem = e.len - t;
    for (var j = m.k + 1; j < size(m.path); j += 1) {
        if (c.loop and m.path[j].lap != e.lap) break;
        rem += m.path[j].len;
    }
    var nl = c.legs[e.leg - 1];
    var nb = c.points[math.mod(nl.to - 1, size(c.points))];
    print(sprintf("course: point %d %s reached at %.0f s, %.0f m from it in the turn; next leg %d to %s, %.2f km; %.1f km to the end of %s",
                  pt.n, pt.name, m.t, old.d_point, nl.n, nb.name, nl.length_m / 1000.0, rem / 1000.0,
                  c.loop ? sprintf("lap %d of %d", e.lap, m.laps) : "the course"));
};

var course_seg_close = func(self, m) {
    var st = m.st;
    append(m.stats, { leg: st.leg, lap: st.lap, to: st.to, t: st.t, xte_max_m: st.xte_max, xte_rms_m: (st.n > 0) ? math.sqrt(st.xte_sq / st.n) : 0.0,
                      h_err_max_ft: st.h_err_max, d_point_m: st.d_point });
};

var course_finish = func(self, m, outcome) {
    course_seg_close(self, m);
    var pe = m.c.points[math.mod(m.st.to - 1, size(m.c.points))];
    if (outcome == "completed") print(sprintf("course: point %d %s reached at %.0f s, %.0f m from it; end of the course", pe.n, pe.name, m.t, m.st.d_point));   #CLAUDE+ 0.22.1
    var xm = 0.0;  var hm = 0.0;
    foreach (var s; m.stats) if (s.leg > 0) { xm = math.max(xm, s.xte_max_m);  hm = math.max(hm, s.h_err_max_ft); }
    self.last_course = { outcome: outcome, course: m.c.name, laps: m.laps, t: m.t, lap_times: m.lap_times, legs: m.stats,
                         xte_max_m: xm, h_err_max_ft: hm, bank_max_deg: m.bank_max, n_max: m.n_max };
    var lc = self.last_course;
    var lt = [];  foreach (var x; lc.lap_times) append(lt, sprintf("%.1f", x));
    print(sprintf("course \"%s\" %s in %.0f s%s: cross-track within %.0f m and height within %.0f ft on the straights; bank up to %.0f deg, %.1f g",
                  lc.course, outcome, lc.t, size(lt) ? ", laps " ~ string.join(", ", lt) ~ " s" : "", xm, hm, m.bank_max, m.n_max));
    var sg = m.path[m.k];
    self.wind_att = nil;  self.wa_mu = nil;  self.wa_l = nil;  self.aerobatic = 0;   #CLAUDE~ 0.26.0: wa_l cleared too
    normalise_attitude(self);
    self.tgt_heading = (sg.kind == "line") ? wrap360(math.atan2(sg.ux, sg.uy) * R2D) : self.hdg;
    self.tgt_altitude_ft = course_elem_h(sg, sg.len);
    if (outcome == "aborted") { self.tgt_heading = self.hdg;  self.tgt_altitude_ft = self.alt_ft; }   #CLAUDE+ 0.22.2: hold where it is
    self.tgt_speed = sg.speed_mps / kts_to_mps;  self.auto_throttle = 1;
    self.manoeuvre = nil;
    if (m["on_finish"] != nil) m.on_finish(self, m, outcome);   #CLAUDE+ 0.25.1: a race's results
    if (m["tf"] != nil) tf_report(self, m, outcome);                  #CLAUDE+ 0.30.0
};

#CLAUDE~ 0.3.0: new. The base mode, run whenever no manoeuvre is active: heading hold, altitude hold and, if auto_throttle is on,
#CLAUDE+ speed hold. On the first tick after a manoeuvre it hands back the throttle: auto mode carries on holding tgt_speed;
#CLAUDE+ in manual mode the throttle the pilot had before the manoeuvre is restored (a manoeuvre can leave it at 0, e.g. after a dive).
var cruise = func(self, dt) {
    var pre = self.pre_manoeuvre;
    if (pre != nil) {
        if (!pre["auto"]) self.throttle = pre["thr"];
        self.pre_manoeuvre = nil;
    }
    self.brake_cmd = 0;   #CLAUDE+ 0.6.0: brakes are in whenever no manoeuvre is running
    if (self["on_ground"]) {   #CLAUDE+ 0.8.0: on the ground cruise holds the aircraft: wheel brakes on, idle, wings level; take-off is a manoeuvre
        self.wheel_brake = 1.0;
        self.throttle = 0.0;
#CLAUDE-        self.tgt_roll = 0.0;  self.tgt_pitch = 0.0;
        #CLAUDE+ 0.14.1: on a carrier deck, follow it: its height as the sea moves it, the ship's velocity and the deck's attitude
        var rw = self["runway"];
        if (rw != nil and rw["deck"]) carrier_follow_deck(self, rw);
        else { self.deck_pitch = 0.0;  self.deck_roll = 0.0; }
#CLAUDE-        self.tgt_roll = self["deck_roll"] or 0.0;  self.tgt_pitch = self["deck_pitch"] or 0.0;   #CLAUDE~ 0.14.1: the deck's attitude, 0 on land
        self.tgt_roll = self["deck_roll"] or 0.0;  self.tgt_pitch = (self["deck_pitch"] or 0.0) + ground_pitch_now(self);   #CLAUDE~ 0.28.2: plus a taildragger's ground attitude
        return;
    }
    update_roll_target(self, dt);
    update_pitch_target(self, dt);
    if (self.auto_throttle) hold_speed(self, self.tgt_speed * kts_to_mps);
};

########################## runways (0.8.0) ###########################
#CLAUDE+ Runway data from FlightGear's airportinfo: airportinfo(icao), or airportinfo(lat, lon) for the airport nearest the fSim aircraft. airportinfo()
#CLAUDE+ with no arguments would use the main FlightGear aircraft, not this one, so it is not used. Both ends of a runway are listed, each with its own id.
#CLAUDE+ runway_record(apt, rwy) turns one end into { icao, id, heading, length_m, width_m, displaced_m, avail_m, lat, lon, land_lat, land_lon, elev_ft }:
#CLAUDE+ lat and lon are the runway end, land_lat and land_lon the landing threshold after any displacement, elev_ft the terrain height from
#CLAUDE+ geodinfo at the runway end, or the airport elevation when the scenery there is not loaded.
#CLAUDE~ 0.8.1: was flat at that height. The far end is sampled too, elev_far_ft, and runway_ground_ft gives the height at any distance along the runway
#CLAUDE+ by straight interpolation; LFML 31R falls about 70 ft over its 3501 m. The slope is used for the ground height only, not as a force.
#CLAUDE+ 0.8.1.2: geodinfo returns a height only where FlightGear has scenery loaded, which is around the view. A runway far from the aircraft,
#CLAUDE+ such as LFLJ looked up from LFML, gets the airport elevation at both ends. Each end records its source in elev_src and elev_far_src,
#CLAUDE+ "terrain" or "airport"; runway_info shows it, and runway_refresh retries geodinfo every RUNWAY_TERRAIN_RETRY_S for an end still on
#CLAUDE+ the airport value, from runway_follow_ground, so a runway the aircraft has been placed on picks up the terrain once the scenery loads.
#CLAUDE+ Steep runways are not modelled as such: the slope moves the ground height but adds no force and does not pitch the aircraft.
#CLAUDE+ Take-off uses the end best aligned with a heading, runway_best_aligned. Landing scores every end long enough by the estimated time to reach a
#CLAUDE+ point on its extended centreline before the gate, the turn to that point, the flight to it and the turn onto the runway heading, runway_best_for_landing.
#CLAUDE+ Console: fSim.runway_info("LFML") lists the runways, the landing scores and the take-off and landing speeds.
#CLAUDE+ 0.8.0.1: airportinfo returns ghosts, FGAirport and FGRunway: read their fields as apt.elevation or rwy.threshold, never rwy["threshold"],
#CLAUDE+ which fails with extract from non-container. apt.runways itself is an ordinary hash keyed by runway id.
var RUNWAY_GLIDE_DEG     = 3.0;     # deg  approach path angle
var RUNWAY_GATE_AGL_FT   = 500.0;   # ft   approach gate height above the runway, on the glide path
var RUNWAY_AIM_M         = 300.0;   # m    aim point beyond the landing threshold
var RUNWAY_LENGTH_FACTOR = 1.3;     #      the runway available must exceed the estimated landing distance by this factor

var airport_of = func(self, icao = nil) {
    var apt = nil;
    if (icao != nil and icao != "") apt = airportinfo(icao);
    else {
        var pos = own_position(self);
        apt = airportinfo(pos.lat, pos.lon);
    }
    if (apt == nil) print("fSim: airport " ~ ((icao != nil and icao != "") ? icao : "near the aircraft") ~ " not found");
    return apt;
};

var runway_record = func(apt, rwy) {
    var disp = rwy.threshold or 0.0;   #CLAUDE~ 0.8.0.1: was rwy["threshold"]; a runway is an FGRunway ghost, which allows member access but not indexing
    var h  = rwy.heading * D2R;
    var ld = lat_lon_at(rwy.lat, rwy.lon, disp * math.sin(h), disp * math.cos(h));
    var elev_ft = (apt.elevation or 0.0) * 3.28084;
    var src = "airport";                                                  #CLAUDE+ 0.8.1.2: where the height came from
    var gi = geodinfo(rwy.lat, rwy.lon);
    if (gi != nil and gi[0] != nil) { elev_ft = gi[0] * 3.28084;  src = "terrain"; }   #CLAUDE~ 0.8.1.2: src set
    var far = lat_lon_at(rwy.lat, rwy.lon, rwy.length * math.sin(h), rwy.length * math.cos(h));   #CLAUDE+ 0.8.1: the far end, and its ground height
    var elev_far = elev_ft;
    var src_far = "airport";                                              #CLAUDE+ 0.8.1.2
    var gf = geodinfo(far.lat, far.lon);
    if (gf != nil and gf[0] != nil) { elev_far = gf[0] * 3.28084;  src_far = "terrain"; }   #CLAUDE~ 0.8.1.2: src_far set
#CLAUDE-    return { icao: apt.id, id: rwy.id, heading: rwy.heading, length_m: rwy.length, width_m: rwy.width or 0.0,   #CLAUDE~ 0.8.0.1: was rwy["width"]
    var rec = { icao: apt.id, id: rwy.id, heading: rwy.heading, length_m: rwy.length, width_m: rwy.width or 0.0,   #CLAUDE~ 0.27.4: kept as rec, was returned at once
             displaced_m: disp, avail_m: rwy.length - disp, lat: rwy.lat, lon: rwy.lon, land_lat: ld.lat, land_lon: ld.lon, elev_ft: elev_ft,
             far_lat: far.lat, far_lon: far.lon, elev_far_ft: elev_far,   #CLAUDE~ 0.8.1: far_lat, far_lon, elev_far_ft added
             elev_src: src, elev_far_src: src_far, retry_t: -99.0 };      #CLAUDE+ 0.8.1.2: height sources and the time of the last terrain retry
    runway_profile_sample(rec);                                       #CLAUDE+ 0.27.4: the height profile along the runway
    return rec;                                                       #CLAUDE+ 0.27.4
};

#CLAUDE+ 0.27.4 ########################## runway height profile ###########################
#CLAUDE+ Up to 0.27.3 the ground under a runway was a straight line between the heights at its two ends. FlightGear's scenery is not straight:
#CLAUDE+ Rob's profile of LFML 31R falls 50 ft in its first 2 km and 9 ft in the last 1.5 km, so the straight line stood up to 20 ft above the
#CLAUDE+ runway and the Edge 540 came to rest 17 ft above it. FlightGear's airport data has no height per runway end, so the scenery is sampled
#CLAUDE+ with geodinfo every RUNWAY_PROFILE_M along the centreline once, when the runway record is made: about 36 calls for a 3.5 km runway,
#CLAUDE+ none per tick. runway_ground_ft interpolates between the samples and runway_slope(rec, along) gives the local slope.
#CLAUDE+ A sample where the scenery is not loaded is filled from the straight line between the nearest known samples, or the ends, and is
#CLAUDE+ retried by runway_refresh with the ends. prof_missing counts them.
var RUNWAY_PROFILE_M = 100.0;   # m  spacing of the height samples along a runway

var runway_profile_sample = func(rec, only_missing = 0) {
    var L = math.max(rec.length_m, 1.0);
    var n = math.max(int(math.ceil(L / RUNWAY_PROFILE_M)), 1);
    var step = L / n;
    var h = rec.heading * D2R;
    if (!only_missing or rec["prof"] == nil) { rec.prof = setsize([], n + 1);  rec.prof_known = setsize([], n + 1);  rec.prof_step = step; }
    for (var i = 0; i <= n; i += 1) {
        if (only_missing and rec.prof_known[i]) continue;
        var d = i * step;
        var ll = lat_lon_at(rec.lat, rec.lon, d * math.sin(h), d * math.cos(h));
        var gi = geodinfo(ll.lat, ll.lon);
        if (gi != nil and gi[0] != nil) { rec.prof[i] = gi[0] * 3.28084;  rec.prof_known[i] = 1; }
        else rec.prof_known[i] = 0;
    }
    # fill the samples not loaded from the known ones either side, else from the end heights
    var missing = 0;
    for (var i = 0; i <= n; i += 1) {
        if (rec.prof_known[i]) continue;
        missing += 1;
        var a = i;  while (a >= 0 and !rec.prof_known[a]) a -= 1;
        var b = i;  while (b <= n and !rec.prof_known[b]) b += 1;
        var ha = (a >= 0) ? rec.prof[a] : rec.elev_ft;       var ia = (a >= 0) ? a : 0;
        var hb = (b <= n) ? rec.prof[b] : rec.elev_far_ft;   var ib = (b <= n) ? b : n;
        rec.prof[i] = (ib == ia) ? ha : ha + (hb - ha) * (i - ia) / (ib - ia);
    }
    rec.prof_missing = missing;
    return missing;
};

#CLAUDE+ 0.27.4: the nose-up attitude on the ground, deg: the profile key ground_pitch_deg, a tailwheel aircraft's three-point attitude, 0 by default.
#CLAUDE+ Until 0.27.3 the ground attitude was level, so a taildragger dropped its nose from about 9 deg to 0 at touchdown and sat tail-up.
#CLAUDE+ In the take-off roll the tail comes up as the speed builds, level from TAKEOFF_TAIL_UP_FRAC x Vr, ready for the rotation.
var TAKEOFF_TAIL_UP_FRAC = 0.6;   #      of Vr: a tailwheel aircraft's tail is fully up from this speed in the take-off roll
var ground_pitch_now = func(self) {
    var gp = self.perf["ground_pitch_deg"] or 0.0;
    if (gp == 0.0) return 0.0;
    var m = self["manoeuvre"];
    if (m != nil and m["name"] == "takeoff" and (m["vr"] or 0.0) > 0.0)
        gp *= math.clamp(1.0 - (self.speed or 0.0) * kts_to_mps / (TAKEOFF_TAIL_UP_FRAC * m.vr), 0.0, 1.0);
    return gp;
};

#CLAUDE+ 0.27.4: the sample index and fraction at along_m, held at the ends.
var runway_profile_at = func(rec, along_m) {
    var n = size(rec.prof) - 1;
    var x = math.clamp(along_m / rec.prof_step, 0.0, n);
    var i = math.min(int(x), math.max(n - 1, 0));
    return { i: i, f: x - i, n: n };
};

# The runway end with this id, as a record, or nil.
var runway_by_id = func(apt, id) {
    var r = apt.runways[id];
    if (r == nil) {
        print("fSim: runway " ~ id ~ " not found at " ~ apt.id ~ "; runways: " ~ string.join(" ", keys(apt.runways)));
        return nil;
    }
    return runway_record(apt, r);
};

# The runway end whose heading is closest to hdg, as a record.
var runway_best_aligned = func(apt, hdg) {
    var best = nil;  var dmin = 999.0;
    foreach (var k; keys(apt.runways)) {
        var r = apt.runways[k];
        var d = math.abs(wrap180(r.heading - hdg));
        if (d < dmin) { dmin = d;  best = r; }
    }
    return (best == nil) ? nil : runway_record(apt, best);
};

# Landing distance needed, m: aim point plus a braked ground roll from 1.15 x the landing-flap stall speed, times RUNWAY_LENGTH_FACTOR.
# Aerodynamic drag in the roll is left out, which errs long.
var landing_distance_m = func(self, elev_ft) {
    var v_td = 1.15 * v_stall_flaps(self, FLAPS_LANDING, elev_ft);
    return RUNWAY_LENGTH_FACTOR * (RUNWAY_AIM_M + v_td * v_td / (2.0 * g * GROUND_MU_BRAKE));
};

#CLAUDE+ 0.8.1: distance in m along the runway heading from the runway end to the aircraft; negative before the end.
var runway_along = func(self, rec) {
    var pos = own_position(self);
    var en  = local_en(rec.lat, rec.lon, pos.lat, pos.lon);
    return en.e * math.sin(rec.heading * D2R) + en.n * math.cos(rec.heading * D2R);
};

#CLAUDE+ 0.8.1: ground height in ft MSL at along_m from the runway end, interpolated between the two ends and held at the end values beyond them.
var runway_ground_ft = func(rec, along_m) {
    if (rec["prof"] != nil and size(rec.prof) >= 2) {                 #CLAUDE+ 0.27.4: from the height profile
        var p = runway_profile_at(rec, along_m);
        return rec.prof[p.i] + p.f * (rec.prof[p.i + 1] - rec.prof[p.i]);
    }
    var f = math.clamp(along_m / math.max(rec.length_m, 1.0), 0.0, 1.0);
    return rec.elev_ft + f * ((rec["elev_far_ft"] or rec.elev_ft) - rec.elev_ft);
};

var RUNWAY_TERRAIN_RETRY_S = 1.0;   # s  how often runway_refresh retries geodinfo for an end whose height is still the airport elevation   #CLAUDE+ 0.8.1.2

#CLAUDE+ 0.8.1.2: 1 when both ends of the runway have terrain heights.
var runway_terrain_known = func(rec) {
#CLAUDE-    return (rec["elev_src"] == "terrain" and rec["elev_far_src"] == "terrain");
    return (rec["elev_src"] == "terrain" and rec["elev_far_src"] == "terrain" and (rec["prof_missing"] or 0) == 0);   #CLAUDE~ 0.27.4: and the profile
};

#CLAUDE+ 0.8.1.2: retries geodinfo for an end whose height is still the airport elevation, at most every RUNWAY_TERRAIN_RETRY_S of sim time.
#CLAUDE+ Updates the record in place and returns 1 when a height changed.
var runway_refresh = func(rec) {
    if (runway_terrain_known(rec)) return 0;
    var now = sim_time();
    if (now - (rec["retry_t"] or -99.0) < RUNWAY_TERRAIN_RETRY_S) return 0;
    rec.retry_t = now;
    var changed = 0;
    if (rec["elev_src"] != "terrain") {
        var gi = geodinfo(rec.lat, rec.lon);
        if (gi != nil and gi[0] != nil) { rec.elev_ft = gi[0] * 3.28084;  rec.elev_src = "terrain";  changed = 1; }
    }
    if (rec["elev_far_src"] != "terrain") {
        var gf = geodinfo(rec.far_lat, rec.far_lon);
        if (gf != nil and gf[0] != nil) { rec.elev_far_ft = gf[0] * 3.28084;  rec.elev_far_src = "terrain";  changed = 1; }
    }
    if (rec["prof"] != nil and (changed or (rec["prof_missing"] or 0) > 0)) {   #CLAUDE+ 0.27.4: the profile samples still missing
        var before = rec.prof_missing;
        runway_profile_sample(rec, 1);
        if (rec.prof_missing != before) changed = 1;
    }
#CLAUDE-    if (changed) print(sprintf("fSim: runway %s %s terrain heights: %.0f ft %s, far end %.0f ft %s", rec.icao, rec.id,
#CLAUDE-                               rec.elev_ft, rec.elev_src, rec.elev_far_ft, rec.elev_far_src));
    if (changed) print(sprintf("fSim: runway %s %s terrain heights: %.0f ft %s, far end %.0f ft %s, profile samples missing %d", rec.icao, rec.id,
                               rec.elev_ft, rec.elev_src, rec.elev_far_ft, rec.elev_far_src, rec["prof_missing"] or 0));   #CLAUDE~ 0.27.4: profile
    return changed;
};

#CLAUDE+ 0.8.1: keeps state.ground_ft on the sloping runway under the aircraft. An aircraft on its wheels is moved with the ground, so a downhill runway
#CLAUDE+ does not lift it off for a tick and a rising one does not record a touchdown. Call it from the manoeuvre each tick while near the runway.
var runway_follow_ground = func(self, rec) {
    if (rec["deck"]) return carrier_follow_deck(self, rec);           #CLAUDE+ 0.9.0: a carrier deck moves and ends at its edges
    self.surface_vE = 0.0;  self.surface_vN = 0.0;                      #CLAUDE+ 0.9.0
    self.deck_pitch = 0.0;  self.deck_roll = 0.0;                       #CLAUDE+ 0.14.1: no deck attitude on land
    runway_refresh(rec);                                              #CLAUDE+ 0.8.1.2: pick up the terrain heights once the scenery has loaded
#CLAUDE-    var gf = runway_ground_ft(rec, runway_along(self, rec));
    var al = runway_along(self, rec);                                 #CLAUDE+ 0.27.4
    var gf = runway_ground_ft(rec, al);                               #CLAUDE~ 0.27.4: al
    if (self.on_ground) self.alt_ft = gf + (self.perf["model_ground_offset_ft"] or 0.0);
    self.ground_ft = gf;
    #CLAUDE+ 0.8.2.8: the speed along the runway times its slope, so the touchdown sink is measured onto the runway, not through the air
    var h = rec.heading * D2R;
    self.ground_rate_mps = ((self.v_east or 0.0) * math.sin(h) + (self.v_north or 0.0) * math.cos(h)) * runway_slope(rec, al);   #CLAUDE~ 0.27.4: the local slope
};

#CLAUDE+ 0.8.1: time and distance of a ground roll from v0 to v1 in m/s at pitch 0: flap fraction f, throttle thr, friction mu, ground height elev_ft.
#CLAUDE+ Euler steps of 0.05 s with alpha 0, so CL = C_L_vmax x the flap multiplier. Returns { t, s }. Was test_roll_expected in 0.8.0, which now calls this.
var roll_estimate = func(st, f, v0, v1, thr, mu, elev_ft) {
    var rho = air_density(elev_ft * 0.3048);
    var S = st.perf.wing_area_m2;  var m = st.perf.mass_kg;
    var probe = { alt_ft: elev_ft, perf: st.perf, flaps: f, brake: 0.0 };
    var CL = C_L_vmax * cl_mult_now(probe);
    var cd = cd0_now(probe) + K_IND * CL * CL;
    var v = v0;  var t = 0.0;  var x = 0.0;  var dt = 0.05;
    while (t < 600.0) {
        var qS = 0.5 * rho * v * v * S;
        var a  = (thrust_net(st, thr, v, rho) - qS * cd - mu * math.max(weight_N - qS * CL, 0.0)) / m;
        var vn = v + a * dt;
        if ((v1 > v0 and vn >= v1) or (v1 < v0 and vn <= v1)) {
            var fr = (v1 - v) / (vn - v);
            return { t: t + fr * dt, s: x + fr * dt * 0.5 * (v + v1) };
        }
        if (a == 0.0) break;
        x += 0.5 * (v + vn) * dt;  v = vn;  t += dt;
    }
    return { t: t, s: x };
};

# Distance from the aim point back to the gate along the glide path, m.
var runway_gate_m = func() { return RUNWAY_GATE_AGL_FT * 0.3048 / nav_tan(RUNWAY_GLIDE_DEG); };

# Scores every runway end for a landing from the present position and heading. Returns { rwy, t, list } with rwy the best record, or nil when none
# is long enough; list holds { id, t, why } for every end, t the estimated seconds to the entry point and onto the runway heading, why "" or the reason it was skipped.
var runway_best_for_landing = func(self, apt) {
    var sp   = flight_speeds(self, (apt.elevation or 0.0) * 3.28084);
    var v    = math.max(self.speed * kts_to_mps, sp.vref);
    var om   = turn_rate_max(self, v);
    var R    = v / om;
    var pos  = own_position(self);
    var gate = runway_gate_m();
    var best = nil;  var tbest = 1.0e9;  var list = [];
    foreach (var k; keys(apt.runways)) {
        var rec  = runway_record(apt, apt.runways[k]);
        var need = landing_distance_m(self, rec.elev_ft);
        if (rec.avail_m < need) {
            append(list, { id: rec.id, t: -1.0, why: sprintf("too short: %.0f m available, %.0f m needed", rec.avail_m, need) });
            continue;
        }
        var h  = rec.heading * D2R;
        var E  = RUNWAY_AIM_M - gate - 2.0 * v * NAV_SETTLE_S - 2.0 * R;      # entry point, m along the runway heading from the landing threshold
        var pe = local_en(pos.lat, pos.lon, rec.land_lat, rec.land_lon);
        var de = pe.e + E * math.sin(h);  var dn = pe.n + E * math.cos(h);
        var dist = math.sqrt(de * de + dn * dn);
        var brg  = math.atan2(de, dn) * R2D;
        var t = math.abs(wrap180(brg - self.hdg)) * D2R / om + dist / v + math.abs(wrap180(rec.heading - brg)) * D2R / om;
        if (dist < 2.0 * R) t += PI / om;                                      # too close to turn onto it directly
        append(list, { id: rec.id, t: t, why: "" });
        if (t < tbest) { tbest = t;  best = rec; }
    }
    return { rwy: best, t: tbest, list: list };
};

# Puts the aircraft on the runway, offset_m along it from the runway end, on its heading, height_ft above it at speed_mps, with the ground set.
# Uses series_reset_state, so the state hash is kept and everything else is reset. Returns the state.
var place_on_runway = func(self, rec, offset_m = 0.0, height_ft = 0.0, speed_mps = 0.0) {
    var h  = rec.heading * D2R;
    var ll = lat_lon_at(rec.lat, rec.lon, offset_m * math.sin(h), offset_m * math.cos(h));
    var fl = runway_ground_ft(rec, offset_m) + (self.perf["model_ground_offset_ft"] or 0.0);   #CLAUDE~ 0.8.1: ground at the offset, was rec.elev_ft
    var st = series_reset_state({ auto_throttle: 0 }, { lat: ll.lat, lon: ll.lon, alt_ft: fl + height_ft, hdg: rec.heading,
                                                        speed_kt: speed_mps / kts_to_mps, throttle: 0.0 });
    st.ground_ft = runway_ground_ft(rec, offset_m);   #CLAUDE~ 0.8.1: was rec.elev_ft
    st.runway = rec;
    st.on_ground = (height_ft <= GROUND_CONTACT_FT) ? 1 : 0;
    st.wheel_brake = st.on_ground ? 1.0 : 0.0;
    #CLAUDE+ 0.12.0: on the runway speed_mps is over the ground, along the runway; series_reset_state added the wind for a start in the air
    if (st.on_ground) { st.v_east -= st.wind_e;  st.v_north -= st.wind_n; }
    st.gear = 1.0;  st.gear_cmd = 1.0;   #CLAUDE+ 0.11.0: on a runway or about to land on one, gear down
    st.tgt_altitude_ft = fl + height_ft;
    print(sprintf("fSim: placed on runway %s %s, heading %.1f, %.0f m from its end, %.0f ft above it (%.0f ft MSL), %.0f m/s",
                  rec.icao, rec.id, rec.heading, offset_m, height_ft, fl + height_ft, speed_mps));
    return st;
};

# Console: lists the runways of an airport, their landing scores from the present position, and the speeds for this profile there.
var runway_info = func(icao = nil) {
    var st  = fS.state;
    var apt = airport_of(st, icao);
    if (apt == nil) return nil;
    var elev = (apt.elevation or 0.0) * 3.28084;
    print(sprintf("RUNWAYS %s %s, elevation %.0f ft", apt.id, apt.name or "", elev));
    var unknown = 0;                                                      #CLAUDE+ 0.8.1.2
    foreach (var k; sort(keys(apt.runways), cmp)) {
        var r = runway_record(apt, apt.runways[k]);
        if (!runway_terrain_known(r)) unknown = 1;                        #CLAUDE+ 0.8.1.2
        print(sprintf("  %-4s heading %5.1f  length %5.0f m  width %3.0f m  displaced %4.0f m  ground %6.0f ft %s, far end %6.0f ft %s", r.id, r.heading, r.length_m, r.width_m, r.displaced_m,
                      r.elev_ft, r.elev_src, r.elev_far_ft, r.elev_far_src));   #CLAUDE~ 0.8.1: far end added; 0.8.1.2: sources
    }
    if (unknown) {                                                        #CLAUDE+ 0.8.1.2
        print("  'airport' marks a height that is the airport elevation: the scenery there is not loaded. Place the aircraft there and wait a few seconds for terrain heights.");
    }
    var sp = flight_speeds(st, elev);
    print(sprintf("  speeds: Vs clean %.1f, Vs take-off flap %.1f, Vs landing flap %.1f, Vr %.1f, V2 %.1f, Vref %.1f, Vfe %.1f m/s; landing distance needed %.0f m",
                  sp.vs0, sp.vs_to, sp.vs_land, sp.vr, sp.v2, sp.vref, sp.vfe, landing_distance_m(st, elev)));
    var b = runway_best_for_landing(st, apt);
    foreach (var e; b.list)
        print(sprintf("  landing %-4s %s", e.id, (e.why != "") ? e.why : sprintf("about %.0f s to the approach", e.t)));
    if (b.rwy != nil) print("  best for landing from here: " ~ b.rwy.id);
    return b;
};

########################## take-off (0.8.1) ###########################
#CLAUDE+ start_takeoff(self, opts): from a runway end, or from where the aircraft stands on a runway, to a clean climb handed over to start_climb.
#CLAUDE+ Phases: roll, full throttle with take-off flap at pitch 0 to Vr; rotate, pitch raised at TAKEOFF_ROTATE_DPS towards the attitude that gives
#CLAUDE+ TAKEOFF_LOF_LOAD g, until the wheels leave the ground; climb_out, runway heading at V2 and full throttle to TAKEOFF_ACCEL_AGL_FT above the runway;
#CLAUDE+ accelerate, the climb flattened to gain speed, flaps up once the speed is FLAP_RETRACT_VS x the clean stall speed; then the hand-back.
#CLAUDE+ 0.8.1.1: the climb-out holds the lift-off speed or V2, whichever is higher, and the pitch attitude in climb-out and clean-up is capped at
#CLAUDE+ TAKEOFF_PITCH_MAX_DEG, so the excess thrust goes into speed instead of a steep zoom.
#CLAUDE+ Hand-back: the ground is cleared, ground_ft nil, so no false runway is left under the aircraft; targets set to hdg and alt_ft; the speed hold
#CLAUDE+ is switched on at speed_kt, because the throttle before the take-off was idle; start_climb then flies to alt_ft, or cruise does.
#CLAUDE+ Phase 0: the estimated ground roll to Vr plus the braked stop from Vr, times TAKEOFF_RUNWAY_MARGIN, must fit in the runway ahead.
#CLAUDE+ Rejected take-off: while below Vr, if the runway ahead is less than TAKEOFF_STOP_FACTOR times the braked stop from the present speed,
#CLAUDE+ or the wheels are still down TAKEOFF_ROTATE_MAX_S after rotation began, the aircraft idles, brakes to a stop and stays on the runway.
#CLAUDE+ opts: icao, default the airport nearest the aircraft; runway, an id, default the end best aligned with hdg or the present heading;
#CLAUDE+   place, default 1, puts the aircraft at the runway end; 0 takes off from where it stands, which must be on the ground on state.runway;
#CLAUDE+   flaps, default FLAPS_TAKEOFF; alt_ft, default TAKEOFF_DEFAULT_AGL_FT above the runway; hdg after the take-off, default the runway heading;
#CLAUDE+   speed_kt for the speed hold after it, default cruise_speed_mps or 0.6 x max speed; schedule for start_climb, default max_rate;
#CLAUDE+   force skips phase 0; preview prints phase 0 and starts nothing.
#CLAUDE+ The result is left in state.last_takeoff { outcome: airborne, rejected or timeout, roll_m, t_roll, v_lof, lof_along_m, t, why }.
#CLAUDE+ Console: fSim.takeoff({ icao: "LFML", runway: "31R", alt_ft: 3000 }).
#CLAUDE+ 0.8.2: the clean-up also starts at TAKEOFF_VFE_FRAC of the flap limit speed, below TAKEOFF_ACCEL_AGL_FT if need be, and the hand-back waits for
#CLAUDE+ TAKEOFF_ACCEL_AGL_FT. The climb-out and clean-up steps are climb_out_steer and the hand-back is airborne_handback, both shared with the landing go-around.
var TAKEOFF_ROTATE_DPS     = 5.0;     # deg/s  rotation rate   #CLAUDE~ 0.8.1.1: was 3; with the ground attitude 0 the rotation took over 3 s and lift-off came at 1.2 x Vr
var TAKEOFF_PITCH_MAX_DEG  = 15.0;    # deg    largest pitch attitude in the climb-out and the clean-up   #CLAUDE+ 0.8.1.1
var TAKEOFF_LOF_LOAD       = 1.15;    #        load factor the rotation attitude is chosen for
var TAKEOFF_ROTATE_MAX_S   = 15.0;    # s      still on the ground this long after rotation began: rejected
var TAKEOFF_ACCEL_AGL_FT   = 400.0;   # ft     height above the runway where the climb at V2 ends and the clean-up starts
var TAKEOFF_GEAR_UP_AGL_FT = 50.0;    # ft     height above the runway where the gear is raised after lift-off, climbing   #CLAUDE+ 0.11.0
var TAKEOFF_DEFAULT_AGL_FT = 1500.0;  # ft     default target height above the runway
var TAKEOFF_RUNWAY_MARGIN  = 1.15;    #        phase 0 margin on the accelerate-stop distance
var TAKEOFF_STOP_FACTOR    = 1.3;     #        margin on the braked stop in the rejected take-off check
var TAKEOFF_TIMEOUT_S      = 300.0;   # s      the take-off hands back after this whatever its phase
var TAKEOFF_TERRAIN_WAIT_S = 10.0;    # s      after placing the aircraft, wait up to this long, brakes on, for the runway terrain heights   #CLAUDE+ 0.8.1.2
var FLAP_RETRACT_VS        = 1.3;     #        flaps come up at this multiple of the clean stall speed   #CLAUDE~ 0.8.1.1: was 1.2; alpha reached 12.3 deg as they came up
var TAKEOFF_CLEAN_VS       = 1.4;     #        the clean-up accelerates towards this multiple of the clean stall speed   #CLAUDE+ 0.8.1.1
var TAKEOFF_VFE_FRAC       = 0.95;    #        the clean-up starts at this fraction of the flap limit speed even below TAKEOFF_ACCEL_AGL_FT   #CLAUDE+ 0.8.2

#CLAUDE+ 0.8.2: one tick of a climb-out on heading hdg towards alt_ft holding v_ref, with the pitch attitude capped at TAKEOFF_PITCH_MAX_DEG and rising no
#CLAUDE+ faster than TAKEOFF_ROTATE_DPS. Shared by the take-off climb-out and clean-up and the landing go-around.
var climb_out_steer = func(self, hdg, alt_ft, dt, v_ref) {
#CLAUDE-    nav_steer(self, hdg, alt_ft, dt, v_ref);
    nav_steer(self, wind_crab_hdg(self, hdg), alt_ft, dt, v_ref);   #CLAUDE~ 0.12.0: hdg is the track to hold; the heading crabs into the wind
    self.tgt_pitch = math.min(self.tgt_pitch, TAKEOFF_PITCH_MAX_DEG);
    self.tgt_pitch = math.min(self.tgt_pitch, self.pitch + TAKEOFF_ROTATE_DPS * dt);
};

#CLAUDE+ 0.8.2: hand-back to normal flight after a take-off or a landing go-around. The ground is cleared, so no runway is left under the aircraft away from
#CLAUDE+ the airfield; flaps up; targets hdg and alt_ft; the speed hold on at spd_kt, and no pre-manoeuvre throttle to restore; the climb law's smoothed
#CLAUDE+ path angle starts from the path flown, see 0.8.1.3; then start_climb with schedule sched, or cruise when cruise can fly the change.
var airborne_handback = func(self, hdg, alt_ft, spd_kt, sched, dt) {
    self.ground_ft = nil;  self.on_ground = 0;
    self.ground_rate_mps = 0.0;   #CLAUDE+ 0.8.2.8
    self.surface_vE = 0.0;  self.surface_vN = 0.0;  self.arrest_mps2 = 0.0;   #CLAUDE+ 0.9.0
    self.launch_mps2 = 0.0;  self.launch_hold = 0;   #CLAUDE+ 0.18.0
    self.flaps_cmd = 0.0;  self.wheel_brake = 0.0;
    self.gear_cmd = 0.0;   #CLAUDE+ 0.11.0
    self.tgt_heading = hdg;  self.tgt_altitude_ft = alt_ft;
    self.tgt_speed = spd_kt;  self.auto_throttle = 1;
    self.pre_manoeuvre = nil;
    self.manoeuvre = nil;
    self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;  self.gamma_cmd_t = self.time or 0.0;
    if (start_climb(self, { schedule: sched or "max_rate" }) == nil) cruise(self, dt);
};

var start_takeoff = func(self, opts = nil) {
    opts = opts or {};
    if (opts["carrier"] != nil) return start_carrier_takeoff(self, opts);   #CLAUDE+ 0.18.0
    var place = (opts["place"] != nil) ? opts["place"] : 1;
    var rec = nil;
    if (place) {
        var apt = airport_of(self, opts["icao"]);
        if (apt == nil) return nil;
        rec = (opts["runway"] != nil) ? runway_by_id(apt, opts["runway"])
                                      : runway_best_aligned(apt, (opts["hdg"] != nil) ? opts["hdg"] : self.hdg);
        if (rec == nil) return nil;
    } else {
        if (!self.on_ground or self.runway == nil) {
            print("Takeoff refused: place = 0 needs the aircraft standing on a runway");
            return nil;
        }
        rec = self.runway;
    }
    var f     = (opts["flaps"] != nil) ? opts["flaps"] : FLAPS_TAKEOFF;
    var vs_f  = v_stall_flaps(self, f, rec.elev_ft);
    var vr    = VR_FACTOR * vs_f;
    var v2    = V2_FACTOR * vs_f;
    var along0 = place ? 0.0 : runway_along(self, rec);
    var avail = rec.length_m - along0;
    var roll  = roll_estimate(self, f, 0.0, vr, 1.0, GROUND_MU_ROLL, rec.elev_ft);
    var stop  = roll_estimate(self, f, vr, 0.0, 0.0, GROUND_MU_BRAKE, rec.elev_ft);
    var need  = TAKEOFF_RUNWAY_MARGIN * (roll.s + stop.s);
    print(sprintf("Takeoff phase 0: %s %s heading %.0f, %.0f m ahead; flaps %.2f, Vr %.1f, V2 %.1f m/s; ground roll about %.0f m in %.0f s, accelerate-stop %.0f m; %s",
                  rec.icao, rec.id, rec.heading, avail, f, vr, v2, roll.s, roll.t, roll.s + stop.s,
                  (need <= avail) ? "OK" : sprintf("REFUSED: needs %.0f m with the margin", need)));
    if (need > avail and !opts["force"]) {
        self.last_takeoff = { outcome: "refused", why: sprintf("needs %.0f m, %.0f m available", need, avail), roll_m: 0.0, t_roll: 0.0, v_lof: 0.0, lof_along_m: 0.0, t: 0.0 };
        return nil;
    }
    if (opts["preview"]) return nil;
    if (place) self = place_on_runway(self, rec, 0.0, 0.0, 0.0);
    self.flaps = f;  self.flaps_cmd = f;
    var spd = opts["speed_kt"] or ((self.perf["cruise_speed_mps"] or 0.6 * self.perf.max_speed_mps) / kts_to_mps);
    self.manoeuvre = {
        name: "takeoff", phase: "roll", t: 0.0, t_all: 0.0, rec: rec, f: f, vr: vr, v2: v2, along0: along0,
        alt_after: opts["alt_ft"] or (rec.elev_ft + TAKEOFF_DEFAULT_AGL_FT),
        alt_default: (opts["alt_ft"] == nil),                            #CLAUDE+ 0.8.1.2: alt_after follows the runway height if that changes
        hdg_after: (opts["hdg"] != nil) ? opts["hdg"] : rec.heading,
        spd_kt: spd, sched: opts["schedule"] or "max_rate",
        roll_m: 0.0, t_roll: 0.0, lof: nil,
        update: update_takeoff
    };
    #CLAUDE+ 0.8.1.2: a runway whose heights are still the airport elevation waits for the terrain before the roll, brakes on
    if (!runway_terrain_known(rec)) {
        self.manoeuvre.phase = "terrain_wait";
        print(sprintf("Takeoff: waiting up to %.0f s for the terrain heights of %s %s", TAKEOFF_TERRAIN_WAIT_S, rec.icao, rec.id));
    }
    self.last_takeoff = nil;
    return self.manoeuvre;
};

var takeoff_record = func(self, m, outcome, why) {
    var lof = m.lof;
    self.last_takeoff = { outcome: outcome, why: why, roll_m: m.roll_m, t_roll: m.t_roll,
                          v_lof: (lof == nil) ? 0.0 : lof.v, lof_along_m: (lof == nil) ? 0.0 : lof.along, t: m.t_all };
    #CLAUDE+ 0.18.0: from a deck, how far it sank below the deck off the bow, the lowest height above the sea, the catapult's end speed
    if (m["deck"]) { self.last_takeoff.sink_ft = m.sink_ft;  self.last_takeoff.min_sea_ft = m.min_sea_ft;  self.last_takeoff.cat_end_mps = m["cat_end_mps"] or 0.0;
                     self.last_takeoff.wod_mps = m.wod;  self.last_takeoff.warned = m.warned; }
    return self.last_takeoff;
};

var takeoff_reject = func(self, m, why) {
    m.phase = "rejected";  m.t = 0.0;  m.why = why;
    print("Takeoff REJECTED: " ~ why);
};

var takeoff_handback = func(self, m, dt, outcome) {
    var r = takeoff_record(self, m, outcome, "");
    if (m["deck"]) print(sprintf("Takeoff from %s: %s; lowest %.1f ft below the deck, %.0f ft above the sea", m.rec.id,   #CLAUDE+ 0.18.0
                                 m.cat ? sprintf("catapult end speed %.1f m/s over the deck", m.cat_end_mps or 0.0) : sprintf("free run from %.0f m aft of the bow", m.spot_m),
                                 m.sink_ft, m.min_sea_ft));
    print(sprintf("Takeoff %s after %.1f s: ground roll %.0f m in %.1f s, lift-off at %.1f m/s %.0f m along the runway, clean at %.0f ft; climbing to %.0f ft, heading %.0f, %.0f kt",
                  outcome, r.t, r.roll_m, r.t_roll, r.v_lof, r.lof_along_m, self.alt_ft, m.alt_after, m.hdg_after, m.spd_kt));
#CLAUDE-    self.ground_ft = nil;  self.on_ground = 0;            # no runway left under the aircraft away from the airfield
#CLAUDE-    self.flaps_cmd = 0.0;  self.wheel_brake = 0.0;
#CLAUDE-    self.tgt_heading = m.hdg_after;  self.tgt_altitude_ft = m.alt_after;
#CLAUDE-    self.tgt_speed = m.spd_kt;  self.auto_throttle = 1;
#CLAUDE-    self.pre_manoeuvre = nil;                              # the throttle before the take-off was idle: do not restore it
#CLAUDE-    self.manoeuvre = nil;
    #CLAUDE+ 0.8.1.3: during climb-out the take-off caps the pitch, but update_pitch_target's smoothed path angle gamma_cmd_f kept rising towards
    #CLAUDE+ its own target; released here, the climb law pulled 1.31 g to catch up. Start the filter from the path actually flown.
#CLAUDE-    self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;  self.gamma_cmd_t = self.time or 0.0;
#CLAUDE-    if (start_climb(self, { schedule: m.sched }) == nil) cruise(self, dt);
    airborne_handback(self, m.hdg_after, m.alt_after, m.spd_kt, m.sched, dt);   #CLAUDE~ 0.8.2: the lines above moved to airborne_handback, shared with the landing go-around
};

var update_takeoff = func(self, dt) {
    var m   = self.manoeuvre;
    var rec = m.rec;
    m.t += dt;  m.t_all += dt;
    var v = self.speed * kts_to_mps;
    var along = runway_along(self, rec);
    if (self.ground_ft != nil) runway_follow_ground(self, rec);
    var agl = self.alt_ft - (self.ground_ft or rec.elev_ft) - (self.perf["model_ground_offset_ft"] or 0.0);
    if (m.t_all > TAKEOFF_TIMEOUT_S and m.phase != "rejected") {
        if (self.on_ground) takeoff_reject(self, m, "timeout on the ground");
        else { takeoff_handback(self, m, dt, "timeout"); return; }
    }

    #CLAUDE+ 0.8.1.2: brakes on until the terrain heights are known or the wait times out; Vr, V2 and the default target follow the new height
    if (m.phase == "terrain_wait") {
        self.throttle = 0.0;  self.wheel_brake = 1.0;  self.tgt_pitch = 0.0;  self.tgt_roll = 0.0;
        var known = runway_terrain_known(rec);
        if (known or m.t > TAKEOFF_TERRAIN_WAIT_S) {
            var vs_f = v_stall_flaps(self, m.f, rec.elev_ft);
            m.vr = VR_FACTOR * vs_f;  m.v2 = V2_FACTOR * vs_f;
            if (m.alt_default) m.alt_after = rec.elev_ft + TAKEOFF_DEFAULT_AGL_FT;
            if (known) print(sprintf("Takeoff: terrain heights known after %.1f s, ground %.0f ft to %.0f ft; Vr %.1f, V2 %.1f m/s; rolling",
                                     m.t, rec.elev_ft, rec.elev_far_ft, m.vr, m.v2));
            else print(sprintf("Takeoff: WARNING terrain heights not loaded after %.0f s; the runway is taken as flat at the airport elevation %.0f ft; rolling",
                               m.t, rec.elev_ft));
            m.phase = "roll";  m.t = 0.0;  m.t_all = 0.0;
        }
        return;
    }

    if (m.phase == "rejected") {
        self.throttle = 0.0;  self.wheel_brake = 1.0;  self.flaps_cmd = 0.0;  self.tgt_pitch = 0.0;  self.tgt_roll = 0.0;
#CLAUDE-        if (self.on_ground and v < GROUND_STOP_MPS) {
        if (self.on_ground and carrier_rel_speed(self) < GROUND_STOP_MPS) {   #CLAUDE~ 0.12.0: stopped over the ground; v is the airspeed
            takeoff_record(self, m, "rejected", m.why);
            print(sprintf("Takeoff rejected: stopped %.0f m along the runway, %.0f m from its far end", along, rec.length_m - along));
            self.manoeuvre = nil;
        }
        return;
    }

    #CLAUDE+ 0.18.0: the deck phases: the catapult, leaving the bow, ditching
    if (m["deck"]) { if (carrier_takeoff_update(self, m, dt, v, along)) return; }

    if (m.phase == "roll") {
        self.throttle = 1.0;  self.wheel_brake = 0.0;  self.flaps_cmd = m.f;
        self.tgt_pitch = 0.0;  self.tgt_roll = 0.0;
        var ahead = rec.length_m - along;
        var stop  = v * v / (2.0 * g * GROUND_MU_BRAKE);
        if (!m["deck"] and v < m.vr and ahead < TAKEOFF_STOP_FACTOR * stop + 30.0) {   #CLAUDE~ 0.18.0: no rejected take-off on a deck
            takeoff_reject(self, m, sprintf("%.0f m of runway left at %.1f m/s, below Vr %.1f m/s", ahead, v, m.vr));
            return;
        }
        if (v >= m.vr) {
            m.phase = "rotate";  m.t = 0.0;  m.roll_m = along - m.along0;  m.t_roll = m.t_all;
            print(sprintf("Takeoff: Vr %.1f m/s after %.1f s and %.0f m; rotating", v, m.t_all, m.roll_m));
        }
        return;
    }

    if (m.phase == "rotate") {
        self.throttle = 1.0;  self.wheel_brake = 0.0;  self.tgt_roll = 0.0;
        var qS   = 0.5 * air_density(self.alt_ft * 0.3048) * v * v * self.perf.wing_area_m2;
        var CLn  = TAKEOFF_LOF_LOAD * weight_N / math.max(qS, 1.0);
        var a_lf = math.clamp((CLn / cl_mult_now(self) - C_L_vmax) / CL_ALPHA, 0.0, 0.8 * A_STALL_POS) * R2D;
        self.tgt_pitch = math.min(a_lf, self.pitch + TAKEOFF_ROTATE_DPS * dt);
        if (!self.on_ground) {
            m.lof = { along: along, v: v, t: m.t_all };
            m.phase = "climb_out";  m.t = 0.0;
            if (m["deck"] and v < m.vr) m.phase = "bow";   #CLAUDE+ 0.18.0: off the deck below Vr: hold the attitude, accelerate, and sink if it must
            #CLAUDE+ 0.8.2: update_pitch_target is not called in the rotation, so its smoothed path angle restarted after lift-off from its full climb
            #CLAUDE+ target; the climb law then pulled 1.58 g. Start it from the path flown, so CLIMB_DN_RISE limits the steepening.
            self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;  self.gamma_cmd_t = self.time or 0.0;
            print(sprintf("Takeoff: lift-off at %.1f m/s, %.0f m along the runway, pitch %.1f", v, along, self.pitch));
        } else if (m.t > TAKEOFF_ROTATE_MAX_S or (!m["deck"] and rec.length_m - along < 50.0)) {   #CLAUDE~ 0.18.0: on a deck it runs on off the bow
            takeoff_reject(self, m, sprintf("still on the ground %.0f s after rotation, %.0f m of runway left", m.t, rec.length_m - along));
        }
        return;
    }

    var gnd = (self.ground_ft or rec.elev_ft) + (self.perf["model_ground_offset_ft"] or 0.0);
    if (m.phase == "climb_out") {
        self.throttle = 1.0;
        #CLAUDE~ 0.8.1.1: the speed held is the lift-off speed if that is above V2; with v_ref = V2 the pitch law turned the surplus speed into a 20 deg
        #CLAUDE+ zoom at 1.46 g and pitch 30 deg. The pitch attitude is capped at TAKEOFF_PITCH_MAX_DEG; the excess thrust then accelerates the aircraft.
#CLAUDE-        nav_steer(self, rec.heading, math.max(m.alt_after, gnd + TAKEOFF_ACCEL_AGL_FT + 500.0), dt, math.max(m.v2, (m.lof != nil) ? m.lof.v : m.v2));
#CLAUDE-        self.tgt_pitch = math.min(self.tgt_pitch, TAKEOFF_PITCH_MAX_DEG);
#CLAUDE-        self.tgt_pitch = math.min(self.tgt_pitch, self.pitch + TAKEOFF_ROTATE_DPS * dt);   #CLAUDE+ 0.8.1.2: pitch rises no faster than the rotation; it jumped 10.8 to 14.1 deg in one tick after lift-off, 1.33 g
        climb_out_steer(self, rec.heading, math.max(m.alt_after, gnd + TAKEOFF_ACCEL_AGL_FT + 500.0), dt, math.max(m.v2, (m.lof != nil) ? m.lof.v : m.v2));   #CLAUDE~ 0.8.2: the three lines above
        #CLAUDE~ 0.8.2: was agl >= TAKEOFF_ACCEL_AGL_FT only. The Spitfire passed its flap limit speed at about 150 ft and the physics drove the flaps up
        #CLAUDE+ while the take-off still held climb-out; the clean-up now starts first.
        var vfe_near = (v >= TAKEOFF_VFE_FRAC * flap_max_speed(self));
        if (agl >= TAKEOFF_GEAR_UP_AGL_FT and self.v_up > 0.0) self.gear_cmd = 0.0;   #CLAUDE+ 0.11.0: gear up, climbing clear of the runway
        if (agl >= TAKEOFF_ACCEL_AGL_FT or vfe_near) {
            m.phase = "accelerate";  m.t = 0.0;
            print(sprintf("Takeoff: %.0f ft above the runway at %.1f m/s%s; accelerating to raise the flaps", agl, v,
                          (agl < TAKEOFF_ACCEL_AGL_FT) ? sprintf(", near the flap limit speed %.1f m/s", flap_max_speed(self)) : ""));
        }
        return;
    }

    if (m.phase == "accelerate") {
        self.throttle = 1.0;
        var vs0 = v_stall_flaps(self, 0.0);
#CLAUDE-        nav_steer(self, rec.heading, math.max(m.alt_after, self.alt_ft), dt, TAKEOFF_CLEAN_VS * vs0);   #CLAUDE~ 0.8.1.1: was 1.3 * vs0
#CLAUDE-        self.tgt_pitch = math.min(self.tgt_pitch, TAKEOFF_PITCH_MAX_DEG);                                #CLAUDE+ 0.8.1.1
#CLAUDE-        self.tgt_pitch = math.min(self.tgt_pitch, self.pitch + TAKEOFF_ROTATE_DPS * dt);                 #CLAUDE+ 0.8.1.2: as in the climb-out
        climb_out_steer(self, rec.heading, math.max(m.alt_after, self.alt_ft), dt, TAKEOFF_CLEAN_VS * vs0);   #CLAUDE~ 0.8.2: the three lines above
        if (v >= FLAP_RETRACT_VS * vs0) self.flaps_cmd = 0.0;
#CLAUDE-        if (self.flaps < 0.01 and v >= FLAP_RETRACT_VS * vs0) takeoff_handback(self, m, dt, "airborne");   #CLAUDE~ 0.8.1.1: was 1.25 * vs0
        #CLAUDE~ 0.8.2: the hand-back also waits for TAKEOFF_ACCEL_AGL_FT, now that the clean-up can start lower
        if (self.flaps < 0.01 and v >= FLAP_RETRACT_VS * vs0 and agl >= TAKEOFF_ACCEL_AGL_FT) takeoff_handback(self, m, dt, "airborne");
        return;
    }
};

# Console helper: starts a take-off through the dispatcher, so the monitor and the listeners behave as for any manoeuvre.
var takeoff = func(opts = nil) { return start_manoeuvre(modelName, fS.state, "takeoff", opts or {}); };

#CLAUDE+ 0.18.0: carrier take-off. A free take-off: the aircraft is spotted on the axial flight deck, spot_m aft of its bow end, on the centre line,
#CLAUDE+ and runs up the deck at full power; the wind over the deck is the airspeed it starts with. A catapult launch: it is spotted at the start of
#CLAUDE+ the catapult, cat_fwd_m and cat_right_m in the profile, runs up against the hold-back for CARRIER_CAT_HOLD_S, then the catapult pulls it
#CLAUDE+ cat_stroke_m at a constant acceleration that gives cat_speed_kt over the deck at the end of the stroke, less for an aircraft heavier than
#CLAUDE+ cat_max_kg, as the square root of the weights; its engine adds a little. Off the bow it flies, or holds its lift-off attitude at full power
#CLAUDE+ and sinks towards the sea while it gains speed: a slight sink over the bows was normal near the limits. Touching the sea is a ditching.
#CLAUDE+ Phase 0 works out the wind over the deck, the run the deck needs and the least wind that would do, and warns, but flies the take-off anyway.
var CARRIER_TO_SPOT_M     = 120.0;   # m    default free take-off spot: main wheels this far aft of the bow end of the flight deck
var CARRIER_CAT_HOLD_S    = 3.0;     # s    full power against the hold-back before the catapult fires
var CARRIER_TO_MARGIN     = 1.1;     #      phase 0 warns when the deck run needed times this exceeds the deck ahead; after a catapult, the deck left
var CARRIER_CAT_V2        = 1.1;     #      the catapult is set for this times V2 through the air at the end of the stroke, within what it can give

#CLAUDE+ The axial flight deck as a runway record along the ship's heading, from its stern end, deck_aft_m, to its bow end, deck_fwd_m.
var carrier_takeoff_deck = func(self, opts) {
    var cs = CARRIERS[opts.carrier];
    if (cs == nil) { print("Carrier take-off refused: no carrier profile " ~ opts.carrier);  return nil; }
    if (cs["deck_fwd_m"] == nil) { print("Carrier take-off refused: the profile has no deck_fwd_m and deck_aft_m");  return nil; }
    var ct = {};
    foreach (var k; keys(cs)) ct[k] = cs[k];
    ct.angle_deg = 0.0;  ct.aim_fwd_m = cs.deck_aft_m;  ct.aim_right_m = cs["deck_right_m"] or 0.0;  ct.aim_along_m = 0.0;
    ct.length_m = cs.deck_fwd_m - cs.deck_aft_m;  ct.half_width_m = cs.deck_half_width_m;
    var o = { cs: ct };
    if (opts["ship"] != nil) o.ship = opts.ship;
    return carrier_deck(self, o);
};

#CLAUDE+ The wind over the deck, m/s along the deck from ahead, and across it from starboard, from the ship's velocity and the wind at the deck.
var carrier_wod = func(self, rec) {
    var w = wind_at_height(rec.elev_ft, rec.elev_ft);   # the deck height above the sea
    var ae = rec.vE - w.e;  var an = rec.vN - w.n;   # the air's velocity relative to the ship is minus this
    var h = rec.heading * D2R;
    return { along: ae * math.sin(h) + an * math.cos(h), across: ae * math.cos(h) - an * math.sin(h) };
};

#CLAUDE+ The deck run, m relative to the deck, from airspeed v0 to v1 at full power with the deck wind wod, from roll_estimate's run through the air.
var carrier_deck_run = func(self, f, v0, v1, wod, elev_ft) {
    if (v0 >= v1) return 0.0;
    var r = roll_estimate(self, f, v0, v1, 1.0, GROUND_MU_ROLL, elev_ft);
    return math.max(r.s - wod * r.t, 0.0);
};

var start_carrier_takeoff = func(self, opts) {
    if (opts.carrier == 1 or opts.carrier == "") opts.carrier = carrierName;
    var rec = carrier_takeoff_deck(self, opts);
    if (rec == nil) { self.last_takeoff = { outcome: "refused", why: "no carrier", roll_m: 0.0, t_roll: 0.0, v_lof: 0.0, lof_along_m: 0.0, t: 0.0 };  return nil; }
    var cs   = rec.cs;
    var cat  = opts["catapult"] ? 1 : 0;
    if (cat and cs["cat_stroke_m"] == nil) {
        print("Carrier take-off: " ~ cs.name ~ " has no catapult in its profile; a free take-off instead");
        cat = 0;
    }
    var f    = (opts["flaps"] != nil) ? opts["flaps"] : FLAPS_TAKEOFF;
    var vs_f = v_stall_flaps(self, f, rec.elev_ft);
    var vr   = VR_FACTOR * vs_f;  var v2 = V2_FACTOR * vs_f;
    var wod  = carrier_wod(self, rec);
    var spot = (opts["spot_m"] != nil) ? opts.spot_m : CARRIER_TO_SPOT_M;
    var along0 = cat ? cs.cat_fwd_m - cs.deck_aft_m : rec.length_m - spot;
    var xt0    = cat ? cs.cat_right_m - (cs["deck_right_m"] or 0.0) : 0.0;
    if (!cat) spot = rec.length_m - along0;
    var avail  = rec.length_m - along0;
    var mass   = self.perf.mass_kg;
    var cat_v  = 0.0;  var cat_a = 0.0;  var need = 0.0;  var wod_need = 0.0;  var plan = "";
    var after = avail;   # the deck the margin applies to: all of it for a free run, what is left after the stroke for a catapult
    if (cat) {
        #CLAUDE+ the catapult is set, as the hydraulic accelerators were for each aircraft, for CARRIER_CAT_V2 times V2 through the air at the end of the
        #CLAUDE+ stroke with this wind over the deck, but no more than it can give: cat_speed_kt, less for an aircraft heavier than cat_max_kg
        var cap = cs.cat_speed_kt * kts_to_mps * math.sqrt(math.min(1.0, (cs["cat_max_kg"] or mass) / mass));
        cat_v = math.min(cap, math.max(CARRIER_CAT_V2 * v2 - wod.along, 0.3 * cap));
        cat_a = cat_v * cat_v / (2.0 * cs.cat_stroke_m);
        var v_end = cat_v + wod.along;
        after = avail - cs.cat_stroke_m;
        need = cs.cat_stroke_m + carrier_deck_run(self, f, v_end, vr, wod.along, rec.elev_ft);
        for (var wn = 0.0; wn < vr; wn += 0.5) if (carrier_deck_run(self, f, cap + wn, vr, wn, rec.elev_ft) * CARRIER_TO_MARGIN <= after) break;
        wod_need = wn;
        plan = sprintf("catapult %.0f m at %.1f m/s^2 (%.1f g) to %.1f m/s over the deck%s, %.1f m/s airspeed", cs.cat_stroke_m, cat_a, cat_a / g, cat_v,
                       (cat_v >= cap - 0.01) ? ", its most" : "", v_end);
    }
    else {
        need = carrier_deck_run(self, f, math.max(wod.along, 0.0), vr, wod.along, rec.elev_ft);
        for (var wn = 0.0; wn < vr; wn += 0.5) if (carrier_deck_run(self, f, wn, vr, wn, rec.elev_ft) <= avail / CARRIER_TO_MARGIN) break;
        wod_need = wn;
        plan = sprintf("free run from %.0f m aft of the bow", spot);
    }
    #CLAUDE~ 0.18.1: the deck after the stroke no less than 0: Illustrious's measured track ends 1.9 m beyond deck_fwd_m, and a launch at flying speed warned
    var short = cat ? ((need - cs.cat_stroke_m) * CARRIER_TO_MARGIN > math.max(after, 0.0)) : (need * CARRIER_TO_MARGIN > avail);
    if (cat and after < 0.0) print(sprintf("Takeoff phase 0: note: %s's catapult ends %.1f m beyond the bow end of the flight deck, deck_fwd_m; the launch ends where the deck does", cs.name, -after));
    print(sprintf("Takeoff phase 0: carrier %s heading %.0f at %.0f kt; wind over the deck %.1f kt along, %.1f kt across from starboard; %s; flaps %.2f, Vr %.1f m/s; deck run to Vr about %.0f m of the %.0f m ahead; least wind over the deck for it %.0f kt%s",
                  cs.name, rec.ship_hdg, rec.ship_kt, wod.along / kts_to_mps, wod.across / kts_to_mps, plan, f, vr, need, avail, wod_need / kts_to_mps,
                  short ? sprintf("; WARNING: the run needed, with a %.0f%% margin, is more than the deck ahead; about %.0f kt more wind over the deck would do: expect to sink off the bow, or ditch",
                                  (CARRIER_TO_MARGIN - 1.0) * 100.0, math.max(1.0, (wod_need - wod.along) / kts_to_mps)) : "; OK"));
    if (opts["preview"]) return nil;
    #CLAUDE+ placed on the deck, moving with the ship, brakes on
    var h  = rec.heading * D2R;
    var ll = lat_lon_at(rec.lat, rec.lon, along0 * math.sin(h) + xt0 * math.cos(h), along0 * math.cos(h) - xt0 * math.sin(h));
    var fl = rec.elev_ft + (self.perf["model_ground_offset_ft"] or 0.0);
    var st = series_reset_state({ auto_throttle: 0 }, { lat: ll.lat, lon: ll.lon, alt_ft: fl, hdg: rec.heading, speed_kt: rec.ship_kt, throttle: 0.0 });
    st.v_east = rec.vE;  st.v_north = rec.vN;  st.v_up = 0.0;   # over the ground: the ship's velocity
    st.ground_ft = rec.elev_ft;  st.runway = rec;  st.on_ground = 1;  st.wheel_brake = 1.0;
    st.gear = 1.0;  st.gear_cmd = 1.0;  st.flaps = f;  st.flaps_cmd = f;  st.launch_mps2 = 0.0;
    st.surface_vE = rec.vE;  st.surface_vN = rec.vN;
    st.tgt_altitude_ft = fl;
    print(sprintf("fSim: spotted on %s, %.0f m aft of the bow, %.1f m to starboard of the centre line, %.0f ft above the sea", cs.name, avail, xt0, fl));
    var spd = opts["speed_kt"] or ((st.perf["cruise_speed_mps"] or 0.6 * st.perf.max_speed_mps) / kts_to_mps);
    st.manoeuvre = {
        name: "takeoff", phase: cat ? "cat_hold" : "roll", t: 0.0, t_all: 0.0, rec: rec, f: f, vr: vr, v2: v2, along0: along0,
        alt_after: opts["alt_ft"] or (rec.elev_ft + TAKEOFF_DEFAULT_AGL_FT), alt_default: 0,
        hdg_after: (opts["hdg"] != nil) ? opts["hdg"] : rec.heading,
        spd_kt: spd, sched: opts["schedule"] or "max_rate",
        roll_m: 0.0, t_roll: 0.0, lof: nil,
        deck: 1, cat: cat, cat_a: cat_a, cat_along0: along0, cat_end_mps: 0.0, spot_m: spot, wod: wod.along, warned: short,
        sink_ft: 0.0, min_sea_ft: fl - CARRIER_SEA_FT, monitor_rows: opts["monitor_rows"],
        update: update_takeoff
    };
    st.last_takeoff = nil;
    return st.manoeuvre;
};

#CLAUDE+ The lift-off attitude at airspeed v, deg, as update_takeoff's rotation works it out: TAKEOFF_LOF_LOAD of the weight, within 0.8 of the stall.
var carrier_lof_pitch = func(self, v) {
    var qS  = 0.5 * air_density(self.alt_ft * 0.3048) * v * v * self.perf.wing_area_m2;
    var CLn = TAKEOFF_LOF_LOAD * weight_N / math.max(qS, 1.0);
    return math.clamp((CLn / cl_mult_now(self) - C_L_vmax) / CL_ALPHA, 0.0, 0.8 * A_STALL_POS) * R2D;
};

#CLAUDE+ The deck phases of update_takeoff; returns 1 when it has handled this tick.
var carrier_takeoff_update = func(self, m, dt, v, along) {
    var rec = m.rec;
    var off = self.perf["model_ground_offset_ft"] or 0.0;
    #CLAUDE+ off the deck: the lowest point below the deck and above the sea, and a ditching
    if (!rec["on_deck"] and m.phase != "cat_hold") {
        m.sink_ft = math.max(m.sink_ft, rec.elev_ft + off - self.alt_ft);
        m.min_sea_ft = math.min(m.min_sea_ft, self.alt_ft - off - CARRIER_SEA_FT);
        if (self.alt_ft - off <= CARRIER_SEA_FT + GROUND_CONTACT_FT) {
            self.launch_mps2 = 0.0;  self.throttle = 0.0;  self.wheel_brake = 1.0;  self.launch_hold = 0;
            takeoff_record(self, m, "ditched", sprintf("into the sea %.0f m beyond the bow at %.1f m/s", along - rec.length_m, v));
            print(sprintf("Takeoff: DITCHED, into the sea %.0f m beyond the bow at %.1f m/s airspeed", along - rec.length_m, v));
            self.manoeuvre = nil;
            return 1;
        }
    }
    if (m.phase == "cat_hold") {
        self.throttle = 1.0;  self.wheel_brake = 1.0;  self.flaps_cmd = m.f;  self.tgt_pitch = 0.0;  self.tgt_roll = 0.0;
        self.launch_hold = 1;   # the hold-back: full power without creeping, which the brakes alone did not hold
        if (m.t >= CARRIER_CAT_HOLD_S) {
            m.phase = "catapult";  m.t = 0.0;  m.cat_along0 = along;
            self.wheel_brake = 0.0;  self.launch_mps2 = m.cat_a;  self.launch_hold = 0;  self.launch_left_m = m.rec.cs.cat_stroke_m;
            print(sprintf("Takeoff: catapult fired, %.1f m/s^2, %.1f m from the stern end of the deck", m.cat_a, along));
        }
        return 1;
    }
    if (m.phase == "catapult") {
        self.throttle = 1.0;  self.wheel_brake = 0.0;  self.tgt_roll = 0.0;
        #CLAUDE+ past Vr on the stroke the aircraft starts to rotate, as in a tail-down launch, so it does not leave the bow at pitch 0 and sink
        self.tgt_pitch = (v >= m.vr) ? math.min(carrier_lof_pitch(self, v), self.pitch + TAKEOFF_ROTATE_DPS * dt) : 0.0;
        #CLAUDE+ lifted off the shuttle before the end of the stroke, rotating past Vr: the launch ends there
        if (!self.on_ground) {
            self.launch_mps2 = 0.0;  self.launch_left_m = 0.0;
            m.cat_end_mps = carrier_rel_speed(self);  m.roll_m = along - m.along0;  m.t_roll = m.t_all;
            m.lof = { along: along, v: v, t: m.t_all };
            self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;  self.gamma_cmd_t = self.time or 0.0;
            m.phase = (v < m.vr) ? "bow" : "climb_out";  m.t = 0.0;
            print(sprintf("Takeoff: lift-off on the catapult at %.1f m/s airspeed, %.0f m along the stroke", v, along - m.cat_along0));
            return 1;
        }
        if (self.launch_mps2 <= 0.0) {   # the physics ended the stroke
            self.launch_mps2 = 0.0;
            m.cat_end_mps = carrier_rel_speed(self);
            m.roll_m = along - m.along0;  m.t_roll = m.t_all;
            print(sprintf("Takeoff: end of the catapult stroke at %.1f m/s over the deck, %.1f m/s airspeed, Vr %.1f m/s; %.0f m of deck left",
                          m.cat_end_mps, v, m.vr, rec.length_m - along));
            m.phase = (v >= m.vr) ? "rotate" : "roll";  m.t = 0.0;
        }
        return 1;
    }
    #CLAUDE+ ran off the bow still rolling: lift-off where the deck ends
    if (m.phase == "roll" and !self.on_ground and along > rec.length_m) {
        m.roll_m = along - m.along0;  m.t_roll = m.t_all;
        m.lof = { along: along, v: v, t: m.t_all };
        self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;  self.gamma_cmd_t = self.time or 0.0;
        m.phase = (v < m.vr) ? "bow" : "climb_out";  m.t = 0.0;
        print(sprintf("Takeoff: off the bow at %.1f m/s airspeed, Vr %.1f m/s%s", v, m.vr, (v < m.vr) ? ": below Vr, holding the attitude" : ""));
        return 1;
    }
    #CLAUDE+ off the deck below Vr: the lift-off attitude at full power until it reaches Vr and stops sinking
    if (m.phase == "bow") {
        self.throttle = 1.0;  self.tgt_roll = 0.0;
        self.tgt_pitch = math.min(carrier_lof_pitch(self, v), self.pitch + TAKEOFF_ROTATE_DPS * dt);
        if (v >= m.vr and self.v_up >= 0.0) {
            m.phase = "climb_out";  m.t = 0.0;
            self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;  self.gamma_cmd_t = self.time or 0.0;
            print(sprintf("Takeoff: flying at %.1f m/s, %.1f ft below the deck at the lowest; climbing out", v, m.sink_ft));
        }
        return 1;
    }
    return 0;
};

#CLAUDE+ Test: a dead-reckoned ship, no scenario needed: lat, lon, ship_hdg, ship_kt, as test_curved_carrier_landing; spot_m, catapult, flaps.
var test_carrier_takeoff = func(opts = nil) {
    opts = opts or {};
    var st = fS.state;
    if (st.manoeuvre != nil) { print("test_carrier_takeoff: manoeuvre " ~ st.manoeuvre.name ~ " is running");  return nil; }
    var lo = { carrier: opts["carrier"] or carrierName };
    lo.ship = reference_state(make_reference({ lat: opts["lat"] or 43.0, lon: opts["lon"] or 5.4, alt_ft: 0.0,
                hdg: (opts["ship_hdg"] != nil) ? opts["ship_hdg"] : st.hdg, spd_kt: (opts["ship_kt"] != nil) ? opts["ship_kt"] : 20.0 }));
    foreach (var k; ["spot_m", "catapult", "flaps", "alt_ft", "hdg", "speed_kt", "schedule", "monitor_rows", "preview"]) if (opts[k] != nil) lo[k] = opts[k];
    print(sprintf("TEST carrier take-off from %s, heading %.0f at %.0f kt, %s", lo.carrier, lo.ship.hdg, lo.ship.spd_kt, lo["catapult"] ? "catapult" : "free run"));
    return start_manoeuvre(modelName, st, "takeoff", lo);
};

########################## lineup (0.7.3, renamed from approach in 0.7.4.1) ###########################
#CLAUDE+ Lineup: guidance above cruise(). Guidance only produces a heading, an altitude and a speed; the existing laws fly them
#CLAUDE+ (update_roll_target, update_pitch_target, hold_speed), so the user targets tgt_heading and tgt_altitude_ft are not touched until the
#CLAUDE+ documented hand-back (the same rule as every other manoeuvre). Nothing here is specific to one aircraft or one use: the line, the
#CLAUDE+ funnel and the gate are plain geometry, and what happens at the gate is another manoeuvre (then).
#CLAUDE+
#CLAUDE+ The line: a reference (hash { lat, lon, alt_ft, hdg, spd_kt } or an AI property path such as "/ai/models/carrier[0]": fixed if its
#CLAUDE+ speed is 0, otherwise dead-reckoned), an inbound course, a glide angle and a gate. Everything is worked in the frame of the
#CLAUDE+ reference, so a moving reference only changes the closing speed and adds a crab angle.
#CLAUDE+   x   distance along the course from the reference (negative before it); the gate is at x = -gate_m
#CLAUDE+   xt  cross-track error, positive to the right of the course;  dtg = distance to the gate along the course
#CLAUDE+
#CLAUDE+ Phases: 0 check (start_lineup: is the line reachable in time?) -> 1 intercept (turn onto the line, capture the height) ->
#CLAUDE+         2 track (inside the funnel, which narrows towards the gate) -> gate (entry conditions checked) -> hand-over to then, or cruise.
#CLAUDE+ Abort (reference lost, not closing, no longer reachable, left the funnel, too slow, gate conditions not met, timeout): on_abort =
#CLAUDE+ "goaround" (default: full power, climb to the safe height on the course, 
#CLAUDE+ or on the present heading if that is more than NAV_GA_COURSE_DEG from the course, 
#CLAUDE+ then cruise), "cruise" (hand back now), "reposition", described below, or a function(self, m, reason)
#CLAUDE+ The on_abort function is called with no manoeuvre running, so it can start one with start_manoeuvre. If it starts none, the aircraft is handed back to cruise.
#CLAUDE+ Leaving the funnel is not an abort in itself. A line that has moved from under the aircraft, for example when the reference turns, is flown again from the
#CLAUDE+ intercept phase for as long as the phase 0 check on the present state says that the gate can still be reached with a margin, up to NAV_MAX_REINT times.
#CLAUDE+ The heading of a turning reference is smoothed before it turns the line, so that the far end of the line does not sweep sideways faster than the aircraft can follow.
#CLAUDE+ Reposition, 0.7.4.2: only with on_abort = "reposition", and only once per line-up. It is used after an abort the geometry can cure, and at a bad
#CLAUDE+ start, that is a phase 0 refusal because the aircraft is past the gate or cannot reach the line in time. It is not used when the reference is lost,
#CLAUDE+ the aircraft is too slow, the line-up timed out, or the line-up speed cannot close on the reference; those go around as before.
#CLAUDE+ The aircraft flies to a start point on the extended line NAV_REPO_LEAD_S of closing time before the gate, at least 3 turn radii, offset
#CLAUDE+ NAV_REPO_OFFSET_R turn radii to the side it is on, at the glide path height there; phase reposition_out. It intercepts the offset line through
#CLAUDE+ the point flying outbound, and once past the point, on that line and heading outbound, it turns back onto the course, phase reposition_turn, and a fresh phase 0 check decides: reachable means attempt 2 from the intercept phase, otherwise an abort and the go-around.
#CLAUDE+ The start point moves with the reference and turns with the line. An abort after the reposition always goes around.
#CLAUDE+ The result is left in state.last_lineup { outcome, reason, phase, t, dtg, xt, dh_ft, dv, dpsi, gamma, roll, attempt, repos, first_reason }.
#CLAUDE+ outcome is "gate", "abort", or "reposition" while a reposition is being flown; repos is the number of repositions flown; first_reason is the abort
#CLAUDE+ or refusal that caused the reposition.
#CLAUDE+
#CLAUDE+ start_lineup(self, opts). opts:
#CLAUDE+   ref (required), course_deg (the direction of flight along the line, default: the bearing to the reference, i.e. straight in), course_rel,
#CLAUDE+   course_rel = 1 measures course_deg from the heading of the reference: 0 is the same direction as the reference, a landing from astern, and
#CLAUDE+   180 is the opposite direction, a head-on pass from ahead of it. The gate lies gate_m before the reference along the course, so the aircraft
#CLAUDE+   must start on the side of the reference that the course comes from. Phase 0 says when the course looks reversed.
#CLAUDE+   glide_deg (0 = level; positive: the path descends towards the reference), gate_m (distance before the reference where the line-up ends, 0),
#CLAUDE+   gate_dh_ft (gate height above the reference; default: the glide path height, or for a level line the present height above it) or gate_alt_ft (MSL),
#CLAUDE+   speed_mps / speed_kt: the line-up speed. Default perf cruise_speed_mps, the published cruise speed; without it, the speed flown when start_lineup is called.
#CLAUDE+   Never below 1.25 x the 1 g stall speed.
#CLAUDE+   then (name of the manoeuvre to start at the gate) with then_opts, on_abort, ga_margin_ft (default perf goaround_margin_ft, else 1000),
#CLAUDE+   gate_xt_m, gate_dh_tol_ft, gate_hdg_deg (override the gate tolerances), force (1 = skip the phase 0 check), preview (1 = print it and stop).
#CLAUDE+   flaps, 0.8.2: flap fraction commanded when the line-up starts; the physics keeps the flaps up above the flap limit speed.
#CLAUDE+ Gate tolerances: the entry conditions of the successor if it has any (NAV_ENTRY), otherwise the NAV_GATE_* defaults.
var NAV_LOOKAHEAD_S  = 8.0;     # s    intercept look-ahead: the track angle is atan(cross-track / (speed x this)), a damped (zeta about 0.8) capture
var NAV_MAX_INTERCEPT = 45.0;   # deg  steepest intercept angle to the line
var NAV_SETTLE_S     = 10.0;    # s    time the aircraft needs on the line before the gate (also the margin in the phase 0 check)
var NAV_FUNNEL_DEG   = 3.0;     # deg  half-angle of the cross-track funnel (width = gate width + distance to the gate x tan of this)
var NAV_FUNNEL_V_DEG = 1.5;     # deg  the same for height
var NAV_GATE_XT_M    = 25.0;    # m    gate: largest cross-track error
var NAV_GATE_DH_FT   = 80.0;    # ft   gate: largest height error
var NAV_GATE_HDG_DEG = 5.0;     # deg  gate: largest heading error against the commanded heading
var NAV_GATE_V_FRAC  = 0.10;    #      gate: speed within this fraction of the line-up speed m.v_lineup
var NAV_GATE_GAMMA_DEG = 3.0;   # deg  gate: path angle within this of the glide path
var LAND_MAX_ENTRY_VREF = 1.6;   #      landing phase 0 refuses an approach started faster than this x Vref; also the start speed of the landing tests   #CLAUDE+ 0.11.1
var NAV_GATE_ROLL_DEG  = 8.0;   # deg  gate: largest roll angle
var NAV_OUT_S        = 1.0;     # s    outside the funnel for this long aborts
var NAV_MAX_REINT    = 5;       #      how many times the aircraft may drop back to the intercept phase
var NAV_REINT_MARGIN = 1.0;     #      a re-intercept needs the time required to be below this fraction of the time to the gate, which already includes the settle time
var NAV_REF_HDG_TAU_S = 6.0;    # s    smoothing of a turning reference heading, shortened to a quarter of the time to the gate
var NAV_REF_VS_TAU_S = 3.0;     # s    smoothing of the estimated climb rate of the reference
var NAV_GROSS        = 4.0;     #      a cross-track or height error beyond this many funnel widths aborts at once
var NAV_GA_COURSE_DEG = 20.0;   # deg  go-around: fly the course only if the heading is within this of it, otherwise hold the present heading
var NAV_TIMEOUT_S    = 900.0;   # s    a line-up not at the gate by then aborts
var NAV_LOG_DT       = 5.0;     # s    spacing of the log lines
var NAV_GA_MARGIN_FT = 1000.0;  # ft   go-around: climb this far above the abort height (or the gate height)
var NAV_GA_TIMEOUT_S = 300.0;   # s    go-around: hand back to cruise after this whatever the height
var NAV_REPO_LEAD_S  = 30.0;    # s    reposition: closing time from the start point to the gate   #CLAUDE+ 0.7.4.2
var NAV_REPO_OFFSET_R = 2.0;    #      reposition: start point offset from the line, in turn radii: a 180 degree turn there ends on the line   #CLAUDE+ 0.7.4.2
var NAV_REPO_INBOUND_DEG = 20.0; # deg reposition: the turn onto the course ends, and phase 0 is checked, within this of the course   #CLAUDE+ 0.7.4.2
var NAV_REPO_ON_LINE_R = 0.5;   #      reposition: the turn back starts only within this many turn radii of the offset line   #CLAUDE+ 0.7.4.2.2
var NAV_REPO_OUT_DEG = 30.0;    # deg  reposition: and only within this of the outbound direction   #CLAUDE+ 0.7.4.2.2
var NAV_REPO_TURN_DEG = 90.0;   # deg  reposition: a heading change larger than this is turned towards the offset line   #CLAUDE+ 0.7.4.4
var NAV_REPO_TIMEOUT_S = 600.0; # s    reposition: abort and go around if the line has not been reached by then   #CLAUDE+ 0.7.4.2

var nav_tan = func(deg) { var r = deg * D2R; return math.sin(r) / math.cos(r); };

# The entry conditions a successor needs at the gate: name -> func(self, opts, spec) that adjusts spec (see nav_entry_spec for its keys).
var NAV_ENTRY = {
    dive: func(self, opts, spec) { spec.v_min = 1.3 * v_stall_1g(self); },   # the push-over needs speed in hand
};

# Gate tolerances for a successor: { xt_m, dh_ft, hdg_deg, gamma_deg, roll_deg, v_min, v_max } (v_min and v_max nil = no requirement of its own).
var nav_entry_spec = func(self, name, opts) {
    var spec = { xt_m: NAV_GATE_XT_M, dh_ft: NAV_GATE_DH_FT, hdg_deg: NAV_GATE_HDG_DEG, gamma_deg: NAV_GATE_GAMMA_DEG,
                 roll_deg: NAV_GATE_ROLL_DEG, v_min: nil, v_max: nil };
    var f = (name == nil) ? nil : NAV_ENTRY[name];
    if (f != nil) f(self, opts, spec);
    return spec;
};

# Highest turn rate (rad/s) the heading law can command at speed v: its rate limit or the bank limit, whichever is lower.
var turn_rate_max = func(self, v) {
    var rate = (self.perf["max_turn_rate_dps"] or 3.0) * D2R;
    var bank = g * nav_tan(math.min(self.perf.max_bank_angle, 89.0)) / math.max(v, 1.0);
    return math.min(rate, bank);
};

# Fly the commanded heading and altitude with the existing laws without overwriting the user targets.
#CLAUDE+ 0.12.0: horizontal speed through the air, m/s.
var air_vh = func(self) {
    var e = self.v_east - (self["wind_e"] or 0.0);  var n = self.v_north - (self["wind_n"] or 0.0);
    return math.sqrt(e * e + n * n);
};

#CLAUDE+ 0.12.0: the heading in deg that holds the ground track track_deg in the wind at the aircraft.
var wind_crab_hdg = func(self, track_deg) {
    var w = wind_here(self);
    return wrap360(nav_crab(track_deg * D2R, { vE: -w.e, vN: -w.n }, math.max(air_vh(self), 10.0)) * R2D);
};

var nav_steer = func(self, hdg, alt_ft, dt, v_ref = nil) {
    var h0 = self.tgt_heading;  var a0 = self.tgt_altitude_ft;
    self.tgt_heading = hdg;  self.tgt_altitude_ft = alt_ft;
    update_roll_target(self, dt);
    update_pitch_target(self, dt, v_ref);
    self.tgt_heading = h0;  self.tgt_altitude_ft = a0;
};

#CLAUDE+ 0.7.4.2: heading in rad that makes the track RELATIVE TO THE REFERENCE point along theta in rad, at horizontal speed vh in m/s:
#CLAUDE+ theta plus the crab angle that cancels the reference's own velocity across theta. tl from reference_local.
var nav_crab = func(theta, tl, vh) {
    var sc = math.clamp((tl.vE * math.cos(theta) - tl.vN * math.sin(theta)) / math.max(vh, 1.0), -0.9, 0.9);
    return theta + math.atan2(sc, math.sqrt(1.0 - sc * sc));
};

# The line at this instant, from the aircraft's position and the reference's present state (closed form, a few microseconds):
# { x, xt, dtg, xdot (closing speed along the course), xdot_cmd (the same on the commanded heading), xtdot, course, us, uc, gate_alt_ft, path_alt_ft, psi_deg, alt_cmd_ft, xt_tol, v_tol_ft, ref_alt_ft, w_al, tl }
var nav_geometry = func(self, m, dt = 0.0) {
    var pos = own_position(self);
    var tl  = reference_local(m.ref, sim_time(), pos.lat, pos.lon);
    if (tl == nil) return nil;
    #CLAUDE+ 0.12.0: ta, the reference's velocity relative to the air. Steering and the closing speed it plans are worked in the air: a fixed runway
    #CLAUDE+ in a headwind moves away through the air at the wind speed, so nav_crab's cancelling of the reference's motion becomes the wind correction.
    var wa = wind_here(self);
    var ta = { vE: tl.vE - wa.e, vN: tl.vN - wa.n };
    var rh = tl.hdg;
    if (m.course_rel) {                                 #CLAUDE+ 0.7.3.4: smoothed heading of the reference
        if (m.ref_hdg_f == nil) m.ref_hdg_f = tl.hdg;
        else if (dt > 0.0) {
            var tau = NAV_REF_HDG_TAU_S;
            var lg = m.last_geo;
            if (lg != nil and lg.xdot > 1.0) tau = math.min(tau, 0.25 * math.max(lg.dtg, 0.0) / lg.xdot);
            m.ref_hdg_f = wrap360(m.ref_hdg_f + wrap180(tl.hdg - m.ref_hdg_f) * dt / (tau + dt));
        }
        rh = m.ref_hdg_f;
    }
    if (dt > 0.0 and m.ref_alt_prev != nil) {           #CLAUDE+ 0.7.3.4: climb rate of the reference in ft/s
        var vs = math.clamp((tl.alt_ft - m.ref_alt_prev) / dt, -60.0, 60.0);
        m.ref_vs += (vs - m.ref_vs) * dt / (NAV_REF_VS_TAU_S + dt);
    }
    m.ref_alt_prev = tl.alt_ft;
    var course = wrap360((m.course_rel ? rh : 0.0) + m.course_deg);
    var us = math.sin(course * D2R);  var uc = math.cos(course * D2R);
    var px = -tl.e;  var py = -tl.n;                    # the aircraft relative to the reference
    var x  = px * us + py * uc;
    var xt = px * uc - py * us;
    var rvx = self.v_east - tl.vE;  var rvy = self.v_north - tl.vN;   # velocity relative to the reference
    var xdot  = rvx * us + rvy * uc;
    var xtdot = rvx * uc - rvy * us;
    var dtg = -m.gate_m - x;
    var gate_alt = (m.gate_alt_ft != nil) ? m.gate_alt_ft : tl.alt_ft + m.gate_dh_ft;
    var tg = nav_tan(m.glide);
    var dpos = math.max(dtg, 0.0);
    var path_alt = gate_alt + dpos * tg * 3.28084;
    var tfe = turb_funnel_extra(self);   #CLAUDE+ 0.13.1: wider in turbulence
    var xt_tol = m.gate.xt_m + dpos * nav_tan(NAV_FUNNEL_DEG) + tfe.xt_m;   #CLAUDE~ 0.13.1: + tfe.xt_m
    var v_tol  = m.gate.dh_ft + dpos * nav_tan(NAV_FUNNEL_V_DEG) * 3.28084 + tfe.dh_ft;   #CLAUDE~ 0.13.1: + tfe.dh_ft
    # heading: track angle from the cross-track error (clamped), then the crab that cancels the reference's own motion
#CLAUDE-    var vh  = math.max(math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north), 10.0);
    var vh  = math.max(air_vh(self), 10.0);   #CLAUDE~ 0.12.0: horizontal airspeed
#CLAUDE-    var ang = math.clamp(math.atan2(xt, vh * NAV_LOOKAHEAD_S), -NAV_MAX_INTERCEPT * D2R, NAV_MAX_INTERCEPT * D2R);
    #CLAUDE~ 0.17.2: m.lookahead_s, when a manoeuvre sets it, in place of NAV_LOOKAHEAD_S: the curve's short final
    var ang = math.clamp(math.atan2(xt, vh * (m["lookahead_s"] or NAV_LOOKAHEAD_S)), -NAV_MAX_INTERCEPT * D2R, NAV_MAX_INTERCEPT * D2R);
    var theta = course * D2R - ang;
#CLAUDE-    var psi = nav_crab(theta, tl, vh);   #CLAUDE~ 0.7.4.2: the crab is now nav_crab, shared with the reposition; same formula
    var psi = nav_crab(theta, ta, vh);   #CLAUDE~ 0.12.0: ta, relative to the air
    # height: the path height plus 10 s of its rate, which is what update_pitch_target's 0.1/s law needs for no steady lag
    var alt_cmd = path_alt + 32.8084 * (-xdot * tg) + 10.0 * m.ref_vs;     #CLAUDE~ 0.7.3.4: plus 10 s of the climb rate of the reference, the same lag removal
    #CLAUDE+ 0.17.2: m.dh_gain, when a manoeuvre sets it, multiplies the height error the height law sees, so a short final corrects it sooner:
    #CLAUDE+ the law's 0.1 per second leaves most of a 2 ft error at the handover still there at the touchdown, 10 m long on the deck
    if (m["dh_gain"] != nil) alt_cmd += (m.dh_gain - 1.0) * (path_alt - self.alt_ft);
    if (m.glide > 0.0 and self.alt_ft < path_alt - v_tol) alt_cmd = self.alt_ft;   # below the glide path: hold until it comes down to us
#CLAUDE-    var xdot_cmd = vh * math.cos(psi - course * D2R) - (tl.vE * us + tl.vN * uc);      # closing speed once the aircraft is on the commanded heading
    var xdot_cmd = vh * math.cos(psi - course * D2R) - (ta.vE * us + ta.vN * uc);      # closing speed once the aircraft is on the commanded heading   #CLAUDE~ 0.12.0: ta
    #CLAUDE~ 0.12.0: w_al, the reference's speed along the course relative to the air, so phase 0 and the reposition plan the closing speed in the wind;
    #CLAUDE+ ta added for the reposition's crab
    return { x: x, xt: xt, dtg: dtg, xdot: xdot, xdot_cmd: xdot_cmd, xtdot: xtdot, course: course, us: us, uc: uc, gate_alt_ft: gate_alt, path_alt_ft: path_alt,
             psi_deg: wrap360(psi * R2D), alt_cmd_ft: alt_cmd, xt_tol: xt_tol, v_tol_ft: v_tol, ref_alt_ft: tl.alt_ft,
             w_al: ta.vE * us + ta.vN * uc, tl: tl, ta: ta };
};

# Phase 0: can the line be reached in time? Returns { ok, why, t_req, t_avail, fix }. All times from the aircraft profile.
var nav_check = func(self, m, nl) {
    var v = math.max(m.v_lineup, 1.0);
    if (nl.dtg < 0.0) {
        var why = sprintf("the aircraft is already %.0f m past the gate", -nl.dtg);
        if (-nl.dtg > 2.0 * m.gate_m)       #CLAUDE+ 0.7.3.2: reversing the course would put the aircraft before the gate
            why = why ~ sprintf("; the course may be reversed, try course_deg %.0f", wrap360(m.course_deg + 180.0));
        return { ok: 0, why: why, t_req: 0.0, t_avail: 0.0, fix: 1 };   #CLAUDE~ 0.7.4.2: fix = 1 when a reposition can cure the refusal
    }
#CLAUDE-    var vn = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);   #CLAUDE~ 0.7.3.1
    var vn = air_vh(self);   #CLAUDE~ 0.12.0: horizontal airspeed, to go with w_al relative to the air. Before: #CLAUDE~ 0.7.3.1: closing speed from the speed flown now if that is lower than the line-up speed (it was the line-up speed: a slow aircraft was accepted, then aborted "not closing" at once)
    var closure = math.min(v, vn) - nl.w_al;
    if (closure < 5.0) return { ok: 0, why: sprintf("cannot close on the reference at the present speed (closing speed %.1f m/s at %.0f m/s; speed up first)", closure, math.min(v, vn)), t_req: 0.0, t_avail: 0.0, fix: 0 };   #CLAUDE~ 0.7.4.2: fix 0
    var om  = turn_rate_max(self, v);
    var th  = math.clamp(math.atan2(math.abs(nl.xt), v * NAV_LOOKAHEAD_S), 10.0 * D2R, NAV_MAX_INTERCEPT * D2R);
    var dps = math.abs(wrap180(nl.psi_deg - self.hdg)) * D2R;
    var t_lat = (dps + th) / om + math.abs(nl.xt) / (v * math.sin(th)) + NAV_SETTLE_S;      # turn onto the intercept, fly it, turn back, settle
    var dh = math.abs(nl.path_alt_ft - self.alt_ft) / 3.28084;
    var tg = nav_tan(m.glide);
    var t_vert = NAV_SETTLE_S;
    if (m.glide > 0.0 and self.alt_ft < nl.path_alt_ft) t_vert += dh / math.max(closure * tg, 0.1);        # level until the glide path comes down
    else t_vert += dh / math.max(0.5 * math.min(self.perf.climb_rate, self.perf.descent_rate) * 0.00508, 0.5);
    var t_req = math.max(t_lat, t_vert);
    var t_av  = nl.dtg / closure;
    if (t_req > t_av)
        return { ok: 0, why: sprintf("the line cannot be reached in time: needs %.0f s (turn and intercept %.0f s, height %.0f s), %.0f s to the gate", t_req, t_lat, t_vert, t_av), t_req: t_req, t_avail: t_av, fix: 1 };   #CLAUDE~ 0.7.4.2: fix 1
    return { ok: 1, why: "", t_req: t_req, t_avail: t_av, fix: 0 };   #CLAUDE~ 0.7.4.2: fix 0
};

var start_lineup = func(self, opts = nil) {   #CLAUDE~ 0.7.4.1: renamed from approach
    opts = opts or {};
    var ref = make_reference(opts["ref"]);
    if (ref == nil) {
        print("Lineup refused: needs a reference (opts.ref)");
        return nil;
    }
    var pos = own_position(self);
    var tl0 = reference_local(ref, sim_time(), pos.lat, pos.lon);
    if (tl0 == nil) {
        print("Lineup refused: the reference is missing or not valid");
        return nil;
    }
#CLAUDE-    var vs1 = v_stall_1g(self);
    #CLAUDE+ 0.8.2: opts.flaps, a flap fraction commanded when the line-up starts; the speed floor uses its stall speed, so a landing line-up can fly Vref
    var fl  = opts["flaps"];
    var vs1 = (fl != nil) ? v_stall_flaps(self, fl) : v_stall_1g(self);   #CLAUDE~ 0.8.2: was v_stall_1g(self)
    var v_lineup = opts["speed_mps"];
    if (v_lineup == nil and opts["speed_kt"] != nil) v_lineup = opts["speed_kt"] * kts_to_mps;
    if (v_lineup == nil) v_lineup = self.perf["cruise_speed_mps"];   #CLAUDE~ 0.7.4.2: perf key was approach_speed_mps
    if (v_lineup == nil) v_lineup = self.speed * kts_to_mps;
    v_lineup = math.max(v_lineup, 1.25 * vs1);
    var rel = opts["course_rel"] or 0;
    var m = {
        name: "lineup", phase: "intercept", t: 0.0,   #CLAUDE~ 0.7.4.1: renamed from approach
        ref: ref, course_rel: rel,
        course_deg: (opts["course_deg"] != nil) ? opts["course_deg"] : (rel ? 0.0 : wrap360(math.atan2(tl0.e, tl0.n) * R2D)),
        glide: opts["glide_deg"] or 0.0,
        gate_m: opts["gate_m"] or 0.0,
        gate_alt_ft: opts["gate_alt_ft"], gate_dh_ft: 0.0,
        v_lineup: v_lineup, then: opts["then"], then_opts: opts["then_opts"],
        on_abort: opts["on_abort"] or "goaround",
        ga_margin_ft: opts["ga_margin_ft"] or self.perf["goaround_margin_ft"] or NAV_GA_MARGIN_FT,
        attempt: 1, max_attempts: 1,
        repos_left: 0, repos_used: 0, repos_reason: "", repo: nil,   #CLAUDE+ 0.7.4.2: reposition bookkeeping, see nav_start_reposition
        out_t: 0.0, log_t: 0.0, last_geo: nil, gate: nil, reint: 0, ref_hdg_f: nil, ref_alt_prev: nil, ref_vs: 0.0,
        ga_alt_ft: 0.0, ga_hdg: 0.0,
        update: update_lineup_reference
    };
    if (m.gate_alt_ft == nil) {
        m.gate_dh_ft = (opts["gate_dh_ft"] != nil) ? opts["gate_dh_ft"]
                     : ((m.glide > 0.0) ? m.gate_m * nav_tan(m.glide) * 3.28084 : self.alt_ft - tl0.alt_ft);
    }
    var gt = nav_entry_spec(self, m.then, m.then_opts);
    if (opts["gate_xt_m"] != nil)     gt.xt_m = opts["gate_xt_m"];
    if (opts["gate_dh_tol_ft"] != nil) gt.dh_ft = opts["gate_dh_tol_ft"];
    if (opts["gate_hdg_deg"] != nil)  gt.hdg_deg = opts["gate_hdg_deg"];
    gt.v_min = math.max((1.0 - NAV_GATE_V_FRAC) * v_lineup, gt.v_min or 0.0);
    gt.v_max = math.min((1.0 + NAV_GATE_V_FRAC) * v_lineup, gt.v_max or 1.0e9);
    m.gate = gt;
    if (nav_wants_reposition(m)) {   #CLAUDE+ 0.7.4.2: one reposition, so a second attempt is possible
        m.repos_left = 1;  m.max_attempts = 2;
    }

    var nl = nav_geometry(self, m);
    var ck  = nav_check(self, m, nl);
    print(sprintf("Lineup phase 0: gate %.0f m from the reference on course %.0f, %.0f m to go, cross-track %+.0f m, height error %+.0f ft, speed %.0f m/s; %s",
                  m.gate_m, nl.course, nl.dtg, nl.xt, self.alt_ft - nl.path_alt_ft, m.v_lineup,
                  ck.ok ? sprintf("reachable (needs %.0f s, %.0f s available)", ck.t_req, ck.t_avail) : "REFUSED: " ~ ck.why));
    #CLAUDE+ 0.7.4.2: a bad start that a reposition can cure starts the line-up with the reposition instead of refusing
    if (!ck.ok and !opts["force"] and ck.fix and nav_can_reposition(m, nl)) {
        print("Lineup: bad start, repositioning first: " ~ ck.why);
        if (opts["preview"]) return nil;
        m.phase = "check";
        nav_record(self, m, nl, "reposition", ck.why);
        nav_start_reposition(self, m, nl, ck.why);
        if (fl != nil) self.flaps_cmd = fl;   #CLAUDE+ 0.8.2
        if (m.then == "land") self.gear_cmd = 1.0;   #CLAUDE+ 0.11.0
        self.manoeuvre = m;
        return m;
    }
    if (!ck.ok and !opts["force"]) {
        self.last_lineup = { outcome: "refused", reason: ck.why, phase: "check", t: 0.0, dtg: nl.dtg, xt: nl.xt, dh_ft: self.alt_ft - nl.path_alt_ft,
                               dv: 0.0, dpsi: 0.0, gamma: self.gamma_deg or 0.0, roll: self.roll, attempt: 1 };
        return nil;
    }
    if (opts["preview"]) return nil;
    self.last_lineup = nil;
    if (fl != nil) self.flaps_cmd = fl;   #CLAUDE+ 0.8.2
    if (m.then == "land") self.gear_cmd = 1.0;   #CLAUDE+ 0.11.0: gear down for a landing; it extends once below the gear limit speed
    self.manoeuvre = m;
    return m;
};

# Record the errors at the gate or at the abort in state.last_lineup.
var nav_record = func(self, m, nl, outcome, reason) {
    var r = { outcome: outcome, reason: reason, phase: m.phase, t: m.t, attempt: m.attempt, reint: m.reint,
              dtg: 0.0, xt: 0.0, dh_ft: 0.0, dv: self.speed * kts_to_mps - m.v_lineup, dpsi: 0.0,
              gamma: self.gamma_deg or 0.0, roll: self.roll,
              repos: m.repos_used, first_reason: m.repos_reason };   #CLAUDE~ 0.7.4.2: repos and first_reason added
    if (nl != nil) {
        r.dtg = nl.dtg;  r.xt = nl.xt;  r.dh_ft = self.alt_ft - nl.path_alt_ft;  r.dpsi = wrap180(self.hdg - nl.psi_deg);
    }
    self.last_lineup = r;
    return r;
};

# Hand the aircraft back to cruise with a documented heading and altitude.
var nav_handback = func(self, hdg, alt_ft, dt) {
    self.tgt_heading = hdg;
    self.tgt_altitude_ft = alt_ft;
    self.manoeuvre = nil;
    cruise(self, dt);
};

var nav_abort = func(self, m, nl, dt, reason, can_repo = 1) {   #CLAUDE~ 0.7.4.2: can_repo = 0 for an abort that a reposition cannot cure
    var g2 = (nl != nil) ? nl : m.last_geo;
    if (can_repo and nav_wants_reposition(m) and nav_can_reposition(m, g2)) {   #CLAUDE+ 0.7.4.2
        print(sprintf("Lineup ABORT in phase %s after %.1f s: %s; repositioning", m.phase, m.t, reason));
        nav_record(self, m, g2, "reposition", reason);
        nav_start_reposition(self, m, g2, reason);
        nav_reposition(self, m, g2, dt);
        return;
    }
    nav_record(self, m, nl, "abort", reason);
    print(sprintf("Lineup ABORT in phase %s after %.1f s: %s", m.phase, m.t, reason));
    if (nav_wants_reposition(m))                                                 #CLAUDE+ 0.7.4.2
        print((m.repos_used > 0) ? "Lineup: the one reposition has been used: go-around" : "Lineup: a reposition cannot cure this: go-around");
    m.ga_hdg    = self.hdg;                    #CLAUDE~ 0.7.3.3: the course only when the heading is already close to it
    if (g2 != nil and math.abs(wrap180(g2.course - self.hdg)) < NAV_GA_COURSE_DEG) m.ga_hdg = g2.course;
    m.ga_alt_ft = math.max(self.alt_ft, (g2 != nil) ? g2.gate_alt_ft : self.alt_ft) + m.ga_margin_ft;
    var oa = m.on_abort;
    if (typeof(oa) == "func") {
        self.manoeuvre = nil;                              #CLAUDE~ 0.7.3.1: cleared first, so the handler can start a manoeuvre (start_manoeuvre refuses while one is running)
        oa(self, m, reason);
        if (self.manoeuvre != nil) return;                 # the handler started something else
        nav_handback(self, self.hdg, self.alt_ft, dt);
        return;
    }
    if (oa == "cruise") {
        nav_handback(self, m.ga_hdg, self.alt_ft, dt);
        return;
    }
    m.phase = "goaround";  m.t = 0.0;
    print(sprintf("Lineup go-around: full power, climb to %.0f ft on course %.0f", m.ga_alt_ft, m.ga_hdg));
    nav_goaround(self, m, dt);
};

#CLAUDE+ 0.7.4.2: reposition. on_abort may be a function, so its type is tested before it is compared with a string.
var nav_wants_reposition = func(m) {
    return (typeof(m.on_abort) == "scalar" and m.on_abort == "reposition");
};

#CLAUDE+ 0.7.4.2: a reposition is possible if one is left, the line is known, and the line-up speed closes on the reference by at least 5 m/s, the minimum nav_check uses.
var nav_can_reposition = func(m, nl) {
    return (m.repos_left > 0 and nl != nil and m.v_lineup - nl.w_al >= 5.0);
};

#CLAUDE+ 0.7.4.2: the start point, in the frame of the line: x before the gate by d, and xt offset to the side the aircraft is on.
#CLAUDE+ d = NAV_REPO_LEAD_S of closing time at the line-up speed, at least 3 turn radii. The point keeps its place relative to the line, so it moves
#CLAUDE+ with the reference and turns with a course_rel line. Its height is the glide path height there, kept as dh_ft above the gate height.
var nav_start_reposition = func(self, m, nl, reason) {
    var v    = m.v_lineup;
    var R    = v / math.max(turn_rate_max(self, v), 0.001);
    var side = (nl.xt >= 0.0) ? 1.0 : -1.0;
    var d    = math.max(NAV_REPO_LEAD_S * (v - nl.w_al), 3.0 * R);
    m.repo = { x: -m.gate_m - d, xt: side * NAV_REPO_OFFSET_R * R, side: side, R: R, d: d,
               dh_ft: d * nav_tan(m.glide) * 3.28084, t: 0.0, dir: side, turn_dir: 0 };   #CLAUDE~ 0.7.4.4: turn_dir, the direction of a large turn in reposition_out
    m.repos_left -= 1;  m.repos_used += 1;  m.repos_reason = reason;
    m.phase = "reposition_out";  m.log_t = m.t;
    self.aerobatic = 0;  self.brake_cmd = 0;
    print(sprintf("Lineup reposition: to a start point %.0f m before the gate and %.0f m %s of the course, at %.0f ft; turn radius %.0f m",
                  d, math.abs(m.repo.xt), (side > 0.0) ? "right" : "left", nl.gate_alt_ft + m.repo.dh_ft, R));
};

#CLAUDE+ 0.7.4.2: one tick of the reposition. reposition_out flies outbound along the offset line to the start point, crabbing for the reference's
#CLAUDE+ motion. reposition_turn turns back onto the course, towards the line. Within NAV_REPO_INBOUND_DEG of the
#CLAUDE+ course a fresh phase 0 check decides: reachable means attempt 2 from the intercept phase, otherwise an abort, which then goes around.
var nav_reposition = func(self, m, nl, dt) {
    var rp  = m.repo;
    rp.t += dt;
    var v   = self.speed * kts_to_mps;
#CLAUDE-    var vh  = math.max(math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north), 10.0);
    var vh  = math.max(air_vh(self), 10.0);   #CLAUDE~ 0.12.0: horizontal airspeed
    var alt = nl.gate_alt_ft + rp.dh_ft;
    if (rp.t > NAV_REPO_TIMEOUT_S) { nav_abort(self, m, nl, dt, sprintf("reposition not finished in %.0f s", NAV_REPO_TIMEOUT_S), 0); return; }
    if (v < 1.1 * v_stall_1g(self)) { nav_abort(self, m, nl, dt, sprintf("too slow in the reposition (%.0f m/s)", v), 0); return; }

    #CLAUDE~ 0.7.4.2.2: reposition_out was a direct flight to the start point, so the aircraft could arrive from any direction, and the turn back,
    #CLAUDE+ built for an aircraft flying outbound, then ended well off the line: test case 4 of 0.7.4.2.1 ended 1688 m off and 25 deg off the course.
    #CLAUDE+ Now the aircraft intercepts the offset line through the start point flying outbound, with the same look-ahead law as the line itself,
    #CLAUDE+ and the turn back starts only once it is past the start point, on the offset line and heading outbound.
    if (m.phase == "reposition_out") {
        var d    = nl.xt - rp.xt;                                 # m right of the offset line, measured in the course frame
        var out  = wrap360(nl.course + 180.0);                    # outbound direction
        var ang  = math.clamp(math.atan2(-d, vh * NAV_LOOKAHEAD_S), -NAV_MAX_INTERCEPT * D2R, NAV_MAX_INTERCEPT * D2R);   # -d: right of the outbound track
        var togo = nl.x - rp.x;                                   # m still to fly outbound to the start point; negative once past it
        var back = math.abs(wrap180(self.hdg - out));
        if (togo > 0.0 or math.abs(d) > NAV_REPO_ON_LINE_R * rp.R or back > NAV_REPO_OUT_DEG) {
#CLAUDE-            var hcmd = wrap360(nav_crab(out * D2R - ang, nl.tl, vh) * R2D);
            var hcmd = wrap360(nav_crab(out * D2R - ang, nl.ta, vh) * R2D);   #CLAUDE~ 0.12.0: relative to the air
            #CLAUDE+ 0.7.4.4: a large heading change is turned towards the offset line, not the shorter way: the turn moves the aircraft about
            #CLAUDE+ 2 turn radii sideways, and the shorter way could carry it across the line and off the far side, as in test cases 4 and 5.
            #CLAUDE+ A right turn moves the aircraft right of the course while it heads inbound and left while it heads outbound, so the side it
            #CLAUDE+ moves to has the sign of cos of the heading from the course. The direction is kept until the turn still to go is below the threshold.
            var err = wrap180(hcmd - self.hdg);
            if (rp.turn_dir == 0 and math.abs(err) > NAV_REPO_TURN_DEG)
                rp.turn_dir = (math.cos((self.hdg - nl.course) * D2R) * (-d) >= 0.0) ? 1.0 : -1.0;
            if (rp.turn_dir != 0) {
                var left = wrap360(rp.turn_dir * (hcmd - self.hdg));      # turn still to go in the chosen direction
                if (left < NAV_REPO_TURN_DEG or left > 350.0) rp.turn_dir = 0;
                else hcmd = wrap360(self.hdg + rp.turn_dir * math.min(90.0, left));
            }
            nav_steer(self, hcmd, alt, dt);
            hold_speed(self, m.v_lineup);
            if (m.t - m.log_t >= NAV_LOG_DT) {
                m.log_t = m.t;
                print(sprintf("Lineup reposition: %.0f m to go outbound to the start point, %+.0f m from its line, height %+.0f ft from it, %.0f m/s",
                              togo, d, self.alt_ft - alt, v));
            }
            return;
        }
        rp.dir = rp.side;                                         # outbound on the offset line: the turn back is towards the line
        m.phase = "reposition_turn";
        print(sprintf("Lineup reposition: at the start point after %.0f s, turning %s onto course %.0f", rp.t, (rp.dir > 0.0) ? "right" : "left", nl.course));
    }

    var rem = wrap360(rp.dir * (nl.course - self.hdg));        # turn still to go, in the chosen direction
    if (rem > 330.0) rem = 0.0;                                 # just past the course
    if (rem > NAV_REPO_INBOUND_DEG) {
        nav_steer(self, wrap360(self.hdg + rp.dir * math.min(90.0, rem)), alt, dt);
        hold_speed(self, m.v_lineup);
        return;
    }
    var ck = nav_check(self, m, nl);
    if (!ck.ok) { nav_abort(self, m, nl, dt, "after the reposition: " ~ ck.why, 0); return; }
    m.attempt += 1;  m.phase = "intercept";  m.t = 0.0;  m.log_t = 0.0;  m.reint = 0;  m.out_t = 0.0;
    print(sprintf("Lineup reposition complete after %.0f s: attempt %d from the intercept phase, needs %.0f s, %.0f s to the gate",
                  rp.t, m.attempt, ck.t_req, ck.t_avail));
    nav_steer(self, nl.psi_deg, nl.alt_cmd_ft, dt);
    hold_speed(self, m.v_lineup);
};

var nav_goaround = func(self, m, dt) {
    self.throttle = 1.0;
    if ((self.flaps_cmd or 0.0) > FLAPS_TAKEOFF) self.flaps_cmd = FLAPS_TAKEOFF;   #CLAUDE+ 0.8.2: a landing line-up has landing flap down: go-around flap
    if (self.v_up > 0.0) self.gear_cmd = 0.0;   #CLAUDE+ 0.11.0: gear up once climbing
    nav_steer(self, m.ga_hdg, m.ga_alt_ft, dt, climb_speed(self, "rate"));
    var err_m = (m.ga_alt_ft - self.alt_ft) / 3.28084;
    if (err_m < math.max(CLIMB_CAPTURE_MIN_M, 10.0 * self.v_up) or m.t > NAV_GA_TIMEOUT_S) {
        print(sprintf("Lineup go-around complete at %.0f ft: back to cruise", self.alt_ft));
        self.flaps_cmd = 0.0;   #CLAUDE+ 0.8.2: flaps up for cruise
        self.gear_cmd = 0.0;    #CLAUDE+ 0.11.0
        nav_handback(self, m.ga_hdg, m.ga_alt_ft, dt);
    }
};

# Gate: compare the aircraft with the entry conditions. Returns "" when they are met, otherwise the reason.
var nav_gate_check = func(self, m, nl) {
    var gt = m.gate;
    var v  = self.speed * kts_to_mps;
    var dh = self.alt_ft - nl.path_alt_ft;
    if (math.abs(nl.xt) > gt.xt_m) return sprintf("gate: cross-track %+.0f m (limit %.0f)", nl.xt, gt.xt_m);
    if (math.abs(dh) > gt.dh_ft) return sprintf("gate: height %+.0f ft (limit %.0f)", dh, gt.dh_ft);
    if (v < gt.v_min or v > gt.v_max) return sprintf("gate: speed %.0f m/s (allowed %.0f to %.0f)", v, gt.v_min, gt.v_max);
    var dp = wrap180(self.hdg - nl.psi_deg);
    if (math.abs(dp) > gt.hdg_deg) return sprintf("gate: heading %+.1f deg off (limit %.1f)", dp, gt.hdg_deg);
#CLAUDE-    var ga = (self.gamma_deg or 0.0) + m.glide - math.atan2(m.ref_vs * 0.3048, math.max(v, 1.0)) * R2D;     #CLAUDE~ 0.7.3.4: the path angle expected over the ground includes the climb of the reference
    #CLAUDE~ 0.11.1: the glide path is relative to the reference, so the sink rate it needs is the closing speed times its tangent, as in the height
    #CLAUDE+ command of nav_geometry, plus the climb of the reference. The old test took the whole glide angle through the air: on a deck moving at 30 kt the
    #CLAUDE+ Fokker flies the path at 0.9 deg and read as 2.6 deg off it, against a 3.0 deg limit.
    var g_exp = math.atan2(m.ref_vs * 0.3048 - nl.xdot * nav_tan(m.glide), math.max(v, 1.0)) * R2D;
    var ga = (self.gamma_deg or 0.0) - g_exp;
    if (math.abs(ga) > gt.gamma_deg) return sprintf("gate: path angle %+.1f deg off the path (limit %.1f)", ga, gt.gamma_deg);
    if (math.abs(self.roll) > gt.roll_deg) return sprintf("gate: roll %.1f deg (limit %.1f)", self.roll, gt.roll_deg);
    return "";
};

var update_lineup_reference = func(self, dt) {   #CLAUDE~ 0.7.4.1: renamed from approach
    var m = self.manoeuvre;
    m.t += dt;
    if (m.phase == "goaround") {
        nav_goaround(self, m, dt);
        return;
    }
    var nl = nav_geometry(self, m, dt);
    if (nl == nil) {
        nav_abort(self, m, nil, dt, "the reference was lost", 0);   #CLAUDE~ 0.7.4.2: 0 = no reposition
        return;
    }
    m.last_geo = nl;
    if (m.phase == "reposition_out" or m.phase == "reposition_turn") {   #CLAUDE+ 0.7.4.2
        nav_reposition(self, m, nl, dt);
        return;
    }
    var v  = self.speed * kts_to_mps;
    var dh = self.alt_ft - nl.path_alt_ft;
    nav_steer(self, nl.psi_deg, nl.alt_cmd_ft, dt);
    hold_speed(self, m.v_lineup);

    if (m.t - m.log_t >= NAV_LOG_DT) {
        m.log_t = m.t;
        print(sprintf("Lineup %s: %.0f m to the gate, cross-track %+.0f m (funnel %.0f), height %+.0f ft (funnel %.0f), %.0f m/s",
                      m.phase, nl.dtg, nl.xt, nl.xt_tol, dh, nl.v_tol_ft, v));
    }
    if (v < 1.1 * v_stall_1g(self)) { nav_abort(self, m, nl, dt, sprintf("too slow (%.0f m/s)", v), 0); return; }   #CLAUDE~ 0.7.4.2: 0 = no reposition
    if (m.t > NAV_TIMEOUT_S)        { nav_abort(self, m, nl, dt, "timeout", 0); return; }   #CLAUDE~ 0.7.4.2: 0 = no reposition
    if (nl.xdot_cmd < 1.0)         { nav_abort(self, m, nl, dt, sprintf("not closing (%.1f m/s even on the commanded heading)", nl.xdot_cmd)); return; }

    # the gate: crossed within half a tick (the same lead as the dive's pull-out start)
    if (nl.dtg - 0.5 * nl.xdot * dt <= 0.0) {
        var why = nav_gate_check(self, m, nl);
        if (why != "") { nav_abort(self, m, nl, dt, why); return; }
        var r = nav_record(self, m, nl, "gate", "");
        print(sprintf("Lineup: at the gate after %.1f s: cross-track %+.1f m, height %+.1f ft, speed %+.1f m/s, heading %+.1f deg%s",
                      m.t, r.xt, r.dh_ft, r.dv, r.dpsi, (m.then != nil) ? ", starting " ~ m.then : ""));
        var pre = self.pre_manoeuvre;
#CLAUDE-        nav_handback(self, nl.psi_deg, nl.path_alt_ft, dt);          # documented hand-back values, whether or not a successor follows
        #CLAUDE~ 0.8.2.1: the documented hand-back values are set whether or not a successor follows, but cruise runs only when there is none or it
        #CLAUDE+ does not start. A cruise tick before the successor flew the old speed target, 180 kt at full throttle, and the old height law: 0.90 g.
        if (m.then == nil) nav_handback(self, nl.psi_deg, nl.path_alt_ft, dt);
        else { self.tgt_heading = nl.psi_deg;  self.tgt_altitude_ft = nl.path_alt_ft;  self.manoeuvre = nil; }
        if (m.then != nil) {
            var ok = start_manoeuvre(modelName, self, m.then, m.then_opts);
            if (ok == nil) {
                print("Lineup: the successor " ~ m.then ~ " did not start (refused, or cruise can already do it); flying on in cruise");   #CLAUDE~ 0.7.3.1: wording (start_climb returns nil when cruise handles the climb)
                cruise(self, dt);                                        #CLAUDE+ 0.8.2.1
                self.last_lineup.then_started = 0;
            } else {
                self.last_lineup.then_started = 1;
            }
            if (pre != nil) self.pre_manoeuvre = pre;                   # the throttle mode from before the line-up, not the line-up's
        }
        return;
    }

    var xo = math.abs(nl.xt) > nl.xt_tol or math.abs(dh) > nl.v_tol_ft;
    if (m.phase == "intercept") {
        var inside = math.abs(nl.xt) < 0.8 * nl.xt_tol and math.abs(dh) < 0.8 * nl.v_tol_ft and math.abs(wrap180(self.hdg - nl.psi_deg)) < 10.0;
        if (inside) {
            m.phase = "track";  m.out_t = 0.0;
            print(sprintf("Lineup established (phase 2): %.0f m to the gate, cross-track %+.0f m, height %+.0f ft", nl.dtg, nl.xt, dh));
        } else if (nl.dtg < nl.xdot_cmd * NAV_SETTLE_S) {
            nav_abort(self, m, nl, dt, sprintf("not established %.0f m from the gate (cross-track %+.0f m, height %+.0f ft)", nl.dtg, nl.xt, dh));
        }
        return;
    }
    if (xo) m.out_t += dt; else m.out_t = 0.0;
    var gross = math.abs(nl.xt) > NAV_GROSS * nl.xt_tol or math.abs(dh) > NAV_GROSS * nl.v_tol_ft;
    if (gross or m.out_t > NAV_OUT_S) {                 #CLAUDE~ 0.7.3.4: re-intercept when the gate can still be reached, abort when it cannot
        var ck = nav_check(self, m, nl);
        if (ck.ok and ck.t_req < NAV_REINT_MARGIN * ck.t_avail and m.reint < NAV_MAX_REINT) {
            m.reint += 1;  m.phase = "intercept";  m.out_t = 0.0;
            print(sprintf("Lineup left the funnel (cross-track %+.0f m of %.0f, height %+.0f ft of %.0f): intercepting again, %d of %d, needs %.0f s, %.0f s to the gate",
                          nl.xt, nl.xt_tol, dh, nl.v_tol_ft, m.reint, NAV_MAX_REINT, ck.t_req, ck.t_avail));
            return;
        }
        nav_abort(self, m, nl, dt, sprintf("%s (cross-track %+.0f m of %.0f, height %+.0f ft of %.0f), %s",
                  gross ? "far outside the funnel" : "left the funnel", nl.xt, nl.xt_tol, dh, nl.v_tol_ft,
                  ck.ok ? "intercepted again too often or too little time in hand" : "cannot recover: " ~ ck.why));
    }
};

########################## landing (0.8.2) ###########################
#CLAUDE+ A landing is a line-up followed by the land manoeuvre. Both work from a reference where the glide path meets the runway, land_flare_shift_m
#CLAUDE+ short of the aim point RUNWAY_AIM_M beyond the landing threshold, with course_rel = 1 and course_deg 0: the course is the heading of the reference. A runway is a fixed reference on the runway
#CLAUDE+ heading; a carrier will be a moving reference, the aim point on its deck, with no change here beyond the reference and the deck height.
#CLAUDE+ start_landing(self, opts): picks the runway, runway_best_for_landing unless opts.runway names one, checks its length, and starts a line-up
#CLAUDE+   on the glide path RUNWAY_GLIDE_DEG with the gate RUNWAY_GATE_AGL_FT above the runway, at the approach speed with landing flap commanded;
#CLAUDE+   the flaps come down once the speed is below the flap limit speed. At the gate the line-up starts land.
#CLAUDE+ start_land(self, opts): the land manoeuvre. It can also be started on its own from near the glide path. Phases:
#CLAUDE+   final    track the centreline and the glide path to the aim point at the approach speed. Above LAND_COMMIT_AGL_FT, a cross-track, height or
#CLAUDE+            speed error outside the final funnel for NAV_OUT_S is an unstable approach: go-around.
#CLAUDE+   flare    0.8.2.1: sink rates are relative to the sloping runway, and the commanded sink rate is sqrt((h / LAND_FLARE_TAU_S)^2 + LAND_TD_SINK_MPS^2),
#CLAUDE+            which starts at tau x sqrt(sink^2 - td^2). As first written in 0.8.2:
#CLAUDE+            starts when the height of the wheels is LAND_FLARE_TAU_S times the sink rate: the throttle closes in step with the height, idle at
#CLAUDE+            the touchdown, so the speed does not bleed away towards the stall, and the sink rate is commanded to
#CLAUDE+            height / LAND_FLARE_TAU_S, an exponential flare, down to LAND_TD_SINK_MPS, held to the touchdown. Bank is limited to LAND_FLARE_BANK_DEG.
#CLAUDE+            A float that leaves less than LAND_STOP_FACTOR times the braked stop distance of runway ahead: go-around.
#CLAUDE+            0.8.2.7: the runway ahead is counted from the predicted touchdown, land_float_m beyond the present position.
#CLAUDE+   rollout  from the touchdown, idle, pitch 0, wheel brakes after LAND_BRAKE_DELAY_S, to a stop. The aircraft is then held on the runway, brakes
#CLAUDE+            on, flaps up, with state.runway set, so fSim.takeoff({ place: 0 }) can follow. There is no steering on the ground: the roll-out keeps the
#CLAUDE+            track it touched down on.
#CLAUDE+   goaround full throttle, go-around flap FLAPS_TAKEOFF, the take-off climb-out on the runway heading to LAND_GA_AGL_FT above the runway, then
#CLAUDE+            the clean-up as in the take-off, and the hand-back to start_climb with the speed hold on. The landing is not retried.
#CLAUDE+ The result is left in state.last_landing { outcome: stopped, goaround or refused, why, rwy, td_m from the threshold, aim_err_m, td_xt_m, td_sink,
#CLAUDE+   td_speed, hard, roll_m, t_roll, stop_m from the threshold, left_m of runway ahead at the stop, overrun, t }.
#CLAUDE+ opts of start_landing: icao, default the airport nearest the aircraft; runway; aim_m; glide_deg; gate_agl_ft; speed_mps or speed_kt, the
#CLAUDE+   approach speed, default Vref; flaps, default FLAPS_LANDING; on_abort for the line-up, default goaround; speed_after_kt, the speed hold after
#CLAUDE+   a go-around, default cruise_speed_mps or 0.6 x max speed; force; preview. start_land takes rec, the runway record, or icao and runway, and
#CLAUDE+   aim_m, glide_deg, speed_mps, flaps, speed_after_kt, force, preview; 0.8.2.6: timeout_s, default LAND_TIMEOUT_S.
#CLAUDE+ Heights are of the model origin, so the reference height is the ground at the aim point plus perf model_ground_offset_ft.
#CLAUDE+ Console: fSim.landing({ icao: "LFML", runway: "31R" }); test code fSim.test_landing(opts) places the aircraft on the approach first.
var LAND_FLARE_TAU_S    = 3.0;     # s    flare time constant: commanded sink rate = height of the wheels / this
var LAND_FLARE_MAX_FT   = 60.0;    # ft   the flare starts no higher than this above the runway
var LAND_TD_SINK_MPS    = 1.0;     # m/s  sink rate the flare ends on and holds to the touchdown
var LAND_K_GAMMA        = 1.5;     # 1/s  flare: path-angle error -> rate of change of the path angle
var LAND_FLARE_BANK_DEG = 5.0;
var LAND_DECRAB_BANK_DEG = 10.0;   #CLAUDE+ 0.27.1: deg  largest bank in the flare while the nose is yawed onto the runway: the upwind wing down     # deg  largest bank in the flare
var LAND_FUNNEL_XT_M    = 10.0;    # m    final: cross-track error allowed at the end of the glide path
var LAND_FUNNEL_DEG     = 1.0;     # deg  final: the cross-track allowance widens at this half-angle back towards the gate, 61 m at 2.9 km
var LAND_FUNNEL_DH_FT   = 20.0;    # ft   final: height error allowed at the end of the glide path
var LAND_FUNNEL_V_DEG   = 0.5;     # deg  final: the height allowance widens at this angle back towards the gate, 103 ft at 2.9 km
var LAND_V_LO_FRAC      = 0.93;    #      final: speed at least this fraction of the approach speed
var LAND_V_HI_FRAC      = 1.15;    #      final: and at most this fraction
var LAND_COMMIT_AGL_FT  = 100.0;   # ft   below this the final checks stop and the landing is committed, except for a float
var LAND_STOP_FACTOR    = 1.3;     #      float: go around if the runway ahead is less than this times the braked stop distance
var LAND_BRAKE_DELAY_S  = 1.0;     # s    wheel brakes this long after the touchdown
var LAND_GA_AGL_FT      = 1500.0;  # ft   go-around: climb to this height above the runway
var LAND_TIMEOUT_S      = 300.0;   # s    the land manoeuvre goes around if it is not on the ground by then
var LAND_LOG_DT         = 5.0;     # s    spacing of the final-approach log lines

# The aim point as a reference spec { lat, lon, alt_ft, hdg, spd_kt } for make_reference: aim_along m from the runway end, on its heading,
# at the ground height there plus the model offset.
var land_aim_spec = func(self, rec, aim_along) {
    var h  = rec.heading * D2R;
    var ll = lat_lon_at(rec.lat, rec.lon, aim_along * math.sin(h), aim_along * math.cos(h));
    return { lat: ll.lat, lon: ll.lon, alt_ft: runway_ground_ft(rec, aim_along) + (self.perf["model_ground_offset_ft"] or 0.0),
             hdg: rec.heading, spd_kt: 0.0 };
};

#CLAUDE+ How far beyond the point where the glide path meets the ground the flare carries the aircraft, m. The glide path is aimed this far short
#CLAUDE+ of the aim point.
#CLAUDE~ 0.8.2.1: for the smooth flare law and a sloping runway. Was v x tau x ln(s0 / td) for the exponential flare on a level runway.
#CLAUDE+ s0 = v x (tan(glide) + slope) is the sink rate relative to the ground on the glide path, td = LAND_TD_SINK_MPS, tau = LAND_FLARE_TAU_S. The flare
#CLAUDE+ commands a sink rate s = sqrt((h / tau)^2 + td^2) relative to the ground, so it starts at h_f = tau x r, r = sqrt(s0^2 - td^2), and flies
#CLAUDE+ integral of v / s dh = v x tau x asinh(r / td) = v x tau x ln((r + s0) / td); the glide path would have flown h_f / (s0 / v) = v x tau x r / s0.
#CLAUDE+ Shift = v x tau x (ln((r + s0) / td) - r / s0). About 87 m for the Spitfire at 46.5 m/s on a level runway, 31 m on LFML 31R which falls 2 percent;
#CLAUDE+ a point-mass model of the flare, flare.py, touches down within 5 m of these.
var land_flare_shift_m = func(v, glide_deg, slope = 0.0) {
    var s0 = v * (nav_tan(glide_deg) + slope);
    if (s0 <= LAND_TD_SINK_MPS) return 0.0;
    var r = math.sqrt(s0 * s0 - LAND_TD_SINK_MPS * LAND_TD_SINK_MPS);
    return v * LAND_FLARE_TAU_S * (math.ln((r + s0) / LAND_TD_SINK_MPS) - r / s0);
};

#CLAUDE+ 0.8.2.1: rise of the runway per metre along its heading, negative downhill, from the ground heights at its two ends.
#CLAUDE+ 0.27.4: with along_m, the local slope of the height profile there.
var runway_slope = func(rec, along_m = nil) {   #CLAUDE~ 0.27.4: along_m
    if (along_m != nil and rec["prof"] != nil and size(rec.prof) >= 2) {   #CLAUDE+ 0.27.4
        var p = runway_profile_at(rec, along_m);
        return (rec.prof[p.i + 1] - rec.prof[p.i]) / (rec.prof_step * 3.28084);
    }
    return ((rec["elev_far_ft"] or rec.elev_ft) - rec.elev_ft) / (math.max(rec.length_m, 1.0) * 3.28084);
};

#CLAUDE+ 0.8.2.7: distance the flare still flies from height h m above the runway at v m/s, m. The flare commands a sink rate s = sqrt((h / tau)^2 + td^2)
#CLAUDE+ relative to the ground, so the distance to the touchdown is the integral of v / s dh from 0 to h = v x tau x asinh(h / (tau x td)).
#CLAUDE+ From 19 ft at 46.5 m/s this is 198 m; the Spitfire flew 194 m in the abort tests.
var land_float_m = func(v, h) {
    var x = math.max(h, 0.0) / (LAND_FLARE_TAU_S * LAND_TD_SINK_MPS);
    return v * LAND_FLARE_TAU_S * math.ln(x + math.sqrt(x * x + 1.0));
};

#CLAUDE+ 0.8.2.7: braked stop distance from v m/s, m: v^2 / (2 g mu_brake). The float check and the aim point check need LAND_STOP_FACTOR times this.
var land_stop_m = func(v) { return v * v / (2.0 * g * GROUND_MU_BRAKE); };

# The final funnel at the present distance to the end of the glide path: { xt_m, dh_ft }.
var land_funnel = func(nl) {
    var d = math.max(nl.dtg, 0.0);
    var tfe = turb_funnel_extra(fS.state);   #CLAUDE+ 0.13.1: wider in turbulence
    return { xt_m: LAND_FUNNEL_XT_M + d * nav_tan(LAND_FUNNEL_DEG) + tfe.xt_m, dh_ft: LAND_FUNNEL_DH_FT + d * nav_tan(LAND_FUNNEL_V_DEG) * 3.28084 + tfe.dh_ft };   #CLAUDE~ 0.13.1: + tfe
};

#CLAUDE+ 0.11.1: the speed check of landing phase 0. Returns "" or the reason. An approach started faster than LAND_MAX_ENTRY_VREF x Vref cannot slow
#CLAUDE+ to the gate speed in the line-up distance: a clean Spitfire on a 3 deg path at idle loses only about 0.35 m/s per second, and the gear and flaps
#CLAUDE+ cannot help until it is below their limit speeds.
var land_entry_speed_check = func(self, vref) {
    var v = self.speed * kts_to_mps;
    var vmax = LAND_MAX_ENTRY_VREF * vref;
    if (v <= vmax + 0.05) return "";   # 0.05 m/s: a test placed at exactly the limit is not refused by rounding
    return sprintf("speed %.1f m/s, above the maximum approach speed %.1f x Vref = %.1f m/s; slow down first", v, LAND_MAX_ENTRY_VREF, vmax);
};

var start_landing = func(self, opts = nil) {
    opts = opts or {};
    if (opts["carrier"] != nil) return start_landing_carrier(self, opts);   #CLAUDE+ 0.9.0
    var apt = airport_of(self, opts["icao"]);
    if (apt == nil) return nil;
    var rec = nil;
    if (opts["runway"] != nil) {
        rec = runway_by_id(apt, opts["runway"]);
        if (rec == nil) return nil;
    } else {
        var b = runway_best_for_landing(self, apt);
        if (b.rwy == nil) {
            print("Landing refused: no runway at " ~ apt.id ~ " is long enough");
            self.last_landing = { outcome: "refused", why: "no runway long enough at " ~ apt.id };
            return nil;
        }
        rec = b.rwy;
    }
    var f     = (opts["flaps"] != nil) ? opts["flaps"] : FLAPS_LANDING;
    var sp    = flight_speeds(self, rec.elev_ft);
    var v_app = opts["speed_mps"];
    if (v_app == nil and opts["speed_kt"] != nil) v_app = opts["speed_kt"] * kts_to_mps;
    if (v_app == nil) v_app = (f == FLAPS_LANDING) ? sp.vref : VREF_FACTOR * v_stall_flaps(self, f, rec.elev_ft);
    var aim    = (opts["aim_m"] != nil) ? opts["aim_m"] : RUNWAY_AIM_M;
    var glide  = opts["glide_deg"] or RUNWAY_GLIDE_DEG;
    var gate_h = opts["gate_agl_ft"] or RUNWAY_GATE_AGL_FT;
    var gate_m = gate_h * 0.3048 / nav_tan(glide);
    var need   = landing_distance_m(self, rec.elev_ft);
    var ok     = (rec.avail_m >= need);
    #CLAUDE+ 0.8.2.7: the runway beyond the aim point must hold LAND_STOP_FACTOR times the stop distance at the approach speed. The check above is of the
    #CLAUDE+ whole runway; with the aim point 2500 m beyond the threshold of LFML 31R it passed, and the landing stopped with 61 m left.
    var beyond   = rec.length_m - (rec.displaced_m + aim);
    var need_aim = LAND_STOP_FACTOR * land_stop_m(v_app);
    var why0 = !ok ? "runway too short" : ((beyond < need_aim) ? sprintf("%.0f m of runway beyond the aim point, %.0f m needed to stop", beyond, need_aim) : "");
    var why_v = land_entry_speed_check(self, sp.vref);   #CLAUDE+ 0.11.1
    if (why0 == "") why0 = why_v;
    print(sprintf("Landing phase 0: %s %s heading %.0f, %.0f m available, %.0f m needed; flaps %.2f, approach %.1f m/s (Vref %.1f); aim %.0f m beyond the threshold, glide path aimed %.0f m short of it for the flare; gate %.0f m before that at %.0f ft above the runway; %s",
                  rec.icao, rec.id, rec.heading, rec.avail_m, need, f, v_app, sp.vref, aim, land_flare_shift_m(v_app, glide, runway_slope(rec, rec.displaced_m + aim)), gate_m, gate_h,
                  (why0 == "") ? "OK" : (opts["force"] ? "FORCED: " : "REFUSED: ") ~ why0));   #CLAUDE~ 0.8.2.1: slope; 0.8.2.7: why0 and FORCED
    if (!runway_terrain_known(rec))
        print("Landing: the runway heights are the airport elevation until the scenery loads; the land manoeuvre picks up the terrain when it can");
#CLAUDE-    if (!ok and !opts["force"]) {
#CLAUDE-        self.last_landing = { outcome: "refused", why: sprintf("runway %s %s: %.0f m available, %.0f m needed", rec.icao, rec.id, rec.avail_m, need) };
#CLAUDE-        return nil;
#CLAUDE-    }
    if (why0 != "" and !opts["force"]) {   #CLAUDE~ 0.8.2.7: also the aim point check
        self.last_landing = { outcome: "refused",
                           why: !ok ? sprintf("runway %s %s: %.0f m available, %.0f m needed", rec.icao, rec.id, rec.avail_m, need) : ((why0 == why_v) ? why0 : "aim point: " ~ why0) };   #CLAUDE~ 0.11.1: the speed reason as it is
        return nil;
    }
    var shift  = land_flare_shift_m(v_app, glide, runway_slope(rec, rec.displaced_m + aim));   #CLAUDE~ 0.8.2.1: slope; 0.27.4: at the aim point
    var lo = { ref: land_aim_spec(self, rec, rec.displaced_m + aim - shift), course_rel: 1, course_deg: 0.0, glide_deg: glide, gate_m: gate_m,
               speed_mps: v_app, flaps: f, on_abort: opts["on_abort"] or "goaround",
               then: "land", then_opts: { rec: rec, aim_m: aim, glide_deg: glide, speed_mps: v_app, flaps: f, speed_after_kt: opts["speed_after_kt"] },
               force: opts["force"], preview: opts["preview"] };
    foreach (var k; ["ga_margin_ft", "gate_xt_m", "gate_dh_tol_ft", "gate_hdg_deg", "monitor_rows"])
        if (opts[k] != nil) lo[k] = opts[k];
    self.last_landing = nil;
    return start_lineup(self, lo);
};

#CLAUDE+ 0.12.0: the land manoeuvre's time limit: LAND_TIMEOUT_S, or twice the time to the glide path's end at the approach speed less the
#CLAUDE+ headwind at 500 ft, if longer. A 40 kt aircraft into a 15 kt wind takes over 300 s from the gate.
var land_timeout_s = func(self, rec, v_app, glide_along) {
    var w  = wind_at_height(500.0, (rec["elev_ft"] or 0.0) + 500.0);   #CLAUDE~ 0.12.4: with the altitude, for FlightGear's aloft layers
    var hc = rec.heading * D2R;
    var close = math.max(v_app + w.e * math.sin(hc) + w.n * math.cos(hc), 1.0);
    var dist  = math.max(glide_along - runway_along(self, rec), 0.0);
    return math.max(LAND_TIMEOUT_S, 2.0 * dist / close);
};

var start_land = func(self, opts = nil) {
    opts = opts or {};
    var rec = opts["rec"];
    if (rec == nil) {
        var apt = airport_of(self, opts["icao"]);
        if (apt == nil) return nil;
        rec = (opts["runway"] != nil) ? runway_by_id(apt, opts["runway"]) : runway_best_aligned(apt, self.hdg);
        if (rec == nil) return nil;
    }
    var f     = (opts["flaps"] != nil) ? opts["flaps"] : FLAPS_LANDING;
    var sp    = flight_speeds(self, rec.elev_ft);
    var aim   = (opts["aim_m"] != nil) ? opts["aim_m"] : RUNWAY_AIM_M;
    var aim_along = rec.displaced_m + aim;
    var v_app = opts["speed_mps"] or sp.vref;
    var glide = opts["glide_deg"] or RUNWAY_GLIDE_DEG;
    var glide_along = aim_along - land_flare_shift_m(v_app, glide, runway_slope(rec, aim_along));   #CLAUDE~ 0.27.4: at the aim point   # where the glide path meets the ground   #CLAUDE~ 0.8.2.1: slope
    #CLAUDE+ 0.9.0: no flare on a carrier deck by default: the glide path is flown into the deck at the aim point
    var flare = (opts["flare"] != nil) ? opts["flare"] : (rec["deck"] ? 0 : 1);
    if (rec["deck"] and opts["aim_m"] == nil) { aim = rec.cs.aim_along_m;  aim_along = aim; }
    if (!flare) glide_along = aim_along;
    var spd_after = opts["speed_after_kt"] or ((self.perf["cruise_speed_mps"] or 0.6 * self.perf.max_speed_mps) / kts_to_mps);
    var m = {
        name: "land", phase: "final", t: 0.0, t_all: 0.0, rec: rec, f: f, aim_m: aim, aim_along: aim_along,
        v_app: v_app, vref: sp.vref, glide_along: glide_along,
        # the line, in the form nav_geometry reads: it ends where the glide path meets the ground, gate_m 0
#CLAUDE-        ref: make_reference(land_aim_spec(self, rec, glide_along)), course_rel: 1, course_deg: 0.0,
        ref: rec["deck"] ? carrier_ref(self, rec, glide_along) : make_reference(land_aim_spec(self, rec, glide_along)),   #CLAUDE~ 0.9.0: a deck point moves
        course_rel: 1, course_deg: rec["deck"] ? -rec.cs.angle_deg : 0.0,   #CLAUDE~ 0.9.0: the angled deck is to port of the ship heading
        flare: flare, wire_i: -1, wire_along: 0.0, engaged: 0,   #CLAUDE+ 0.9.0
        glide: glide, gate_m: 0.0, gate_alt_ft: nil, gate_dh_ft: 0.0,
        gate: { xt_m: LAND_FUNNEL_XT_M, dh_ft: LAND_FUNNEL_DH_FT }, ref_hdg_f: nil, ref_alt_prev: nil, ref_vs: 0.0, last_geo: nil,
        out_t: 0.0, log_t: -99.0, td: nil, td_along: 0.0, overrun: 0, thr_flare: 0.0, h_flare: 1.0,
        ga_alt_ft: rec.elev_ft + LAND_GA_AGL_FT, ga_stage: "", ga_why: "", spd_after: spd_after,
#CLAUDE-        timeout_s: opts["timeout_s"] or LAND_TIMEOUT_S,   #CLAUDE+ 0.8.2.6: opts.timeout_s, for the abort tests
        timeout_s: opts["timeout_s"] or land_timeout_s(self, rec, v_app, glide_along),   #CLAUDE~ 0.12.0: longer in a headwind. Before: #CLAUDE+ 0.8.2.6: opts.timeout_s, for the abort tests
        update: update_land
    };
    var nl = nav_geometry(self, m);
    if (nl == nil) { print("Land refused: the aim point reference is not valid");  return nil; }
    var fu  = land_funnel(nl);
    var dh  = self.alt_ft - nl.path_alt_ft;
#CLAUDE-    var dps = wrap180(self.hdg - nl.course);
    var dps = wrap180(self.hdg - nl.psi_deg);   #CLAUDE~ 0.12.0: against the commanded heading, which includes the crab for the wind
    var why = "";
    if (nl.dtg <= 0.0)                       why = sprintf("%.0f m past the aim point", -nl.dtg);
    else if (math.abs(nl.xt) > 2.0 * fu.xt_m) why = sprintf("cross-track %+.0f m, more than twice the final funnel %.0f m", nl.xt, fu.xt_m);
    else if (math.abs(dh) > 2.0 * fu.dh_ft)   why = sprintf("height %+.0f ft from the glide path, more than twice the final funnel %.0f ft", dh, fu.dh_ft);
#CLAUDE-    else if (math.abs(dps) > 30.0)            why = sprintf("heading %+.0f deg from the runway heading", dps);
    else if (math.abs(dps) > 30.0)            why = sprintf("heading %+.0f deg from the heading that holds the runway track", dps);   #CLAUDE~ 0.12.0
    print(sprintf("Land phase 0: %s %s, %.0f m to where the glide path meets the runway, cross-track %+.0f m, height %+.0f ft from the glide path, approach %.1f m/s; %s",
                  rec.icao, rec.id, nl.dtg, nl.xt, dh, m.v_app, (why == "") ? "OK" : (opts["force"] ? "FORCED: " ~ why : "REFUSED: " ~ why ~ "; use landing for a full approach")));   #CLAUDE~ 0.8.2.7: FORCED
    if (why != "" and !opts["force"]) {
        self.last_landing = { outcome: "refused", why: why };
        return nil;
    }
    if (opts["preview"]) return nil;
    self.flaps_cmd = f;
    self.gear_cmd = 1.0;   #CLAUDE+ 0.11.0
    self.runway = rec;
    self.ground_ft = runway_ground_ft(rec, runway_along(self, rec));
    self.brake_cmd = 0;
    self.arrest_mps2 = 0.0;   #CLAUDE+ 0.9.0
    self.last_landing = nil;
    self.manoeuvre = m;
    return m;
};

var land_record = func(self, m, outcome, why, along = nil) {
    var rec = m.rec;  var td = m.td;
    var r = { outcome: outcome, why: why, rwy: rec.icao ~ " " ~ rec.id, t: m.t_all, overrun: m.overrun,
              td_m: 0.0, aim_err_m: 0.0, td_xt_m: 0.0, td_sink: 0.0, td_speed: 0.0, hard: 0, roll_m: 0.0, t_roll: 0.0, stop_m: 0.0, left_m: 0.0 };
    if (td != nil) {
        r.td_m = td.thr_m;  r.aim_err_m = td.aim_err_m;  r.td_xt_m = td.xt;  r.td_sink = td.sink;  r.td_speed = td.speed;  r.hard = td.hard;
    }
    if (along != nil and td != nil) {
        r.roll_m = along - m.td_along;  r.t_roll = m.t;  r.stop_m = along - rec.displaced_m;  r.left_m = rec.length_m - along;
    }
    if (rec["deck"]) r.wire = m.wire_i + 1;   #CLAUDE+ 0.9.0: the wire caught, 1 to 4, 0 for none
    self.last_landing = r;
    return r;
};

# Roll towards heading hdg with the heading law, the user target untouched, bank limited to lim deg.
var land_lateral = func(self, hdg, dt, lim) {
    var h0 = self.tgt_heading;
    self.tgt_heading = hdg;
    update_roll_target(self, dt);
    self.tgt_heading = h0;
    self.tgt_roll = math.clamp(self.tgt_roll, -lim, lim);
};

var land_start_goaround = func(self, m, why) {
    m.phase = "goaround";  m.ga_stage = "climb";  m.ga_why = why;  m.t = 0.0;
    self.yaw_off_tgt = 0.0;                                          #CLAUDE+ 0.27.1: back into the crab
    if ((self.flaps_cmd or 0.0) > FLAPS_TAKEOFF) self.flaps_cmd = FLAPS_TAKEOFF;
    self.wheel_brake = 0.0;
    self.gamma_cmd_f = (self.gamma_deg or 0.0) * D2R;  self.gamma_cmd_t = self.time or 0.0;   # the climb law starts from the path flown
    print(sprintf("Land GO-AROUND: %s; full power, climb to %.0f ft on the runway heading %.0f", why, m.ga_alt_ft, m.rec.heading));
};

var land_goaround = func(self, m, dt, v, agl_ft) {
    var rec = m.rec;
    self.throttle = 1.0;
    var vs0 = v_stall_flaps(self, 0.0);
    if (m.ga_stage == "climb") {
        climb_out_steer(self, rec.heading, m.ga_alt_ft, dt, math.max(V2_FACTOR * v_stall_flaps(self, FLAPS_TAKEOFF), m.v_app));
        if (agl_ft >= TAKEOFF_ACCEL_AGL_FT or v >= TAKEOFF_VFE_FRAC * flap_max_speed(self)) {
            m.ga_stage = "clean";
            self.gear_cmd = 0.0;   #CLAUDE+ 0.11.0: gear up with the flaps
            print(sprintf("Land go-around: %.0f ft above the runway at %.1f m/s; raising the flaps", agl_ft, v));
        }
        return;
    }
    climb_out_steer(self, rec.heading, m.ga_alt_ft, dt, TAKEOFF_CLEAN_VS * vs0);
    if (v >= FLAP_RETRACT_VS * vs0) self.flaps_cmd = 0.0;
    if ((self.flaps < 0.01 and v >= FLAP_RETRACT_VS * vs0 and agl_ft >= TAKEOFF_ACCEL_AGL_FT) or m.t > LAND_TIMEOUT_S) {
        land_record(self, m, "goaround", m.ga_why);
        print(sprintf("Land go-around complete at %.0f ft, clean, %.0f m/s: climbing to %.0f ft, heading %.0f, %.0f kt",
                      self.alt_ft, v, m.ga_alt_ft, rec.heading, m.spd_after));
        airborne_handback(self, rec.heading, m.ga_alt_ft, m.spd_after, "max_rate", dt);
    }
};

var land_touchdown = func(self, m, nl, along) {
    var td = self.touchdown;
    m.td = { thr_m: along - m.rec.displaced_m, aim_err_m: along - m.aim_along, xt: (nl != nil) ? nl.xt : 0.0,
             sink: (td == nil) ? 0.0 : td.sink_mps, speed: (td == nil) ? self.speed * kts_to_mps : td.speed_mps, hard: (td != nil and td.hard) ? 1 : 0 };
    m.td_along = along;
    m.phase = "rollout";  m.t = 0.0;
    print(sprintf("Land: touchdown %.0f m beyond the threshold, %+.0f m from the aim point, cross-track %+.1f m, %.1f m/s, sinking %.2f m/s%s; braking",
                  m.td.thr_m, m.td.aim_err_m, m.td.xt, m.td.speed, m.td.sink, m.td.hard ? ", HARD" : ""));
    if (m.rec["deck"]) carrier_touchdown(self, m, along);   #CLAUDE+ 0.9.0: hook, wire or bolter
};

var land_rollout = func(self, m, v, along) {
    var rec = m.rec;
    if (rec["deck"] and !carrier_rollout(self, m, v, along)) return;   #CLAUDE+ 0.9.0: full power until a wire engages
#CLAUDE-    self.throttle = 0.0;  self.tgt_pitch = self["deck_pitch"] or 0.0;  self.tgt_roll = self["deck_roll"] or 0.0;   #CLAUDE~ 0.14.1: the deck's attitude, 0 on land
    self.throttle = 0.0;  self.tgt_pitch = (self["deck_pitch"] or 0.0) + ground_pitch_now(self);  self.tgt_roll = self["deck_roll"] or 0.0;   #CLAUDE~ 0.28.2: plus a taildragger's ground attitude
    self.wheel_brake = (m.t >= LAND_BRAKE_DELAY_S) ? 1.0 : 0.0;
    if (!m.overrun and along > rec.length_m) {
        m.overrun = 1;
        print(sprintf("Land: OVERRUN, past the end of %s %s at %.1f m/s", rec.icao, rec.id, v));
    }
    if (self.on_ground and v < GROUND_STOP_MPS) {
        var r = land_record(self, m, "stopped", "", along);
        print(sprintf("Land: stopped after a roll of %.0f m in %.1f s, %.0f m beyond the threshold, %.0f m of runway left%s",
                      r.roll_m, r.t_roll, r.stop_m, r.left_m, m.overrun ? ", OVERRUN" : ""));
        self.flaps_cmd = 0.0;  self.wheel_brake = 1.0;  self.throttle = 0.0;
        self.arrest_mps2 = 0.0;   #CLAUDE+ 0.9.0
        self.auto_throttle = 0;  self.pre_manoeuvre = nil;          # stays at idle on the runway
        self.tgt_heading = self.hdg;  self.tgt_altitude_ft = self.alt_ft;
        self.runway = rec;
        self.manoeuvre = nil;
    }
};

var update_land = func(self, dt) {
    var m   = self.manoeuvre;
    var rec = m.rec;
    m.t += dt;  m.t_all += dt;
    var v   = self.speed * kts_to_mps;
    var off = self.perf["model_ground_offset_ft"] or 0.0;
    runway_follow_ground(self, rec);
#CLAUDE-    m.ref.alt_ft = runway_ground_ft(rec, m.glide_along) + off;          # follows the terrain heights once the scenery has loaded
    if (!rec["deck"]) m.ref.alt_ft = runway_ground_ft(rec, m.glide_along) + off;          # follows the terrain heights once the scenery has loaded   #CLAUDE~ 0.9.0: a deck point has its own height
    var along  = runway_along(self, rec);
    var agl_ft = self.alt_ft - self.ground_ft - off;
#CLAUDE-    var v_roll = rec["deck"] ? carrier_rel_speed(self) : v;   #CLAUDE+ 0.9.0: on a deck the roll-out is measured against the deck
    #CLAUDE~ 0.12.0: on land too the roll-out is measured over the ground, since v is now the airspeed and stays at the wind speed when stopped
    var v_roll = (rec["deck"] or self.on_ground) ? carrier_rel_speed(self) : v;
    if (m.phase == "goaround") { land_goaround(self, m, dt, v, agl_ft);  return; }
#CLAUDE-    if (m.phase == "rollout")  { land_rollout(self, m, v, along);  return; }
    if (m.phase == "rollout")  { land_rollout(self, m, v_roll, along);  return; }   #CLAUDE~ 0.9.0: v_roll

    var nl = nav_geometry(self, m, dt);
    if (nl == nil) { land_start_goaround(self, m, "the aim point reference was lost");  return; }
    m.last_geo = nl;
    if (self.on_ground) {
        land_touchdown(self, m, nl, along);
#CLAUDE-        land_rollout(self, m, v, along);
        if (m.phase == "rollout") land_rollout(self, m, v_roll, along);   #CLAUDE~ 0.9.0: a bolter or a crash ends the roll-out at the touchdown
        return;
    }
#CLAUDE-    if (m.t_all > LAND_TIMEOUT_S) { land_start_goaround(self, m, sprintf("not on the ground after %.0f s", LAND_TIMEOUT_S));  return; }
    if (m.t_all > m.timeout_s) { land_start_goaround(self, m, sprintf("not on the ground after %.0f s", m.timeout_s));  return; }   #CLAUDE~ 0.8.2.6: m.timeout_s

    if (m.phase == "final") {
        self.yaw_off_tgt = 0.0;  self.yaw_rate_dps = nil;              #CLAUDE+ 0.27.1: crabbed on the approach
        nav_steer(self, nl.psi_deg, nl.alt_cmd_ft, dt);
        hold_speed(self, m.v_app);
        var fu = land_funnel(nl);
        var dh = self.alt_ft - nl.path_alt_ft;
        if (m.t - m.log_t >= LAND_LOG_DT) {
            m.log_t = m.t;
            print(sprintf("Land final: %.0f m to the glide path end, %.0f ft above the runway, cross-track %+.1f m (funnel %.0f), height %+.0f ft (funnel %.0f), %.1f m/s, flaps %.2f",
                          nl.dtg, agl_ft, nl.xt, fu.xt_m, dh, fu.dh_ft, v, self.flaps));
        }
        if (agl_ft > LAND_COMMIT_AGL_FT) {
            var why = "";
            if (math.abs(nl.xt) > fu.xt_m)   why = sprintf("cross-track %+.0f m (funnel %.0f)", nl.xt, fu.xt_m);
            else if (math.abs(dh) > fu.dh_ft) why = sprintf("height %+.0f ft from the glide path (funnel %.0f)", dh, fu.dh_ft);
            else if (v < LAND_V_LO_FRAC * m.v_app or v > LAND_V_HI_FRAC * m.v_app)
                why = sprintf("speed %.1f m/s (allowed %.1f to %.1f)", v, LAND_V_LO_FRAC * m.v_app, LAND_V_HI_FRAC * m.v_app);
            if (why != "") m.out_t += dt; else m.out_t = 0.0;
            if (m.out_t > NAV_OUT_S) { land_start_goaround(self, m, "unstable approach: " ~ why);  return; }
        }
#CLAUDE-        var sink = -self.v_up;
#CLAUDE-        if (agl_ft <= LAND_FLARE_MAX_FT and agl_ft * 0.3048 <= LAND_FLARE_TAU_S * math.max(sink, LAND_TD_SINK_MPS)) {
        #CLAUDE~ 0.8.2.1: the sink rate relative to the sloping runway, and the start height of the smooth flare law, tau x sqrt(sink^2 - td^2), not below 1 m
        var v_hf = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
        var sink = v_hf * runway_slope(rec, runway_along(self, rec)) - self.v_up;   #CLAUDE~ 0.27.4: the local slope
        var h_f  = LAND_FLARE_TAU_S * math.sqrt(math.max(sink * sink - LAND_TD_SINK_MPS * LAND_TD_SINK_MPS, 0.0));
#CLAUDE-        if (agl_ft <= LAND_FLARE_MAX_FT and agl_ft * 0.3048 <= math.max(h_f, 1.0)) {
        if (m.flare and agl_ft <= LAND_FLARE_MAX_FT and agl_ft * 0.3048 <= math.max(h_f, 1.0)) {   #CLAUDE~ 0.9.0: m.flare 0 flies the glide path to the touchdown
            m.phase = "flare";  m.t = 0.0;
            m.thr_flare = self.throttle;  m.h_flare = math.max(agl_ft * 0.3048, 0.1);
            print(sprintf("Land: flare at %.0f ft above the runway, sinking %.2f m/s, %.1f m/s, %.0f m beyond the threshold, cross-track %+.1f m",
                          agl_ft, sink, v, along - rec.displaced_m, nl.xt));
        }
        return;
    }

    if (m.phase == "flare") {
        var h    = math.max(agl_ft * 0.3048, 0.0);
        self.throttle = m.thr_flare * math.clamp(h / m.h_flare, 0.0, 1.0);   # closed in step with the height, idle at the touchdown
#CLAUDE-        land_lateral(self, nl.psi_deg, dt, LAND_FLARE_BANK_DEG);
        #CLAUDE~ 0.27.1: the decrab. In the flare the rudder yaws the nose from the crab onto the runway heading, within beta_max_deg, at the yaw rate;
        #CLAUDE+ the side force of the sideslip then pushes the aircraft downwind, and the lateral steering holds the centreline with the upwind wing
        #CLAUDE+ down, allowed up to LAND_DECRAB_BANK_DEG while the nose is yawed. It touches down straight, and the heading no longer swings onto the
        #CLAUDE+ runway at HDG_SLEW_DPS after the wheels are down. Not on a deck, which has no flare
        if (!rec["deck"]) {
            #CLAUDE+ the steady wind's crab, wind_crab_hdg, not the heading of the moment, which follows every gust in turbulence
            self.yaw_off_tgt = wrap180(rec.heading - wind_crab_hdg(self, rec.heading));  self.yaw_rate_dps = nil;
        }
        land_lateral(self, nl.psi_deg, dt, (math.abs(self["yaw_off"] or 0.0) > 1.0) ? LAND_DECRAB_BANK_DEG : LAND_FLARE_BANK_DEG);
        var v_h  = math.max(math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north), 1.0);
#CLAUDE-        var expo = (h / LAND_FLARE_TAU_S > LAND_TD_SINK_MPS);
#CLAUDE-        var s_cmd = expo ? h / LAND_FLARE_TAU_S : LAND_TD_SINK_MPS;
#CLAUDE-        var gcmd = -math.atan2(s_cmd, v_h);
#CLAUDE-        var ff   = expo ? s_cmd / (LAND_FLARE_TAU_S * v_h) : 0.0;         # rate at which the exponential flare flattens the path
        #CLAUDE~ 0.8.2.1: the sink rate is relative to the runway, which falls at v_h x slope, and blends smoothly from h / tau to td: the switch from the
        #CLAUDE+ exponential part to the constant sink dropped the feed-forward in one tick, a 0.98 g kink. On LFML 31R the runway fell 0.9 m/s under the aircraft,
        #CLAUDE+ so a 1 m/s sink through the air closed on it at 0.1 m/s and the flare floated 330 m.
        var s_cmd = math.sqrt(h * h / (LAND_FLARE_TAU_S * LAND_FLARE_TAU_S) + LAND_TD_SINK_MPS * LAND_TD_SINK_MPS);
#CLAUDE-        var gcmd  = math.atan2(v_h * runway_slope(rec) - s_cmd, v_h);
#CLAUDE-        var ff    = h / (LAND_FLARE_TAU_S * LAND_FLARE_TAU_S * v_h);         # rate at which the flare flattens the path
        #CLAUDE~ 0.12.0: the vertical speed wanted is over the ground, v_h, but gamma_deg is the path through the air, so the angle uses the airspeed
        var v_ha  = math.max(air_vh(self), 1.0);
        var gcmd  = math.atan2(v_h * runway_slope(rec, runway_along(self, rec)) - s_cmd, v_ha);   #CLAUDE~ 0.27.4: the local slope
        var ff    = h / (LAND_FLARE_TAU_S * LAND_FLARE_TAU_S * v_ha);        # rate at which the flare flattens the path
        var gdot = math.clamp(ff + LAND_K_GAMMA * (gcmd - (self.gamma_deg or 0.0) * D2R), -0.5, 0.5);
        command_path(self, math.max(v, 1.0), gdot, 0, dt, 0);
#CLAUDE-        var ahead = rec.length_m - along;
#CLAUDE-        var stop  = v * v / (2.0 * g * GROUND_MU_BRAKE);
#CLAUDE-        if (ahead < LAND_STOP_FACTOR * stop)
#CLAUDE-            land_start_goaround(self, m, sprintf("floated: %.0f m of runway ahead, %.0f m needed to stop from %.1f m/s", ahead, LAND_STOP_FACTOR * stop, v));
        #CLAUDE~ 0.8.2.7: the runway left after the touchdown, not the runway ahead now: at the flare start the Spitfire still had 194 m to float, and the old
        #CLAUDE+ check passed by 3 m at the touchdown. The flare float is from the flare law, land_float_m; the stop distance is from the present speed.
        var ahead = rec.length_m - along - land_float_m(v_h, h);
        var stop  = land_stop_m(v);
        if (ahead < LAND_STOP_FACTOR * stop)
            land_start_goaround(self, m, sprintf("floated: %.0f m of runway left after the touchdown, %.0f m needed to stop from %.1f m/s", ahead, LAND_STOP_FACTOR * stop, v));
        return;
    }
};

# Console helper: starts a landing through the dispatcher, so the monitor and the listeners behave as for any manoeuvre.
var landing = func(opts = nil) { return start_manoeuvre(modelName, fS.state, "landing", opts or {}); };

#CLAUDE+ 0.9.0 ########################## carrier landing ###########################
#CLAUDE+ A carrier landing is a runway landing on a runway record that moves. carrier_deck builds the record for the landing area of the angled deck
#CLAUDE+ and carrier_deck_update refreshes it each tick from the ship: its start, at the stern, its heading, the landing course, its height and the
#CLAUDE+ ship's velocity. runway_along, the line-up and the land manoeuvre then work as on a runway. The differences:
#CLAUDE+   aim point   a reference fixed to the ship, carrier_ref, so it moves with the deck; the course is the ship heading minus angle_deg
#CLAUDE+   no flare    the glide path, CARRIER_GLIDE_DEG, is flown into the deck at the aim point; the sink rate at the touchdown is the closing speed
#CLAUDE+               times the tangent of the glide angle, about 2 m/s for a Spitfire with 20 kt of ship speed
#CLAUDE+   touchdown   full power at the touchdown, as on a carrier, in case the hook misses. The hook, CARRIER_HOOK_AFT_M behind the wheels, catches the
#CLAUDE+               first wire it reaches; the wire stops the aircraft relative to the deck in CARRIER_ARREST_M with a constant deceleration, and the
#CLAUDE+               throttle closes when it engages. No wire ahead of the hook is a bolter: the go-around, at full power off the deck.
#CLAUDE+   deck        the ground is the deck inside the landing area, length_m by 2 x half_width_m, and the sea, CARRIER_SEA_FT, outside it. A wheel
#CLAUDE+               contact outside it is a crash; reaching the deck below its height is a ramp strike, reported and then lifted onto the deck.
#CLAUDE+   friction    relative to the deck: state.surface_vE and surface_vN are the ship's velocity while the aircraft is over the deck.
#CLAUDE+ Not yet: deck heave and pitch, a ship that turns during the approach is followed but its deck has no turn rate in the friction,
#CLAUDE+ wind over the deck other than the ship's own speed, deck take-off, retry after a bolter or wave-off.
#CLAUDE+ Console: fSim.landing({ carrier: "clemenceau" }) for the scenario carrier; test code fSim.test_carrier_landing(opts).
var CARRIER_GLIDE_DEG   = 3.5;     # deg  glide path angle relative to the deck
var CARRIER_HOOK_AFT_M  = 4.0;     # m    the hook point is this far behind the main wheels, along the deck
var CARRIER_ARREST_M    = 70.0;    # m    an engaged wire stops the aircraft in this distance relative to the deck
var CARRIER_SEA_FT      = 0.0;     # ft   height of the sea outside the deck
var CARRIER_RAMP_FT     = 1.0;     # ft   reaching the deck more than this below its height is a ramp strike

#CLAUDE+ Deck geometry from the carrier's 3D model. Offsets from the model origin: fwd_m forward along the ship heading, right_m to starboard;
#CLAUDE+ deck_m the flight deck above the origin. angle_deg: the landing course is the ship heading minus this, the angled deck to port.
#CLAUDE+ aim_fwd_m, aim_right_m: the aim point on the angled deck centreline, abeam the optical landing aid. aim_along_m: from the start of the landing
#CLAUDE+ area at the stern to the aim point along the landing course. length_m, half_width_m: the landing area. wires_m: the arrester wires along the
#CLAUDE+ landing course from the aim point, negative short of it. name: the scenario carrier's name, to find its AI node.
#CLAUDE+ Clemenceau: deck_m 14.7 from the FLOLS and deck tractor offsets in Models/Geometry/Clemenceau/Clemenceau.xml; the FLOLS is at x 25.9 m aft,
#CLAUDE+ y 29.5 m to port, turned 8 deg, so angle_deg 8 and aim_fwd_m -25.9. aim_right_m, aim_along_m, length_m, half_width_m and wires_m are
#CLAUDE+ estimates, to be measured in Blender: the real angled deck is about 165 m long with 4 wires.
var CARRIERS = {
#CLAUDE-    clemenceau: { name: "Clemenceau", deck_m: 14.7, angle_deg: 8.0, aim_fwd_m: -25.9, aim_right_m: -17.0, aim_along_m: 95.0,
#CLAUDE-                  length_m: 165.0, half_width_m: 12.0, wires_m: [-18.0, -6.0, 6.0, 18.0] },
    #CLAUDE~ 0.11.3: from the scenario file clemenceau_demo.xml. Its parking positions put the deck surface at z 14.27 m; 14.7 is the lens height.
    #CLAUDE+ Its position named wires, x 59.91 m aft, y -3.13 m, heading -8, is taken as the middle of the wires and so the aim point: the old aim abeam
    #CLAUDE+ the lens was 34 m forward of it, and 17 m to port where an 8 deg centreline through the wires is at 7.9 m. In FlightGear the Ju 87 stopped
    #CLAUDE+ near the end of the deck with a wheel off its left edge, as these errors predict. aim_along_m 60.7 keeps the start of the landing area 120 m
    #CLAUDE+ aft of the origin; length, half width and wire spacing are still estimates. Harness, Ju 87 at 10 kt: stop 39 m before the end instead of 4.
#CLAUDE-    clemenceau: { name: "Clemenceau", deck_m: 14.27, angle_deg: 8.0, aim_fwd_m: -59.91, aim_right_m: -3.13, aim_along_m: 60.7,
#CLAUDE-                  length_m: 165.0, half_width_m: 12.0, wires_m: [-18.0, -6.0, 6.0, 18.0],
#CLAUDE-                  wl_length_m: 238.0, wl_beam_m: 31.7, roll_period_s: 14.0, roll_zeta: 0.1, rot_fwd_m: 9.62, rot_right_m: -0.22 },
#CLAUDE-    #CLAUDE~ 0.14.1: one key to a line; the deck ends added. Model x is aft and y to starboard in Clemenceau_ship.xml, so fwd_m = -x and right_m = y.
#CLAUDE-    clemenceau: {
#CLAUDE-        name:          "Clemenceau",   # the scenario carrier's name, to find its AI node
#CLAUDE-        deck_m:        14.27,    # m    flight deck above the model origin: the parking positions in clemenceau_demo.xml
#CLAUDE-        angle_deg:     8.0,      # deg  the landing course is the ship heading minus this, the angled deck to port
#CLAUDE-        aim_fwd_m:     -59.91,   # m    aim point ahead of the origin: the wires position in clemenceau_demo.xml, x 59.91 aft
#CLAUDE-        aim_right_m:   -3.13,    # m    aim point to starboard of the origin, y -3.13
#CLAUDE-        aim_along_m:   60.7,     # m    from the start of the landing area to the aim point along the landing course
#CLAUDE-        length_m:      165.0,    # m    landing area length along the landing course; estimate
#CLAUDE-        half_width_m:  12.0,     # m    landing area half width; estimate
#CLAUDE-        wires_m:       [-18.0, -6.0, 6.0, 18.0],   # m  arrester wires along the landing course from the aim point; estimates
#CLAUDE-        #CLAUDE+ 0.14.1: the whole flight deck, where an aircraft stands on the deck. Estimates until measured in Blender: the deck ends from the origin
#CLAUDE-        deck_fwd_m:    130.0,    # m    bow end of the flight deck ahead of the origin
#CLAUDE-        deck_aft_m:    -125.0,   # m    stern end, negative aft of the origin
#CLAUDE-        deck_half_width_m: 15.0, # m    half width of the axial deck
#CLAUDE-        deck_right_m:  0.0,      # m    centre line of the axial deck to starboard of the origin
#CLAUDE-        #CLAUDE+ 0.14.0 for the sea: estimates for a 32,000 t carrier 265 m overall
#CLAUDE-        wl_length_m:   238.0,    # m    waterline length
#CLAUDE-        wl_beam_m:     31.7,     # m    waterline beam
#CLAUDE-        roll_period_s: 14.0,     # s    natural roll period
#CLAUDE-        roll_zeta:     0.1,      #      roll damping ratio, with bilge keels
#CLAUDE-        rot_fwd_m:     9.62,     # m    centre of the model's roll and pitch animations ahead of the origin, x -9.62 in Clemenceau_ship.xml
#CLAUDE-        rot_right_m:   -0.22,    # m    and to starboard, y -0.22
#CLAUDE-    },
    #CLAUDE+ 0.16.0: the carrier profile entries moved to follow the aircraft profiles; carrierName picks one and it is entered here under that name
};

#CLAUDE+ 0.14.0 ########################## sea ###########################
#CLAUDE+ A fully developed wind sea: the Pierson-Moskowitz spectrum for the wind U at 19.5 m over the sea, S(w) = 0.0081 g^2 / w^5 x exp(-0.74 (g / (U w))^4),
#CLAUDE+ significant wave height about 0.21 U^2 / g and peak frequency 0.877 g / U. U is fSim's mean wind at 64 ft over the sea (Rob's choice: the sea
#CLAUDE+ follows fSim's wind), or set_sea. The spectrum is cut into SEA_N_FREQ frequencies from 0.6 to 3 times the peak, each spread over SEA_DIRS about
#CLAUDE+ the downwind direction with cos^2 weights, so the sea is short-crested and a ship heading into it still rolls. Each component has a fixed
#CLAUDE+ phase from a seeded sequence, so the sea is the same run to run; the amplitudes are scaled so the components give the spectrum's height.
#CLAUDE+ A ship meets each component at its encounter frequency we = w - k V cos(mu), mu the wave direction relative to the ship's heading.
#CLAUDE+ Its response, a simple strip average for a long ship: heave follows the surface averaged over the waterline length L and beam B; pitch, the
#CLAUDE+ slope along the ship averaged over L; roll, the slope across it averaged over B, through a resonance at the roll period with damping ratio
#CLAUDE+ zeta. Signs: heave up, pitch bow up, roll starboard down, as the aviation roll.
var SEA_SEED   = 1964;   # first value of the phase sequence: Pierson and Moskowitz, 1964
var SEA_N_FREQ = 12;
var SEA_DIRS   = [-60.0, -30.0, 0.0, 30.0, 60.0];   # deg either side of downwind; cos^2 weights
var SEA_ROLL_SLOPE = 0.7;   # effective wave slope for roll, less than the surface slope as the ship's hull averages the pressure over its depth
var SEA_DT     = 0.05;      # s  interval of the carrier model's animation
var SEA = { manual: nil, u_mps: -1.0, from_deg: 0.0, hs_m: 0.0, tp_s: 0.0, comps: [], s: SEA_SEED };

var sea_rand = func { SEA.s = math.mod(SEA.s * 16807.0, 2147483647.0);  return SEA.s / 2147483647.0; };

#CLAUDE+ Builds the components for wind u_mps from from_deg.
var sea_build = func(u_mps, from_deg) {
    SEA.u_mps = u_mps;  SEA.from_deg = from_deg;  SEA.comps = [];  SEA.s = SEA_SEED;
    SEA.hs_m = (u_mps > 0.5) ? 0.21 * u_mps * u_mps / g : 0.0;
    if (u_mps <= 0.5) { SEA.tp_s = 0.0;  return; }
    var w0 = g / u_mps;  var wp = 0.877 * w0;
    SEA.tp_s = 2.0 * math.pi / wp;
    var wa = 0.6 * wp;  var wb = 3.0 * wp;  var dw = (wb - wa) / SEA_N_FREQ;
    var wsum = 0.0;
    foreach (var d; SEA_DIRS) wsum += math.pow(math.cos(d * D2R), 2);
    var e = 0.0;
    for (var i = 0; i < SEA_N_FREQ; i += 1) {
        var w = wa + (i + 0.5) * dw;
        var S = 0.0081 * g * g / math.pow(w, 5) * math.exp(-0.74 * math.pow(w0 / w, 4));
        foreach (var d; SEA_DIRS) {
            var a = math.sqrt(2.0 * S * dw * math.pow(math.cos(d * D2R), 2) / wsum);
            append(SEA.comps, { a: a, w: w, k: w * w / g, to: wrap360(from_deg + 180.0 + d), ph: 2.0 * math.pi * sea_rand() });
            e += a * a / 2.0;
        }
    }
    var f = (e > 0.0) ? SEA.hs_m / (4.0 * math.sqrt(e)) : 0.0;   # scale to the spectrum's height: the cut ends hold a few per cent
    foreach (var c; SEA.comps) c.a *= f;
};

#CLAUDE+ Keeps the sea built for the present wind: rebuilds when the wind at 64 ft over the sea changes by 0.25 m/s or 5 deg.
var sea_check = func {
    var u = 0.0;  var from = 0.0;
    if (SEA.manual != nil) { u = SEA.manual.kt * kts_to_mps;  from = SEA.manual.from; }
    else {
        var w = wind_at_height(64.0, 64.0);
        u = math.sqrt(w.e * w.e + w.n * w.n);
        from = (u > 0.0) ? wrap360(math.atan2(-w.e, -w.n) * R2D) : 0.0;
    }
    if (math.abs(u - SEA.u_mps) > 0.25 or (u > 0.5 and math.abs(wrap180(from - SEA.from_deg)) > 5.0)) {
        sea_build(u, from);
        print(sprintf("fSim sea: wind %.1f kt from %03.0f at 19.5 m%s: significant wave height %.1f m, peak period %.1f s",
                      u / kts_to_mps, from, (SEA.manual != nil) ? " (set_sea)" : "", SEA.hs_m, SEA.tp_s));
    }
};

#CLAUDE+ Sets the sea's wind: kt and from_deg, the wind at 19.5 m over the sea; nil follows fSim's wind again.
var set_sea = func(kt = nil, from_deg = nil) {
    SEA.manual = (kt == nil) ? nil : { kt: math.max(kt, 0.0), from: (from_deg == nil) ? 0.0 : wrap360(from_deg) };
    SEA.u_mps = -1.0;
    sea_check();
};

#CLAUDE+ G(x) = 3 (sin x - x cos x) / x^3, the slope of a wave averaged over a length with kL/2 = x; 1 for long waves. sinc for the height.
var sea_sinc = func(x) { return (math.abs(x) < 1.0e-4) ? 1.0 : math.sin(x) / x; };
var sea_gslope = func(x) { return (math.abs(x) < 1.0e-3) ? 1.0 : 3.0 * (math.sin(x) - x * math.cos(x)) / (x * x * x); };

#CLAUDE+ The ship's motion at time t: cs the CARRIERS entry, hdg_deg and v_mps its heading and speed. Returns heave_m, pitch_deg, roll_deg and their rates
#CLAUDE+ per second.
var sea_ship_motion = func(cs, hdg_deg, v_mps, t) {
    var r = { heave_m: 0.0, pitch_deg: 0.0, roll_deg: 0.0, dheave: 0.0, dpitch: 0.0, droll: 0.0 };
    if (size(SEA.comps) == 0) return r;
    var L = cs["wl_length_m"] or 200.0;  var B = cs["wl_beam_m"] or 30.0;
    var wr = 2.0 * math.pi / (cs["roll_period_s"] or 14.0);  var z = cs["roll_zeta"] or 0.1;
    var hv = 0.0;  var dhv = 0.0;  var pt = 0.0;  var dpt = 0.0;  var rl = 0.0;  var drl = 0.0;
    foreach (var c; SEA.comps) {
        var mu = (c.to - hdg_deg) * D2R;
        var cm = math.cos(mu);  var sm = math.sin(mu);
        var we = c.w - c.k * v_mps * cm;
        var ph = we * t + c.ph;
        var xl = c.k * L * cm / 2.0;  var xb = c.k * B * sm / 2.0;
        var ah = c.a * sea_sinc(xl) * sea_sinc(xb);
        hv  += ah * math.cos(ph);
        dhv -= ah * we * math.sin(ph);
        var ap = c.a * c.k * cm * sea_gslope(xl) * sea_sinc(xb);
        pt  += ap * math.sin(ph);
        dpt += ap * we * math.cos(ph);
        var rr = math.abs(we) / wr;
        var amp = 1.0 / math.sqrt((1.0 - rr * rr) * (1.0 - rr * rr) + (2.0 * z * rr) * (2.0 * z * rr));
        var lag = math.atan2(2.0 * z * rr, 1.0 - rr * rr) * ((we < 0.0) ? -1.0 : 1.0);
        var ar = -SEA_ROLL_SLOPE * c.a * c.k * sm * sea_gslope(xb) * sea_sinc(xl) * amp;
        rl  += ar * math.sin(ph - lag);
        drl += ar * we * math.cos(ph - lag);
    }
    r.heave_m = hv;  r.dheave = dhv;
    r.pitch_deg = pt * R2D;  r.dpitch = dpt * R2D;
    r.roll_deg = rl * R2D;  r.droll = drl * R2D;
    return r;
};

#CLAUDE+ The deck under position pos, relative to the still deck: { dz_m, vz_mps }. Rotation about the model's animation centre, cs.rot_fwd_m and
#CLAUDE+ rot_right_m: a point d_f ahead of it rises d_f sin(pitch), a point d_r to starboard falls d_r sin(roll).
var sea_deck_at = func(rec, pos) {
    if (size(SEA.comps) == 0 or rec["ship_lat"] == nil) return { dz_m: 0.0, vz_mps: 0.0 };
    var cs = rec.cs;
    var m  = sea_ship_motion(cs, rec.ship_hdg, rec.ship_kt * kts_to_mps, sim_time());
    var en = local_en(rec.ship_lat, rec.ship_lon, pos.lat, pos.lon);
    var h  = rec.ship_hdg * D2R;
    var df = en.e * math.sin(h) + en.n * math.cos(h) - (cs["rot_fwd_m"] or 0.0);
    var dr = en.e * math.cos(h) - en.n * math.sin(h) - (cs["rot_right_m"] or 0.0);
    var p  = m.pitch_deg * D2R;  var rl = m.roll_deg * D2R;
    return { dz_m: m.heave_m + df * math.sin(p) - dr * math.sin(rl),
             vz_mps: m.dheave + df * math.cos(p) * m.dpitch * D2R - dr * math.cos(rl) * m.droll * D2R };
};

#CLAUDE+ Animates each scenario carrier in CARRIERS every SEA_DT: orientation/model/pitch-deg, bow up; orientation/model/roll-deg with the model's sign,
#CLAUDE+ the opposite of the aviation roll (Rob: +45 turns the ship anticlockwise looking forward, starboard up); sea/heave in m, up.
var sea_animate = func {
    sea_check();
    foreach (var key; keys(CARRIERS)) {
        var cs = CARRIERS[key];
        var p  = carrier_path(cs);
        if (p == nil) continue;
        var hd = getprop(p ~ "/orientation/true-heading-deg") or 0.0;
        var kt = getprop(p ~ "/velocities/speed-kts");
        if (kt == nil) kt = getprop(p ~ "/velocities/true-airspeed-kt") or 0.0;
        var m = sea_ship_motion(cs, hd, kt * kts_to_mps, sim_time());
        setprop(p ~ "/orientation/model/pitch-deg", m.pitch_deg);
        setprop(p ~ "/orientation/model/roll-deg", -m.roll_deg);
        setprop(p ~ "/sea/heave", m.heave_m);
    }
};
var sea_timer = fsim_timer(SEA_DT, sea_animate);   #CLAUDE~ 0.17.0: fsim_timer, was maketimer

#CLAUDE+ Prints the sea and, for each scenario carrier, its motion now.
var sea_info = func {
    sea_check();
    print(sprintf("fSim sea: wind %.1f kt from %03.0f at 19.5 m%s; significant wave height %.1f m, peak period %.1f s, %d components",
                  SEA.u_mps / kts_to_mps, SEA.from_deg, (SEA.manual != nil) ? " (set_sea)" : "", SEA.hs_m, SEA.tp_s, size(SEA.comps)));
    foreach (var key; keys(CARRIERS)) {
        var p = carrier_path(CARRIERS[key]);
        if (p == nil) continue;
        print(sprintf("fSim sea: %s heave %+.2f m, pitch %+.2f deg bow up, roll %+.2f deg starboard down (model roll-deg %+.2f)", CARRIERS[key].name,
                      getprop(p ~ "/sea/heave") or 0.0, getprop(p ~ "/orientation/model/pitch-deg") or 0.0,
                      -(getprop(p ~ "/orientation/model/roll-deg") or 0.0), getprop(p ~ "/orientation/model/roll-deg") or 0.0));
    }
};

#CLAUDE+ AI property path of the scenario carrier named cs.name, or nil.
var carrier_path = func(cs) {
    var ai = props.globals.getNode("/ai/models");
    if (ai == nil) return nil;
    foreach (var c; ai.getChildren("carrier")) {
        if (c.getValue("name") == cs.name) return c.getPath();
    }
    return nil;
};

#CLAUDE+ The landing area as a runway record, or nil. opts.carrier names the CARRIERS entry; opts.ship, a hash { lat, lon, alt_ft, hdg, spd_kt } of the
#CLAUDE+ ship's model origin now, gives a dead-reckoned ship for tests; without it the scenario carrier is used.
var carrier_deck = func(self, opts) {
#CLAUDE-    var cs = CARRIERS[opts["carrier"]];
    var cs = opts["cs"] or CARRIERS[opts["carrier"]];   #CLAUDE~ 0.18.0: opts.cs, a profile, for the take-off along the axial deck
    if (cs == nil) { print("Carrier landing refused: no CARRIERS entry " ~ opts["carrier"]);  return nil; }
    var ship = nil;
    if (opts["ship"] != nil) ship = make_reference(opts["ship"]);
    else {
        var p = carrier_path(cs);
        if (p == nil) { print("Carrier landing refused: no AI carrier named " ~ cs.name ~ " in the scenario");  return nil; }
        ship = make_reference(p);
    }
    var rec = { deck: 1, cs: cs, ship: ship, icao: "CV", id: cs.name, displaced_m: 0.0, length_m: cs.length_m, avail_m: cs.length_m,
                elev_src: "terrain", elev_far_src: "terrain", lat: 0.0, lon: 0.0, far_lat: 0.0, far_lon: 0.0, heading: 0.0,
                elev_ft: 0.0, elev_far_ft: 0.0, ship_hdg: 0.0, ship_kt: 0.0, vE: 0.0, vN: 0.0, valid: 0, over: 0 };
    carrier_deck_update(rec);
    if (!rec.valid) { print("Carrier landing refused: the carrier reference is not valid");  return nil; }
    return rec;
};

#CLAUDE+ Moves the record with the ship: the start of the landing area is aim_along_m back from the aim point along the landing course.
var carrier_deck_update = func(rec) {
    var s = reference_state(rec.ship);
    if (s == nil) { rec.valid = 0;  return 0; }
    var cs  = rec.cs;
    var crs = wrap360(s.hdg - cs.angle_deg);
    var hs  = s.hdg * D2R;  var hc = crs * D2R;
    var e = cs.aim_fwd_m * math.sin(hs) + cs.aim_right_m * math.cos(hs) - cs.aim_along_m * math.sin(hc);
    var n = cs.aim_fwd_m * math.cos(hs) - cs.aim_right_m * math.sin(hs) - cs.aim_along_m * math.cos(hc);
    var ll  = lat_lon_at(s.lat, s.lon, e, n);
    var far = lat_lon_at(ll.lat, ll.lon, cs.length_m * math.sin(hc), cs.length_m * math.cos(hc));
    var v   = s.spd_kt * kts_to_mps;
    rec.lat = ll.lat;  rec.lon = ll.lon;  rec.far_lat = far.lat;  rec.far_lon = far.lon;  rec.heading = crs;
    rec.elev_ft = s.alt_ft + cs.deck_m * 3.28084;  rec.elev_far_ft = rec.elev_ft;
    rec.ship_hdg = s.hdg;  rec.ship_kt = s.spd_kt;  rec.vE = v * math.sin(hs);  rec.vN = v * math.cos(hs);
    rec.ship_lat = s.lat;  rec.ship_lon = s.lon;   #CLAUDE+ 0.14.0: the model origin, for the deck motion under the aircraft
    rec.valid = 1;
    return 1;
};

#CLAUDE+ A reference fixed to the ship at along m from the start of the landing area, on the landing course, at deck height plus the model offset.
var carrier_ref = func(self, rec, along) {
    var cs = rec.cs;
    var a  = along - cs.aim_along_m;
    var an = cs.angle_deg * D2R;
    var r  = {};
    foreach (var k; keys(rec.ship)) r[k] = rec.ship[k];
    r.off = { fwd_m: cs.aim_fwd_m + a * math.cos(an), right_m: cs.aim_right_m - a * math.sin(an),
              up_ft: cs.deck_m * 3.28084 + (self.perf["model_ground_offset_ft"] or 0.0) };
    return r;
};

#CLAUDE+ Horizontal speed relative to the surface under the wheels, m/s.
var carrier_rel_speed = func(self) {
    var re = self.v_east - (self["surface_vE"] or 0.0);  var rn = self.v_north - (self["surface_vN"] or 0.0);
    return math.sqrt(re * re + rn * rn);
};

#CLAUDE+ runway_follow_ground for a deck: the ground is the deck inside the landing area and the sea outside it; the surface velocity is the ship's
#CLAUDE+ over the deck. Returns 1 over the deck.
var carrier_follow_deck = func(self, rec) {
    carrier_deck_update(rec);
    var off   = self.perf["model_ground_offset_ft"] or 0.0;
    var pos   = own_position(self);
    var en    = local_en(rec.lat, rec.lon, pos.lat, pos.lon);
    var h     = rec.heading * D2R;
    var along = en.e * math.sin(h) + en.n * math.cos(h);
    var xt    = en.e * math.cos(h) - en.n * math.sin(h);
    var over  = (rec.valid and along >= 0.0 and along <= rec.length_m and math.abs(xt) <= rec.cs.half_width_m) ? 1 : 0;
    #CLAUDE+ 0.14.1: on_deck, over the landing area or the axial flight deck between deck_aft_m and deck_fwd_m; over stays the landing area alone
    var cs    = rec.cs;
    var on_deck = over;
    if (!on_deck and rec.valid and rec["ship_lat"] != nil and cs["deck_fwd_m"] != nil) {
        var es = local_en(rec.ship_lat, rec.ship_lon, pos.lat, pos.lon);
        var hs = rec.ship_hdg * D2R;
        var fw = es.e * math.sin(hs) + es.n * math.cos(hs);
        var rt = es.e * math.cos(hs) - es.n * math.sin(hs);
        on_deck = (fw >= cs.deck_aft_m and fw <= cs.deck_fwd_m and math.abs(rt - (cs["deck_right_m"] or 0.0)) <= cs.deck_half_width_m) ? 1 : 0;
    }
#CLAUDE-    var gf    = over ? rec.elev_ft : CARRIER_SEA_FT;
    #CLAUDE~ 0.14.0: over the deck, the deck as the sea moves it under the aircraft, and its vertical speed for the touchdown sink
    #CLAUDE~ 0.14.1: on_deck, was over
    var dk    = on_deck ? sea_deck_at(rec, pos) : { dz_m: 0.0, vz_mps: 0.0 };
    var gf    = on_deck ? rec.elev_ft + dk.dz_m * 3.28084 : CARRIER_SEA_FT;
#CLAUDE-    if (over and !rec.over and self.alt_ft < gf + off - CARRIER_RAMP_FT) {
    if (on_deck and !rec["on_deck"] and self.alt_ft < gf + off - CARRIER_RAMP_FT) {   #CLAUDE~ 0.14.1: reaching any part of the deck
        self.ramp_strike = 1;
        print(sprintf("Carrier: RAMP STRIKE, reached the deck %.1f ft below its height", gf + off - self.alt_ft));
    }
    rec.over = over;  rec.on_deck = on_deck;   #CLAUDE~ 0.14.1: on_deck
#CLAUDE-    if (self.on_ground and over) self.alt_ft = gf + off;
#CLAUDE-    self.surface_vE = over ? rec.vE : 0.0;  self.surface_vN = over ? rec.vN : 0.0;
    if (self.on_ground and on_deck) self.alt_ft = gf + off;   #CLAUDE~ 0.14.1: on_deck, was over
    self.ground_ft = gf;
    self.surface_vE = on_deck ? rec.vE : 0.0;  self.surface_vN = on_deck ? rec.vN : 0.0;   #CLAUDE~ 0.14.1: on_deck, was over
    #CLAUDE+ 0.14.1: the deck's attitude along and across the aircraft's heading, for the ground attitude
    var da = on_deck ? deck_attitude(self, rec) : { pitch: 0.0, roll: 0.0 };
    self.deck_pitch = da.pitch;  self.deck_roll = da.roll;
#CLAUDE-    self.ground_rate_mps = 0.0;
    self.ground_rate_mps = dk.vz_mps;   #CLAUDE~ 0.14.0: the deck's vertical speed under the aircraft
    return on_deck;   #CLAUDE~ 0.14.1: was over
};

#CLAUDE+ 0.14.1: the deck's pitch and roll as the aircraft standing on it takes them, deg. The deck plane is pitched bow up by theta and rolled starboard
#CLAUDE+ down by phi; along a heading d clockwise from the ship's it rises theta cos d - phi sin d, and across it, to the right, falls theta sin d + phi cos d.
var deck_attitude = func(self, rec) {
    if (size(SEA.comps) == 0) return { pitch: 0.0, roll: 0.0 };
    var m = sea_ship_motion(rec.cs, rec.ship_hdg, rec.ship_kt * kts_to_mps, sim_time());
    var d = (self.hdg - rec.ship_hdg) * D2R;
    return { pitch: m.pitch_deg * math.cos(d) - m.roll_deg * math.sin(d), roll: m.pitch_deg * math.sin(d) + m.roll_deg * math.cos(d) };
};

#CLAUDE+ At the touchdown on a deck: a crash outside the landing area, otherwise full power and the first wire ahead of the hook, or a bolter.
var carrier_touchdown = func(self, m, along) {
    var rec = m.rec;  var cs = rec.cs;
    if (!rec.over) {
        land_record(self, m, "crashed", "touched down outside the deck");
        print(sprintf("Land: CRASH, touched down outside the deck, %.0f m along the landing course", along));
        self.throttle = 0.0;  self.manoeuvre = nil;  m.phase = "crashed";
        return;
    }
    var hook = along - CARRIER_HOOK_AFT_M;
    m.wire_i = -1;
    forindex (var i; cs.wires_m) {
        var w = cs.aim_along_m + cs.wires_m[i];
        if (w >= hook) { m.wire_i = i;  m.wire_along = w;  break; }
    }
    if (self["ramp_strike"]) m.td.ramp = 1;
    if (m.wire_i < 0) {
        land_start_goaround(self, m, sprintf("bolter: touched down %.0f m beyond the aim point, the hook passed every wire", along - cs.aim_along_m));
        return;
    }
    self.throttle = 1.0;  self.auto_throttle = 0;
    print(sprintf("Land: on the deck, full power; the hook will reach wire %d in %.1f m", m.wire_i + 1, m.wire_along - hook));
};

#CLAUDE+ Roll-out on a deck before the wire engages: full power, no brakes, nose level. Engages the wire when the hook reaches it and returns 1 from then on.
var carrier_rollout = func(self, m, v, along) {
    if (m.engaged) return 1;
    self.throttle = 1.0;  self.wheel_brake = 0.0;  self.tgt_pitch = self["deck_pitch"] or 0.0;  self.tgt_roll = self["deck_roll"] or 0.0;   #CLAUDE~ 0.14.1: the deck's attitude
    if (along - CARRIER_HOOK_AFT_M < m.wire_along) return 0;
    m.engaged = 1;  m.t = 0.0;
    self.arrest_mps2 = v * v / (2.0 * CARRIER_ARREST_M);
    self.throttle = 0.0;
    print(sprintf("Land: wire %d engaged at %.1f m/s relative to the deck, %.1f m/s^2", m.wire_i + 1, v, self.arrest_mps2));
    return 1;
};

#CLAUDE+ start_landing with opts.carrier: a line-up to the aim point on the moving deck, then land with no flare. opts as start_landing, but aim_m is
#CLAUDE+ from the start of the landing area, default the carrier's aim_along_m, and glide_deg defaults to CARRIER_GLIDE_DEG; opts.ship for tests.
var start_landing_carrier = func(self, opts) {
    var rec = carrier_deck(self, opts);
    if (rec == nil) { self.last_landing = { outcome: "refused", why: "no carrier" };  return nil; }
    var cs     = rec.cs;
    var f      = (opts["flaps"] != nil) ? opts["flaps"] : FLAPS_LANDING;
    var sp     = flight_speeds(self, rec.elev_ft);
    var v_app  = opts["speed_mps"];
    if (v_app == nil and opts["speed_kt"] != nil) v_app = opts["speed_kt"] * kts_to_mps;
    if (v_app == nil) v_app = (f == FLAPS_LANDING) ? sp.vref : VREF_FACTOR * v_stall_flaps(self, f, rec.elev_ft);
    var aim    = (opts["aim_m"] != nil) ? opts["aim_m"] : cs.aim_along_m;
    var glide  = opts["glide_deg"] or CARRIER_GLIDE_DEG;
    var gate_h = opts["gate_agl_ft"] or RUNWAY_GATE_AGL_FT;
    var gate_m = gate_h * 0.3048 / nav_tan(glide);
#CLAUDE-    var close  = v_app - rec.ship_kt * kts_to_mps;
    #CLAUDE~ 0.12.0: the deck's speed along the landing course relative to the air, the ship's speed plus the headwind, at 50 ft above the sea
    var wd = wind_at_height(50.0);
    var hc = rec.heading * D2R;
    var close  = v_app - ((rec.vE - wd.e) * math.sin(hc) + (rec.vN - wd.n) * math.cos(hc));
    print(sprintf("Landing phase 0: carrier %s heading %.0f at %.0f kt, landing course %.0f; flaps %.2f, approach %.1f m/s (Vref %.1f), closing %.1f m/s; glide %.1f deg to the aim point %.0f m up the deck, touchdown sink about %.1f m/s; gate %.0f m before it at %.0f ft above the deck",
                  cs.name, rec.ship_hdg, rec.ship_kt, rec.heading, f, v_app, sp.vref, close, glide, aim, close * nav_tan(glide), gate_m, gate_h));
    if (close <= 0.0 and !opts["force"]) {
        self.last_landing = { outcome: "refused", why: "the approach speed does not close on the ship" };
        print("Landing REFUSED: the approach speed does not close on the ship");
        return nil;
    }
    var why_v = land_entry_speed_check(self, sp.vref);   #CLAUDE+ 0.11.1
    if (why_v != "" and !opts["force"]) {
        self.last_landing = { outcome: "refused", why: why_v };
        print("Landing REFUSED: " ~ why_v);
        return nil;
    }
    var lo = { ref: carrier_ref(self, rec, aim), course_rel: 1, course_deg: -cs.angle_deg, glide_deg: glide, gate_m: gate_m,
               speed_mps: v_app, flaps: f, on_abort: opts["on_abort"] or "goaround",
               then: "land", then_opts: { rec: rec, aim_m: aim, glide_deg: glide, speed_mps: v_app, flaps: f, speed_after_kt: opts["speed_after_kt"], flare: 0 },
               force: opts["force"], preview: opts["preview"] };
    foreach (var k; ["ga_margin_ft", "gate_xt_m", "gate_dh_tol_ft", "gate_hdg_deg", "monitor_rows"])
        if (opts[k] != nil) lo[k] = opts[k];
    self.last_landing = nil;
    self.ramp_strike = 0;
    return start_lineup(self, lo);
};

#CLAUDE+ 0.15.0 ########################## curved carrier approach ###########################
#CLAUDE+ The path, in the frame of the moving deck, from the aim point back: along a, forward along the landing course c, and across x, to the right.
#CLAUDE+   final     the landing course from a = -CURVE_FINAL_M to the aim point, x = 0
#CLAUDE+   arc       a left turn of 180 deg, radius R, centre at a = -S, x = -R; at turn angle b still to go the aircraft is at
#CLAUDE+             a = -S - R sin b, x = -R + R cos b, heading c + b
#CLAUDE+   downwind  the reverse course, x = -2R, from a = -S forward for CURVE_DOWNWIND_M, along the port side of the ship
#CLAUDE+ 0.17.2: before the downwind leg, for an aircraft that arrives from astern:
#CLAUDE+   break     a left turn of 180 deg, radius R, from the course line onto the downwind leg; centre at a = a0, x = -R, a0 = -S + CURVE_DOWNWIND_M
#CLAUDE+   run-in    the landing course, x = 0, up to a = a0, over the ship, flown in phase "runin" at CURVE_RUNIN_SPEED times the approach speed
#CLAUDE+ The path's height on the break and the run-in is the downwind height.
#CLAUDE+ R = V^2 / (g tan CURVE_BANK_DEG) at the approach speed V. Flown at constant radius relative to the deck, the bank is steeper than that while
#CLAUDE+ the aircraft flies away from the deck's motion through the air and shallower near the end; the steering law sets it. The height is held at the
#CLAUDE+ arc's start on the downwind leg, then falls at CURVE_GLIDE_DEG over the distance still to fly along the path.
var CURVE_BANK_DEG     = 25.0;     # deg  bank at the approach speed that sets the arc radius
var CURVE_FINAL_M      = 250.0;    # m    straight final before the aim point; the land manoeuvre takes over at its start
var CURVE_DOWNWIND_M   = 1500.0;   # m    downwind leg ahead of the arc
var CURVE_GLIDE_DEG    = 4.0;      # deg  descent along the path relative to the deck, from the start of the arc
var CURVE_LOOK_S       = 4.0;      # s    pursuit point ahead along the path, at the speed relative to the deck; at least CURVE_LOOK_MIN_M
var CURVE_LOOK_MIN_M   = 60.0;     # m
var CURVE_JOIN_M       = 400.0;    # m    within this distance of the path the aircraft follows it; further out it flies to the downwind leg's start
#CLAUDE~ 0.17.2: 900, was 600: the run-in from several km astern takes several minutes
var CURVE_TIMEOUT_S    = 900.0;    # s
#CLAUDE+ 0.17.2: the join
var CURVE_JOIN_ALIGN_DEG = 60.0;   # deg  the aircraft follows the path only if its track relative to the deck is within this of the path's direction
var CURVE_RUNIN_AFT_M  = 1500.0;   # m    an aircraft further than this astern of the final's start flies the run-in; nearer or ahead, it first flies astern
var CURVE_RUNIN_SPEED  = 1.4;      #      run-in speed, times the approach speed, clean
var CURVE_LAND_LOOKAHEAD_S = 4.0;  # s    the land manoeuvre's cross-track look-ahead on the curve's short final, NAV_LOOKAHEAD_S 8 elsewhere: with 8 a drift
                                   #      across at the handover was still growing at the touchdown, +4 m in a 15 kt crosswind
var CURVE_LAND_DH_GAIN = 3.0;      #      and the multiplier of its height error, 1 elsewhere
var CURVE_DOWNWIND_JOIN_M = 1000.0; # m   ahead of the turn's start by more than this, flying the reverse course, it joins the downwind leg directly
var CURVE_SLOW_M       = 1500.0;   # m    before the break the gear and flaps go down and the speed falls to the approach speed
var CURVE_TURN_LEAD    = 0.4;      #      share of the full heading lead used on the arc: 0 drifted 14 m outside, 1 ran 30 m inside, 0.5 10 m inside
var CURVE_K_HDG        = 0.3;      # 1/s  the heading law's gain, K_HDG in update_roll_target, for the turn's lead
var CURVE_ALT_LEAD_S   = 10.0;     # s    lead of the height command along the path: the inverse of the height law's 0.1 per second gain
var CURVE_MAX_BANK_DEG = 40.0;     # deg  steepest bank the steering may use: it sets the turn rate limit in the heading law during the approach
var CURVE_HANDOVER_XT_M = 15.0;    # m    at the start of the final the aircraft must be this close to the centre line, else it goes around
var CURVE_HANDOVER_DH_FT = 30.0;   # ft   and this close to the land manoeuvre's glide path

#CLAUDE+ Height above the deck at distance s still to fly on path m, ft: the land manoeuvre's glide on the final, so the handover is level with it, then
#CLAUDE+ CURVE_GLIDE_DEG round the arc, and level on the downwind leg.
var curve_height_ft = func(m, s) {
    s = math.max(s, 0.0);
    if (s <= m.S) return s * nav_tan(m.land_glide) * 3.28084;
    return (m.S * nav_tan(m.land_glide) + (math.min(s, m.s_arc) - m.S) * nav_tan(m.glide)) * 3.28084;
};

#CLAUDE+ The point at distance s still to fly to the aim point, on path m: [a, x].
var curve_point = func(m, s) {
    var S = m.S;  var R = m.R;
    if (s <= S) return [-s, 0.0];
    if (s <= S + math.pi * R) { var b = (s - S) / R;  return [-S - R * math.sin(b), -R + R * math.cos(b)]; }
#CLAUDE-    return [-S + (s - S - math.pi * R), -2.0 * R];
    #CLAUDE+ 0.17.2: the downwind leg ends at s1, then the break and the run-in
    var s1 = m.s_arc + m.D;  var a0 = -S + m.D;
    if (s <= s1) return [-S + (s - S - math.pi * R), -2.0 * R];
    if (s <= s1 + math.pi * R) { var b = (s - s1) / R;  return [a0 + R * math.sin(b), -R - R * math.cos(b)]; }
    return [a0 - (s - s1 - math.pi * R), 0.0];
};

#CLAUDE+ The aircraft at a, x on path m: { s, err, seg }: the distance still to fly from the nearest point, the distance off the path, the segment.
var curve_locate = func(m, a, x) {
    var S = m.S;  var R = m.R;
    if (a <= -S) {
        var da = a + S;  var dx = x + R;
        var b = math.atan2(-da, dx);
        if (b < 0.0) b += 2.0 * math.pi;
        if (b <= math.pi) return { s: S + R * b, err: math.sqrt(da * da + dx * dx) - R, seg: "arc" };
    }
    #CLAUDE+ 0.17.2: ahead of the downwind leg's start, the break; the run-in is not located, as it lies along the final
    var a0 = -S + m.D;
    if (a > a0) {
        var da = a - a0;  var dx = x + R;
        return { s: m.s_arc + m.D + R * math.atan2(da, -dx), err: math.sqrt(da * da + dx * dx) - R, seg: "break" };
    }
    if (x < -R) return { s: S + math.pi * R + (a + S), err: math.abs(x + 2.0 * R), seg: "downwind" };
    return { s: math.max(-a, 0.0), err: math.abs(x), seg: "final" };
};

#CLAUDE+ Starts the curved approach to a CARRIERS deck. opts as for the carrier landing: carrier, ship, speed_mps, flaps, glide_deg, monitor_rows;
#CLAUDE+ and bank_deg, final_m, downwind_m for the path.
var start_curve_carrier = func(self, opts = nil) {
    opts = opts or {};
    if (opts["carrier"] == nil) opts.carrier = carrierName;   #CLAUDE~ 0.16.0: carrierName, was "clemenceau"
    var rec = carrier_deck(self, opts);
    if (rec == nil) { self.last_landing = { outcome: "refused", why: "no carrier" };  return nil; }
    var cs = rec.cs;
    var f  = (opts["flaps"] != nil) ? opts["flaps"] : FLAPS_LANDING;
    var sp = flight_speeds(self, rec.elev_ft);
    var v  = opts["speed_mps"] or sp.vref;
    var bank = opts["bank_deg"] or CURVE_BANK_DEG;
    var m = {
        name: "curve", phase: "join", t: 0.0, rec: rec, f: f, v_app: v, aim: cs.aim_along_m,
        ref: carrier_ref(self, rec, cs.aim_along_m),
        R: v * v / (g * nav_tan(bank)), S: opts["final_m"] or CURVE_FINAL_M, D: opts["downwind_m"] or CURVE_DOWNWIND_M,
        glide: opts["glide_deg"] or CURVE_GLIDE_DEG, land_glide: opts["land_glide_deg"] or CARRIER_GLIDE_DEG,
        log_t: -99.0, monitor_rows: opts["monitor_rows"], update: update_curve
    };
    m.s_arc = m.S + math.pi * m.R;
    self.turn_rate_max_dps = g * nav_tan(math.min(CURVE_MAX_BANK_DEG, self.perf.max_bank_angle)) / v * R2D;   # the heading law's limit, cleared at the end
    print(sprintf("Curve phase 0: carrier %s heading %.0f at %.0f kt, landing course %.0f; approach %.1f m/s, flaps %.2f; arc radius %.0f m at %.0f deg bank, final %.0f m, downwind %.0f m; %.0f ft above the deck at the arc's start",
                  cs.name, rec.ship_hdg, rec.ship_kt, rec.heading, v, f, m.R, bank, m.S, m.D, curve_height_ft(m, m.s_arc)));
    self.flaps_cmd = f;  self.gear_cmd = 1.0;
    self.runway = rec;
    self.last_landing = nil;  self.ramp_strike = 0;
    self.manoeuvre = m;
    return m;
};

var update_curve = func(self, dt) {
    var m = self.manoeuvre;
    m.t += dt;
    var rec = m.rec;
    carrier_follow_deck(self, rec);
    var pos = own_position(self);
    var tl  = reference_local(m.ref, sim_time(), pos.lat, pos.lon);
    if (tl == nil or m.t > CURVE_TIMEOUT_S) {
        print(sprintf("Curve: ABORT, %s", (tl == nil) ? "the deck reference is not valid" : "time limit"));
        self.last_landing = { outcome: "goaround", why: "curve: " ~ ((tl == nil) ? "reference lost" : "time limit") };
        self.tgt_altitude_ft = rec.elev_ft + LAND_GA_AGL_FT;  self.tgt_heading = self.hdg;  self.manoeuvre = nil;
        self.turn_rate_max_dps = nil;
        return;
    }
    var c  = wrap360(tl.hdg - rec.cs.angle_deg);
    var us = math.sin(c * D2R);  var uc = math.cos(c * D2R);
    var a  = -tl.e * us - tl.n * uc;
    var x  = -tl.e * uc + tl.n * us;
    var lo = curve_locate(m, a, x);
    var wa = wind_here(self);
    var ta = { vE: tl.vE - wa.e, vN: tl.vN - wa.n };
    var rvx = self.v_east - tl.vE;  var rvy = self.v_north - tl.vN;
    var vrel = math.max(math.sqrt(rvx * rvx + rvy * rvy), 10.0);
    var look = math.max(CURVE_LOOK_S * vrel, CURVE_LOOK_MIN_M);
    var tgt = nil;
#CLAUDE-    if (m.phase == "join") {
#CLAUDE-        if (lo.err < CURVE_JOIN_M and lo.s <= m.s_arc + m.D) { m.phase = "follow";  print(sprintf("Curve: on the path, %.0f m from the aim point along it", lo.s)); }
#CLAUDE-        else tgt = curve_point(m, m.s_arc + m.D);
#CLAUDE-    }
    #CLAUDE+ 0.17.2: the join. 0.17.0 joined wherever the aircraft came within CURVE_JOIN_M of the path, even flying against it: in Rob's FlightGear
    #CLAUDE+ test the Seafire, coming from LFML, met the arc head on and cut across it. Now it follows the path only where its track relative to the
    #CLAUDE+ deck is within CURVE_JOIN_ALIGN_DEG of the path's direction, and never straight onto the final. From astern it flies the run-in along
    #CLAUDE+ the landing course and breaks onto the downwind leg; from nearer or ahead it first flies astern, on the starboard side, out of the circuit.
    var a0 = -m.S + m.D;
    if (m.phase != "follow") {
        var tr = math.atan2(rvx * uc - rvy * us, rvx * us + rvy * uc);   # rad  track relative to the deck, from the landing course, to the right
        var p1 = curve_point(m, lo.s);  var p2 = curve_point(m, lo.s - 10.0);
        var aligned = math.abs(wrap180((tr - math.atan2(p2[1] - p1[1], p2[0] - p1[0])) * R2D)) < CURVE_JOIN_ALIGN_DEG;
        var was = m.phase;
        if (m.phase == "runin") {
            if (a >= a0) m.phase = (lo.err < CURVE_JOIN_M) ? "follow" : "astern";
        }
        elsif (lo.err < CURVE_JOIN_M and aligned and lo.seg != "final") m.phase = "follow";
        #CLAUDE+ 0.17.3: ahead of the ship, flying within CURVE_JOIN_ALIGN_DEG of the reverse course, it flies to the downwind leg and joins it there.
        #CLAUDE+ In 0.17.2 Rob's Seafire, 16 km south of a carrier steaming south and flying north, flew past it to 2.5 km astern, turned back
        #CLAUDE+ over the ship on the run-in and broke onto the downwind leg: a first pass over the deck at the downwind height, then the landing.
        elsif (m.phase != "astern" and a > -m.S + CURVE_DOWNWIND_JOIN_M and math.abs(wrap180(tr * R2D - 180.0)) < CURVE_JOIN_ALIGN_DEG) m.phase = "downwind";
        elsif (a < -m.S - CURVE_RUNIN_AFT_M) m.phase = "runin";
        elsif (m.phase == "join" or m.phase == "downwind") m.phase = "astern";   #CLAUDE~ 0.17.3: also from "downwind", if it passes the turn's start without joining
        if (m.phase != was) {
            m.log_t = -99.0;
            if (m.phase == "follow") print(sprintf("Curve: on the path, the %s, %.0f m from the aim point along it", lo.seg, lo.s));
            elsif (m.phase == "runin") print(sprintf("Curve: run-in along the landing course, %.0f m astern of the break, %.0f m to the side", a0 - a, x));
            elsif (m.phase == "downwind") print(sprintf("Curve: flying to the downwind leg, %.0f m ahead of the aim point, %.0f m to starboard of it", a, x + 2.0 * m.R));   #CLAUDE+ 0.17.3
            else print("Curve: flying astern of the ship to start the run-in");
        }
        if (m.phase == "runin")  tgt = [a + look, 0.0];
        if (m.phase == "astern") tgt = [-m.S - CURVE_RUNIN_AFT_M - 1000.0, 2.0 * m.R];
        if (m.phase == "downwind") tgt = [a - look, -2.0 * m.R];   #CLAUDE+ 0.17.3: a point on the downwind line, ahead of the aircraft
    }
    if (m.phase == "follow") tgt = curve_point(m, lo.s - look);
    var th = c + math.atan2(tgt[1] - x, tgt[0] - a) * R2D;   # track wanted relative to the deck
    var psi = wrap360(nav_crab(th * D2R, ta, math.max(air_vh(self), 10.0)) * R2D);
    #CLAUDE+ on the arc, the heading law's lag: it turns at 0.3 per second of heading error, so a steady left turn at vrel / R needs the command ahead,
    #CLAUDE+ or the aircraft drifts to the outside of the arc; CURVE_TURN_LEAD of the full lead, as the pursuit point already supplies part of it
#CLAUDE-    if (m.phase == "follow" and lo.seg == "arc") psi = wrap360(psi - CURVE_TURN_LEAD * (vrel / m.R) * R2D / CURVE_K_HDG);
    #CLAUDE~ 0.17.2: the break is a left turn of the same radius
    if (m.phase == "follow" and (lo.seg == "arc" or lo.seg == "break")) psi = wrap360(psi - CURVE_TURN_LEAD * (vrel / m.R) * R2D / CURVE_K_HDG);
    var h_path = curve_height_ft(m, lo.s);
    #CLAUDE+ the height commanded leads the path by CURVE_ALT_LEAD_S of travel along it: the height law, 0.1 per second, would otherwise lag a steady
    #CLAUDE+ descent by ten seconds of it, about 45 ft
    var h_cmd = curve_height_ft(m, lo.s - CURVE_ALT_LEAD_S * vrel);
    #CLAUDE+ 0.17.2: until it follows the path the aircraft holds the downwind height: 0.17.0 aimed at the height of the nearest point of the arc,
    #CLAUDE+ led by CURVE_ALT_LEAD_S, and flew the join 90 to 180 ft low. On the run-in it flies clean and faster, and slows before the break.
    var v_cmd = m.v_app;
    if (m.phase != "follow") {
        h_path = curve_height_ft(m, m.s_arc);  h_cmd = h_path;
        #CLAUDE~ 0.17.3: on the way to the downwind leg it slows CURVE_SLOW_M before the leg's start
        if ((m.phase == "runin" and a > a0 - CURVE_SLOW_M) or (m.phase == "downwind" and a < a0 + CURVE_SLOW_M)) { self.flaps_cmd = m.f;  self.gear_cmd = 1.0; }
        else { v_cmd = CURVE_RUNIN_SPEED * m.v_app;  self.flaps_cmd = 0.0;  self.gear_cmd = 0.0; }
    }
    else { self.flaps_cmd = m.f;  self.gear_cmd = 1.0; }
#CLAUDE-    nav_steer(self, psi, tl.alt_ft + h_cmd, dt, m.v_app);
#CLAUDE-    if (self.auto_throttle or 1) hold_speed(self, m.v_app);
    #CLAUDE+ 0.17.2: the turn rate limit at the speed flown, so the bank stays within CURVE_MAX_BANK_DEG on the faster run-in too
    self.turn_rate_max_dps = g * nav_tan(math.min(CURVE_MAX_BANK_DEG, self.perf.max_bank_angle)) / math.max(self.speed * kts_to_mps, m.v_app) * R2D;
    nav_steer(self, psi, tl.alt_ft + h_cmd, dt, v_cmd);   #CLAUDE~ 0.17.2: v_cmd, was m.v_app
    hold_speed(self, v_cmd);                              #CLAUDE~ 0.17.2: v_cmd; the test of auto_throttle or 1 was always true
    if (m.t - m.log_t >= 5.0) {
        m.log_t = m.t;
        #CLAUDE~ 0.17.2: on the run-in, the distance to the break and off the course line
        #CLAUDE+ 0.17.3: flying astern or to the downwind leg, where it is relative to the aim point; 0.17.2 named the nearest part of the path
        if (m.phase == "astern" or m.phase == "downwind")
            print(sprintf("Curve %s: %.0f m ahead of the aim point, %.0f m to starboard of the landing course, height %+.0f ft from the downwind height, heading %.0f for %.0f, bank %.0f, %.1f m/s",
                          m.phase, a, x, self.alt_ft - tl.alt_ft - h_path, self.hdg, psi, self.roll, self.speed * kts_to_mps));
        elsif (m.phase == "runin")
            print(sprintf("Curve run-in: %.0f m to the break, %.0f m off the course line, height %+.0f ft from the downwind height, heading %.0f for %.0f, bank %.0f, %.1f m/s",
                          a0 - a, x, self.alt_ft - tl.alt_ft - h_path, self.hdg, psi, self.roll, self.speed * kts_to_mps));
        else
        print(sprintf("Curve %s %s: %.0f m to the aim point, %.0f m off the path, height %+.0f ft from it, heading %.0f for %.0f, bank %.0f, %.1f m/s",
                      m.phase, lo.seg, lo.s, lo.err, self.alt_ft - tl.alt_ft - h_path, self.hdg, psi, self.roll, self.speed * kts_to_mps));
    }
    #CLAUDE+ at the start of the straight final the land manoeuvre takes over, for the glide into the deck, the touchdown and the wires
    if (m.phase == "follow" and lo.seg == "final" and lo.s <= m.S) {
        self.turn_rate_max_dps = nil;
        self.manoeuvre = nil;
        var dh = self.alt_ft - tl.alt_ft - curve_height_ft(m, lo.s);
        if (lo.err > CURVE_HANDOVER_XT_M or math.abs(dh) > CURVE_HANDOVER_DH_FT) {
            var why = sprintf("curve: not lined up at the start of the final, %.0f m off the centre line, %+.0f ft from the glide path", lo.err, dh);
            print("Curve: GO-AROUND, " ~ why);
            self.last_landing = { outcome: "goaround", why: why };
            self.tgt_altitude_ft = rec.elev_ft + LAND_GA_AGL_FT;  self.tgt_heading = c;  self.throttle = 1.0;
            return;
        }
        print(sprintf("Curve: rolled out on the final, %.0f m from the aim point, %.0f m off the centre line, %+.0f ft from the glide path; land takes over",
                      lo.s, lo.err, dh));
        var lm = start_land(self, { rec: rec, glide_deg: m.land_glide, speed_mps: m.v_app, flaps: m.f, flare: 0, force: 1 });
        if (lm == nil) self.last_landing = { outcome: "goaround", why: "curve: land refused" };
        else { lm.lookahead_s = CURVE_LAND_LOOKAHEAD_S;  lm.dh_gain = CURVE_LAND_DH_GAIN; }   #CLAUDE+ 0.17.2
    }
};

var run_flight_physics = func(mName) {
    var prof = fS.prof;
    var state = fS.state;
    var now   = state.tNode.getValue() or 0.0;
    var last  = state.time or now;                  # first call: dt = 0
    var dt_real = now - last;
    state.time  = now;
    state.dTime = dt_real;                          # for the monitor
    if (dt_real <= 0.0) return;                     # sim paused, or first call
    #CLAUDE+ 0.29.3: the time a frame longer than MAX_DT loses, counted for the manoeuvre, so that a race can say why its time differs from the wall clock's
    if (dt_real > MAX_DT and state.manoeuvre != nil) state.manoeuvre.clamped_s = (state.manoeuvre["clamped_s"] or 0.0) + dt_real - MAX_DT;
    dt_real = math.min(dt_real, MAX_DT);

    var t0 = prof.enable ? systime() : 0.0;

    var n = math.ceil(dt_real / MAX_SUBSTEP);
    var h = dt_real / n;
    var t_ctl = 0.0;
    var t_frc = 0.0;
    for (var i = 0; i < n; i += 1) {
        var a0 = prof.enable ? systime() : 0.0;
        if (state.manoeuvre != nil) {
            state.manoeuvre.update(state, h);
        } else {
            cruise(state, h);   #CLAUDE~ 0.3.0: was update_roll_target(state, h); update_pitch_target(state, h);
        }

        # 2. Orientation, 3. forces
        update_orientation(state, h);
        var a1 = prof.enable ? systime() : 0.0;
        update_force_physics(state, h);
        if (prof.enable) {
            t_ctl += a1 - a0;
            t_frc += systime() - a1;
        }
    }


    if (series.running) series_step(state, dt_real);   #CLAUDE+ 0.7.2: series runner (test code, see the end of the file); one flag test per tick when idle

    var throttleFactor = (contains(state.perf, "max_rpm")) ? state.perf.max_rpm : 0.0; 

    var t1 = prof.enable ? systime() : 0.0;

    # Push to the animation manager (rates are per second, from the last step)
    var anim = attributes[mName].controls["animation"];
    if (anim != nil and anim.isActive) {
        var o = canonical_euler(state);
        anim.dLat   = state.dLat;
        anim.dLon   = state.dLon;
        anim.dAlt   = state.dAlt;
#CLAUDE-        anim.dHdg   = state.dHdg;
#CLAUDE-        anim.dPitch = o.sgn * state.dPitch;
#CLAUDE-        anim.dRoll  = state.dRoll;
        var ar = anim_rates(state, o);                                 #CLAUDE~ 0.26.5: the frame rates, held at 0 near the vertical
        anim.dHdg = ar[0];  anim.dPitch = ar[1];  anim.dRoll = ar[2];
        anim.hdgNode.setDoubleValue(o.hdg);
        anim.pitchNode.setDoubleValue(o.pitch);
        anim.rollNode.setDoubleValue(o.roll);
        anim.altNode.setDoubleValue(state.alt_ft);
        anim.speedNode.setDoubleValue(state.speed);
#CLAUDE-        anim.engineNode.setDoubleValue(state.throttle * throttleFactor);
        #CLAUDE+ 0.18.2: the rpm node follows the throttle through a first-order lag of RPM_TAU_S, the engine and propeller's inertia, so the model's
        #CLAUDE+ propeller does not jump with the throttle; the physics still uses the throttle as it is
#CLAUDE-        var rpm_t = state.throttle * throttleFactor;
        var rpm_t = engine_rpm_target(state, throttleFactor);   #CLAUDE~ 0.18.3: a constant-speed propeller's rpm
        if (state["rpm_f"] == nil) state.rpm_f = rpm_t;
#CLAUDE-        else state.rpm_f += (1.0 - math.exp(-h / RPM_TAU_S)) * (rpm_t - state.rpm_f);
        else state.rpm_f += (1.0 - math.exp(-dt_real / RPM_TAU_S)) * (rpm_t - state.rpm_f);   #CLAUDE~ 0.18.3: dt_real, the tick; h is one substep
        anim.engineNode.setDoubleValue(state.rpm_f);
        anim.tLast = now;                           # re-base the animation clock: frames integrate from this tick
        #CLAUDE+ 0.8.2.5: the tick has just overwritten the orientation and height the animation manager extrapolated, so the hook gets the same values;
        #CLAUDE+ otherwise, in a frame where the tick ran after the animation update, the camera and the model disagreed by the extrapolation error
        if (anim["on_frame"] != nil)
            anim.on_frame(anim.latNode.getValue() or 0.0, anim.lonNode.getValue() or 0.0, state.alt_ft, o.hdg, o.pitch, o.roll);
    }

    if (prof.enable) {
        var t2 = systime();
        prof.add("control", t_ctl);
        prof.add("force", t_frc);
        prof.add("push", t2 - t1);
        prof.add("tick", t2 - t0);
    }
};




########################## animationManager ###########################
# Custom Animation Manager integrated into Flightgear

var animationManager = {
    register: func(myNodeName) {
        var ats = attributes[myNodeName];
        if (ats == nil) return;

        ats.controls = ats.controls or {};
        ats.controls.animation = {
            isActive: false,
            latNode: props.globals.getNode(myNodeName ~ "/position/latitude-deg", 1),
            lonNode: props.globals.getNode(myNodeName ~ "/position/longitude-deg", 1),
            altNode: props.globals.getNode(myNodeName ~ "/position/altitude-ft", 1),
            hdgNode: props.globals.getNode(myNodeName ~ "/orientation/true-heading-deg", 1),
            pitchNode: props.globals.getNode(myNodeName ~ "/orientation/pitch-deg", 1),
            rollNode: props.globals.getNode(myNodeName ~ "/orientation/roll-deg", 1),
            speedNode: props.globals.getNode(myNodeName ~ "/velocities/true-airspeed-kts", 1),
            engineNode: props.globals.getNode(modelName ~ "/engines/engine[0]/rpm", 1),

            tNode: props.globals.getNode("/sim/time/delta-sec", 1),         # this frame only
            clockNode: props.globals.getNode("/sim/time/elapsed-sec", 1),   # running sim time

            dLat: 0.0, dLon: 0.0, dAlt: 0.0,
            dHdg: 0.0, dPitch: 0.0, dRoll: 0.0,
            tLast: nil,
            frames: 0, missed: 0, maxDt: 0.0,
            on_frame: nil,   #CLAUDE+ 0.8.2.4: optional func(lat, lon, alt, hdg, pitch, roll), called each frame after the object has been moved
            timer: nil
        };

        var animData = ats.controls.animation;
        var callback = func { me.updateObject(myNodeName); };
        animData.timer = fsim_timer(0.0, callback);   #CLAUDE~ 0.17.0: fsim_timer, was maketimer
        animData.timer.simulatedTime = 1;
    },

    updateObject: func(myNodeName) {
        var prof = fS.prof;
        var ats = attributes[myNodeName];
        if (ats == nil or ats.damage == 1) {
            if (ats != nil and ats.damage == 1) me.stopObject(myNodeName);
            return;
        }

        var anim = ats.controls.animation;
        if (anim == nil or !anim.isActive) return;

        var t0 = prof.enable ? systime() : 0.0;

        # Own clock: elapsed sim time since this object was last advanced.
        var now = anim.clockNode.getValue() or 0.0;
        var last = anim.tLast;
        anim.tLast = now;
        if (last == nil) return;                    # first frame: just start the clock
        var dt = now - last;
        if (dt <= 0.0) return;                      # paused
        if (dt > 0.25) dt = 0.25;                   # after a hitch do not extrapolate far

        anim.frames += 1;
        if (dt > anim.maxDt) anim.maxDt = dt;
        var fd = anim.tNode.getValue() or 0.0;
        if (fd > 0.0 and dt > 1.5 * fd) anim.missed += 1;

        var lat = anim.latNode.getValue() or 0.0;
        var lon = anim.lonNode.getValue() or 0.0;
        var alt = anim.altNode.getValue() or 0.0;
        var hdg = anim.hdgNode.getValue() or 0.0;
        var pitch = anim.pitchNode.getValue() or 0.0; # Fetch current pitch
        var roll = anim.rollNode.getValue() or 0.0;   # Fetch current roll

        var new_hdg = hdg + anim.dHdg * dt;
        if (new_hdg >= 360.0) new_hdg -= 360.0;
        else if (new_hdg < 0.0) new_hdg += 360.0;

        # Roll spans +/-180, so wrap it
        var new_roll = roll + anim.dRoll * dt;
        if (new_roll > 180.0) new_roll -= 360.0;
        else if (new_roll < -180.0) new_roll += 360.0;

        # Apply positional and orientational updates per frame
        anim.latNode.setDoubleValue(lat + anim.dLat * dt);
        anim.lonNode.setDoubleValue(lon + anim.dLon * dt);
        anim.altNode.setDoubleValue(alt + anim.dAlt * dt);
        anim.hdgNode.setDoubleValue(new_hdg);
        anim.pitchNode.setDoubleValue(pitch + anim.dPitch * dt);
        anim.rollNode.setDoubleValue(new_roll);        
        #CLAUDE+ 0.8.2.4: hook with the values just written, e.g. the chase camera proxy; the same frame, so the camera and the model move together
        if (anim.on_frame != nil)
            anim.on_frame(lat + anim.dLat * dt, lon + anim.dLon * dt, alt + anim.dAlt * dt, new_hdg, pitch + anim.dPitch * dt, new_roll);

        if (prof.enable) prof.add("anim", systime() - t0);
    },

    report: func(myNodeName) {
        var anim = attributes[myNodeName].controls.animation;
        print(sprintf("animation %s: %d frames, %d covered more than 1.5 frame-times, longest interval %.1f ms",
                      myNodeName, anim.frames, anim.missed, 1000.0 * anim.maxDt));
    },

    startObject: func(myNodeName) {
        var ats = attributes[myNodeName];
        if (ats != nil and ats.controls != nil and ats.controls.animation != nil) {
            ats.controls.animation.tLast = nil;     # restart the clock
            ats.controls.animation.isActive = true;
            ats.controls.animation.timer.start();
        }
    },

    stopObject: func(myNodeName) {
        var ats = attributes[myNodeName];
        if (ats != nil and ats.controls != nil and ats.controls.animation != nil) {
            ats.controls.animation.isActive = false;
            ats.controls.animation.timer.stop();
        }
    }
};


########################## Initialize aircraft ###########################
# Conventions assumed: world frame = East, North, Up (m/s).
# state.hdg   : degrees, clockwise from north (taken from velocity heading, i.e. zero sideslip)
# state.pitch : degrees, nose-up positive, angle of the aircraft AXIS above horizontal
# state.roll  : degrees, right-wing-down positive

# Loop manoeuvre. Relies on globals defined earlier: rho0, weight_N, C_D, C_L_vmax, CL_ALPHA,
# CL_MAX, g, D2R, R2D, kts_to_mps, m_per_deg_lat, m_per_deg_lon,
#
# state.hdg is the heading of the PLANE of flight
# (kept continuous through a loop). 
# state.pitch is the axis pitch in (-180, 180]: it runs
# straight through 90 degrees over the top. state.roll is in (-180, 180].



# 1. Performance Profile & Force Coefficients
var modelName = "/CL415";
#CLAUDE+ 0.17.0: switch_aircraft names the next aircraft here before it reloads fSim.nas
if (getprop("/fsim/switch/model-name") != nil) modelName = getprop("/fsim/switch/model-name");


###########################################################
# F-15C Eagle Performance Profile (Clean, Full Internal Fuel)
###########################################################

if (modelName == "/F15") {
#CLAUDE-    var modelPath = "/home/michael-wilkinson/.fgfs/fgdata_2024_1/AI/Aircraft/F-15/Models/F-15.xml";
    var modelPath = "AI/Aircraft/F-15/Models/F-15.xml";   #CLAUDE~ 0.22.3: relative to FG_ROOT, if fgdata_2024_1 is your FG_ROOT
    var perf_profile = {
        climb_rate: 40000.0,            # ft per min
        descent_rate: 30000.0,          # ft per min
        max_bank_angle: 90.0,           # deg
        max_roll_rate: 175.0,           # deg/sec
        max_pitch_angle: 90.0,          # deg
        max_pitch_rate: 20.0,           # deg/sec
        
        # Force-Vector Parameters
        mass_kg: 18800.0,
        wing_area_m2: 56.5,
        max_thrust_N: 58000.0 * lbf_to_N, # 2x Upgraded -229/GE engines
        max_speed_mps: 790.0 * kts_to_mps,
        thrust_speed_exp: ,

        max_pitch_rate_aero: 30.0, # 30 deg/s
        max_roll_rate_aero:  90.0, # deg/s
        n_max_pos: 6.0, # g factor
        n_max_neg: 3.5, 
        loop_entry_speed_mps: 220.0,   # m/s  entry speed for a loop (blank = 0.97 x max_speed_mps)   #CLAUDE~ 0.3.0: keeps the F-15 default it had before
        loop_n_bottom: 4.0,            # g    design load factor at the bottom of a loop (blank = min(5, 0.9 x n_max_pos))
        loop_min_top_ratio: ,         #      predicted loop top speed / 1 g stall speed below which a loop is refused (blank = 0.7)   #CLAUDE+ new optional key
        cruise_speed_mps: ,           # m/s  published cruise speed; default line-up speed (blank = the speed flown at the start)   #CLAUDE+ 0.7.4.2 new optional key
        flap_cl_mult: ,               #      lift multiplier with landing flap (blank = FLAP_CL_MULT, 1.35)   #CLAUDE+ 0.8.0 new optional key
        flap_cd0_mult: ,              #      zero-lift drag multiplier with landing flap and gear (blank = FLAP_CD0_MULT, 2.0)   #CLAUDE+ 0.8.0 new optional key
        flap_max_speed_mps: ,         # m/s  published flap limit speed (blank = 0.6 x max_speed_mps)   #CLAUDE+ 0.8.0 new optional key
        model_ground_offset_ft: ,     # ft   height of the 3D model origin above the wheels (blank = 0)   #CLAUDE+ 0.8.0 new optional key
        gear_cd0: ,                   #      zero-lift drag added with the gear down (blank = fixed or not modelled, in flap_cd0_mult)   #CLAUDE+ 0.11.0 new optional key
        gear_max_speed_mps: ,         # m/s  gear limit speed, extend and retract (blank = the flap limit speed)   #CLAUDE+ 0.11.0 new optional key
        ejector_thrust_N: ,           # N    exhaust ejector thrust at top speed, added with engine_power_kW (blank = 0)   #CLAUDE+ 0.11.1 new optional key
        aspect_ratio: ,               #      wing aspect ratio, span^2 / area (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        oswald_e: ,                   #      Oswald span efficiency, with aspect_ratio (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key

    };
}

#CLAUDE- ###########################################################
#CLAUDE- # Supermarine Spitfire Mk IX Performance Profile (Clean, Full Internal Fuel)
#CLAUDE- ###########################################################

#CLAUDE- elsif (modelName == "/spitfire") {
#CLAUDE-     var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/spitfireIIa-Bombable/Models/spitfire_model.xml";
#CLAUDE-     var perf_profile = {
#CLAUDE-         climb_rate: 4000.0,            # ft per min (~66.7 ft/sec, ~4,000 ft/min combat climb)
#CLAUDE-         descent_rate: 3000.0,          # ft per min (~500.0 ft/sec)
#CLAUDE-         max_bank_angle: 90.0,          # deg (Fully aerobatic fighter agility)
#CLAUDE-         max_roll_rate: 100.0,          # deg/sec (Brisk manual roll response)
#CLAUDE-         max_pitch_angle: 90.0,         # deg (Vertical loop capability)
#CLAUDE-         max_pitch_rate: 15.0,          # deg/sec
        
#CLAUDE-         # Force-Vector Parameters
#CLAUDE-         mass_kg: 3450.0,               # kg (Empty ~2,600 kg + ~850 kg internal fuel/ammo)
#CLAUDE-         wing_area_m2: 24.2,            # m^2 (Elliptical wing planform area)
#CLAUDE-         #CLAUDE+ 0.8.3 research, Spitfire LF IX, Merlin 66: 336 mph, 150.2 m/s, at sea level at +18 lb on BS.543, and climb 4620 ft/min there; at +25 lb,
#CLAUDE-         #CLAUDE+   JL.165 trial, 364 mph, 162.7 m/s, at 2,800 ft in MS gear, about 30 mph more than at +18 lb below full-throttle height.
#CLAUDE-         #CLAUDE+   Power at +18 lb about 1,590 hp, 1,186 kW, rated; at +25 lb about 2,000 hp, 1,490 kW, an estimate. The 300 kts here is 345 mph.
#CLAUDE-         #CLAUDE+ 0.8.3: max_thrust_N is the thrust at max_speed_mps, where thrust = drag, not the static thrust; the model's static thrust is max_thrust_N x 2.5^p
#CLAUDE-         max_thrust_N: 2800.0 * lbf_to_N,         # Equivalent propeller thrust (~12,000 N at combat speed)
#CLAUDE-         #CLAUDE- max_speed_mps: 300.0 * kts_to_mps, # Maximum low-altitude TAS (~300 kts at sea level / 500 ft ASL)
#CLAUDE-         max_speed_mps: 162.7,          #CLAUDE~ 0.8.3.1: 364 mph at 2,800 ft, JL.165 at +25 lb in MS gear, A&AEE Boscombe Down 1 Feb 1944
#CLAUDE-         thrust_speed_exp: ,
#CLAUDE-         engine_power_kW: ,            # kW   take-off power; max_thrust_N is derived from it (blank = use static_thrust_N or max_thrust_N)   #CLAUDE+ 0.8.3 new optional key
#CLAUDE-         static_thrust_N: ,            # N    published static thrust, used when engine_power_kW is blank   #CLAUDE+ 0.8.3 new optional key
#CLAUDE-         prop_eta: ,                   #      propeller efficiency at top speed, with engine_power_kW (blank = 0.8)   #CLAUDE+ 0.8.3 new optional key
#CLAUDE-         max_speed_alt_ft: 2800,       # ft   height max_speed_mps belongs to; converted to sea level at load (blank = 0)   #CLAUDE+ 0.8.3 new optional key   #CLAUDE~ 0.8.3.1: JL.165 trial height

#CLAUDE-         max_pitch_rate_aero: 30.0, # 30 deg/s
#CLAUDE-         max_roll_rate_aero:  90.0, # deg/s
#CLAUDE-         n_max_pos: 6.0, # g factor
#CLAUDE-         n_max_neg: 3.5,    
#CLAUDE-         loop_entry_speed_mps: ,        # m/s  entry speed for a loop (blank = 0.97 x max_speed_mps)   #CLAUDE+ new optional key
#CLAUDE-         loop_n_bottom: ,               # g    design load factor at the bottom of a loop (blank = min(5, 0.9 x n_max_pos))
#CLAUDE-         loop_min_top_ratio: ,         #      predicted loop top speed / 1 g stall speed below which a loop is refused (blank = 0.7)   #CLAUDE+ new optional key
#CLAUDE-         cruise_speed_mps: ,           # m/s  published cruise speed; default line-up speed (blank = the speed flown at the start)   #CLAUDE+ 0.7.4.2 new optional key
#CLAUDE-         flap_cl_mult: ,               #      lift multiplier with landing flap (blank = FLAP_CL_MULT, 1.35)   #CLAUDE+ 0.8.0 new optional key
#CLAUDE-         flap_cd0_mult: ,              #      zero-lift drag multiplier with landing flap and gear (blank = FLAP_CD0_MULT, 2.0)   #CLAUDE+ 0.8.0 new optional key
#CLAUDE-         flap_max_speed_mps: ,         # m/s  published flap limit speed (blank = 0.6 x max_speed_mps)   #CLAUDE+ 0.8.0 new optional key
#CLAUDE-         model_ground_offset_ft: ,     # ft   height of the 3D model origin above the wheels (blank = 0)   #CLAUDE+ 0.8.0 new optional key
#CLAUDE-         max_rpm: 3500,              # Merlin engine            

#CLAUDE-     };
#CLAUDE- }
###########################################################
# Supermarine Spitfire Mk XVI Performance Profile (Clean, Full Internal Fuel)
###########################################################

elsif (modelName == "/spitfireXVI") {
#CLAUDE-    var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/spitfireIIa-Bombable/Models/spitfire_model.xml";
    var modelPath = "../FGData/AI/Aircraft/spitfireIIa-Bombable/Models/spitfire_model.xml";   #CLAUDE~ 0.22.3: relative to fSim.nas in Bombable/Nasal
    var perf_profile = {
        climb_rate: 4745.0,            # ft per min (Max rate of climb at ~10,000 ft)
        descent_rate: 5000.0,          # ft per min (Standard steep tactical descent; max dive limit went much higher)
        max_bank_angle: 180.0,         # deg (Fully aerobatic fighter capable of sustained inverted flight)
        max_roll_rate: 175.0,          # deg/sec (Significantly enhanced at 200 mph due to clipped wing tips)
        max_pitch_angle: 180.0,        # deg (Full vertical looping and looping-maneuver capability)
        max_pitch_rate: 28.0,          # deg/sec (Highly sensitive, light elevator authority typical of late-mark Spitfires)
        
        # Force-Vector Parameters
        mass_kg: 3400.0,               # kg (Standard operational loaded combat weight)
        wing_area_m2: 21.46,           # m^2 (231 sq ft due to the clipped wing tips, down from the standard 22.48 m²)
        #CLAUDE+ 0.8.3 research: no clipped-wing XVI low-level trial found; the XVI's Merlin 266 is the Packard Merlin 66, so the LF IX figures apply.
        #CLAUDE+   At +18 lb: 336 mph, 150.2 m/s, at sea level, about 1,590 hp, 1,186 kW. At +25 lb: 364 mph, 162.7 m/s, at 2,800 ft, about 2,000 hp, 1,490 kW.
        #CLAUDE+   Worked at prop_eta 0.8, p 0.82: +25 lb gives max_thrust_N about 7,400, C_D0 0.021 and climb about 4,900 ft/min against 4,745 published;
        #CLAUDE+   +18 lb gives about 6,300, C_D0 0.020 and 3,700 ft/min. As loaded, 12000 N gives C_D0 0.037 and about 7,900 ft/min.
        #CLAUDE+ 0.8.3: max_thrust_N is the thrust at max_speed_mps, where thrust = drag, not the static thrust; the model's static thrust is max_thrust_N x 2.5^p
        max_thrust_N: 12000.0,         # N (Peak propeller thrust derived from the 1,720 hp Packard Merlin 266 engine)
        #CLAUDE- max_speed_mps: 154.2,          # m/s (Maximum level speed at sea level, equal to ~345 mph / 300 knots)
        max_speed_mps: 162.7,          #CLAUDE~ 0.8.3.1: 364 mph at 2,800 ft, JL.165 at +25 lb in MS gear, A&AEE Boscombe Down 1 Feb 1944
        thrust_speed_exp: 0.82,        #CLAUDE~ 0.8.2.1: was blank
        engine_power_kW: 1490,        # kW   take-off power; max_thrust_N is derived from it (blank = use static_thrust_N or max_thrust_N)   #CLAUDE+ 0.8.3 new optional key   #CLAUDE~ 0.8.3.2: Merlin 66 at +25 lb, about 2,000 hp
        static_thrust_N: ,            # N    published static thrust, used when engine_power_kW is blank   #CLAUDE+ 0.8.3 new optional key
        prop_eta: ,                   #      propeller efficiency at top speed, with engine_power_kW (blank = 0.8)   #CLAUDE+ 0.8.3 new optional key
        max_speed_alt_ft: 2800,       # ft   height max_speed_mps belongs to; converted to sea level at load (blank = 0)   #CLAUDE+ 0.8.3 new optional key   #CLAUDE~ 0.8.3.1: JL.165 trial height

        max_pitch_rate_aero: 35.0,     # deg/s (Maximum transient pitch rate before high-speed stall or G-lock limit)
        max_roll_rate_aero:  175.0,    # deg/s (Aerodynamic maximum roll rate achieved under optimal speed/airspeed pressures)
        n_max_pos: 6.0,                # g factor (Official design limit load factor for structural airframe integrity)
        n_max_neg: 3.5,
        loop_entry_speed_mps: ,        # m/s  entry speed for a loop (blank = 0.97 x max_speed_mps)   #CLAUDE+ new optional key
        loop_n_bottom: ,               # g    design load factor at the bottom of a loop (blank = min(5, 0.9 x n_max_pos))
        loop_min_top_ratio: ,         #      predicted loop top speed / 1 g stall speed below which a loop is refused (blank = 0.7)   #CLAUDE+ new optional key
        cruise_speed_mps: ,           # m/s  published cruise speed; default line-up speed (blank = the speed flown at the start)   #CLAUDE+ 0.7.4.2 new optional key
        flap_cl_mult: 1.24,               #      lift multiplier with landing flap (blank = FLAP_CL_MULT, 1.35)   #CLAUDE+ 0.8.0 new optional key
#CLAUDE-         flap_cd0_mult: 2.5,              #      zero-lift drag multiplier with landing flap and gear (blank = FLAP_CD0_MULT, 2.0)   #CLAUDE+ 0.8.0 new optional key
        flap_cd0_mult: 3.8,            #CLAUDE~ 0.11.0: flaps only, the gear is now gear_cd0. Rob's data: gear down 0.040-0.041, gear and 85 deg flaps 0.095-0.105,
                                       #CLAUDE+ so the flaps add about 0.060 to the clean 0.021: 1 + 0.060 / 0.021 = 3.8
        flap_max_speed_mps: 72,         # m/s  published flap limit speed (blank = 0.6 x max_speed_mps)   #CLAUDE+ 0.8.0 new optional key
        model_ground_offset_ft: 5.0,     # ft   height of the 3D model origin above the wheels (blank = 0)   #CLAUDE+ 0.8.0 new optional key
        gear_cd0: 0.019,              #      zero-lift drag added with the gear down (blank = fixed or not modelled, in flap_cd0_mult)   #CLAUDE+ 0.11.0 new optional key: Rob's data +0.018-0.019
        gear_max_speed_mps: 71.5,     # m/s  gear limit speed, extend and retract (blank = the flap limit speed)   #CLAUDE+ 0.11.0 new optional key: 160 mph
        ejector_thrust_N: ,           # N    exhaust ejector thrust at top speed, added with engine_power_kW (blank = 0)   #CLAUDE+ 0.11.1 new optional key
        aspect_ratio: ,               #      wing aspect ratio, span^2 / area (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        oswald_e: ,                   #      Oswald span efficiency, with aspect_ratio (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        max_rpm: 3500,              # Merlin engine            
                
    };
}

#CLAUDE+ 0.11.0 ###########################################################
#CLAUDE+ Supermarine Seafire F Mk III Performance Profile, for carrier landing
#CLAUDE+ ###########################################################
#CLAUDE+ From Rob's data: Merlin 55M, single-stage two-speed, 1,585 hp at low altitude; about 7,640 lb loaded; 359 mph at 5,000 ft; about 3,250 ft/min;
#CLAUDE+ wing 242 sq ft, not clipped; clean C_D0 0.0225-0.0235, gear +0.017-0.018, gear and 85 deg flaps 0.098-0.108. Keys without a Seafire figure
#CLAUDE+ keep the Spitfire XVI value: thrust_speed_exp, rates, load limits, flap lift, flap limit speed, ground offset. The 3D model is the Spitfire's
#CLAUDE+ until a Seafire model is chosen.
elsif (modelName == "/seafireIII") {
#CLAUDE-    var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/spitfireIIa-Bombable/Models/spitfire_model.xml";
#CLAUDE-    var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/seafireIII/Models/spitfire_model.xml";   #CLAUDE~ 0.18.3: the Seafire III's model, Rob
    var modelPath = "../FGData/AI/Aircraft/seafireIII/Models/spitfire_model.xml";   #CLAUDE~ 0.22.3: relative to fSim.nas in Bombable/Nasal
    var perf_profile = {
        climb_rate: 3250.0,            # ft per min   Rob's data, about 3,250
        descent_rate: 5000.0,          # ft per min   as the Spitfire XVI
        max_bank_angle: 180.0,         # deg
        max_roll_rate: 175.0,          # deg/sec      as the Spitfire XVI
        max_pitch_angle: 180.0,        # deg
        max_pitch_rate: 28.0,          # deg/sec      as the Spitfire XVI

        # Force-Vector Parameters
        mass_kg: 3279,               # kg   about 7,640 lb clean
        wing_area_m2: 22.48,           # m^2  242 sq ft, full-span folding wing
        max_thrust_N: ,                #      derived from engine_power_kW
#CLAUDE-        max_speed_mps: 157,          # m/s  352 mph at 5,500 ft from Official A&AEE Boscombe Down trials (and the Admiralty Pilot's Notes / The Seafire by David Brown)
        max_speed_mps: 148.0,        #CLAUDE~ 0.11.2: 331 mph at sea level, the speed of Rob's power balance. The model's density law gains only 2 percent from
                                     #CLAUDE+ sea level to 5,500 ft where the real aircraft gained 6 percent below its full-throttle height, so 352 mph at 5,500 ft
                                     #CLAUDE+ gave a sea-level 154.1 m/s and C_D0 0.0186
        thrust_speed_exp: 0.82,        #      as the Spitfire XVI
#CLAUDE-        engine_power_kW: 1081,         # kW   Merlin 55M, 1,450 hp at low altitude
        engine_power_kW: 1133,         #CLAUDE~ 0.11.2: kW, Merlin 55M 1,520 bhp at sea level and +18 lb, as in Rob's power balance
        static_thrust_N: ,             # N
        prop_eta: 0.82,                    #      blank = 0.8
#CLAUDE-        max_speed_alt_ft: 5500,        # ft   height max_speed_mps belongs to
        max_speed_alt_ft: 0,           #CLAUDE~ 0.11.2: ft, the sea-level speed above
        ejector_thrust_N: 600,            # N
        aspect_ratio: 5.61,            #CLAUDE+ 0.11.2: 36 ft 10 in span, 242 sq ft, from Rob's power balance
        oswald_e: 0.84,                #CLAUDE+ 0.11.2: from Rob's power balance

        max_pitch_rate_aero: 35.0,     # deg/s  as the Spitfire XVI
        max_roll_rate_aero:  175.0,    # deg/s  as the Spitfire XVI
        n_max_pos: 6.0,                # g      as the Spitfire XVI
        n_max_neg: 3.5,
        loop_entry_speed_mps: ,
        loop_n_bottom: ,
        loop_min_top_ratio: ,
        cruise_speed_mps: ,
        flap_cl_mult: 1.24,            #      as the Spitfire XVI
        flap_cd0_mult: 3.8,            #      flaps only: (0.103 - 0.041) / 0.022 + 1 from Rob's data
        flap_max_speed_mps: 72,        # m/s  as the Spitfire XVI
        model_ground_offset_ft: 5.0,   # ft   as the Spitfire XVI
        gear_cd0: 0.019,               #      Rob: about +0.019 for both variants; his data gives +0.017-0.018 for the Seafire
        gear_max_speed_mps: 71.5,      # m/s  160 mph
        max_rpm: 3000,                 #      Merlin 55M
    };
}

elsif (modelName == "/fkdr1") {
#CLAUDE-    var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/fkdr1-Bombable/Models/dr1.xml";
    var modelPath = "../FGData/AI/Aircraft/fkdr1-Bombable/Models/dr1.xml";   #CLAUDE~ 0.22.3: relative to fSim.nas in Bombable/Nasal
    var perf_profile = {
        fixed_pitch_prop: 1,           #      #CLAUDE+ 0.18.3: no governor: the rotary engine's rpm follows its throttle and blip switch
        # https://www.gruppofalchi.com/files/Profile-Publications-Aircraft-055---Fokker-DR-1.pdf
        climb_rate: 1078.4,            # ft per min (Max rate of climb ~5.7 m/s)
        descent_rate: 3500.0,          # ft per min (Typical WWI combat dive limit)
        max_bank_angle: 180.0,         # deg (Fully aerobatic maneuverability)
        max_roll_rate: 90.0,           # deg/sec (Moderate aileron authority via interplane struts/warp characteristics)
        max_pitch_angle: 180.0,        # deg (Full loop capability)
        max_pitch_rate: 20.0,          # deg/sec (Highly responsive pitch control due to short tail moment)
        
        # Force-Vector Parameters
        mass_kg: 586.0,                # kg (Standard operational gross weight, pilot, fuel, military load)
        wing_area_m2: 17.48,           # m^2 (Combined area across all three wings, ~201 sq ft)
        #CLAUDE+ 0.8.3 research: Fokker F.I/Dr.I 185 km/h, 51.4 m/s, at sea level and 166 km/h at 4,000 m; other sources give 178 km/h at sea level.
        #CLAUDE+   Oberursel Ur.II 110 hp, 82 kW, rated at 1,000 m, about 119 hp at sea level for take-off. With 82 kW and prop_eta 0.7, p 0.82:
        #CLAUDE+   max_thrust_N about 1,100, C_D0 0.036, climb about 1,140 ft/min against 1,078. As loaded, p 0, C_D0 is 0.064.
        #CLAUDE+ 0.8.3: max_thrust_N is the thrust at max_speed_mps, where thrust = drag, not the static thrust; the model's static thrust is max_thrust_N x 2.5^p
        max_thrust_N: 1900.0,          # N (Climb Thrust ~60–70 mph / 100–110 km/h, full throttle for the 110 hp Oberursel Ur.II rotary engine)
        max_speed_mps: 51.4,           # m/s (Maximum level speed, ~110–115 mph / 97–100 knots)
        thrust_speed_exp: ,
        engine_power_kW: ,            # kW   take-off power; max_thrust_N is derived from it (blank = use static_thrust_N or max_thrust_N)   #CLAUDE+ 0.8.3 new optional key
        static_thrust_N: ,            # N    published static thrust, used when engine_power_kW is blank   #CLAUDE+ 0.8.3 new optional key
        prop_eta: ,                   #      propeller efficiency at top speed, with engine_power_kW (blank = 0.8)   #CLAUDE+ 0.8.3 new optional key
        max_speed_alt_ft: ,           # ft   height max_speed_mps belongs to; converted to sea level at load (blank = 0)   #CLAUDE+ 0.8.3 new optional key

        max_pitch_rate_aero: 25.0,     # deg/s (Transient aerodynamic pitch limit)
        max_roll_rate_aero:  90.0,     # deg/s (Maximum aerodynamic roll rate)
        n_max_pos: 5.0,                # g factor (WWI structural design limit load factor)
        n_max_neg: 2.5,
        loop_entry_speed_mps: ,        # m/s  entry speed for a loop (blank = 0.97 x max_speed_mps)   #CLAUDE+ new optional key
        loop_n_bottom: ,               # g    design load factor at the bottom of a loop (blank = min(5, 0.9 x n_max_pos))
        loop_min_top_ratio: ,         #      predicted loop top speed / 1 g stall speed below which a loop is refused (blank = 0.7)   #CLAUDE+ new optional key
        cruise_speed_mps: ,           # m/s  published cruise speed; default line-up speed (blank = the speed flown at the start)   #CLAUDE+ 0.7.4.2 new optional key
        flap_cl_mult: ,               #      lift multiplier with landing flap (blank = FLAP_CL_MULT, 1.35)   #CLAUDE+ 0.8.0 new optional key
        flap_cd0_mult: ,              #      zero-lift drag multiplier with landing flap and gear (blank = FLAP_CD0_MULT, 2.0)   #CLAUDE+ 0.8.0 new optional key
        flap_max_speed_mps: ,         # m/s  published flap limit speed (blank = 0.6 x max_speed_mps)   #CLAUDE+ 0.8.0 new optional key
        model_ground_offset_ft: ,     # ft   height of the 3D model origin above the wheels (blank = 0)   #CLAUDE+ 0.8.0 new optional key
        gear_cd0: ,                   #      zero-lift drag added with the gear down (blank = fixed or not modelled, in flap_cd0_mult)   #CLAUDE+ 0.11.0 new optional key
        gear_max_speed_mps: ,         # m/s  gear limit speed, extend and retract (blank = the flap limit speed)   #CLAUDE+ 0.11.0 new optional key
        ejector_thrust_N: ,           # N    exhaust ejector thrust at top speed, added with engine_power_kW (blank = 0)   #CLAUDE+ 0.11.1 new optional key
        aspect_ratio: ,               #      wing aspect ratio, span^2 / area (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        oswald_e: ,                   #      Oswald span efficiency, with aspect_ratio (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        max_rpm: 1200,                 # engine (Typical maximum RPM for the Oberursel Ur.II rotary engine)
                    
    };
}

elsif (modelName == "/a6m5") {
    # The A6M5b (Model 52b Otsu) presents a contrast to the late-mark Spitfire XVI. 
    # Where the Spitfire rely on sheer power (1,700+ hp Rolls-Royce Merlin 66) and high-speed elevator authority, 
    # the A6M5b relies on low wing loading, a light airframe, and lower power (~1,130 hp Nakajima Sakae 21 engine).
    # The key aerodynamic hallmark of the Zero—its extreme low-speed roll authority and high-speed aileron stiffening—
    # needs careful representation in your flight dynamics model. 
    # At airspeeds above ~200 kts (100 m/s), the Zero’s mechanical ailerons stiffened drastically, 
    # dropping its roll rate from top-tier agility to a sluggish rate.

#CLAUDE-    var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/A6M5-Bombable/Models/a6m5b-green-fSim.xml";
    var modelPath = "../FGData/AI/Aircraft/A6M5-Bombable/Models/a6m5b-green-fSim.xml";   #CLAUDE~ 0.22.3: relative to fSim.nas in Bombable/Nasal
    var perf_profile = {
        climb_rate: 3100.0,           # ft/min (Max initial rate of climb near sea level; ~15.7 m/s)
        descent_rate: 4500.0,         # ft/min (Standard operational descent; max dive IAS limit was 740 km/h / 400 kts)
        max_bank_angle: 180.0,        # deg (Fully aerobatic, though inverted fuel supply limits sustained inverted flight)
        max_roll_rate: 135.0,         # deg/sec (Peak roll rate at low IAS (~130–150 kts); stiffens severely above 200 kts)
        max_pitch_angle: 180.0,       # deg (Full vertical loop capability)
        max_pitch_rate: 22.0,         # deg/sec (Light, highly responsive elevator at low/medium speeds)
        
        # Force-Vector Parameters
        mass_kg: 2730.0,              # kg (Normal combat loaded weight; significantly lighter than Spitfire's 3,400 kg)
        wing_area_m2: 21.30,          # m^2 (Redesigned non-folding clipped wing for the Model 52 series)
        #CLAUDE+ 0.8.3 research: the 565 km/h is at 6,000 m, too high for the model. No sea-level figure for the A6M5 found. The captured A6M2 flew
        #CLAUDE+   270 mph at sea level against 326 mph at 16,000 ft, a ratio of 0.83; the same ratio gives about 470 km/h, 130 m/s, an estimate.
        #CLAUDE+   Sakae 21: 1,130 hp, 843 kW, for take-off, 1,100 hp at 9,350 ft. At 130 m/s, prop_eta 0.8, p 0.85: max_thrust_N about 5,200,
        #CLAUDE+   C_D0 about 0.021, climb about 3,300 ft/min against 3,100. As loaded, 9500 N at 156.9 m/s gives about 8,300 ft/min.
        #CLAUDE+ 0.8.3: max_thrust_N is the thrust at max_speed_mps, where thrust = drag, not the static thrust; the model's static thrust is max_thrust_N x 2.5^p
        max_thrust_N: 9500.0,         # N (Peak propeller static thrust from the 1,130 hp Nakajima Sakae 21 engine)
        #CLAUDE- max_speed_mps: 156.9,         # m/s (565 km/h / 305 kts max level speed at rated altitude of 6,000 m / 19,680 ft)
        max_speed_mps: 131.2,         #CLAUDE~ 0.8.3.4: about 293.5 mph at sea level, Eglin TAIC Report No. 38, captured A6M5 below factory condition
        thrust_speed_exp: 0.85,       # Exponent for propeller thrust decay with forward velocity (typical fixed-pitch/constant-speed prop curve)
        engine_power_kW: 843,         # kW   take-off power; max_thrust_N is derived from it (blank = use static_thrust_N or max_thrust_N)   #CLAUDE+ 0.8.3 new optional key   #CLAUDE~ 0.8.3.4: Sakae 21 1,130 hp at 2,750 rpm and +300 mmHg
        static_thrust_N: ,            # N    published static thrust, used when engine_power_kW is blank   #CLAUDE+ 0.8.3 new optional key
        prop_eta: ,                   #      propeller efficiency at top speed, with engine_power_kW (blank = 0.8)   #CLAUDE+ 0.8.3 new optional key
        max_speed_alt_ft: ,           # ft   height max_speed_mps belongs to; converted to sea level at load (blank = 0)   #CLAUDE+ 0.8.3 new optional key

        max_pitch_rate_aero: 30.0,    # deg/s (Instantaneous pitch rate at low IAS before accelerated stall)
        max_roll_rate_aero: 135.0,    # deg/s (Peak aerodynamic roll rate; note severe aeroelastic/stiffening penalty at VNE)
        n_max_pos: 7.0,               # g factor (A6M5 reinforced wing skin increased safe load factor over early A6M2)
        n_max_neg: 3.5,               # g factor
        loop_entry_speed_mps: ,        # m/s  entry speed for a loop (blank = 0.97 x max_speed_mps)   #CLAUDE+ new optional key
        loop_n_bottom: ,               # g    design load factor at the bottom of a loop (blank = min(5, 0.9 x n_max_pos))
        loop_min_top_ratio: ,         #      predicted loop top speed / 1 g stall speed below which a loop is refused (blank = 0.7)   #CLAUDE+ new optional key
        cruise_speed_mps: ,           # m/s  published cruise speed; default line-up speed (blank = the speed flown at the start)   #CLAUDE+ 0.7.4.2 new optional key
        flap_cl_mult: ,               #      lift multiplier with landing flap (blank = FLAP_CL_MULT, 1.35)   #CLAUDE+ 0.8.0 new optional key
        flap_cd0_mult: ,              #      zero-lift drag multiplier with landing flap and gear (blank = FLAP_CD0_MULT, 2.0)   #CLAUDE+ 0.8.0 new optional key
        flap_max_speed_mps: ,         # m/s  published flap limit speed (blank = 0.6 x max_speed_mps)   #CLAUDE+ 0.8.0 new optional key
        model_ground_offset_ft: ,     # ft   height of the 3D model origin above the wheels (blank = 0)   #CLAUDE+ 0.8.0 new optional key
        gear_cd0: ,                   #      zero-lift drag added with the gear down (blank = fixed or not modelled, in flap_cd0_mult)   #CLAUDE+ 0.11.0 new optional key
        gear_max_speed_mps: ,         # m/s  gear limit speed, extend and retract (blank = the flap limit speed)   #CLAUDE+ 0.11.0 new optional key
        ejector_thrust_N: ,           # N    exhaust ejector thrust at top speed, added with engine_power_kW (blank = 0)   #CLAUDE+ 0.11.1 new optional key
        aspect_ratio: ,               #      wing aspect ratio, span^2 / area (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        oswald_e: ,                   #      Oswald span efficiency, with aspect_ratio (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        max_rpm: 2750,                # RPM (Redline for the Sakae 21 two-stage supercharged radial engine)
    };
}

elsif (modelName == "/ju87") {

#CLAUDE-    var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/Ju87/Models/ju87.xml";
    var modelPath = "../FGData/AI/Aircraft/Ju87/Models/ju87.xml";   #CLAUDE~ 0.22.3: relative to fSim.nas in Bombable/Nasal
    var perf_profile = {
        climb_rate: 1450.0,           # ft/min (Max initial rate of climb near sea level; ~7.4 m/s)
        descent_rate: 5500.0,         # ft/min (Steep dive operational descent; terminal dive velocity ~550-600 km/h with dive brakes)
        max_bank_angle: 180.0,        # deg (Fully aerobatic within structural and fuel feed limits)
        max_roll_rate: 75.0,          # deg/sec (Sluggish roll rate due to high span and heavy fabric-covered ailerons)
        max_pitch_angle: 180.0,       # deg (Full vertical loop capability)
        max_pitch_rate: 18.0,         # deg/sec (Responsive elevator at low/medium speeds, stiffening in high-speed dives)
        
        # Force-Vector Parameters
        mass_kg: 4320.0,              # kg (Normal combat loaded weight for Ju 87B-2)
        wing_area_m2: 31.90,          # m^2 (Large inverted gull wing providing low wing loading and stable low-speed handling)
        #CLAUDE+ 0.8.3 research: the 390 km/h is at 4,400 m. A maximum of 340 km/h, 94.4 m/s, near ground level is quoted for the Ju 87 B.
        #CLAUDE+   Jumo 211Da: 1,200 PS, 883 kW, for take-off, 1 minute; 1,020 PS for 5 minutes. At 94.4 m/s, 883 kW, prop_eta 0.8, p 0.85: max_thrust_N
        #CLAUDE+   about 7,500, C_D0 0.038, climb about 1,800 ft/min against 1,450; the 5 minute power brings it nearer. As loaded the climb matches.
        #CLAUDE+ 0.8.3: max_thrust_N is the thrust at max_speed_mps, where thrust = drag, not the static thrust; the model's static thrust is max_thrust_N x 2.5^p
        max_thrust_N: 5200.0,         # N (Static thrust from the Junkers Jumo 211D liquid-cooled V12 engine, ~1,200 PS)
        #CLAUDE- max_speed_mps: 108.3,         # m/s (390 km/h / 210 kts max level speed at rated altitude of 4,400 m / 14,400 ft)
        max_speed_mps: 95.6,          #CLAUDE~ 0.8.3.5: 344 km/h at sea level, Kennblatt and Rechlin B-1/B-2 range 338-350 km/h
        thrust_speed_exp: 0.85,       # Exponent for propeller thrust decay with forward velocity
        engine_power_kW: 883,         # kW   take-off power; max_thrust_N is derived from it (blank = use static_thrust_N or max_thrust_N)   #CLAUDE+ 0.8.3 new optional key   #CLAUDE~ 0.8.3.5: Jumo 211Da 1,200 PS for take-off at 1.35 ata
        static_thrust_N: ,            # N    published static thrust, used when engine_power_kW is blank   #CLAUDE+ 0.8.3 new optional key
        prop_eta: 0.75,               #      propeller efficiency at top speed, with engine_power_kW (blank = 0.8)   #CLAUDE+ 0.8.3 new optional key   #CLAUDE~ 0.8.3.5: fits C_D0 0.034 and the Kennblatt 3,000 m in 8.8 min
        max_speed_alt_ft: ,           # ft   height max_speed_mps belongs to; converted to sea level at load (blank = 0)   #CLAUDE+ 0.8.3 new optional key

        max_pitch_rate_aero: 22.0,    # deg/s (Instantaneous pitch rate before G-limiting during dive recovery)
        max_roll_rate_aero: 75.0,     # deg/s (Aerodynamic roll rate; limited by heavy wing inertia and aileron control forces)
        n_max_pos: 7.0,               # g factor (Robust structural limit designed to handle violent 6g–7g dive pullouts)
        n_max_neg: 3.0,               # g factor
        loop_entry_speed_mps: ,       # m/s  entry speed for a loop (blank = 0.97 x max_speed_mps)   #CLAUDE+ new optional key
        loop_n_bottom: ,              # g    design load factor at the bottom of a loop (blank = min(5, 0.9 x n_max_pos))
        loop_min_top_ratio: 0.5,      # predicted loop top speed / 1 g stall speed below which a loop is refused (blank = 0.7)   #CLAUDE+ new optional key
        cruise_speed_mps: ,           # m/s  published cruise speed; default line-up speed (blank = the speed flown at the start)   #CLAUDE+ 0.7.4.2 new optional key
        flap_cl_mult: ,               #      lift multiplier with landing flap (blank = FLAP_CL_MULT, 1.35)   #CLAUDE+ 0.8.0 new optional key
        flap_cd0_mult: ,              #      zero-lift drag multiplier with landing flap and gear (blank = FLAP_CD0_MULT, 2.0)   #CLAUDE+ 0.8.0 new optional key
        flap_max_speed_mps: ,         # m/s  published flap limit speed (blank = 0.6 x max_speed_mps)   #CLAUDE+ 0.8.0 new optional key
#CLAUDE-        model_ground_offset_ft: ,     # ft   height of the 3D model origin above the wheels (blank = 0)   #CLAUDE+ 0.8.0 new optional key
        model_ground_offset_ft: 2.0 * 3.3,   #CLAUDE~ 0.11.3: ft, Rob: 2.0 m, the model origin above the wheels, from the Clemenceau landing
        gear_cd0: ,                   #      zero-lift drag added with the gear down (blank = fixed or not modelled, in flap_cd0_mult)   #CLAUDE+ 0.11.0 new optional key
        gear_max_speed_mps: ,         # m/s  gear limit speed, extend and retract (blank = the flap limit speed)   #CLAUDE+ 0.11.0 new optional key
        ejector_thrust_N: ,           # N    exhaust ejector thrust at top speed, added with engine_power_kW (blank = 0)   #CLAUDE+ 0.11.1 new optional key
        aspect_ratio: ,               #      wing aspect ratio, span^2 / area (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        oswald_e: ,                   #      Oswald span efficiency, with aspect_ratio (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        terminal_speed_mps: 159.7,    # m/s  575 km/h terminal dive speed with dive brakes out, sea level, vertical   #CLAUDE+ 0.6.0 new optional key: enables start_dive
        max_rpm: 2400,                # RPM (Rated combat redline for the Jumo 211 inverted V12 engine)
    };
}

elsif (modelName == "/bf109g14") {

#CLAUDE-    var modelPath = "/home/michael-wilkinson/Desktop/Bombable 5.0/Bombable/FGData/AI/Aircraft/BF109G14_late_war/Models/bf109g14_new.xml";
    var modelPath = "../FGData/AI/Aircraft/BF109G14_late_war/Models/bf109g14_new.xml";   #CLAUDE~ 0.22.3: relative to fSim.nas in Bombable/Nasal
    var perf_profile = {
        climb_rate: 3770.0,            # ft per min (~19.2 m/s max initial rate of climb near sea level under emergency boost)
        descent_rate: 6000.0,          # ft per min (High-speed tactical push-over; VNE dive limit reached rapidly up to 850 km/h IAS)
        max_bank_angle: 180.0,         # deg (Fully aerobatic, though inverted fuel supply/carburetor float limits negative-G maneuvers)
        max_roll_rate: 120.0,          # deg/sec (Good low-to-medium speed roll authority via Frise ailerons, but stiffens severely at high IAS)
        max_pitch_angle: 180.0,        # deg (Full vertical loop capability, excels in vertical energy retention/zoom climbs)
        max_pitch_rate: 22.0,          # deg/sec (Heavier elevator control forces at high speeds due to rigid stabilizer linkage)
        
        # Force-Vector Parameters
        mass_kg: 3266.0,               # kg (Standard operational combat weight with full internal fuel and MW-50 system)
        wing_area_m2: 16.10,           # m^2 (Compact, highly loaded wing area yielding ~173 sq ft)
        #CLAUDE+ 0.8.3 research: the 668 km/h is at about 5,500 m, too high for the model. Bf 109 G-14 with MW-50 at 1.7 ata: 568 km/h, 157.8 m/s,
        #CLAUDE+   at sea level; G-14/AS 560 km/h. DB 605AM: 1,800 PS, 1,324 kW, for take-off with MW-50. At 157.8 m/s, prop_eta 0.8, p 0.82: max_thrust_N
        #CLAUDE+   about 6,700, C_D0 0.026, climb about 4,300 ft/min against 3,770. As loaded, 11500 N at 185.5 m/s gives about 9,500 ft/min.
        #CLAUDE+ 0.8.3: max_thrust_N is the thrust at max_speed_mps, where thrust = drag, not the static thrust; the model's static thrust is max_thrust_N x 2.5^p
        max_thrust_N: 11500.0,         # N (Peak static propeller thrust derived from the 1,800 hp DB 605AM emergency power rating)
        #CLAUDE- max_speed_mps: 185.5,          # m/s (Maximum true air speed at altitude, equal to ~668 km/h / 360 knots at ~5,500 m with MW-50)
        max_speed_mps: 157.8,          #CLAUDE~ 0.8.3.3: 568 km/h at sea level with MW-50 at 1.7 ata
        thrust_speed_exp: 0.82,        # Exponent for Daimler-Benz constant-speed variable pitch propeller efficiency curve
        engine_power_kW: 1324,        # kW   take-off power; max_thrust_N is derived from it (blank = use static_thrust_N or max_thrust_N)   #CLAUDE+ 0.8.3 new optional key   #CLAUDE~ 0.8.3.3: DB 605AM 1,800 PS for take-off
        static_thrust_N: ,            # N    published static thrust, used when engine_power_kW is blank   #CLAUDE+ 0.8.3 new optional key
        prop_eta: ,                   #      propeller efficiency at top speed, with engine_power_kW (blank = 0.8)   #CLAUDE+ 0.8.3 new optional key
        max_speed_alt_ft: ,           # ft   height max_speed_mps belongs to; converted to sea level at load (blank = 0)   #CLAUDE+ 0.8.3 new optional key

        max_pitch_rate_aero: 28.0,     # deg/s (Transient pitch rate limit before compressibility or high elevator hinge moments)
        max_roll_rate_aero:  120.0,    # deg/s (Aerodynamic maximum roll rate achieved under optimal dynamic pressure windows)
        n_max_pos: 7.0,                # g factor (Sturdy structural design load factor favored by German operational criteria)
        n_max_neg: 3.0,                # g factor
        loop_entry_speed_mps: ,        # m/s  entry speed for a loop (blank = 0.97 x max_speed_mps)   #CLAUDE+ new optional key
        loop_n_bottom: ,               # g    design load factor at the bottom of a loop (blank = min(5, 0.9 x n_max_pos))
        loop_min_top_ratio: ,         #      predicted loop top speed / 1 g stall speed below which a loop is refused (blank = 0.7)   #CLAUDE+ new optional key
        cruise_speed_mps: ,           # m/s  published cruise speed; default line-up speed (blank = the speed flown at the start)   #CLAUDE+ 0.7.4.2 new optional key
        flap_cl_mult: ,               #      lift multiplier with landing flap (blank = FLAP_CL_MULT, 1.35)   #CLAUDE+ 0.8.0 new optional key
        flap_cd0_mult: ,              #      zero-lift drag multiplier with landing flap and gear (blank = FLAP_CD0_MULT, 2.0)   #CLAUDE+ 0.8.0 new optional key
        flap_max_speed_mps: ,         # m/s  published flap limit speed (blank = 0.6 x max_speed_mps)   #CLAUDE+ 0.8.0 new optional key
        model_ground_offset_ft: ,     # ft   height of the 3D model origin above the wheels (blank = 0)   #CLAUDE+ 0.8.0 new optional key
        gear_cd0: ,                   #      zero-lift drag added with the gear down (blank = fixed or not modelled, in flap_cd0_mult)   #CLAUDE+ 0.11.0 new optional key
        gear_max_speed_mps: ,         # m/s  gear limit speed, extend and retract (blank = the flap limit speed)   #CLAUDE+ 0.11.0 new optional key
        ejector_thrust_N: ,           # N    exhaust ejector thrust at top speed, added with engine_power_kW (blank = 0)   #CLAUDE+ 0.11.1 new optional key
        aspect_ratio: ,               #      wing aspect ratio, span^2 / area (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        oswald_e: ,                   #      Oswald span efficiency, with aspect_ratio (blank: K_IND 0.09)   #CLAUDE+ 0.11.2 new optional key
        max_rpm: 2800,                 # RPM (Redline for the DB 605AM engine under 1.7 ata emergency MW-50 boost)
    };
}


#CLAUDE+ 0.23.0 ###########################################################
#CLAUDE+ de Havilland DH.98 Mosquito FB Mk VI Performance Profile, for fast low-level flying over a course
#CLAUDE+ ###########################################################
#CLAUDE+ Sources, public: span 54 ft 2 in, 16.52 m, wing 454 sq ft, 42.18 m^2 (common to the land-based marks); FB VI empty about 14,300 lb, normal
#CLAUDE+ loaded 20,600 lb, 9,344 kg, maximum 22,300 lb. Two Merlin 25, two-speed single-stage, low altitude rated: 1,620 hp each for take-off at
#CLAUDE+ 3,000 rpm and +18 lb, about 1,500 hp at 9,500 ft. Pilot's Notes A.P. 2019E (1950): +18 lb 3,000 rpm take-off and combat; +9 lb 2,850 rpm
#CLAUDE+ climb. A&AEE trial of FB VI HX809, with saxophone exhaust ducts and flame-damper shrouds: 332 mph at sea level at +18 lb, 354 mph at
#CLAUDE+ +23.9 lb (from 150 octane trials). The often quoted top speed, 378-380 mph at about 13,000 ft, is above the low-level band this profile
#CLAUDE+ is for, so max_speed_mps is the sea-level figure at +18 lb. Initial climb about 1,870 ft/min at +9 lb.
#CLAUDE+ Not found in public sources, so estimated and marked: roll and pitch rates, load limits, flap limit speed, Oswald factor, gear drag,
#CLAUDE+ ground offset. Simulators give +8 g; 6 g is used. The Pilot's Notes allow aerobatics.
#CLAUDE+ modelPath: set it to a Mosquito model you have; fSim warns at load if it resolves a path to no file.
elsif (modelName == "/mosquitoFBVI") {
#CLAUDE-    var modelPath = "../FGData/AI/Aircraft/Mosquito/Models/mosquito.xml";   #CLAUDE+ placeholder: no Mosquito model chosen yet
    var modelPath = "../FGData/AI/Aircraft/MosquitoFB6/Models/Mosquito-FB6-fSim.xml";   #CLAUDE~ 0.28.5: Rob's Mosquito FB.VI model
    var perf_profile = {
        climb_rate: 1870.0,            # ft/min  initial climb, +9 lb 2,850 rpm, FB VI
        descent_rate: 4000.0,          # ft/min  estimate
        max_bank_angle: 180.0,         # deg     aerobatics allowed by the Pilot's Notes
        max_roll_rate: 80.0,           # deg/s   estimate: no flight-test figure found; heavy twin with wing-mounted engines
        max_pitch_angle: 180.0,        # deg
        max_pitch_rate: 15.0,          # deg/s   estimate

        # Force-Vector Parameters
        mass_kg: 9344.0,               # kg      normal loaded weight, 20,600 lb
        wing_area_m2: 42.18,           # m^2     454 sq ft
        max_thrust_N: ,                # N       blank: derived from engine_power_kW
        max_speed_mps: 148.4,          # m/s     332 mph at sea level, +18 lb, HX809 (A&AEE), saxophone exhausts and shrouds
        thrust_speed_exp: 0.82,        #         as the Spitfire XVI, Merlin and constant-speed propellers
        engine_power_kW: 2416,         # kW      two Merlin 25 at 1,620 hp each, +18 lb 3,000 rpm
        static_thrust_N: ,
        prop_eta: ,                    #         blank = 0.8
        max_speed_alt_ft: 0,           # ft      sea level

        max_pitch_rate_aero: 20.0,     # deg/s   estimate
        max_roll_rate_aero: 80.0,      # deg/s   estimate
        n_max_pos: 6.0,                # g       estimate: no public design figure found; simulators use +8
        n_max_neg: 3.0,                # g       estimate
        loop_entry_speed_mps: ,
        loop_n_bottom: ,
        loop_min_top_ratio: ,
        cruise_speed_mps: 145.3,       # m/s     high-speed cruise about 325 mph
        flap_cl_mult: ,                #         blank = 1.35
        flap_cd0_mult: ,               #         blank = 2.0
        flap_max_speed_mps: ,          # m/s     not found: blank = 0.6 x max_speed_mps
        model_ground_offset_ft: ,      # ft      set when the model is chosen
        gear_cd0: 0.015,               #         estimate, retractable gear, below the Spitfire's 0.019 for its larger wing
        gear_max_speed_mps: 80.5,      # m/s     raise the gear below 180 mph
        ejector_thrust_N: ,
        aspect_ratio: 6.47,            #         16.52^2 / 42.18
        oswald_e: 0.80,                #         estimate
        max_rpm: 3000,                 # rpm     Merlin 25, take-off and combat
    };
}

#CLAUDE+ 0.23.0 ###########################################################
#CLAUDE+ Zivko Edge 540 Performance Profile, Red Bull Air Race trim, Lycoming Thunderbolt AEIO-540-EXP, for pylon racing
#CLAUDE+ ###########################################################
#CLAUDE+ Sources, public: span 24 ft 4 in, 7.42 m; wing 98 sq ft, 9.1 m^2 (a symmetrical John Roncz section; some sources give 9.87 m^2); empty
#CLAUDE+ 531 kg; maximum aerobatic weight 1,550 lb, 703 kg. Red Bull Air Race minimum race weight, pilot and fuel included, 698 kg from 2014.
#CLAUDE+ The race spec engine, sealed from 2014: Thunderbolt AEIO-540-EXP, 10:1 pistons, cold-air induction, rated 320 hp at 2,950 rpm; Hartzell
#CLAUDE+ 3-blade composite constant-speed propeller. Top speed 426 km/h, 230 kt, 265 mph; Vne 230 kt; Va 170 kt; climb 3,700 ft/min; roll rate
#CLAUDE+ 420 deg/s; airframe +-12 g. Race rules: start gate 370 km/h, later 230 mph, and from 2014 a 10 g limit with a penalty over it.
#CLAUDE+ No flaps, fixed gear: flap multipliers 1, gear drag in C_D0. Vso 51 kt at 703 kg implies CL about 1.8, above fSim's single CL_MAX 1.6.
#CLAUDE+ Estimated and marked: pitch rates, Oswald factor, ground offset.
#CLAUDE+ modelPath: set it to an Edge 540 model you have.
elsif (modelName == "/edge540") {
#CLAUDE-    var modelPath = "../FGData/AI/Aircraft/Edge540/Models/edge540.xml";   #CLAUDE+ placeholder: no Edge 540 model chosen yet
    var modelPath = "../FGData/AI/Aircraft/ZivkoEdge/Models/ZivkoEdge1.xml";   #CLAUDE~ 0.25.1: Rob's path for the Zivko Edge model
    ghostModelPath = "../FGData/AI/Aircraft/ZivkoEdge/Models/ZivkoEdge2.xml";   #CLAUDE+ 0.29.1: Rob's Red Bull livery, for the ghost
    var perf_profile = {
        climb_rate: 3700.0,            # ft/min
        descent_rate: 6000.0,          # ft/min  estimate
        max_bank_angle: 180.0,         # deg
        max_roll_rate: 420.0,          # deg/s
        max_pitch_angle: 180.0,        # deg
        max_pitch_rate: 60.0,          # deg/s   estimate

        # Force-Vector Parameters
        mass_kg: 698.0,                # kg      Red Bull Air Race minimum race weight, pilot and fuel included
        wing_area_m2: 9.1,             # m^2     98 sq ft
        max_thrust_N: ,                # N       blank: derived from engine_power_kW
        max_speed_mps: 118.3,          # m/s     426 km/h, 230 kt
        thrust_speed_exp: 0.82,        #         constant-speed propeller, as the Spitfire
        engine_power_kW: 239,          # kW      320 hp at 2,950 rpm, race spec AEIO-540-EXP
        static_thrust_N: ,
        prop_eta: ,                    #         blank = 0.8
        max_speed_alt_ft: 0,           # ft      sea level assumed

        max_pitch_rate_aero: 120.0,    # deg/s   estimate
        max_roll_rate_aero: 420.0,     # deg/s
        ground_pitch_deg: 12.0,        #CLAUDE+ 0.27.4: deg  three-point attitude on the ground, estimate: Rob to check against the model
        side_cy_rad: 1.0,              #CLAUDE+ 0.27.0: per rad  side force per radian of sideslip, estimate: knife edge held at 1 g with 8 deg at 180 kt, 20 deg at 115 kt
        beta_max_deg: 20.0,            #CLAUDE+ 0.27.0: deg      estimate, large rudder and fuselage side area
        max_yaw_rate_aero: 120.0,      #CLAUDE+ 0.27.0: deg/s    estimate
        n_max_pos: 12.0,               # g       airframe; race rules cap 10 g
        n_max_neg: 12.0,               # g       airframe
        loop_entry_speed_mps: ,
        loop_n_bottom: ,
        loop_min_top_ratio: ,
        cruise_speed_mps: 92.5,        # m/s     333 km/h
        flap_cl_mult: 1.0,             #         no flaps
        flap_cd0_mult: 1.0,            #         no flaps
        flap_max_speed_mps: ,
        model_ground_offset_ft: ,      # ft      set when the model is chosen
        gear_cd0: ,                    #         fixed gear, in C_D0
        gear_max_speed_mps: ,
        ejector_thrust_N: ,
        aspect_ratio: 6.05,            #         7.42^2 / 9.1
        oswald_e: 0.80,                #         estimate
        max_rpm: 2950,                 # rpm     race spec engine
    };
}

#CLAUDE+ 0.32.0 ###########################################################
#CLAUDE+ Canadair CL-415 (Bombardier 415, now De Havilland Canada's), the water-scooping amphibian, for aerial firefighting
#CLAUDE+ ###########################################################
#CLAUDE+ Sources, public: span 28.6 m, wing 100.3 m^2 (1,080 sq ft), aspect ratio 8.15; empty 12,880 kg; maximum take-off 19,890 kg from land, 17,170 kg
#CLAUDE+ from water; maximum landing 16,800 kg; tank 6,137 L; two P&W Canada PW123AF of 1,775 kW (2,380 shp); maximum cruise 187 kt, normal 180 kt;
#CLAUDE+ initial climb 1,375 ft/min; stall 68 kt in the landing configuration at the maximum landing weight; four doors, salvo, trail or split;
#CLAUDE+ the scoop at 70 kt over about 410 m in 12 s; waves to 2 m (the DHC-515's figure); minimum water depth 1.8 m.
#CLAUDE+ mass_kg is the aircraft without water: empty, with 1,620 kg of aircraft fuel and crew, 14,500 kg, so a full tank makes 20,637 kg, within
#CLAUDE+ the 21,364 kg maximum lift-off weight after scooping (0.32.1; 19,890 kg, the land take-off limit, was taken before). Heavier with aircraft
#CLAUDE+ fuel, the crew scoops less: the water system works out the most from the zero-fuel weight, the fuel and the foam. To scoop it must touch
#CLAUDE+ down at 16,783 kg or less. The water is the payload, set_payload.
#CLAUDE+ max_speed_mps is the 187 kt maximum cruise, taken at sea level. flap_cl_mult 1.37: the 68 kt stall at 16,800 kg needs CL 2.19, against
#CLAUDE+ fSim's CL_MAX 1.6. thrust_speed_exp 0.9, a turboprop near constant power. Estimated and marked: rates, load limits, flap limit speed and
#CLAUDE+ drag, Oswald factor.
#CLAUDE+ modelPath: set it to a CL-415 model you have.
elsif (modelName == "/CL415") {
    # var modelPath = "../FGData/AI/Aircraft/CL415/Models/CL415.xml";   #CLAUDE+ placeholder: no CL-415 model chosen yet
    var modelPath = "../FGData/AI/Aircraft/MosquitoFB6/Models/Mosquito-FB6-fSim.xml";   #CLAUDE~ 0.28.5: Rob's Mosquito FB.VI model
    var perf_profile = {
        climb_rate: 1375.0,            # ft/min  initial climb, published
        descent_rate: 2500.0,          # ft/min  estimate
        max_bank_angle: 60.0,          # deg     not aerobatic: estimate
        max_roll_rate: 30.0,           # deg/s   estimate
        max_pitch_angle: 30.0,         # deg     estimate
        max_pitch_rate: 8.0,           # deg/s   estimate

        # Force-Vector Parameters
        mass_kg: 14500.0,              # kg      empty 12,880 kg, fuel and crew; no water
        wing_area_m2: 100.3,           # m^2     1,080 sq ft
        max_thrust_N: ,                # N       blank: derived from engine_power_kW
        max_speed_mps: 96.2,           # m/s     187 kt maximum cruise
        thrust_speed_exp: 0.9,         #         turboprop, near constant power
        engine_power_kW: 3550,         # kW      two PW123AF at 1,775 kW
        static_thrust_N: ,
        prop_eta: ,                    #         blank = 0.8
        max_speed_alt_ft: 0,           # ft      taken at sea level

        max_pitch_rate_aero: 10.0,     # deg/s   estimate
        max_roll_rate_aero: 30.0,      # deg/s   estimate
        n_max_pos: 3.0,                # g       estimate
        n_max_neg: 1.0,                # g       estimate
        loop_entry_speed_mps: ,
        loop_n_bottom: ,
        loop_min_top_ratio: ,
        cruise_speed_mps: 92.6,        # m/s     180 kt normal cruise
        flap_cl_mult: 1.37,            #         68 kt stall, landing configuration, 16,800 kg
        flap_cd0_mult: 1.8,            #         estimate
        flap_max_speed_mps: 64.3,      # m/s     125 kt: estimate
        model_ground_offset_ft: ,      # ft      set when the model is chosen
        gear_cd0: ,                    #         the hull: the gear's drag left in C_D0
        gear_max_speed_mps: ,
        ejector_thrust_N: ,
        aspect_ratio: 8.15,            #         28.6^2 / 100.3
        oswald_e: 0.75,                #         estimate, the floats and the hull
        max_rpm: 1200,                 # rpm     propeller: estimate
        #CLAUDE+ firefighting keys (0.32.0)
#CLAUDE-        max_mass_kg: 19890.0,          # kg      maximum take-off from land, the limit for a scoop
        max_mass_kg: 21364.0,          # kg      maximum lift-off after scooping (DHC-515 sheet; 47,000 lb in the TSB report)   #CLAUDE~ 0.32.1
        touchdown_max_kg: 16783.0,     # kg      the most it may weigh touching down to scoop   #CLAUDE+ 0.32.1
        land_takeoff_max_kg: 19890.0,  # kg      maximum take-off from land, restricted category   #CLAUDE+ 0.32.1
        water_takeoff_max_kg: 17170.0, # kg      maximum take-off from the water, from rest
        tank_l: 6137.0,                # L
        doors: 4,                      #         two tanks of two doors
        scoop_kt: 70.0,                # kt
        drop_kt: 110.0,                # kt      NRCan 105 to 115
        wave_max_m: 2.0,               # m       DHC-515
    };
}

else {
    die("fSim: no performance profile for model " ~ modelName);   # call error instead of an undefined perf_profile at load
}
#CLAUDE+ 0.16.0 ###########################################################
#CLAUDE+ Carrier profiles. carrierName picks the entry, as modelName picks the aircraft. FlightGear loads the carrier's model and moves it from its
#CLAUDE+ scenario; the profile tells fSim where the deck, the aim point and the wires are, and how the ship moves in a sea. Model x is aft and y to
#CLAUDE+ starboard in a FlightGear model file, so the fwd_m keys are -x and the right_m keys are y. The entry chosen is entered in CARRIERS under its
#CLAUDE+ name, and landings use it unless opts.carrier names another.
#CLAUDE+ 0.17.1: the coordinates. A FlightGear model file, and Blender as used for FlightGear, has x aft (negative x forward, the direction of travel),
#CLAUDE+ y to starboard and z up, from the model origin. fSim's profile keys say their direction in their names instead, positive that way:
#CLAUDE+   _fwd_m     forward of the model origin, towards the bow          = -x
#CLAUDE+   _aft_m     the stern end, still measured forward, so a point aft of the origin is negative   = -x   #CLAUDE~ 0.17.2: reworded
#CLAUDE+   _right_m   to starboard of the model origin                      =  y
#CLAUDE+   deck_m     above the model origin                                =  z
#CLAUDE+   _along_m, wires_m   along the landing course, forward positive: from the stern end of the landing area, or from the aim point
#CLAUDE+ So a point read off the model at x, y, z goes into a profile as fwd_m = -x, right_m = y, deck_m = z.
var carrierName = "illustrious";

if (carrierName == "clemenceau") {
    #CLAUDE+ moved from CARRIERS, unchanged: the 0.11.3, 0.14.0 and 0.14.1 notes there still apply
    var carrier_profile = {
        name:          "Clemenceau",   # the scenario carrier's name, to find its AI node
        deck_m:        14.27,    # m    flight deck above the model origin, = z: the parking positions in clemenceau_demo.xml
        angle_deg:     8.0,      # deg  the landing course is the ship heading minus this, the angled deck to port
        aim_fwd_m:     -59.91,   # m    aim point ahead of the origin, = -x: the wires position in clemenceau_demo.xml, x 59.91 aft
        aim_right_m:   -3.13,    # m    aim point to starboard of the origin, = y: y -3.13, so 3.13 m to port
        aim_along_m:   60.7,     # m    from the start of the landing area at the stern to the aim point, along the landing course
        length_m:      165.0,    # m    landing area length along the landing course; estimate
        half_width_m:  12.0,     # m    landing area half width; estimate
        wires_m:       [-18.0, -6.0, 6.0, 18.0],   # m  arrester wires along the landing course from the aim point, forward positive; estimates
        #CLAUDE+ 0.14.1: the whole flight deck, where an aircraft stands on the deck. Estimates until measured in Blender: the deck ends from the origin
        deck_fwd_m:    130.0,    # m    bow end of the flight deck ahead of the origin, = -x
        deck_aft_m:    -125.0,   # m    stern end of the flight deck, aft of the origin, so negative: = -x   #CLAUDE~ 0.17.2: comment only
        deck_half_width_m: 15.0, # m    half width of the axial deck
        deck_right_m:  0.0,      # m    centre line of the axial deck to starboard of the origin, = y
        #CLAUDE+ 0.14.0 for the sea: estimates for a 32,000 t carrier 265 m overall
        wl_length_m:   238.0,    # m    waterline length
        wl_beam_m:     31.7,     # m    waterline beam
        roll_period_s: 14.0,     # s    natural roll period
        roll_zeta:     0.1,      #      roll damping ratio, with bilge keels
        rot_fwd_m:     9.62,     # m    centre of the model's roll and pitch animations ahead of the origin, = -x: x -9.62 in Clemenceau_ship.xml
        rot_right_m:   -0.22,    # m    and to starboard, = y: y -0.22
        #CLAUDE+ 0.18.0: the bow catapult, one of two Mitchell-Brown BS 5 steam catapults; estimates until measured in Blender
        cat_fwd_m:     73.0,     # m    start of the stroke, the main wheels, ahead of the origin, = -x
        cat_right_m:   0.0,      # m    to starboard of the origin, = y
        cat_stroke_m:  52.0,     # m    stroke
        cat_speed_kt:  110.0,    # kt   end speed over the deck
        cat_max_kg:    15000.0,  # kg   heaviest aircraft for that end speed
    };
}
elsif (carrierName == "illustrious") {
    #CLAUDE+ HMS Illustrious, 1940: armoured carrier, axial deck. Published: 740 ft (225.6 m) overall, 710 ft (216.4 m) at the waterline, beam 95 ft 9 in
    #CLAUDE+ (29.2 m) at the waterline, deep draught 28 ft 10 in (8.8 m), 23,000 long tons standard; flight deck 95 ft (29 m) wide, usable length
    #CLAUDE+ 620 ft (189 m) as built, 670 ft after the 1941 repair, 740 ft (225.6 m) after the 1943 refit.
    #CLAUDE~ 0.17.0: measured by Rob in Blender on Carriers/hms_illustrious_87/Models/hms_illustrious.xml, 1 December 2026: 225 m overall, 212 m at the
    #CLAUDE+ waterline, top deck 30 m wide, the landing runway marked 15.7 m wide, six wires on the deck texture, no barrier. Model x is aft, so the
    #CLAUDE+ fwd_m keys are -x: the bow end of the deck at x -103.937, the stern end at x 97.1354, a deck of 201 m, near the 670 ft of the 1941 repair.
#CLAUDE-    #CLAUDE+ The aim point at x 31.7185, y -0.3436, beside the third wire; the wires at x 22.7256, 26.1337, 31.7481, 35.4335, 39.1789, 42.9242,
#CLAUDE-    #CLAUDE+ so along the course from the aim point -11.21, -7.46, -3.72, -0.03, +5.58, +8.99 m.
    #CLAUDE~ 0.17.2: the aim point on the middle wire, the third from the bow, x 31.7481, y -0.3436; the wires at x 22.7256, 26.1337, 31.7481, 35.4335,
    #CLAUDE+ 39.1789, 42.9242, so along the course from the aim point, 31.7481 - x: +9.02, +5.61, 0, -3.69, -7.43, -11.18 m, entered sternmost first. The runway markings end 135.66 m forward of the stern end, at x -38.5.   #CLAUDE~ 0.18.0: the landing area is now the whole deck
    var carrier_profile = {
        name:          "Illustrious",   # the scenario carrier's name, as in carrierIllustrious.xml
        deck_m:        13.4343,  # m    flight deck above the model origin, = z
        angle_deg:     0.0,      # deg  axial deck: the landing course is the ship's heading
        #CLAUDE- aim_fwd_m:     -31.7185, # m    aim point ahead of the origin, = -x: x 31.7185, aft
        aim_fwd_m:     -31.7481, # m    aim point ahead of the origin, = -x: x 31.7481, on the middle wire, so aft   #CLAUDE~ 0.17.2: was -31.7185
        aim_right_m:   -0.3436,  # m    aim point to starboard of the origin, = y: y -0.343618
        #CLAUDE- aim_along_m:   65.42,    # m    from the stern end of the deck, x 97.1354, to the aim point, along the course: 97.1354 - 31.7185
        aim_along_m:   65.39,    # m    from the stern end of the deck, x 97.1354, to the aim point, along the course: 97.1354 - 31.7481   #CLAUDE~ 0.17.2: was 65.42
#CLAUDE-        length_m:      135.66,   # m    landing area from the stern end of the deck along the course
#CLAUDE-        half_width_m:  7.85,     # m    half the 15.7 m landing runway
        length_m:      201.07,   # m    landing area from the stern end of the deck along the course: the whole flight deck, 97.1354 + 103.937   #CLAUDE~ 0.17.4: was 135.66, the end of the runway markings
        half_width_m:  9.0,      # m    half the landing area: main wheels anywhere on the deck, the Seafire's 11.2 m span still over it; the 15.7 m runway has 1.4 m more deck to starboard, 1.8 m to port   #CLAUDE~ 0.17.4: was 7.85
        #CLAUDE- wires_m:       [-11.21, -7.46, -3.72, -0.03, 5.58, 8.99],   # m  the six wires along the deck from the aim point, forward positive: 31.7185 - x
        wires_m:       [-11.18, -7.43, -3.69, 0.0, 5.61, 9.02],   # m  the six wires from the aim point, forward positive, sternmost first: 31.7481 - x   #CLAUDE~ 0.17.2
        deck_fwd_m:    103.937,  # m    bow end of the flight deck ahead of the origin, = -x: x -103.937
        deck_aft_m:    -97.1354, # m    stern end of the flight deck, aft of the origin, so negative: = -x, x 97.1354   #CLAUDE~ 0.17.2: comment only
        deck_half_width_m: 15.0, # m    half the 30 m top deck
        deck_right_m:  -0.3436,  # m    centre line of the deck to starboard of the origin, = y
        wl_length_m:   212.0,    # m    waterline length of the model; 216.4 m published
        wl_beam_m:     29.2,     # m    waterline beam, published
        roll_period_s: 15.0,     # s    natural roll period; estimate: 2 pi x 0.4 B / sqrt(g GM) with GM about 2 m
        roll_zeta:     0.1,      #      roll damping ratio, with bilge keels; estimate
        rot_fwd_m:     0.0,      # m    centre of the model's roll and pitch animations ahead of the origin, = -x; the model origin, Rob 0.18.1   #CLAUDE~ 0.18.1: comment
        rot_right_m:   0.0,      # m    and to starboard, = y
        #CLAUDE+ 0.18.0: the BH III hydraulic accelerator, forward on the port side: 14,000 lb at 66 kt, tail-down, published.
        #CLAUDE~ 0.18.1: its track from Rob's Blender measurements, x -53.0 at the stern end to x -105.8 at the bow end, y -5.37
#CLAUDE-        cat_fwd_m:     65.9,     # m    start of the stroke, the main wheels, ahead of the origin, = -x: 103.937 - 8 - 30
#CLAUDE-        cat_right_m:   -6.0,     # m    to starboard of the origin, = y, so 6 m to port; estimate
#CLAUDE-        cat_stroke_m:  30.0,     # m    stroke; estimate
        cat_fwd_m:     53.0,     # m    start of the stroke, the main wheels, ahead of the origin, = -x: x -53.0
        cat_right_m:   -5.37,    # m    to starboard of the origin, = y: y -5.37, so 5.37 m to port
#CLAUDE-        cat_stroke_m:  52.8,     # m    stroke, the track's length: 105.8 - 53.0
        cat_stroke_m:  50.94,    # m    stroke to the bow end of the level deck, x -103.937: the model's slot runs on to x -105.8 down the sloped bow   #CLAUDE~ 0.18.2: was 52.8
        cat_speed_kt:  66.0,     # kt   end speed over the deck
        cat_max_kg:    6350.0,   # kg   heaviest aircraft for that end speed, 14,000 lb
    };
}
else {
    die("fSim: no carrier profile for carrierName " ~ carrierName);
}
CARRIERS[carrierName] = carrier_profile;
print("fSim carrier profile: " ~ carrierName ~ ", " ~ carrier_profile.name);

print(modelName ~ " initialised");
print("fSim version " ~ FSIM_VERSION ~ " loaded");

#CLAUDE+ 0.8.3 ########################## derive_profile ###########################
#CLAUDE+ Fills perf_profile.max_thrust_N and a sea-level perf_profile.max_speed_mps, the two values eq. 4 needs, from what the profile publishes:
#CLAUDE+   engine_power_kW   kW  take-off or low-altitude power; max_thrust_N = prop_eta x power x 1000 / sea-level max speed. First choice.
#CLAUDE+   static_thrust_N   N   published static thrust; max_thrust_N = static / 2.5^p, the inverse of thrust_at. Used when no power is given.
#CLAUDE+   max_thrust_N      N   thrust at max_speed_mps, where thrust = drag; used as given when neither of the above is set
#CLAUDE+   prop_eta              propeller efficiency at top speed, used with engine_power_kW; default PERF_ETA, 0.8
#CLAUDE+   ejector_thrust_N  N   exhaust ejector thrust at top speed, added to the propeller thrust from engine_power_kW; default 0   #CLAUDE+ 0.11.1
#CLAUDE+   aspect_ratio, oswald_e    wing aspect ratio and Oswald efficiency; with both, K_IND = 1 / (pi x AR x e), otherwise 0.09   #CLAUDE+ 0.11.2
#CLAUDE+   max_speed_alt_ft  ft  height the published max_speed_mps belongs to, default 0. The sea-level speed is solved so that the model, with
#CLAUDE+                         its own density law, thrust ~ density^THRUST_LAPSE, flies the published speed at that height. Keep it below the
#CLAUDE+                         full-throttle height, about 1 km for most WW2 engines in low gear: above it a supercharged engine loses power
#CLAUDE+                         faster than the model assumes, and below it the model gains less speed with height than a real engine.
#CLAUDE+ Returns a hash of the published and derived values. Called once at load, after weight_N, K_IND and THRUST_LAPSE are set.
var DERIVE_STATIC_RATIO = 2.5;   #      1 / 0.4: thrust_at holds the thrust constant below 0.4 x max speed
var derive_thrust = func(pp, vmax0, p) {
#CLAUDE-    if (pp["engine_power_kW"] != nil) return (pp["prop_eta"] or PERF_ETA) * pp["engine_power_kW"] * 1000.0 / vmax0;
    #CLAUDE~ 0.11.1: plus ejector_thrust_N, the exhaust thrust at top speed. It then follows the same speed law as the propeller thrust, so at take-off it is
    #CLAUDE+ scaled up by up to 2.5^p, about 2.1 for p 0.82, where real exhaust thrust stays nearly constant: 600 N becomes about 1.3 kN against 12 kN.
    if (pp["engine_power_kW"] != nil) return (pp["prop_eta"] or PERF_ETA) * pp["engine_power_kW"] * 1000.0 / vmax0 + (pp["ejector_thrust_N"] or 0.0);
    if (pp["static_thrust_N"] != nil) return pp["static_thrust_N"] / math.pow(DERIVE_STATIC_RATIO, p);
    return pp["max_thrust_N"];
};
#CLAUDE+ Top speed at alt_m of a model built on sea-level top speed vmax0 and max_thrust_N mt: C_D0 from eq. 4, thrust from thrust_at's law.
var model_top_speed = func(pp, vmax0, mt, p, alt_m) {
    var S   = pp.wing_area_m2;
    var CLv = 2.0 * weight_N / (rho0 * vmax0 * vmax0 * S);
    var cd0 = 2.0 * mt / (rho0 * vmax0 * vmax0 * S) - K_IND * CLv * CLv;
    var rho = air_density(alt_m);
    var Tm  = mt * math.pow(rho / rho0, THRUST_LAPSE);
    var lo  = 0.5 * vmax0;  var hi = 2.0 * vmax0;
    for (var i = 0; i < 40; i += 1) {
        var v  = 0.5 * (lo + hi);
        var T  = (p > 0.0) ? Tm * math.pow(vmax0 / math.max(v, 0.4 * vmax0), p) : Tm;
        var qS = 0.5 * rho * v * v * S;
        var CL = weight_N / qS;
        if (T > qS * (cd0 + K_IND * CL * CL)) lo = v; else hi = v;
    }
    return 0.5 * (lo + hi);
};
var derive_profile = func(pp) {
    var p      = pp["thrust_speed_exp"] or 0.0;
    var vpub   = pp.max_speed_mps;
    var alt_ft = pp["max_speed_alt_ft"] or 0.0;
    var src    = (pp["engine_power_kW"] != nil) ? "engine_power_kW" : ((pp["static_thrust_N"] != nil) ? "static_thrust_N" : "max_thrust_N");
    if (derive_thrust(pp, vpub, p) == nil)
        die("fSim: profile " ~ modelName ~ " needs engine_power_kW, static_thrust_N or max_thrust_N");
    var v0 = vpub;
    if (alt_ft > 0.0) {
        var lo = 0.6 * vpub;  var hi = 1.2 * vpub;
        for (var i = 0; i < 40; i += 1) {
            var mid = 0.5 * (lo + hi);
            if (model_top_speed(pp, mid, derive_thrust(pp, mid, p), p, alt_ft * 0.3048) < vpub) lo = mid; else hi = mid;
        }
        v0 = 0.5 * (lo + hi);
    }
    pp.max_speed_mps = v0;
    pp.max_thrust_N  = derive_thrust(pp, v0, p);
    return { src: src, vmax_pub: vpub, alt_ft: alt_ft, vmax0: v0, max_thrust_N: pp.max_thrust_N, p: p };
};
var perf_derived = nil;
#CLAUDE+ One line: where max_speed_mps and max_thrust_N came from, then perf_eval at sea level, clean, 1 g. Printed at load and by perf_check.
var perf_derived_line = func {
    var d  = perf_derived;
    var pp = perf_profile;
    var r  = perf_eval(pp.max_thrust_N, d.p);
    var flag = (r.cd0 < PERF_CD0_LO or r.cd0 > PERF_CD0_HI) ? sprintf("  <- C_D0 outside %.3f to %.3f", PERF_CD0_LO, PERF_CD0_HI) : "";
    var pub  = pp["climb_rate"];
#CLAUDE~ 0.11.2: K added to the line
    print(sprintf("%s profile: max_speed_mps %.1f at sea level (published %.1f at %.0f ft), max_thrust_N %.0f from %s, p %.2f, static %.1f kN, T/W %.2f, K %.4f, C_D0 %.4f, best climb %.0f ft/min (published %s)%s",
                  modelName, d.vmax0, d.vmax_pub, d.alt_ft, r.max_thrust_N, d.src, d.p, r.static_N / 1000.0, r.tw, K_IND, r.cd0, r.climb_fpm,
                  (pub == nil) ? "-" : sprintf("%.0f", pub), flag));
};

########################## aerodynamics ###########################
# Derive aerodynamic coefficients from performance limits
var weight_N = perf_profile.mass_kg * g;
#CLAUDE+ 0.8.3: K_IND and THRUST_LAPSE moved up from below, unchanged, so derive_profile can use them before C_D is formed
#CLAUDE- var K_IND        = 0.09;     # induced drag factor (real Spitfire about 0.07-0.10)
#CLAUDE~ 0.11.2: K from the wing when the profile gives aspect_ratio and oswald_e, otherwise the old fixed value. It enters C_D0 through the induced drag
#CLAUDE+ subtracted at top speed, and the climb, turn and stall-margin drag everywhere else.
var K_IND_DEFAULT = 0.09;   # induced drag factor when the profile gives no wing data (real Spitfire about 0.07-0.10)
var K_IND = (perf_profile["aspect_ratio"] != nil and perf_profile["oswald_e"] != nil)
          ? 1.0 / (math.pi * perf_profile["aspect_ratio"] * perf_profile["oswald_e"]) : K_IND_DEFAULT;
var THRUST_LAPSE = 0.6;     # thrust ~ density^0.6 (piston engine and propeller - reduced from 0.75)
perf_derived = derive_profile(perf_profile);   #CLAUDE+ 0.8.3: sets the sea-level max_speed_mps and max_thrust_N used from here on
turb_reset();   #CLAUDE+ 0.13.0
wind_from_fg();   #CLAUDE+ 0.12.0: fSim's wind, taken once from FlightGear's weather; fSim.set_wind(from_deg, kt) changes it, kt at WIND_REF_FT from 0.12.3
settimer(wind_from_fg_retry, WIND_FG_RETRY_S);
sea_timer.start();   #CLAUDE+ 0.14.0: the sea and the carrier model's motion   #CLAUDE+ 0.12.1: read again once FlightGear's weather is set up
var C_D = (2.0 * perf_profile.max_thrust_N) / (rho0 * perf_profile.max_speed_mps * perf_profile.max_speed_mps * perf_profile.wing_area_m2);
# ---- constants (replace C_L_cruise) ----
var CL_ALPHA = 5.0;    # lift-curve slope per radian (~0.09 per degree)
var CL_MAX   = 1.6;    # simple stall clamp (symmetric)

# CL needed for L = W at max speed, sea level.
# This is the CL at alpha = 0, i.e. at the attitude where theta == gamma at vmax.
var C_L_vmax = (2.0 * weight_N) / (rho0 * perf_profile.max_speed_mps * perf_profile.max_speed_mps * perf_profile.wing_area_m2);
#CLAUDE- var K_IND        = 0.09;     # induced drag factor (real Spitfire about 0.07-0.10)
#CLAUDE- var THRUST_LAPSE = 0.6;     # thrust ~ density^0.6 (piston engine and propeller - reduced from 0.75)
var C_D0  = C_D - K_IND * C_L_vmax * C_L_vmax;      # C_D was derived at max speed, where CL is tiny
perf_derived_line();   #CLAUDE+ 0.8.3: derived values at load

#CLAUDE+ 0.6.0: air-brake drag. A vertical dive at terminal speed has no lift and idle thrust, so drag = weight:
#CLAUDE+   CD0_brake = W / (0.5 * rho0 * vt^2 * S) - K_IND * C_L_vmax^2, vt = perf terminal_speed_mps (a sea-level value). The last term is the
#CLAUDE+ induced drag the model still has at zero angle of attack (CL = C_L_vmax). nil when the profile has no terminal_speed_mps.
var C_D0_BRAKE = (perf_profile["terminal_speed_mps"] != nil)
    ? (2.0 * weight_N / (rho0 * perf_profile["terminal_speed_mps"] * perf_profile["terminal_speed_mps"] * perf_profile.wing_area_m2)
       - K_IND * C_L_vmax * C_L_vmax)
    : nil;
var DIVE_BRAKE_TIME = 1.0;     # s  brakes take this long to extend and to retract

#CLAUDE+ 0.8.0: flaps and ground contact. Flaps are a deployment fraction self.flaps, 0..1, moving towards self.flaps_cmd at 1/FLAP_TIME_S per second
#CLAUDE+ and driven up above the flap limit speed. They multiply the lift coefficient at every angle of attack by 1 + flaps x (flap_cl_mult - 1),
#CLAUDE+ so the stall angle is unchanged and CL_MAX grows by the same factor, and the zero-lift drag by 1 + flaps x (flap_cd0_mult - 1).
#CLAUDE+ Ground: self.ground_ft is the ground height under the aircraft, set by the runway code; nil means no ground, the behaviour before 0.8.0.
#CLAUDE+ The wheels touch when alt_ft is within GROUND_CONTACT_FT of ground_ft + perf model_ground_offset_ft. On the ground a downward net force is
#CLAUDE+ taken by the wheels, the normal force, and rolling and braking friction act against the horizontal velocity. Ignored: propwash, ground effect,
#CLAUDE+ the change in pitch of tail-draggers, so the ground attitude is pitch 0, and wind.
var FLAP_CL_MULT       = 1.35;   #      lift multiplier with landing flap, fraction 1; profile key flap_cl_mult overrides
var FLAP_CD0_MULT      = 2.0;    #      zero-lift drag multiplier with landing flap, gear drag included; profile key flap_cd0_mult overrides
#CLAUDE+ 0.11.0: retractable gear. Profile key gear_cd0 is the zero-lift drag the gear adds when down, an increment, not a multiplier; blank means the
#CLAUDE+ gear is fixed or not modelled, the behaviour before 0.11.0, and then flap_cd0_mult includes the gear. With gear_cd0 set, flap_cd0_mult covers the
#CLAUDE+ flaps only. The gear moves only below gear_max_speed_mps, blank = the flap limit speed, and is locked down on the ground.
var GEAR_TIME_S        = 6.0;    # s    full gear travel
var FLAPS_TAKEOFF      = 0.5;    #      take-off flap fraction
var FLAPS_LANDING      = 1.0;    #      landing flap fraction
var FLAP_TIME_S        = 6.0;    # s    full flap travel
var FLAP_VFE_FRAC      = 0.6;    #      flap limit speed as a fraction of max speed when the profile has no flap_max_speed_mps
var GROUND_MU_ROLL     = 0.03;   #      rolling friction coefficient
var GROUND_MU_BRAKE    = 0.35;   #      friction coefficient with full wheel brakes
var GROUND_CONTACT_FT  = 0.1;    # ft   the wheels are in contact within this of the ground
var GROUND_STOP_MPS    = 0.1;    # m/s  below this on the ground the aircraft counts as stopped
var TOUCHDOWN_HARD_MPS = 3.0;    # m/s  a touchdown sinking faster than this is reported as hard
var VR_FACTOR          = 1.1;    #      rotation speed / stall speed with take-off flap
var V2_FACTOR          = 1.2;    #      take-off safety speed / stall speed with take-off flap
var VREF_FACTOR        = 1.3;    #      approach speed / stall speed with landing flap

var flap_cl_mult   = func(self) { return self.perf["flap_cl_mult"] or FLAP_CL_MULT; };
var flap_cd0_mult  = func(self) { return self.perf["flap_cd0_mult"] or FLAP_CD0_MULT; };
var flap_max_speed = func(self) { return self.perf["flap_max_speed_mps"] or FLAP_VFE_FRAC * self.perf.max_speed_mps; };
var gear_max_speed = func(self) { return self.perf["gear_max_speed_mps"] or flap_max_speed(self); };   #CLAUDE+ 0.11.0
# Lift multiplier for the present flap fraction. self may be a probe hash { alt_ft, perf, flaps }.
var cl_mult_now    = func(self) { return 1.0 + (self["flaps"] or 0.0) * (flap_cl_mult(self) - 1.0); };
# Height of the aircraft reference point when the wheels touch, ft MSL; nil when no ground is set.
var ground_floor_ft = func(self) {
    var gf = self["ground_ft"];
    return (gf == nil) ? nil : gf + (self.perf["model_ground_offset_ft"] or 0.0);
};
# 1 g stall speed in m/s with flap fraction f at altitude alt_ft, default the present altitude.
var v_stall_flaps = func(self, f, alt_ft = nil) {
    return v_stall_1g({ alt_ft: (alt_ft == nil) ? self.alt_ft : alt_ft, perf: self.perf, flaps: f });
};
# Take-off and landing speeds in m/s at alt_ft: vs0 clean, vs_to with take-off flap, vs_land with landing flap, vr, v2, vref, vfe.
var flight_speeds = func(self, alt_ft = nil) {
    var vs_to = v_stall_flaps(self, FLAPS_TAKEOFF, alt_ft);
    var vs_l  = v_stall_flaps(self, FLAPS_LANDING, alt_ft);
    return { vs0: v_stall_flaps(self, 0.0, alt_ft), vs_to: vs_to, vs_land: vs_l,
             vr: VR_FACTOR * vs_to, v2: V2_FACTOR * vs_to, vref: VREF_FACTOR * vs_l, vfe: flap_max_speed(self) };
};

# Zero-lift drag now: clean, or blended towards the brake value by the deployment fraction self.brake (0..1).
var cd0_now = func(self) {
    var cd0 = C_D0 * (1.0 + (self["flaps"] or 0.0) * (flap_cd0_mult(self) - 1.0));   #CLAUDE~ 0.8.0: flaps multiply the clean value
    cd0 += (self["gear"] or 0.0) * (self.perf["gear_cd0"] or 0.0);                     #CLAUDE+ 0.11.0: gear drag
    if (C_D0_BRAKE == nil) return cd0;                                                 #CLAUDE~ 0.8.0: was return C_D0
    return cd0 + (self.brake or 0.0) * (C_D0_BRAKE - C_D0);                           #CLAUDE~ 0.8.0: was C_D0 + ...
};
var A_STALL_POS = (CL_MAX - C_L_vmax) / CL_ALPHA;   # rad
var A_STALL_NEG = -(CL_MAX + C_L_vmax) / CL_ALPHA;  # rad


# 2. Aircraft State Factory
var create_aircraft_state = func(callsign, initial_lat, initial_lon, initial_alt_ft, initial_hdg, initial_speed_kts, initial_throttle) {
    var initial_spd_mps = initial_speed_kts * kts_to_mps;
    var hdg_rad = initial_hdg * D2R;
    var tNode = props.globals.getNode("/sim/time/elapsed-sec", 1);

    return {
        callsign: callsign,
        # Position state
        lat: initial_lat,
        lon: initial_lon,
        alt_ft: initial_alt_ft,
        
        # Orientation state
        hdg: initial_hdg,
        pitch: 0.0,
        roll: 0.0,
        gamma_deg: ,
        alpha_deg: ,
        
        # Speeds & 3D Velocity Vector (East, North, Up in m/s)
        speed: initial_speed_kts,
        v_east: initial_spd_mps * math.sin(hdg_rad),
        v_north: initial_spd_mps * math.cos(hdg_rad),
        v_up: 0.0,
        
        # Target controls
        tgt_heading: initial_hdg,
        tgt_speed: initial_speed_kts,
        auto_throttle: 0,   #CLAUDE~ 0.3.0: 1 = cruise holds tgt_speed with the throttle, 0 = throttle set by hand
        pre_manoeuvre: ,   #CLAUDE~ 0.3.0: throttle mode saved when a manoeuvre starts, applied by cruise() when it ends
        tgt_altitude_ft: initial_alt_ft,
        tgt_roll: 0.0,
        tgt_pitch: 0.0,
        throttle: initial_throttle,

        # climb rate control (internal)
        climb_cache: ,
        drag_N: ,
        gamma_cmd_f: ,
        gamma_cmd_t: ,
        
        # Rates for animationManager compatibility (per second)
        dLat: 0.0,
        dLon: 0.0,
        dAlt: 0.0,
        dHdg: 0.0,
        dPitch: 0.0,
        dRoll: 0.0,

        brake: 0.0,        #CLAUDE+ 0.6.0: air-brake deployment 0..1 (moves towards brake_cmd)
        brake_cmd: 0,      #CLAUDE+ 0.6.0: 1 = brakes commanded out; cruise() resets it to 0
        flaps: 0.0,        #CLAUDE+ 0.8.0: flap deployment 0..1, moves towards flaps_cmd
        flaps_cmd: 0.0,    #CLAUDE+ 0.8.0: commanded flap fraction: 0, FLAPS_TAKEOFF or FLAPS_LANDING
        gear: 0.0,         #CLAUDE+ 0.11.0: gear position 0 up .. 1 down; drag only with profile key gear_cd0
        gear_cmd: 0.0,     #CLAUDE+ 0.11.0: commanded gear position, 0 or 1
        wind_e: 0.0, wind_n: 0.0,   #CLAUDE+ 0.12.0: wind at the aircraft, m/s east and north, the direction the air moves
        gs_mps: 0.0, track_deg: 0.0,   #CLAUDE+ 0.12.0: ground speed and track; state.speed is the airspeed
        wheel_brake: 0.0,  #CLAUDE+ 0.8.0: wheel brakes 0..1, acting only on the ground
        ground_ft: nil,    #CLAUDE+ 0.8.0: ground height under the aircraft, ft MSL; nil = no ground, the behaviour before 0.8.0
        ground_rate_mps: 0.0,   #CLAUDE+ 0.8.2.8
        surface_vE: 0.0,        #CLAUDE+ 0.9.0: velocity of the surface under the wheels, m/s east and north: a carrier deck, 0 on land
        surface_vN: 0.0,        #CLAUDE+ 0.9.0
        launch_mps2: 0.0,       #CLAUDE+ 0.18.0: acceleration of the catapult on the aircraft, m/s^2, along its heading
        launch_hold: 0,         #CLAUDE+ 0.18.0: 1 while the hold-back holds the aircraft on the catapult
        launch_left_m: 0.0,     #CLAUDE+ 0.18.0: the catapult stroke still to run, m
        arrest_mps2: 0.0,       #CLAUDE+ 0.9.0: deceleration of an engaged arrester wire, m/s^2: rate the ground under the aircraft rises, m/s: a sloping runway passing underneath, later a heaving deck
        on_ground: 0,      #CLAUDE+ 0.8.0: 1 while the wheels are on the ground
        wheel_load_N: 0.0, #CLAUDE+ 0.8.0: normal force on the wheels
        touchdown: nil,    #CLAUDE+ 0.8.0: the last touchdown: sink_mps, speed_mps, pitch, roll, t, hard
        runway: nil,       #CLAUDE+ 0.8.0: the runway record the aircraft was placed on or is landing on
        last_takeoff: nil, #CLAUDE+ 0.8.1: result of the last take-off, see start_takeoff
        last_landing: nil,    #CLAUDE+ 0.8.2: result of the last runway landing, see start_landing;
        aerobatic: 0, # flag to enable aerobgatic performance
        manoeuvre: nil,
        last_lineup: nil,   #CLAUDE+ 0.7.3: result of the last line-up (outcome, reason and the errors at the gate or at the abort); #CLAUDE~ 0.7.4.1: was last_approach
        monitor: nil,
        n_load: ,        

        perf: perf_profile,

        tNode: tNode,
        time: tNode.getValue(),
        dTime: 0.1,
    };
};


########################## Initialize location ###########################
# 3. Initialize Airport & Runway Position Data
# Using EGOD as default reference airport (or change to your preferred airport ID e.g. "EGLL")
var airport_id = "LFML"; 
var apt = airportinfo(airport_id);



var init_back_m = 12000.0;
var init_lat = 43.326660 - init_back_m / m_per_deg_lat; # Fallback latitude south of carrier illustrious
var init_lon = 5.202022; # Fallback longitude
var init_agl_ft = 800.0;
var init_runway = "31R";
var init_approach_kt = 100.0;
var init_hdg = 315;
var init_speed = 105.0; # knots
var init_throttle = 0.2;

var init_alt_ft = init_agl_ft;
if (apt != nil and size(apt.runways) > 0) {
    var runways_list = values(apt.runways);
    var first_rwy = contains(apt.runways, init_runway) ? apt.runways[init_runway] : runways_list[0];
    update_m_per_deg_at(first_rwy.lat);                              #CLAUDE+ 0.27.3: the scales at the runway, not at FlightGear's main aircraft
    var back_rad = (first_rwy.heading + 180.0) * D2R;
    init_lat = first_rwy.lat + init_back_m * math.cos(back_rad) / m_per_deg_lat;
    init_lon = first_rwy.lon + init_back_m * math.sin(back_rad) / m_per_deg_lon;
    init_hdg = first_rwy.heading;    

    var apt_elev_ft = apt.elevation * 3.28084 or 0.0;
    init_alt_ft = apt_elev_ft + init_agl_ft;
    print("fSim.nas: Initialized position from " ~ airport_id ~ " Runway threshold at Lat: " ~ init_lat ~ ", Lon: " ~ init_lon);
} else {
    print("fSim.nas: Warning - Could not load airport " ~ airport_id ~ ", using default fallback coordinates and alt_ft.");
}

#CLAUDE+ 0.17.0: after switch_aircraft, the new aircraft starts where the old one was
var FSIM_SWITCHING = getprop("/fsim/switch/active") ? 1 : 0;
if (FSIM_SWITCHING) {
    init_lat = getprop("/fsim/switch/lat");  init_lon = getprop("/fsim/switch/lon");  init_alt_ft = getprop("/fsim/switch/alt-ft");
    init_hdg = getprop("/fsim/switch/hdg");  init_speed = getprop("/fsim/switch/speed-kt");
}

########################## Initialize model ###########################

# 4. Define Property Nodes & Add Model via fgcommand

# Create /model (or nodeName) property tree structure and set initial values
var latNode = props.globals.getNode(modelName ~ "/position/latitude-deg", 1);
var lonNode = props.globals.getNode(modelName ~ "/position/longitude-deg", 1);
var altNode = props.globals.getNode(modelName ~ "/position/altitude-ft", 1);
var hdgNode = props.globals.getNode(modelName ~ "/orientation/true-heading-deg", 1);
var pitchNode = props.globals.getNode(modelName ~ "/orientation/pitch-deg", 1);
var rollNode = props.globals.getNode(modelName ~ "/orientation/roll-deg", 1);
var spdNode = props.globals.getNode(modelName ~ "/velocities/true-airspeed-kts", 1);
var engineNode = props.globals.getNode(modelName ~ "/engines/engine[0]/rpm", 1);


latNode.setDoubleValue(init_lat);
lonNode.setDoubleValue(init_lon);
altNode.setDoubleValue(init_alt_ft);
hdgNode.setDoubleValue(init_hdg);
pitchNode.setDoubleValue(0.0);
rollNode.setDoubleValue(0.0);
spdNode.setDoubleValue(init_speed);
engineNode.setDoubleValue(1000);

# 4. Load model via fgcommand
#CLAUDE+ 0.22.3: modelPath may be relative to the folder fSim.nas is in, when it starts with ./ or ../, e.g. "../FGData/AI/Aircraft/Ju87/Models/ju87.xml"
#CLAUDE+ for fSim.nas in Bombable/Nasal: fSim makes it absolute from FSIM_FILE, so the add-on folder can be anywhere. Any other path goes to FlightGear as
#CLAUDE+ it is: absolute; or relative, which FlightGear's resource manager looks for under FG_ROOT (e.g. "AI/Aircraft/F-15/Models/F-15.xml"), under the
#CLAUDE+ aircraft folders for paths starting "Aircraft/", and in an add-on with "[addon=<add-on id>]path". A file fSim can check and cannot find is
#CLAUDE+ warned; FlightGear then shows no model.
var fsim_model_path = func(p) {
    if (substr(p, 0, 2) != "./" and substr(p, 0, 3) != "../") return p;
    var s = -1;
    for (var i = 0; i < size(FSIM_FILE); i += 1) if (FSIM_FILE[i] == `/` or FSIM_FILE[i] == `\\`) s = i;
    var full = substr(FSIM_FILE, 0, s + 1) ~ p;
    var st = call(func { return io.stat(full); }, [], nil, nil, var err = []);
    if (!size(err) and st == nil) print("fSim.nas: warning: no model file " ~ full);
    return full;
};
var modelPathFull = fsim_model_path(modelPath);
var spawn_config = props.Node.new({
#CLAUDE-    "path": modelPath,
    "path": modelPathFull,   #CLAUDE~ 0.22.3
    "latitude-deg-prop":   modelName ~ "/position/latitude-deg",
    "longitude-deg-prop":  modelName ~ "/position/longitude-deg",
    "elevation-ft-prop":   modelName ~ "/position/altitude-ft",
    "heading-deg-prop":    modelName ~ "/orientation/true-heading-deg",
    "pitch-deg-prop":      modelName ~ "/orientation/pitch-deg",
    "roll-deg-prop":       modelName ~ "/orientation/roll-deg",
});

fgcommand("add-model", spawn_config);
#CLAUDE+ 0.17.0: the /models/model node add-model made, found by its position property, so fSim_shutdown can remove the model
var fsim_model_node = nil;
var fsim_find_model_node = func {
    var mm = props.globals.getNode("/models");
    if (mm == nil) return nil;
    foreach (var c; mm.getChildren("model"))
        if (c.getValue("latitude-deg-prop") == modelName ~ "/position/latitude-deg") return c;
    return nil;
};
fsim_model_node = fsim_find_model_node();

#CLAUDE-print("fSim.nas: Spawned model from " ~ modelPath);
print("fSim.nas: Spawned model from " ~ modelPathFull);   #CLAUDE~ 0.22.3


########################## monitorValues ###########################

#CLAUDE~ 0.6.1: was a settimer chain inside monitorValues; now the callback of monitor_timer (one print per call)
var monitorTick = func {
    if (fS.state.monitor == nil) {
        monitor_timer.stop();
        return;
    }
    if (fS.state["manoeuvre"] != nil) var mPhase = fS.state.manoeuvre["phase"] else var mPhase = "";
    # print(sprintf("Phase: %s Gamma: %.2f Pitch %.2f Alpha: %.2f Drag: %.2f Load: %.2f Stalled %d Speed_mps: %.1f Alt_ft: %.1f Heading %.1f Roll %.1f Throttle %.1f Tick_interval %.3f",
    #CLAUDE-    print(sprintf("Phase: %s Gamma: %.2f Pitch %.2f Alpha: %.2f Drag: %.2f Load: %.2f v_stall_1g %.1f Speed_mps: %.1f Alt_ft: %.1f v_up %.1f best_climb_speed %.1f Throttle %.1f Brake %.1f Flaps %.2f Tick_interval %.3f",   #CLAUDE~ 0.8.2.1: Flaps added
    print(sprintf("Phase: %s Gamma: %.2f Pitch %.2f Alpha: %.2f Drag: %.2f Load: %.2f Roll %.1f v_stall_1g %.1f Speed_mps: %.1f Alt_ft: %.1f Heading %.1f v_up %.1f best_climb_speed %.1f Throttle %.1f Brake %.1f Flaps %.2f Tick_interval %.3f",   #CLAUDE~ 0.8.3: Roll added, for the 1.7 g low-start line-ups
    mPhase,
    fS.state.gamma_deg,
    fS.state.pitch,
    fS.state.alpha_deg,
    fS.state.drag_N,
    fS.state.n_load,
    fS.state.roll,   #CLAUDE+ 0.8.3
    # fS.state.stalled,
    v_stall_1g(fS.state),
    fS.state.speed * kts_to_mps,
    fS.state.alt_ft,
    fS.state.hdg,
    fS.state.v_up,
    # fS.state.roll,
    (fS.state.climb_cache != nil) ? fS.state.climb_cache["v"] : 0.0,
    fS.state.throttle,
    fS.state.brake,
    fS.state.flaps or 0.0,   #CLAUDE+ 0.8.2.1
    fS.state.dTime
    ));
    monitor_n += 1;
    if (monitor_n >= monitor_max) {
        monitor_timer.stop();
        fS.state.monitor = nil;
    }
};

#CLAUDE+ 0.6.1: monitorValues(count, countmax, dt) starts (or restarts) the monitor: one row now, then one per dt sim seconds until countmax
#CLAUDE+ rows have been printed. state.monitor must be non-nil, as before; it is reset to nil when the run ends.
var MONITOR_INTERVAL = 0.2;   # s, default sample interval used by start_manoeuvre
var monitor_n = 0;
var monitor_max = 0;
var monitorValues = func(count = 0, countmax = 500, dt = 1) {
    if (fS.state.monitor == nil) return;
    monitor_n = count;
    monitor_max = countmax;
    monitorTick();
    if (fS.state.monitor != nil) monitor_timer.restart(dt);
};
########################## Start flying ###########################

# 5. Create Aircraft State Instance & Register with animationManager
# Initialize the state
fS.state = create_aircraft_state(modelName, init_lat, init_lon, init_alt_ft, init_hdg, init_speed, init_throttle);

var attributes = {};
attributes[modelName] = {
    damage: 0,
    controls: {},
};

# Register object with animationManager
animationManager.register(modelName);


# Main Physics Tick Function (Runs at a slower interval, e.g., 10 Hz / 0.1s)
var physics_update_interval = 0.16; 

# 2. Wrap it in a closure for maketimer so it evaluates per tick with modelName
var physics_timer = fsim_timer(physics_update_interval, func { run_flight_physics(modelName); });   #CLAUDE~ 0.17.0: fsim_timer, was maketimer

physics_timer.simulatedTime = 1;

# Start both systems:
animationManager.startObject(modelName); # Keeps the 3D model moving smoothly per-frame
physics_timer.start();                   # Updates the physics rates 10x per second

#CLAUDE+ 0.6.1: the monitor timer (started by monitorValues). Created here, beside the physics timer, so there is exactly one.
var monitor_timer = fsim_timer(MONITOR_INTERVAL, monitorTick);   #CLAUDE~ 0.17.0: fsim_timer, was maketimer
monitor_timer.simulatedTime = 1;


########################## Start camera ###########################
#CLAUDE- 0.8.2.2: camera tracking. FlightGear orients a view from the properties named by its config paths eye-heading-deg-path, eye-pitch-deg-path
#CLAUDE- and eye-roll-deg-path, and turns the eye offsets with them. Following the model's pitch and roll made the chase camera swing up behind the
#CLAUDE- aircraft in the flare and rotate with it in a roll, which looked like a glitch. camera_track(mode, slot) sets the mode:
#CLAUDE-   "heading"  the pitch and roll paths point at a property held at 0, so the camera stays level behind the aircraft and turns with its heading
#CLAUDE-   "full"     the paths the view had before, saved on the first call, so the camera follows heading, pitch and roll as before 0.8.2.2
#CLAUDE- The zero property is written both as an absolute path and under the model root, because the view may read its paths relative to
#CLAUDE- config/root or not; either way it reads 0. The heading path is left as the view had it. The view is selected again so that FlightGear
#CLAUDE- reads the new paths. Console: fSim.camera_track("full") and fSim.camera_track("heading").
#CLAUDE- var CAMERA_TRACK      = "heading";            # default tracking mode set by setup_fSim_chase_view
#CLAUDE- var CAMERA_SLOT       = 101;                  # view slot used by setup_fSim_chase_view
#CLAUDE- var CAMERA_ZERO_PATH  = "/fsim-camera/zero-deg";
#CLAUDE- var camera_saved = nil;                       # { pitch, roll }: the view's own paths, saved on the first call
#CLAUDE- var camera_track = func(mode = "heading", slot_idx = nil) {
#CLAUDE-     if (slot_idx == nil) slot_idx = CAMERA_SLOT;
#CLAUDE-     var cfg = "/sim/view[" ~ slot_idx ~ "]/config/";
#CLAUDE-     if (camera_saved == nil)
#CLAUDE-         camera_saved = { pitch: getprop(cfg ~ "eye-pitch-deg-path") or "", roll: getprop(cfg ~ "eye-roll-deg-path") or "" };
#CLAUDE-     setprop(CAMERA_ZERO_PATH, 0.0);
#CLAUDE-     setprop(modelName ~ CAMERA_ZERO_PATH, 0.0);
#CLAUDE-     if (mode == "full") {
#CLAUDE-         setprop(cfg ~ "eye-pitch-deg-path", camera_saved.pitch);
#CLAUDE-         setprop(cfg ~ "eye-roll-deg-path", camera_saved.roll);
#CLAUDE-     } else {
#CLAUDE-         mode = "heading";
#CLAUDE-         setprop(cfg ~ "eye-pitch-deg-path", CAMERA_ZERO_PATH);
#CLAUDE-         setprop(cfg ~ "eye-roll-deg-path", CAMERA_ZERO_PATH);
#CLAUDE-     }
#CLAUDE-     if (getprop("/sim/current-view/view-number-raw") == slot_idx) view.setViewByIndex(slot_idx);
#CLAUDE-     print(sprintf("fSim: camera on view slot %d tracks %s (pitch path '%s', roll path '%s'; saved '%s', '%s')", slot_idx,
#CLAUDE-                   (mode == "full") ? "heading, pitch and roll" : "heading only",
#CLAUDE-                   getprop(cfg ~ "eye-pitch-deg-path") or "", getprop(cfg ~ "eye-roll-deg-path") or "", camera_saved.pitch, camera_saved.roll));
#CLAUDE-     return mode;
#CLAUDE- };


#CLAUDE+ 0.8.2.3: camera tracking through a proxy node. A view slot whose config/root names a node takes the eye position from root/position and its
#CLAUDE+ orientation from root/orientation, which is how 101 follows an AI model in gui_ai_views.nas. Pointed at the model, the camera turned with its pitch
#CLAUDE+ and roll; the flare then looked like a glitch. The root is now CAMERA_PROXY, filled every frame by camera_timer from the model's own nodes:
#CLAUDE+   position and heading always; pitch and roll copied in mode "full", held at 0 in mode "heading", the default.
#CLAUDE+ The 0.8.2.2 attempt changed the eye pitch and roll paths and selected the view again, which reset config/root and left the camera on the UFO.
#CLAUDE+ Nothing here selects the view; setup_fSim_chase_view still sets the root after the view has initialised.
#CLAUDE+ Console: fSim.camera_track("full") or fSim.camera_track("heading"). The proxy could later smooth or delay the camera, as gui_ai_views.nas does.
var CAMERA_TRACK = "heading";                          # tracking mode at start: "heading" or "full"
var CAMERA_PROXY = "/sim/views/ai-targets/fsim-proxy"; # view root written by camera_copy
var camera_mode  = CAMERA_TRACK;
#CLAUDE+ 0.25.2: mode "head", a pilot's head: the camera takes CAMERA_HEAD_GAIN of the model's pitch and roll, smoothed over CAMERA_HEAD_TAU_S, so a
#CLAUDE+ hard bank tilts the view part of the way and the horizon stays in sight. fSim.camera_track("head") or camera_track("head", 0.5, 0.4).
var CAMERA_HEAD_GAIN  = 0.6;    #     the part of the pitch and roll the camera takes in mode "head"
var CAMERA_HEAD_TAU_S = 0.3;    # s   and how slowly it follows
var CAMERA_MAX_DPS = 300.0;   #CLAUDE+ 0.26.5: deg/s  the head camera turns no faster than this on each axis; 60% of the Edge's 420 deg/s roll is 250
var CAMERA_VERT_DEG = 5.0;   #CLAUDE+ 0.26.5: deg  within this of the vertical the head camera's heading is wholly from the aircraft's top
#CLAUDE-var ANIM_VERT_DEG = 15.0;   #CLAUDE+ 0.26.5: deg  within this of the vertical the model is not extrapolated between ticks; the head camera's roll follows heading jumps from twice this
var camera_head = { gain: CAMERA_HEAD_GAIN, tau: CAMERA_HEAD_TAU_S, pitch: 0.0, roll: 0.0 };
#CLAUDE+ 0.25.2: the camera's pitch and roll for the model's, by mode
#CLAUDE-var camera_att = func(pitch, roll) {
var camera_att = func(pitch, roll, hdg = nil) {                      #CLAUDE~ 0.26.5: hdg
    if (camera_mode == "full") return [pitch, roll];
    if (camera_mode != "head") return [0.0, 0.0];
    var dt = getprop("/sim/time/delta-sec") or 0.02;
    var k = math.clamp(dt / math.max(camera_head.tau, 0.01), 0.0, 1.0);
    #CLAUDE+ 0.26.5: near the vertical the model's heading means little, and it can jump by up to 180 deg with its roll while the aircraft hardly moves;
    #CLAUDE+ followed as they were, the view rolled and yawed through 180 deg. The camera takes its heading there from where the aircraft's top points,
    #CLAUDE+ away from it nose up and towards it nose down, which moves smoothly and is the heading it will have when it levels out; from the nose's
    #CLAUDE+ heading below CAMERA_VERT_DEG from the vertical, blended over ANIM_VERT_DEG. The roll it follows is the model's taken from that heading
    if (hdg != nil) {
        var th = pitch * D2R;  var ps = hdg * D2R;  var ph = roll * D2R;
        var u0 = [-math.sin(th) * math.sin(ps), -math.sin(th) * math.cos(ps), math.cos(th)];
        var r0 = [math.cos(ps), -math.sin(ps), 0.0];
        var bt = v3add(v3scale(u0, math.cos(ph)), v3scale(r0, math.sin(ph)));      # the aircraft's top
        var wv = math.clamp((math.abs(pitch) - (90.0 - CAMERA_VERT_DEG - ANIM_VERT_DEG)) / ANIM_VERT_DEG, 0.0, 1.0);
        var sg = (pitch < 0.0) ? 1.0 : -1.0;
        var hx = (1.0 - wv) * math.sin(ps) + wv * sg * bt[0];
        var hy = (1.0 - wv) * math.cos(ps) + wv * sg * bt[1];
        var pc = (hx * hx + hy * hy > 1e-8) ? math.atan2(hx, hy) : ps;
        var u1 = [-math.sin(th) * math.sin(pc), -math.sin(th) * math.cos(pc), math.cos(th)];
        var r1 = [math.cos(pc), -math.sin(pc), 0.0];
        roll = math.atan2(v3dot(bt, r1), v3dot(bt, u1)) * R2D;
        #CLAUDE+ the heading smoothed as the pitch and roll are, and each no faster than CAMERA_MAX_DPS
        if (camera_head["hdg"] == nil) camera_head.hdg = wrap360(pc * R2D);
        var cm = CAMERA_MAX_DPS * dt;
        camera_head.hdg = wrap360(camera_head.hdg + math.clamp(k * wrap180(pc * R2D - camera_head.hdg), -cm, cm));
    }
#CLAUDE-    camera_head.pitch += k * (camera_head.gain * pitch - camera_head.pitch);
#CLAUDE-    camera_head.roll = wrap180(camera_head.roll + k * wrap180(camera_head.gain * wrap180(roll) - camera_head.roll));
    var cm2 = CAMERA_MAX_DPS * dt;                                   #CLAUDE~ 0.26.5: no faster than CAMERA_MAX_DPS
    camera_head.pitch += math.clamp(k * (camera_head.gain * pitch - camera_head.pitch), -cm2, cm2);
    camera_head.roll = wrap180(camera_head.roll + math.clamp(k * wrap180(camera_head.gain * wrap180(roll) - camera_head.roll), -cm2, cm2));
    return [camera_head.pitch, camera_head.roll, (hdg != nil) ? camera_head.hdg : nil];   #CLAUDE~ 0.26.5: and its heading
};
var camera_nodes = nil;                                # proxy output nodes, created on the first call
var camera_copy = func {
    if (camera_nodes == nil) {
        var p = props.globals.getNode(CAMERA_PROXY, 1);
        camera_nodes = { lat: p.getNode("position/latitude-deg", 1), lon: p.getNode("position/longitude-deg", 1),
                         alt: p.getNode("position/altitude-ft", 1), hdg: p.getNode("orientation/heading-deg", 1),
                         thdg: p.getNode("orientation/true-heading-deg", 1), pitch: p.getNode("orientation/pitch-deg", 1),
                         roll: p.getNode("orientation/roll-deg", 1) };
    }
    var c = camera_nodes;
    var h = hdgNode.getValue() or 0.0;
    c.lat.setDoubleValue(latNode.getValue() or 0.0);
    c.lon.setDoubleValue(lonNode.getValue() or 0.0);
    c.alt.setDoubleValue(altNode.getValue() or 0.0);
    c.hdg.setDoubleValue(h);
    c.thdg.setDoubleValue(h);
#CLAUDE-    c.pitch.setDoubleValue((camera_mode == "full") ? (pitchNode.getValue() or 0.0) : 0.0);
#CLAUDE-    c.roll.setDoubleValue((camera_mode == "full") ? (rollNode.getValue() or 0.0) : 0.0);
#CLAUDE-    var ca = camera_att(pitchNode.getValue() or 0.0, rollNode.getValue() or 0.0);   #CLAUDE~ 0.25.2: by mode, "head" included
    var ca = camera_att(pitchNode.getValue() or 0.0, rollNode.getValue() or 0.0, h);   #CLAUDE~ 0.26.5: the heading too
    if (size(ca) > 2 and ca[2] != nil) { c.hdg.setDoubleValue(ca[2]);  c.thdg.setDoubleValue(ca[2]); }   #CLAUDE+ 0.26.5: the head camera's own heading
    c.pitch.setDoubleValue(ca[0]);
    c.roll.setDoubleValue(ca[1]);
};
#CLAUDE- var camera_timer = maketimer(0, camera_copy);          # every frame
#CLAUDE+ 0.8.2.4: the per-frame update, called by the animation manager's on_frame hook with the values it has just written to the model
var camera_frame = func(lat, lon, alt, hdg, pitch, roll) {
    if (camera_nodes == nil) camera_copy();               # creates the nodes
    var c = camera_nodes;
    c.lat.setDoubleValue(lat);  c.lon.setDoubleValue(lon);  c.alt.setDoubleValue(alt);
    c.hdg.setDoubleValue(hdg);  c.thdg.setDoubleValue(hdg);
#CLAUDE-    c.pitch.setDoubleValue((camera_mode == "full") ? pitch : 0.0);
#CLAUDE-    c.roll.setDoubleValue((camera_mode == "full") ? roll : 0.0);
    var ca = camera_att(pitch, roll);   #CLAUDE~ 0.25.2: by mode, "head" included
    c.pitch.setDoubleValue(ca[0]);
    c.roll.setDoubleValue(ca[1]);
};

#CLAUDE+ 0.8.2.4: FlightGear re-initialises a view each time it is selected, and the root it then finds is not the proxy: after cycling to the tower
#CLAUDE+ view and back, "AI view" showed the UFO. This sets config/root to the proxy again, after the same delay setup_fSim_chase_view uses, whenever the
#CLAUDE+ slot becomes the current view. The slot is recognised by view-number-raw, the n of /sim/view[n], or failing that by the view name.
#CLAUDE- var CAMERA_ROOT_DELAY_S = 0.1;   # s  delay after a view change before config/root is set, past FGView::init()
var CAMERA_ROOT_FRAMES       = 2;    # frames after a view change before config/root is first set   #CLAUDE+ 0.8.2.5: was CAMERA_ROOT_DELAY_S 0.1 s
var CAMERA_ROOT_CHECK_FRAMES = 10;   # frames after the change during which the root is set again if the view has reset it   #CLAUDE+ 0.8.2.5
var camera_is_current = func(slot_idx) {
    var raw = getprop("/sim/current-view/view-number-raw");
    if (raw != nil) return (raw == slot_idx);
    var nm = getprop("/sim/view[" ~ slot_idx ~ "]/name");
    return (nm != nil and getprop("/sim/current-view/name") == nm);
};
#CLAUDE~ 0.8.2.5: frame-counted. A settimer with delay 0 runs on the next frame. From frame CAMERA_ROOT_FRAMES to CAMERA_ROOT_CHECK_FRAMES the root is
#CLAUDE+ set whenever it is not the proxy, so it is written once normally, and again only if the view initialises later and resets it.
#CLAUDE- var camera_set_root = func(slot_idx) {
#CLAUDE-     settimer(func {
#CLAUDE-         if (camera_is_current(slot_idx)) setprop("/sim/view[" ~ slot_idx ~ "]/config/root", CAMERA_PROXY);
#CLAUDE-     }, CAMERA_ROOT_DELAY_S);
#CLAUDE- };
var camera_set_root = func(slot_idx, frame = 0) {
    if (frame > CAMERA_ROOT_CHECK_FRAMES or !camera_is_current(slot_idx)) return;
    var p = "/sim/view[" ~ slot_idx ~ "]/config/root";
    if (frame >= CAMERA_ROOT_FRAMES and getprop(p) != CAMERA_PROXY) setprop(p, CAMERA_PROXY);
    settimer(func { camera_set_root(slot_idx, frame + 1); }, 0);
};
var camera_listener = nil;
#CLAUDE~ 0.25.2: mode "head" added, with its gain and time constant
var camera_track = func(mode = "heading", gain = nil, tau_s = nil) {
#CLAUDE-    camera_mode = (mode == "full") ? "full" : "heading";
#CLAUDE-    print("fSim: chase camera tracks " ~ ((camera_mode == "full") ? "heading, pitch and roll" : "heading only"));
    camera_mode = (mode == "full" or mode == "head") ? mode : "heading";
    if (gain != nil) camera_head.gain = math.clamp(gain, 0.0, 1.0);
    if (tau_s != nil) camera_head.tau = math.max(tau_s, 0.0);
    camera_head.hdg = nil;                                           #CLAUDE+ 0.26.5: the head camera's own heading starts again from the model's
    print("fSim: chase camera tracks " ~ ((camera_mode == "full") ? "heading, pitch and roll" : ((camera_mode == "head")
          ? sprintf("heading, and %.0f%% of pitch and roll smoothed over %.2f s, as a pilot's head", 100.0 * camera_head.gain, camera_head.tau) : "heading only")));
    return camera_mode;
};

# Configure and activate a dynamic chase view slot for F15 matching Bombable's architecture
var setup_fSim_chase_view = func(slot_idx, mName) {
    # 1. Ensure the view slot configuration path exists
    var raw_slot_prop = "/sim/views/ai-targets/slot-" ~ slot_idx;

    setprop(raw_slot_prop, mName);

    setprop("/sim/view[" ~ slot_idx ~ "]/config/x-offset-m", 0);
    setprop("/sim/view[" ~ slot_idx ~ "]/config/y-offset-m", 0);
    setprop("/sim/view[" ~ slot_idx ~ "]/config/z-offset-m", -16);

    setprop("/sim/view[" ~ slot_idx ~ "]/config/eye-lat-deg", 0);
    setprop("/sim/view[" ~ slot_idx ~ "]/config/eye-lon-deg", 0);
    setprop("/sim/view[" ~ slot_idx ~ "]/config/eye-alt-ft", 0);
    setprop("/sim/view[" ~ slot_idx ~ "]/config/target-y-offset-m", 0);
    setprop("/sim/view[" ~ slot_idx ~ "]/config/target-z-offset-m", 0);

    #CLAUDE+ 0.8.2.3: fill the proxy before the view binds to it, then every frame
    camera_copy();
#CLAUDE-    camera_timer.start();
    attributes[mName].controls.animation.on_frame = camera_frame;   #CLAUDE+ 0.8.2.4: every frame, from the animation manager
    #CLAUDE+ 0.8.2.4: set the root again whenever this slot is selected
    if (camera_listener == nil)
        camera_listener = fsim_listen("/sim/current-view/view-number", func { camera_set_root(slot_idx); }, 0, 0);   #CLAUDE~ 0.17.0: fsim_listen, was setlistener

    # 6. Switch active camera to this slot
    view.setViewByIndex(slot_idx);

    # Defer root path assignment past FGView::init() reset cycle
    settimer(func {
#CLAUDE-        setprop("/sim/view[" ~ slot_idx ~ "]/config/root", mName);
#CLAUDE-        camera_track(CAMERA_TRACK, slot_idx);   #CLAUDE+ 0.8.2.2: after the root, so the view is not reset over it
        setprop("/sim/view[" ~ slot_idx ~ "]/config/root", CAMERA_PROXY);   #CLAUDE~ 0.8.2.3: the proxy, was mName
    }, 0.1);
    print("fSim: Chase camera successfully bound to " ~ mName ~ " on View Slot " ~ slot_idx);
};

setup_fSim_chase_view(101, modelName);

# Automatically load a nasal console
if (!FSIM_SWITCHING) settimer(func {   #CLAUDE~ 0.17.0: not again after a switch_aircraft reload
    fgcommand("dialog-show", props.Node.new({"dialog-name": "nasal-console"}));

# Open multiple property browsers at specific paths
var paths = [
    "/position",
    "/orientation",
    "/velocities",
    "/controls/manoeuvres",
];

foreach (var path; paths) {
    # Fetch the Property Node object for the given path
    var node = props.globals.getNode(modelName ~ path);
    
    if (node != nil) {
        # Opens a new property browser dialog focused on the specified node
        gui.property_browser(node);
        }
    }
}, 10);

########################## register_manoeuvre_listeners ###########################
# Example listener registration (adapt the node path to your controls node):

  var register_manoeuvre_listeners = func(mName, self) {
#CLAUDE-      foreach (var name; ["loop", "immelmann", "aileron_roll", "split_s", "climb", "dive", "lineup", "takeoff", "landing"]) {   #CLAUDE~ 0.7.4.1: the node is now controls/manoeuvres/lineup; 0.8.1: takeoff added; 0.8.2: landing
      foreach (var name; ["loop", "immelmann", "aileron_roll", "split_s", "climb", "dive", "lineup", "takeoff", "landing", "chandelle", "barrel_roll"]) {   #CLAUDE~ 0.19.0: chandelle added; 0.20.0: barrel_roll
          (func(name) {
              var node = props.globals.getNode(mName ~ "/controls/manoeuvres/" ~ name, 1);
              node.setBoolValue(0);
              fsim_listen(node, func(n) {   #CLAUDE~ 0.17.0: fsim_listen, was setlistener
                  if (n.getBoolValue()) {
                    var opts = {};
                    if (contains(self, "manoeuvre_opts")) opts = self.manoeuvre_opts;
                    start_manoeuvre(mName, self, name, opts);
                    n.setBoolValue(0);
                  }
              }, 0, 0);
          })(name);
      }
      #CLAUDE+ 0.22.3: an abort switch beside the manoeuvre switches: setting controls/manoeuvres/abort calls abort_manoeuvre()
      var anode = props.globals.getNode(mName ~ "/controls/manoeuvres/abort", 1);
      anode.setBoolValue(0);
      fsim_listen(anode, func(n) {
          if (n.getBoolValue()) {
              abort_manoeuvre();
              n.setBoolValue(0);
          }
      }, 0, 0);
  };

########################## dispatcher ###########################
# Call from the listeners on the model's controls node. One manoeuvre at a time.
# Returns the manoeuvre hash, or nil if it was refused or one is already running.

var GROUND_MANOEUVRES = { takeoff: 1 };   #CLAUDE+ 0.8.0: manoeuvres that may start on the ground
#CLAUDE+ 0.22.2: stops the running manoeuvre, from the console: fSim.abort_manoeuvre(), or fSim.course_abort() for a course. A manoeuvre with an
#CLAUDE+ abort function in its hash ends itself, as a course does with course_finish(..., "aborted"): its results are recorded and it hands over
#CLAUDE+ to cruise. Any other is ended here: out of wind-axes mode, the attitude normalised, and cruise told to hold the heading, height and
#CLAUDE+ speed it has now, on auto throttle; on the ground the throttle is closed and the wheel brakes put on. Setting fS.state.manoeuvre to nil
#CLAUDE+ by hand leaves wind-axes mode on and cruise flying its old targets.
var abort_manoeuvre = func {
    var self = fS.state;
    var m = self.manoeuvre;
    if (m == nil) { print("abort: no manoeuvre is running");  return 0; }
    print("abort: " ~ m.name ~ (m["phase"] != nil ? " in phase " ~ m.phase : ""));
    if (m["abort"] != nil) { m.abort(self, m);  return 1; }
    self.wind_att = nil;  self.wa_mu = nil;  self.wa_l = nil;  self.aerobatic = 0;   #CLAUDE~ 0.26.0: wa_l cleared too
    normalise_attitude(self);
    self.manoeuvre = nil;
    if (self["on_ground"]) { self.throttle = 0.0;  self.auto_throttle = 0;  self.wheel_brake = 1.0;  return 1; }
    self.tgt_heading = self.hdg;
    self.tgt_altitude_ft = self.alt_ft;
    self.tgt_speed = self.speed;  self.auto_throttle = 1;
    return 1;
};

var course_abort = func {
    var m = fS.state.manoeuvre;
    if (m == nil or m.name != "course") { print("course_abort: no course is being flown");  return 0; }
    return abort_manoeuvre();
};

var start_manoeuvre = func(mname, self, name, opts = nil) {
    if (self.manoeuvre != nil) {
        print("Manoeuvre " ~ self.manoeuvre.name ~ " is already running");
        return nil;
    }
    if (self["on_ground"] and !contains(GROUND_MANOEUVRES, name)) {   #CLAUDE+ 0.8.0
        print("Manoeuvre " ~ name ~ " refused: the aircraft is on the ground");
        return nil;
    }
    var ret = nil;
    if (name == "loop")              ret = start_loop(self, opts);
    else if (name == "immelmann")    ret = start_immelmann(self, opts);
    else if (name == "aileron_roll") ret = start_aileron_roll(self, opts);
    else if (name == "split_s")      ret = start_split_s(self, opts);
    else if (name == "climb")        ret = start_climb(self, opts);   #CLAUDE+ 0.4.0
    else if (name == "dive")         ret = start_dive(self, opts);    #CLAUDE+ 0.6.0
    else if (name == "lineup")       ret = start_lineup(self, opts);   #CLAUDE+ 0.7.3   #CLAUDE~ 0.7.4.1: renamed from approach
    else if (name == "takeoff")      ret = start_takeoff(self, opts);  #CLAUDE+ 0.8.1
    else if (name == "landing")      ret = start_landing(self, opts);  #CLAUDE+ 0.8.2
    else if (name == "land")         ret = start_land(self, opts);     #CLAUDE+ 0.8.2
    else if (name == "curve")        ret = start_curve_carrier(self, opts);   #CLAUDE+ 0.15.0
    else if (name == "chandelle")    ret = start_chandelle(self, opts);   #CLAUDE+ 0.19.0
    else if (name == "barrel_roll")  ret = start_barrel_roll(self, opts);   #CLAUDE+ 0.20.0
    else if (name == "course")       ret = start_course(self, opts);   #CLAUDE+ 0.22.0
    else if (name == "race")         ret = start_race(self, opts);     #CLAUDE+ 0.25.1
    else {
        print("Unknown manoeuvre: " ~ name);
        return nil;
    }
    if (ret == nil) return ret;
    self.pre_manoeuvre = { auto: self.auto_throttle, thr: self.throttle };   #CLAUDE~ 0.3.0: cruise() restores this when the manoeuvre ends
    print("Starting ", name, " for ", mname, " manoeuvre options ...");
    if (opts != nil) debug.dump(opts) else print("No options defined using defaults");
    print("Dumping aircraft performance parameters ...");
    debug.dump(self.perf);
    print("Monitoring flight parameters ...");
    monitorValues(0, (opts != nil and opts["monitor_rows"] != nil) ? opts["monitor_rows"] : 500, MONITOR_INTERVAL);   #CLAUDE~ 0.7.1: option monitor_rows, default 500 (rows at 0.2 s: an approach plus a dive can need more); was monitorValues(0, 300, 1) in 0.6.0
    return self.manoeuvre;
};

########################## series runner (0.7.2) ###########################
#CLAUDE+ TEST CODE, not part of the flight model. run_series(name, cases, sopts) runs ONE kind of manoeuvre again and again from a repeatable start
#CLAUDE+ and prints one row per case, so a batch can run unattended (speed-up works: it runs on simulated physics ticks, no timer).
#CLAUDE+   name  : any manoeuvre start_manoeuvre knows: dive, loop, immelmann, aileron_roll, split_s, climb, lineup
#CLAUDE+   cases : vector of { label, opts, start }. opts = the manoeuvre's own options. start = { lat, lon, alt_ft, speed_kt, hdg, throttle }; 
#CLAUDE+   a missing value is the value the aircraft had when run_series was called
#CLAUDE+   sopts : { settle (time in sec of level flight before each manoeuvre, default 3), max_s (time limit per case, default 180),
#CLAUDE+           on_done: a function called with series.results when the series ends, 0.7.4.2.1 }
#CLAUDE+ series_cases(key, values, base_opts, base_start, where) builds the cases for a one-parameter sweep of an option (where "opts", the default)
#CLAUDE+ or of a start value (where "start"), e.g. series_cases("dive_angle_deg", [50, 60, 70], { pullout_agl_ft: 2000 }).
#CLAUDE+ Each case puts the aircraft back at the start, settles, starts the manoeuvre and waits for it to end. The row gives the outcome, the
#CLAUDE+ duration, altitudes, speeds, peak load and, for each phase, the altitude, speed and time of the tick on which the phase began
#CLAUDE+ (the state the controller saw when it changed phase). run_series_stop() abandons a series (a manoeuvre already running carries on).
#CLAUDE+ Results are also kept in series.results. Throttle mode (manual or auto) is the one in force when run_series was called.
var series = {
    running: 0, name: "", cases: [], i: 0, settle: 3.0, max_s: 180.0, home: 1, results: [],
    on_done: nil,   #CLAUDE+ 0.7.4.2.1
    base: nil, start: nil, phase: "idle", t: 0.0, t_run: 0.0, last_phase: nil, phases: "",
    alt0: 0.0, prev_alt: 0.0, prev_v: 0.0, min_alt: 0.0, max_v: 0.0, max_n: 0.0
};

var series_cases = func(key, values, base_opts = nil, base_start = nil, where = "opts") {
    var out = [];
    foreach (var val; values) {
        var o = {};  var st = {};
        if (base_opts != nil)  foreach (var k; keys(base_opts))  o[k]  = base_opts[k];
        if (base_start != nil) foreach (var k; keys(base_start)) st[k] = base_start[k];
        if (where == "start") st[key] = val; else o[key] = val;
        append(out, { label: key ~ "=" ~ val, opts: o, start: st });
    }
    return out;
};

# Put the aircraft back at the start of a case, in place (the listeners and the monitor keep their reference to the state hash).
var series_reset_state = func(base, start) {
    var st = fS.state;
    var fresh = create_aircraft_state(modelName, start.lat, start.lon, start.alt_ft, start.hdg, start.speed_kt, start.throttle);   #CLAUDE~ 0.7.3: start.lat and lon (were base.lat, base.lon)
    foreach (var k; keys(fresh)) {
        if (k == "perf" or k == "tNode" or k == "monitor" or k == "callsign") continue;
        st[k] = fresh[k];
    }
    st.auto_throttle = base.auto_throttle;
    st.wind_att = nil;  st.wa_mu = nil;  st.wa_l = nil;   #CLAUDE+ 0.20.0: out of wind-axes mode; 0.26.0: wa_l too
    st.hold_f = nil;  st.gamma_gust_f = nil;  st.gamma_ctl_deg = nil;   #CLAUDE+ 0.18.1: the speed hold's and the path angle's filters start again from the new state
    turb_reset();   #CLAUDE+ 0.13.0: the same gusts each run from a manoeuvre start
    #CLAUDE+ 0.12.0: start.speed_kt is the airspeed; the velocity over the earth adds the wind at the start point
    var w = wind_here(st);
    st.v_east += w.e;  st.v_north += w.n;  st.wind_e = w.e;  st.wind_n = w.n;
    latNode.setDoubleValue(start.lat);
    lonNode.setDoubleValue(start.lon);
    altNode.setDoubleValue(start.alt_ft);
    hdgNode.setDoubleValue(start.hdg);
    pitchNode.setDoubleValue(0.0);
    rollNode.setDoubleValue(0.0);
    spdNode.setDoubleValue(start.speed_kt);
    var anim = attributes[modelName].controls["animation"];
    if (anim != nil) {
        anim.dLat = 0.0;  anim.dLon = 0.0;  anim.dAlt = 0.0;
        anim.dHdg = 0.0;  anim.dPitch = 0.0;  anim.dRoll = 0.0;
    }
    return st;
};

var series_next = func(self) {
    var s = series;
    var c = s.cases[s.i];
    var b = s.base;
    var st = c["start"] or {};
    s.start = { lat:      (st["lat"]      != nil) ? st["lat"]      : b.lat,    #CLAUDE+ 0.7.3: start lat and lon (default: where run_series was called)
                lon:      (st["lon"]      != nil) ? st["lon"]      : b.lon,
                alt_ft:   (st["alt_ft"]   != nil) ? st["alt_ft"]   : b.alt_ft,
                speed_kt: (st["speed_kt"] != nil) ? st["speed_kt"] : b.speed_kt,
                hdg:      (st["hdg"]      != nil) ? st["hdg"]      : b.hdg,
                throttle: (st["throttle"] != nil) ? st["throttle"] : b.throttle };
    series_reset_state(b, s.start);
    s.phase = "settle";  s.t = 0.0;
};

var series_row = func(self, outcome) {
    var s = series;
    var c = s.cases[s.i];
    var v = self.speed * kts_to_mps;
    var la = self["last_lineup"];
    var ap = (la == nil) ? "" : sprintf(" | lineup %s%s: xt %+.0f m, dh %+.0f ft, dv %+.1f m/s, dpsi %+.1f deg", la.outcome, (la.reason == "") ? "" : " (" ~ la.reason ~ ")", la.xt, la.dh_ft, la.dv, la.dpsi);   #CLAUDE+ 0.7.3; #CLAUDE~ 0.7.4.1: lineup
    if (la != nil and (la["repos"] or 0) > 0) ap = ap ~ " | after a reposition (" ~ la.first_reason ~ ")";   #CLAUDE+ 0.7.4.2
    print(sprintf("SERIES %2d/%d %-18s %-8s %6.1f s | alt %6.0f > min %6.0f > end %6.0f ft | speed max %5.1f end %5.1f m/s | load max %4.1f | %s%s",
                  s.i + 1, size(s.cases), c["label"] or "", outcome, s.t_run, s.alt0, s.min_alt, self.alt_ft, s.max_v, v, s.max_n, s.phases, ap));
    append(s.results, { label: c["label"], outcome: outcome, t: s.t_run, alt0: s.alt0, min_alt: s.min_alt, end_alt: self.alt_ft,
                        max_v: s.max_v, end_v: v, max_n: s.max_n, phases: s.phases, lineup: la,   #CLAUDE~ 0.7.4.1: key was approach
                        land: self["last_landing"], flaps: self["flaps"] });                      #CLAUDE+ 0.8.2.6: runway landing result and flap position
    s.i += 1;
    if (s.i >= size(s.cases)) {
        s.running = 0;  s.phase = "idle";
        print("SERIES done: " ~ size(s.cases) ~ " cases");
        if (s.home) {
            series_reset_state(s.base, s.base);   # base has the same keys as a case start
            print("SERIES: aircraft back at the start position");
        }
        if (s.on_done != nil) s.on_done(s.results);   #CLAUDE+ 0.7.4.2.1
    } else {
        series_next(self);
    }
};

var series_launch = func(self) {
    var s = series;
    var c = s.cases[s.i];
    s.t_run = 0.0;  s.last_phase = nil;  s.phases = "";
    s.alt0 = self.alt_ft;  s.prev_alt = self.alt_ft;  s.prev_v = self.speed * kts_to_mps;
    s.min_alt = self.alt_ft;  s.max_v = s.prev_v;  s.max_n = 0.0;
#CLAUDE-    var m = start_manoeuvre(modelName, self, s.name, c["opts"]);
    var m = start_manoeuvre(modelName, self, c["name"] or s.name, c["opts"]);   #CLAUDE~ 0.8.2.6: a case may name its own manoeuvre
    if (m == nil) {
        series_row(self, "REFUSED");
        return;
    }
    s.phase = "run";
};

# Called by run_flight_physics after every physics tick while a series is running.
var series_step = func(self, dt) {
    var s = series;
    if (s.phase == "settle") {
        s.t += dt;
        if (s.t >= s.settle) series_launch(self);
        return;
    }
    if (s.phase != "run") return;
    s.t_run += dt;
    var m = self.manoeuvre;
    if (m != nil) {
        var ph = (m["phase"] == nil) ? "-" : m["phase"];
        if (ph != s.last_phase) {
            s.phases = s.phases ~ (s.phases == "" ? "" : " > ") ~ sprintf("%s %.0f ft %.0f m/s %.1f s", ph, s.prev_alt, s.prev_v, s.t_run - dt);
            s.last_phase = ph;
        }
    }
    var v = self.speed * kts_to_mps;
    if (self.alt_ft < s.min_alt) s.min_alt = self.alt_ft;
    if (v > s.max_v) s.max_v = v;
    if ((self.n_load or 0.0) > s.max_n) s.max_n = self.n_load;
    s.prev_alt = self.alt_ft;  s.prev_v = v;
    if (m == nil) {
        series_row(self, "ended");
    } else if (s.t_run > s.max_s) {
        self.manoeuvre = nil;  self.aerobatic = 0;  self.brake_cmd = 0;
        series_row(self, "TIMEOUT");
    }
};

var run_series = func(name, cases, sopts = nil) {
    var s = series;
    sopts = sopts or {};
    var st = fS.state;
    if (s.running) {
        print("A series is already running (run_series_stop() abandons it)");
        return nil;
    }
    if (st.manoeuvre != nil) {
        print("Series not started: manoeuvre " ~ st.manoeuvre.name ~ " is running");
        return nil;
    }
    if (cases == nil or size(cases) == 0) {
        print("Series not started: no cases");
        return nil;
    }
    var pos = own_position(st);
    s.base = { lat: pos.lat, lon: pos.lon, alt_ft: st.alt_ft, speed_kt: st.speed, hdg: st.hdg, throttle: st.throttle, auto_throttle: st.auto_throttle };
    s.name = name;  s.cases = cases;  s.i = 0;  s.results = [];
    s.settle = (sopts["settle"] != nil) ? sopts["settle"] : 3.0;
    s.max_s  = (sopts["max_s"]  != nil) ? sopts["max_s"]  : 180.0;
    s.home   = (sopts["home"]   != nil) ? sopts["home"]   : 1;
    s.on_done = sopts["on_done"];   #CLAUDE+ 0.7.4.2.1
    print(sprintf("SERIES start: %d cases of %s from %.5f, %.5f at %.0f ft, %.0f kt, heading %.0f, settle %.1f s", size(cases), name,
                  pos.lat, pos.lon, st.alt_ft, st.speed, st.hdg, s.settle));
    series_next(st);
    s.running = 1;
    return size(cases);
};

var run_series_stop = func(home = 0) {
    series.running = 0;  series.phase = "idle";
    print("SERIES stopped");
    if (home and series.base != nil) {
        series_reset_state(series.base, series.base);   # also ends any manoeuvre: the state is rebuilt
        print("SERIES: aircraft back at the start position");
    }
};

########################## reposition tests (0.7.4.2.1) ###########################
#CLAUDE+ TEST CODE, not part of the flight model. From the console: fSim.test_reposition() runs all nine cases, fSim.test_reposition([3, 7]) only those numbers.
#CLAUDE+ Each case is one line-up through the series runner, so speed-up works; the report prints by itself when the series ends.
#CLAUDE+ The references are synthetic hashes placed relative to where the aircraft is when test_reposition is called, measured along its heading.
#CLAUDE+ Lengths scale with the turn radius R at the test speed, so any profile can run the cases. The test speed v is cruise_speed_mps if the profile has
#CLAUDE+ it, else 0.75 x the max speed, and at least 1.4 x the 1 g stall speed; every case starts at v on the present heading and altitude.
#CLAUDE+ A case passes when its outcome matches: REFUSED, or the outcome left in state.last_lineup, gate or abort, with the expected number of
#CLAUDE+ repositions; when a reposition is expected the phase list must also show reposition_out.
#CLAUDE+ Not covered: reference lost cannot happen with a synthetic reference; too slow and timeout are not induced. All three skip the reposition by design.
#CLAUDE+   1 default_ok             reposition not asked for, good geometry             -> gate, 0 repositions
#CLAUDE+   2 default_past_gate      reposition not asked for, aircraft past the gate    -> REFUSED: reposition is off by default
#CLAUDE+   3 bad_start_past_gate    as 2 with on_abort reposition                       -> gate after 1 reposition
#CLAUDE+   4 bad_start_late         gate 10 s ahead, 1.5 R off the line                 -> gate after 1 reposition
#CLAUDE+   5 abort_not_established  as 4 but 15 s ahead and force = 1, so phase 0 is skipped and the intercept phase aborts in flight -> gate after 1 reposition
#CLAUDE+   6 one_reposition_only    gate heading tolerance negative, so never met       -> abort after 1 reposition, then the go-around
#CLAUDE~ 0.7.4.2.2: case 6 used tolerances of 0.1 m, 0.5 ft and 0.05 deg, which a synthetic straight line flown from the line itself met exactly
#CLAUDE+   7 moving_bad_start       reference moving at 20 kt on the heading, line from astern, aircraft past the gate -> gate after 1 reposition
#CLAUDE+   8 moving_too_fast        reference moving 15 m/s faster than v               -> REFUSED: a reposition cannot close on it
#CLAUDE+   9 glide_bad_start        3 degree glide line, aircraft past the gate         -> gate after 1 reposition, start point at the glide path height
var test_reposition_run = { cases: [] };

var test_reposition_cases = func(st) {
    var v   = math.max(st.perf["cruise_speed_mps"] or 0.75 * st.perf.max_speed_mps, 1.4 * v_stall_1g(st));
    var R   = v / math.max(turn_rate_max(st, v), 0.001);
    var pos = own_position(st);
    var H   = st.hdg;
    var sH  = math.sin(H * D2R);  var cH = math.cos(H * D2R);
    var alt = st.alt_ft;
    var G   = R;                                                 # gate distance before the reference
    # synthetic reference D m ahead along the heading and Y m to the right, at alt_ft, moving at spd_mps on heading H
    var mkref = func(D, Y, alt_ft, spd_mps = 0.0) {
        var ll = lat_lon_at(pos.lat, pos.lon, D * sH + Y * cH, D * cH - Y * sH);
        return { lat: ll.lat, lon: ll.lon, alt_ft: alt_ft, hdg: H, spd_kt: spd_mps / kts_to_mps };
    };
    # common options: level line on the present heading, gate at the start altitude, line-up speed v; o adds or overrides
    var mkopts = func(o) {
        var r = { course_deg: H, gate_m: G, gate_alt_ft: alt, speed_mps: v, monitor_rows: 1 };
        foreach (var k; keys(o)) r[k] = o[k];
        return r;
    };
    var start = { speed_kt: v / kts_to_mps, hdg: H, alt_ft: alt };
    var low = alt - 2000.0;                                      # reference height below the start altitude
    var c = [
        { label: "1 default_ok",            expect: { outcome: "gate", repos: 0 },
          opts: mkopts({ ref: mkref(G + 60.0 * v, 0.2 * R, low) }) },
        { label: "2 default_past_gate",     expect: { outcome: "REFUSED", repos: 0 },
          opts: mkopts({ ref: mkref(-R, 0.0, low) }) },
        { label: "3 bad_start_past_gate",   expect: { outcome: "gate", repos: 1 },
          opts: mkopts({ ref: mkref(-R, 0.0, low), on_abort: "reposition" }) },
        { label: "4 bad_start_late",        expect: { outcome: "gate", repos: 1 },
          opts: mkopts({ ref: mkref(G + 10.0 * v, 1.5 * R, low), on_abort: "reposition" }) },
        { label: "5 abort_not_established", expect: { outcome: "gate", repos: 1 },
          opts: mkopts({ ref: mkref(G + 15.0 * v, 2.0 * R, low), on_abort: "reposition", force: 1 }) },
        { label: "6 one_reposition_only",   expect: { outcome: "abort", repos: 1 },
          opts: mkopts({ ref: mkref(G + 60.0 * v, 0.0, low), on_abort: "reposition", gate_hdg_deg: -1.0 }) },   #CLAUDE~ 0.7.4.2.2: a negative heading tolerance can never be met
        { label: "7 moving_bad_start",      expect: { outcome: "gate", repos: 1 },
          opts: mkopts({ ref: mkref(-R, 0.0, low, 20.0 * kts_to_mps), course_rel: 1, course_deg: 0.0, on_abort: "reposition" }) },
        { label: "8 moving_too_fast",       expect: { outcome: "REFUSED", repos: 0 },
          opts: mkopts({ ref: mkref(G + 60.0 * v, 0.0, low, v + 15.0), on_abort: "reposition" }) },
        { label: "9 glide_bad_start",       expect: { outcome: "gate", repos: 1 },
          opts: mkopts({ ref: mkref(-R, 0.0, low), glide_deg: 3.0, gate_alt_ft: nil, on_abort: "reposition" }) }
    ];
    foreach (var x; c) x.start = start;
    print(sprintf("REPOSITION TESTS: v %.0f m/s, turn radius %.0f m, gate %.0f m before the reference, heading %.0f, %.0f ft", v, R, G, H, alt));
    return c;
};

var test_reposition_report = func(results) {
    var cases = test_reposition_run.cases;
    var npass = 0;
    print("REPOSITION TEST RESULTS");
    forindex (var i; results) {
        var r  = results[i];
        var e  = cases[i].expect;
        var la = r.lineup;
        var got  = (r.outcome == "REFUSED") ? "REFUSED" : ((la == nil) ? r.outcome : la.outcome);
        var nrep = (la == nil) ? 0 : (la["repos"] or 0);
        var ok = (got == e.outcome) and (e.outcome == "REFUSED" or nrep == e.repos);
        if (ok and e.repos > 0 and find("reposition_out", r.phases) < 0) ok = 0;   # the reposition must show in the phase list
        if (ok) npass += 1;
        var why = (la == nil) ? "" : (la.reason or "");
        var first = (la == nil) ? "" : (la["first_reason"] or "");
        print(sprintf("%s %-24s expected %s, %d repos; got %s, %d repos%s%s",
                      ok ? "PASS" : "FAIL", r.label, e.outcome, e.repos, got, nrep,
                      (why == "") ? "" : "; reason: " ~ why, (first == "") ? "" : "; reposition after: " ~ first));
    }
    print(sprintf("REPOSITION TESTS: %d of %d passed", npass, size(results)));
};

var test_reposition = func(which = nil) {
    var st  = fS.state;
    var all = test_reposition_cases(st);
    var cases = [];
    if (which == nil) cases = all;
    else foreach (var n; which) if (n >= 1 and n <= size(all)) append(cases, all[n - 1]);
    test_reposition_run.cases = cases;
    return run_series("lineup", cases, { max_s: 900, on_done: test_reposition_report });
};

########################## line-up Monte Carlo bench (0.7.4.3) ###########################
#CLAUDE+ TEST CODE, not part of the flight model. fSim.test_lineup_mc(n, seed, mopts) flies n line-ups from randomly dispersed starts through the series
#CLAUDE+ runner and prints the statistics of the errors at the gate when the series ends. The same seed gives the same cases on the same profile, heading
#CLAUDE+ and position, so a change to the line-up can be compared case by case. Example: fSim.test_lineup_mc(30, 1).
#CLAUDE+ Geometry, all relative to where the aircraft is when the bench is called: the line runs along the present heading H; a synthetic reference
#CLAUDE+ lies ahead with the gate T seconds of flight away, T uniform between t_min_s and t_max_s, and the reference is moved across the heading by
#CLAUDE+ a normal draw with standard deviation sd_xt_R turn radii. Each start has its heading, height and speed moved by normal draws.
#CLAUDE+ The line-up speed is the test speed v, chosen as in test_reposition. The gate is at the start altitude, or on the glide path if glide_deg is set.
#CLAUDE+ mopts, every key optional: sd_xt_R 0.5, sd_hdg_deg 15, sd_dh_ft 300, sd_v_frac 0.05, t_min_s 60, t_max_s 120, ref_kt_max 0, glide_deg 0,
#CLAUDE+   gate_R 1 = gate distance in turn radii, on_abort "goaround".
#CLAUDE+ 0.8.2.9: only, a vector of case numbers to fly, e.g. [11, 30], with the starts they have in the full run of n cases; monitor_rows, default 1.
#CLAUDE+   Example: fSim.test_lineup_mc(30, 1, { only: [11, 30], monitor_rows: 600 }).
#CLAUDE+ With ref_kt_max above 0 the reference moves on heading H at a speed uniform between 0 and ref_kt_max, and the line is flown from astern.
#CLAUDE+ Output: the series rows; one MC line per case, comma separated for a spreadsheet; the count of each outcome; and, over the cases that
#CLAUDE+ reached the gate, the mean, standard deviation, 95th percentile of the magnitude and largest magnitude of each gate error.
var mc_rng = { s: 1.0 };
var mc_seed = func(seed) { mc_rng.s = math.fmod(math.abs(int(seed)), 2147483646.0) + 1.0; };
var mc_uniform = func { mc_rng.s = math.fmod(16807.0 * mc_rng.s, 2147483647.0); return mc_rng.s / 2147483647.0; };   # Park and Miller minimal standard generator
var mc_normal = func {
    var u1 = math.max(mc_uniform(), 1.0e-12);
    var u2 = mc_uniform();
    return math.sqrt(-2.0 * math.ln(u1)) * math.cos(2.0 * PI * u2);       # Box and Muller
};

# { n, mean, sd, p95, max } of a vector of numbers; p95 and max are of the magnitudes.
var mc_stats = func(vals) {
    var n = size(vals);
    if (n == 0) return { n: 0, mean: 0.0, sd: 0.0, p95: 0.0, max: 0.0 };
    var sum = 0.0;  var sq = 0.0;  var mags = [];
    foreach (var x; vals) { sum += x;  sq += x * x;  append(mags, math.abs(x)); }
    var mean = sum / n;
    var sd = (n > 1) ? math.sqrt(math.max(sq - n * mean * mean, 0.0) / (n - 1)) : 0.0;
    mags = sort(mags, func(a, b) { return (a < b) ? -1 : ((a > b) ? 1 : 0); });
    return { n: n, mean: mean, sd: sd, p95: mags[math.max(math.ceil(0.95 * n) - 1, 0)], max: mags[n - 1] };
};

var test_lineup_mc_run = { cases: [], glide: 0.0, seed: 1 };

var test_lineup_mc_cases = func(st, n, mo) {
    var vs1 = v_stall_1g(st);
    var v   = math.max(st.perf["cruise_speed_mps"] or 0.75 * st.perf.max_speed_mps, 1.4 * vs1);
    var R   = v / math.max(turn_rate_max(st, v), 0.001);
    var pos = own_position(st);
    var H   = st.hdg;
    var sH  = math.sin(H * D2R);  var cH = math.cos(H * D2R);
    var alt = st.alt_ft;
    var get = func(k, d) { return (mo[k] != nil) ? mo[k] : d; };
    var sd_xt  = get("sd_xt_R", 0.5) * R;
    var sd_hdg = get("sd_hdg_deg", 15.0);
    var sd_dh  = get("sd_dh_ft", 300.0);
    var sd_v   = get("sd_v_frac", 0.05);
    var t_min  = get("t_min_s", 60.0);
    var t_max  = get("t_max_s", 120.0);
    var kt_max = get("ref_kt_max", 0.0);
    var glide  = get("glide_deg", 0.0);
    var G      = get("gate_R", 1.0) * R;
    var oa     = get("on_abort", "goaround");
    var mrows  = get("monitor_rows", 1);   #CLAUDE+ 0.8.2.9
    var low    = alt - 2000.0;
    var out = [];
    for (var i = 0; i < n; i += 1) {
        var T   = t_min + (t_max - t_min) * mc_uniform();
        var Y   = sd_xt * mc_normal();
        var dps = sd_hdg * mc_normal();
        var dh  = sd_dh * mc_normal();
        var dvf = math.max(sd_v * mc_normal(), -0.15);                   # never more than 15 % slow at the start
        var kt  = kt_max * mc_uniform();
        var D   = G + T * v;
        var ll  = lat_lon_at(pos.lat, pos.lon, D * sH + Y * cH, D * cH - Y * sH);
        var o = { ref: { lat: ll.lat, lon: ll.lon, alt_ft: low, hdg: H, spd_kt: kt },
#CLAUDE-                  gate_m: G, speed_mps: v, on_abort: oa, monitor_rows: 1 };
                  gate_m: G, speed_mps: v, on_abort: oa, monitor_rows: mrows };   #CLAUDE~ 0.8.2.9: mopts.monitor_rows, default 1
        if (kt > 0.0) { o.course_rel = 1;  o.course_deg = 0.0; } else o.course_deg = H;
        if (glide > 0.0) o.glide_deg = glide; else o.gate_alt_ft = alt;
        append(out, { label: sprintf("MC %d", i + 1), opts: o,
                      start: { hdg: wrap360(H + dps), alt_ft: alt + dh, speed_kt: v * (1.0 + dvf) / kts_to_mps },
                      mc: { T: T, Y: Y, dpsi: dps, dh: dh, dvf: dvf, kt: kt }, num: i + 1 });   #CLAUDE~ 0.8.2.9: num, the case number in the full run
    }
    #CLAUDE+ 0.8.2.9: mopts.only keeps the listed case numbers; every case is drawn first, so each keeps the start it has in the full run
    if (mo["only"] != nil) {
        var keep = [];
        foreach (var c; out) foreach (var k; mo["only"]) if (c.num == k) append(keep, c);
        out = keep;
    }
    print(sprintf("LINEUP MC: %d cases, seed %d, v %.0f m/s, turn radius %.0f m, gate %.0f m before the reference, heading %.0f, %.0f ft",
                  n, test_lineup_mc_run.seed, v, R, G, H, alt));
    print(sprintf("LINEUP MC: dispersions sd cross %.0f m, heading %.1f deg, height %.0f ft, speed %.1f %%; gate %.0f to %.0f s ahead; reference 0 to %.0f kt; glide %.1f deg; on_abort %s",
                  sd_xt, sd_hdg, sd_dh, 100.0 * sd_v, t_min, t_max, kt_max, glide, oa));
    return out;
};

var test_lineup_mc_report = func(results) {
    var cases = test_lineup_mc_run.cases;
    var glide = test_lineup_mc_run.glide;
    var count = {};
    var e = { xt: [], dh: [], dv: [], dpsi: [], gam: [], roll: [], t: [] };
    var nrep = 0;
    print("MC,case,outcome,xt_m,dh_ft,dv_mps,dpsi_deg,gamma_err_deg,roll_deg,t_s,repos,start_cross_m,start_dhdg_deg,start_dh_ft,start_dv_frac,ref_kt,gate_ahead_s,reason");
    forindex (var i; results) {
        var r  = results[i];
        var la = r.lineup;
        var mc = cases[i].mc;
        var oc = (r.outcome == "REFUSED" or r.outcome == "TIMEOUT") ? r.outcome : ((la == nil) ? r.outcome : la.outcome);
        count[oc] = (count[oc] or 0) + 1;
        var rp = (la == nil) ? 0 : (la["repos"] or 0);
        if (rp > 0) nrep += 1;
        var xt = 0.0;  var dh = 0.0;  var dv = 0.0;  var dp = 0.0;  var ga = 0.0;  var ro = 0.0;  var why = "";
        if (la != nil) {
            xt = la.xt;  dh = la.dh_ft;  dv = la.dv;  dp = la.dpsi;  ga = la.gamma + glide;  ro = la.roll;  why = la.reason or "";
        }
        if (oc == "gate") {
            append(e.xt, xt);  append(e.dh, dh);  append(e.dv, dv);  append(e.dpsi, dp);  append(e.gam, ga);  append(e.roll, ro);  append(e.t, r.t);
        }
        print(sprintf("MC,%d,%s,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.1f,%d,%.0f,%.1f,%.0f,%.3f,%.1f,%.1f,%s",
                      cases[i].num, oc, xt, dh, dv, dp, ga, ro, r.t, rp, mc.Y, mc.dpsi, mc.dh, mc.dvf, mc.kt, mc.T, why));   #CLAUDE~ 0.8.2.9: was i + 1
    }
    var line = "LINEUP MC outcomes:";
    foreach (var k; sort(keys(count), cmp)) line = line ~ sprintf(" %s %d", k, count[k]);
    print(line ~ sprintf("; cases with a reposition %d of %d", nrep, size(results)));
    var names = [["xt", "cross-track m"], ["dh", "height ft"], ["dv", "speed m/s"], ["dpsi", "heading deg"], ["gam", "path angle deg"], ["roll", "roll deg"], ["t", "time to gate s"]];
    foreach (var nm; names) {
        var st = mc_stats(e[nm[0]]);
        print(sprintf("LINEUP MC gate %-15s n %3d  mean %+9.3f  sd %8.3f  p95 |x| %8.3f  max |x| %8.3f", nm[1], st.n, st.mean, st.sd, st.p95, st.max));
    }
};

var test_lineup_mc = func(n = 30, seed = 1, mopts = nil) {
    mopts = mopts or {};
    mc_seed(seed);
    test_lineup_mc_run.seed = seed;
    test_lineup_mc_run.glide = (mopts["glide_deg"] != nil) ? mopts["glide_deg"] : 0.0;
    var cases = test_lineup_mc_cases(fS.state, n, mopts);
    test_lineup_mc_run.cases = cases;
    return run_series("lineup", cases, { max_s: 900, on_done: test_lineup_mc_report });
};

########################## predict_dive comparison (0.7.4.4) ###########################
#CLAUDE+ TEST CODE, not part of the flight model. fSim.test_predict_dive(opts) runs predict_dive from the present state with fixed steps and with adaptive
#CLAUDE+ steps, for dive angles 50, 60, 70 and 80 degrees, and prints both results, the number of steps and the time each took.
#CLAUDE+ opts: pullout_agl_ft 2000, ground_ft 0, clearance_ft 300, n_push -1, n_pull 99, angles: a vector of dive angles. Profiles without
#CLAUDE+ terminal_speed_mps cannot dive. Fly level and well above the pull-out height first, as the dive approach does.
var test_predict_dive = func(opts = nil) {
    opts = opts or {};
    var st = fS.state;
    if (C_D0_BRAKE == nil) {
        print("test_predict_dive: this profile has no terminal_speed_mps");
        return nil;
    }
    var angles = opts["angles"] or [50.0, 60.0, 70.0, 80.0];
    print(sprintf("PREDICT_DIVE TEST at %.0f ft, %.0f m/s, path %.1f deg; adaptive steps %.2f to %.2f s, speed change %.0f %% per step",
                  st.alt_ft, st.speed * kts_to_mps, st.gamma_deg or 0.0, DIVE_PRED_DT_MIN, DIVE_PRED_DT_MAX, 100.0 * DIVE_PRED_DV_FRAC));
    foreach (var a; angles) {
        var m = { theta: a * D2R, ground_ft: opts["ground_ft"] or 0.0, h_pull_ft: opts["pullout_agl_ft"] or 2000.0,
                  clearance_ft: opts["clearance_ft"] or 300.0, n_push: (opts["n_push"] != nil) ? opts["n_push"] : -1.0, n_pull: opts["n_pull"] or 99.0 };
        var t0 = systime();  var f  = predict_dive(st, m, 0);  var t1 = systime();
        var ad = predict_dive(st, m, 1);                        var t2 = systime();
        foreach (var r; [["fixed", f, t1 - t0], ["adaptive", ad, t2 - t1]]) {
            var p = r[1];
            print(sprintf("  %2.0f deg %-8s v_trig %6.2f  path %6.2f  x_trig %7.1f  t_trig %6.2f  z_trig %7.1f  loss %6.1f  base %6.1f m  v_base %6.2f  t %6.2f  steps %5d  %7.2f ms  %s",
                          a, r[0], p.v_trig, p.g_trig_deg, p.x_trig, p.t_trig, p.z_trig, p.loss, p.base_agl, p.v_base, p.t, p.steps, 1000.0 * r[2], p.ok ? "OK" : p.why));
        }
        print(sprintf("  %2.0f deg difference: x_trig %+.1f m, t_trig %+.2f s, base %+.1f m, v_trig %+.2f m/s; steps %.0f %% of fixed",
                      a, ad.x_trig - f.x_trig, ad.t_trig - f.t_trig, ad.base_agl - f.base_agl, ad.v_trig - f.v_trig, 100.0 * ad.steps / math.max(f.steps, 1)));
    }
};

########################## ground physics tests (0.8.0) ###########################
#CLAUDE+ TEST CODE, not part of the flight model. Both tests put the aircraft on a runway of the chosen airport and drive it with a small test manoeuvre.
#CLAUDE+ fSim.test_accel_stop(opts): accelerate at full throttle with the flaps set, wheels on the ground and pitch 0, to v_stop, then idle and full
#CLAUDE+   wheel brakes to a stop. Prints the time and distance of each part against an independent integration of the same force model.
#CLAUDE+   opts: icao, default the airport nearest the aircraft; runway, an id, default the end best aligned with the present heading;
#CLAUDE+   flaps, a fraction, default FLAPS_TAKEOFF; v_stop in m/s, default Vr.
#CLAUDE+ fSim.test_touchdown(opts): start height_ft above the runway at Vref with landing flap, descend on a constant path angle that gives sink_mps,
#CLAUDE+   with no flare, then brake to a stop. Prints the touchdown record and the roll-out distance. opts: icao, runway, height_ft 50, sink_mps 2,
#CLAUDE+   offset_m 300. Try sink_mps 4 to see the hard-landing report.
var test_ground_runway = func(st, opts) {
    var apt = airport_of(st, opts["icao"]);
    if (apt == nil) return nil;
    return (opts["runway"] != nil) ? runway_by_id(apt, opts["runway"]) : runway_best_aligned(apt, st.hdg);
};

# Distance along the runway heading from (lat0, lon0) to the aircraft, m.
var test_along = func(st, lat0, lon0, hdg) {
    var pos = own_position(st);
    var en  = local_en(lat0, lon0, pos.lat, pos.lon);
    return en.e * math.sin(hdg * D2R) + en.n * math.cos(hdg * D2R);
};

# Independent ground-roll integration at 0.05 s steps: pitch 0, so alpha 0 and CL = C_L_vmax x flap multiplier. Returns { t, s }.
var test_roll_expected = func(st, f, v0, v1, thr, mu, elev_ft) {   #CLAUDE~ 0.8.1: the body moved to roll_estimate in the runway section
    return roll_estimate(st, f, v0, v1, thr, mu, elev_ft);
};

var test_accel_stop = func(opts = nil) {
    opts = opts or {};
    var st = fS.state;
    if (st.manoeuvre != nil) { print("test_accel_stop: manoeuvre " ~ st.manoeuvre.name ~ " is running"); return nil; }
    var rec = test_ground_runway(st, opts);
    if (rec == nil) return nil;
    var f  = (opts["flaps"] != nil) ? opts["flaps"] : FLAPS_TAKEOFF;
    st = place_on_runway(st, rec, 0.0, 0.0, 0.0);
    st.flaps = f;  st.flaps_cmd = f;
    var sp = flight_speeds(st, rec.elev_ft);
    var v_stop = opts["v_stop"] or sp.vr;
    st.manoeuvre = { name: "accel_stop", phase: "accel", t: 0.0, v_stop: v_stop, f: f, rec: rec, t_acc: 0.0, s_acc: 0.0, v_max: 0.0, n_max: 0.0,
                     update: update_test_accel_stop };
    print(sprintf("TEST accel_stop on %s %s, ground %.0f ft: flaps %.2f, accelerate to %.1f m/s (Vr %.1f), then brake", rec.icao, rec.id, rec.elev_ft, f, v_stop, sp.vr));
    return st.manoeuvre;
};

var update_test_accel_stop = func(self, dt) {
    var m = self.manoeuvre;
    m.t += dt;
    self.tgt_roll = 0.0;  self.tgt_pitch = 0.0;
    runway_follow_ground(self, m.rec);   #CLAUDE+ 0.8.1: sloping runway
    var v = self.speed * kts_to_mps;
    var s = test_along(self, m.rec.lat, m.rec.lon, m.rec.heading);
    if (!self.on_ground) { print(sprintf("TEST accel_stop: left the ground at %.1f m/s, %.0f m: stopped", v, s));  self.manoeuvre = nil;  return; }
    if (m.t > 600.0)     { print("TEST accel_stop: timeout");  self.manoeuvre = nil;  return; }
    if (m.phase == "accel") {
        self.throttle = 1.0;  self.wheel_brake = 0.0;
        if (v >= m.v_stop) {
            m.phase = "brake";  m.t_acc = m.t;  m.s_acc = s;  m.v_max = v;  m.t = 0.0;
            print(sprintf("TEST accel_stop: %.1f m/s after %.1f s and %.0f m; braking", v, m.t_acc, s));
        }
        return;
    }
    self.throttle = 0.0;  self.wheel_brake = 1.0;
#CLAUDE-    if (v < GROUND_STOP_MPS) {
    if (carrier_rel_speed(self) < GROUND_STOP_MPS) {   #CLAUDE~ 0.12.0: stopped over the ground; v is the airspeed
        var ea = test_roll_expected(self, m.f, 0.0, m.v_stop, 1.0, GROUND_MU_ROLL, m.rec.elev_ft);
        var eb = test_roll_expected(self, m.f, m.v_max, 0.0, 0.0, GROUND_MU_BRAKE, m.rec.elev_ft);
        print(sprintf("TEST accel_stop results: accelerate %.1f s, %.0f m (expected %.1f s, %.0f m); brake from %.1f m/s %.1f s, %.0f m (expected %.1f s, %.0f m); total %.0f m of %.0f m",
                      m.t_acc, m.s_acc, ea.t, ea.s, m.v_max, m.t, s - m.s_acc, eb.t, eb.s, s, m.rec.length_m));
        self.manoeuvre = nil;
    }
};

var test_touchdown = func(opts = nil) {
    opts = opts or {};
    var st = fS.state;
    if (st.manoeuvre != nil) { print("test_touchdown: manoeuvre " ~ st.manoeuvre.name ~ " is running"); return nil; }
    var rec = test_ground_runway(st, opts);
    if (rec == nil) return nil;
    var sp   = flight_speeds(st, rec.elev_ft);
    var hgt  = opts["height_ft"] or 50.0;
    var sink = opts["sink_mps"] or 2.0;
    var off  = (opts["offset_m"] != nil) ? opts["offset_m"] : 300.0;
    st = place_on_runway(st, rec, off, hgt, sp.vref);
    st.flaps = FLAPS_LANDING;  st.flaps_cmd = FLAPS_LANDING;
    st.v_up = -sink;
    st.manoeuvre = { name: "touchdown_test", phase: "descend", t: 0.0, sink: sink, v: sp.vref, rec: rec, s_td: 0.0, update: update_test_touchdown };
    print(sprintf("TEST touchdown on %s %s: from %.0f ft at Vref %.1f m/s, sinking %.1f m/s, no flare", rec.icao, rec.id, hgt, sp.vref, sink));
    return st.manoeuvre;
};

var update_test_touchdown = func(self, dt) {
    var m = self.manoeuvre;
    m.t += dt;
    self.tgt_roll = 0.0;
    runway_follow_ground(self, m.rec);   #CLAUDE+ 0.8.1: sloping runway
    var v = self.speed * kts_to_mps;
    if (m.t > 300.0) { print("TEST touchdown: timeout");  self.manoeuvre = nil;  return; }
    if (m.phase == "descend") {
        if (self.on_ground) {
            m.phase = "rollout";  m.t = 0.0;
            m.s_td = test_along(self, m.rec.lat, m.rec.lon, m.rec.heading);
        } else {
            hold_speed(self, m.v);
#CLAUDE-            var v_h  = math.sqrt(self.v_east * self.v_east + self.v_north * self.v_north);
            var v_h = air_vh(self);   #CLAUDE~ 0.12.0: horizontal airspeed for the path angle; gamma_deg is now through the air
            var gcmd = math.atan2(-m.sink, math.max(v_h, 1.0));
            var gdot = math.clamp(0.8 * (gcmd - (self.gamma_deg or 0.0) * D2R), -0.5, 0.5);
            command_path(self, math.max(v, 1.0), gdot, 0, dt, 0);
            return;
        }
    }
    self.throttle = 0.0;  self.wheel_brake = 1.0;  self.tgt_pitch = 0.0;  self.flaps_cmd = 0.0;
#CLAUDE-    if (v < GROUND_STOP_MPS) {
    if (carrier_rel_speed(self) < GROUND_STOP_MPS) {   #CLAUDE~ 0.12.0: stopped over the ground; v is the airspeed
        var s = test_along(self, m.rec.lat, m.rec.lon, m.rec.heading);
        var td = self.touchdown;
        print(sprintf("TEST touchdown results: touchdown %.0f m from the runway end at %.1f m/s sinking %.2f m/s%s; stopped %.0f m later after %.1f s, %.0f m from the end",
                      m.s_td, (td == nil) ? 0.0 : td.speed_mps, (td == nil) ? 0.0 : td.sink_mps, (td != nil and td.hard) ? " HARD" : "", s - m.s_td, m.t, s));
        self.manoeuvre = nil;
    }
};

########################## landing test (0.8.2) ###########################
#CLAUDE+ TEST CODE, not part of the flight model. fSim.test_landing(opts) puts the aircraft on the approach to a runway, level, and starts a landing
#CLAUDE+   through the dispatcher. opts: icao, default the airport nearest the aircraft; runway, default the end best aligned with the present heading;
#CLAUDE+   dist_m, distance before the landing threshold, default 8000; agl_ft, height above the runway, default 1500; xt_m, offset right of the extended
#CLAUDE+   centreline, default 0; hdg_off_deg, heading relative to the runway heading, default 0; speed_kt, default cruise_speed_mps or 0.6 x max speed.
#CLAUDE+   Options of start_landing are passed on: on_abort, speed_mps, aim_m, glide_deg, gate_agl_ft, flaps, force.
#CLAUDE+   Example: fSim.test_landing({ icao: "LFML", runway: "31R" });  then fSim.takeoff({ place: 0 }) takes off again from where it stopped.
var test_landing = func(opts = nil) {
    opts = opts or {};
    var st = fS.state;
    if (st.manoeuvre != nil) { print("test_landing: manoeuvre " ~ st.manoeuvre.name ~ " is running");  return nil; }
    var rec = test_ground_runway(st, opts);
    if (rec == nil) return nil;
    var dist = opts["dist_m"] or 8000.0;
    var agl  = opts["agl_ft"] or 1500.0;
    var xt   = opts["xt_m"] or 0.0;
    var h    = rec.heading * D2R;
    var a    = rec.displaced_m - dist;                                   # m along the runway heading from the runway end
    var ll   = lat_lon_at(rec.lat, rec.lon, a * math.sin(h) + xt * math.cos(h), a * math.cos(h) - xt * math.sin(h));
    var hdg  = wrap360(rec.heading + (opts["hdg_off_deg"] or 0.0));
#CLAUDE-    var spd  = opts["speed_kt"] or ((st.perf["cruise_speed_mps"] or 0.6 * st.perf.max_speed_mps) / kts_to_mps);
    var spd  = opts["speed_kt"] or (LAND_MAX_ENTRY_VREF * flight_speeds(st, rec.elev_ft).vref / kts_to_mps);   #CLAUDE~ 0.11.1: circuit speed, the phase 0 maximum
    var alt  = rec.elev_ft + (st.perf["model_ground_offset_ft"] or 0.0) + agl;
    st = series_reset_state({ auto_throttle: 1 }, { lat: ll.lat, lon: ll.lon, alt_ft: alt, hdg: hdg, speed_kt: spd, throttle: 0.5 });
    st.tgt_heading = hdg;  st.tgt_altitude_ft = alt;  st.tgt_speed = spd;
    print(sprintf("TEST landing on %s %s: placed %.0f m before the threshold, %+.0f m from the centreline, %.0f ft above the runway, heading %.0f, %.0f kt",
                  rec.icao, rec.id, dist, xt, agl, hdg, spd));
    var lo = { icao: rec.icao, runway: rec.id };
    foreach (var k; ["on_abort", "speed_mps", "aim_m", "glide_deg", "gate_agl_ft", "flaps", "force", "monitor_rows"])
        if (opts[k] != nil) lo[k] = opts[k];
    return start_manoeuvre(modelName, st, "landing", lo);
};

#CLAUDE+ 0.9.0 ########################## carrier landing test ###########################
#CLAUDE+ TEST CODE, not part of the flight model. fSim.test_carrier_landing(opts) puts a dead-reckoned ship at sea, places the aircraft on its approach,
#CLAUDE+   level, and starts a carrier landing through the dispatcher; no scenario carrier is needed. opts: carrier, default "clemenceau"; lat and lon of
#CLAUDE+   the ship, default 43.0 N 5.4 E, south of Marseille; ship_hdg, default the present heading; ship_kt, default 20; dist_m, distance before the aim
#CLAUDE+   point along the landing course, default 8000; agl_ft, height above the deck, default 1500; xt_m, offset right of the course, default 0;
#CLAUDE+   hdg_off_deg, default 0; speed_kt, default cruise_speed_mps or 0.6 x max speed; ai = 1 uses the scenario carrier instead of a test ship.
#CLAUDE+   0.11.1: speed_kt default is now LAND_MAX_ENTRY_VREF x Vref, the circuit speed, as in test_landing.
#CLAUDE+   Options of start_landing are passed on: on_abort, speed_mps, aim_m, glide_deg, gate_agl_ft, flaps, force, monitor_rows.
#CLAUDE+   Example: fSim.test_carrier_landing({ ship_kt: 25 });  the result is in state.last_landing, with wire, the wire caught.
var test_carrier_landing = func(opts = nil) {
    opts = opts or {};
    var st = fS.state;
    if (st.manoeuvre != nil) { print("test_carrier_landing: manoeuvre " ~ st.manoeuvre.name ~ " is running");  return nil; }
    var lo = { carrier: opts["carrier"] or carrierName };   #CLAUDE~ 0.16.0: carrierName, was "clemenceau"
    if (!opts["ai"])
        lo.ship = { lat: opts["lat"] or 43.0, lon: opts["lon"] or 5.4, alt_ft: 0.0,
                    hdg: (opts["ship_hdg"] != nil) ? opts["ship_hdg"] : st.hdg, spd_kt: (opts["ship_kt"] != nil) ? opts["ship_kt"] : 20.0 };
    var rec = carrier_deck(st, lo);
    if (rec == nil) return nil;
    var aim  = (opts["aim_m"] != nil) ? opts["aim_m"] : rec.cs.aim_along_m;
    var dist = opts["dist_m"] or 8000.0;
    var agl  = opts["agl_ft"] or 1500.0;
    var xt   = opts["xt_m"] or 0.0;
    var h    = rec.heading * D2R;
    var a    = aim - dist;                                               # m along the landing course from the start of the landing area
    var ll   = lat_lon_at(rec.lat, rec.lon, a * math.sin(h) + xt * math.cos(h), a * math.cos(h) - xt * math.sin(h));
    var hdg  = wrap360(rec.heading + (opts["hdg_off_deg"] or 0.0));
#CLAUDE-    var spd  = opts["speed_kt"] or ((st.perf["cruise_speed_mps"] or 0.6 * st.perf.max_speed_mps) / kts_to_mps);
    var spd  = opts["speed_kt"] or (LAND_MAX_ENTRY_VREF * flight_speeds(st, rec.elev_ft).vref / kts_to_mps);   #CLAUDE~ 0.11.1: circuit speed, the phase 0 maximum
    var alt  = rec.elev_ft + (st.perf["model_ground_offset_ft"] or 0.0) + agl;
    st = series_reset_state({ auto_throttle: 1 }, { lat: ll.lat, lon: ll.lon, alt_ft: alt, hdg: hdg, speed_kt: spd, throttle: 0.5 });
    st.tgt_heading = hdg;  st.tgt_altitude_ft = alt;  st.tgt_speed = spd;
    print(sprintf("TEST carrier landing on %s, heading %.0f at %.0f kt: placed %.0f m before the aim point, %+.0f m from the landing course %.0f, %.0f ft above the deck, %.0f kt",
                  rec.cs.name, rec.ship_hdg, rec.ship_kt, dist, xt, rec.heading, agl, spd));
    foreach (var k; ["on_abort", "speed_mps", "aim_m", "glide_deg", "gate_agl_ft", "flaps", "force", "monitor_rows"])
        if (opts[k] != nil) lo[k] = opts[k];
    if (lo["ship"] != nil) lo.ship = reference_state(make_reference(lo.ship));   # the ship as it is now, so the line-up starts from the same place
    return start_manoeuvre(modelName, st, "landing", lo);
};

#CLAUDE+ 0.15.0: TEST CODE. Places the aircraft on the downwind leg of the curved approach, dist_m (default 600) before its end, at the arc's height,
#CLAUDE+ and flies "curve". opts: carrier, ship_kt, ship_hdg, speed_kt, bank_deg, final_m, monitor_rows.
var test_curved_carrier_landing = func(opts = nil) {
    opts = opts or {};
    var st = fS.state;
    if (st.manoeuvre != nil) { print("test_curved_carrier_landing: manoeuvre " ~ st.manoeuvre.name ~ " is running");  return nil; }
    var lo = { carrier: opts["carrier"] or carrierName };   #CLAUDE~ 0.16.0: carrierName, was "clemenceau"
    lo.ship = { lat: opts["lat"] or 43.0, lon: opts["lon"] or 5.4, alt_ft: 0.0,
                hdg: (opts["ship_hdg"] != nil) ? opts["ship_hdg"] : st.hdg, spd_kt: (opts["ship_kt"] != nil) ? opts["ship_kt"] : 20.0 };
    var rec = carrier_deck(st, lo);
    if (rec == nil) return nil;
    var v    = flight_speeds(st, rec.elev_ft).vref;
    var R    = v * v / (g * nav_tan(opts["bank_deg"] or CURVE_BANK_DEG));
    var S    = opts["final_m"] or CURVE_FINAL_M;
    var s_arc = S + math.pi * R;
    var a    = rec.cs.aim_along_m - S + (opts["dist_m"] or 600.0);        # m along the landing course from the start of the landing area
    var x    = -2.0 * R;
    var h    = rec.heading * D2R;
    var ll   = lat_lon_at(rec.lat, rec.lon, a * math.sin(h) + x * math.cos(h), a * math.cos(h) - x * math.sin(h));
    var hdg  = wrap360(rec.heading + 180.0);
    var spd  = opts["speed_kt"] or (1.1 * v / kts_to_mps);
    var alt  = rec.elev_ft + (st.perf["model_ground_offset_ft"] or 0.0) + (S * nav_tan(CARRIER_GLIDE_DEG) + (s_arc - S) * nav_tan(CURVE_GLIDE_DEG)) * 3.28084;
    #CLAUDE+ 0.17.2: opts.astern_m places the aircraft that far astern of the aim point instead, side_m to starboard, agl_ft above the deck, default
    #CLAUDE+ 1200, on heading hdg, default the landing course, at speed_kt, default the run-in speed: the start of Rob's FlightGear test from LFML
    var where = "on the downwind leg";
    if (opts["astern_m"] != nil) {
        a = rec.cs.aim_along_m - opts.astern_m;  x = opts["side_m"] or 0.0;
        ll = lat_lon_at(rec.lat, rec.lon, a * math.sin(h) + x * math.cos(h), a * math.cos(h) - x * math.sin(h));
        hdg = (opts["hdg"] != nil) ? opts.hdg : rec.heading;
        alt = rec.elev_ft + (st.perf["model_ground_offset_ft"] or 0.0) + (opts["agl_ft"] or 1200.0);
        spd = opts["speed_kt"] or (CURVE_RUNIN_SPEED * v / kts_to_mps);
        where = sprintf("%.0f m astern", opts.astern_m);
    }
    st = series_reset_state({ auto_throttle: 1 }, { lat: ll.lat, lon: ll.lon, alt_ft: alt, hdg: hdg, speed_kt: spd, throttle: 0.5 });
    st.tgt_heading = hdg;  st.tgt_altitude_ft = alt;  st.tgt_speed = spd;
    print(sprintf("TEST curved carrier landing on %s, heading %.0f at %.0f kt: placed %s, %.0f m to starboard, %.0f ft above the deck, %.0f kt",   #CLAUDE~ 0.17.2: where
                  rec.cs.name, rec.ship_hdg, rec.ship_kt, where, x, alt - rec.elev_ft, spd));
    foreach (var k; ["speed_mps", "bank_deg", "final_m", "downwind_m", "glide_deg", "flaps", "monitor_rows"]) if (opts[k] != nil) lo[k] = opts[k];
    lo.ship = reference_state(make_reference(lo.ship));
    return start_manoeuvre(modelName, st, "curve", lo);
};

########################## landing abort tests (0.8.2.6) ###########################
#CLAUDE+ TEST CODE, not part of the flight model. fSim.test_landing_aborts() runs every case, fSim.test_landing_aborts([5, 8]) only those numbers;
#CLAUDE+ opts { icao, runway } choose the runway, default LFML 31R. Each case is one manoeuvre through the series runner, so speed-up works, and the
#CLAUDE+ report prints when the series ends. Starts are placed relative to the runway; the landing cases fly start_landing, the final-approach cases
#CLAUDE+ start the land manoeuvre directly with force = 1, so they begin off the glide path or the speed band, which phase 0 would otherwise refuse.
#CLAUDE+ A case passes when the line-up outcome, the land outcome, the reason and the number of repositions match.
#CLAUDE+    1 normal                  8 km out, 1500 ft, 180 kt                                -> stopped on the runway
#CLAUDE+    2 past_gate_default       1500 m before the threshold, 500 ft: past the gate        -> REFUSED by the line-up, reposition off by default
#CLAUDE+    3 past_gate_reposition    as 2 with on_abort reposition                            -> 1 reposition, then stopped on the runway
#CLAUDE+    4 lineup_gate_fail        gate heading tolerance negative, never met               -> line-up abort at the gate, then its go-around
#CLAUDE+    5 unstable_high           land direct, 1500 m before the glide path end, 150 ft high -> go-around: unstable approach, height
#CLAUDE+    6 unstable_offset         land direct, 1500 m out, 80 m right of the centreline     -> go-around: unstable approach, cross-track
#CLAUDE+    7 unstable_fast           land direct, 1500 m out, on the glide path at 1.3 x Vref  -> go-around: unstable approach, speed
#CLAUDE-    8 float                   landing with the aim point 2500 m beyond the threshold    -> go-around: floated, too little runway to stop
#CLAUDE+    8 aim_beyond_runway       landing with the aim point 2500 m beyond the threshold    -> REFUSED at phase 0: too little runway beyond the aim point   #CLAUDE~ 0.8.2.7
#CLAUDE+    9 timeout                 land direct, 2800 m out, timeout_s 20                     -> go-around: not on the ground in time
#CLAUDE+   10 float                   as 8 with force = 1                                      -> go-around in the flare: floated   #CLAUDE+ 0.8.2.7
#CLAUDE+ Not covered: a lost reference cannot happen with a runway; a hard landing is not a go-around and is reported by test_touchdown.
var test_landing_aborts_run = { cases: [] };

#CLAUDE+ Series start { lat, lon, alt_ft, hdg, speed_kt, throttle } at along_m from the runway end on its heading, xt_m right of the centreline,
#CLAUDE+ agl_ft above the runway end, heading offset hdg_off from the runway heading.
var landing_test_start = func(st, rec, along_m, agl_ft, xt_m, hdg_off, spd_mps) {
    var h  = rec.heading * D2R;
    var ll = lat_lon_at(rec.lat, rec.lon, along_m * math.sin(h) + xt_m * math.cos(h), along_m * math.cos(h) - xt_m * math.sin(h));
    return { lat: ll.lat, lon: ll.lon, alt_ft: rec.elev_ft + (st.perf["model_ground_offset_ft"] or 0.0) + agl_ft,
             hdg: wrap360(rec.heading + hdg_off), speed_kt: spd_mps / kts_to_mps, throttle: 0.5 };
};

var test_landing_aborts_cases = func(st, opts) {
    var icao = opts["icao"] or "LFML";
    var apt  = airport_of(st, icao);
    if (apt == nil) return nil;
    var rec = runway_by_id(apt, opts["runway"] or "31R");
    if (rec == nil) return nil;
    var sp    = flight_speeds(st, rec.elev_ft);
    var vref  = sp.vref;
    var cruise = st.perf["cruise_speed_mps"] or 0.6 * st.perf.max_speed_mps;
    var glide = RUNWAY_GLIDE_DEG;
    var gend  = rec.displaced_m + RUNWAY_AIM_M - land_flare_shift_m(vref, glide, runway_slope(rec, rec.displaced_m + RUNWAY_AIM_M));   #CLAUDE~ 0.27.4   # glide path end, m from the runway end
    var g_ft  = runway_ground_ft(rec, gend) - rec.elev_ft;                                              # its ground height above the runway end
    var path_agl = func(d) { return g_ft + d * nav_tan(glide) * 3.28084; };                             # glide path height d m before its end
    var ldg  = { icao: rec.icao, runway: rec.id, monitor_rows: 1 };
    var lnd  = { rec: rec, force: 1, monitor_rows: 1 };
    var merge = func(base, extra) { var r = {}; foreach (var k; keys(base)) r[k] = base[k]; foreach (var k; keys(extra)) r[k] = extra[k]; return r; };
#CLAUDE-    var far  = landing_test_start(st, rec, rec.displaced_m - 8000.0, 1500.0, 0.0, 0.0, cruise);
#CLAUDE-    var near = landing_test_start(st, rec, rec.displaced_m - 1500.0, 500.0, 0.0, 0.0, cruise);
    var circuit = LAND_MAX_ENTRY_VREF * vref;   #CLAUDE~ 0.11.1: the far and near starts are at circuit speed, the phase 0 maximum
    var far  = landing_test_start(st, rec, rec.displaced_m - 8000.0, 1500.0, 0.0, 0.0, circuit);
    var near = landing_test_start(st, rec, rec.displaced_m - 1500.0, 500.0, 0.0, 0.0, circuit);
    var c = [
        { label: "1 normal",               name: "landing", start: far,  opts: ldg,
          expect: { lineup: "gate", land: "stopped", why: "", repos: 0 } },
        { label: "2 past_gate_default",    name: "landing", start: near, opts: ldg,
          expect: { lineup: "REFUSED", land: "", why: "past the gate", repos: 0 } },
        { label: "3 past_gate_reposition", name: "landing", start: near, opts: merge(ldg, { on_abort: "reposition" }),
          expect: { lineup: "gate", land: "stopped", why: "", repos: 1 } },
        { label: "4 lineup_gate_fail",     name: "landing", start: far,  opts: merge(ldg, { gate_hdg_deg: -1.0 }),
          expect: { lineup: "abort", land: "", why: "gate: heading", repos: 0 } },
        { label: "5 unstable_high",        name: "land", opts: lnd,
          start: landing_test_start(st, rec, gend - 1500.0, path_agl(1500.0) + 150.0, 0.0, 0.0, vref),
          expect: { lineup: "", land: "goaround", why: "unstable approach: height", repos: 0 } },
        { label: "6 unstable_offset",      name: "land", opts: lnd,
          start: landing_test_start(st, rec, gend - 1500.0, path_agl(1500.0), 80.0, 0.0, vref),
          expect: { lineup: "", land: "goaround", why: "unstable approach: cross-track", repos: 0 } },
        { label: "7 unstable_fast",        name: "land", opts: lnd,
          start: landing_test_start(st, rec, gend - 1500.0, path_agl(1500.0), 0.0, 0.0, 1.3 * vref),
          expect: { lineup: "", land: "goaround", why: "unstable approach: speed", repos: 0 } },
#CLAUDE-        { label: "8 float",                name: "landing", start: far, opts: merge(ldg, { aim_m: 2500.0 }),
#CLAUDE-          expect: { lineup: "gate", land: "goaround", why: "floated", repos: 0 } },
        { label: "8 aim_beyond_runway",    name: "landing", start: far, opts: merge(ldg, { aim_m: 2500.0 }),   #CLAUDE~ 0.8.2.7
          expect: { lineup: "REFUSED", land: "refused", why: "beyond the aim point", repos: 0 } },
        { label: "9 timeout",              name: "land", opts: merge(lnd, { timeout_s: 20.0 }),
          start: landing_test_start(st, rec, gend - 2800.0, path_agl(2800.0), 0.0, 0.0, vref),
          expect: { lineup: "", land: "goaround", why: "not on the ground", repos: 0 } },
        { label: "10 float",               name: "landing", start: far, opts: merge(ldg, { aim_m: 2500.0, force: 1 }),   #CLAUDE+ 0.8.2.7
          expect: { lineup: "gate", land: "goaround", why: "floated", repos: 0 } }
    ];
    print(sprintf("LANDING ABORT TESTS on %s %s: Vref %.1f m/s, glide path end %.0f m from the runway end, threshold at %.0f m",
                  rec.icao, rec.id, vref, gend, rec.displaced_m));
    return c;
};

var test_landing_aborts_report = func(results) {
    var cases = test_landing_aborts_run.cases;
    var npass = 0;
    print("LANDING ABORT TEST RESULTS");
    forindex (var i; results) {
        var r  = results[i];
        var e  = cases[i].expect;
        var la = r.lineup;  var ld = r["land"];
        var lu = (r.outcome == "REFUSED" and cases[i].name == "landing") ? "REFUSED" : ((la == nil) ? "" : la.outcome);
        var lo = (ld == nil) ? "" : ld.outcome;
        var why = "";
        if (ld != nil and ld["why"] != nil and ld.why != "") why = ld.why;
        else if (la != nil and la["reason"] != nil) why = la.reason;
        var nrep = (la == nil) ? 0 : (la["repos"] or 0);
        var ok = (lu == e.lineup and lo == e.land and nrep == e.repos and (e.why == "" or find(e.why, why) >= 0));
        if (ok) npass += 1;
        var td = "";
        if (ld != nil and lo == "stopped")
            td = sprintf("; touchdown %+.0f m from the aim point, %.2f m/s, %.1f m/s%s; stopped with %.0f m left",
                         ld.aim_err_m, ld.td_sink, ld.td_speed, ld.hard ? " HARD" : "", ld.left_m);
        print(sprintf("%s %-24s expected line-up %s, land %s, %d repos%s; got %s, %s, %d repos%s%s; flaps at end %.2f",
                      ok ? "PASS" : "FAIL", r.label, (e.lineup == "") ? "-" : e.lineup, (e.land == "") ? "-" : e.land, e.repos,
                      (e.why == "") ? "" : ", reason with '" ~ e.why ~ "'",
                      (lu == "") ? "-" : lu, (lo == "") ? "-" : lo, nrep, (why == "") ? "" : "; reason: " ~ why, td, r["flaps"] or 0.0));
    }
    print(sprintf("LANDING ABORT TESTS: %d of %d passed", npass, size(results)));
};

var test_landing_aborts = func(which = nil, opts = nil) {
    var st  = fS.state;
    var all = test_landing_aborts_cases(st, opts or {});
    if (all == nil) return nil;
    var cases = [];
    if (which == nil) cases = all;
    else foreach (var n; which) if (n >= 1 and n <= size(all)) append(cases, all[n - 1]);
    test_landing_aborts_run.cases = cases;
    return run_series("landing", cases, { max_s: 900, settle: 0.2, on_done: test_landing_aborts_report });
};

register_manoeuvre_listeners(modelName, fS.state);

#CLAUDE+ 0.17.0 ########################## aircraft switch ###########################
#CLAUDE+ fSim keeps one aircraft. switch_aircraft(name) changes it without restarting FlightGear: everything fSim derives from the profile is made at load,
#CLAUDE+ so the switch reloads fSim.nas. fSim_shutdown first stops every timer in FSIM_TIMERS, removes the listeners in FSIM_LISTENERS, the aircraft
#CLAUDE+ model and its property tree; the reload makes them anew for the new modelName, read from /fsim/switch/model-name, and starts the new aircraft
#CLAUDE+ at the old one's position, heading and height, in cruise. Allowed only in cruise. The carrier profile, the wind, turbulence and sea settings
#CLAUDE+ made with set_wind, set_turbulence and set_sea are not carried over: the reload takes them from FlightGear again.
var fSim_shutdown = func {
    foreach (var t; FSIM_TIMERS) t.stop();
    foreach (var id; FSIM_LISTENERS) removelistener(id);
    FSIM_TIMERS = [];  FSIM_LISTENERS = [];
    call(func { race_clear(); }, [], nil, nil, var rerr = []);   #CLAUDE+ 0.25.0: the race pylons go with fSim
    var mn = fsim_model_node or fsim_find_model_node();
    if (mn != nil) mn.remove();
    var tree = props.globals.getNode(modelName);
    if (tree != nil) tree.remove();
    print("fSim: shut down " ~ modelName);
};

#CLAUDE+ Reloads fSim.nas into its namespace. In FlightGear io.load_nasal; the harness supplies the same call.
var fsim_reload_file = func { io.load_nasal(FSIM_FILE, FSIM_NAMESPACE); };

#CLAUDE+ 0.19.1: the aircraft profiles in fSim.nas, read from the file itself: the names in the lines that start the modelName chain,
#CLAUDE+ if (modelName == "...") or elsif (modelName == "..."). Lines commented out are left out. Read from the file, not kept in a list, so a new
#CLAUDE+ profile needs no other edit.
var fsim_profiles = func {
    var out = [];
    var src = call(io.readfile, [FSIM_FILE], nil, nil, var err = []);
    if (size(err) or src == nil) return nil;
    var key = 'modelName == "';
    foreach (var line; split("\n", src)) {
        var i = 0;
        while (i < size(line) and (line[i] == 32 or line[i] == 9)) i += 1;   # spaces and tabs
        var rest = substr(line, i);
        if (substr(rest, 0, 4) != "if (" and substr(rest, 0, 7) != "elsif (") continue;
        var k = find(key, rest);
        if (k < 0) continue;
        var a = k + size(key);
        var b = find('"', substr(rest, a));
        if (b > 0) append(out, substr(rest, a, b));
    }
    return out;
};

var switch_aircraft = func(name, opts = nil) {
    var st = fS.state;
    if (st.manoeuvre != nil) { print("switch_aircraft: refused, manoeuvre " ~ st.manoeuvre.name ~ " is running; switch in cruise");  return 0; }
    #CLAUDE+ 0.19.1: refuse a name with no profile before anything is shut down; the reload would stop at the profile chain's die, leaving no aircraft
    #CLAUDE+ and a namespace without fS. If the file cannot be read the check is skipped, as before.
    var known = fsim_profiles();
    if (known != nil and size(known) > 0) {
        var found = 0;
        foreach (var k; known) if (k == name) found = 1;
        if (!found) {
            print("switch_aircraft: refused, no performance profile for " ~ name ~ " in " ~ FSIM_FILE ~ "; profiles: " ~ string.join(", ", known));
            return 0;
        }
    }
    var rw = st["runway"];
    var deck = (st.on_ground and rw != nil and rw["deck"]) ? 1 : 0;
    setprop("/fsim/switch/active", 1);
    setprop("/fsim/switch/model-name", name);
    setprop("/fsim/switch/from", modelName);
    setprop("/fsim/switch/lat", latNode.getValue());  setprop("/fsim/switch/lon", lonNode.getValue());
    setprop("/fsim/switch/alt-ft", st.alt_ft - (st.perf["model_ground_offset_ft"] or 0.0));
    setprop("/fsim/switch/hdg", st.hdg);
    setprop("/fsim/switch/speed-kt", st.on_ground ? 0.0 : st.speed);
    setprop("/fsim/switch/on-ground", st.on_ground ? 1 : 0);
    setprop("/fsim/switch/deck", deck);
    setprop("/fsim/switch/ground-ft", st["ground_ft"] or 0.0);
    setprop("/fsim/switch/tgt-altitude-ft", st.tgt_altitude_ft - (st.perf["model_ground_offset_ft"] or 0.0));
    print(sprintf("fSim: switching from %s to %s at %.0f ft, heading %.0f, %s", modelName, name, st.alt_ft, st.hdg, st.on_ground ? "on the ground" : "in the air"));
    fSim_shutdown();
    #CLAUDE+ the reload runs on the next frame, outside any timer or listener of the namespace it replaces
    settimer(func {
        fsim_reload_file();
        setprop("/fsim/switch/active", 0);
    }, 0);
    return 1;
};

#CLAUDE+ Reloads fSim.nas with the same aircraft, for example after editing the file.
var reload = func { return switch_aircraft(modelName); };

#CLAUDE+ After a switch: the new aircraft takes up the old one's flight. In the air: the old height and heading as targets, a speed between 1.3 times
#CLAUDE+ its stall speed and 0.9 of its top speed. On the ground: stopped, on the deck or the ground the old aircraft stood on.
if (FSIM_SWITCHING) {
    var st = fS.state;
    var off = st.perf["model_ground_offset_ft"] or 0.0;
    st.alt_ft = (getprop("/fsim/switch/alt-ft") or st.alt_ft) + off;
    if (getprop("/fsim/switch/on-ground")) {
        st.on_ground = 1;  st.v_east = 0.0;  st.v_north = 0.0;  st.v_up = 0.0;  st.speed = 0.0;
        st.throttle = 0.0;  st.gear = 1.0;  st.gear_cmd = 1.0;  st.pitch = 0.0;  st.roll = 0.0;
        st.ground_ft = getprop("/fsim/switch/ground-ft");
        if (getprop("/fsim/switch/deck")) {
            var rec = carrier_deck(st, { carrier: carrierName });
            if (rec != nil) { st.runway = rec;  carrier_follow_deck(st, rec); }
        }
    }
    else {
        var v = math.clamp((getprop("/fsim/switch/speed-kt") or 0.0) * kts_to_mps, 1.3 * v_stall_1g(st), 0.9 * perf_derived.vmax0);
        st.speed = v / kts_to_mps;
        st.v_east = v * math.sin(st.hdg * D2R);  st.v_north = v * math.cos(st.hdg * D2R);  st.v_up = 0.0;
        st.gear = 0.0;  st.gear_cmd = 0.0;  st.flaps = 0.0;  st.flaps_cmd = 0.0;
        st.tgt_heading = st.hdg;  st.tgt_altitude_ft = (getprop("/fsim/switch/tgt-altitude-ft") or st.alt_ft) + off;  st.tgt_speed = st.speed;
    }
    latNode.setDoubleValue(init_lat);  lonNode.setDoubleValue(init_lon);  altNode.setDoubleValue(st.alt_ft);
    print(sprintf("fSim: switched from %s to %s at %.0f ft, heading %.0f, %.0f kt%s", getprop("/fsim/switch/from") or "?", modelName, st.alt_ft, st.hdg,
                  st.speed, st.on_ground ? ", on the ground" : ""));
}
