# Real Airbus A320 FMGC Vertical & Speed Profile Computer (AP Disconnect Safe)

var custom_spd_active = 0;
var last_applied_spd = -1;
var last_wp_idx = -1;
var vnav_managed_active = 0;
var last_vnav_fcu_alt = -1;
var last_script_vs = nil;

var fmgc_vnav_loop = func() {
    # 1. Active only when AP1 or AP2 is engaged
    var ap1 = getprop("/it-autoflight/output/ap1") or 0;
    var ap2 = getprop("/it-autoflight/output/ap2") or 0;
    if (ap1 == 0 and ap2 == 0) {
        vnav_managed_active = 0;
        last_applied_spd = -1;
        last_script_vs = nil;
        return;
    }

    # 2. Access FMGC Active Flight Plan (Index 2)
    if (!contains(globals, "fmgc") or !contains(fmgc, "flightPlanController")) return;
    var fp = fmgc.flightPlanController.flightplans[2];
    if (fp == nil) return;

    var cur_idx = fp.current;
    var total_wps = fp.getPlanSize();
    if (cur_idx < 0 or cur_idx >= total_wps) return;

    if (cur_idx != last_wp_idx) {
        last_wp_idx = cur_idx;
        last_applied_spd = -1;
    }

    var cur_alt = getprop("/instrumentation/altimeter/indicated-altitude-ft") or 0;
    var gs_kts = getprop("/velocities/groundspeed-kt") or 0;
    var fcu_alt = getprop("/it-autoflight/input/alt") or 0;
    var vert_mode = getprop("/it-autoflight/output/vert") or 0;
    var cur_vs_input = getprop("/it-autoflight/input/vs") or 0;

    # Arm VNAV when pilot pushes ALT knob (Managed mode = 8)
    if (vert_mode == 8) {
        vnav_managed_active = 1;
        last_vnav_fcu_alt = fcu_alt;
        last_script_vs = nil;
    }

    # Pilot / ATC Override detection
    if (vert_mode != 8 and vert_mode != 1) {
        vnav_managed_active = 0;
        last_script_vs = nil;
    }
    if (vnav_managed_active == 1 and last_vnav_fcu_alt != -1 and fcu_alt != last_vnav_fcu_alt) {
        vnav_managed_active = 0;
        last_script_vs = nil;
        setprop("/it-autoflight/input/vert", 4);
    }
    if (vnav_managed_active == 1 and vert_mode == 1 and last_script_vs != nil and math.abs(cur_vs_input - last_script_vs) > 150) {
        vnav_managed_active = 0;
        last_script_vs = nil;
    }

    # 3. Scan flight plan ahead
    var active_wp = fp.getWP(cur_idx);
    var dist_to_next_cstr = getprop("/autopilot/route-manager/wp/dist") or 0;
    var next_alt_cstr = nil;
    var next_spd_cstr = nil;

    if (active_wp != nil and active_wp.speed_cstr != nil and active_wp.speed_cstr > 100) {
        next_spd_cstr = active_wp.speed_cstr;
    }

    var cumulative_dist = dist_to_next_cstr;
    var prev_wp = active_wp;

    for (var i = cur_idx; i < total_wps; i += 1) {
        var w = fp.getWP(i);
        if (w == nil) continue;

        if (i > cur_idx and prev_wp != nil) {
            var c1 = geo.Coord.new().set_latlon(prev_wp.lat, prev_wp.lon);
            var c2 = geo.Coord.new().set_latlon(w.lat, w.lon);
            cumulative_dist += (c1.distance_to(c2) * M2NM);
        }
        prev_wp = w;

        if (w.alt_cstr != nil and w.alt_cstr > 0) {
            next_alt_cstr = w.alt_cstr;
            dist_to_next_cstr = cumulative_dist;
            break;
        }
    }

    # 4. Stable Speed Logic (with Manual SPD Override)
    var spd_managed_btn = getprop("/it-autoflight/input/spd-managed") or 0;
    if (spd_managed_btn == 1) {
        last_applied_spd = -1;
    }

    var target_spd = nil;
    if (next_spd_cstr != nil) {
        target_spd = next_spd_cstr;
    } elsif (cur_alt < 10000 and fcu_alt < 10000) {
        target_spd = 250;
    }

    if (target_spd != nil) {
        if (target_spd != last_applied_spd) {
            custom_spd_active = 1;
            last_applied_spd = target_spd;
            if (spd_managed_btn == 1) {
                setprop("/it-autoflight/input/spd-managed", 0);
            }
            setprop("/it-autoflight/input/kts", target_spd);
        }
    } elsif (custom_spd_active == 1) {
        custom_spd_active = 0;
        last_applied_spd = -1;
        setprop("/it-autoflight/input/spd-managed", 1);
    }

    # 5. Managed Vertical Profile (Only writes 'vert' when needed)
    if (vnav_managed_active == 1) {
        var desired_vs = nil;

        if (fcu_alt < (cur_alt - 100)) {
            var target_descent_alt = fcu_alt;
            if (next_alt_cstr != nil and next_alt_cstr > fcu_alt) {
                target_descent_alt = next_alt_cstr;
            }

            var alt_to_lose = cur_alt - target_descent_alt;

            if (alt_to_lose > 60 and dist_to_next_cstr > 0.5) {
                var tod_dist = (alt_to_lose / 1000.0) * 3.0 + 3.5;
                if (dist_to_next_cstr <= tod_dist and gs_kts > 80) {
                    var time_min = (dist_to_next_cstr / gs_kts) * 60.0;
                    if (time_min > 0.1) {
                        var req_vs = -(alt_to_lose / time_min);
                        if (req_vs < -3200) req_vs = -3200;
                        if (req_vs > -350) req_vs = -350;
                        desired_vs = int(req_vs);
                    }
                } else {
                    desired_vs = 0;
                }
            } elsif (alt_to_lose < -80) {
                desired_vs = 500;
            } else {
                desired_vs = 0;
            }
        } elsif (fcu_alt > (cur_alt + 100)) {
            if (next_alt_cstr != nil and next_alt_cstr < fcu_alt and cur_alt >= (next_alt_cstr - 50)) {
                desired_vs = 0;
            } else if (vert_mode != 8) {
                setprop("/it-autoflight/input/vert", 8);
            }
        }

        if (desired_vs != nil) {
            if (vert_mode != 1) {
                setprop("/it-autoflight/input/vert", 1);
            }
            if (cur_vs_input != desired_vs) {
                last_script_vs = desired_vs;
                setprop("/it-autoflight/input/vs", desired_vs);
            }
        }
    }
};

var vnav_timer = maketimer(0.5, fmgc_vnav_loop);
vnav_timer.start();
print("A320 Full Real-Logic FMGC VNAV (AP Safe): Active");