##################### find_closest_runway_details ##########################
# Queries airportinfo(icao) and finds the runway best aligned with mainAC_heading.
# Returns a hash containing ID, heading (deg), length (m/ft), and threshold coordinates (lat/lon).
# Returns nil if the airport ICAO code is not found in apt.dat.

var find_closest_runway_details = func(icao, mainAC_heading) {
    # 1. Fetch and validate airport existence
    var apt = airportinfo(icao);
    if (apt == nil) {
        print("Error: Airport '" ~ icao ~ "' not found in apt.dat database.");
        return nil;
    }

    # Normalize target heading to [0, 360) range using geo.nas
    var target_hdg = geo.normdeg(mainAC_heading);
    
    var best_rwy = nil;
    var min_diff = 999.0;

    # 2. Iterate through available runways and find the closest heading match
    var rwy_keys = keys(apt.runways);
    foreach (var rwy_id; rwy_keys) {
        var rwy = apt.runways[rwy_id];
        
        # Shortest arc difference across 0/360 boundary
        var diff = abs(geo.normdeg180(rwy.heading - target_hdg));

        if (diff < min_diff) {
            min_diff = diff;
            best_rwy = rwy;
        }
    }

    # 3. Construct and return result hash
    if (best_rwy != nil) {
        var result = {
            id: best_rwy.id,
            heading: best_rwy.heading,
            length_m: best_rwy.length,
            length_ft: best_rwy.length * 3.28084,
            lat: best_rwy.lat,
            lon: best_rwy.lon
        };

        # Print summary to console
        # print(sprintf("\n--- Selected Runway Details for %s ---", icao));
        # print(sprintf("Runway ID  : %s", result.id));
        # print(sprintf("Heading    : %.1f deg (Off by %.1f deg)", result.heading, min_diff));
        # print(sprintf("Length     : %.0f ft (%.1f m)", result.length_ft, result.length_m));
        # print(sprintf("Threshold  : Lat %.6f, Lon %.6f", result.lat, result.lon));

        return result;
    }

    return nil;
}